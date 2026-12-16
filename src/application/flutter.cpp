// Wow and flutter: Analyze -> Wow & flutter, both boards. A test tone (3000 or 3150 Hz) on CH1; the meter is
// flutter::Meter (measurement/wow_flutter.cpp), fed with the time of every edge of CH1's trigger
// comparator (PulseCounters::stream, EdgeStream); here its session, the capture behind it and the UI.
// - The capture is set through DataAccess directly, never applyScope: no preference changes and no saves.
//   On opening, CH1 on, centred and AC-coupled, an Edge trigger on CH1 in Auto at 1 ms/div; then, from the
//   records, CH1's V/div (rangeFor), the trigger level (the comparator's threshold) at the tone's midpoint
//   (set again when it drifts off it by more than an eighth of the tone's span), then moved until the
//   comparator's output has a 50 % duty cycle (steerDuty), and the tone's peak to peak (Level).
// - The comparator times the edges, so its noise becomes timing jitter in inverse proportion to the tone's
//   slope at the crossing, which grows with CH1's gain, far past the screen and the ADC's rails (the
//   comparator before the ADC still sees every crossing). On a ZT703S, its generator's 2.45 Vpp tone read
//   its lowest peak flutter at 20 mV/div, some 120 divisions: a sixth of 500 mV/div's. So the
//   tone is measured first at a range that holds it unclipped (Level), then CH1 overdriven to the range
//   that shows it over at most MostDivisions; measured again after the tone is lost for LostMs or MENU.
// - The original capture request is kept and put back when the panel goes: Exit/MODE, a mode change by
//   any path (selectMode), a shutdown, Remote, the Scope taken over (HOLD, a recording, a calibration,
//   AutoSetup), recovery. A refused restore is tried again (RetryMs) while flutterOwns() holds back a
//   mode change, Bode and the keys, as Bode's own restore does.
// - The session lives in the analysis slot (ITCM, shared with Bode: AnalysisSlot). The edge stream in it
//   is written by an interrupt, so whatever takes the slot from it stops the stream first (releaseSession).
// - The tone, weighting, range and peak chosen are kept until power-off (DTCM, four bytes).
#include "openosc/application/controller.hpp"
#include "openosc/application/analysis_slot.hpp"
#include "openosc/acquisition/edge_stream.hpp"
#include "openosc/acquisition/ranges.hpp"
#include "openosc/acquisition/trigger_level.hpp"
#include "openosc/measurement/wow_flutter.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/platform/input.hpp"
#include "openosc/ui/components/flutter_view.hpp"
#include "openosc/ui/editors/trigger_editor.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>

namespace openosc {
namespace {
using View = ui::FlutterView;
struct FlutterSession {
    scope::EdgeStream stream;      // Written by TIM2's capture interrupt while streaming.
    flutter::Meter meter;
    ScopeRequest original;         // The user's capture, put back at the end.
    uint32_t batch[128];           // Stamps taken from the stream, a batch at a time.
    uint32_t epoch = 0, hertz = 0; // The stream's start and the stamps' clock the meter was configured for.
    uint32_t levelAt = 0, shownAt = 0, retryAt = 0;
    unsigned attempts = 0;
    float levelVpp = -1;
    float toneVpp = -1;            // The tone's peak to peak at CH1's input (before the probe), unclipped.
    bool measured = false;         // toneVpp is the tone's: CH1 overdriven (rangeFor) until it is lost.
    uint32_t toneAt = 0;           // When the meter last had a tone.
    bool touched = false;          // The capture is the meter's (CH1 set up): restored before anything else.
    bool levelled = false;         // The trigger level was set at the tone's midpoint.
    bool configured = false;       // The meter has a clock.
    bool manual = false;           // CH1's V/div set with Left/Right: rangeFor stays out until MENU.
    // The trigger level: the tone's midpoint as the ADC sees it (ADC codes), and the comparator's own
    // offset from it (steerDuty: the duty cycle of its output to a half).
    double midpoint = 0, offset = 0;
    float duty = -1, lastError = 0; // The last duty cycle read (negative: none); the error before the last step.
    int8_t sign = 1;                // Which way the duty cycle moves with the threshold (the output's sense).
    uint8_t misses = 0;             // Passes without a duty cycle in a row.
    uint8_t search = 0;             // The next of Search's offsets to try without one.
    // Diagnostics until a reading (the status line): what arrived over the last second.
    uint32_t countedAt = 0, total = 0, chatter = 0, restarts = 0;
    uint32_t edgeRate = 0, chatterRate = 0, restartRate = 0;
    char status[64] = "";
    char detail[48] = "";
};
static_assert(sizeof(FlutterSession) <= AnalysisSlot::Bytes && alignof(FlutterSession) <= 8, "The session fits the analysis slot");
constexpr uint32_t RetryMs = 50, LevelMs = 500, ShowMs = 100, CountMs = 1000;
constexpr unsigned RetryLimit = 100;
constexpr unsigned BatchesPerPass = 8; // 1024 stamps: more than the stream holds.
constexpr int16_t ClipLow = -127, ClipHigh = 126; // ADC codes at (or next to) full scale: the band is clipped.
// Past the screen's 4 divisions either side of the centre, CH1's front end saturates before the ADC's
// rails (a ZT703S: 3 Vpp at 50 mV/div read some 0.5 Vpp, within the rails): a tone measured only inside.
constexpr double LinearDivisions = 3.8;
constexpr double MeasureDivisions = 2, FitDivisions = 6; // The tone measured over at least 2 divisions (6 when stepping down).
constexpr double MostDivisions = 125;             // Overdriven to at most this many divisions.
constexpr uint32_t LostMs = 10000;                // No tone this long: measured again.
// The comparator's threshold to the tone's middle as the comparator itself sees it: the ADC's midpoint
// is not its (at some ranges, a ZT703S's comparator sat at 70 % of the tone's amplitude for the ADC's
// middle: pulses a quarter period long, the crossing where the sine is slow). A sine of amplitude A
// stays above a threshold `o` off its middle cos^-1(o/A)/pi of the period, so a duty cycle d puts the
// threshold A cos(pi d) off it. Each pass steps the offset by StepGain of that; a step that made it worse means the
// output is the other way up (sign). No duty cycle for MissLimit passes (the threshold past the tone's
// peak: no edges, or none of one slope): the next of Search's offsets (of the amplitude) is tried.
constexpr double DutyBand = 0.02;  // 0.5 +- this: centred (an offset within 6 % of the amplitude).
constexpr uint8_t MissLimit = 3;
constexpr double Search[] = {0.3, -0.3, 0.6, -0.6, 0.9, -0.9, 0};
constexpr uint8_t SearchSteps = sizeof Search / sizeof *Search;
constexpr double StepGain = 0.7;   // Of the estimated offset a step: no overshoot taken for the wrong sense.
void steerDuty(FlutterSession &s, double amplitude) {
    const double duty = s.meter.duty();
    s.meter.resetDuty();
    s.duty = float(duty);
    if (duty < 0) {
        if (++s.misses >= MissLimit) {
            s.offset = Search[s.search] * amplitude; s.search = uint8_t((s.search + 1) % SearchSteps);
            s.lastError = 0; s.misses = 0;
        }
        return;
    }
    s.misses = 0; s.search = 0;
    const double error = duty - 0.5;
    if (std::fabs(error) <= DutyBand) { s.lastError = 0; return; }
    if (s.lastError != 0 && std::fabs(error) > std::fabs(s.lastError) + DutyBand) s.sign = int8_t(-s.sign);
    constexpr double Pi = 3.14159265358979;
    s.offset -= StepGain * s.sign * amplitude * std::cos(Pi * duty);
    if (s.offset > amplitude) s.offset = amplitude;
    if (s.offset < -amplitude) s.offset = -amplitude;
    s.lastError = float(error);
}
// Starts the threshold over from the ADC's midpoint (a new range: the comparator's offset is its own).
void recentre(FlutterSession &s) { s.levelled = false; s.offset = 0; s.lastError = 0; s.misses = s.search = 0; s.meter.resetDuty(); }

// CH1's range for the tone `volts` peak to peak at the input (before the probe's factor), as shown at
// `current`, `clipped` or not. Measuring: up two ranges while clipped (its size unknown),
// down to the smallest that shows it over at most FitDivisions while under MeasureDivisions; `current`
// once it can be measured there. Measured: the smallest range that shows it over at most MostDivisions.
unsigned rangeFor(bool measured, double volts, unsigned current, bool clipped) {
    using Ranges = scope::VoltageRanges;
    const auto smallest = [volts](double most) {
        for (unsigned i = 0; i < Ranges::Count; ++i)
            if (volts * 1000 <= most * Ranges::millivolts(i)) return i;
        return Ranges::Count - 1;
    };
    if (measured) return smallest(MostDivisions);
    if (clipped) return current + 2 < Ranges::Count ? current + 2 : Ranges::Count - 1;
    if (volts * 1000 >= MeasureDivisions * Ranges::millivolts(current)) return current;
    const unsigned fit = smallest(FitDivisions);
    return fit < current ? fit : current;
}

struct Choices {
    flutter::Tone tone = flutter::Tone::Hz3150;
    flutter::Weighting weighting = flutter::Weighting::Weighted;
    uint8_t range = 1; // 0.4 %
    bool twoSigma = true; // The peak shown: 2-sigma (as spec sheets quote it), or the largest deviation.
} choices;

FlutterSession *sessionObject = nullptr;
DataAccess *streaming = nullptr; // The instrument the session's stream is attached to.
void stopStream() {
    if (streaming) streaming->streamScopeEdges(nullptr);
    streaming = nullptr;
}
void releaseSession() { // Another owner takes the slot: nothing writes into it from here on.
    stopStream();
    if (sessionObject) sessionObject->~FlutterSession();
    sessionObject = nullptr;
}
bool built() { return sessionObject && AnalysisSlot::owner() == AnalysisSlot::Owner::Flutter; }
FlutterSession &session() {
    if (!built()) sessionObject = new (AnalysisSlot::take(AnalysisSlot::Owner::Flutter, releaseSession)) FlutterSession();
    return *sessionObject;
}
// CH1 for the meter: on, AC-coupled (the comparator's threshold then sits at the tone's middle whatever its
// DC), triggered on its edges in Auto, about 30 cycles of the tone a record (its level and midpoint).
ScopeRequest meterRequest(const ScopeRequest &original) {
    auto r = original;
    r.frontend.enabled[0] = true;
    r.frontend.coupling[0] = scope::Coupling::Ac;
    r.frontend.position[0] = 80; // Centred, as Analyze > Center channels: clipped alike on both sides.
    r.trigger.channel = scope::Channel::Ch1;
    r.trigger.type = scope::TriggerType::Edge;
    r.trigger.mode = scope::TriggerMode::Auto;
    r.trigger.edge = scope::Edge::Rising;
    r.timebaseNs = 1000000;
    return r;
}
const char *toneName(flutter::Tone t) { return t == flutter::Tone::Hz3000 ? "3000 Hz" : "3150 Hz"; }
} // namespace

bool ApplicationController::flutterOwns() const { return built() && sessionObject->touched; }

void ApplicationController::openFlutter(uint32_t now) {
    const TextId why = state_.mode != MeasurementMode::Oscilloscope || remote_ ? TextId::MsgWfNeedsScope
        : data_.scopeHeld() ? TextId::MsgWfNeedsRun
        : data_.scopeRecording() || data_.zeroBusy() || autoBusy() ? TextId::MsgFinishRunningOperation
        : bodeOwns() ? TextId::MsgBodeTheLastSweepSRestoreIs // Its original must come back first.
        : TextId::Count;
    if (why != TextId::Count) { view_.notify(Tooltip::Unavailable, tr(why), now); return; }
    auto &s = session(); // Bode's last result goes, if it had the slot.
    if (s.touched && !restoreFlutter(now)) { view_.notify(Tooltip::Unavailable, tr(TextId::MsgWfRestoring), now); return; }
    s.original = data_.scopeRequest();
    if (!data_.configureScope(meterRequest(s.original))) { view_.notify(Tooltip::Unavailable, tr(TextId::MsgFinishRunningOperation), now); return; }
    s.touched = true; s.levelled = false; s.manual = false; s.measured = false; s.toneVpp = -1; s.toneAt = 0; s.offset = 0; s.sign = 1; s.lastError = 0; s.misses = s.search = 0; s.duty = -1; s.levelVpp = -1; s.attempts = 0;
    s.levelAt = now - LevelMs + 150; // The first level once a record of the new setup can be there.
    s.configured = false;
    s.meter.setWeighting(choices.weighting);
    streaming = &data_;
    data_.streamScopeEdges(&s.stream);
    panel_ = Panel::Flutter;
    showFlutter();
}

// The user's capture back and the stream detached. False: refused (busy), tried again from serviceFlutter.
bool ApplicationController::restoreFlutter(uint32_t now) {
    stopStream();
    if (!built()) return true;
    auto &s = *sessionObject;
    if (!s.touched) return true;
    const bool done = data_.scopeRequest().same(s.original) ||
        (data_.scopeHeld() ? data_.stageScope(s.original) : data_.configureScope(s.original));
    if (done || ++s.attempts >= RetryLimit) { // Never a lock for ever.
        if (!done) view_.notify(Tooltip::Critical, tr(TextId::MsgWfRestoreRefused), now);
        s.touched = false; s.attempts = 0;
        return true;
    }
    s.retryAt = now + RetryMs;
    return false;
}

void ApplicationController::finishFlutter(uint32_t now, Tooltip kind, const char *notice) {
    if (panel_ != Panel::Flutter) return;
    if (!restoreFlutter(now)) { notice = tr(TextId::MsgWfRestoring); kind = Tooltip::Critical; }
    view_.flutter().hide();
    closePanel();
    dataRefresh_ = true;
    if (notice) view_.notify(kind, notice, now);
}

void ApplicationController::showFlutter() {
    if (!built()) return;
    auto &s = *sessionObject;
    ui::FlutterViewData d;
    d.reading = s.meter.reading();
    if (!d.reading.tone) {
        char tone[16]; std::snprintf(tone, sizeof tone, "%s", toneName(choices.tone));
        i18n::format<TextId::WfNoTone>(s.status, sizeof s.status, tone);
    } else if (!d.reading.settled) std::snprintf(s.status, sizeof s.status, "%s...", tr(TextId::ZeroSettling));
    else s.status[0] = 0;
    // Until a reading: edges a second from CH1, of them chatter, the meter's restarts a second, the edges the
    // stream dropped (full) since it started; "off": the counters do not stream (the Scope is not running).
    // The comparator output's duty cycle (steerDuty: 50 % centred).
    char duty[8] = "-";
    if (s.duty >= 0) std::snprintf(duty, sizeof duty, "%d%%", int(s.duty * 100 + 0.5f));
    if (d.reading.settled) {
        // CH1's V/div, and whether it is rangeFor's or set by hand (Left/Right).
        const uint32_t mv = scope::VoltageRanges::millivolts(data_.scopeRequest().frontend.range[0]);
        if (mv >= 1000) std::snprintf(s.detail, sizeof s.detail, "CH1 %lu%s V/div %s  duty %s", (unsigned long)(mv / 1000),
                                      mv % 1000 ? (mv % 1000 == 500 ? ".5" : "") : "", s.manual ? "manual" : s.measured ? "auto" : "measuring", duty);
        else std::snprintf(s.detail, sizeof s.detail, "CH1 %lu mV/div %s  duty %s", (unsigned long)mv, s.manual ? "manual" : s.measured ? "auto" : "measuring", duty);
    }
    else if (data_.scopeEdgesStreaming())
        std::snprintf(s.detail, sizeof s.detail, "CH1 %lu/s c %lu/s r %lu/s d %lu  duty %s", (unsigned long)s.edgeRate,
                      (unsigned long)s.chatterRate, (unsigned long)s.restartRate, (unsigned long)s.stream.dropped(), duty);
    else std::snprintf(s.detail, sizeof s.detail, "CH1 off");
    d.tone = choices.tone; d.weighting = choices.weighting; d.range = choices.range; d.twoSigma = choices.twoSigma;
    d.levelVpp = s.levelVpp; d.meter = &s.meter; d.status = s.status; d.detail = s.detail;
    view_.flutterShow(d);
}

// F1 the tone, F2 the weighting, F3 the peak (2-sigma or the largest), Up/Down the range, F4 or MODE exit; Left/Right CH1's V/div by hand;
// MENU measures the tone again, hands the V/div back to rangeFor and sets the trigger level at the tone's midpoint again now.
void ApplicationController::flutterKeys(const KeyEvents &events, uint32_t keys, uint32_t now) {
    if ((events.shortPress & Keypad::Mode) || (keys & Keypad::F4)) { finishFlutter(now, Tooltip::Done, tr(TextId::MsgWfClosed)); return; }
    if (events.longPress & Keypad::HoldSave) { startScreenshot(now); return; } // The image, as on every screen (#76).
    if (!built()) return;
    auto &s = *sessionObject;
    if (keys & Keypad::F1) {
        choices.tone = choices.tone == flutter::Tone::Hz3150 ? flutter::Tone::Hz3000 : flutter::Tone::Hz3150;
        s.meter.configure(s.hertz, choices.tone);
    }
    if (keys & Keypad::F2) {
        choices.weighting = choices.weighting == flutter::Weighting::Weighted ? flutter::Weighting::Unweighted : flutter::Weighting::Weighted;
        s.meter.setWeighting(choices.weighting);
    }
    if (keys & Keypad::F3) choices.twoSigma = !choices.twoSigma;
    if (keys & Keypad::Up) choices.range = uint8_t((choices.range + 1) % View::RangeCount);
    if (keys & Keypad::Down) choices.range = uint8_t((choices.range + View::RangeCount - 1) % View::RangeCount);
    if (keys & Keypad::Menu) { s.manual = false; s.measured = false; recentre(s); s.levelAt = now - LevelMs; }
    // Left: more gain (the tone taller, overdriven further), Right: less. MENU hands it back to rangeFor.
    if (keys & (Keypad::Left | Keypad::Right)) {
        auto request = data_.scopeRequest();
        unsigned range = request.frontend.range[0];
        if ((keys & Keypad::Left) && range > 0) --range;
        if ((keys & Keypad::Right) && range + 1 < scope::VoltageRanges::Count) ++range;
        s.manual = true;
        if (range != request.frontend.range[0]) {
            request.frontend.range[0] = range;
            if (data_.configureScope(request)) { recentre(s); s.levelAt = now - LevelMs + 200; }
        }
    }
    showFlutter();
}

// The tone's level from the newest record, and the trigger level at its midpoint when it is off it.
void ApplicationController::flutterLevel(uint32_t now) {
    auto &s = *sessionObject;
    scope::FrameLease frame;
    if (!data_.acquireScope(frame)) return;
    const auto &view = frame.view();
    scope::SignalBand bands[2];
    if (!scope::SignalBands::measure(view, bands) || !bands[0].valid) { s.levelVpp = -1; return; }
    const auto &record = view.metadata().channels[0];
    // Clipped: at the ADC's rails or past the front end's linear range (LinearDivisions from the zero).
    const double linear = record.voltsPerCode > 0 ? LinearDivisions * record.millivoltsPerDivision / 1000.0 / record.voltsPerCode : 127;
    const bool clipped = bands[0].low <= ClipLow || bands[0].high >= ClipHigh ||
                         bands[0].high - record.zeroCode > linear || record.zeroCode - bands[0].low > linear;
    const int span = int(bands[0].high) - int(bands[0].low);
    // The tone's size from an unclipped record: measuring, set by hand, or a tone small enough (not the
    // noise left when it is gone, which would take CH1 down to its smallest range).
    const bool tone = s.meter.reading().tone;
    if (!clipped && (!s.measured || s.manual || tone)) s.toneVpp = float(span * record.voltsPerCode);
    s.levelVpp = s.toneVpp >= 0 && record.calibrated ? float(s.toneVpp * record.probeNumerator / record.probeDenominator) : -1.f;
    if (tone) s.toneAt = now;
    else if (s.measured && !s.manual && uint32_t(now - s.toneAt) >= LostMs) s.measured = false;
    // CH1's V/div first: the midpoint follows from the next record at the new range.
    if (!s.manual && record.voltsPerCode > 0) {
        auto request = data_.scopeRequest();
        const unsigned current = request.frontend.range[0];
        unsigned range = rangeFor(s.measured, s.measured ? s.toneVpp : span * record.voltsPerCode, current, clipped);
        if (!s.measured && range == current) {
            s.measured = true; s.toneAt = now;
            range = rangeFor(true, s.toneVpp, current, false);
        }
        if (range != current) {
            frame.release(); // Applying restarts capture, which needs every frame lease back.
            request.frontend.range[0] = range;
            if (data_.configureScope(request)) { recentre(s); s.levelAt = now - LevelMs + 200; }
            return;
        }
    }
    // The midpoint: of the band, or (clipped: AC-coupled and centred) the calibrated zero. The ADC's is
    // kept until it drifts by more than an eighth of the tone's span; the comparator's offset from it
    // follows its duty cycle, steered with the tone's amplitude in codes (from toneVpp when clipped).
    double midpoint;
    if (clipped) midpoint = record.zeroCode;
    else if (!ui::TriggerEditor::midpoint(view, scope::Channel::Ch1, midpoint)) return;
    if (!s.levelled || std::fabs(midpoint - s.midpoint) * 8 > span) s.midpoint = midpoint;
    const double amplitude = !clipped ? span / 2.0 : s.toneVpp > 0 && record.voltsPerCode > 0 ? s.toneVpp / record.voltsPerCode / 2 : 128;
    if (s.levelled) steerDuty(s, amplitude);
    else s.meter.resetDuty();
    auto request = data_.scopeRequest();
    const double exact = scope::TriggerLevel::inFrame(s.midpoint + s.offset, record, data_.scopeChannelFor(request, 0));
    frame.release(); // Applying restarts capture, which needs every frame lease back.
    const int16_t level = int16_t(triggerBounds(request).nearest(exact));
    if (request.trigger.comparatorLevel() == level) { s.levelled = true; return; }
    request.trigger.setComparatorLevel(level);
    if (data_.configureScope(request)) s.levelled = true;
}

void ApplicationController::serviceFlutter(uint32_t now) {
    if (!built()) return;
    auto &s = *sessionObject;
    // A refused restore again (after the panel went: a path that closed it); not while shutting down.
    if (panel_ != Panel::Flutter) {
        if (s.touched && int32_t(now - s.retryAt) >= 0 && shutdown_ == Shutdown::None && restoreFlutter(now)) dataRefresh_ = true;
        return;
    }
    if (shutdown_ != Shutdown::None || recoveryPending_ || state_.mode != MeasurementMode::Oscilloscope) { finishFlutter(now, Tooltip::Advisory, nullptr); return; }
    if (remote_) { finishFlutter(now, Tooltip::Advisory, tr(TextId::MsgWfNeedsScope)); return; }
    if (data_.scopeHeld() || data_.scopeRecording() || data_.zeroBusy() || autoBusy()) {
        finishFlutter(now, Tooltip::Advisory, tr(TextId::MsgWfTakenOver));
        return;
    }
    // A new stream (the counters restarted: a clock change) or a new clock: the meter starts over on it.
    if (data_.scopeEdgesStreaming() && (!s.configured || data_.scopeEdgeEpoch() != s.epoch || data_.scopeEdgeHertz() != s.hertz)) {
        s.epoch = data_.scopeEdgeEpoch(); s.hertz = data_.scopeEdgeHertz();
        s.meter.configure(s.hertz, choices.tone);
        s.configured = true;
    }
    if (s.configured) {
        for (unsigned round = 0; round < BatchesPerPass; ++round) {
            const uint32_t n = s.stream.drain(s.batch, sizeof s.batch / sizeof *s.batch);
            for (uint32_t i = 0; i < n; ++i) s.meter.edge(s.batch[i], scope::EdgeStream::rising(s.batch[i]));
            if (n < sizeof s.batch / sizeof *s.batch) break;
        }
        if (data_.scopeEdgesStreaming()) s.meter.idle(data_.scopeEdgeNow());
    }
    if (uint32_t(now - s.countedAt) >= CountMs) {
        const auto rate = [](uint32_t current, uint32_t &previous) { // A restart of the count: from 0.
            const uint32_t r = current >= previous ? current - previous : current;
            previous = current;
            return r;
        };
        s.countedAt = now;
        s.edgeRate = rate(s.stream.total(), s.total);
        s.chatterRate = rate(s.meter.chatter(), s.chatter);
        s.restartRate = rate(s.meter.restarts(), s.restarts);
    }
    if (uint32_t(now - s.levelAt) >= LevelMs) { s.levelAt = now; flutterLevel(now); }
    view_.flutter().service(now);
    if (uint32_t(now - s.shownAt) >= ShowMs) { s.shownAt = now; showFlutter(); }
}

ui::SoftKeys ApplicationController::flutterSoftKeys() const {
    ui::SoftKeys keys;
    keys.keys[0] = {toneName(choices.tone), TextId::WfTone, true};
    keys.keys[1] = {choices.weighting == flutter::Weighting::Weighted ? TextId::WfWeighted : TextId::WfUnweighted, TextId::WfWeighting, true};
    keys.keys[2] = {choices.twoSigma ? TextId::WfTwoSigma : TextId::WfPeakMax, TextId::ControlsPeak, true};
    keys.keys[3] = {TextId::MsgExit, "W&F", true};
    return keys;
}
} // namespace openosc
