// Wow and flutter: Analyze -> Wow & flutter, both boards. A test tone (3000 or 3150 Hz) on CH1; the meter is
// flutter::Meter (measurement/wow_flutter.cpp), fed with the time of every rising edge of CH1's trigger
// comparator (PulseCounters::stream, EdgeStream); here its session, the capture behind it and the UI.
// - The capture is set through DataAccess directly, never applyScope: no preference changes and no saves.
//   On opening, CH1 on and AC-coupled, an Edge trigger on CH1 in Auto at 1 ms/div; then, from the records,
//   the trigger level (the comparator's threshold) at the tone's midpoint, set again when it drifts off it
//   by more than an eighth of the tone's span, and the tone's peak to peak (Level).
// - The original capture request is kept and put back when the panel goes: Exit/MODE, a mode change by
//   any path (selectMode), a shutdown, Remote, the Scope taken over (HOLD, a recording, a calibration,
//   AutoSetup), recovery. A refused restore is tried again (RetryMs) while flutterOwns() holds back a
//   mode change, Bode and the keys, as Bode's own restore does.
// - The session lives in the analysis slot (ITCM, shared with Bode: AnalysisSlot). The edge stream in it
//   is written by an interrupt, so whatever takes the slot from it stops the stream first (releaseSession).
// - The tone, weighting and range chosen are kept until power-off (DTCM, three bytes).
#include "openosc/application/controller.hpp"
#include "openosc/application/analysis_slot.hpp"
#include "openosc/acquisition/edge_stream.hpp"
#include "openosc/acquisition/trigger_level.hpp"
#include "openosc/measurement/wow_flutter.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/platform/input.hpp"
#include "openosc/ui/components/flutter_view.hpp"
#include "openosc/ui/editors/trigger_editor.hpp"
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
    bool touched = false;          // The capture is the meter's (CH1 set up): restored before anything else.
    bool levelled = false;         // The trigger level was set at the tone's midpoint.
    bool configured = false;       // The meter has a clock.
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

struct Choices {
    flutter::Tone tone = flutter::Tone::Hz3150;
    flutter::Weighting weighting = flutter::Weighting::Weighted;
    uint8_t range = 1; // 0.4 %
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
    r.trigger.channel = scope::Channel::Ch1;
    r.trigger.type = scope::TriggerType::Edge;
    r.trigger.mode = scope::TriggerMode::Auto;
    r.trigger.edge = scope::Edge::Rising;
    r.timebaseNs = 1000000;
    return r;
}
const char *toneName(flutter::Tone t) { return t == flutter::Tone::Hz3000 ? "3000 Hz" : "3150 Hz"; }
const char *rangeName(unsigned range) {
    static constexpr const char *names[] = {"0.1 %", "0.4 %", "1 %", "4 %"};
    static_assert(sizeof names / sizeof *names == View::RangeCount);
    return names[range % View::RangeCount];
}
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
    s.touched = true; s.levelled = false; s.levelVpp = -1; s.attempts = 0;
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
    if (d.reading.settled) s.detail[0] = 0;
    else if (data_.scopeEdgesStreaming())
        std::snprintf(s.detail, sizeof s.detail, "CH1 %lu/s  c %lu/s  r %lu/s  d %lu", (unsigned long)s.edgeRate,
                      (unsigned long)s.chatterRate, (unsigned long)s.restartRate, (unsigned long)s.stream.dropped());
    else std::snprintf(s.detail, sizeof s.detail, "CH1 off");
    d.tone = choices.tone; d.weighting = choices.weighting; d.range = choices.range;
    d.levelVpp = s.levelVpp; d.meter = &s.meter; d.status = s.status; d.detail = s.detail;
    view_.flutterShow(d);
}

// F1 the tone, F2 the weighting, F3 (Up/Down) the range, F4 or MODE exit; MENU sets the trigger level at the
// tone's midpoint again now.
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
    if (keys & (Keypad::F3 | Keypad::Up)) choices.range = uint8_t((choices.range + 1) % View::RangeCount);
    if (keys & Keypad::Down) choices.range = uint8_t((choices.range + View::RangeCount - 1) % View::RangeCount);
    if (keys & Keypad::Menu) { s.levelled = false; s.levelAt = now - LevelMs; }
    showFlutter();
}

// The tone's level from the newest record, and the trigger level at its midpoint when it is off it.
void ApplicationController::flutterLevel(uint32_t now) {
    auto &s = *sessionObject;
    (void)now;
    scope::FrameLease frame;
    if (!data_.acquireScope(frame)) return;
    const auto &view = frame.view();
    scope::SignalBand bands[2];
    if (!scope::SignalBands::measure(view, bands) || !bands[0].valid) { s.levelVpp = -1; return; }
    const auto &record = view.metadata().channels[0];
    double low, high;
    s.levelVpp = record.volts(bands[0].low, low) && record.volts(bands[0].high, high) ? float(high - low) : -1.f;
    double midpoint;
    if (!ui::TriggerEditor::midpoint(view, scope::Channel::Ch1, midpoint)) return;
    auto request = data_.scopeRequest();
    const double exact = scope::TriggerLevel::inFrame(midpoint, record, data_.scopeChannelFor(request, 0));
    frame.release(); // Applying restarts capture, which needs every frame lease back.
    const int16_t level = int16_t(triggerBounds(request).nearest(exact));
    const int span = int(bands[0].high) - int(bands[0].low);
    if (s.levelled && std::abs(level - request.trigger.comparatorLevel()) * 8 <= span) return;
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
            for (uint32_t i = 0; i < n; ++i) s.meter.edge(s.batch[i]);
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
    keys.keys[2] = {rangeName(choices.range), TextId::MeterRangeRow, true};
    keys.keys[3] = {TextId::MsgExit, "W&F", true};
    return keys;
}
} // namespace openosc
