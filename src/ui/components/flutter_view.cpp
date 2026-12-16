#include "openosc/ui/components/flutter_view.hpp"
#include "openosc/ui/components/elements.hpp"
#include "openosc/ui/components/text_fit.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/data/decimal.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#ifdef OPENOSC_APPLICATION
#include <new>
#endif

namespace openosc::ui {
#ifdef OPENOSC_APPLICATION
namespace {
// In DTCM's .bss: ITCM is full (the analysis slot, the decoder's workspace, Glow, the DMM session recorder).
alignas(8) unsigned char viewStorage[sizeof(FlutterView)];
FlutterView *viewInstance = nullptr;
} // namespace
FlutterView &flutterView() {
    if (!viewInstance) viewInstance = new (viewStorage) FlutterView();
    return *viewInstance;
}
#endif
namespace {
constexpr float Degree = 3.14159265f / 180;
constexpr const char *NoValue = "--";
void text(lv_layer_t *layer, const char *s, int x, int y, int width, uint32_t color, unsigned size = 12,
          lv_text_align_t align = LV_TEXT_ALIGN_LEFT) {
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.font = Elements::font(size);
    d.color = lv_color_hex(color);
    d.text = s; d.text_local = 1; d.align = align;
    TextDiagnostics::drawn("FlutterView", s, d.font, width);
    const int height = lv_font_get_line_height(d.font);
    lv_area_t a{lv_coord_t(x), lv_coord_t(y), lv_coord_t(x + width - 1), lv_coord_t(y + height - 1)};
    lv_draw_label(layer, &d, &a);
}
void line(lv_layer_t *layer, float x1, float y1, float x2, float y2, uint32_t color, int width = 1) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = lv_color_hex(color); d.width = width; d.round_start = d.round_end = width > 1;
    d.p1 = {lv_value_precise_t(x1), lv_value_precise_t(y1)}; d.p2 = {lv_value_precise_t(x2), lv_value_precise_t(y2)};
    lv_draw_line(layer, &d);
}
void rect(lv_layer_t *layer, int x1, int y1, int x2, int y2, uint32_t fill, uint32_t border) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(fill); d.radius = 3;
    d.border_color = lv_color_hex(border); d.border_width = 1;
    const lv_area_t a{lv_coord_t(x1), lv_coord_t(y1), lv_coord_t(x2), lv_coord_t(y2)};
    lv_draw_rect(layer, &d, &a);
}
// The scale's angle (degrees clockwise from vertical) at a fraction of full scale.
float angle(float fraction) { return (2 * fraction - 1) * FlutterView::HalfAngle; }
lv_point_precise_t polar(float degrees, float radius) {
    const float a = degrees * Degree;
    return {lv_value_precise_t(FlutterView::PivotX + std::sin(a) * radius), lv_value_precise_t(FlutterView::PivotY - std::cos(a) * radius)};
}
// `value` at `decimals`, then `suffix` ("+" first for a positive one with `sign`): the firmware's printf
// (newlib nano) has no %f, so numbers go through Decimal::fixed.
void number(char *out, size_t size, double value, unsigned decimals, const char *suffix = "", bool sign = false) {
    size_t used = 0;
    if (sign && value >= 0 && size > 1) out[used++] = '+';
    const size_t n = Decimal::fixed(value, decimals, out + used, size - used);
    if (!n) { std::snprintf(out, size, "%s", NoValue); return; }
    used += n;
    std::snprintf(out + used, size - used, "%s", suffix);
}
const char *weightingName(flutter::Weighting w) {
    return tr(w == flutter::Weighting::Weighted ? TextId::WfWeighted : TextId::WfUnweighted);
}
} // namespace

void FlutterView::percent(char *out, size_t size, float value, unsigned range) {
    const unsigned decimals = range + 1 >= RangeCount ? 2 : 3; // 4 %: hundredths; else thousandths.
    number(out, size, value, decimals);
}

void FlutterView::create(lv_obj_t *parent, const Theme &theme) {
    root_ = lv_obj_create(parent);
    lv_obj_remove_style_all(root_);
    lv_obj_set_pos(root_, 0, Top);
    lv_obj_set_size(root_, Width, Height);
    lv_obj_set_style_bg_opa(root_, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(root_, false);
    lv_obj_add_event_cb(root_, draw, LV_EVENT_DRAW_MAIN, this);
    colors(theme);
    lv_obj_set_hidden(root_, true);
}

void FlutterView::colors(const Theme &theme) {
    background_ = theme.background; foreground_ = theme.foreground; grid_ = theme.grid; panel_ = theme.panel;
    muted_ = theme.muted; accent_ = theme.accent; trace_ = theme.channel1; alert_ = theme.generator;
    if (root_) { lv_obj_set_style_bg_color(root_, lv_color_hex(background_), 0); lv_obj_invalidate(root_); }
}

bool FlutterView::peak(const FlutterViewData &data, float &out) {
    const auto &r = data.reading;
    if (!r.settled || (data.twoSigma && !r.twoSigma)) return false;
    out = data.twoSigma ? r.twoSigmaPercent : r.peakPercent[unsigned(data.weighting)];
    return true;
}

void FlutterView::show(const FlutterViewData &data) {
    if (!root_) return;
    const bool shown = visible();
    data_ = data;
    float shownPeak = 0;
    const float target = peak(data, shownPeak) ? shownPeak / Ranges[data.range % RangeCount] : 0;
    if (!shown) needle_.reset(target);
    needle_.target(target);
    lv_obj_set_hidden(root_, false);
    lv_obj_move_foreground(root_);
    lv_obj_invalidate(root_);
}

void FlutterView::service(uint32_t now) {
    if (!visible() || uint32_t(now - drawnAt_) < FrameMs) return;
    drawnAt_ = now;
    if (!needle_.step(now)) return;
    const lv_area_t face{lv_coord_t(FaceLeft), lv_coord_t(FaceTop), lv_coord_t(FaceRight), lv_coord_t(FaceBottom)};
    lv_obj_invalidate_area(root_, &face);
}

void FlutterView::draw(lv_event_t *event) {
    const auto &self = *static_cast<FlutterView *>(lv_event_get_user_data(event));
    auto *layer = lv_event_get_layer(event);
    self.dial(layer);
    self.readouts(layer);
    self.trend(layer);
}

// A moving-coil meter: the arc, five major ticks with 0, half and full scale numbered, the weighting
// under the arc, the needle from its hub (in the alert colour past full scale).
void FlutterView::dial(lv_layer_t *layer) const {
    rect(layer, FaceLeft, FaceTop, FaceRight, FaceBottom, panel_, grid_);
    lv_draw_arc_dsc_t arc;
    lv_draw_arc_dsc_init(&arc);
    arc.center = {PivotX, PivotY};
    arc.radius = Radius; arc.width = 2; arc.color = lv_color_hex(foreground_);
    arc.start_angle = 270 - HalfAngle; arc.end_angle = 270 + HalfAngle;
    lv_draw_arc(layer, &arc);
    arc.width = 3; arc.color = lv_color_hex(alert_); // Past full scale: the needle's peg zone.
    arc.start_angle = 270 + HalfAngle; arc.end_angle = 270 + HalfAngle + 4;
    lv_draw_arc(layer, &arc);
    const float range = Ranges[data_.range % RangeCount];
    for (unsigned i = 0; i <= 20; ++i) {
        const float a = angle(i / 20.f);
        const bool major = i % 5 == 0;
        const auto outer = polar(a, Radius - 1), inner = polar(a, Radius - (major ? 9 : 5));
        line(layer, inner.x, inner.y, outer.x, outer.y, major ? foreground_ : muted_, major ? 2 : 1);
    }
    for (unsigned i = 0; i <= 2; ++i) {
        char label[12];
        const float value = range * i / 2;
        if (i == 0) std::snprintf(label, sizeof label, "0");
        else number(label, sizeof label, value, value < .1f ? 2 : value < 1 ? 1 : 0);
        if (i == 1 && range == .1f) std::snprintf(label, sizeof label, ".05");
        const auto at = polar(angle(i / 2.f), Radius + 9);
        text(layer, label, int(at.x) - 20, int(at.y) - 7, 40, foreground_, 12, LV_TEXT_ALIGN_CENTER);
    }
    text(layer, "%", FaceRight - 22, FaceTop + 3, 18, muted_, 12, LV_TEXT_ALIGN_RIGHT);
    char caption[40];
    std::snprintf(caption, sizeof caption, "%s  %s", tr(TextId::ControlsPeak), weightingName(data_.weighting));
    text(layer, caption, PivotX - 70, PivotY - 34, 140, muted_, 12, LV_TEXT_ALIGN_CENTER);
    const float p = needle_.position();
    const auto tip = polar(angle(p), NeedleLength);
    line(layer, PivotX, PivotY, tip.x, tip.y, p > 1 ? alert_ : trace_, 2);
    lv_draw_rect_dsc_t hub;
    lv_draw_rect_dsc_init(&hub);
    hub.bg_color = lv_color_hex(foreground_); hub.radius = LV_RADIUS_CIRCLE;
    const lv_area_t h{PivotX - 4, PivotY - 4, PivotX + 4, PivotY + 4};
    lv_draw_rect(layer, &hub, &h);
}

// Frequency, drift, RMS and level, the peak in large digits, the status line.
void FlutterView::readouts(lv_layer_t *layer) const {
    const auto &r = data_.reading;
    const unsigned w = unsigned(data_.weighting);
    const int width = ColumnRight - ColumnLeft;
    char value[32];
    const auto row = [&](unsigned index, TextId name, const char *shown) {
        const int y = FaceTop + 2 + int(index) * RowHeight;
        text(layer, tr(name), ColumnLeft, y + 1, width / 2, muted_);
        text(layer, shown, ColumnLeft + width / 3, y, width - width / 3, foreground_, 14, LV_TEXT_ALIGN_RIGHT);
    };
    if (r.tone) number(value, sizeof value, r.hertz, 2, " Hz"); else std::snprintf(value, sizeof value, "%s", NoValue);
    row(0, TextId::Frequency, value);
    if (r.tone) number(value, sizeof value, r.driftPercent, 3, " %", true); else std::snprintf(value, sizeof value, "%s", NoValue);
    row(1, TextId::WfDrift, value);
    if (r.settled) { percent(value, sizeof value - 2, r.rmsPercent[w], data_.range); std::snprintf(value + std::strlen(value), 3, " %%"); }
    else std::snprintf(value, sizeof value, "%s", NoValue);
    row(2, TextId::MeasureRms, value);
    if (data_.levelVpp >= 0) {
        if (data_.levelVpp < 1) number(value, sizeof value, data_.levelVpp * 1000.0, 0, " mVpp");
        else number(value, sizeof value, data_.levelVpp, 2, " Vpp");
    }
    else std::snprintf(value, sizeof value, "%s", NoValue);
    row(3, TextId::Level, value);

    // Above the digits, with which peak it is: any language's words fit.
    char label[48];
    std::snprintf(label, sizeof label, "%s  %s", tr(TextId::ControlsPeak), tr(data_.twoSigma ? TextId::WfTwoSigma : TextId::WfPeakMax));
    text(layer, label, ColumnLeft, PeakLabel, width, muted_);
    float shown = 0;
    const bool have = peak(data_, shown);
    const bool over = have && shown > Ranges[data_.range % RangeCount];
    if (have) percent(value, sizeof value, shown, data_.range); else std::snprintf(value, sizeof value, "%s", NoValue);
    text(layer, value, ColumnLeft, PeakTop, width - 16, over ? alert_ : foreground_, 32, LV_TEXT_ALIGN_RIGHT);
    text(layer, "%", ColumnRight - 14, PeakTop + 14, 14, muted_, 14, LV_TEXT_ALIGN_RIGHT);

    char status[64];
    const char *tone = data_.tone == flutter::Tone::Hz3000 ? "3000 Hz" : "3150 Hz";
    if (*data_.status) std::snprintf(status, sizeof status, "%s", data_.status);
    else std::snprintf(status, sizeof status, "%s  |  %s  |  %s %s%%", tone, weightingName(data_.weighting),
                       tr(TextId::MeterRangeRow), data_.range == 0 ? "0.1" : data_.range == 1 ? "0.4" : data_.range == 2 ? "1" : "4");
    text(layer, status, 4, StatusY, Width - 8, *data_.status ? accent_ : muted_, 12, LV_TEXT_ALIGN_CENTER);
}

// The deviation over the last TrendBuckets x BucketSeconds: each bucket from its low to its high, clipped
// to +-range, around the zero line.
void FlutterView::trend(lv_layer_t *layer) const {
    rect(layer, TrendLeft, TrendTop, TrendRight, TrendBottom, background_, grid_);
    const float range = Ranges[data_.range % RangeCount];
    const float middle = (TrendTop + TrendBottom) / 2.f, half = (TrendBottom - TrendTop) / 2.f - 2;
    line(layer, TrendLeft + 1, middle, TrendRight - 1, middle, grid_);
    char label[12];
    number(label, sizeof label, range, range < 1 ? 1 : 0, "", true);
    text(layer, label, 2, TrendTop - 2, TrendLeft - 4, muted_, 12, LV_TEXT_ALIGN_RIGHT);
    text(layer, "0", 2, int(middle) - 7, TrendLeft - 4, muted_, 12, LV_TEXT_ALIGN_RIGHT);
    label[0] = '-';
    text(layer, label, 2, TrendBottom - 12, TrendLeft - 4, muted_, 12, LV_TEXT_ALIGN_RIGHT);
    if (*data_.detail) text(layer, data_.detail, TrendLeft + 4, TrendBottom - 15, TrendRight - TrendLeft - 8, muted_, 12, LV_TEXT_ALIGN_CENTER);
    const auto *m = data_.meter;
    if (!m || !data_.reading.tone) return;
    const unsigned n = m->trendCount();
    const float step = float(TrendRight - TrendLeft - 2) / flutter::Meter::TrendBuckets;
    const auto y = [&](float v) {
        const float f = v / range;
        return middle - (f > 1 ? 1 : f < -1 ? -1 : f) * half;
    };
    // The newest bucket at the right edge.
    const unsigned first = flutter::Meter::TrendBuckets - n;
    for (unsigned i = 0; i < n; ++i) {
        const auto b = m->trend(i);
        const float x = TrendLeft + 1 + (first + i + .5f) * step;
        float top = y(b.high), bottom = y(b.low);
        if (bottom - top < 1) bottom = top + 1;
        line(layer, x, top, x, bottom, trace_, 2);
    }
}
} // namespace openosc::ui
