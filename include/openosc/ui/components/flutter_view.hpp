#pragma once
#include "openosc/measurement/wow_flutter.hpp"
#include "openosc/settings/theme.hpp"
#include "openosc/ui/components/needle_motion.hpp"
#include "lvgl.h"

namespace openosc::ui {
// The wow and flutter meter (application/flutter.cpp) between the status bar and the soft keys, as an
// analog instrument: a moving-coil panel meter of the peak (2-sigma or the largest: FlutterViewData::twoSigma; 0 to the range, NeedleMotion's inertia, pegged
// right past full scale), the frequency, drift, RMS and the tone's level beside it, the peak in large
// digits, a status line, and the trend of the deviation (the meter's buckets, low to high) over +-range.
struct FlutterViewData {
    flutter::Reading reading;
    flutter::Tone tone = flutter::Tone::Hz3150;
    flutter::Weighting weighting = flutter::Weighting::Weighted;
    uint8_t range = 1;              // Index into FlutterView::Ranges.
    bool twoSigma = true;           // The peak shown (needle and digits): 2-sigma, or the largest deviation.
    float levelVpp = -1;            // CH1's peak to peak (V); negative: unknown.
    const flutter::Meter *meter = nullptr; // Its trend.
    const char *status = "";        // Why there is no reading yet ("" with a reading).
    const char *detail = "";        // Diagnostics until a reading, in the trend's box (not translated).
};
class FlutterView {
public:
    static constexpr float Ranges[] = {0.1f, 0.4f, 1.0f, 4.0f}; // Percent full scale.
    static constexpr unsigned RangeCount = sizeof Ranges / sizeof *Ranges;
    static constexpr int Top = 20, Height = 188, Width = 320;
    // The dial's face and pivot (the screen's coordinates).
    static constexpr int FaceLeft = 4, FaceTop = 22, FaceRight = 160, FaceBottom = 122;
    static constexpr int PivotX = 82, PivotY = 118, Radius = 80, HalfAngle = 48, NeedleLength = 72;
    // The readouts on the right, the status line, the trend.
    static constexpr int ColumnLeft = 168, ColumnRight = 316, RowHeight = 18, PeakLabel = 96, PeakTop = 106;
    static constexpr int StatusY = 140, TrendLeft = 40, TrendRight = 316, TrendTop = 158, TrendBottom = 206;
    static constexpr uint32_t FrameMs = 13;

    void create(lv_obj_t *parent, const Theme &theme);
    void clear() { if (root_) lv_obj_delete(root_); root_ = nullptr; }
    void colors(const Theme &theme);
    void show(const FlutterViewData &data);
    void hide() { if (root_) lv_obj_set_hidden(root_, true); }
    bool visible() const { return root_ && !lv_obj_is_hidden(root_); }
    const FlutterViewData &data() const { return data_; }
    // Moves the needle by the real elapsed time; redraws only the dial, at most once per FrameMs.
    void service(uint32_t now);
    // "0.052" for a percentage at the range's resolution (tests).
    static void percent(char *out, size_t size, float value, unsigned range);
    // The peak `data` shows, in percent: false while it has none.
    static bool peak(const FlutterViewData &data, float &out);

private:
    lv_obj_t *root_ = nullptr;
    FlutterViewData data_;
    NeedleMotion needle_;
    uint32_t drawnAt_ = 0;
    uint32_t background_ = 0, foreground_ = 0, grid_ = 0, panel_ = 0, muted_ = 0, accent_ = 0, trace_ = 0, alert_ = 0;
    static void draw(lv_event_t *event);
    // Each part its own frame (noinline): one chain of their buffers on the stack at a time.
    [[gnu::noinline]] void dial(lv_layer_t *layer) const;
    [[gnu::noinline]] void readouts(lv_layer_t *layer) const;
    [[gnu::noinline]] void trend(lv_layer_t *layer) const;
};
FlutterView &flutterView(); // The firmware's one view, built on first use.
} // namespace openosc::ui
