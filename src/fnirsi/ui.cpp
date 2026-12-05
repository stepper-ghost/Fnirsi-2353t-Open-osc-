#include "openosc/fnirsi/ui.hpp"
#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/scope_tools.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "lvgl.h"

namespace openosc::fnirsi {
namespace {

constexpr unsigned DrawRows = 10;
constexpr int32_t ChartX = 42;
constexpr int32_t ChartY = 44;
constexpr int32_t ChartWidth = 270;
constexpr int32_t ChartHeight = 125;
// Keep the LVGL chart below its crowded-mode threshold. In crowded mode LVGL
// allocates larger shared and per-series line descriptors on each partial flush.
constexpr unsigned PlotBuckets = 240;
constexpr uint32_t DebounceMs = 25;
constexpr uint32_t PowerHoldMs = 1500;
constexpr uint32_t ScanMs = 2;
constexpr uint32_t Background = 0x101923;
constexpr uint32_t PlotBackground = 0x10161f;
constexpr uint32_t Grid = 0x354857;
constexpr uint32_t Text = 0xe9f1fb;
constexpr uint32_t Muted = 0xa2b4c6;
constexpr uint32_t Accent = 0x64d6ff;
constexpr uint32_t Yellow = 0xf6d640;
constexpr uint32_t Blue = 0x5ec6ff;

struct MenuEntry { const char* label; UiAction action; };
constexpr MenuEntry MenuItems[] = {
    {"FFT", UiAction::ToggleFft},
    {"Protocol decoder", UiAction::NextDecoder},
    {"Capture measurements", UiAction::RefreshScope},
    {"Store capture", UiAction::SaveCapture},
    {"Wi-Fi access point", UiAction::ToggleWifi},
    {"Bluetooth", UiAction::ToggleBle},
    {"Multimeter", UiAction::ToggleMeter},
    {"Signal generator", UiAction::ToggleGenerator},
};
constexpr unsigned MenuSize = sizeof(MenuItems) / sizeof(MenuItems[0]);

alignas(32) uint16_t drawBuffer[DisplayWidth * DrawRows];
lv_obj_t* scopePlot;
lv_obj_t* spectrumPlot;
lv_chart_series_t* scopeSeries[2][2];
lv_chart_series_t* spectrumSeries;
lv_obj_t* statusLine;
lv_obj_t* unitLine;
lv_obj_t* axisUpper;
lv_obj_t* axisCenter;
lv_obj_t* axisLower;
lv_obj_t* frameLine;
lv_obj_t* spectrumLine;
lv_obj_t* decodeLine;
lv_obj_t* measurementsLine[2];
lv_obj_t* triggerMarker;
lv_obj_t* storageLine;
lv_obj_t* radioLine;
lv_obj_t* instrumentLine;
lv_obj_t* menu;
lv_obj_t* menuRows[MenuSize];
unsigned menuIndex;
uint16_t candidateButtons;
uint16_t stableButtons;
uint32_t buttonsChangedAt;
uint32_t buttonsSampledAt;
uint32_t powerPressedAt;
bool inputInitialized;
bool powerDown;
int32_t spectrumLimit;
enum class Control { Timebase, View, Trigger };
Control control;
bool controlInScope = true;
bool fftVisible;
bool showMeasurements;
bool triggerVisible;
uint32_t shownSamples;
ScopeViewport viewport;
ScopeMeasurements measurements[2];
ScopeVoltageMeasurements voltageReadouts[2];

void flush(lv_display_t* display, const lv_area_t* area, uint8_t* pixels) {
    const auto width = static_cast<unsigned>(lv_area_get_width(area));
    const auto height = static_cast<unsigned>(lv_area_get_height(area));
    const auto stride = lv_draw_buf_width_to_stride(width, LV_COLOR_FORMAT_RGB565);
    setDisplayWindow(static_cast<unsigned>(area->x1), static_cast<unsigned>(area->y1), width, height);
    for (unsigned row = 0; row < height; ++row)
        writePixels(reinterpret_cast<const uint16_t*>(pixels + row * stride), width);
    lv_display_flush_ready(display);
}

void visible(lv_obj_t* object, bool show) {
    lv_obj_set_hidden(object, !show);
}

bool isVisible(lv_obj_t* object) {
    return !lv_obj_is_hidden(object);
}

void labelText(lv_obj_t* label, const char* text) {
    if (!text) text = "";
    if (std::strcmp(lv_label_get_text(label), text) != 0) lv_label_set_text(label, text);
}

lv_obj_t* label(lv_obj_t* parent, int32_t x, int32_t y, int32_t width,
               const char* text, uint32_t color = Text) {
    lv_obj_t* widget = lv_label_create(parent);
    lv_obj_set_pos(widget, x, y);
    lv_obj_set_width(widget, width);
    lv_obj_set_style_text_color(widget, lv_color_hex(color), 0);
    lv_label_set_long_mode(widget, LV_LABEL_LONG_MODE_CLIP);
    lv_label_set_text(widget, text);
    return widget;
}

lv_obj_t* chart(lv_obj_t* screen) {
    lv_obj_t* widget = lv_chart_create(screen);
    lv_obj_set_pos(widget, ChartX, ChartY);
    lv_obj_set_size(widget, ChartWidth, ChartHeight);
    lv_obj_set_style_bg_color(widget, lv_color_hex(PlotBackground), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(widget, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(widget, lv_color_hex(Grid), LV_PART_MAIN);
    lv_obj_set_style_border_width(widget, 1, LV_PART_MAIN);
    lv_obj_set_style_line_color(widget, lv_color_hex(Grid), LV_PART_MAIN);
    lv_obj_set_style_line_width(widget, 1, LV_PART_MAIN);
    lv_obj_set_style_pad_all(widget, 0, LV_PART_MAIN);
    lv_obj_set_style_line_width(widget, 1, LV_PART_ITEMS);
    lv_obj_set_style_size(widget, 0, 0, LV_PART_INDICATOR);
    lv_chart_set_type(widget, LV_CHART_TYPE_LINE);
    lv_chart_set_div_line_count(widget, 5, 9);
    return widget;
}

const char* captureStatus(DataStatus status) {
    switch (status) {
    case DataStatus::Ok: return "Acquiring";
    case DataStatus::Busy: return "Waiting for trigger";
    case DataStatus::NoData: return "Waiting for capture";
    case DataStatus::Uncalibrated: return "Uncalibrated";
    case DataStatus::Timeout: return "Capture timed out";
    case DataStatus::Unsupported: return "Setting unavailable";
    case DataStatus::InvalidArgument: return "Invalid setting";
    case DataStatus::NoSpace: return "Storage full";
    default: return "Capture error";
    }
}

void showMenuSelection() {
    for (unsigned i = 0; i < MenuSize; ++i) {
        lv_obj_set_style_text_color(menuRows[i], lv_color_hex(i == menuIndex ? Accent : Text), 0);
        lv_obj_set_style_bg_color(menuRows[i], lv_color_hex(Grid), 0);
        lv_obj_set_style_bg_opa(menuRows[i], i == menuIndex ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    }
}

UiAction menuAction(uint16_t pressed) {
    if (isPressed(pressed, Button::Menu) || isPressed(pressed, Button::Left)) {
        visible(menu, false);
    } else if (isPressed(pressed, Button::Up)) {
        menuIndex = (menuIndex + MenuSize - 1) % MenuSize;
        showMenuSelection();
    } else if (isPressed(pressed, Button::Down)) {
        menuIndex = (menuIndex + 1) % MenuSize;
        showMenuSelection();
    } else if (isPressed(pressed, Button::Select) || isPressed(pressed, Button::Right)) {
        visible(menu, false);
        const auto action = MenuItems[menuIndex].action;
        if (action == UiAction::RefreshScope) showMeasurements = !showMeasurements;
        return action;
    }
    return UiAction::None;
}

UiAction scopeAction(uint16_t pressed) {
    if (isPressed(pressed, Button::Menu)) {
        visible(menu, true);
        return UiAction::None;
    }
    if (isPressed(pressed, Button::RunStop)) return UiAction::ToggleHold;
    if (controlInScope && !fftVisible) {
        if (isPressed(pressed, Button::Auto)) {
            viewport.fit();
            control = Control::Timebase;
            return UiAction::RefreshScope;
        }
        if (isPressed(pressed, Button::Move)) {
            control = control == Control::View ? Control::Timebase : Control::View;
            return UiAction::None;
        }
        if (isPressed(pressed, Button::Trigger)) {
            control = control == Control::Trigger ? Control::Timebase : Control::Trigger;
            return UiAction::None;
        }
        if (control == Control::View) {
            if (isPressed(pressed, Button::Left) || isPressed(pressed, Button::Right)) {
                viewport.pan(shownSamples, isPressed(pressed, Button::Right));
                return UiAction::RefreshScope;
            }
            if (isPressed(pressed, Button::Up) || isPressed(pressed, Button::Down)) {
                viewport.zoom(shownSamples, isPressed(pressed, Button::Up));
                return UiAction::RefreshScope;
            }
        } else if (control == Control::Trigger) {
            if (isPressed(pressed, Button::Up)) return UiAction::TriggerLevelUp;
            if (isPressed(pressed, Button::Down)) return UiAction::TriggerLevelDown;
        }
    }
    if (isPressed(pressed, Button::Left)) return UiAction::TimebaseSlower;
    if (isPressed(pressed, Button::Right)) return UiAction::TimebaseFaster;
    if (isPressed(pressed, Button::Ch1)) return UiAction::SelectCh1;
    if (isPressed(pressed, Button::Ch2)) return UiAction::SelectCh2;
    if (isPressed(pressed, Button::Parameter)) return UiAction::ToggleFft;
    if (isPressed(pressed, Button::Select)) return UiAction::NextDecoder;
    if (isPressed(pressed, Button::Save)) return UiAction::SaveCapture;
    return UiAction::None;
}

// Show a rounded tenths-of-Hz value without a float printf dependency.
void formatHertz(char* output, size_t capacity, double hz) {
    const double tenths = hz >= 0 ? std::min(hz * 10 + 0.5, 4294967295.0) : 0;
    const auto tenth = static_cast<unsigned long>(tenths);
    std::snprintf(output, capacity, "%lu.%lu Hz", tenth / 10, tenth % 10);
}

void formatCode(char* output, size_t capacity, double code) {
    const auto tenths = static_cast<unsigned>(std::abs(code) * 10 + 0.5);
    std::snprintf(output, capacity, "%s%u.%u", code < 0 && tenths ? "-" : "", tenths / 10, tenths % 10);
}

void formatVoltage(char* output, size_t capacity, double volts) {
    const double millivolts = std::abs(volts) * 1000 + 0.5;
    if (millivolts >= 100000000) {
        std::snprintf(output, capacity, "#");
        return;
    }
    const auto magnitude = static_cast<unsigned long>(millivolts);
    std::snprintf(output, capacity, "%s%lu.%03lu", volts < 0 && magnitude ? "-" : "",
                  magnitude / 1000, magnitude % 1000);
}

void updateMeasurements(unsigned channel) {
    const auto& data = measurements[channel];
    if (!data.samples) {
        labelText(measurementsLine[0], "Measurements waiting for capture");
        labelText(measurementsLine[1], "");
        return;
    }
    char text[64];
    const auto& volts = voltageReadouts[channel];
    if (volts.valid) {
        char low[12], high[12], pp[12], mean[12], rms[12];
        formatVoltage(low, sizeof(low), volts.minimum);
        formatVoltage(high, sizeof(high), volts.maximum);
        formatVoltage(pp, sizeof(pp), volts.peakToPeak());
        std::snprintf(text, sizeof(text), "CH%u  Min %s  Max %s  P-P %s V", channel + 1, low, high, pp);
        labelText(measurementsLine[0], text);
        formatVoltage(mean, sizeof(mean), volts.mean);
        formatVoltage(rms, sizeof(rms), volts.rms);
        std::snprintf(text, sizeof(text), "Mean %s  RMS %s V (user cal)", mean, rms);
        labelText(measurementsLine[1], text);
        return;
    }
    std::snprintf(text, sizeof(text), "CH%u  Min %d  Max %d  P-P %u", channel + 1,
                  int(data.minimum), int(data.maximum), unsigned(data.peakToPeak()));
    labelText(measurementsLine[0], text);
    char mean[12], rms[12];
    formatCode(mean, sizeof(mean), data.mean);
    formatCode(rms, sizeof(rms), data.rms);
    std::snprintf(text, sizeof(text), "Mean %s  RMS %s ADC codes", mean, rms);
    labelText(measurementsLine[1], text);
}

} // namespace

bool initializeUi() {
    lv_init();
    lv_tick_set_cb(milliseconds);
    lv_display_t* display = lv_display_create(DisplayWidth, DisplayHeight);
    if (!display) return false;
    lv_display_set_color_format(display, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(display, drawBuffer, nullptr, sizeof(drawBuffer), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(display, flush);

    lv_obj_t* screen = lv_display_get_screen_active(display);
    lv_obj_set_scrollable(screen, false);
    lv_obj_set_style_bg_color(screen, lv_color_hex(Background), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    label(screen, 8, 4, 150, "OpenOSC   2C53T", Accent);
    statusLine = label(screen, 165, 4, 147, "Waiting for capture");
    lv_obj_set_style_text_align(statusLine, LV_TEXT_ALIGN_RIGHT, 0);
    unitLine = label(screen, 8, 23, 303, "Signed ADC codes", Muted);
    axisUpper = label(screen, 4, 43, 35, "127", Muted);
    axisCenter = label(screen, 4, 99, 35, "0", Muted);
    axisLower = label(screen, 4, 151, 35, "-128", Muted);
    scopePlot = chart(screen);
    lv_chart_set_axis_range(scopePlot, LV_CHART_AXIS_PRIMARY_Y, -128, 127);
    for (unsigned channel = 0; channel < 2; ++channel) {
        const auto color = lv_color_hex(channel == 0 ? Yellow : Blue);
        for (auto& series : scopeSeries[channel])
            series = lv_chart_add_series(scopePlot, color, LV_CHART_AXIS_PRIMARY_Y);
    }
    spectrumPlot = chart(screen);
    spectrumSeries = lv_chart_add_series(spectrumPlot, lv_color_hex(Accent), LV_CHART_AXIS_PRIMARY_Y);
    visible(spectrumPlot, false);
    triggerMarker = lv_obj_create(screen);
    lv_obj_remove_style_all(triggerMarker);
    lv_obj_set_size(triggerMarker, 1, ChartHeight - 2);
    lv_obj_set_clickable(triggerMarker, false);
    lv_obj_set_style_bg_color(triggerMarker, lv_color_hex(Accent), 0);
    lv_obj_set_style_bg_opa(triggerMarker, LV_OPA_80, 0);
    visible(triggerMarker, false);
    frameLine = label(screen, 8, 172, 304, "", Muted);
    spectrumLine = label(screen, 8, 172, 304, "", Muted);
    visible(spectrumLine, false);
    decodeLine = label(screen, 8, 190, 304, "", Text);
    for (unsigned i = 0; i < 2; ++i) {
        measurementsLine[i] = label(screen, 8, 172 + int32_t(i) * 18, 304, "");
        visible(measurementsLine[i], false);
    }
    storageLine = label(screen, 8, 208, 304, "", Muted);
    radioLine = label(screen, 8, 224, 304, "", Muted);
    instrumentLine = label(screen, 8, 92, 304, "", Text);
    lv_obj_set_style_text_align(instrumentLine, LV_TEXT_ALIGN_CENTER, 0);
    visible(instrumentLine, false);

    menu = lv_obj_create(screen);
    lv_obj_set_pos(menu, 42, 19);
    lv_obj_set_size(menu, 236, 201);
    lv_obj_set_scrollable(menu, false);
    lv_obj_set_style_pad_all(menu, 0, 0);
    lv_obj_set_style_bg_color(menu, lv_color_hex(Background), 0);
    lv_obj_set_style_bg_opa(menu, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(menu, lv_color_hex(Grid), 0);
    lv_obj_set_style_border_width(menu, 1, 0);
    label(menu, 10, 7, 210, "Options", Accent);
    for (unsigned i = 0; i < MenuSize; ++i)
        menuRows[i] = label(menu, 10, 27 + static_cast<int32_t>(i) * 18, 214, MenuItems[i].label);
    label(menu, 10, 176, 215, "SELECT  Apply     MENU  Back", Muted);
    showMenuSelection();
    visible(menu, false);
    return true;
}

UiAction serviceUi(uint32_t now) {
    if (!scopePlot) return UiAction::None;
    lv_timer_handler();
    if (inputInitialized && now - buttonsSampledAt < ScanMs) return UiAction::None;
    buttonsSampledAt = now;
    const uint16_t raw = buttons();
    if (!inputInitialized) {
        inputInitialized = true;
        candidateButtons = stableButtons = raw;
        return UiAction::None;
    }
    if (raw != candidateButtons) {
        candidateButtons = raw;
        buttonsChangedAt = now;
    }
    if (powerDown && isPressed(raw, Button::Power) && now - powerPressedAt >= PowerHoldMs) {
        powerDown = false;
        return UiAction::PowerOff;
    }
    if (candidateButtons == stableButtons || now - buttonsChangedAt < DebounceMs)
        return UiAction::None;

    const auto pressed = static_cast<uint16_t>(candidateButtons & ~stableButtons);
    stableButtons = candidateButtons;
    if (isPressed(pressed, Button::Power)) {
        powerPressedAt = now;
        powerDown = true;
    }
    if (!isPressed(stableButtons, Button::Power)) powerDown = false;
    return isVisible(menu) ? menuAction(pressed) : scopeAction(pressed);
}

void showFrame(const scope::FrameView& frame) {
    if (!scopePlot || !frame.valid()) return;
    const auto& meta = frame.metadata();
    shownSamples = meta.samples;
    const auto window = viewport.window(shownSamples);
    const unsigned count = std::min<unsigned>(window.count, PlotBuckets);
    lv_chart_set_point_count(scopePlot, std::max(count, 2U));
    for (unsigned i = 0; i < 2; ++i) {
        const auto channel = static_cast<scope::Channel>(i);
        if (showMeasurements) {
            measurements[i] = readScopeMeasurements(frame, channel);
            voltageReadouts[i] = scopeVoltages(measurements[i], meta.channels[i]);
        }
        lv_chart_hide_series(scopePlot, scopeSeries[i][0], !meta.channels[i].enabled);
        lv_chart_hide_series(scopePlot, scopeSeries[i][1], !meta.channels[i].enabled || count == window.count);
        if (!meta.channels[i].enabled) continue;
        auto* lower = lv_chart_get_series_y_array(scopePlot, scopeSeries[i][0]);
        auto* upper = lv_chart_get_series_y_array(scopePlot, scopeSeries[i][1]);
        auto cursor = frame.cursor(channel, window.first);
        uint32_t first = 0;
        for (unsigned bucket = 0; bucket < count; ++bucket) {
            const uint32_t end = (bucket + 1U) * window.count / count;
            int16_t minimum = INT16_MAX;
            int16_t maximum = INT16_MIN;
            const uint32_t read = cursor.run(end - first, [&](int16_t code) {
                minimum = std::min(minimum, code);
                maximum = std::max(maximum, code);
            });
            lower[bucket] = read ? minimum : LV_CHART_POINT_NONE;
            upper[bucket] = read ? maximum : LV_CHART_POINT_NONE;
            first = end;
        }
        if (count == 1) lower[1] = LV_CHART_POINT_NONE;
    }
    lv_chart_refresh(scopePlot);
    triggerVisible = meta.triggered && window.contains(meta.triggerIndex);
    if (triggerVisible) {
        const int32_t x = ChartX + 1 + int32_t((meta.triggerIndex - window.first) * (ChartWidth - 3)
                                             / std::max(uint32_t(1), window.count - 1));
        lv_obj_set_pos(triggerMarker, x, ChartY + 1);
    }

    char text[64];
    if (viewport.magnification() > 1) {
        std::snprintf(text, sizeof(text), "%ux  |  points %lu-%lu of %lu", viewport.magnification(),
                      static_cast<unsigned long>(window.first + 1),
                      static_cast<unsigned long>(window.first + window.count),
                      static_cast<unsigned long>(shownSamples));
    } else if (meta.timingVerified && meta.samplesPerSecond.valid()) {
        char rate[30];
        formatHertz(rate, sizeof(rate), meta.samplesPerSecond.value());
        std::snprintf(text, sizeof(text), "%lu points  |  %s sample rate",
                      static_cast<unsigned long>(meta.samples), rate);
    } else {
        std::snprintf(text, sizeof(text), "%lu points  |  timing unverified",
                      static_cast<unsigned long>(meta.samples));
    }
    labelText(frameLine, text);
}

void showSpectrum(const scope::SpectrumStorage& spectrum) {
    if (!spectrumPlot) return;
    const auto& result = spectrum.result;
    if (!result.valid || !result.bins) {
        spectrumLimit = 0;
        lv_chart_set_point_count(spectrumPlot, 2);
        lv_chart_set_all_values(spectrumPlot, spectrumSeries, LV_CHART_POINT_NONE);
        labelText(spectrumLine, "FFT waiting for a valid capture");
        return;
    }

    const auto toMilliCodes = [](float codes) {
        return codes >= 0 ? static_cast<int32_t>(std::min(codes * 1000.0f + 0.5f, 250000.0f)) : 0;
    };
    const int32_t maxCodes = std::max<int32_t>(1, (toMilliCodes(result.maximum) + 999) / 1000);
    spectrumLimit = maxCodes;
    lv_chart_set_axis_range(spectrumPlot, LV_CHART_AXIS_PRIMARY_Y, 0, maxCodes * 1000);
    const unsigned bins = std::min<unsigned>(result.bins, scope::SpectrumStorage::Capacity / 2 + 1);
    const unsigned count = std::min(bins, PlotBuckets);
    lv_chart_set_point_count(spectrumPlot, count);
    auto* values = lv_chart_get_series_y_array(spectrumPlot, spectrumSeries);
    unsigned first = 0;
    for (unsigned i = 0; i < count; ++i) {
        const unsigned end = (i + 1U) * bins / count;
        int32_t maximum = 0;
        while (first < end) maximum = std::max(maximum, toMilliCodes(spectrum.amplitude[first++]));
        values[i] = maximum;
    }
    lv_chart_refresh(spectrumPlot);
    char text[64];
    if (result.binHz > 0) {
        char spacing[24];
        formatHertz(spacing, sizeof(spacing), result.binHz);
        if (result.hasPeak) {
            char peak[24];
            formatHertz(peak, sizeof(peak), result.peakHz);
            std::snprintf(text, sizeof(text), "Peak %s  |  %s/bin", peak, spacing);
        } else {
            std::snprintf(text, sizeof(text), "%s/bin", spacing);
        }
    } else if (result.hasPeak) {
        std::snprintf(text, sizeof(text), "Peak bin %u  |  timing unverified", result.peakBin);
    } else {
        std::snprintf(text, sizeof(text), "%u bins  |  timing unverified", bins);
    }
    labelText(spectrumLine, text);
}

void clearUiRecord() {
    if (!scopePlot) return;
    for (const auto& channel : scopeSeries)
        for (auto* series : channel) lv_chart_set_all_values(scopePlot, series, LV_CHART_POINT_NONE);
    lv_chart_set_all_values(spectrumPlot, spectrumSeries, LV_CHART_POINT_NONE);
    labelText(frameLine, "");
    labelText(spectrumLine, "FFT waiting for a valid capture");
    labelText(decodeLine, "");
    for (auto& value : measurements) value = {};
    for (auto& value : voltageReadouts) value = {};
    triggerVisible = false;
    shownSamples = 0;
    spectrumLimit = 0;
}

void showDecode(const char* summary) {
    if (decodeLine) labelText(decodeLine, summary);
}

void showUiStatus(const UiStatus& status) {
    if (!scopePlot) return;
    labelText(statusLine, status.held ? "HOLD" : captureStatus(status.acquisition));
    const bool scope = status.instrument == nullptr;
    controlInScope = scope;
    fftVisible = status.fft;
    const bool showTrace = scope && !status.fft;
    const bool showReadouts = showTrace && showMeasurements;
    const unsigned active = status.selectedChannel < 2 ? status.selectedChannel : 0;
    visible(scopePlot, scope && !status.fft);
    visible(spectrumPlot, scope && status.fft);
    visible(triggerMarker, showTrace && triggerVisible);
    visible(frameLine, showTrace && !showReadouts);
    visible(spectrumLine, scope && status.fft);
    visible(decodeLine, scope && !showReadouts);
    for (auto* line : measurementsLine) visible(line, showReadouts);
    if (showReadouts) updateMeasurements(active);
    visible(axisUpper, scope);
    visible(axisCenter, scope);
    visible(axisLower, scope);
    visible(instrumentLine, !scope);
    if (!scope) labelText(instrumentLine, status.reading);
    if (scope && status.fft && spectrumLimit) {
        char upper[12], center[12];
        std::snprintf(upper, sizeof(upper), "%ld", static_cast<long>(spectrumLimit));
        std::snprintf(center, sizeof(center), "%ld.%d",
                      static_cast<long>(spectrumLimit / 2), spectrumLimit % 2 ? 5 : 0);
        labelText(axisUpper, upper);
        labelText(axisCenter, center);
    } else {
        labelText(axisUpper, status.fft ? "" : "127");
        labelText(axisCenter, status.fft ? "" : "0");
    }
    labelText(axisLower, status.fft ? "0" : "-128");
    char unit[64];
    if (!scope) std::snprintf(unit, sizeof(unit), "%s", status.instrument);
    else if (status.fft) std::snprintf(unit, sizeof(unit), "CH%u FFT amplitude (ADC codes)", active + 1);
    else if (control == Control::View) std::snprintf(unit, sizeof(unit), "View  |  Left/Right pan  |  Up/Down zoom");
    else if (control == Control::Trigger && status.triggerLevelKnown)
        std::snprintf(unit, sizeof(unit), "CH1 trigger %d ADC codes  |  Up/Down", int(status.triggerLevel));
    else if (control == Control::Trigger)
        std::snprintf(unit, sizeof(unit), "CH1 trigger  |  Up/Down adjusts level");
    else if (status.decoder && *status.decoder)
        std::snprintf(unit, sizeof(unit), "CH%u selected  |  ADC codes  |  %s", active + 1, status.decoder);
    else std::snprintf(unit, sizeof(unit), "CH%u selected  |  ADC codes", active + 1);
    labelText(unitLine, unit);
    labelText(storageLine, status.detail ? status.detail : status.storage);
    labelText(radioLine, status.wireless);
}

} // namespace openosc::fnirsi
