#include "openosc/fnirsi/ui.hpp"
#include "openosc/acquisition/bode.hpp"
#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/measurement.hpp"
#include "openosc/fnirsi/scope_tools.hpp"
#include "openosc/ui/components/bode_view.hpp"
#include "openosc/ui/components/decode_table.hpp"
#include "openosc/ui/components/generator_preview.hpp"
#include "openosc/ui/components/menu_row.hpp"
#include "openosc/ui/components/meter_reading.hpp"
#include "openosc/ui/components/meter_summary.hpp"
#include "openosc/ui/components/meter_trend.hpp"
#include "openosc/ui/components/parameter_bar.hpp"
#include "openosc/ui/format/meter.hpp"
#include "openosc/ui/scope/format.hpp"
#include "openosc/ui/waveform.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "lvgl.h"

namespace openosc::fnirsi {
UiMemory uiMemory() {
    lv_mem_monitor_t memory{};
    lv_mem_monitor(&memory);
    return {uint32_t(memory.free_size), uint32_t(memory.free_biggest_size), uint32_t(memory.max_used)};
}

namespace {

constexpr unsigned DrawRows = 6;
constexpr int32_t ChartY = 36;
constexpr int32_t ChartHeight = 133;
static_assert(plot::PlotFrame::plotHeight(ChartHeight) <= int(plot::MaximumHeight));
constexpr uint32_t DebounceMs = 25;
constexpr uint32_t PowerHoldMs = 1500;
constexpr uint32_t ScanMs = 2;
constexpr uint32_t Background = 0x101923;
constexpr uint32_t PlotBackground = 0x10161f;
constexpr uint32_t Grid = 0x354857;
constexpr uint32_t Text = 0xe9f1fb;
constexpr uint32_t Muted = 0xa2b4c6;
constexpr uint32_t Accent = 0x64d6ff;
constexpr uint32_t GeneratorAccent = 0xfb923c;

struct MenuEntry { const char* label; UiAction action; };
constexpr MenuEntry MenuItems[] = {
    {"Scope display", UiAction::None},
    {"Scope inputs", UiAction::None},
    {"FFT", UiAction::ToggleFft},
    {"Protocol decoder", UiAction::NextDecoder},
    {"Decoder results", UiAction::None},
    {"Capture measurements", UiAction::RefreshScope},
    {"Store capture", UiAction::SaveCapture},
    {"Recall last", UiAction::RecallCapture},
    {"Bode sweep", UiAction::BodeToggle},
    {"Wi-Fi access point", UiAction::ToggleWifi},
    {"Bluetooth", UiAction::ToggleBle},
    {"Multimeter", UiAction::ToggleMeter},
    {"Signal generator", UiAction::ToggleGenerator},
    {"Backlight", UiAction::BacklightStep},
};
constexpr unsigned MenuSize = sizeof(MenuItems) / sizeof(MenuItems[0]);
enum class MenuPage { Root, Display, Input };
enum class DisplayRow { View, FftLayout, Trace, Grid, Math, Window, FftScale, Persistence, Cursor, Reference, Count };
constexpr MenuEntry InputItems[] = {
    {"Input range", UiAction::RangeUp},
    {"Coupling", UiAction::ToggleCoupling},
    {"Trigger mode", UiAction::NextTriggerMode},
    {"Trigger slope", UiAction::NextTriggerSlope},
};
constexpr unsigned InputSize = sizeof(InputItems) / sizeof(InputItems[0]);
constexpr unsigned VisibleRows = 8;
constexpr ui::DecoderTableRows DecodeRows{true, 11};
static_assert(ChartY + DecodeRows.height() <= 208);

alignas(32) uint16_t drawBuffer[DisplayWidth * DrawRows];
lv_obj_t* scopePlot;
WaveformWidget* waveform;
plot::Options viewOptions;
bool viewDirty = true;
bool xyView;
bool spectrumOverlay;
lv_obj_t* statusLine;
lv_obj_t* unitLine;
lv_obj_t* frameLine;
lv_obj_t* decodeLine;
ui::DecodeTable decodeTable;
bool decodeViewer, decodeDetail, decodeMoreDetail;
unsigned decodeSelected, decodeCount, decodeDetailLine;
lv_obj_t* measurementsLine[2];
lv_obj_t* storageLine;
lv_obj_t* radioLine;
lv_obj_t* instrumentLine;
lv_obj_t* meterPanel;
lv_obj_t* meterValue;
lv_obj_t* meterUnit;
ui::MeterLook meterLook;
ui::MeterSummary meterSummary;
ui::MeterTrend meterTrend;
dmm::TemperatureAxis meterTemperatureAxis;
ui::ReadingFonts meterFonts;
bool meterControls, showMeterTrend, meterRedraw;
uint32_t lastMeterDraw;
lv_obj_t* generatorPanel;
lv_obj_t* generatorRate;
lv_obj_t* generatorApplied;
ui::BodeView bodeView;
scope::BodeResults bodeAnalysis;
scope::BodeCursor bodeCursor[2];
enum class BodePage { Both, Gain, Phase, Table, Results, Count };
BodePage bodePage;
bool bodeSecond, bodeDirty = true;
uint32_t shownBodeRevision;
char bodeHeading[36];
ui::GeneratorPreview generatorPreview;
ui::ParameterBar generatorFields;
enum class GeneratorField { Frequency, Duty, Level };
GeneratorField generatorField;
bool generatorControls, generatorHasDuty, generatorHasLevel;
bool generatorRedraw;
uint32_t lastGeneratorDraw;
lv_obj_t* menu;
lv_obj_t* menuTitle;
ui::MenuRow menuRows[VisibleRows];
ui::MenuPalette menuPalette;
unsigned menuIndex;
MenuPage menuPage;
unsigned activeChannel;
unsigned shownBrightness;
AcquisitionSettings menuInputs;
uint16_t candidateButtons;
uint16_t stableButtons;
uint32_t buttonsChangedAt;
uint32_t buttonsSampledAt;
uint32_t powerPressedAt;
bool inputInitialized;
bool powerDown;
enum class Control { Timebase, View, Trigger, Cursor };
Control control;
bool controlInScope = true;
bool fftVisible;
bool showMeasurements;
bool timeCursor;
bool secondCursor;
uint32_t shownSamples;
ScopeViewport viewport;
ScopeMeasurements measurements[2];
ScopeVoltageMeasurements voltageReadouts[2];
bool triggerKnown;
int16_t shownTrigger;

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

lv_obj_t* instrumentContainer(lv_obj_t* parent, int x, int y, int width, int height) {
    auto* panel = lv_obj_create(parent);
    lv_obj_remove_style_all(panel);
    lv_obj_set_pos(panel, x, y);
    lv_obj_set_size(panel, width, height);
    lv_obj_set_scrollable(panel, false);
    return panel;
}

void createMeterPanel(lv_obj_t* screen, Theme theme) {
    theme.background = Background;
    theme.muted = Muted;
    theme.accent = Accent;
    meterLook = ui::MeterStyles::look(ui::MeterStyles::Dark, ui::MeterStyles::Ibm, MeterAppearance(), theme, Accent);
    meterFonts = ui::MeterStyles::reading(ui::MeterStyles::Ibm, 56);
    meterPanel = instrumentContainer(screen, 0, 35, DisplayWidth, 172);
    meterValue = ui::Elements::label(meterPanel, "");
    meterUnit = ui::Elements::label(meterPanel, "");
    lv_obj_set_style_text_font(meterUnit, ui::Elements::font(24), 0);
    ui::Elements::textColor(meterUnit, meterLook.color(MeterRole::Unit));
    auto* summary = instrumentContainer(meterPanel, 12, 88, ui::MeterSummary::Width, ui::MeterSummary::Height);
    meterSummary.create(summary, meterPanel, meterPanel);
    meterSummary.palette(meterLook);
    meterSummary.metaRow(0, 27, 13, 308);
    meterSummary.secondaryRow(12, 308, 74, true);
    meterTrend.create(summary, theme);
    meterTrend.palette(meterLook);
    meterTrend.visible(false);
    visible(meterPanel, false);
}

void updateMeterPanel(const UiStatus& status) {
    const uint32_t now = lv_tick_get();
    if (!meterRedraw && now - lastMeterDraw < 80) return;
    lastMeterDraw = now;
    meterRedraw = false;
    const auto& shown = *status.meter;
    const auto state = ui::MeterText::state(shown);
    const bool relative = status.meterRelative && status.meterRelative->matches(shown);
    const double reference = relative ? status.meterRelative->reference().si : 0;
    const auto hold = status.meterHoldMode && *status.meterHoldMode ? status.meterHoldMode
        : status.meterHeld ? "HOLD" : state == DataStatus::Ok ? "LIVE"
        : state == DataStatus::Busy ? "Waiting" : ui::MeterText::caption(state);
    char mode[32];
    std::snprintf(mode, sizeof(mode), "%s%s", hold, relative || shown.peerRelative ? " REL" : "");
    labelText(statusLine, mode);
    char digits[32];
    const char* unit = "";
    if (!ui::MeterText::shown(shown, status.meterRelative, digits, sizeof(digits), unit))
        std::snprintf(digits, sizeof(digits), "----.--");
    const bool overload = state == DataStatus::Overload;
    labelText(meterUnit, overload ? "" : unit);
    ui::Elements::textColor(meterValue,
        ui::MeterText::alert(state) ? meterLook.palette.alert : meterLook.color(MeterRole::Reading));
    const lv_area_t box{8, 24, 311, 77};
    ui::MeterReading::showRow(meterValue, meterUnit, digits, meterFonts, box, box,
                              ui::MeterReading::UnitPlacement::CentredRow, 8, overload);
    const bool trend = showMeterTrend && status.meterHistory;
    const auto quantity = shown.primary.quantity;
    // The packet provides counts, but the diode and capacitance full scales remain unverified.
    const bool showBar = !trend && quantity != Quantity::Unknown && quantity != Quantity::Capacitance
        && dmm::functionKind(shown.kind) != dmm::Kind::Diode;
    meterSummary.statisticsRows(!trend);
    meterSummary.bar(showBar);
    meterSummary.update(shown, trend ? nullptr : status.meterStatistics, meterLook.color(MeterRole::Mode),
                        reference, relative, shown.peerRelative, nullptr, state == DataStatus::Ok ? unit : nullptr);
    if (showBar)
        meterSummary.bar(shown, state, meterLook.color(MeterRole::Bar), status.meterRelative, &meterTemperatureAxis);
    if (trend)
        meterTrend.update(status.meterHistory, status.meterTrendTimeUs, quantity,
                          reference, relative, shown.peerRelative, shown.unit);
    meterTrend.visible(trend);
}

void createGeneratorPanel(lv_obj_t* screen) {
    generatorPanel = instrumentContainer(screen, 0, 35, DisplayWidth, 171);
    generatorRate = label(generatorPanel, 8, 0, 304, "");
    lv_obj_set_style_text_font(generatorRate, ui::Elements::font(32), 0);
    lv_obj_set_style_text_align(generatorRate, LV_TEXT_ALIGN_CENTER, 0);
    generatorApplied = label(generatorPanel, 8, 40, 304, "", Muted);
    lv_obj_set_style_text_align(generatorApplied, LV_TEXT_ALIGN_CENTER, 0);
    auto* preview = generatorPreview.create(generatorPanel);
    lv_obj_set_pos(preview, 12, 57);
    lv_obj_set_size(preview, 296, 72);
    auto* fields = generatorFields.create(generatorPanel);
    lv_obj_set_pos(fields, 3, 134);
    lv_obj_set_size(fields, 314, 35);
    ElementStyle cardStyle;
    cardStyle.color = Accent;
    Theme theme;
    theme.background = Background;
    theme.foreground = Text;
    theme.grid = Grid;
    theme.muted = Muted;
    theme.accent = Accent;
    generatorFields.palette(theme, cardStyle);
    lv_obj_move_foreground(menu);
}

void updateGeneratorPanel(const generator::Snapshot& snapshot) {
    const uint32_t now = lv_tick_get();
    if (!generatorRedraw && now - lastGeneratorDraw < 50) return;
    lastGeneratorDraw = now;
    generatorRedraw = false;
    const auto& settings = snapshot.requested;
    const bool arbitrary = settings.arbitrary();
    generatorHasDuty = settings.shape == generator::Shape::Square;
    generatorHasLevel = !arbitrary;
    if ((generatorField == GeneratorField::Duty && !generatorHasDuty) ||
        (generatorField == GeneratorField::Level && !generatorHasLevel)) generatorField = GeneratorField::Frequency;
    const auto fault = generator::faultText(snapshot.fault);
    labelText(statusLine, snapshot.status == DataStatus::HardwareError && fault != i18n::TextId::Count
        ? i18n::tr(fault) : snapshot.status == DataStatus::Busy ? "Starting"
        : snapshot.enabled ? "OUTPUT ON" : snapshot.status == DataStatus::NoData || snapshot.status == DataStatus::Ok
        ? "OUTPUT OFF" : "Output unavailable");
    const double setRate = arbitrary ? (snapshot.arbitraryPoints ? double(settings.arbitrarySamplesPerSecond) / snapshot.arbitraryPoints : 0)
        : settings.frequencyHz.value();
    char rate[30] = "--", actual[27] = "--", detail[72];
    if (setRate > 0) plot::Format::quantity(setRate, "Hz", rate, sizeof rate, 5);
    labelText(generatorRate, rate);
    if (snapshot.applied.actualHz.valid() && snapshot.enabled)
        plot::Format::quantity(snapshot.applied.actualHz.value(), "Hz", actual, sizeof actual, 5);
    if (arbitrary && snapshot.arbitraryPoints)
        std::snprintf(detail, sizeof(detail), "%u points  |  Applied %s", unsigned(snapshot.arbitraryPoints), actual);
    else if (arbitrary) std::snprintf(detail, sizeof(detail), "Load an arbitrary waveform via SCPI");
    else std::snprintf(detail, sizeof(detail), "Applied %s", actual);
    labelText(generatorApplied, detail);

    char tuning[24] = "--", duty[13] = "--", level[18] = "DAC codes";
    plot::Format::quantity(arbitrary ? double(settings.arbitrarySamplesPerSecond) : settings.frequencyHz.value(),
                           arbitrary ? "S/s" : "Hz", tuning, sizeof tuning, 4);
    if (generatorHasDuty)
        std::snprintf(duty, sizeof(duty), "%u.%u%%", settings.dutyPermille / 10U, settings.dutyPermille % 10U);
    if (generatorHasLevel) {
        const auto codes = generator::Levels::codes(settings);
        std::snprintf(level, sizeof(level), "%u-%u", unsigned(codes.minimum), unsigned(codes.maximum));
    }
    const unsigned shape = unsigned(settings.shape);
    generatorFields.item(0, i18n::TextId::Wave,
                         shape < generator::ShapeCount ? generator::ShapeTexts[shape] : i18n::TextId::CardShapeInvalid);
    generatorFields.item(1, arbitrary ? i18n::TextId::CounterSampleRate : i18n::TextId::Frequency, tuning);
    generatorFields.item(2, "Duty", duty);
    generatorFields.item(3, "DAC level", level);
    generatorFields.select(1 + unsigned(generatorField));
    generatorPreview.update(settings, GeneratorAccent, snapshot.arbitrarySamples,
                            snapshot.arbitraryPoints, snapshot.arbitraryRevision);
}

UiAction generatorAction(uint16_t pressed) {
    if (isPressed(pressed, Button::RunStop)) return UiAction::GeneratorOutputToggle;
    if (isPressed(pressed, Button::Select)) return UiAction::GeneratorNextShape;
    if (isPressed(pressed, Button::Move)) {
        if (generatorField == GeneratorField::Frequency && generatorHasDuty) generatorField = GeneratorField::Duty;
        else if (generatorField != GeneratorField::Level && generatorHasLevel) generatorField = GeneratorField::Level;
        else generatorField = GeneratorField::Frequency;
        generatorRedraw = true;
    }
    const bool down = isPressed(pressed, Button::Left);
    if (!down && !isPressed(pressed, Button::Right)) return UiAction::None;
    switch (generatorField) {
    case GeneratorField::Duty: return down ? UiAction::GeneratorDutyDown : UiAction::GeneratorDutyUp;
    case GeneratorField::Level: return down ? UiAction::GeneratorLevelDown : UiAction::GeneratorLevelUp;
    default: return down ? UiAction::GeneratorFrequencyDown : UiAction::GeneratorFrequencyUp;
    }
}

void showBodeView(const UiStatus& status) {
    if (!bodeView.root()) {
        Theme theme;
        theme.background = Background;
        theme.foreground = Text;
        theme.grid = Grid;
        theme.muted = Muted;
        theme.accent = Accent;
        bodeView.create(lv_obj_get_parent(scopePlot), theme);
    }
    const unsigned measured = status.bodePoints ? status.bodeMeasured : 0;
    const bool running = std::strcmp(status.bodeStatus, "RUN") == 0;
    const auto& previous = bodeView.data();
    const bool newRun = status.bodeRevision != shownBodeRevision || status.bodePoints != previous.points;
    const bool newPoints = newRun || measured != previous.measured;
    char heading[sizeof bodeHeading];
    std::snprintf(heading, sizeof heading, "%s %u/%u", status.bodeStatus, measured, status.bodeCount);
    if (newRun) {
        for (auto& cursor : bodeCursor) cursor = {};
        bodeSecond = false;
        bodePage = BodePage::Both;
        shownBodeRevision = status.bodeRevision;
    } else if (newPoints) {
        for (auto& cursor : bodeCursor) cursor.follow(previous.measured, measured);
    }
    if (newPoints) bodeAnalysis = scope::BodeResults::of(status.bodePoints, measured);
    if (bodeView.visible() && !bodeDirty && !newPoints && !std::strcmp(bodeHeading, heading)) return;
    std::snprintf(bodeHeading, sizeof(bodeHeading), "%s", heading);
    ui::BodeViewData data;
    data.points = status.bodePoints;
    data.count = status.bodeCount;
    data.measured = measured;
    data.cursor = bodeCursor[bodeSecond];
    data.cursor.table = bodePage == BodePage::Table;
    data.other = bodeCursor[!bodeSecond].point;
    data.second = bodeSecond;
    data.results = bodePage == BodePage::Results;
    if (bodePage == BodePage::Gain) data.graphs = ui::BodeGraphs::Gain;
    if (bodePage == BodePage::Phase) data.graphs = ui::BodeGraphs::Phase;
    data.markers = scope::BodeMarkers::of(data.points, data.measured);
    data.analysis = &bodeAnalysis;
    data.run = status.bodeRun;
    data.excitation = status.bodeExcitation;
    data.status = bodeHeading;
    data.running = running;
    if (status.bodeRun) {
        data.startHz = status.bodeRun->startMillihertz / 1000.0;
        data.stopHz = status.bodeRun->stopMillihertz / 1000.0;
    }
    bodeView.show(data);
    bodeDirty = false;
}

UiAction bodeAction(uint16_t pressed) {
    if (isPressed(pressed, Button::RunStop)) return UiAction::BodeToggle;
    if (isPressed(pressed, Button::Menu)) {
        bodeSecond = !bodeSecond;
        bodeDirty = true;
    } else if (isPressed(pressed, Button::Select)) {
        bodePage = BodePage((unsigned(bodePage) + 1) % unsigned(BodePage::Count));
        bodeDirty = true;
    }
    const auto& data = bodeView.data();
    auto& cursor = bodeCursor[bodeSecond];
    const int horizontal = int(isPressed(pressed, Button::Right)) - int(isPressed(pressed, Button::Left));
    const int vertical = int(isPressed(pressed, Button::Down)) - int(isPressed(pressed, Button::Up));
    if (horizontal) cursor.step(horizontal, data.measured);
    if (vertical) {
        if (bodePage == BodePage::Table) cursor.page(vertical, data.measured);
        else cursor.jump(vertical > 0, data.points, data.measured);
    }
    bodeDirty = bodeDirty || horizontal || vertical;
    return UiAction::None;
}

void showDecodeTable(const UiStatus& status) {
    if (!decodeTable.object()) {
        decodeTable.create(lv_obj_get_parent(scopePlot));
        Theme theme;
        theme.background = Background;
        theme.foreground = Text;
        theme.muted = Muted;
        decodeTable.colors(theme);
    }
    if (!decodeTable.visible()) decodeTable.place(ChartY, DecodeRows);
    const auto* set = status.decodeResults;
    const auto* settings = status.decodeSettings;
    decodeCount = set ? set->count() : 0;
    decodeSelected = decodeCount ? std::min(decodeSelected, decodeCount - 1) : 0;
    decodeDetail = decodeDetail && decodeCount && settings;
    decoding::TableText::Line line{};
    if (decodeDetail) {
        while (decodeDetailLine && !decoding::TableText::detail(*set, decodeSelected, *settings, decodeDetailLine, line))
            --decodeDetailLine;
        decodeMoreDetail = decoding::TableText::detail(*set, decodeSelected, *settings,
                                                      decodeDetailLine + DecodeRows.events, line);
    }
    decoding::TableText::Line info{};
    if (settings) decoding::TableText::info(*settings, set, nullptr, {}, info);
    decodeTable.show({set, status.decodeSets, status.decodeSets ? status.decodeSets->revision() : 0,
                      decodeSelected, i18n::tr(decoding::TableText::empty(set, false)), settings,
                      decodeDetail, decodeDetailLine}, info);
}

UiAction decodeAction(uint16_t pressed) {
    if (isPressed(pressed, Button::Menu)) {
        if (decodeDetail) decodeDetail = false;
        else decodeViewer = false;
    }
    if (isPressed(pressed, Button::RunStop)) return UiAction::ToggleHold;
    if (!decodeCount) return UiAction::None;
    if (isPressed(pressed, Button::Select)) {
        decodeDetail = !decodeDetail;
        decodeDetailLine = 0;
        return UiAction::None;
    }
    const int delta = int(isPressed(pressed, Button::Down)) - int(isPressed(pressed, Button::Up));
    const int pages = int(isPressed(pressed, Button::Right)) - int(isPressed(pressed, Button::Left));
    const int move = delta + pages * int(DecodeRows.events);
    if (decodeDetail) {
        if (move < 0 || decodeMoreDetail)
            decodeDetailLine = unsigned(std::max(0, int(decodeDetailLine) + move));
    } else {
        decodeSelected = unsigned(std::clamp(int(decodeSelected) + move, 0, int(decodeCount) - 1));
    }
    return UiAction::None;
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

unsigned menuSize() {
    if (menuPage == MenuPage::Display) return unsigned(DisplayRow::Count);
    if (menuPage == MenuPage::Input) return InputSize;
    return MenuSize;
}

const char* displayRowName(DisplayRow row) {
    using Id = i18n::TextId;
    switch (row) {
    case DisplayRow::View: return i18n::tr(Id::ControlsView);
    case DisplayRow::FftLayout: return "FFT layout";
    case DisplayRow::Trace: return i18n::tr(Id::ControlsTrace);
    case DisplayRow::Grid: return i18n::tr(Id::ControlsGrid);
    case DisplayRow::Math: return "Math";
    case DisplayRow::Window: return i18n::tr(Id::ControlsFftWindow);
    case DisplayRow::FftScale: return i18n::tr(Id::ControlsFftScale);
    case DisplayRow::Persistence: return i18n::tr(Id::ControlsPersistence);
    case DisplayRow::Cursor: return "Cursors";
    case DisplayRow::Reference: return "Reference";
    default: return "";
    }
}

const char* displayRowValue(DisplayRow row) {
    using Id = i18n::TextId;
    constexpr Id trace[] = {Id::ControlsVectors, Id::ControlsPoints, Id::ControlsEnvelope};
    constexpr Id grid[] = {Id::ControlsGridFull, Id::ControlsGridMajor, Id::ControlsGridAxes, Id::ControlsGridNone};
    constexpr const char* math[] = {"Off", "CH1 + CH2", "CH1 - CH2"};
    constexpr const char* windows[] = {"Rectangular", "Hann", "Hamming", "Blackman"};
    switch (row) {
    case DisplayRow::View: return xyView ? "XY" : "Time";
    case DisplayRow::FftLayout: return spectrumOverlay ? "Overlay" : "Spectrum";
    case DisplayRow::Trace: return i18n::tr(trace[unsigned(viewOptions.style)]);
    case DisplayRow::Grid: return i18n::tr(grid[unsigned(viewOptions.grid)]);
    case DisplayRow::Math: return math[unsigned(viewOptions.math)];
    case DisplayRow::Window: return windows[unsigned(viewOptions.spectrum.window)];
    case DisplayRow::FftScale:
        return i18n::tr(viewOptions.spectrum.scale == scope::SpectrumScale::Linear ? Id::ControlsLinear : Id::ControlsDbfs);
    case DisplayRow::Persistence:
        return viewOptions.persistenceMs ? "Infinite" : "Off";
    case DisplayRow::Cursor:
        if (timeCursor && viewOptions.cursors.voltage) return "Time + level";
        if (timeCursor) return "Time";
        return viewOptions.cursors.voltage ? "Level" : "Off";
    case DisplayRow::Reference: return waveform->model().hasReference() ? "Clear" : "Capture";
    default: return "";
    }
}

void showInputMenu() {
    char title[24], range[8];
    std::snprintf(title, sizeof(title), "Scope inputs  CH%u", activeChannel + 1);
    std::snprintf(range, sizeof(range), "%u", unsigned(menuInputs.range[activeChannel]));
    constexpr const char* modes[] = {"Auto", "Normal", "Single"};
    constexpr const char* slopes[] = {"Either", "Rising", "Falling"};
    const char* values[] = {range, menuInputs.coupling[activeChannel] == scope::Coupling::Ac ? "AC" : "DC",
                            modes[unsigned(menuInputs.triggerMode)], slopes[unsigned(menuInputs.triggerSlope)]};
    labelText(menuTitle, title);
    for (unsigned i = 0; i < InputSize; ++i)
        menuRows[i].update(menu, 24 + int(i) * 21, 21, InputItems[i].label, values[i], i == menuIndex, menuPalette, 6, 276);
    for (unsigned i = InputSize; i < VisibleRows; ++i) menuRows[i].visible(false);
}

void showMenuSelection() {
    if (menuPage == MenuPage::Input) {
        menuInputs = acquisitionSettings();
        showInputMenu();
        return;
    }
    const bool displayPage = menuPage == MenuPage::Display;
    labelText(menuTitle, displayPage ? "Scope display" : "Options");
    const unsigned size = menuSize();
    const unsigned top = menuIndex < VisibleRows ? 0 : menuIndex - VisibleRows + 1;
    char brightness[12];
    std::snprintf(brightness, sizeof(brightness), "%u%%", shownBrightness);
    for (unsigned i = 0; i < VisibleRows; ++i) {
        const unsigned index = top + i;
        auto& row = menuRows[i];
        if (index < size) {
            const auto option = DisplayRow(index);
            const char* name = displayPage ? displayRowName(option) : MenuItems[index].label;
            const char* value = displayPage ? displayRowValue(option)
                : MenuItems[index].action == UiAction::BacklightStep ? brightness
                : MenuItems[index].action == UiAction::None ? ">" : "";
            row.update(menu, 24 + int(i) * 21, 21, name, value, index == menuIndex, menuPalette, 6, 276);
        }
        row.visible(index < size);
    }
}

void editDisplay(DisplayRow row) {
    switch (row) {
    case DisplayRow::View: xyView = !xyView; break;
    case DisplayRow::FftLayout: spectrumOverlay = !spectrumOverlay; break;
    case DisplayRow::Trace: viewOptions.style = plot::Style((unsigned(viewOptions.style) + 1) % 3); break;
    case DisplayRow::Grid: viewOptions.grid = plot::Grid((unsigned(viewOptions.grid) + 1) % 4); break;
    case DisplayRow::Math: viewOptions.math = plot::Math((unsigned(viewOptions.math) + 1) % 3); break;
    case DisplayRow::Window:
        viewOptions.spectrum.window = scope::SpectrumWindow((unsigned(viewOptions.spectrum.window) + 1) % 4);
        break;
    case DisplayRow::FftScale:
        viewOptions.spectrum.scale = viewOptions.spectrum.scale == scope::SpectrumScale::Linear
            ? scope::SpectrumScale::Dbfs : scope::SpectrumScale::Linear;
        break;
    case DisplayRow::Persistence:
        viewOptions.persistenceMs = viewOptions.persistenceMs ? 0 : plot::InfinitePersistence;
        break;
    case DisplayRow::Cursor: {
        const unsigned mode = ((unsigned(timeCursor) + 2 * unsigned(viewOptions.cursors.voltage)) + 1) % 4;
        timeCursor = (mode & 1) != 0;
        viewOptions.cursors.voltage = (mode & 2) != 0;
        if (!mode && control == Control::Cursor) control = Control::Timebase;
        break;
    }
    case DisplayRow::Reference:
        if (waveform->model().hasReference()) waveform->clearReference();
        else waveform->captureReference(viewOptions.cursors.channel);
        break;
    default: return;
    }
    viewDirty = true;
}

UiAction menuAction(uint16_t pressed) {
    if (menuPage == MenuPage::Input && menuIndex == 0 && isPressed(pressed, Button::Left))
        return UiAction::RangeDown;
    if (isPressed(pressed, Button::Menu) || isPressed(pressed, Button::Left)) {
        if (menuPage != MenuPage::Root) {
            menuIndex = menuPage == MenuPage::Display ? 0 : 1;
            menuPage = MenuPage::Root;
            showMenuSelection();
        } else visible(menu, false);
    } else if (isPressed(pressed, Button::Up)) {
        menuIndex = (menuIndex + menuSize() - 1) % menuSize();
        showMenuSelection();
    } else if (isPressed(pressed, Button::Down)) {
        menuIndex = (menuIndex + 1) % menuSize();
        showMenuSelection();
    } else if (isPressed(pressed, Button::Select) || isPressed(pressed, Button::Right)) {
        if (menuPage == MenuPage::Input) return InputItems[menuIndex].action;
        if (menuPage == MenuPage::Display) {
            editDisplay(DisplayRow(menuIndex));
            showMenuSelection();
            return UiAction::RefreshScope;
        }
        if (menuIndex < 2) {
            if (controlInScope) {
                menuPage = menuIndex == 0 ? MenuPage::Display : MenuPage::Input;
                menuIndex = 0;
                showMenuSelection();
            }
            return UiAction::None;
        }
        const auto action = MenuItems[menuIndex].action;
        if (action == UiAction::BacklightStep) return action;
        visible(menu, false);
        if (action == UiAction::None && controlInScope) {
            decodeViewer = true;
            decodeSelected = decodeDetailLine = 0;
            decodeDetail = false;
        }
        if (action == UiAction::RefreshScope) showMeasurements = !showMeasurements;
        return action;
    }
    return UiAction::None;
}

UiAction scopeAction(uint16_t pressed) {
    if (isPressed(pressed, Button::Menu)) {
        showMenuSelection();
        visible(menu, true);
        return UiAction::None;
    }
    if (generatorControls) return generatorAction(pressed);
    if (meterControls) {
        if (isPressed(pressed, Button::RunStop)) return UiAction::MeterHoldToggle;
        if (isPressed(pressed, Button::Select)) return UiAction::MeterRelativeToggle;
        if (isPressed(pressed, Button::Auto)) return UiAction::MeterStatsReset;
        if (isPressed(pressed, Button::Trigger)) return UiAction::MeterNextHoldMode;
        if (isPressed(pressed, Button::Move)) {
            showMeterTrend = !showMeterTrend;
            meterRedraw = true;
            return UiAction::None;
        }
    }
    if (isPressed(pressed, Button::RunStop)) return UiAction::ToggleHold;
    if (controlInScope) {
        if (isPressed(pressed, Button::Auto)) {
            viewport.fit();
            control = Control::Timebase;
            return UiAction::RefreshScope;
        }
        if (isPressed(pressed, Button::Move)) {
            if (control == Control::View && (timeCursor || viewOptions.cursors.voltage)) control = Control::Cursor;
            else control = control == Control::Timebase || control == Control::Trigger ? Control::View : Control::Timebase;
            const bool focusChanged = timeCursor || viewOptions.cursors.voltage;
            return focusChanged ? UiAction::RefreshScope : UiAction::None;
        }
        if (!fftVisible && isPressed(pressed, Button::Trigger)) {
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
        } else if (control == Control::Cursor) {
            if (isPressed(pressed, Button::Select)) {
                secondCursor = !secondCursor;
                return UiAction::RefreshScope;
            }
            auto& x = secondCursor ? viewOptions.cursors.xB : viewOptions.cursors.xA;
            auto& y = secondCursor ? viewOptions.cursors.yB : viewOptions.cursors.yA;
            const int dx = int(isPressed(pressed, Button::Right)) - int(isPressed(pressed, Button::Left));
            const int dy = int(isPressed(pressed, Button::Down)) - int(isPressed(pressed, Button::Up));
            if (timeCursor && dx) x = uint16_t(std::clamp(int(x) + 10 * dx, 0, 1000));
            if (viewOptions.cursors.voltage && dy) y = uint16_t(std::clamp(int(y) + 10 * dy, 0, 1000));
            if (dx || dy) {
                viewDirty = true;
                return UiAction::RefreshScope;
            }
        } else if (!fftVisible) {
            if (isPressed(pressed, Button::Up)) return UiAction::RangeUp;
            if (isPressed(pressed, Button::Down)) return UiAction::RangeDown;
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
    char text[80];
    const auto& volts = voltageReadouts[channel];
    if (volts.valid) {
        char low[16], high[16], pp[16], mean[16], rms[16];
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
    char mean[16], rms[16];
    formatCode(mean, sizeof(mean), data.mean);
    formatCode(rms, sizeof(rms), data.rms);
    std::snprintf(text, sizeof(text), "Mean %s  RMS %s ADC codes", mean, rms);
    labelText(measurementsLine[1], text);
}

} // namespace

bool initializeUi(scope::SpectrumStorage& spectrum) {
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
    unitLine = label(screen, 8, 21, 303, "Signed ADC codes", Muted);
    static plot::Storage plotStorage;
    static WaveformWidget plotWidget(plotStorage, spectrum);
    waveform = &plotWidget;
    scopePlot = waveform->create(screen);
    lv_obj_set_pos(scopePlot, plot::PlotFrame::ObjectX, ChartY);
    lv_obj_set_size(scopePlot, plot::PlotFrame::ObjectWidth, ChartHeight);
    Theme theme;
    theme.background = PlotBackground;
    theme.foreground = Text;
    theme.grid = Grid;
    waveform->colors(theme);
    viewOptions.lockTrigger = false; // The viewport below is in actual record indices.
    viewOptions.showTrigger = false;
    frameLine = label(screen, 8, 172, 304, "", Muted);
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
    createMeterPanel(screen, theme);

    menu = lv_obj_create(screen);
    lv_obj_set_pos(menu, 15, 13);
    lv_obj_set_size(menu, 290, 216);
    lv_obj_set_scrollable(menu, false);
    lv_obj_set_style_pad_all(menu, 0, 0);
    lv_obj_set_style_bg_color(menu, lv_color_hex(Background), 0);
    lv_obj_set_style_bg_opa(menu, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(menu, lv_color_hex(Grid), 0);
    lv_obj_set_style_border_width(menu, 1, 0);
    menuTitle = label(menu, 10, 5, 210, "Options", Accent);
    label(menu, 10, 195, 267, "SELECT  Apply     MENU  Back", Muted);
    menuPalette = ui::MenuPalette::of(theme, Accent, MenuContrast::Theme);
    showMenuSelection();
    visible(menu, false);
    return true;
}

UiAction serviceUi(uint32_t now) {
    if (!scopePlot) return UiAction::None;
    waveform->service(now);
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
    if (isVisible(menu)) return menuAction(pressed);
    if (bodeView.visible()) return bodeAction(pressed);
    return decodeViewer ? decodeAction(pressed) : scopeAction(pressed);
}

void showFrame(const scope::FrameView& frame, bool fft, unsigned channel, bool held) {
    if (!scopePlot || !frame.valid()) return;
    const auto& meta = frame.metadata();
    shownSamples = meta.samples;
    const unsigned selectedChannel = channel < 2 ? channel : 0;
    const auto window = viewport.window(shownSamples);
    const auto mode = fft ? (spectrumOverlay ? plot::Mode::SpectrumOverlay : plot::Mode::Spectrum)
                          : (xyView ? plot::Mode::XY : plot::Mode::Time);
    const auto zoom = mode == plot::Mode::XY ? 1U : viewport.magnification();
    const uint32_t panSpan = mode == plot::Mode::Spectrum ? meta.samples - window.count : meta.samples - 1;
    const auto pan = int32_t(uint64_t(window.first) * plot::Options::PanFull / std::max(uint32_t(1), panSpan));
    const bool time = timeCursor && meta.timingVerified;
    if (viewDirty || viewOptions.mode != mode || viewOptions.zoom != zoom || viewOptions.panPpb != pan
        || viewOptions.spectrum.channel != selectedChannel || viewOptions.cursors.channel != selectedChannel
        || time != viewOptions.cursors.time) {
        viewOptions.mode = mode;
        viewOptions.zoom = uint16_t(zoom);
        viewOptions.panPpb = pan;
        viewOptions.spectrum.channel = uint8_t(selectedChannel);
        viewOptions.cursors.channel = uint8_t(selectedChannel);
        viewOptions.cursors.time = time;
        waveform->configure(viewOptions);
        viewDirty = false;
    }
    waveform->frontChannel(selectedChannel);
    waveform->held(held);
    plot::CursorLine focus = plot::CursorLine::None;
    if (control == Control::Cursor && mode != plot::Mode::XY) {
        if (time) focus = secondCursor ? plot::CursorLine::TimeB : plot::CursorLine::TimeA;
        else if (viewOptions.cursors.voltage) focus = secondCursor ? plot::CursorLine::LevelB : plot::CursorLine::LevelA;
    }
    waveform->cursorFocus(focus);
    waveform->setFrame(frame);

    if (showMeasurements) {
        for (unsigned i = 0; i < 2; ++i) {
            measurements[i] = readScopeMeasurements(frame, scope::Channel(i));
            voltageReadouts[i] = scopeVoltages(measurements[i], meta.channels[i]);
        }
    }

    char text[64];
    if (viewOptions.showsSpectrum()) {
        const auto& result = waveform->model().spectrum();
        if (result.valid && result.hasPeak && meta.timingVerified) {
            char peak[24];
            formatHertz(peak, sizeof(peak), result.peakHz);
            std::snprintf(text, sizeof(text), "Peak %s", peak);
        } else if (result.valid && result.hasPeak) {
            std::snprintf(text, sizeof(text), "Peak bin %u | timing unverified", result.peakBin);
        } else if (!meta.timingVerified) {
            std::snprintf(text, sizeof(text), "Timing unverified");
        } else {
            text[0] = 0;
        }
    } else if (viewOptions.mode == plot::Mode::Time && zoom > 1) {
        std::snprintf(text, sizeof(text), "%ux  |  points %lu-%lu of %lu", zoom,
                      static_cast<unsigned long>(window.first + 1),
                      static_cast<unsigned long>(window.first + window.count),
                      static_cast<unsigned long>(shownSamples));
    } else if (meta.timingVerified) {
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

void clearUiRecord() {
    if (!scopePlot) return;
    waveform->clear();
    labelText(frameLine, "");
    labelText(decodeLine, "");
    for (auto& value : measurements) value = {};
    for (auto& value : voltageReadouts) value = {};
    shownSamples = 0;
}

void showDecode(const char* summary) {
    if (decodeLine) labelText(decodeLine, summary);
}

void showUiStatus(const UiStatus& status) {
    if (!scopePlot) return;
    if (shownBrightness != status.brightness) {
        shownBrightness = status.brightness;
        if (menuPage == MenuPage::Root && isVisible(menu)) showMenuSelection();
    }
    const bool meter = status.meter != nullptr;
    if (status.generator && !generatorControls) generatorRedraw = true;
    generatorControls = status.generator != nullptr;
    if (generatorControls && !generatorPanel) createGeneratorPanel(lv_obj_get_parent(meterPanel));
    if (generatorPanel) visible(generatorPanel, generatorControls);
    if (meter && !meterControls) meterRedraw = true;
    meterControls = meter;
    visible(meterPanel, meter);
    if (meter) updateMeterPanel(status);
    else if (generatorControls) updateGeneratorPanel(*status.generator);
    else labelText(statusLine, status.held ? "HOLD" : captureStatus(status.acquisition));
    const bool scope = status.instrument == nullptr && !meter && !generatorControls;
    const bool bode = scope && status.bodeStatus;
    if (!scope || bode) decodeViewer = false;
    if (decodeViewer) showDecodeTable(status);
    else decodeTable.hide();
    if (bode) showBodeView(status);
    else bodeView.hide();
    controlInScope = scope;
    fftVisible = status.fft;
    const bool showTrace = scope && !decodeViewer && (!status.fft || spectrumOverlay);
    const bool showReadouts = showTrace && showMeasurements && !bode;
    const unsigned active = status.selectedChannel < 2 ? status.selectedChannel : 0;
    if (menuPage == MenuPage::Input && isVisible(menu)) {
        const auto inputs = acquisitionSettings();
        if (activeChannel != active || inputs.range[active] != menuInputs.range[active] ||
            inputs.coupling[active] != menuInputs.coupling[active] || inputs.triggerMode != menuInputs.triggerMode ||
            inputs.triggerSlope != menuInputs.triggerSlope) {
            activeChannel = active;
            menuInputs = inputs;
            showInputMenu();
        }
    }
    activeChannel = active;
    visible(scopePlot, scope && !decodeViewer && !bode);
    visible(frameLine, scope && !showReadouts && !bode && !decodeViewer);
    visible(decodeLine, scope && !showReadouts && !decodeViewer && !bode);
    for (auto* line : measurementsLine) visible(line, showReadouts);
    if (showReadouts) updateMeasurements(active);
    visible(instrumentLine, !scope && !meter && !generatorControls);
    if (!scope && !meter && !generatorControls) labelText(instrumentLine, status.reading);
    const bool known = scope && status.triggerLevelKnown;
    if (known && (!triggerKnown || shownTrigger != status.triggerLevel)) {
        shownTrigger = status.triggerLevel;
        waveform->trigger(scope::Channel::Ch1, shownTrigger);
    }
    if (viewOptions.showTrigger != known) {
        viewOptions.showTrigger = known;
        waveform->configure(viewOptions);
    }
    triggerKnown = known;
    char unit[64];
    if (generatorControls) std::snprintf(unit, sizeof(unit), "Signal generator  |  %s",
        status.generator->requested.arbitrary() ? "Repetition rate" : "Frequency");
    else if (!scope) std::snprintf(unit, sizeof(unit), "%s", status.instrument ? status.instrument : "Multimeter");
    else if (decodeViewer) std::snprintf(unit, sizeof(unit), "Decoder %s%s%s", decodeDetail ? "event" : "results",
                                       status.decoder ? "  |  " : "", status.decoder ? status.decoder : "");
    else if (control == Control::View) std::snprintf(unit, sizeof(unit), "View  |  Left/Right pan  |  Up/Down zoom");
    else if (control == Control::Cursor)
        std::snprintf(unit, sizeof(unit), "Cursor %c  |  SELECT changes cursor  |  Arrows move", secondCursor ? 'B' : 'A');
    else if (status.fft) std::snprintf(unit, sizeof(unit), "CH%u FFT%s", active + 1, spectrumOverlay ? " + time" : "");
    else if (xyView) std::snprintf(unit, sizeof(unit), "XY  |  CH1 horizontal, CH2 vertical");
    else if (control == Control::Trigger && status.triggerLevelKnown)
        std::snprintf(unit, sizeof(unit), "CH1 trigger %d ADC codes  |  Up/Down", int(status.triggerLevel));
    else if (control == Control::Trigger)
        std::snprintf(unit, sizeof(unit), "CH1 trigger  |  Up/Down adjusts level");
    else if (status.decoder && *status.decoder)
        std::snprintf(unit, sizeof(unit), "CH%u selected  |  ADC codes  |  %s", active + 1, status.decoder);
    else std::snprintf(unit, sizeof(unit), "CH%u selected  |  ADC codes", active + 1);
    labelText(unitLine, unit);
    visible(unitLine, !bode);
    labelText(storageLine, generatorControls ? "RUN/STOP OUTPUT   SELECT WAVE   MOVE FIELD"
        : meter ? "RUN/STOP HOLD   SELECT REL   MOVE TREND"
        : decodeViewer ? "ARROWS SCROLL   SELECT DETAIL   MENU BACK"
        : bode ? "SELECT VIEW   MENU A/B   RUN/STOP BACK" : status.detail ? status.detail : status.storage);
    labelText(radioLine, status.wireless);
}

} // namespace openosc::fnirsi
