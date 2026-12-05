#include "openosc/ui/screens/meter_screen.hpp"
#include "openosc/i18n/text.hpp"
#include <algorithm>
#include <cstdio>
#include "openosc/ui/format/meter.hpp"
#include "openosc/ui/components/meter_reading.hpp"
#include "openosc/ui/components/function_icon.hpp"
#include "openosc/ui/components/meter_bar.hpp"
#include "openosc/ui/components/meter_summary.hpp"
#include "openosc/ui/components/meter_style.hpp"
#include "openosc/data/decimal.hpp"
#include "openosc/measurement/dmm/terminals.hpp"
#include "openosc/measurement/dmm/resolution.hpp"
#include <cstring>
#include <initializer_list>

namespace openosc::ui {
namespace {
constexpr unsigned Mode = unsigned(MeasurementMode::Multimeter);
// Rows from a line's top to its baseline, and to the top of its capitals.
int baseline(const lv_font_t *font) { return font->line_height - font->base_line; }
int capTop(const lv_font_t *font) {
    lv_font_glyph_dsc_t glyph;
    if (!lv_font_get_glyph_dsc(font, &glyph, 'H', 0)) return 0;
    return baseline(font) - (glyph.box_h + glyph.ofs_y);
}
// The function sign's DC/AC letters (FunctionSymbols: the 24 px UI font, its line centred in the sign).
const lv_font_t *signFont() { return Elements::font(24); }
int signLine() { return (FunctionIcon::Height - signFont()->line_height) / 2; }
}
void MeterScreen::activate(const ApplicationState &) {
    temperatureAxis_.reset();
    cards(dmm::Function::Unknown, false, false, ParameterBar::Count, "");
    host_.status(TextId::NoData, StatusTone::Warning);
    styled_ = false; // The theme was applied again: so are the DMM colours.
    style(face_, palette_, appearance_);
    layout(analog_);
    host_.functionIcon().show(dmm::Function::Unknown, false, look_.color(MeterRole::Function));
    host_.functionIcon().warning(false); // As the digits: style() gave them their own colour back.
    host_.elements().text(ElementId::Unit, "");
    reading("----.--", DataStatus::NoData);
    host_.elements().text(ElementId::Details, tr(TextId::MeterWaiting));
    host_.elements().text(ElementId::Measurements, "");
    host_.meterSummary().update({}, nullptr, look_.color(MeterRole::Mode));
    feed({}, DataStatus::NoData, nullptr);
}
// The DMM's reading, components and cards follow the selected palette and appearance overrides.
void MeterScreen::style(unsigned face, unsigned palette, const MeterAppearance &appearance) {
    if (styled_ && face == face_ && palette == palette_ && appearance == appearance_) return;
    face_ = face; palette_ = palette; appearance_ = appearance; styled_ = true;
    const auto &theme = host_.theme();
    auto parameters = theme.elements[Mode][unsigned(ElementId::Parameters)];
    look_ = MeterStyles::look(palette, face, appearance, theme, parameters.color);
    auto &elements = host_.elements();
    auto *panel = host_.meterPanel();
    lv_obj_set_style_bg_color(panel, lv_color_hex(look_.color(MeterRole::Background)), 0);
    lv_obj_set_pos(panel, 0, ScreenLayout::Top); // The whole body: the soft keys draw their own cards over it.
    lv_obj_set_size(panel, 320, ScreenLayout::Body);
    lv_obj_set_hidden(panel, false);
    Elements::textColor(elements.get(ElementId::Reading), look_.color(MeterRole::Reading));
    auto *unit = elements.get(ElementId::Unit);
    Elements::textColor(unit, look_.color(MeterRole::Unit));
    // The unit in its role's typeface at the theme's size (24: IBM Plex Sans or Noto Sans Mono 24).
    const auto *unitFont = look_.text(MeterRole::Unit, theme.elements[Mode][unsigned(ElementId::Unit)].font);
    if (lv_obj_get_style_text_font(unit, LV_PART_MAIN) != unitFont) lv_obj_set_style_text_font(unit, unitFont, 0);
    Elements::textColor(elements.get(ElementId::Details), look_.color(MeterRole::Details));
    Elements::textColor(elements.get(ElementId::Measurements), look_.palette.ink);
    host_.meterSummary().palette(look_);
    host_.meterTrend().palette(look_);
    host_.dial().palette(look_);
    parameters.color = look_.color(MeterRole::CardSelection);
    const auto &colors = look_.palette;
    host_.parameters().palette(theme, parameters, {colors.panel, colors.line, colors.muted});
    // An explicit Card text colours the selected card's text too (Card frame: only its frame);
    // Default keeps the theme's behaviour: the selected text in the frame's colour.
    host_.parameters().text(look_.text(MeterRole::CardText, parameters.font), look_.color(MeterRole::CardText),
                            appearance[MeterRole::CardText].color != MeterRoleStyle::Inherit);
    // The info line's font at the layout's size; nothing is shown or hidden here (a menu may be open).
    const unsigned details = analog_ ? MeterSummary::CompactFont : theme.elements[Mode][unsigned(ElementId::Details)].font;
    auto *line = elements.get(ElementId::Details);
    if (lv_obj_get_style_text_font(line, LV_PART_MAIN) != look_.text(MeterRole::Details, details))
        lv_obj_set_style_text_font(line, look_.text(MeterRole::Details, details), 0);
}
// Digital (ScreenLayout::digital): the reading block is the sign row (function sign, jacks) over
// the 64..80 px digits with their unit beside or above them at the right edge, the measurements block
// the summary (MIN/MAX/AVG, bar; its meta group at the sign row's right) or the trend. Analog (ScreenLayout::analog): the dial
// block is the sign and the meta row (range mode, range, AC frequency) over the 92 px dial with RMS
// and the jacks as its marking; the measurements block MIN/MAX/AVG on one row; the reading block
// the 64 px digits with their unit, centred. Both reading rows are MeterReading::showRow's (GitHub
// #185). The soft keys are the order's Buttons block. The theme's x, widths and fonts stay; its y
// inside a block are taken relative to its default body top.
void MeterScreen::layout(bool analog) {
    analog_ = analog;
    const auto *t = host_.theme().elements[Mode];
    const auto &reading = t[unsigned(ElementId::Reading)], &unit = t[unsigned(ElementId::Unit)];
    const auto &details = t[unsigned(ElementId::Details)], &rows = t[unsigned(ElementId::Measurements)];
    auto &elements = host_.elements();
    auto *summary = elements.get(ElementId::Measurements), *line = elements.get(ElementId::Details);
    auto *value = elements.get(ElementId::Reading);
    const auto place = [](lv_obj_t *object, int x, int y, int w, int h) { lv_obj_set_pos(object, x, y); lv_obj_set_size(object, w, h); };
    host_.functionIcon().visible(true);
    host_.meterSummary().bar(!analog && bar_);
    MeterReading::release(line);
    Elements::textColor(line, look_.color(MeterRole::Details));
    if (analog) {
        ScreenLayout::analog(analogOrder_, statistics_, analogSpans_);
        const auto &dial = analogSpans_[unsigned(AnalogBlock::Dial)], &stats = analogSpans_[unsigned(AnalogBlock::Measurements)];
        // The summary spans the body: its meta row goes with the dial, its statistics row stands alone.
        place(summary, rows.x, ScreenLayout::Top, rows.width, ScreenLayout::Body);
        host_.meterSummary().origin(rows.x); // The panel's x of the block (the meta group lives on the panel).
        host_.meterSummary().compact(true, dial.y - ScreenLayout::Top, stats.shown ? stats.y - ScreenLayout::Top - AnalogStatsLift : -1);
        host_.meterSummary().statisticsRows(true);
        host_.functionIcon().place(reading.x, dial.y + 1);
        host_.dial().place(reading.x, dial.y + ScreenLayout::DialOffset, reading.width, ScreenLayout::DialHeight);
        const auto &row = analogSpans_[unsigned(AnalogBlock::Reading)];
        readingBox_ = {reading.x, row.y, reading.x + reading.width - 1, row.y + row.height - 1};
        // The jacks (RMS, VFC) at the top right, their capitals' top on the sign's; the dial's marking
        // (the AC frequency) right under them.
        const auto *jacksFont = look_.text(MeterRole::Details, MeterSummary::CompactFont);
        const int jacks = rows.x + rows.width / 2, signTop = dial.y + 1;
        const int jacksY = signTop + signLine() + capTop(signFont()) - capTop(jacksFont);
        place(line, jacks, jacksY, rows.x + rows.width - jacks, MeterSummary::CompactRow);
        lv_obj_set_style_text_font(line, jacksFont, 0);
        lv_obj_set_style_text_align(line, LV_TEXT_ALIGN_RIGHT, 0);
        host_.dial().markingRow(jacksY + MeterSummary::CompactRow - (dial.y + ScreenLayout::DialOffset));
        // HOLD right of the sign (update() places it after the sign's ink), its capitals' top on the sign's.
        holdY_ = signTop + signLine() + capTop(signFont()) - capTop(Elements::font(AnalogDial::HoldFont));
        lv_obj_set_hidden(value, false);
        host_.buttons(analogSpans_[unsigned(AnalogBlock::Buttons)].y);
    } else {
        // With MIN/MAX/AVG and the bar (or the trend) the blocks keep their fixed rows. Otherwise the
        // measurements block holds only what is shown and the free rows are equal gaps: above the
        // sign row, between the digits and the measurements, below them (two when nothing is shown).
        const bool full = statistics_ && (bar_ || trend_);
        int top = -1, digits = 0; // The reading's top inside its block (-1: centred) and its digit size.
        int centred = 0; // Nothing below the reading: centre() uses only these rows of its block (0: all).
        if (full) ScreenLayout::digital(digital_, statistics_, bar_, digitalSpans_);
        else {
            using L = ScreenLayout;
            const int content = statistics_ ? MeterSummary::StatisticsRows : bar_ ? MeterBar::Rows : 0;
            // The block's rows above its content (MIN/MAX/AVG still Lowered within the gap).
            const int lead = statistics_ ? MeterSummary::NameY - MeterSummary::Lowered : 0;
            // The reading's rows: the sign row, the digits, the AC frequency's row under them.
            const int extra = L::SignRow + L::SecondaryRow;
            const int gaps = content ? 3 : 2, room = L::Body - L::ButtonsHeight - content;
            digits = L::Digits;
            for (int size : {L::LargeDigits, 72})
                if (room - extra - size >= gaps * MinGap) { digits = size; break; }
            const int gap = std::max(0, (room - extra - digits) / gaps);
            const int readingRows = content ? gap + extra + digits + gap - lead : room;
            const int heights[] = {readingRows, content ? L::Body - L::ButtonsHeight - readingRows : 0, L::ButtonsHeight};
            L::stack(digital_, heights, digitalSpans_);
            top = gap;
            // With nothing shown the digits stay as far under the sign as with MIN/MAX/AVG alone (the
            // Statistics display): centred in that display's reading rows, from this sign row.
            if (!content) {
                const int below = std::max(0, (L::Body - L::ButtonsHeight - MeterSummary::StatisticsRows - extra - digits) / 3);
                centred = gap + extra + digits + below - (MeterSummary::NameY - MeterSummary::Lowered);
            }
        }
        const auto &body = digitalSpans_[unsigned(DigitalBlock::Reading)], &meter = digitalSpans_[unsigned(DigitalBlock::Measurements)];
        readingBottom_ = body.y + (centred ? centred : body.height); // centre(): the digits between the sign row and here.
        digits_ = digits ? digits : ScreenLayout::digitsFor(body.height - ScreenLayout::SecondaryRow);
        const int grown = digits_ - ScreenLayout::Digits;
        // Centred in its block over the AC frequency's row.
        const int inside = top >= 0 ? top : (body.height - ScreenLayout::SecondaryRow - ScreenLayout::DigitalReading - grown) / 2;
        const int dy = body.y + inside - ThemeBodyTop;
        signY_ = unit.y + dy; // The sign row: the function sign's top.
        host_.functionIcon().place(reading.x, signY_);
        place(summary, rows.x, meter.y, rows.width, meter.height);
        host_.meterSummary().compact(false);
        host_.meterSummary().statisticsRows(statistics_);
        // The jacks' line on the DC/AC letters' baseline (meta() places it after the sign's ink).
        const auto *detailsFont = look_.text(MeterRole::Details, details.font);
        place(line, details.x, signBaseline() - baseline(detailsFont), details.width, detailsFont->line_height);
        detailsX_ = details.x; detailsWidth_ = details.width;
        host_.meterSummary().origin(rows.x);
        lv_obj_set_style_text_font(line, detailsFont, 0);
        lv_obj_set_style_text_align(line, LV_TEXT_ALIGN_LEFT, 0);
        // The digits and their unit share the theme's reading box.
        // The same place on every digital display (primary, statistics, trend).
        readingBox_ = {reading.x, reading.y + dy + ReadingDrop, reading.x + reading.width - 1, reading.y + dy + ReadingDrop + reading.height + grown - 1};
        lv_obj_set_hidden(value, !reading.visible);
        host_.buttons(digitalSpans_[unsigned(DigitalBlock::Buttons)].y);
    }
    host_.dial().visible(analog);
    this->reading(lv_label_get_text(value), shownState_); // The row in its new box (an order changes no reading).
}
// The sign row's texts: the jacks SideGap after the sign's own ink (DC, AC, a symbol: its width), the
// meta group (AUTO/MANUAL, range) at the right, against the reading's right edge, or SideGap left of
// the unit's text when the large reading puts the unit there; the jacks' line ends MetaClear before it.
// Digital: the digits' ink (the font in use: its '8'), with the AC frequency's line under them when
// shown, centred between the sign row and the reading block's end; the frequency follows them.
void MeterScreen::centre() {
    if (analog_) return;
    auto &elements = host_.elements();
    auto *label = elements.get(ElementId::Reading), *unit = elements.get(ElementId::Unit);
    auto &summary = host_.meterSummary();
    const auto *font = lv_obj_get_style_text_font(label, LV_PART_MAIN);
    lv_font_glyph_dsc_t glyph;
    const bool ink = lv_font_get_glyph_dsc(font, &glyph, '8', 0) && glyph.box_h;
    const int top = ink ? readingBaseline_ - (glyph.ofs_y + glyph.box_h) : readingBaseline_ - baseline(font);
    int bottom = ink ? readingBaseline_ - glyph.ofs_y : readingBaseline_;
    auto *secondary = summary.secondary();
    if (*lv_label_get_text(secondary) || *lv_label_get_text(summary.dbm()))
        bottom = readingBaseline_ + SecondaryGap + baseline(lv_obj_get_style_text_font(secondary, LV_PART_MAIN));
    const int from = signY_ + FunctionIcon::Height, to = readingBottom_;
    const int shift = (from + to - top - bottom) / 2;
    if (lv_obj_get_style_y(label, LV_PART_MAIN) != readingY_ + shift) lv_obj_set_y(label, readingY_ + shift);
    if (unitMoves_ && lv_obj_get_style_y(unit, LV_PART_MAIN) != unitY_ + shift) lv_obj_set_y(unit, unitY_ + shift);
    // Screen coordinates over the trend, under the digits.
    summary.secondaryRow(readingBox_.x1, readingBox_.x2 + 1, readingBaseline_ + shift + SecondaryGap, !largeReading_);
}
int MeterScreen::signBaseline() const { return signY_ + signLine() + baseline(signFont()); }
void MeterScreen::meta() {
    if (analog_) return;
    auto &elements = host_.elements();
    const auto &theme = host_.theme().elements[Mode];
    auto *unit = elements.get(ElementId::Unit);
    int right = readingBox_.x2 + 1;
    const char *suffix = lv_label_get_text(unit);
    if (largeReading_ && shownState_ != DataStatus::Overload && !lv_obj_is_hidden(unit) && suffix && *suffix) {
        // Above the digits the unit fills the theme's badge, right-aligned (MeterReading::showRow).
        const auto &badge = theme[unsigned(ElementId::Unit)];
        lv_point_t size;
        lv_text_get_size(&size, suffix, lv_obj_get_style_text_font(unit, LV_PART_MAIN), 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        right = std::min<int>(right, badge.x + badge.width - int(size.x) - SideGap);
    }
    auto &summary = host_.meterSummary();
    summary.metaRow(signY_ - ScreenLayout::Top, FunctionIcon::Height, signBaseline() - ScreenLayout::Top, right);
    const auto &details = theme[unsigned(ElementId::Details)];
    const int jacksX = theme[unsigned(ElementId::Reading)].x + host_.functionIcon().ink() + SideGap;
    const int width = std::clamp(summary.metaLeft() - MetaClear - jacksX, 1, std::max(1, int(details.x + details.width) - jacksX));
    auto *line = elements.get(ElementId::Details);
    if (jacksX != detailsX_) { detailsX_ = jacksX; lv_obj_set_x(line, jacksX); }
    if (width != detailsWidth_) { detailsWidth_ = width; lv_obj_set_width(line, width); }
    // The jacks' line ("VFC  MEAN  RMS  COM+V") in the theme's size, else smaller (12, then the
    // condensed 11) when the meta group leaves it too little room; on the sign's baseline in any.
    const lv_font_t *const sizes[] = {look_.text(MeterRole::Details, details.font), look_.text(MeterRole::Details, 12), Elements::font(11)};
    const char *text = lv_label_get_text(line);
    const lv_font_t *font = sizes[0];
    for (const auto *size : sizes) {
        font = size;
        lv_point_t extent;
        lv_text_get_size(&extent, text, size, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (extent.x <= width) break;
    }
    if (lv_obj_get_style_text_font(line, LV_PART_MAIN) != font) lv_obj_set_style_text_font(line, font, 0);
    const int y = signBaseline() - baseline(font);
    if (lv_obj_get_style_y(line, LV_PART_MAIN) != y) lv_obj_set_y(line, y);
    if (lv_obj_get_style_height(line, LV_PART_MAIN) != font->line_height) lv_obj_set_height(line, font->line_height);
}
void MeterScreen::arrangement(const DigitalArrangement &digital, const AnalogArrangement &analog, bool shown) {
    if (!digital.valid() || !analog.valid() || (digital == digital_ && analog == analogOrder_)) return;
    digital_ = digital; analogOrder_ = analog;
    if (shown) layout(analog_);
}
void MeterScreen::cards(dmm::Function function, bool beeper, bool currentInput, unsigned focus, const char *unit) {
    // The zones stand over F1..F4: their signs say the functions, the selected one its unit; no key names.
    auto &bar = host_.parameters();
    for (unsigned i = 0; i < ParameterBar::Count; ++i) bar.item(i, "", i == focus ? unit : "");
    bar.select(focus);
    host_.meterCards().show(function, beeper, currentInput, look_.color(MeterRole::CardActive), look_.color(MeterRole::CardInactive));
    host_.meterCards().visible(true);
}
void MeterScreen::reading(const char *text, DataStatus state) {
    const auto &theme = host_.theme().elements[Mode];
    const auto &box = theme[unsigned(ElementId::Reading)];
    const auto &unit = theme[unsigned(ElementId::Unit)];
    auto &elements = host_.elements();
    auto *label = elements.get(ElementId::Reading);
    // The theme's default Digits takes the block's size (digitsFor); a larger Reading font is kept up to it.
    const int font = analog_ || box.font < ScreenLayout::Digits ? box.font : box.font == ScreenLayout::Digits ? digits_ : std::min<int>(box.font, digits_);
    const auto fonts = MeterStyles::reading(look_.face, decltype(box.font)(font));
    const bool changed = std::strcmp(lv_label_get_text(label), text) != 0;
    shownState_ = state;
    // The digital badge on the sign row (the function sign's top and height), in any order.
    const int unitY = analog_ ? readingBox_.y1 + unit.y - box.y : signY_;
    const lv_area_t unitBadge{unit.x, unitY, unit.x + unit.width - 1, unitY + unit.height - 1};
    using Placement = MeterReading::UnitPlacement;
    const auto placement = analog_ ? Placement::CentredRow : largeReading_ ? Placement::Above : Placement::Inline;
    MeterReading::showRow(label, elements.get(ElementId::Unit), text, fonts, readingBox_, unitBadge, placement, UnitGap,
                          state == DataStatus::Overload);
    readingY_ = lv_obj_get_style_y(label, LV_PART_MAIN); unitY_ = lv_obj_get_style_y(elements.get(ElementId::Unit), LV_PART_MAIN); // As showRow set them.
    readingBaseline_ = readingBox_.y1 + baseline(fonts.fonts[0]);
    unitMoves_ = placement == Placement::Inline || state == DataStatus::Overload; // Above: the unit in the sign row.
    centre();
    meta();
    // The 64 px digits redraw beyond their box (LVGL's extra draw margin of the face). Where that
    // reaches the soft keys next to the reading block, the keys are redrawn whole with it: a card
    // cut by the margin's edge would not repaint exactly as a whole redraw (its sign lines).
    if (!changed) return;
    static constexpr int DrawMargin = 20; // Over the faces' extra draw size at 80 px.
    lv_obj_update_layout(label);
    lv_area_t reach, keys;
    lv_obj_get_coords(label, &reach);
    auto *bar = elements.get(ElementId::Parameters);
    lv_obj_get_coords(bar, &keys);
    const bool reaches = reach.y2 + DrawMargin >= keys.y1 && reach.y1 - DrawMargin <= keys.y2 &&
                         reach.x2 + DrawMargin >= keys.x1 && reach.x1 - DrawMargin <= keys.x2;
    if (!lv_obj_is_hidden(bar) && reaches) lv_obj_invalidate(bar);
}
void MeterScreen::feed(const dmm::Result &result, DataStatus status, const dmm::RelativeReading *relative) {
    if (analog_) {
        const auto bar = dmm::BarReading::from(result, status, relative, &temperatureAxis_);
        auto &dial = host_.dial();
        const auto decimals = bar.decimals(result);
        const bool scaleChanged = decimals != 255 && dial.scale(decimals, MeterText::unit(bar.unit(result)), bar.scale);
        dial.reading(bar, held_, bar.temperature && scaleChanged);
    }
    else if (bar_) host_.meterSummary().bar(result, status, look_.color(MeterRole::Bar), relative, &temperatureAxis_);
}
void MeterScreen::fastBar(const dmm::Result &result, DataStatus status, const dmm::RelativeReading *relative, uint32_t now) {
    if (host_.overlayActive()) return; // Under a menu: neither the bar nor the needle (hidden) is fed.
    feed(result, status, relative);
    if (analog_) host_.dial().service(now);
}
void MeterScreen::status(const dmm::Result &result, bool held, DataStatus status, bool relative, const char *mode) {
    const bool armed = mode && *mode; // A hold mode's cycle: its word, never "LIVE" for a held reading.
    const char *word = armed ? mode : "HOLD";
    // The link's state (NO DATA, STALE) first, else the shown reading's own (MeterText::caption):
    // the DMM's "no number yet" (NoReading) is neutral, only an overload or an unreadable reading alerts.
    const bool link = status == DataStatus::Stale || status == DataStatus::NoData;
    const auto reading = MeterText::state(result);
    const char *state = held ? (status == DataStatus::Stale ? MeterText::caption(status) : "")
                        : link ? MeterText::caption(status)
                        : armed ? ""
                        : reading == DataStatus::Overload ? tr(TextId::MeterOverload)
                        : reading == DataStatus::Ok ? tr(TextId::MeterLive) : MeterText::caption(reading);
    const bool alert = reading == DataStatus::Overload || (!link && MeterText::alert(reading));
    const auto tone = held || (!armed && alert) ? StatusTone::Alert
                      : link ? StatusTone::Warning
                      : armed || reading == DataStatus::NoReading ? StatusTone::Neutral // Waiting over live readings.
                      : StatusTone::Good;
    const bool prefix = held || armed;
    char text[96];
    std::snprintf(text, sizeof text, "%s%s%s%s%s", prefix ? word : "", prefix && *state ? " / " : "", state,
                  relative || result.peerRelative ? " REL" : "", recording_ ? " REC" : ""); // "HOLD / STALE REL", "LIVE REC".
    host_.status(text, tone);
}
void MeterScreen::update(const dmm::Result &result, bool held, DataStatus status,
                         const MeterContext &context) {
    // A menu over the DMM: only the state pill follows the readings. The body (its look, places,
    // reading, cards) waits for the DMM to show again, so nothing hidden comes back over the menu
    // and the menu's soft keys stay where it put them; the session and its statistics run on.
    recording_ = context.recording;
    if (host_.overlayActive()) {
        this->status(result, held, status, context.relative && context.relative->matches(result), context.hold);
        return;
    }
    auto &elements = host_.elements();
    held_ = held;
    largeReading_ = context.largeReading;
    style(context.face, context.palette, context.appearance ? *context.appearance : MeterAppearance());
    // The measurements block's rows: MIN/MAX/AVG when shown (Statistics On, the statistics page) or
    // the trend; without them it shrinks (digital) or is absent (analog) and the rest closes up.
    const bool statisticsRows = context.display == 2 || context.showStatistics || context.display == 1;
    // The trend takes the whole measurements block: no bar graph there.
    const bool showBar = context.showBar && context.display != 2;
    if ((context.display == AnalogDisplay) != analog_ || statisticsRows != statistics_ || showBar != bar_ || (context.display == 2) != trend_) {
        statistics_ = statisticsRows;
        bar_ = showBar;
        trend_ = context.display == 2;
        layout(context.display == AnalogDisplay);
    }
    const bool relative = context.relative && context.relative->matches(result);
    this->status(result, held, status, relative, context.hold);
    host_.meterSummary().barUnit(context.showBarUnit); // Also over a held or no reading.
    feed(context.gauge ? *context.gauge : result, status, context.relative);
    const double reference = relative ? context.relative->reference().si : 0;
    const auto *statistics = context.statistics;
    // The digits and their unit (MeterText::shown: a resistance or capacitance in the prefix of its
    // magnitude, GitHub #168), the same for the digital and analog faces, a held reading and REL. The
    // Statistics display shows the reading too (or its state, or HOLD): AVG is on the bar (GitHub #218).
    char text[128];
    const char *shownUnit = nullptr;
    if (!MeterText::shown(result, context.relative, text, sizeof text, shownUnit)) std::snprintf(text, sizeof text, "----.--");
    // OL stands alone, centred (GitHub #185); the card keeps the range's unit.
    const auto state = MeterText::state(result);
    elements.text(ElementId::Unit, state == DataStatus::Overload ? "" : shownUnit);
    const auto function = context.selecting != dmm::Function::Unknown ? context.selecting : dmm::Functions::identify(result);
    // The high-voltage warning (GitHub #327): the W012 sign after the function sign, in its own colours on
    // every look (meta() places the jacks after it), and the digits and their unit in the warning colour
    // (Default: their own).
    const bool warning = context.voltageWarning;
    const auto warningColor = ColorValue::named(context.warningColor);
    const uint32_t digits = look_.color(MeterRole::Reading), unitColor = look_.color(MeterRole::Unit);
    Elements::textColor(elements.get(ElementId::Reading), warning ? warningColor.resolve(digits) : digits);
    Elements::textColor(elements.get(ElementId::Unit), warning ? warningColor.resolve(unitColor) : unitColor);
    host_.functionIcon().warning(warning);
    const char *terminals = dmm::Terminals::forFunction(function);
    // The function as its sign; the row says only what the sign cannot: RMS, the jacks.
    host_.functionIcon().show(function, result.kind == dmm::Kind::DiodeWithBeeper, look_.color(MeterRole::Function));
    reading(text, state);
    // AC V.F.C. (the ZT706S's third F1 position) is V AC with its mark, as on the factory screen:
    // "VFC" first on the sign row (digital) or before the jacks at the top right (analog), and on the
    // F1 card's value line.
    const bool vfc = dmm::Functions::vfc(result);
    char details[64];
    if (!analog_) std::snprintf(details, sizeof details, "%s%s%s", vfc ? "VFC  " : "", result.trueRms ? "RMS  " : "", terminals);
    else { // Analog: VFC, RMS and the jacks at the top right; the dial draws the AC frequency under them.
        std::snprintf(details, sizeof details, "%s%s%s", vfc ? "VFC " : "", result.trueRms ? "RMS " : "", terminals);
    }
    elements.text(ElementId::Details, details);
    // The card of the recognised function's key group (the diode is F2 Ohm / C although it reads
    // volts); an unrecognised function selects none.
    static constexpr unsigned groups[] = {0, 1, 2, 3, 3}; // Voltage, ResistanceGroup, Current, Millivolts, Milliamps.
    const auto group = dmm::Functions::group(function);
    const unsigned focus = function == dmm::Function::Unknown || unsigned(group) >= sizeof groups / sizeof *groups
                               ? ParameterBar::Count : groups[unsigned(group)];
    char value[24];
    std::snprintf(value, sizeof value, "%s%s", shownUnit, vfc ? " VFC" : "");
    cards(function, result.kind == dmm::Kind::DiodeWithBeeper, result.currentInput, focus, value);
    elements.text(ElementId::Measurements, "");
    host_.meterSummary().visible(true);
    host_.meterTrend().visible(context.display == 2);
    if (context.display == 2) host_.meterTrend().update(context.history, context.nowUs, result.primary.quantity, reference, relative, result.peerRelative, result.unit);
    // DC current: the charge since the function was chosen, in the meta row's secondary slot (which
    // holds the AC frequency only), so it has its place in every layout, order and look.
    char charge[24] = "";
    if (context.charge && dmm::ChargeCounter::counts(function)) dmm::ChargeCounter::format(context.charge->ampereHours(), charge, sizeof charge);
    // MIN/MAX/AVG may leave out a unit the live reading shows beside its digits.
    const char *sharedUnit = state == DataStatus::Ok && !lv_obj_is_hidden(elements.get(ElementId::Unit))
                                 ? shownUnit : nullptr;
    const bool showDbm = context.selecting == dmm::Function::Unknown && (held || status == DataStatus::Ok);
    host_.meterSummary().update(result, context.display != 2 && (context.showStatistics || context.display == 1) ? statistics : nullptr,
                                look_.color(MeterRole::Mode), reference, relative, result.peerRelative, charge, sharedUnit, context.gauge, showDbm);
    centre(); // With the secondary readings now known.
    meta(); // Its texts may have changed width.
    if (analog_) { // The range mode and the range under the dial's unit.
        auto &summary = host_.meterSummary();
        host_.dial().range(lv_label_get_text(summary.rangeMode()), look_.color(MeterRole::Mode),
                           lv_label_get_text(summary.reference()), look_.color(MeterRole::Range),
                           lv_label_get_text(summary.relativeReference()));
        host_.dial().marking(lv_label_get_text(summary.secondary()), look_.color(MeterRole::Secondary), lv_label_get_text(summary.dbm()));
        host_.dial().holdPlace(host_.theme().elements[Mode][unsigned(ElementId::Reading)].x + host_.functionIcon().ink() + SideGap, holdY_);
    }
}
} // namespace openosc::ui
