#pragma once
#include "openosc/data/decimal.hpp"
#include "openosc/measurement/dmm/display_prefix.hpp"
#include "openosc/measurement/dmm/relative.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/measurement/dmm/result.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace openosc::ui {
struct MeterText {
    // The state caption of a DMM reading (Session::status, BarReading::status), one mapping for the
    // bar, the dial and the status pill: nothing for a live value. NoReading (the DMM's blanks,
    // dashes, "--.") is the controller's own "no number yet", not an error: "NO VALUE". INVALID is
    // left for a reading that has digits this firmware cannot read (Unsupported).
    static const char *caption(DataStatus status) {
        switch (status) {
        case DataStatus::Ok: return "";
        case DataStatus::Overload: return "OL"; // The meter's own overload annunciator, in every language.
        case DataStatus::Stale: return tr(TextId::MeterStale);
        case DataStatus::NoData: return tr(TextId::NoData);
        case DataStatus::NoReading: return tr(TextId::MeterNoValue);
        default: return tr(TextId::MeterInvalid);
        }
    }
    // The state in the alert colour: an overload or a reading this firmware cannot read. The link's
    // NO DATA / STALE are warnings, NoReading is neutral, a live value is none of them. One rule for
    // the pill's tone, the bar's caption and the dial's caption.
    static bool alert(DataStatus status) {
        return status != DataStatus::Ok && status != DataStatus::NoReading && status != DataStatus::Stale &&
               status != DataStatus::NoData;
    }
    // The shown reading's own state: Ok only for a usable value (an Ok status without one, as a
    // number of no known quantity, is Unsupported), else its status (NoReading, Overload, ...).
    static DataStatus state(const dmm::Result &result) {
        if (result.primary.valid()) return DataStatus::Ok;
        return result.primary.status == DataStatus::Ok ? DataStatus::Unsupported : result.primary.status;
    }
    // The digits to show: the value's text; OL for an overload; for NoReading the DMM's own segments
    // ("--.", dashes, or nothing), which the reading faces can draw ('-', '.'). Anything else
    // (no reading yet, an unreadable one): the neutral "----.--". Never the last number again.
    static const char *reading(const dmm::Result &result) {
        switch (state(result)) {
        case DataStatus::Ok: return result.mainText;
        case DataStatus::Overload: return "OL";
        case DataStatus::NoReading: return result.mainText; // Only '-' and '.' (Decoder::Digits::Blank).
        default: return "----.--";
        }
    }
    // Screen-only formatting: keep decoder, CSV, serial and saved-record text untouched. Strip
    // redundant zeros before the integer part of a valid reading, but keep one zero before a point.
    static bool displayReading(const dmm::Result &result, char *output, size_t capacity) {
        if (!output || !capacity) return false;
        const char *text = reading(result);
        const int copied = std::snprintf(output, capacity, "%s", text);
        if (copied < 0 || size_t(copied) >= capacity) return false;
        if (!result.primary.valid()) return true;

        const size_t sign = output[0] == '-' ? 1 : 0;
        size_t dot = sign;
        while (output[dot] && output[dot] != '.') ++dot;
        size_t firstNonZero = sign;
        while (firstNonZero < dot && output[firstNonZero] == '0') ++firstNonZero;
        const size_t keep = firstNonZero < dot ? firstNonZero : (dot > sign ? dot - 1 : sign);
        if (keep > sign) {
            std::memmove(output + sign, output + keep, std::strlen(output + keep) + 1);
        }
        return true;
    }
    // The main digits and the active card share one unit. AUTO resistance and capacitance use the
    // value's magnitude for the prefix. The fallback keeps the packet's unit and decimal places.
    static bool shown(const dmm::Result &result, char *output, size_t capacity, const char *&shownUnit) {
        shownUnit = unit(result.unit);
        const char *prefixed = nullptr;
        if (state(result) == DataStatus::Ok &&
            dmm::DisplayPrefix::of(result).format(result.primary.si, output, capacity, prefixed)) {
            shownUnit = unit(prefixed);
            return true;
        }
        return displayReading(result, output, capacity);
    }
    // The local REL value uses the same prefix and quantum as the live digits. For temperature
    // the relative value converts as a difference, omitting the Fahrenheit zero-point offset.
    static bool shown(const dmm::Result &result, const dmm::RelativeReading *relative,
                      char *output, size_t capacity, const char *&shownUnit) {
        if (!relative || !relative->matches(result) || !result.primary.valid())
            return shown(result, output, capacity, shownUnit);
        const double measured = result.primary.si - relative->reference().si;
        const char *prefixed = nullptr;
        if (dmm::DisplayPrefix::of(result).format(measured, output, capacity, prefixed)) {
            shownUnit = unit(prefixed);
            return true;
        }
        NumericValue parsed;
        const double factor = UnitParser::parse("1", result.unit, parsed) ? parsed.si : 1;
        const double value = result.primary.quantity == Quantity::Temperature
            ? dmm::TemperatureUnits::display(measured, result.unit, true) : measured / factor;
        shownUnit = unit(result.unit);
        return Decimal::fixed(value, dmm::Resolution::decimals(result), output, capacity) ||
               Decimal::number(value, output, capacity, 6);
    }
    // Every unit the main reading can show (unit() of the packets' units and of the #168 prefixes).
    static constexpr const char *ReadingUnits[] = {"V", "mV", "uV", "A", "mA", "µA", "Ω", "kΩ", "MΩ",
                                                   "pF", "nF", "µF", "mF", "°C", "°F"};
    static const char *unit(const char *unit) {
        if (!std::strcmp(unit, "Ohm")) return "Ω";
        if (!std::strcmp(unit, "kOhm")) return "kΩ";
        if (!std::strcmp(unit, "MOhm")) return "MΩ";
        if (!std::strcmp(unit, "uA")) return "µA";
        if (!std::strcmp(unit, "uF")) return "µF";
        if (!std::strcmp(unit, "degC") || !std::strcmp(unit, "x")) return "°C";
        if (!std::strcmp(unit, "degF")) return "°F";
        return std::strlen(unit) <= 4 ? unit : "?";
    }
    // A scale number (the dial's and the bar's, GitHub #134): `value` counts at `decimals` (at most 6)
    // in the reading's unit, by integer arithmetic: trailing zeros dropped (0.50 -> 0.5, 1.000 -> 1),
    // a whole multiple of 1000 from 10000 up as "k". False and "": it does not fit.
    static bool scaleNumber(int value, unsigned decimals, char *output, size_t capacity) {
        if (!output || !capacity) return false;
        output[0] = 0;
        if (decimals > 6) return false;
        unsigned long divisor = 1;
        for (unsigned d = 0; d < decimals; ++d) divisor *= 10;
        const char *sign = value < 0 ? "-" : "";
        const auto magnitude = static_cast<unsigned long>(std::abs(value));
        unsigned long whole = magnitude / divisor, fraction = magnitude % divisor;
        int digits = int(decimals);
        while (digits && fraction % 10 == 0) { fraction /= 10; --digits; }
        const char *suffix = "";
        if (!digits && whole >= 10000 && whole % 1000 == 0) { whole /= 1000; suffix = "k"; }
        const int written = digits ? std::snprintf(output, capacity, "%s%lu.%0*lu%s", sign, whole, digits, fraction, suffix)
                                   : std::snprintf(output, capacity, "%s%lu%s", sign, whole, suffix);
        if (written < 0 || size_t(written) >= capacity) { output[0] = 0; return false; } // Never a cut number.
        return true;
    }
    static const char *function(const dmm::Result &result) {
        if (result.primary.quantity == Quantity::Temperature) return tr(TextId::Temperature);
        const bool current = result.primary.quantity == Quantity::Current;
        switch (result.kind) {
        case dmm::Kind::Dc: return tr(current ? TextId::FunctionCurrentDc : TextId::FunctionVoltageDc);
        case dmm::Kind::Ac: return tr(current ? TextId::FunctionCurrentAc : TextId::FunctionVoltageAc);
        case dmm::Kind::Resistance: return tr(TextId::FunctionResistance);
        case dmm::Kind::Capacitance: return tr(TextId::FunctionCapacitance);
        case dmm::Kind::Diode: return tr(TextId::FunctionDiode);
        case dmm::Kind::DiodeWithBeeper: return tr(TextId::FunctionDiodeBeep); // Both factory annunciators (docs/DMM_DIODE_BEEPER.md).
        case dmm::Kind::Continuity: return tr(TextId::FunctionContinuity);
        default: return tr(TextId::MeterMeasurement);
        }
    }
};
} // namespace openosc::ui
