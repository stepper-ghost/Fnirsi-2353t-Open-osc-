#include "openosc/fnirsi/meter.hpp"

#include <cstdio>

namespace openosc::fnirsi {
namespace {

// SD7501/SD7502 digits, exposed by OpenScope-2C53T's stock analysis
// and independently captured in EXP-71. Bit 4 is sign or decimal point.
int glyph(uint8_t segments) {
    constexpr uint8_t Numbers[] = {0xeb, 0x0a, 0xad, 0x8f, 0x4e,
                                   0xc7, 0xe7, 0x8a, 0xef, 0xcf};
    segments &= 0xef;
    for (unsigned i = 0; i < sizeof(Numbers); ++i) {
        if (segments == Numbers[i]) return static_cast<int>(i);
    }
    return -1;
}

bool overload(const uint8_t (&masks)[4]) {
    return ((masks[0] & 0xefU) == 0xee && (masks[1] & 0xefU) == 0x23)
        || ((masks[0] & 0xefU) == 0 && (masks[1] & 0xefU) == 0xeb
            && (masks[2] & 0xefU) == 0x61 && (masks[3] & 0xefU) == 0);
}

const char* unitText(MeterUnit unit, MeterFunction function) {
    switch (unit) {
    case MeterUnit::Volt:
        return function == MeterFunction::VoltageAc ? "V AC" :
            function == MeterFunction::VoltageDc ? "V DC" : "V";
    case MeterUnit::Ampere: return function == MeterFunction::CurrentAc ? "A AC" : "A DC";
    case MeterUnit::Milliampere: return function == MeterFunction::MilliampsAc ? "mA AC" : "mA DC";
    case MeterUnit::Ohm: return "Ohm";
    case MeterUnit::KiloOhm: return "kOhm";
    case MeterUnit::MegaOhm: return "MOhm";
    case MeterUnit::Nanofarad: return "nF";
    case MeterUnit::Microfarad: return "uF";
    case MeterUnit::Celsius: return "C";
    case MeterUnit::None: return "";
    }
    return "";
}

// Stock Auto's reply bits, recovered at 0x0803E1F2 and checked on V1.4 in
// OpenScope-2C53T #89 (65013cc). Require each detected function's family below.
MeterFunction automaticFunction(const uint8_t (&frame)[12]) {
    if (frame[7] & 0x20U) return MeterFunction::Resistance;
    if (frame[2] & 0x02U) return MeterFunction::VoltageDc;
    if (frame[2] & 0x01U) return MeterFunction::VoltageAc;
    if (frame[7] & 0x08U) return MeterFunction::Continuity;
    return MeterFunction::Auto;
}

} // namespace

MeterDisplay decodeMeterReport(MeterFunction function, const uint8_t (&frame)[12]) {
    if (frame[0] != 0x5a || frame[1] != 0xa5)
        return {DataStatus::InvalidPacket, "Invalid meter frame"};

    const unsigned annunciator = frame[6] & 0xf0U;
    const unsigned flags = frame[7];
    const unsigned acDcMarker = frame[2] & 3U;
    const bool voltage = (frame[8] & 0x7fU) == 2 && frame[9] == 0;
    const bool current = (frame[8] & 0x7fU) == 1 && frame[9] == 0;
    const uint8_t masks[] = {
        uint8_t((frame[2] & 0xf0U) | (frame[3] & 0x0fU)),
        uint8_t((frame[3] & 0xf0U) | (frame[4] & 0x0fU)),
        uint8_t((frame[4] & 0xf0U) | (frame[5] & 0x0fU)),
        uint8_t((frame[5] & 0xf0U) | (frame[6] & 0x0fU)),
    };

    unsigned point = 0, points = 0;
    for (unsigned i = 1; i < 4; ++i) {
        if (masks[i] & 0x10U) {
            point = 4 - i;
            ++points;
        }
    }
    const bool lowRange = (frame[8] & 0x80U) != 0;
    const bool automatic = function == MeterFunction::Auto;
    if (automatic) function = automaticFunction(frame);
    MeterUnit unit = MeterUnit::None;
    unsigned decimals = point;
    switch (function) {
    case MeterFunction::Auto:
        return {DataStatus::NoReading, "Auto waiting for input"};
    case MeterFunction::VoltageDc: case MeterFunction::VoltageAc:
        // Status bit 5 has occurred on unsettled frames with invalid voltage readings.
        if (voltage && annunciator == 0 && (flags & 0x21U) == 0 &&
            acDcMarker == (function == MeterFunction::VoltageAc ? 1U : 2U)) {
            unit = MeterUnit::Volt;
            // Low-range ACV and DCV carry the leading 1 and four decimals.
            // Higher ACV uses the point encoded in the segment stream (#86/#97).
            if (lowRange) decimals = 4;
            else if (function == MeterFunction::VoltageDc)
                decimals = (frame[3] & 0x10U) ? 3 : (frame[4] & 0x10U) ? 2 : (frame[5] & 0x10U) ? 1 : 0;
        }
        break;
    case MeterFunction::CurrentDc: case MeterFunction::CurrentAc:
        // Stock's low A range has four decimals even with no lit point (#101/#111).
        if (current && !annunciator && !flags && (point || lowRange) &&
            acDcMarker == (function == MeterFunction::CurrentAc ? 1U : 2U)) {
            unit = MeterUnit::Ampere;
            if (!point) decimals = 4;
        }
        break;
    case MeterFunction::MilliampsDc: case MeterFunction::MilliampsAc:
        // The milli annunciator is the low status bit. The sign is in the glyph
        // prefix, including positive readings with the milli bit set (#117).
        if (current && !annunciator && flags == 1 && point &&
            acDcMarker == (function == MeterFunction::MilliampsAc ? 1U : 2U))
            unit = MeterUnit::Milliampere;
        break;
    case MeterFunction::Diode:
        if (voltage && annunciator == 0x80U) {
            unit = MeterUnit::Volt;
            decimals = 3;
        }
        break;
    case MeterFunction::Resistance:
        if (!voltage && !current && (flags & 0x28U) == 0x20U && frame[9] == 0 &&
            (frame[8] & 0x7fU) == 0 && (annunciator == 0 || annunciator == 0x40)) {
            if (flags & 0x04U) {
                // Stock measures distinct bands with the same status, separated
                // by the range bit (#126): hundreds of ohms versus kilohms.
                unit = lowRange ? MeterUnit::KiloOhm : MeterUnit::MegaOhm;
                decimals = lowRange ? 1 : 3;
            } else {
                unit = annunciator == 0x40 ? MeterUnit::KiloOhm : MeterUnit::Ohm;
                if (!point) decimals = lowRange ? 4 : annunciator == 0x40 ? 3 : 0;
            }
        }
        break;
    case MeterFunction::Continuity:
        // EXP-205/206 captured shorted leads and OL with the 0x28 continuity status.
        if ((flags == 0x28U || (automatic && flags == 0x08U)) &&
            frame[8] == 0 && frame[9] == 0 && annunciator == 0)
            unit = MeterUnit::Ohm;
        break;
    case MeterFunction::Capacitance:
        if (!voltage && flags == 0x10 && (annunciator == 0x10 || annunciator == 0x20))
            unit = annunciator == 0x10 ? MeterUnit::Microfarad : MeterUnit::Nanofarad;
        break;
    case MeterFunction::Temperature:
        // EXP-205/206 captured the internal sensor, marked with extension 0x20.
        if (!flags && frame[8] == 0x20U && frame[9] == 0 && annunciator == 0)
            unit = MeterUnit::Celsius;
        break;
    default:
        return {DataStatus::Unsupported, "Meter function unavailable"};
    }
    if (unit == MeterUnit::None)
        return {DataStatus::NoReading, "Waiting for a settled reading", function};
    if (overload(masks)) return {DataStatus::Overload, "OL", function, unit};
    if (function == MeterFunction::Continuity &&
        (masks[1] & 0xefU) == 0xecU && (masks[2] & 0xefU) == 0xeeU && (masks[3] & 0xefU) == 0xc7U)
        return {DataStatus::NoReading, "PAS", function, unit};
    if (points > 1 && function != MeterFunction::VoltageDc)
        return {DataStatus::InvalidPacket, "Invalid meter decimal"};

    unsigned raw = 0;
    bool hadDigit = false;
    for (const uint8_t mask : masks) {
        const int decoded = glyph(mask);
        if (decoded < 0 && ((mask & 0xefU) != 0 || hadDigit))
            return {DataStatus::NoReading, "Waiting for a settled reading"};
        hadDigit |= decoded >= 0;
        raw = raw * 10U + (decoded < 0 ? 0U : static_cast<unsigned>(decoded));
    }
    if (!hadDigit) return {DataStatus::NoReading, "Waiting for a settled reading"};
    if (frame[2] & 8U) raw += 10000;
    const bool negative = (frame[2] & 0x10U) != 0;
    const char* sign = negative ? "-" : "";

    MeterDisplay result{DataStatus::Ok, {}, function, unit,
                        negative ? -static_cast<int32_t>(raw) : static_cast<int32_t>(raw),
                        static_cast<uint8_t>(decimals)};
    if (function == MeterFunction::VoltageAc)
        result.frequencyHz = static_cast<uint16_t>((uint16_t(frame[10]) << 8) | frame[11]);
    const char* suffix = unitText(unit, function);
    constexpr unsigned PowersOfTen[] = {1, 10, 100, 1000, 10000};
    const unsigned scale = PowersOfTen[decimals];
    if (decimals)
        std::snprintf(result.text, sizeof(result.text), "%s%u.%0*u %s",
                      sign, raw / scale, static_cast<int>(decimals), raw % scale, suffix);
    else
        std::snprintf(result.text, sizeof(result.text), "%s%u %s", sign, raw, suffix);
    return result;
}

} // namespace openosc::fnirsi
