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

} // namespace

MeterDisplay decodeMeterReport(MeterFunction function, const uint8_t (&frame)[12]) {
    if (frame[0] != 0x5a || frame[1] != 0xa5)
        return {DataStatus::InvalidPacket, "Invalid meter frame"};

    const unsigned annunciator = frame[6] & 0xf0U;
    const unsigned flags = frame[7];
    const bool voltage = (frame[8] & 0x7fU) == 2 && frame[9] == 0;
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
    const char* unit = nullptr;
    unsigned decimals = point;
    switch (function) {
    case MeterFunction::VoltageDc:
        // Status bit 5 has occurred on unsettled frames with invalid voltage readings.
        if (voltage && annunciator == 0 && (flags & 0x20U) == 0) {
            unit = "V DC";
            decimals = lowRange ? 4 : (frame[3] & 0x10U) ? 3 :
                (frame[4] & 0x10U) ? 2 : (frame[5] & 0x10U) ? 1 : 0;
        }
        break;
    case MeterFunction::Diode:
        if (voltage && annunciator == 0x80U) {
            unit = "V";
            decimals = 3;
        }
        break;
    case MeterFunction::Resistance:
        if (!voltage && (flags & 0x28U) == 0x20U && (annunciator == 0 || annunciator == 0x40)) {
            unit = annunciator == 0x40 || (flags & 0x04U) ? "kOhm" : "Ohm";
            if (flags & 0x04U) decimals = 1;
            else if (!point) decimals = lowRange ? 4 : annunciator == 0x40 ? 3 : 0;
        }
        break;
    case MeterFunction::Continuity:
        // EXP-205/206 captured shorted leads and OL with the 0x28 continuity status.
        if (flags == 0x28U && frame[8] == 0 && frame[9] == 0 && annunciator == 0)
            unit = "Ohm";
        break;
    case MeterFunction::Capacitance:
        if (!voltage && flags == 0x10 && (annunciator == 0x10 || annunciator == 0x20))
            unit = annunciator == 0x10 ? "uF" : "nF";
        break;
    case MeterFunction::Temperature:
        // EXP-205/206 captured the internal sensor, marked with extension 0x20.
        if (!flags && frame[8] == 0x20U && frame[9] == 0 && annunciator == 0)
            unit = "C";
        break;
    default:
        return {DataStatus::Unsupported, "Meter function unavailable"};
    }
    if (!unit) return {DataStatus::NoReading, "Waiting for a settled reading"};
    if (overload(masks)) return {DataStatus::Overload, "OL"};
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
    const char* sign = (frame[2] & 0x10U) || (function == MeterFunction::VoltageDc && (flags & 1U)) ? "-" : "";

    MeterDisplay result{DataStatus::Ok, {}};
    constexpr unsigned PowersOfTen[] = {1, 10, 100, 1000, 10000};
    const unsigned scale = PowersOfTen[decimals];
    if (decimals)
        std::snprintf(result.text, sizeof(result.text), "%s%u.%0*u %s",
                      sign, raw / scale, static_cast<int>(decimals), raw % scale, unit);
    else
        std::snprintf(result.text, sizeof(result.text), "%s%u %s", sign, raw, unit);
    return result;
}

} // namespace openosc::fnirsi
