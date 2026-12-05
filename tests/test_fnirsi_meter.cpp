#include "openosc/fnirsi/meter.hpp"

#include <cassert>
#include <cstring>

using openosc::DataStatus;
using openosc::fnirsi::decodeMeterReport;
using openosc::fnirsi::MeterFunction;

int main() {
    // OpenScope-2C53T e5fdee06679d, EXP-71. The unused final three bytes
    // contain transport metadata and play no role in the numeric format.
    const uint8_t negativeCell[12] = {0x5a, 0xa5, 0xfe, 0x07, 0xca, 0x87, 0x0f, 0, 0x82};
    const uint8_t lowOhms[12] = {0x5a, 0xa5, 0xc4, 0xcf, 0x9f, 0x8a, 0x0a, 0x20, 0};
    const uint8_t resistor220[12] = {0x5a, 0xa5, 0xa4, 0xad, 0xed, 0x4b, 0x4e, 0x20, 0x80};
    const uint8_t resistor1K[12] = {0x5a, 0xa5, 0xec, 0x0b, 0xea, 0x8b, 0x4f, 0x20, 0x80};
    const uint8_t capacitorNf[12] = {0x5a, 0xa5, 0xe4, 0xe7, 0x5b, 0xce, 0x27, 0x10, 0};
    const uint8_t capacitorUf[12] = {0x5a, 0xa5, 0xa4, 0xad, 0xed, 0x9f, 0x1f, 0x10, 0};
    const uint8_t diode[12] = {0x5a, 0xa5, 0xe0, 0xfb, 0x87, 0xef, 0x8b, 0, 0x02};
    const uint8_t unverifiedVolts[12] = {0x5a, 0xa5, 0xcc, 0x47, 0xfe, 0xeb, 0x47, 0x20, 0};
    const uint8_t incompleteFrame[12] = {0x5a, 0x5a};
    // EXP-205/206, live records on unit #2.
    const uint8_t continuityShort[12] = {0x5a, 0xa5, 0x00, 0xe0, 0x1b, 0x8a, 0x0a, 0x28, 0, 0, 1, 0x35};
    const uint8_t continuityOpen[12] = {0x5a, 0xa5, 0x00, 0xe0, 0x7b, 0x01, 0x00, 0x28, 0, 0, 1, 0x33};
    const uint8_t internalTemperature[12] = {0x5a, 0xa5, 0x00, 0x00, 0x80, 0xef, 0x0b, 0, 0x20, 0, 1, 0x34};

    const auto check = [](MeterFunction function, const uint8_t (&frame)[12], const char* text) {
        const auto result = decodeMeterReport(function, frame);
        assert(result.status == DataStatus::Ok);
        assert(std::strcmp(result.text, text) == 0);
    };
    check(MeterFunction::VoltageDc, negativeCell, "-1.6153 V DC");
    check(MeterFunction::Resistance, lowOhms, "99.77 Ohm");
    check(MeterFunction::Resistance, resistor220, "0.2204 kOhm");
    check(MeterFunction::Resistance, resistor1K, "1.0103 kOhm");
    check(MeterFunction::Capacitance, capacitorNf, "60.45 nF");
    check(MeterFunction::Capacitance, capacitorUf, "228.3 uF");
    check(MeterFunction::Diode, diode, "0.630 V");
    check(MeterFunction::Continuity, continuityShort, "0.17 Ohm");
    check(MeterFunction::Temperature, internalTemperature, "30 C");
    assert(decodeMeterReport(MeterFunction::Continuity, continuityOpen).status == DataStatus::Overload);
    assert(decodeMeterReport(MeterFunction::Continuity, lowOhms).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Resistance, continuityShort).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Temperature, capacitorNf).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, diode).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Diode, negativeCell).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, unverifiedVolts).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, incompleteFrame).status == DataStatus::InvalidPacket);
    assert(decodeMeterReport(MeterFunction::VoltageAc, negativeCell).status == DataStatus::Unsupported);
}
