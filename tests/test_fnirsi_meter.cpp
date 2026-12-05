#include "openosc/fnirsi/meter.hpp"

#include <cassert>
#include <cstring>

using openosc::DataStatus;
using openosc::fnirsi::decodeMeterReport;
using openosc::fnirsi::MeterFunction;
using openosc::fnirsi::MeterUnit;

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
    // Stock ACV captures from OpenScope-2C53T #86/#97.
    const uint8_t ac1kHz[12] = {0x5a, 0xa5, 0xcd, 0x87, 0xef, 0x0b, 0x0a, 0, 0x82, 0, 0x03, 0xe9};
    const uint8_t ac120V[12] = {0x5a, 0xa5, 0xad, 0xed, 0xdb, 0x8f, 0x0a, 0, 0x02, 0, 0, 0x3b};
    // Stock frames with real current from Metalaria/fnirsi-2c53t-link 935657e
    // (meter_dc_current.txt, meter_ac_current.txt; OpenScope-2C53T #111/#117).
    const uint8_t dcMilliamps[12] = {0x5a, 0xa5, 0xc6, 0xf7, 0x4b, 0x4e, 0x0e, 1, 1, 0, 0x01, 0x11};
    const uint8_t dcAmperes[12] = {0x5a, 0xa5, 0xd6, 0x0f, 0xaa, 0x4d, 0x0e, 0, 0x81, 0, 0x01, 0x18};
    const uint8_t acMilliamps[12] = {0x5a, 0xa5, 0x05, 0xfa, 0xeb, 0x8b, 0x0a, 1, 1, 0, 0, 0};
    const uint8_t acAmperes[12] = {0x5a, 0xa5, 0xe5, 0xeb, 0x0b, 0x0a, 0x0a, 0, 0x81, 0, 0, 0};
    // Auto stock stream from meter_auto_megaohm.txt at the same commit.
    const uint8_t autoText[12] = {0x5a, 0xa5, 0xe4, 0x2e, 0x63, 0x25, 0x07, 0, 0, 0, 0, 0xc6};
    const uint8_t autoMegaohms[12] = {0x5a, 0xa5, 0x44, 0x5e, 0xee, 0x0f, 0x0a, 0x24, 0, 0, 0, 0xc8};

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
    check(MeterFunction::VoltageAc, ac1kHz, "1.5301 V AC");
    check(MeterFunction::VoltageAc, ac120V, "120.97 V AC");
    check(MeterFunction::MilliampsDc, dcMilliamps, "5.044 mA DC");
    check(MeterFunction::CurrentDc, dcAmperes, "-0.9124 A DC");
    check(MeterFunction::MilliampsAc, acMilliamps, "1.007 mA AC");
    check(MeterFunction::CurrentAc, acAmperes, "0.0011 A AC");
    check(MeterFunction::Auto, negativeCell, "-1.6153 V DC");
    check(MeterFunction::Auto, autoMegaohms, "4.481 MOhm");
    assert(decodeMeterReport(MeterFunction::Auto, autoText).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Continuity, continuityOpen).status == DataStatus::Overload);
    assert(decodeMeterReport(MeterFunction::Continuity, lowOhms).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Resistance, continuityShort).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Temperature, capacitorNf).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, diode).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::Diode, negativeCell).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, unverifiedVolts).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, incompleteFrame).status == DataStatus::InvalidPacket);
    assert(decodeMeterReport(MeterFunction::VoltageAc, negativeCell).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::VoltageDc, ac1kHz).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::CurrentDc, dcMilliamps).status == DataStatus::NoReading);
    assert(decodeMeterReport(MeterFunction::MilliampsDc, acMilliamps).status == DataStatus::NoReading);
    const auto ac = decodeMeterReport(MeterFunction::VoltageAc, ac1kHz);
    assert(ac.function == MeterFunction::VoltageAc && ac.unit == MeterUnit::Volt);
    assert(ac.mantissa == 15301 && ac.decimals == 4 && ac.frequencyHz == 1001);
    const auto autoReport = decodeMeterReport(MeterFunction::Auto, autoMegaohms);
    assert(autoReport.function == MeterFunction::Resistance && autoReport.unit == MeterUnit::MegaOhm);
    assert(autoReport.mantissa == 4481 && autoReport.decimals == 3 && autoReport.frequencyHz == 0);
}
