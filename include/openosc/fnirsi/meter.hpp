#pragma once

#include "openosc/data/status.hpp"

namespace openosc::fnirsi {

enum class MeterFunction : uint8_t {
    Auto, VoltageDc, VoltageAc, Resistance, Diode, Continuity, Capacitance,
    CurrentDc, CurrentAc, MilliampsDc, MilliampsAc, Temperature,
};

enum class MeterUnit : uint8_t {
    None, Volt, Ampere, Milliampere, Ohm, KiloOhm, MegaOhm,
    Nanofarad, Microfarad, Celsius,
};

struct MeterDisplay {
    DataStatus status = DataStatus::NoData;
    char text[32]{};
    MeterFunction function = MeterFunction::Auto; // Function actually decoded in Auto.
    MeterUnit unit = MeterUnit::None;
    int32_t mantissa = 0;
    uint8_t decimals = 0;
    uint16_t frequencyHz = 0; // Zero when the meter has no frequency.
};

// Only report formats and front-end states supported by the reference captures
// are accepted. Selection returns false without touching hardware otherwise.
bool meterFunctionSupported(MeterFunction function);
bool startMeter(MeterFunction function);
void stopMeter();
DataStatus serviceMeter(uint32_t now);
const char* meterReading();
const MeterDisplay& meterResult();
// Last complete report after selector confirmation and the settling discard.
bool meterRawReport(uint8_t (&output)[12]);
uint32_t meterReadingSequence();
uint32_t meterReadingTimeMs();
MeterDisplay decodeMeterReport(MeterFunction function, const uint8_t (&frame)[12]);

} // namespace openosc::fnirsi
