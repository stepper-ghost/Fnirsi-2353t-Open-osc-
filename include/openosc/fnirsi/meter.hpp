#pragma once

#include "openosc/data/status.hpp"

namespace openosc::fnirsi {

enum class MeterFunction : uint8_t {
    Auto, VoltageDc, VoltageAc, Resistance, Diode, Continuity, Capacitance,
    CurrentDc, CurrentAc, MilliampsDc, MilliampsAc, Temperature,
};

struct MeterDisplay {
    DataStatus status = DataStatus::NoData;
    char text[32]{};
};

// Only report formats and front-end states supported by the reference captures
// are accepted. Selection returns false without touching hardware otherwise.
bool meterFunctionSupported(MeterFunction function);
bool startMeter(MeterFunction function);
void stopMeter();
DataStatus serviceMeter(uint32_t now);
const char* meterReading();
uint32_t meterReadingSequence();
uint32_t meterReadingTimeMs();
MeterDisplay decodeMeterReport(MeterFunction function, const uint8_t (&frame)[12]);

} // namespace openosc::fnirsi
