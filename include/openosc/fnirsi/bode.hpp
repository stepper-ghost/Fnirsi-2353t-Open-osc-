#pragma once

#include "openosc/acquisition/bode.hpp"
#include "openosc/fnirsi/generator.hpp"

namespace openosc::fnirsi {
inline constexpr uint64_t BodeMinimumMillihertz = 5000;
inline constexpr uint64_t BodeMaximumMillihertz = uint64_t(MaximumGeneratorSampleRate) * 1000 / GeneratorWavePoints;
inline constexpr unsigned BodeMaximumPoints = 64;
inline constexpr uint16_t BodeMinimumDriveCode = 1024, BodeMaximumDriveCode = 3072;

struct BodeSnapshot {
    scope::BodeSweep::State state = scope::BodeSweep::State::Idle;
    scope::BodeSweep::Failure failure = scope::BodeSweep::Failure::None;
    DataStatus status = DataStatus::NoData;
    // Static storage, overwritten by the next successfully started sweep.
    // Only the first `measured` entries are complete.
    const scope::BodePoint *points = nullptr;
    unsigned measured = 0, count = 0;

    bool running() const { return status == DataStatus::Busy; }
};

// Scope mode owns the hardware while a sweep runs. Call serviceBode in place
// of the regular Scope and generator services, and cancel before leaving Scope.
DataStatus startBode(const scope::BodeSettings &settings, uint16_t minimumCode = BodeMinimumDriveCode,
                     uint16_t maximumCode = BodeMaximumDriveCode);
void cancelBode();
void serviceBode(uint32_t now);
BodeSnapshot bodeSnapshot();
}
