#pragma once

#include <cstdint>

namespace openosc::fnirsi {
inline constexpr uint32_t AcquisitionSamples = 1024;
using AcquisitionChannel = uint8_t[AcquisitionSamples];

struct CaptureAlignment {
    uint32_t origin = 0;
    uint32_t triggerIndex = 0;
    bool rising = false;
    bool valid = false;
};

// For a record confirmed by a PC0 handover. The channels share a write
// pointer; the level comparator is CH1. An ambiguous origin or crossing
// returns an invalid alignment.
CaptureAlignment alignHandover(const AcquisitionChannel &first, const AcquisitionChannel &second, uint8_t level);
}
