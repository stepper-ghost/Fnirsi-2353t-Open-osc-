#pragma once

#include "openosc/acquisition/frame.hpp"

namespace openosc::fnirsi {
inline constexpr uint32_t AcquisitionSamples = 1024;
inline constexpr uint8_t DefaultTimebase = 0x10;

Rational acquisitionRate(uint8_t code);
DataStatus initializeAcquisition();
DataStatus resumeAcquisition();
DataStatus setAcquisitionTimebase(uint8_t code);
DataStatus setAcquisitionTriggerLevel(int16_t signedCode);
DataStatus serviceAcquisition(uint32_t now);

// The view borrows the latest accepted record. Consume it before calling serviceAcquisition again.
scope::FrameView acquisitionFrame();
}
