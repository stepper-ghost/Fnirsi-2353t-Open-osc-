#pragma once

#include "openosc/acquisition/frame.hpp"
#include "openosc/fnirsi/scope_calibration.hpp"

namespace openosc::fnirsi {
inline constexpr uint32_t AcquisitionSamples = 1024;
inline constexpr uint8_t DefaultTimebase = 0x10;

Rational acquisitionRate(uint8_t code);
DataStatus initializeAcquisition();
DataStatus resumeAcquisition();
DataStatus setAcquisitionTimebase(uint8_t code);
DataStatus setAcquisitionTriggerLevel(int16_t signedCode);
int16_t acquisitionTriggerLevel();
// User measurements for the current fixed hardware range and coupling. Stored in RAM only.
// Already captured frames keep their previous metadata.
DataStatus setAcquisitionCalibration(scope::Channel channel, ScopeCalibrationPoint first, ScopeCalibrationPoint second);
DataStatus clearAcquisitionCalibration(scope::Channel channel);
ScopeCalibration acquisitionCalibration(scope::Channel channel);
DataStatus serviceAcquisition(uint32_t now);

// The view borrows the latest accepted record. Consume it before calling serviceAcquisition again.
scope::FrameView acquisitionFrame();
}
