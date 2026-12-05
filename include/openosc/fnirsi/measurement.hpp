#pragma once

#include "openosc/acquisition/analysis.hpp"
#include "openosc/fnirsi/factory_scope_calibration.hpp"
#include "openosc/fnirsi/scope_calibration.hpp"

namespace openosc::fnirsi {
inline constexpr uint32_t AcquisitionSamples = 1024;
inline constexpr uint8_t DefaultTimebase = 0x10;
inline constexpr uint8_t FirstAcquisitionRange = 4, LastAcquisitionRange = 9;

enum class AcquisitionSlope : uint8_t { Either, Rising, Falling };

struct AcquisitionSettings {
    uint8_t timebase = DefaultTimebase;
    uint8_t range[2] = {5, 5};
    scope::Coupling coupling[2] = {scope::Coupling::Dc, scope::Coupling::Dc};
    int16_t triggerLevel = 45;
    scope::TriggerMode triggerMode = scope::TriggerMode::Auto;
    AcquisitionSlope triggerSlope = AcquisitionSlope::Either;

    bool valid() const;
};

Rational acquisitionRate(uint8_t code);
DataStatus initializeAcquisition();
DataStatus resumeAcquisition();
AcquisitionSettings acquisitionSettings();
DataStatus configureAcquisition(const AcquisitionSettings &settings);
DataStatus armAcquisition();
bool acquisitionSingleComplete();
DataStatus setAcquisitionTimebase(uint8_t code);
DataStatus setAcquisitionTriggerLevel(int16_t signedCode);
int16_t acquisitionTriggerLevel();
FactoryScopeTrim factoryAcquisitionTrim(scope::Channel channel);

// User measurements for the current hardware range and coupling. Stored in RAM only.
// Already captured frames keep their previous metadata.
DataStatus setAcquisitionCalibration(scope::Channel channel, ScopeCalibrationPoint first, ScopeCalibrationPoint second);
DataStatus clearAcquisitionCalibration(scope::Channel channel);
ScopeCalibration acquisitionCalibration(scope::Channel channel);
DataStatus serviceAcquisition(uint32_t now);

// The view borrows the latest accepted record. Consume it before calling serviceAcquisition again.
scope::FrameView acquisitionFrame();
}
