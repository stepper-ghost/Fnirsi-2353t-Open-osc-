#include "openosc/fnirsi/bode.hpp"
#include "openosc/fnirsi/measurement.hpp"

#include <cassert>
#include <cmath>

namespace {
using namespace openosc;
using namespace openosc::fnirsi;
using Sweep = scope::BodeSweep;

uint32_t clockMs = UINT32_MAX - 100;
bool generatorOn = false;
bool calibrated = true;
bool timingVerified = true;
bool captureFault = false;
bool refuseGenerator = false;
bool refuseRestoreOnce = false;
uint32_t sequence = 0, drivenAt = 0, sweptFrames = 0, stops = 0;
double actualHz = 0;
AcquisitionSettings capture;
AcquisitionSettings original;
uint16_t banks[AcquisitionSamples];
scope::FrameView captured;

void serviceUntilDone() {
    for (unsigned i = 0; i < 1000 && bodeSnapshot().running(); ++i) {
        clockMs += 40;
        serviceBode(clockMs);
    }
    assert(!bodeSnapshot().running());
}

void assertRestored() {
    assert(!generatorOn);
    assert(capture.timebase == original.timebase && capture.triggerMode == original.triggerMode
        && capture.triggerSlope == original.triggerSlope && capture.triggerLevel == original.triggerLevel);
    for (unsigned i = 0; i < 2; ++i)
        assert(capture.range[i] == original.range[i] && capture.coupling[i] == original.coupling[i]);
}
}

namespace openosc::fnirsi {
uint32_t milliseconds() { return clockMs; }
AcquisitionSettings acquisitionSettings() { return capture; }
bool acquisitionSingleComplete() { return false; }
DataStatus armAcquisition() { return DataStatus::Ok; }
DataStatus configureAcquisition(const AcquisitionSettings &settings) {
    if (settings.triggerMode == original.triggerMode && refuseRestoreOnce) {
        assert(!generatorOn); // Every restore is performed after shutting off the DAC.
        refuseRestoreOnce = false;
        return DataStatus::HardwareError;
    }
    capture = settings;
    return DataStatus::Ok;
}
DataStatus resumeAcquisition() {
    captured = {};
    return DataStatus::Ok;
}
Rational acquisitionRate(uint8_t code) {
    constexpr uint32_t rates[] = {499301, 249791, 124900, 49908, 24949, 12504, 5002};
    return code >= 0x0e && code <= 0x14 ? Rational{rates[code - 0x0e], 10} : Rational{};
}
ScopeCalibration acquisitionCalibration(scope::Channel channel) {
    return {calibrated ? (channel == scope::Channel::Ch1 ? 0.01 : 0.02) : 0, 0};
}
DataStatus serviceAcquisition(uint32_t now) {
    if (captureFault) return DataStatus::HardwareError;
    assert(generatorOn && capture.triggerMode == scope::TriggerMode::Auto);
    assert(capture.triggerSlope == AcquisitionSlope::Either && capture.triggerLevel == original.triggerLevel);
    for (unsigned i = 0; i < 2; ++i)
        assert(capture.range[i] == original.range[i] && capture.coupling[i] == original.coupling[i]);
    const Rational rate = acquisitionRate(capture.timebase);
    assert(rate.valid() && actualHz < rate.value() * scope::BodeTone::MaximumFraction);
    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.samples = metadata.ring = AcquisitionSamples;
    metadata.sequence = ++sequence;
    metadata.timestampUs = uint64_t(now) * 1000;
    metadata.samplesPerSecond = rate;
    metadata.triggered = true;
    metadata.triggerIndex = AcquisitionSamples / 2;
    metadata.timingVerified = timingVerified;
    metadata.correctParallelAdcGlitches = false;
    for (unsigned i = 0; i < 2; ++i) {
        metadata.channels[i].coupling = original.coupling[i];
        metadata.channels[i].voltsPerCode = acquisitionCalibration(scope::Channel(i)).voltsPerCode;
        metadata.channels[i].calibrated = calibrated;
    }
    constexpr double Pi = 3.14159265358979323846;
    for (unsigned i = 0; i < AcquisitionSamples; ++i) {
        const double phase = i * 2 * Pi * actualHz / rate.value();
        const auto first = int8_t(std::lround(60 * std::sin(phase)));
        // Early captures have an intentionally wrong gain. A measurement
        // leaking across the settle boundary or handover guard would fail.
        const int amplitude = now - drivenAt <= 100 ? 40 : 15;
        const auto second = int8_t(std::lround(amplitude * std::sin(phase + Pi / 6)));
        banks[i] = uint16_t(uint8_t(first) | uint16_t(uint8_t(second)) << 8);
    }
    const uint16_t *views[4] = {banks};
    captured = scope::FrameView(metadata, views, AcquisitionSamples);
    ++sweptFrames;
    return DataStatus::Ok;
}
scope::FrameView acquisitionFrame() { return captured; }
DataStatus startGenerator(const uint16_t *samples, size_t count, Rational rate, Rational &actual) {
    if (refuseGenerator) return DataStatus::HardwareError;
    assert(count == GeneratorWavePoints && samples[0] == 2048);
    assert(samples[count / 4] == 3072 && samples[count * 3 / 4] == 1024);
    assert(rate.value() <= MaximumGeneratorSampleRate);
    actual = rate;
    actualHz = rate.value() / double(count);
    generatorOn = true;
    drivenAt = clockMs;
    return DataStatus::Ok;
}
void stopGenerator() { generatorOn = false; ++stops; }
DataStatus serviceGenerator() { return generatorOn ? DataStatus::Ok : DataStatus::NoData; }
}

int main() {
    original.timebase = 0x0f;
    original.triggerMode = scope::TriggerMode::Normal;
    original.triggerSlope = AcquisitionSlope::Falling;
    original.range[1] = 7;
    original.coupling[1] = scope::Coupling::Ac;
    capture = original;

    scope::BodeSettings settings{10000, 100000, 1, 100, 2};
    calibrated = false;
    assert(startBode(settings) == DataStatus::Uncalibrated && !generatorOn);
    calibrated = true;
    assert(startBode(settings, 4000, 3500) == DataStatus::InvalidArgument && !generatorOn);
    assert(startBode(settings) == DataStatus::Ok && startBode(settings) == DataStatus::Busy);
    refuseRestoreOnce = true;
    serviceUntilDone();
    assertRestored();
    const auto done = bodeSnapshot();
    assert(done.state == Sweep::State::Done && done.status == DataStatus::Ok && stops == 1);
    assert(done.count == 2 && done.measured == 2 && sweptFrames >= 6);
    for (unsigned i = 0; i < done.measured; ++i) {
        const auto &point = done.points[i];
        assert(point.valid() && point.phased() && point.range[0] == 5 && point.range[1] == 7);
        assert(std::abs(point.frequencyHz - (i ? 100 : 10)) < 0.1);
        assert(std::abs(point.gainDb + 6.0206) < 0.1 && std::abs(point.phaseDeg - 30) < 0.5);
    }

    assert(startBode(settings) == DataStatus::Ok);
    serviceBode(clockMs);
    assert(generatorOn);
    cancelBode();
    assertRestored();
    assert(bodeSnapshot().state == Sweep::State::Cancelled && stops == 2);

    timingVerified = false;
    assert(startBode(settings) == DataStatus::Ok);
    serviceUntilDone();
    assertRestored();
    const auto rejected = bodeSnapshot();
    assert(rejected.state == Sweep::State::Done && rejected.status == DataStatus::NoData && stops == 3);
    assert(rejected.points[0].flags == scope::BodePoint::NoFrame && rejected.points[1].flags == scope::BodePoint::NoFrame);
    timingVerified = true;

    captureFault = true;
    assert(startBode(settings) == DataStatus::Ok);
    serviceUntilDone();
    assertRestored();
    assert(bodeSnapshot().failure == Sweep::Failure::Capture && stops == 4);
    captureFault = false;

    refuseGenerator = true;
    assert(startBode(settings) == DataStatus::Ok);
    serviceUntilDone();
    assertRestored();
    assert(bodeSnapshot().failure == Sweep::Failure::Generator && stops == 5);
}
