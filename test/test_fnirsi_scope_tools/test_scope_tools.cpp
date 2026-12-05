#include "openosc/fnirsi/scope_tools.hpp"
#include "openosc/fnirsi/scope_calibration.hpp"

#include <unity.h>
#include <limits>

namespace {
using namespace openosc;

void measures_signed_codes_in_capture_order() {
    const uint16_t wave[] = {0x057f, 0x0680, 0x0796, 0x0828};
    const uint16_t* banks[] = {wave, nullptr, nullptr, nullptr};
    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.samplesPerSecond = {12500, 1};
    metadata.correctParallelAdcGlitches = false;
    metadata.ring = 4;
    metadata.samples = 3;
    metadata.origin = 3;
    const scope::FrameView frame(metadata, banks, 4);
    TEST_ASSERT_TRUE(frame.valid());

    // CH1 wrapped to [40, 127, -128], CH2 wrapped to [8, 5, 6].
    const auto first = fnirsi::readScopeMeasurements(frame, scope::Channel::Ch1);
    TEST_ASSERT_EQUAL_UINT32(3, first.samples);
    TEST_ASSERT_EQUAL_INT(-128, first.minimum);
    TEST_ASSERT_EQUAL_INT(127, first.maximum);
    TEST_ASSERT_EQUAL_UINT16(255, first.peakToPeak());
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, 13.0, first.mean);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, std::sqrt((1600 + 16129 + 16384) / 3.0), first.rms);

    const auto second = fnirsi::readScopeMeasurements(frame, scope::Channel::Ch2);
    TEST_ASSERT_EQUAL_UINT32(3, second.samples);
    TEST_ASSERT_EQUAL_INT(5, second.minimum);
    TEST_ASSERT_EQUAL_INT(8, second.maximum);
    TEST_ASSERT_EQUAL_UINT16(3, second.peakToPeak());
}

void refuses_a_missing_channel() {
    const uint16_t data[] = {2, 1};
    const uint16_t* banks[] = {data, nullptr, nullptr, nullptr};
    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.samplesPerSecond = {12500, 1};
    metadata.samples = metadata.ring = 2;
    metadata.channels[1].enabled = false;
    const scope::FrameView frame(metadata, banks, 2);
    TEST_ASSERT_TRUE(frame.valid());
    TEST_ASSERT_EQUAL_UINT32(0, fnirsi::readScopeMeasurements(frame, scope::Channel::Ch2).samples);
    TEST_ASSERT_EQUAL_UINT32(0, fnirsi::readScopeMeasurements({}, scope::Channel::Ch1).samples);
}

void preserves_center_and_clips_pan_to_capture() {
    fnirsi::ScopeViewport view;
    view.pan(0, true);
    TEST_ASSERT_EQUAL_UINT32(0, view.window(0).count);
    view.zoom(1024, true);
    auto window = view.window(1024);
    TEST_ASSERT_EQUAL_UINT32(256, window.first);
    TEST_ASSERT_EQUAL_UINT32(512, window.count);
    TEST_ASSERT_TRUE(window.contains(512));
    TEST_ASSERT_FALSE(window.contains(768));
    for (unsigned i = 0; i < 10; ++i) view.pan(1024, true);
    TEST_ASSERT_EQUAL_UINT32(512, view.window(1024).first);
    for (unsigned i = 0; i < 10; ++i) view.pan(1024, false);
    TEST_ASSERT_EQUAL_UINT32(0, view.window(1024).first);
    for (unsigned i = 0; i < 10; ++i) view.zoom(1024, true);
    TEST_ASSERT_EQUAL_UINT32(16, view.magnification());
    TEST_ASSERT_EQUAL_UINT32(64, view.window(1024).count);
    TEST_ASSERT_EQUAL_UINT32(1, view.window(1).count);
    TEST_ASSERT_EQUAL_UINT32(0, view.window(1).first);
    view.fit();
    TEST_ASSERT_EQUAL_UINT32(0, view.window(1024).first);
    TEST_ASSERT_EQUAL_UINT32(1024, view.window(1024).count);
}

void fits_explicit_voltage_references_and_applies_offset_to_rms() {
    const auto calibration = fnirsi::ScopeCalibration::fromPoints({52.5, 1}, {-47.5, -1});
    TEST_ASSERT_TRUE(calibration.valid());
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, 0.02, calibration.voltsPerCode);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, 2.5, calibration.zeroCode);

    scope::ChannelMetadata channel;
    const fnirsi::ScopeMeasurements raw{2, -48, 52, 2, std::sqrt(2504.0)};
    TEST_ASSERT_FALSE(fnirsi::scopeVoltages(raw, channel).valid);
    channel.calibrated = true;
    channel.voltsPerCode = calibration.voltsPerCode;
    channel.zeroCode = calibration.zeroCode;
    const auto volts = fnirsi::scopeVoltages(raw, channel);
    TEST_ASSERT_TRUE(volts.valid);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, -1.01, volts.minimum);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, 0.99, volts.maximum);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, 2.0, volts.peakToPeak());
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, -0.01, volts.mean);
    TEST_ASSERT_DOUBLE_WITHIN(0.000001, std::sqrt(1.0001), volts.rms);
}

void refuses_rail_points_nonpositive_gain_and_nonfinite_references() {
    using fnirsi::ScopeCalibration;
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({-128, -1}, {40, 1}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({-40, -1}, {127, 1}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({40, 1}, {40.1, 2}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({-40, 1}, {40, -1}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({-40, 1}, {40, 1}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({-40, std::numeric_limits<double>::infinity()}, {40, 1}).valid());
    TEST_ASSERT_FALSE(ScopeCalibration::fromPoints({std::numeric_limits<double>::quiet_NaN(), -1}, {40, 1}).valid());
}
}

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(measures_signed_codes_in_capture_order);
    RUN_TEST(refuses_a_missing_channel);
    RUN_TEST(preserves_center_and_clips_pan_to_capture);
    RUN_TEST(fits_explicit_voltage_references_and_applies_offset_to_rms);
    RUN_TEST(refuses_rail_points_nonpositive_gain_and_nonfinite_references);
    return UNITY_END();
}
