#include "openosc/measurement/dmm/session.hpp"
#include <cstring>
#include <unity.h>

namespace {
using namespace openosc;

dmm::Result voltage(double value, uint64_t timeUs) {
    dmm::Result result;
    result.timestampUs = timeUs;
    result.primary = {value, Quantity::Voltage, DataStatus::Ok};
    result.kind = dmm::Kind::Dc;
    result.decimals = 3;
    std::strcpy(result.unit, "V");
    return result;
}

void manual_hold_and_relative_use_the_decoded_sample() {
    dmm::Session session;
    TEST_ASSERT_TRUE(session.acceptDecoded(voltage(1.0, 100000)));
    TEST_ASSERT_TRUE(session.hold(true));
    TEST_ASSERT_TRUE(session.acceptDecoded(voltage(1.2, 200000)));
    TEST_ASSERT_DOUBLE_WITHIN(.001, 1.0, session.displayed().primary.si);
    TEST_ASSERT_EQUAL_UINT64(1, session.statistics().count());
    TEST_ASSERT_TRUE(session.relative(true));
    TEST_ASSERT_TRUE(session.hold(false));
    TEST_ASSERT_TRUE(session.acceptDecoded(voltage(1.3, 300000)));
    TEST_ASSERT_DOUBLE_WITHIN(.001, .3, session.relative().apply(session.displayed()).si);
    TEST_ASSERT_FALSE(session.history().empty());
}

void stable_hold_and_reselect_keep_the_configured_mode() {
    dmm::Session session;
    dmm::HoldSettings options;
    options.mode = dmm::HoldMode::Stable;
    options.stableMs = 200;
    session.configureHold(options);
    TEST_ASSERT_TRUE(session.armHold(100000));
    for (unsigned i = 0; i < 4; ++i)
        TEST_ASSERT_TRUE(session.acceptDecoded(voltage(2.0, 200000 + 100000 * i)));
    TEST_ASSERT_TRUE(session.holding());
    TEST_ASSERT_EQUAL_UINT32(1, session.holdCycle().captures());
    const auto sequence = session.latest().sequence;
    session.clearReadings();
    TEST_ASSERT_FALSE(session.holding());
    TEST_ASSERT_FALSE(session.holdCycle().active());
    TEST_ASSERT_TRUE(session.history().empty());
    TEST_ASSERT_EQUAL_UINT(static_cast<unsigned>(DataStatus::NoData),
        static_cast<unsigned>(session.status(550000, 1000000)));
    TEST_ASSERT_TRUE(options == session.holdCycle().settings());
    TEST_ASSERT_TRUE(session.acceptDecoded(voltage(4.0, 600000)));
    TEST_ASSERT_EQUAL_UINT32(sequence + 1, session.latest().sequence);
    TEST_ASSERT_DOUBLE_WITHIN(.001, 4.0, session.displayed().primary.si);
}
}

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(manual_hold_and_relative_use_the_decoded_sample);
    RUN_TEST(stable_hold_and_reselect_keep_the_configured_mode);
    return UNITY_END();
}
