#include "openosc/acquisition/mailbox.hpp"
#include "openosc/decode/job.hpp"
#include <unity.h>

using namespace openosc;

namespace {
constexpr unsigned Bit = 16;
constexpr uint8_t Payload = 0xA6;
uint16_t samples[32 * Bit];

scope::FrameView uartRecord(bool timeVerified, bool encodeByte) {
    for (unsigned i = 0; i < sizeof samples / sizeof *samples; ++i) {
        const unsigned bit = i / Bit;
        const bool high = !encodeByte || bit < 14 || bit >= 23 ||
            (bit > 14 && ((Payload >> (bit - 15)) & 1));
        samples[i] = uint8_t(high ? 60 : -40);
    }
    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.samples = metadata.ring = sizeof samples / sizeof *samples;
    metadata.timingVerified = timeVerified;
    metadata.samplesPerSecond = {Bit * 9600, 1};
    const uint16_t *banks[] = {samples, nullptr, nullptr, nullptr};
    return {metadata, banks, metadata.samples};
}

const decoding::ResultSet &run(decoding::DecodeJob &job, scope::FrameView frame, bool raw) {
    decoding::Settings settings;
    settings.enabled = true;
    settings.protocol = decoding::Protocol::Uart;
    settings.uart.baud = 9600;
    job.configure(settings);
    job.useRawThresholds(raw);
    scope::FrameMailbox mailbox;
    scope::FrameLease lease;
    TEST_ASSERT_TRUE(mailbox.begin());
    TEST_ASSERT_TRUE(mailbox.publish(frame));
    TEST_ASSERT_TRUE(mailbox.acquire(lease));
    if (job.offer(lease)) {
        for (unsigned i = 0; i < 16 && job.running(); ++i) job.step({});
    }
    TEST_ASSERT_FALSE(job.running());
    TEST_ASSERT_NOT_NULL(job.results().published());
    return *job.results().published();
}

void raw_uart_decodes_without_voltage_scale() {
    decoding::DecodeJob job;
    const auto &result = run(job, uartRecord(true, true), true);
    TEST_ASSERT_EQUAL_INT(int(decoding::DecodeStatus::Done), int(result.status));
    TEST_ASSERT_FALSE(result.levelsKnown);
    TEST_ASSERT_EQUAL_UINT(1, result.count());
    const auto &event = result.event(0);
    TEST_ASSERT_EQUAL_UINT(decoding::protocols::UartData, event.kind);
    TEST_ASSERT_EQUAL_UINT(Payload, *result.pool(event.payload));
}

void raw_decoder_requires_verified_timing() {
    decoding::DecodeJob job;
    const auto &result = run(job, uartRecord(false, true), true);
    TEST_ASSERT_EQUAL_INT(int(decoding::DecodeStatus::Timing), int(result.status));
}

void raw_decoder_rejects_flat_signal() {
    decoding::DecodeJob job;
    const auto &result = run(job, uartRecord(true, false), true);
    TEST_ASSERT_EQUAL_INT(int(decoding::DecodeStatus::OutOfRange), int(result.status));
}

void calibrated_decoder_path_still_requires_scale() {
    decoding::DecodeJob job;
    const auto &result = run(job, uartRecord(true, true), false);
    TEST_ASSERT_EQUAL_INT(int(decoding::DecodeStatus::NoScale), int(result.status));
}
}

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(raw_uart_decodes_without_voltage_scale);
    RUN_TEST(raw_decoder_requires_verified_timing);
    RUN_TEST(raw_decoder_rejects_flat_signal);
    RUN_TEST(calibrated_decoder_path_still_requires_scale);
    return UNITY_END();
}
