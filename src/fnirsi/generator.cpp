#include "openosc/fnirsi/generator.hpp"
#include "openosc/fnirsi/board.hpp"
#include "openosc/platform/timer_plan.hpp"

namespace openosc::fnirsi {
namespace {
// Stock V1.2.0 DAC2 path: OpenScope-2C53T reverse engineering report
// FUN_08022d40_ripcord_reconcile_2026-06-13.md, contracts 7 and 8.
constexpr uintptr_t Crm = 0x40021000;
constexpr uintptr_t GpioA = 0x40010800;
constexpr uintptr_t Dac = 0x40007400;
constexpr uintptr_t Timer7 = 0x40001400;
constexpr uintptr_t Dma2 = 0x40020400;
constexpr uintptr_t DmaChannel4 = Dma2 + 0x44;
constexpr uint32_t Channel4Error = 1u << 15;
constexpr uint32_t Channel4Complete = 1u << 13;
constexpr uint32_t Channel4Flags = 15u << 12;

alignas(4) uint16_t table[MaximumGeneratorPoints];
bool initialized = false;
bool running = false;
uint32_t transferTimeoutMs;
uint32_t transferDeadline;

volatile uint32_t &reg(uintptr_t address) { return *reinterpret_cast<volatile uint32_t *>(address); }
}

void stopGenerator() {
    if (!initialized) return;
    reg(Timer7) = 0;
    reg(DmaChannel4) = 0;
    reg(Dac) &= 0xffff; // Preserve CH1's acquisition reference.
    reg(Dma2 + 4) = Channel4Flags;
    running = false;
}

DataStatus startGenerator(const uint16_t *samples, size_t count, Rational sampleRate, Rational &actualSampleRate) {
    if (!samples || count < 2 || count > MaximumGeneratorPoints || !sampleRate.valid())
        return DataStatus::InvalidArgument;
    for (size_t i = 0; i < count; ++i)
        if (samples[i] > 4095) return DataStatus::InvalidArgument;

    // Datasheet page 79 specifies 4 μs maximum settling time at its stated
    // load. Use one full settling interval per code, even for large steps.
    // The timer clock is doubled relative to APB1 at the board's /2 divider.
    constexpr uint32_t TimerHz = PeripheralClockHz * 2;
    static_assert(TimerHz % MaximumGeneratorSampleRate == 0);
    TimerPlan plan;
    if (!TimerPlan::calculate(TimerHz, sampleRate, plan, TimerHz / MaximumGeneratorSampleRate))
        return DataStatus::Unsupported;

    reg(Crm + 0x14) |= 1u << 1; // DMA2 clock, default channel routing.
    reg(Crm + 0x1c) |= (1u << 29) | (1u << 5); // DAC and Timer 7.
    initialized = true;
    stopGenerator();
    reg(GpioA) &= ~(15u << 20); // PA5 analog, DAC2.
    // The first timer trigger outputs the preloaded code and then requests DMA.
    for (size_t i = 0; i < count; ++i) table[i] = samples[(i + 1) % count];
    reg(DmaChannel4 + 0x04) = uint32_t(count);
    reg(DmaChannel4 + 0x08) = Dac + 0x14;
    reg(DmaChannel4 + 0x0c) = uint32_t(reinterpret_cast<uintptr_t>(table));
    constexpr uint32_t DmaMemoryToPeripheralCircular16 =
        (1u << 4) | (1u << 5) | (1u << 7) | (1u << 8) | (1u << 10) | (2u << 12);
    reg(DmaChannel4) = DmaMemoryToPeripheralCircular16 | 1;
    reg(Timer7 + 4) = 2u << 4; // TRGO on update only.
    reg(Timer7 + 0x28) = plan.prescaler;
    reg(Timer7 + 0x2c) = plan.reload;
    reg(Timer7 + 0x14) = 1; // Latch the prescaler before enabling the DAC trigger.
    reg(Dac + 0x14) = samples[0];
    constexpr uint32_t Dac2Timer7DmaBuffered = ((1u << 12) | (2u << 3) | (1u << 2) | 1) << 16;
    reg(Dac) = (reg(Dac) & 0xffff) | Dac2Timer7DmaBuffered;
    delay(1); // DAC wakeup is at most 4 μs at the specified test load.
    const uint64_t cycle = uint64_t(count) * plan.actualHz.denominator * 1000;
    transferTimeoutMs = uint32_t((cycle + plan.actualHz.numerator - 1) / plan.actualHz.numerator) + 1;
    transferDeadline = milliseconds() + transferTimeoutMs;
    reg(Timer7) = 1;
    running = true;
    actualSampleRate = plan.actualHz;
    return DataStatus::Ok;
}

DataStatus serviceGenerator() {
    if (!running) return DataStatus::NoData;
    const uint32_t flags = reg(Dma2);
    if (flags & Channel4Error) {
        stopGenerator();
        return DataStatus::HardwareError;
    }
    const uint32_t now = milliseconds();
    if (flags & Channel4Complete) {
        reg(Dma2 + 4) = Channel4Complete;
        transferDeadline = now + transferTimeoutMs;
    } else if (int32_t(now - transferDeadline) >= 0) {
        stopGenerator();
        return DataStatus::Timeout;
    }
    return DataStatus::Ok;
}
}
