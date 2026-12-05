#include "openosc/fnirsi/measurement.hpp"
#include "openosc/fnirsi/board.hpp"

#include <algorithm>
#include <cstdlib>

#if defined(OPENOSC_FNIRSI_EMBED_FPGA)
extern "C" const uint8_t openosc_fnirsi_fpga_start[];
#endif

namespace openosc::fnirsi {
namespace {
// Board sequence and wire format from OpenScope-2C53T e5fdee06679d, fpga.c
// guest-coldtrace, and experiments 38, 53, 54, 56 and 58. Register offsets and
// remap fields follow the AT32F403A/407 firmware library.
constexpr uintptr_t Crm = 0x40021000;
constexpr uintptr_t Iomux = 0x40010000;
constexpr uintptr_t Exint = 0x40010400;
constexpr uintptr_t GpioA = 0x40010800;
constexpr uintptr_t GpioB = 0x40010c00;
constexpr uintptr_t GpioC = 0x40011000;
constexpr uintptr_t GpioD = 0x40011400;
constexpr uintptr_t GpioE = 0x40011800;
constexpr uintptr_t Spi3 = 0x40003c00;
constexpr uintptr_t Dac = 0x40007400;
constexpr uintptr_t Timer13 = 0x40001c00;
constexpr uintptr_t NvicDisable = 0xe000e180, NvicClearPending = 0xe000e280;
constexpr unsigned Exint0Irq = 6;

constexpr unsigned FpgaCs = 6, FpgaClock = 3, FpgaMiso = 4, FpgaMosi = 5;
constexpr unsigned BitstreamBytes = 115638;
constexpr uint32_t SpiMasterMode3 = (1u << 9) | (1u << 8) | (1u << 6) | 7u;
constexpr uint32_t SpiArmDivider = 7u << 3; // APB1 / 256, capture uses APB1 / 2.
constexpr uint32_t PollMs = 30; // Experiments 53–54.
constexpr unsigned TriggerMidpoint = AcquisitionSamples / 2;
constexpr uint8_t DefaultTriggerThreshold = 0xad;
#if defined(OPENOSC_FNIRSI_EMBED_FPGA)
constexpr const uint8_t *Bitstream = openosc_fnirsi_fpga_start;
constexpr bool HasBitstream = true;
#else
constexpr const uint8_t *Bitstream = nullptr;
constexpr bool HasBitstream = false;
#endif

volatile uint32_t &reg(uintptr_t address) { return *reinterpret_cast<volatile uint32_t *>(address); }
constexpr uint32_t bit(unsigned index) { return uint32_t(1) << index; }

void update(uintptr_t address, uint32_t mask, uint32_t value) {
    reg(address) = (reg(address) & ~mask) | value;
}

void pinMode(uintptr_t gpio, unsigned pin, uint32_t mode) {
    const unsigned shift = 4 * (pin % 8);
    update(gpio + (pin >= 8 ? 4 : 0), 15u << shift, mode << shift);
}

void drive(uintptr_t gpio, unsigned pin, bool high) {
    reg(gpio + (high ? 0x10 : 0x14)) = bit(pin);
}

void output(uintptr_t gpio, unsigned pin, bool high) {
    drive(gpio, pin, high);
    pinMode(gpio, pin, 1); // 10 MHz push-pull.
}

void select(bool active) { drive(GpioB, FpgaCs, !active); }

uint8_t bitBang(uint8_t byte) {
    uint8_t received = 0;
    for (unsigned mask = 0x80; mask; mask >>= 1) {
        drive(GpioB, FpgaClock, false);
        drive(GpioB, FpgaMosi, byte & mask);
        drive(GpioB, FpgaClock, true);
        received = uint8_t((received << 1) | ((reg(GpioB + 8) & bit(FpgaMiso)) != 0));
    }
    return received;
}

void bitBangCommand(uint8_t opcode) {
    bitBang(0); // One dummy byte while deselected.
    select(true);
    bitBang(opcode);
    bitBang(0);
    select(false);
}

uint32_t bitBangRegister(uint8_t opcode) {
    bitBang(0);
    select(true);
    bitBang(opcode);
    for (unsigned pad = 0; pad < 3; ++pad) bitBang(0);
    uint32_t result = 0;
    for (unsigned byte = 0; byte < 4; ++byte) result = (result << 8) | bitBang(0);
    select(false);
    return result;
}

bool waitSpi(uint32_t flag) {
    for (unsigned limit = 0; limit < 100'000; ++limit)
        if (reg(Spi3 + 8) & flag) return true;
    return false;
}

bool exchange(uint8_t byte, uint8_t &received) {
    if (!waitSpi(bit(1))) return false; // TDBE.
    reg(Spi3 + 0x0c) = byte;
    if (!waitSpi(bit(0))) return false; // RDBF.
    received = uint8_t(reg(Spi3 + 0x0c));
    return true;
}

bool runtimeRegister(uint8_t address, uint8_t value) {
    uint8_t received;
    select(true);
    const bool success = exchange(address, received) && exchange(value, received);
    select(false);
    return success;
}

bool readChannel(uint8_t opcode, uint8_t (&samples)[AcquisitionSamples], uint8_t &marker) {
    uint8_t ignored;
    select(true);
    // EXP-58 identified wire byte 2 as the previous block's final sample.
    bool success = exchange(opcode, marker) && exchange(0xff, ignored) && exchange(0xff, ignored);
    for (auto &sample : samples) {
        if (!success || !exchange(0xff, sample)) {
            success = false;
            break;
        }
    }
    select(false);
    return success;
}

void configureTriggerReferences() {
    reg(Crm + 0x1c) |= bit(29) | bit(7); // DAC and Timer 13 clocks.
    pinMode(GpioA, 4, 0); // CH1 DAC analog pin.
    update(Dac, 0xffff, 0x3c); // Buffered software trigger, enable last.
    reg(Dac) |= bit(0);
    reg(Dac + 8) = 2048;
    reg(Dac + 4) = bit(0);

    pinMode(GpioA, 6, 9); // CH2 PWM DAC via TMR13 CH1.
    reg(Timer13) = 0;
    reg(Timer13 + 0x28) = 0;
    reg(Timer13 + 0x2c) = 4094;
    reg(Timer13 + 0x18) = 0x70;
    reg(Timer13 + 0x20) = 3;
    reg(Timer13 + 0x34) = 2544; // OpenScope coldtrace bench arm; never used as calibration.
    reg(Timer13 + 0x14) = bit(0);
    reg(Timer13) = bit(0);
}

void configureFrontend() {
    // PC1 low/PC2 high routes both ADCs (EXP-38). Coarse range 5 on each channel,
    // control word 0x0a from the two stock mux functions, no volts/code claimed.
    output(GpioC, 1, false);
    output(GpioC, 2, true);
    output(GpioC, 12, false);
    output(GpioE, 4, true);
    output(GpioE, 5, false);
    output(GpioE, 6, true);
    output(GpioA, 15, false);
    output(GpioB, 11, true);
    output(GpioB, 10, false);
    output(GpioA, 10, true);
    output(GpioD, 12, true); // CH1 DC.
    output(GpioD, 13, true); // CH2 DC.

    // Latch the falling PC0 handover strobe in EXINT0. Enable edge detection
    // in the EXINT peripheral and keep its NVIC delivery disabled.
    drive(GpioC, 0, true);
    pinMode(GpioC, 0, 8); // Pull-up: an undriven pin is not a strobe.
    update(Iomux + 8, 15, 2);
    reg(NvicDisable) = bit(Exint0Irq);
    reg(NvicClearPending) = bit(Exint0Irq);
    update(Exint + 4, bit(0), 0);
    update(Exint + 8, bit(0), 0);
    reg(Exint + 0x14) = bit(0);
    reg(Exint + 0x0c) |= bit(0);
    reg(Exint) |= bit(0);
}

// EXP-53/54: a handover delivers a rotated ring. Only recognize an isolated
// jump at least twice as large as other steps as a candidate rotation.
bool findRotation(const uint8_t (&samples)[AcquisitionSamples], uint32_t &origin) {
    auto jump = [&](unsigned point) {
        return std::abs(int(samples[point]) - int(samples[(point + AcquisitionSamples - 1) % AcquisitionSamples]));
    };
    unsigned peak = 0;
    int peakJump = jump(peak);
    for (unsigned i = 1; i < AcquisitionSamples; ++i) {
        const int difference = jump(i);
        if (difference > peakJump) {
            peak = i;
            peakJump = difference;
        }
    }
    int runnerUp = 0;
    for (unsigned i = 0; i < AcquisitionSamples; ++i) {
        const unsigned distance = (i + AcquisitionSamples - peak) % AcquisitionSamples;
        if (distance > 2 && distance < AcquisitionSamples - 2)
            runnerUp = std::max(runnerUp, jump(i));
    }
    if (peakJump < 6 || peakJump < 2 * runnerUp) return false;
    origin = peak;
    return true;
}

bool varied(const uint8_t (&samples)[AcquisitionSamples]) {
    return std::any_of(samples + 1, samples + AcquisitionSamples,
                       [&](uint8_t code) { return code != samples[0]; });
}

DataStatus initialization = DataStatus::NoData;
uint8_t timebase = DefaultTimebase;
uint8_t triggerThreshold = DefaultTriggerThreshold;
uint32_t nextPoll = 0;
uint32_t nextFreeRun = 0;
uint8_t raw[2][AcquisitionSamples];
uint16_t converted[AcquisitionSamples];
scope::FrameMetadata metadata;
ScopeCalibration userCalibration[2];

void captureSettledAfter(uint32_t now) {
    metadata.samples = 0; // A frame from the previous front-end state cannot be returned.
    const uint32_t fill = uint32_t(AcquisitionSamples * 1000 / acquisitionRate(timebase).value());
    nextPoll = now + fill + PollMs;
    nextFreeRun = nextPoll;
}
}

Rational acquisitionRate(uint8_t code) {
    // OpenScope EXP-17/18 measurements in tenths of a sample per second;
    // include provisional code 0x0d for display but never mark its timing verified.
    constexpr uint32_t tenths[] = {1236627, 499301, 249791, 124900, 49908, 24949, 12504, 5002};
    if (code < 0x0d || code > 0x14) return {};
    return {tenths[code - 0x0d], 10};
}

DataStatus initializeAcquisition() {
    if constexpr (!HasBitstream) return DataStatus::NoData;
    if (initialization != DataStatus::NoData) return initialization;
    initialization = DataStatus::HardwareError;

    // Release JTAG-only pins but retain SWD. Select the Artery PB3/PB4/PB5 route.
    update(Iomux + 4, 7u << 24, 2u << 24);
    update(Iomux + 0x30, 7u << 16, 2u << 16);
    update(Iomux + 0x28, 15u << 24, 2u << 24);
    output(GpioB, FpgaCs, true);
    output(GpioB, 11, true);
    output(GpioC, 11, false);
    output(GpioC, 1, false);
    output(GpioC, 2, true);
    output(GpioB, 12, true); // Keep the stock serial NOR deselected.
    output(GpioD, 2, false);
    output(GpioD, 3, true);
    output(GpioD, 6, true);

    reg(Crm + 0x1c) |= bit(15);
    reg(Spi3) = SpiMasterMode3 | SpiArmDivider;
    reg(Spi3 + 4) = 0;
    output(GpioC, 6, true);
    delay(100);
    output(GpioB, FpgaClock, true);
    output(GpioB, FpgaMosi, false);
    pinMode(GpioB, FpgaMiso, 4); // Floating input.
    if (bitBangRegister(0x11) != 0x0120681b) {
        output(GpioC, 6, false);
        return initialization;
    }
    bitBangRegister(0x13);
    bitBangRegister(0x41);
    bitBangCommand(0x12);
    bitBangCommand(0x15);
    bitBang(0);
    select(true);
    bitBang(0x3b);
    for (unsigned i = 0; i < BitstreamBytes; ++i) {
        bitBang(Bitstream[i]);
        if (!(i % 512)) feedWatchdog();
    }
    select(false);
    const uint32_t status = bitBangRegister(0x41);
    bitBangRegister(0x11);
    bitBangCommand(0x3a);
    if (!(status & bit(13)) || (status & bit(2))) { // DONE_FINAL / ID_VERIFY_FAILED.
        output(GpioC, 6, false);
        return initialization;
    }
    delay(100);
    pinMode(GpioB, FpgaClock, 9);
    pinMode(GpioB, FpgaMosi, 9);
    delay(600);
    constexpr uint8_t arm[][2] = {{0x01, 0x08}, {0x02, 0x03}, {0x06, 0}, {0x07, 0}, {0x08, DefaultTriggerThreshold}};
    for (const auto &command : arm) {
        if (!runtimeRegister(command[0], command[1])) return initialization;
        delay(2);
    }
    select(true);
    uint8_t spare;
    bool statusRead = exchange(0x03, spare);
    for (unsigned i = 0; i < 4 && statusRead; ++i) statusRead = exchange(0xff, spare);
    select(false);
    if (!statusRead || !runtimeRegister(0x01, timebase)) return initialization;
    reg(Spi3) = SpiMasterMode3;
    initialization = DataStatus::Ok;
    return resumeAcquisition();
}

DataStatus resumeAcquisition() {
    if (initialization != DataStatus::Ok) return initialization;
    configureTriggerReferences();
    configureFrontend();
    captureSettledAfter(milliseconds());
    if (!runtimeRegister(0x01, timebase) || !runtimeRegister(0x08, triggerThreshold))
        return DataStatus::HardwareError;
    return DataStatus::Ok;
}

DataStatus setAcquisitionTimebase(uint8_t code) {
    const Rational rate = acquisitionRate(code);
    if (!rate.valid()) return DataStatus::Unsupported;
    if (initialization != DataStatus::Ok) return initialization;
    if (code == timebase) return DataStatus::Ok;
    if (!runtimeRegister(0x01, code)) return DataStatus::HardwareError;
    timebase = code;
    captureSettledAfter(milliseconds());
    return DataStatus::Ok;
}

DataStatus setAcquisitionTriggerLevel(int16_t signedCode) {
    if (signedCode < -127 || signedCode > 126) return DataStatus::InvalidArgument;
    if (initialization != DataStatus::Ok) return initialization;
    const auto rawCode = uint8_t(signedCode + 128);
    if (rawCode == triggerThreshold) return DataStatus::Ok;
    if (!runtimeRegister(0x08, rawCode)) return DataStatus::HardwareError;
    triggerThreshold = rawCode;
    captureSettledAfter(milliseconds());
    return DataStatus::Ok;
}

int16_t acquisitionTriggerLevel() {
    return int16_t(triggerThreshold) - 128;
}

DataStatus setAcquisitionCalibration(scope::Channel channel, ScopeCalibrationPoint first, ScopeCalibrationPoint second) {
    const unsigned index = unsigned(channel);
    if (index >= 2) return DataStatus::InvalidArgument;
    const auto calibration = ScopeCalibration::fromPoints(first, second);
    if (!calibration.valid()) return DataStatus::InvalidArgument;
    userCalibration[index] = calibration;
    return DataStatus::Ok;
}

DataStatus clearAcquisitionCalibration(scope::Channel channel) {
    const unsigned index = unsigned(channel);
    if (index >= 2) return DataStatus::InvalidArgument;
    userCalibration[index] = {};
    return DataStatus::Ok;
}

ScopeCalibration acquisitionCalibration(scope::Channel channel) {
    const unsigned index = unsigned(channel);
    return index < 2 ? userCalibration[index] : ScopeCalibration{};
}

DataStatus serviceAcquisition(uint32_t now) {
    if (initialization != DataStatus::Ok) return initialization;
    if (int32_t(now - nextPoll) < 0) return DataStatus::Busy;
    nextPoll = now + PollMs;
    reg(Exint + 0x14) = bit(0);
    uint8_t markers[2];
    if (!readChannel(0x04, raw[0], markers[0]) || !readChannel(0x05, raw[1], markers[1]))
        return DataStatus::HardwareError;
    const bool handover = (reg(Exint + 0x14) & bit(0)) != 0;
    reg(Exint + 0x14) = bit(0);
    reg(NvicClearPending) = bit(Exint0Irq);
    const bool marked = markers[0] == 0x80 || markers[1] == 0x80;
    if (!marked && !varied(raw[0]) && !varied(raw[1])) return DataStatus::NoData;
    const Rational rate = acquisitionRate(timebase);
    const uint32_t fill = uint32_t(AcquisitionSamples * 1000 / rate.value());
    if (handover) {
        nextPoll = now + fill + 100; // Begin polling before the next possible handover.
        nextFreeRun = now + std::min(uint32_t(1000), 3 * fill + 230);
    } else if (int32_t(now - nextFreeRun) < 0) {
        return DataStatus::Busy;
    }

    scope::FrameMetadata next{};
    next.timestampUs = uint64_t(now) * 1000;
    next.samplesPerSecond = rate;
    next.sequence = metadata.sequence + 1;
    next.samples = AcquisitionSamples;
    next.ring = AcquisitionSamples;
    next.layout = scope::Layout::Linear;
    next.correctParallelAdcGlitches = false;
    for (unsigned i = 0; i < 2; ++i) {
        const auto& calibration = userCalibration[i];
        if (!calibration.valid()) continue;
        auto& channel = next.channels[i];
        channel.calibrated = true;
        channel.voltsPerCode = calibration.voltsPerCode;
        channel.zeroCode = calibration.zeroCode;
    }
    const bool ordered = handover && (findRotation(raw[0], next.origin) || findRotation(raw[1], next.origin));
    if (ordered) {
        // EXP-53 found the crossing within 24 points of the middle of the
        // ordered record. Locate the closest actual CH1 crossing on either edge.
        unsigned nearest = 25;
        for (unsigned point = TriggerMidpoint - 24; point <= TriggerMidpoint + 24; ++point) {
            const uint8_t before = raw[0][(next.origin + point - 1) % AcquisitionSamples];
            const uint8_t after = raw[0][(next.origin + point) % AcquisitionSamples];
            const unsigned distance = unsigned(std::abs(int(point) - int(TriggerMidpoint)));
            if ((before < triggerThreshold) != (after < triggerThreshold) && distance < nearest) {
                nearest = distance;
                next.triggered = true;
                next.triggerIndex = point;
                next.triggerEdge = {int16_t(triggerThreshold - 128), scope::Channel::Ch1, after > before, true};
            }
        }
    }
    next.timingVerified = next.triggered && timebase != 0x0d;

    // FPGA bytes use offset binary. OpenOSC record words use signed ADC codes.
    // Preserve all 256 codes. The stock -28 clamp is a display transform.
    for (unsigned i = 0; i < AcquisitionSamples; ++i)
        converted[i] = uint16_t(raw[0][i] ^ 0x80) | (uint16_t(raw[1][i] ^ 0x80) << 8);
    metadata = next;
    return DataStatus::Ok;
}

scope::FrameView acquisitionFrame() {
    const uint16_t *banks[4] = {converted, nullptr, nullptr, nullptr};
    return scope::FrameView(metadata, banks, AcquisitionSamples);
}
}
