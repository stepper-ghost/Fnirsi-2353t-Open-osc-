#include "openosc/fnirsi/measurement.hpp"
#include "openosc/fnirsi/board.hpp"

#include <algorithm>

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
constexpr uint8_t BothChannels = 3;
constexpr unsigned RangeCount = LastAcquisitionRange - FirstAcquisitionRange + 1;
constexpr uint32_t SpiMasterMode3 = (1u << 9) | (1u << 8) | (1u << 6) | 7u;
constexpr uint32_t SpiArmDivider = 7u << 3; // APB1 / 256, capture uses APB1 / 2.
constexpr uint32_t PollMs = 30; // Experiments 53–54.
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

bool readChannel(uint8_t opcode, AcquisitionChannel &samples, uint8_t &marker) {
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

    pinMode(GpioA, 6, 9); // CH2 PWM DAC via TMR13 CH1.
    reg(Timer13) = 0;
    reg(Timer13 + 0x28) = 0;
    reg(Timer13 + 0x2c) = 4094;
    reg(Timer13 + 0x18) = 0x70;
    reg(Timer13 + 0x20) = 3;
    reg(Timer13 + 0x14) = bit(0);
    reg(Timer13) = bit(0);
}

// EXP-07/08 measured these startup reference codes on bench unit #1.
// Range 5 keeps the later coldtrace settings tested in EXP-38.
// These are starting operating points. Neither code sets a measured ADC zero.
constexpr uint16_t DefaultReference[2][RangeCount] = {
    {727, 2048, 2079, 2255, 2359, 2395},
    {827, 2544, 2171, 2303, 2431, 2461},
};
AcquisitionReference userReference[2][RangeCount];

AcquisitionReference activeReference(const AcquisitionSettings &settings, unsigned channel) {
    const unsigned range = settings.range[channel] - FirstAcquisitionRange;
    const auto custom = userReference[channel][range];
    if (settings.coupling[channel] == scope::Coupling::Dc && custom.overridden) return custom;
    return {DefaultReference[channel][range], false};
}

void writeReference(unsigned channel, uint16_t code) {
    if (channel == 0) {
        reg(Dac + 8) = code;
        reg(Dac + 4) = bit(0);
    } else {
        reg(Timer13 + 0x34) = code;
    }
}

void configureFrontend(const AcquisitionSettings &settings) {
    // Both stock range functions use this same four-bit ladder with their
    // respective channel's pins (OpenScope desk sweep 2026-08-15, section 4).
    constexpr uint8_t Relay[] = {0x07, 0x0a, 0x0e, 0x0c, 0x02, 0x06};
    static_assert(sizeof Relay == RangeCount);
    const unsigned range1 = settings.range[0] - FirstAcquisitionRange;
    const unsigned range2 = settings.range[1] - FirstAcquisitionRange;
    const uint8_t first = Relay[range1];
    const uint8_t second = Relay[range2];
    // PC1 low/PC2 high routes both ADCs (EXP-38).
    output(GpioC, 1, false);
    output(GpioC, 2, true);
    output(GpioC, 12, first & bit(0));
    output(GpioE, 4, first & bit(1));
    output(GpioE, 5, first & bit(2));
    output(GpioE, 6, first & bit(3));
    output(GpioA, 15, second & bit(0));
    output(GpioB, 11, second & bit(1));
    output(GpioB, 10, second & bit(2));
    output(GpioA, 10, second & bit(3));
    output(GpioD, 12, settings.coupling[0] == scope::Coupling::Dc);
    output(GpioD, 13, settings.coupling[1] == scope::Coupling::Dc);

    writeReference(0, activeReference(settings, 0).code);
    writeReference(1, activeReference(settings, 1).code);
}

void configureHandover() {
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

bool varied(const AcquisitionChannel &samples) {
    return std::any_of(samples + 1, samples + AcquisitionSamples,
                       [&](uint8_t code) { return code != samples[0]; });
}

DataStatus initialization = DataStatus::NoData;
AcquisitionSettings applied;
bool hardwareSynchronized = false;
bool singleComplete = false;
uint32_t nextPoll = 0;
uint32_t nextFreeRun = 0;
AcquisitionChannel raw[2];
uint16_t converted[AcquisitionSamples];
scope::FrameMetadata metadata;
struct UserCalibration {
    ScopeCalibration value;
    uint16_t reference = 0;
};
UserCalibration userCalibration[2][RangeCount][2];

UserCalibration &calibrationSlot(unsigned channel) {
    return userCalibration[channel][applied.range[channel] - FirstAcquisitionRange][unsigned(applied.coupling[channel])];
}

ScopeCalibration activeCalibration(unsigned channel) {
    const auto &slot = calibrationSlot(channel);
    return slot.reference == activeReference(applied, channel).code ? slot.value : ScopeCalibration{};
}

uint32_t recordFillMs(Rational rate) {
    return uint32_t((uint64_t(AcquisitionSamples) * 1000 * rate.denominator + rate.numerator - 1) / rate.numerator);
}

void captureSettledAfter(uint32_t now, bool frontend = false) {
    metadata.samples = 0; // A frame from the previous front-end state cannot be returned.
    const uint32_t fill = recordFillMs(acquisitionRate(applied.timebase));
    nextPoll = now + fill + (frontend ? 100 : PollMs);
    nextFreeRun = nextPoll;
    singleComplete = false;
}

DataStatus changeReference(scope::Channel channel, AcquisitionReference requested) {
    const unsigned c = unsigned(channel);
    if (c >= 2 || requested.code > 4095) return DataStatus::InvalidArgument;
    if (applied.coupling[c] != scope::Coupling::Dc) return DataStatus::Unsupported;
    if (initialization != DataStatus::Ok) return initialization;
    if (!hardwareSynchronized) return DataStatus::HardwareError;

    const unsigned range = applied.range[c] - FirstAcquisitionRange;
    const auto previous = activeReference(applied, c);
    const uint16_t code = requested.overridden ? requested.code : DefaultReference[c][range];
    if (previous.code != code) {
        writeReference(c, code);
        if (!runtimeRegister(0x01, applied.timebase)) {
            writeReference(c, previous.code);
            hardwareSynchronized = runtimeRegister(0x01, applied.timebase);
            captureSettledAfter(milliseconds(), true);
            return DataStatus::HardwareError;
        }
        captureSettledAfter(milliseconds(), true);
    }
    userReference[c][range] = requested;
    return DataStatus::Ok;
}
}

Rational acquisitionRate(uint8_t code) {
    // OpenScope EXP-74 (PR #75) measured the stock ladder with a crystal-locked
    // source. Issue #84 confirms the fast codes on a second unit in Normal.
    // Our fixed two-channel mask keeps 0x00–0x04 at 125 MS/s per channel.
    constexpr uint32_t SamplesPerSecond[] = {
        125'000'000, 125'000'000, 125'000'000, 125'000'000, 125'000'000,
        50'000'000, 25'000'000, 12'500'000, 5'000'000, 2'500'000,
        1'250'000, 500'000, 250'000, 125'000, 50'000, 25'000,
        12'500, 5'000, 2'500, 1'250, 500,
    };
    static_assert(sizeof(SamplesPerSecond) / sizeof(*SamplesPerSecond)
                  == LastAcquisitionTimebase - FirstAcquisitionTimebase + 1U);
    if (code > LastAcquisitionTimebase) return {};
    return {SamplesPerSecond[code - FirstAcquisitionTimebase], 1};
}

bool AcquisitionSettings::valid() const {
    if (!acquisitionRate(timebase).valid() || triggerLevel < -127 || triggerLevel > 126
        || unsigned(triggerMode) > unsigned(scope::TriggerMode::Single)
        || unsigned(triggerSlope) > unsigned(AcquisitionSlope::Falling)) return false;
    for (unsigned c = 0; c < 2; ++c) {
        if (range[c] < FirstAcquisitionRange || range[c] > LastAcquisitionRange
            || unsigned(coupling[c]) > unsigned(scope::Coupling::Ac)) return false;
    }
    return true;
}

DataStatus initializeAcquisition() {
    if constexpr (!HasBitstream) return DataStatus::NoData;
    if (initialization == DataStatus::Ok) return hardwareSynchronized ? initialization : resumeAcquisition();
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
    constexpr uint8_t bootThreshold = uint8_t(AcquisitionSettings{}.triggerLevel + 128);
    constexpr uint8_t arm[][2] = {{0x01, 0x08}, {0x02, BothChannels}, {0x06, 0}, {0x07, 0}, {0x08, bootThreshold}};
    for (const auto &command : arm) {
        if (!runtimeRegister(command[0], command[1])) return initialization;
        delay(2);
    }
    select(true);
    uint8_t spare;
    bool statusRead = exchange(0x03, spare);
    for (unsigned i = 0; i < 4 && statusRead; ++i) statusRead = exchange(0xff, spare);
    select(false);
    if (!statusRead || !runtimeRegister(0x01, applied.timebase)) return initialization;
    reg(Spi3) = SpiMasterMode3;
    initialization = DataStatus::Ok;
    return resumeAcquisition();
}

DataStatus resumeAcquisition() {
    if (initialization != DataStatus::Ok) return initialization;
    configureTriggerReferences();
    configureFrontend(applied);
    configureHandover();
    hardwareSynchronized = runtimeRegister(0x01, applied.timebase)
        && runtimeRegister(0x08, uint8_t(applied.triggerLevel + 128));
    captureSettledAfter(milliseconds(), true);
    return hardwareSynchronized ? DataStatus::Ok : DataStatus::HardwareError;
}

AcquisitionSettings acquisitionSettings() {
    return applied;
}

DataStatus configureAcquisition(const AcquisitionSettings &settings) {
    if (!settings.valid()) return DataStatus::InvalidArgument;
    if (initialization != DataStatus::Ok) return initialization;
    if (!hardwareSynchronized) return DataStatus::HardwareError;

    const bool rate = settings.timebase != applied.timebase;
    const bool level = settings.triggerLevel != applied.triggerLevel;
    const bool relays = settings.range[0] != applied.range[0] || settings.range[1] != applied.range[1]
        || settings.coupling[0] != applied.coupling[0] || settings.coupling[1] != applied.coupling[1];
    const bool trigger = settings.triggerMode != applied.triggerMode || settings.triggerSlope != applied.triggerSlope;
    if (relays) configureFrontend(settings);
    // Rewrite the active rate after a relay change to invalidate the FPGA's
    // old acquisition before accepting any frame with the new channel metadata.
    if (((rate || relays) && !runtimeRegister(0x01, settings.timebase))
        || (level && !runtimeRegister(0x08, uint8_t(settings.triggerLevel + 128)))) {
        // A timed-out SPI write may still have reached the device. Restore
        // both old values before exposing another frame.
        if (relays) configureFrontend(applied);
        hardwareSynchronized = runtimeRegister(0x01, applied.timebase)
            && runtimeRegister(0x08, uint8_t(applied.triggerLevel + 128));
        captureSettledAfter(milliseconds(), relays);
        return DataStatus::HardwareError;
    }
    applied = settings;
    if (rate || level || relays) captureSettledAfter(milliseconds(), relays);
    else if (trigger) singleComplete = false;
    return DataStatus::Ok;
}

DataStatus armAcquisition() {
    if (initialization != DataStatus::Ok) return initialization;
    if (!hardwareSynchronized) return DataStatus::HardwareError;
    singleComplete = false;
    return DataStatus::Ok;
}

bool acquisitionSingleComplete() {
    return singleComplete;
}

DataStatus setAcquisitionTimebase(uint8_t code) {
    if (!acquisitionRate(code).valid()) return DataStatus::Unsupported;
    auto settings = applied;
    settings.timebase = code;
    return configureAcquisition(settings);
}

DataStatus setAcquisitionTriggerLevel(int16_t signedCode) {
    auto settings = applied;
    settings.triggerLevel = signedCode;
    return configureAcquisition(settings);
}

int16_t acquisitionTriggerLevel() {
    return applied.triggerLevel;
}

FactoryScopeTrim factoryAcquisitionTrim(scope::Channel channel) {
    const unsigned c = unsigned(channel);
    if (c >= 2) return {};
    const auto *page = reinterpret_cast<const uint8_t *>(FactoryScopeCalibration::Address);
    return FactoryScopeCalibration::trim(page, FactoryScopeCalibration::Bytes, channel,
        FactoryScopeCalibration::bank(applied.timebase, BothChannels), applied.range[c]);
}

bool acquisitionReference(scope::Channel channel, AcquisitionReference &reference) {
    const unsigned c = unsigned(channel);
    if (c >= 2) return false;
    reference = activeReference(applied, c);
    return true;
}

DataStatus setAcquisitionReferenceCode(scope::Channel channel, uint16_t code) {
    return changeReference(channel, {code, true});
}

DataStatus resetAcquisitionReference(scope::Channel channel) {
    return changeReference(channel, {});
}

DataStatus setAcquisitionCalibration(scope::Channel channel, ScopeCalibrationPoint first, ScopeCalibrationPoint second) {
    const unsigned index = unsigned(channel);
    if (index >= 2) return DataStatus::InvalidArgument;
    const auto calibration = ScopeCalibration::fromPoints(first, second);
    if (!calibration.valid()) return DataStatus::InvalidArgument;
    calibrationSlot(index) = {calibration, activeReference(applied, index).code};
    return DataStatus::Ok;
}

DataStatus clearAcquisitionCalibration(scope::Channel channel) {
    const unsigned index = unsigned(channel);
    if (index >= 2) return DataStatus::InvalidArgument;
    if (activeCalibration(index).valid()) calibrationSlot(index) = {};
    return DataStatus::Ok;
}

ScopeCalibration acquisitionCalibration(scope::Channel channel) {
    const unsigned index = unsigned(channel);
    return index < 2 ? activeCalibration(index) : ScopeCalibration{};
}

DataStatus serviceAcquisition(uint32_t now) {
    if (initialization != DataStatus::Ok) return initialization;
    if (!hardwareSynchronized) return DataStatus::HardwareError;
    if (singleComplete || int32_t(now - nextPoll) < 0) return DataStatus::Busy;
    nextPoll = now + PollMs;
    reg(Exint + 0x14) = bit(0);
    uint8_t markers[2];
    if (!readChannel(0x04, raw[0], markers[0])) return DataStatus::HardwareError;
    const bool firstHandover = (reg(Exint + 0x14) & bit(0)) != 0;
    if (!readChannel(0x05, raw[1], markers[1]))
        return DataStatus::HardwareError;
    const bool handover = (reg(Exint + 0x14) & bit(0)) != 0;
    reg(Exint + 0x14) = bit(0);
    reg(NvicClearPending) = bit(Exint0Irq);
    // A handover during CH2 follows CH1's rolling read. Fetch both channels
    // again within EXP-53's measured hold window to avoid a mixed-epoch pair.
    if (handover && !firstHandover &&
        (!readChannel(0x04, raw[0], markers[0]) || !readChannel(0x05, raw[1], markers[1])))
        return DataStatus::HardwareError;
    const bool marked = markers[0] == 0x80 || markers[1] == 0x80;
    if (!marked && !varied(raw[0]) && !varied(raw[1])) return DataStatus::NoData;
    const Rational rate = acquisitionRate(applied.timebase);
    const uint32_t fill = recordFillMs(rate);
    const bool automatic = applied.triggerMode == scope::TriggerMode::Auto;
    if (handover) {
        nextPoll = now + fill + 100; // Begin polling before the next possible handover.
        nextFreeRun = now + std::min(uint32_t(1000), 3 * fill + 230);
    } else if (!automatic || int32_t(now - nextFreeRun) < 0) {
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
        auto& channel = next.channels[i];
        channel.coupling = applied.coupling[i];
        const auto& calibration = activeCalibration(i);
        if (!calibration.valid()) continue;
        channel.calibrated = true;
        channel.voltsPerCode = calibration.voltsPerCode;
        channel.zeroCode = calibration.zeroCode;
        // Eight divisions span the 256-code display range.
        const double mv = std::clamp(calibration.voltsPerCode * 32 * 1000, 1.0, double(UINT32_MAX));
        channel.millivoltsPerDivision = uint32_t(mv + 0.5);
    }
    if (handover) {
        const auto alignment = alignHandover(raw[0], raw[1], uint8_t(applied.triggerLevel + 128));
        if (alignment.valid) {
            next.origin = alignment.origin;
            next.triggered = true;
            next.triggerIndex = alignment.triggerIndex;
            next.triggerEdge = {applied.triggerLevel, scope::Channel::Ch1, alignment.rising, true};
        }
    }
    if (next.triggered && applied.triggerSlope != AcquisitionSlope::Either
        && next.triggerEdge.rising != (applied.triggerSlope == AcquisitionSlope::Rising)) next.clearTrigger();
    // A published Auto roll may mix capture epochs on the two channels (#84).
    // Only the held, aligned pair gets the measured time scale.
    next.timingVerified = next.triggered;
    if (!automatic && !next.triggered) return DataStatus::Busy;

    // FPGA bytes use offset binary. OpenOSC record words use signed ADC codes.
    // Preserve all 256 codes. The stock -28 clamp is a display transform.
    for (unsigned i = 0; i < AcquisitionSamples; ++i)
        converted[i] = uint16_t(raw[0][i] ^ 0x80) | (uint16_t(raw[1][i] ^ 0x80) << 8);
    metadata = next;
    singleComplete = applied.triggerMode == scope::TriggerMode::Single;
    return DataStatus::Ok;
}

scope::FrameView acquisitionFrame() {
    const uint16_t *banks[4] = {converted, nullptr, nullptr, nullptr};
    return scope::FrameView(metadata, banks, AcquisitionSamples);
}
}
