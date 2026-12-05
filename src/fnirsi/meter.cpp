#include "openosc/fnirsi/meter.hpp"
#include "openosc/fnirsi/board.hpp"

// SD7501/SD7502 transport and mux levels: OpenScope-2C53T e5fdee06679d,
// firmware/src/drivers/fpga.c, fpga_meter_plan.c, and experiments EXP-23,
// EXP-25, EXP-26, EXP-205/206 and EXP-71. Only the selector word has the AA 55 header.
namespace openosc::fnirsi {
namespace {

constexpr uintptr_t GpioA = 0x40010800;
constexpr uintptr_t GpioB = 0x40010c00;
constexpr uintptr_t GpioC = 0x40011000;
constexpr uintptr_t GpioE = 0x40011800;
constexpr uintptr_t Usart2 = 0x40004400;
constexpr uintptr_t Exint = 0x40010400;
constexpr uintptr_t ComparatorMux = 0x40010008;
constexpr uintptr_t Tmr11 = 0x40015400;
constexpr uintptr_t NvicSetEnable1 = 0xe000e104;
constexpr uintptr_t NvicClearEnable1 = 0xe000e184;
constexpr uintptr_t NvicClearPending1 = 0xe000e284;
constexpr unsigned UartIrq = 38;
constexpr uint32_t IrqMask = 1U << (UartIrq - 32U);
constexpr uint32_t RxReady = 1U << 5;
constexpr uint32_t TxComplete = 1U << 6;
constexpr uint32_t TxReady = 1U << 7;
constexpr uint32_t RxErrors = 0x0f;
constexpr uint32_t PollMs = 250;
constexpr uint32_t WakeLimitMs = 3000;
constexpr uint32_t EchoLimitMs = 300;
constexpr unsigned Attempts = 5;
constexpr unsigned ContinuityIrq = 9;
constexpr uint32_t ContinuityIrqMask = 1U << ContinuityIrq;
constexpr uint32_t ContinuityLine = 1U << 3;
constexpr uint32_t BuzzerHoldMs = 105;
constexpr uint32_t BuzzerConfirmMs = 10;

struct Pin { uintptr_t port; unsigned number; };
constexpr Pin MuxPower{GpioC, 11};
constexpr Pin ProbeState{GpioC, 7};
constexpr Pin ContinuityInput{GpioC, 3};
constexpr Pin BuzzerOutput{GpioB, 9};
constexpr Pin AfePins[] = {{GpioC, 12}, {GpioE, 4}, {GpioE, 5}, {GpioE, 6}, {GpioA, 15},
                           {GpioA, 10}, {GpioB, 10}, {GpioB, 11}, BuzzerOutput, {GpioA, 6},
                           {GpioC, 6}};
constexpr unsigned AfeCount = sizeof(AfePins) / sizeof(AfePins[0]);
struct PortState { bool outputHigh; uint32_t mode; };
PortState savedAfe[AfeCount];
PortState savedPower;
PortState savedTx;
PortState savedRx;
PortState savedContinuity;
constexpr Pin Tx{GpioA, 2};
constexpr Pin Rx{GpioA, 3};

struct ModePlan {
    uint8_t selector;
    uint16_t levels;
};

constexpr ModePlan planFor(MeterFunction function) {
    constexpr uint16_t SpiEnable = 1U << 10;
    switch (function) {
    case MeterFunction::Auto:        return {0x14, SpiEnable | 0x0bb}; // Auto uses voltage posture (#89).
    case MeterFunction::VoltageDc:   return {0x0c, SpiEnable | 0x0bb};
    case MeterFunction::VoltageAc:   return {0x0d, SpiEnable | 0x0fb};
    case MeterFunction::Resistance:  return {0x0b, SpiEnable | 0x0d7};
    case MeterFunction::Diode:       return {0x0e, SpiEnable | 0x068};
    case MeterFunction::Continuity:  return {0x17, SpiEnable | 0x0ea}; // Stock mux arm 6.
    case MeterFunction::Capacitance: return {0x0a, SpiEnable | 0x0aa};
    case MeterFunction::CurrentDc:   return {0x10, SpiEnable | 0x057};
    case MeterFunction::CurrentAc:   return {0x15, SpiEnable | 0x093};
    case MeterFunction::MilliampsDc: return {0x11, SpiEnable | 0x057};
    case MeterFunction::MilliampsAc: return {0x16, SpiEnable | 0x093};
    case MeterFunction::Temperature: return {0x12, SpiEnable | 0x0aa}; // Stock mux arm 5.
    default:                         return {};
    }
}

enum class Phase : uint8_t { Off, Wake, Configure, WaitEcho, Probe, Receive };
Phase phase;
MeterFunction selected;
MeterDisplay reading{};
uint32_t readingSequence;
uint32_t readingTimeMs;
uint32_t dueAt;
uint32_t wakeDeadline;
uint32_t nextPollAt;
uint32_t lastReportAt;
unsigned preambleStep;
unsigned attempts;
unsigned discard;
bool echo;
bool reportSeen;
uint8_t report[12];
uint8_t lastRawReport[12];
bool rawReportAvailable;
unsigned reportSize;
bool continuityActive;
volatile bool continuityEdgeSeen;
volatile bool continuityConfirmed;
volatile uint32_t lastContinuityEdge;

constexpr unsigned QueueSize = 128;
volatile uint8_t queue[QueueSize];
volatile unsigned writeAt;
volatile unsigned readAt;
volatile uint32_t errorCount;
uint32_t seenErrors;

volatile uint32_t& reg(uintptr_t address) {
    return *reinterpret_cast<volatile uint32_t*>(address);
}

volatile uint32_t& pinConfig(Pin pin) {
    return reg(pin.port + (pin.number >= 8 ? 4 : 0));
}

void setMode(Pin pin, uint32_t mode) {
    const unsigned shift = 4U * (pin.number % 8U);
    auto& config = pinConfig(pin);
    config = (config & ~(0xfU << shift)) | (mode << shift);
}

void drive(Pin pin, bool high) {
    reg(pin.port + (high ? 0x10 : 0x14)) = 1U << pin.number;
}

PortState snapshot(Pin pin) {
    return {(reg(pin.port + 0x0c) & (1U << pin.number)) != 0,
            (pinConfig(pin) >> (4U * (pin.number % 8U))) & 0xfU};
}

void restore(Pin pin, PortState state) {
    drive(pin, state.outputHigh);
    setMode(pin, state.mode);
}

// Measured optocoupler input and tone in stock firmware: OpenScope-2C53T #87/#102.
void startContinuity() {
    savedContinuity = snapshot(ContinuityInput);
    drive(ContinuityInput, true);
    setMode(ContinuityInput, 8); // Pull-up input.
    reg(ComparatorMux) = (reg(ComparatorMux) & ~(0xfU << 12)) | (2U << 12);
    reg(Exint + 0x00) &= ~ContinuityLine;
    reg(Exint + 0x08) |= ContinuityLine;
    reg(Exint + 0x0c) &= ~ContinuityLine;
    reg(Exint + 0x14) = ContinuityLine;

    reg(0x40021018) |= 1U << 21; // TMR11 APB2 clock.
    (void)static_cast<uint32_t>(reg(0x40021018));
    reg(Tmr11 + 0x00) = 0;
    reg(Tmr11 + 0x0c) = 0;
    reg(Tmr11 + 0x28) = CoreClockHz / 50000U - 1U;
    reg(Tmr11 + 0x2c) = 24;
    reg(Tmr11 + 0x34) = 0;
    reg(Tmr11 + 0x18) = 0x60; // CH1 PWM mode A.
    reg(Tmr11 + 0x20) = 1;    // CH1 output, active high.
    reg(Tmr11 + 0x44) = 1U << 15;
    reg(Tmr11 + 0x14) = 1;    // Load the prescaler before starting.
    setMode(BuzzerOutput, 0xb);
    reg(Tmr11 + 0x00) = 1;

    continuityEdgeSeen = continuityConfirmed = false;
    continuityActive = true;
    *reinterpret_cast<volatile uint8_t*>(0xe000e400 + ContinuityIrq) = 0xa0;
    reg(0xe000e280) = ContinuityIrqMask;
    reg(Exint + 0x00) |= ContinuityLine;
    reg(0xe000e100) = ContinuityIrqMask;
}

void stopContinuity() {
    reg(0xe000e180) = ContinuityIrqMask;
    reg(Exint + 0x00) &= ~ContinuityLine;
    reg(Exint + 0x14) = ContinuityLine;
    reg(0xe000e280) = ContinuityIrqMask;
    reg(Tmr11 + 0x34) = 0;
    reg(Tmr11 + 0x00) = 0;
    restore(ContinuityInput, savedContinuity);
    continuityActive = false;
}

void serviceContinuity() {
    const uint32_t lastEdge = lastContinuityEdge;
    reg(Tmr11 + 0x34) = continuityConfirmed && milliseconds() - lastEdge < BuzzerHoldMs ? 10 : 0;
}

bool reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

bool transmit(uint16_t word, bool obey = false) {
    const auto high = static_cast<uint8_t>(word >> 8);
    const auto low = static_cast<uint8_t>(word);
    const uint8_t bytes[10] = {uint8_t(obey ? 0xaa : 0), uint8_t(obey ? 0x55 : 0),
        high, low, 0, 0, 0, 0, 0, uint8_t(high + low)};
    const auto deadline = milliseconds() + 20;
    for (const uint8_t byte : bytes) {
        while (!(reg(Usart2) & TxReady)) {
            if (reached(milliseconds(), deadline)) return false;
        }
        reg(Usart2 + 0x04) = byte;
    }
    while (!(reg(Usart2) & TxComplete)) {
        if (reached(milliseconds(), deadline)) return false;
    }
    return true;
}

uint16_t probeWord() {
    return (reg(ProbeState.port + 0x08) & (1U << ProbeState.number)) ? 0x0507 : 0x050a;
}

void consume(uint8_t byte, uint32_t now) {
    if (reportSize == 0) {
        if (byte == 0x5a || byte == 0xaa) report[reportSize++] = byte;
        return;
    }
    const bool isEcho = report[0] == 0xaa;
    if (reportSize == 1 && byte != (isEcho ? 0x55 : 0xa5)) {
        reportSize = 0;
        if (byte == 0x5a || byte == 0xaa) report[reportSize++] = byte;
        return;
    }
    report[reportSize++] = byte;
    if (reportSize != (isEcho ? 10U : 12U)) return;
    reportSize = 0;
    if (isEcho) {
        if (phase == Phase::WaitEcho && report[3] == planFor(selected).selector && report[7] == 0xaa)
            echo = true;
        return;
    }
    reportSeen = true;
    if (phase != Phase::Receive) return;
    lastReportAt = now;
    if (discard) {
        --discard;
        return;
    }
    reading = decodeMeterReport(selected, report);
    for (unsigned i = 0; i < sizeof(report); ++i) lastRawReport[i] = report[i];
    rawReportAvailable = true;
    ++readingSequence;
    readingTimeMs = now;
}

DataStatus fail(DataStatus status, const char* message) {
    stopMeter();
    reading.status = status;
    unsigned i = 0;
    while (message[i] && i + 1U < sizeof(reading.text)) {
        reading.text[i] = message[i];
        ++i;
    }
    reading.text[i] = '\0';
    return status;
}

} // namespace

bool meterFunctionSupported(MeterFunction function) {
    return planFor(function).selector != 0;
}

bool startMeter(MeterFunction function) {
    const ModePlan plan = planFor(function);
    if (!plan.selector) return false;
    if (phase != Phase::Off) stopMeter();
    selected = function;
    reading = {DataStatus::Busy, "Starting multimeter"};
    reportSeen = echo = false;
    rawReportAvailable = false;
    attempts = reportSize = discard = preambleStep = 0;
    readAt = writeAt = 0;
    seenErrors = errorCount;

    reg(0x4002101c) |= 1U << 17; // USART2 APB1 clock
    (void)static_cast<uint32_t>(reg(0x4002101c));
    reg(Usart2 + 0x0c) = 0;
    reg(0x4001002c) &= ~(0xfU << 20); // USART2 GMUX=0, PA2/PA3
    savedTx = snapshot(Tx);
    savedRx = snapshot(Rx);
    savedPower = snapshot(MuxPower);
    for (unsigned i = 0; i < AfeCount; ++i) {
        savedAfe[i] = snapshot(AfePins[i]);
        drive(AfePins[i], (plan.levels & (1U << i)) != 0);
        setMode(AfePins[i], 3);
    }
    setMode(Tx, 0xb);
    setMode(Rx, 0x4);
    reg(Usart2 + 0x08) = PeripheralClockHz / 9600U;
    reg(Usart2 + 0x10) = 0; // 8N1, no flow control
    reg(Usart2 + 0x14) = 0;
    (void)static_cast<uint32_t>(reg(Usart2));
    (void)static_cast<uint32_t>(reg(Usart2 + 0x04));
    *reinterpret_cast<volatile uint8_t*>(0xe000e400 + UartIrq) = 0x80;
    reg(NvicClearPending1) = IrqMask;
    reg(NvicSetEnable1) = IrqMask;
    reg(Usart2 + 0x0c) = 0x202c; // USART enable, RX/TX, RX interrupt
    drive(MuxPower, true);
    setMode(MuxPower, 3);
    const uint32_t now = milliseconds();
    phase = Phase::Wake;
    wakeDeadline = now + WakeLimitMs;
    nextPollAt = now + 20;
    return true;
}

void stopMeter() {
    if (phase == Phase::Off) return;
    if (continuityActive) stopContinuity();
    reg(NvicClearEnable1) = IrqMask;
    reg(Usart2 + 0x0c) = 0;
    reg(NvicClearPending1) = IrqMask;
    drive(MuxPower, false);
    for (unsigned i = 0; i < AfeCount; ++i) restore(AfePins[i], savedAfe[i]);
    restore(MuxPower, savedPower);
    restore(Tx, savedTx);
    restore(Rx, savedRx);
    phase = Phase::Off;
    rawReportAvailable = false;
    reading = {DataStatus::NoData, {}};
}

DataStatus serviceMeter(uint32_t now) {
    if (phase == Phase::Off) return reading.status;
    if (errorCount != seenErrors) {
        seenErrors = errorCount;
        readAt = writeAt;
        reportSize = 0;
    }
    while (readAt != writeAt) {
        const unsigned index = readAt;
        const uint8_t byte = queue[index];
        readAt = (index + 1U) % QueueSize;
        consume(byte, now);
    }
    switch (phase) {
    case Phase::Wake:
        if (reportSeen) {
            phase = Phase::Configure;
            dueAt = now + 200;
            break;
        }
        if (reached(now, wakeDeadline)) return fail(DataStatus::Timeout, "Meter wake timeout");
        if (reached(now, nextPollAt)) {
            if (!transmit(0x0509)) return fail(DataStatus::IoError, "Meter USART error");
            nextPollAt = now + PollMs;
        }
        break;
    case Phase::Configure: {
        if (!reached(now, dueAt)) break;
        constexpr unsigned PreambleLength = 4;
        if (preambleStep < PreambleLength) {
            const uint16_t words[PreambleLength] = {0x0508, 0x0509, probeWord(), 0x0514};
            if (!transmit(words[preambleStep++])) return fail(DataStatus::IoError, "Meter USART error");
            dueAt = now + 20;
            break;
        }
        if ((selected == MeterFunction::Diode || selected == MeterFunction::Continuity) &&
            preambleStep < PreambleLength + 2U) {
            const uint16_t word = preambleStep++ == PreambleLength ? 0 : 0x002c;
            if (!transmit(word)) return fail(DataStatus::IoError, "Meter USART error");
            dueAt = now + 20;
            break;
        }
        echo = false;
        if (!transmit(0x0500U | planFor(selected).selector, true))
            return fail(DataStatus::IoError, "Meter USART error");
        ++attempts;
        phase = Phase::WaitEcho;
        dueAt = now + EchoLimitMs;
        break;
    }
    case Phase::WaitEcho:
        if (echo) {
            phase = Phase::Probe;
            dueAt = now + 20;
        } else if (reached(now, dueAt)) {
            if (attempts == Attempts) return fail(DataStatus::Timeout, "Meter selector timeout");
            phase = Phase::Configure;
        }
        break;
    case Phase::Probe:
        if (!reached(now, dueAt)) break;
        if (!transmit(probeWord())) return fail(DataStatus::IoError, "Meter USART error");
        phase = Phase::Receive;
        discard = 2;
        lastReportAt = now;
        nextPollAt = now + 20;
        if (selected == MeterFunction::Auto || selected == MeterFunction::Continuity)
            startContinuity();
        break;
    case Phase::Receive:
        if (continuityActive) serviceContinuity();
        if (reached(now, nextPollAt)) {
            if (!transmit(0x0509)) return fail(DataStatus::IoError, "Meter USART error");
            nextPollAt = now + PollMs;
        }
        if (now - lastReportAt >= 4 * PollMs) {
            reading = {DataStatus::Stale, "Waiting for a fresh reading"};
            rawReportAvailable = false;
        }
        break;
    case Phase::Off:
        break;
    }
    return reading.status;
}

const char* meterReading() {
    return reading.text;
}

const MeterDisplay& meterResult() { return reading; }

bool meterRawReport(uint8_t (&output)[12]) {
    if (!rawReportAvailable) return false;
    for (unsigned i = 0; i < sizeof(output); ++i) output[i] = lastRawReport[i];
    return true;
}

uint32_t meterReadingSequence() { return readingSequence; }
uint32_t meterReadingTimeMs() { return readingTimeMs; }

} // namespace openosc::fnirsi

extern "C" void EXINT3_IRQHandler() {
    using namespace openosc::fnirsi;
    if (!(reg(Exint + 0x14) & ContinuityLine)) return;
    reg(Exint + 0x14) = ContinuityLine;
    const uint32_t now = milliseconds();
    const uint32_t gap = now - lastContinuityEdge;
    if (continuityEdgeSeen && gap <= BuzzerConfirmMs) continuityConfirmed = true;
    else if (gap >= BuzzerHoldMs) continuityConfirmed = false;
    lastContinuityEdge = now;
    continuityEdgeSeen = true;
}

extern "C" void USART2_IRQHandler() {
    using namespace openosc::fnirsi;
    const uint32_t status = reg(Usart2);
    if (!(status & (RxReady | RxErrors))) return;
    const auto byte = static_cast<uint8_t>(reg(Usart2 + 0x04));
    const unsigned index = writeAt;
    const unsigned next = (index + 1U) % QueueSize;
    if ((status & RxErrors) || next == readAt) {
        errorCount = errorCount + 1U;
        return;
    }
    queue[index] = byte;
    writeAt = next;
}
