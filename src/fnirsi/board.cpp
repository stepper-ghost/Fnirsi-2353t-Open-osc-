#include "openosc/fnirsi/board.hpp"

// Pin assignments, matrix topology and ST7789V timings are from OpenScope-2C53T
// at e5fdee06679deaed0de69b648381786263055cce (GPL-3.0). See button_scan.c,
// main.c and reverse_engineering/analysis_v120/master_init_decode_diff_2026-06-13.md.
// AT32 register definitions are from Artery's AT32F403A/407 reference manual.
namespace openosc::fnirsi {
namespace {

constexpr uintptr_t Crm = 0x40021000;
constexpr uintptr_t GpioA = 0x40010800;
constexpr uintptr_t GpioB = 0x40010c00;
constexpr uintptr_t GpioC = 0x40011000;
constexpr uintptr_t GpioD = 0x40011400;
constexpr uintptr_t GpioE = 0x40011800;
constexpr uintptr_t Adc1 = 0x40012400;
constexpr uintptr_t Tmr10 = 0x40015000;
constexpr uintptr_t Xmc = 0xa0000000;
constexpr uintptr_t IomuxGmux3 = 0x40010030;
constexpr uintptr_t WatchdogCommand = 0x40003000;
constexpr uintptr_t SysTick = 0xe000e010;

volatile uint32_t& reg(uintptr_t address) {
    return *reinterpret_cast<volatile uint32_t*>(address);
}

struct Pin {
    uintptr_t port;
    unsigned number;
};

constexpr Pin PowerHold{GpioC, 9};
constexpr Pin Backlight{GpioB, 8};
constexpr Pin BatterySense{GpioB, 1};
constexpr Pin PowerKey{GpioC, 8};
constexpr Pin ParameterKey{GpioB, 7};
constexpr Pin UpKey{GpioC, 13};

constexpr Pin Rows[] = {{GpioA, 7}, {GpioC, 5}, {GpioB, 0}, {GpioE, 2}};
constexpr Pin Columns[] = {{GpioE, 3}, {GpioA, 8}, {GpioC, 10}};
constexpr Button Matrix[][3] = {
    {Button::Ch2, Button::Trigger, Button::Left},
    {Button::Down, Button::Select, Button::Ch1},
    {Button::Save, Button::Move, Button::RunStop},
    {Button::Menu, Button::Right, Button::Auto},
};

enum class PinMode : uint32_t {
    Analog = 0,
    PushPull = 0x3,
    PullInput = 0x8,
    AlternatePushPull = 0xb,
};

volatile uint32_t ticks;
unsigned remainingPixels;
unsigned brightness = 100;
bool backlightEnabled;
bool backlightPwmReady;
bool batteryAdcReady;
bool batteryReadingPending;
uint32_t batteryStartedAt;
BatteryStatus batteryReading{};

void mode(Pin pin, PinMode value) {
    const unsigned shift = (pin.number & 7U) * 4U;
    auto& config = reg(pin.port + (pin.number < 8 ? 0 : 4));
    config = (config & ~(0xfU << shift)) | (static_cast<uint32_t>(value) << shift);
}

void drive(Pin pin, bool high) {
    reg(pin.port + (high ? 0x10 : 0x14)) = 1U << pin.number;
}

bool high(Pin pin) {
    return (reg(pin.port + 0x08) & (1U << pin.number)) != 0;
}

void input(Pin pin, bool pullUp) {
    mode(pin, PinMode::PullInput);
    drive(pin, pullUp);
}

void output(Pin pin, bool level) {
    drive(pin, level);
    mode(pin, PinMode::PushPull);
}

// Reads after the last GPIO mode change; match the reference scan's settling.
void settleMatrix() {
    __asm__ volatile ("nop\nnop\nnop\nnop" ::: "memory");
}

bool waitRegister(volatile uint32_t& value, uint32_t mask, uint32_t expected) {
    for (unsigned attempt = 0; attempt < 1000000; ++attempt) {
        if ((value & mask) == expected) return true;
    }
    return false;
}

void enableApb2Peripheral(uint32_t mask) {
    reg(Crm + 0x18) |= mask;
    (void)static_cast<uint32_t>(reg(Crm + 0x18));
    reg(Crm + 0x0c) |= mask;
    reg(Crm + 0x0c) &= ~mask;
}

void initializeBacklightPwm() {
    // Stock TMR10 CH1 on PB8, verified by the OpenScope-2C53T bench
    // result in docs/re/system_map_corrections.md section 7.
    enableApb2Peripheral(1U << 20);
    reg(Tmr10 + 0x28) = CoreClockHz / 1000000U - 1U;
    reg(Tmr10 + 0x2c) = 99;
    reg(Tmr10 + 0x34) = 0;
    reg(Tmr10 + 0x18) = 0x68; // PWM mode A, CH1 compare preload.
    reg(Tmr10 + 0x20) = 1;    // Active-high CH1 output.
    reg(Tmr10 + 0x44) = 1U << 15;
    reg(Tmr10 + 0x14) = 1;    // Load the prescaler and initial duty.
    reg(Tmr10 + 0x00) = 1;
    mode(Backlight, PinMode::AlternatePushPull);
    backlightPwmReady = true;
}

void initializeBatteryAdc() {
    // Stock ADC1 sequence: OpenScope-2C53T master_init_decode_diff_2026-06-13.md.
    constexpr uint32_t ResetCalibration = 1U << 3;
    constexpr uint32_t Calibrate = 1U << 2;
    enableApb2Peripheral(1U << 9);
    mode(BatterySense, PinMode::Analog);
    reg(Adc1 + 0x10) = 7U << 27; // Channel 9, 239.5-cycle sample.
    reg(Adc1 + 0x34) = 9;        // First channel of a single conversion.
    auto& control = reg(Adc1 + 0x08);
    control = (7U << 17) | (1U << 20) | 1U; // Software trigger, right aligned, enabled.
    control |= ResetCalibration;
    if (!waitRegister(control, ResetCalibration, 0)) return;
    control |= Calibrate;
    batteryAdcReady = waitRegister(control, Calibrate, 0);
}

bool configureClock() {
    auto& control = reg(Crm);
    auto& config = reg(Crm + 0x04);
    auto& misc3 = reg(Crm + 0x54);
    constexpr uint32_t HInternal = 1U << 0;
    constexpr uint32_t HInternalReady = 1U << 1;
    constexpr uint32_t HExternal = 1U << 16;
    constexpr uint32_t HExternalReady = 1U << 17;
    constexpr uint32_t HExternalBypass = 1U << 18;
    constexpr uint32_t Pll = 1U << 24;
    constexpr uint32_t PllReady = 1U << 25;
    constexpr uint32_t ClockSelect = 3U;
    constexpr uint32_t ClockStatus = 3U << 2;
    constexpr uint32_t AutoStep = 3U << 4;
    constexpr uint32_t ExternalDivider = 3U << 12;

    // The factory bootloader can hand off with its PLL still active.
    control |= HInternal;
    if (!waitRegister(control, HInternalReady, HInternalReady)) return false;
    config &= ~ClockSelect;
    if (!waitRegister(config, ClockStatus, 0)) return false;
    control &= ~Pll;
    if (!waitRegister(control, PllReady, 0)) return false;
    control &= ~HExternal;
    if (!waitRegister(control, HExternalReady, 0)) return false;
    control &= ~HExternalBypass;
    control |= HExternal;
    if (!waitRegister(control, HExternalReady, HExternalReady)) return false;

    // PLL x60 encoding is 59. 8 MHz HEXT / 2 x 60 = 240 MHz.
    // AHB / 1, APB1 / 2, APB2 / 2, ADC / 6.
    constexpr uint32_t PllConfig = (1U << 31) | (3U << 29) | (11U << 18)
        | (1U << 17) | (1U << 16);
    constexpr uint32_t Prescalers = (2U << 14) | (4U << 11) | (4U << 8);
    constexpr uint32_t ClockFields = (0xfU << 28) | (0x3fU << 16) | (0xfffU << 4);
    config = (config & ~ClockFields) | PllConfig | Prescalers;
    misc3 &= ~ExternalDivider;
    control |= Pll;
    if (!waitRegister(control, PllReady, PllReady)) return false;
    misc3 |= AutoStep;
    config = (config & ~ClockSelect) | 2U;
    const bool running = waitRegister(config, ClockStatus, 2U << 2);
    misc3 &= ~AutoStep;
    return running;
}

void lcdCommand(uint8_t command) {
    // CPU address bit 17 selects XMC A16 on the 16-bit SRAM bus. A16 is PD11.
    *reinterpret_cast<volatile uint16_t*>(0x6001fffe) = command;
}

volatile uint16_t& lcdData() {
    return *reinterpret_cast<volatile uint16_t*>(0x60020000);
}

void lcdRange(uint8_t command, unsigned start, unsigned end) {
    lcdCommand(command);
    lcdData() = static_cast<uint16_t>(start >> 8);
    lcdData() = start & 0xffU;
    lcdData() = static_cast<uint16_t>(end >> 8);
    lcdData() = end & 0xffU;
}

} // namespace

bool initializeBoard() {
    openosc_fnirsi_early_power_hold();
    feedWatchdog();
    // GPIO A through E and the alternate-function controller; preserve other gates.
    reg(Crm + 0x18) |= 0x7dU;
    (void)static_cast<uint32_t>(reg(Crm + 0x18));
    output(Backlight, false);
    input(PowerKey, true);
    input(ParameterKey, false);
    input(UpKey, true);
    for (const Pin pin : Rows) input(pin, true);
    for (const Pin pin : Columns) input(pin, true);

    if (!configureClock()) return false;
    initializeBacklightPwm();
    initializeBatteryAdc();
    reg(SysTick) = 0;
    reg(SysTick + 0x04) = CoreClockHz / 1000U - 1U;
    reg(SysTick + 0x08) = 0;
    reg(SysTick) = 7; // Processor clock, tick interrupt and counter enabled.
    return true;
}

uint32_t milliseconds() {
    return ticks;
}

void delay(uint32_t ms) {
    const auto start = milliseconds();
    while (milliseconds() - start < ms) feedWatchdog();
}

void feedWatchdog() {
    reg(WatchdogCommand) = 0xaaaa; // Reload if inherited from the stock bootloader.
}

void backlight(bool enabled) {
    backlightEnabled = enabled;
    if (backlightPwmReady) {
        reg(Tmr10 + 0x34) = enabled ? brightness : 0U;
        if (!enabled) reg(Tmr10 + 0x14) = 1; // Blank before releasing the power latch.
    } else {
        drive(Backlight, enabled);
    }
}

void setBacklightBrightness(unsigned percent) {
    if (percent < 25) percent = 25;
    if (percent > 100) percent = 100;
    brightness = (percent + 2U) / 5U * 5U;
    if (backlightEnabled) backlight(true);
}

unsigned backlightBrightness() { return brightness; }

void serviceBattery(uint32_t now) {
    constexpr uint32_t ConversionComplete = 1U << 1;
    constexpr uint32_t SoftwareTrigger = 1U << 22;
    if (!batteryAdcReady) return;
    if (batteryReadingPending) {
        if (reg(Adc1) & ConversionComplete) {
            batteryReading = {static_cast<uint16_t>(reg(Adc1 + 0x4c) & 0x0fffU), true};
            batteryReadingPending = false;
        } else if (now - batteryStartedAt >= 10U) {
            batteryReading.valid = false;
            batteryReadingPending = false;
        }
        return;
    }
    if (now - batteryStartedAt < 1000U) return;
    (void)static_cast<uint32_t>(reg(Adc1 + 0x4c)); // Clear any unread conversion.
    reg(Adc1 + 0x08) |= SoftwareTrigger;
    batteryStartedAt = now;
    batteryReadingPending = true;
}

BatteryStatus batteryStatus() { return batteryReading; }

[[noreturn]] void powerOff() {
    backlight(false);
    drive(PowerHold, false);
    // The mechanical power key may still hold the rail until it is released.
    for (;;) {
        feedWatchdog();
        __asm__ volatile ("wfi");
    }
}

uint16_t buttons() {
    uint16_t state = 0;
    if (!high(PowerKey)) state |= static_cast<uint16_t>(Button::Power);
    if (high(ParameterKey)) state |= static_cast<uint16_t>(Button::Parameter);
    if (!high(UpKey)) state |= static_cast<uint16_t>(Button::Up);

    for (const Pin pin : Columns) output(pin, false);
    settleMatrix();
    unsigned activeRows = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (!high(Rows[i])) activeRows |= 1U << i;
    }
    for (const Pin pin : Columns) input(pin, true);
    // With multiple active rows the inverse scan cannot disambiguate switches.
    if (activeRows == 0 || (activeRows & (activeRows - 1U)) != 0) return state;

    const unsigned row = static_cast<unsigned>(__builtin_ctz(activeRows));
    for (const Pin pin : Rows) output(pin, false);
    settleMatrix();
    for (unsigned i = 0; i < 3; ++i) {
        if (!high(Columns[i])) state |= static_cast<uint16_t>(Matrix[row][i]);
    }
    for (const Pin pin : Rows) input(pin, true);
    return state;
}

void initializeDisplay() {
    backlight(false);
    // PD6 is the panel's active-low RESX. Set its latch before enabling output.
    // OpenScope-2C53T #85/#90 confirmed the stock reset pin and bus timing.
    output({GpioD, 6}, true);
    reg(Crm + 0x14) |= 1U << 8; // XMC clock
    (void)static_cast<uint32_t>(reg(Crm + 0x14));
    reg(IomuxGmux3) |= 1U << 27; // XMC does not use NADV.

    constexpr unsigned PortDPins[] = {0, 1, 4, 5, 7, 8, 9, 10, 11, 14, 15};
    for (const unsigned pin : PortDPins) mode({GpioD, pin}, PinMode::AlternatePushPull);
    for (unsigned pin = 7; pin <= 15; ++pin) mode({GpioE, pin}, PinMode::AlternatePushPull);

    reg(Xmc) = 0x5010; // 16-bit SRAM, write enable, separate write timing
    reg(Xmc + 0x04) = 0x02020424;
    reg(Xmc + 0x104) = 0x00000a06; // 6 + 10 HCLK cycles at 240 MHz, 66.7 ns.
    reg(Xmc) |= 1U; // Enable bank 1, region 1.
    delay(50);

    lcdCommand(0x01); // Software reset
    delay(200);
    lcdCommand(0x11); // Sleep out
    delay(200);
    lcdCommand(0x36); // Memory access control
    delay(1);
    lcdData() = 0xa0; // Landscape
    delay(10);
    lcdCommand(0x3a); // Interface pixel format
    delay(1);
    lcdData() = 0x55; // RGB565
    delay(10);
    lcdCommand(0x29); // Display on
    delay(50);

    fillDisplay(0);
    backlight(true);
}

void setDisplayWindow(unsigned x, unsigned y, unsigned width, unsigned height) {
    remainingPixels = 0;
    if (x >= DisplayWidth || y >= DisplayHeight || width == 0 || height == 0) return;
    if (width > DisplayWidth - x) width = DisplayWidth - x;
    if (height > DisplayHeight - y) height = DisplayHeight - y;
    lcdRange(0x2a, x, x + width - 1U);
    lcdRange(0x2b, y, y + height - 1U);
    lcdCommand(0x2c);
    remainingPixels = width * height;
}

void writePixels(const uint16_t* pixels, unsigned count) {
    if (count > remainingPixels) count = remainingPixels;
    remainingPixels -= count;
    for (unsigned i = 0; i < count; ++i) lcdData() = pixels[i];
}

void fillDisplay(uint16_t color) {
    setDisplayWindow(0, 0, DisplayWidth, DisplayHeight);
    for (unsigned i = 0; i < DisplayWidth * DisplayHeight; ++i) lcdData() = color;
    remainingPixels = 0;
}

} // namespace openosc::fnirsi

extern "C" void openosc_fnirsi_early_power_hold() {
    using namespace openosc::fnirsi;
    reg(Crm + 0x18) |= 1U << 4; // GPIOC clock
    (void)static_cast<uint32_t>(reg(Crm + 0x18));
    output(PowerHold, true);
}

extern "C" void SysTick_Handler() {
    openosc::fnirsi::ticks = openosc::fnirsi::ticks + 1U;
}
