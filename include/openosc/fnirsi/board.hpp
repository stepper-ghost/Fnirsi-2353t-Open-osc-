#pragma once

#include <cstdint>

namespace openosc::fnirsi {

inline constexpr uint32_t CoreClockHz = 240000000;
inline constexpr uint32_t PeripheralClockHz = CoreClockHz / 2;
inline constexpr unsigned DisplayWidth = 320;
inline constexpr unsigned DisplayHeight = 240;

// Configures the clocks, the 1 ms SysTick interrupt and the passive keys.
bool initializeBoard();
uint32_t milliseconds();
void delay(uint32_t ms);
void feedWatchdog();
void backlight(bool enabled);
// Stock brightness range is 25–100%, in steps of five.
void setBacklightBrightness(unsigned percent);
unsigned backlightBrightness();

struct BatteryStatus {
    uint16_t adcCode;
    bool valid;
};

// PB1/ADC1 channel 9, exposed as raw codes pending per-board voltage verification.
void serviceBattery(uint32_t now);
BatteryStatus batteryStatus();
[[noreturn]] void powerOff();

enum class Button : uint16_t {
    Power = 1U << 0,
    Auto = 1U << 1,
    Ch1 = 1U << 2,
    Move = 1U << 3,
    Select = 1U << 4,
    Trigger = 1U << 5,
    Parameter = 1U << 6,
    Ch2 = 1U << 7,
    Save = 1U << 8,
    Menu = 1U << 9,
    Up = 1U << 10,
    Down = 1U << 11,
    Left = 1U << 12,
    Right = 1U << 13,
    RunStop = 1U << 14,
};

// The matrix returns a raw snapshot. Apply debouncing in the input service.
uint16_t buttons();
constexpr bool isPressed(uint16_t buttons, Button button) {
    return (buttons & static_cast<uint16_t>(button)) != 0;
}

void initializeDisplay();
void setDisplayWindow(unsigned x, unsigned y, unsigned width, unsigned height);
void writePixels(const uint16_t* pixels, unsigned count);
void fillDisplay(uint16_t color);

} // namespace openosc::fnirsi

// Call after establishing the stack and before initializing .data or .bss.
extern "C" void openosc_fnirsi_early_power_hold();
extern "C" void SysTick_Handler();
