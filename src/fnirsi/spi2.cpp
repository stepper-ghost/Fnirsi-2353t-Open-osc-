#include "openosc/fnirsi/spi2.hpp"
#include "openosc/fnirsi/board.hpp"

namespace openosc::fnirsi::spi2 {
namespace {
constexpr unsigned Spi = 0x40003800, GpioB = 0x40010C00, Crm = 0x40021000;
constexpr uint32_t Enable = 1u << 6, Master = (1u << 9) | (1u << 8) | (1u << 2);
volatile uint32_t &reg(unsigned address) { return *reinterpret_cast<volatile uint32_t *>(address); }

bool wait(uint32_t mask, bool set) {
    const auto start = milliseconds();
    while (bool(reg(Spi + 8) & mask) != set) {
        if (milliseconds() - start >= 2) return false;
    }
    return true;
}
}

void initialize() {
    reg(Crm + 0x18) |= 1u << 3;  // GPIOB
    reg(Crm + 0x1C) |= 1u << 14; // SPI2
    (void)static_cast<uint32_t>(reg(Crm + 0x18));
    flashSelected(false);
    reg(GpioB + 4) = (reg(GpioB + 4) & 0x0000ffff) | 0xb4b30000;
    clock(6);
    reg(Spi + 4) = 0;
}

void clock(uint8_t dividerCode) {
    const uint32_t control = Master | (uint32_t(dividerCode) << 3);
    if (reg(Spi) == (control | Enable)) return;
    reg(Spi) = control;
    reg(Spi) = control | Enable;
}

void flashSelected(bool selected) {
    reg(GpioB + (selected ? 0x14 : 0x10)) = 1u << 12;
}

bool exchange(uint8_t outgoing, uint8_t &incoming) {
    if (!wait(1u << 1, true)) return false;
    auto &data = *reinterpret_cast<volatile uint8_t *>(Spi + 12);
    data = outgoing;
    if (!wait(1u, true)) return false;
    incoming = data;
    return true;
}

bool finish() { return wait(1u << 7, false); }
}
