#include "openosc/fnirsi/usb.hpp"
#include "openosc/fnirsi/board.hpp"
#include "at32f403a_407.h"
#include "tusb.h"

#include <algorithm>

namespace {
constexpr uintptr_t Clock = 0x40021000;
constexpr uintptr_t Acc = 0x40015800;
constexpr uintptr_t Usb = 0x40005C00;
constexpr uintptr_t ExtiPending = 0x40010414;
constexpr uint32_t UsbWakeLine = 1u << 18;
constexpr uint32_t UsbPeripheral = 1u << 23;
constexpr uint32_t UsbPullupOff = 1u << 1;
constexpr uint32_t ClockReady = 1u << 1;
constexpr unsigned UsbIrqs[] = {USBFS_H_CAN1_TX_IRQn, USBFS_L_CAN1_RX0_IRQn, USBFSWakeUp_IRQn};
constexpr uint16_t ConfigSize = TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN
    + TUD_USBTMC_IF_DESCRIPTOR_LEN + TUD_USBTMC_BULK_DESCRIPTORS_LEN;

// Development VID/PID. A distinct product ID lets hosts cache the composite interface layout.
constexpr tusb_desc_device_t Device{
    sizeof(tusb_desc_device_t), TUSB_DESC_DEVICE, 0x0200,
    TUSB_CLASS_MISC, MISC_SUBCLASS_COMMON, MISC_PROTOCOL_IAD,
    CFG_TUD_ENDPOINT0_SIZE, 0xCAFE, 0x4011, 0x0100, 1, 2, 3, 1,
};
constexpr uint8_t Config[] = {
    TUD_CONFIG_DESCRIPTOR(1, 3, 0, ConfigSize, TUSB_DESC_CONFIG_ATT_SELF_POWERED, 2),
    TUD_CDC_DESCRIPTOR(0, 4, 0x81, 8, 0x02, 0x82, 64),
    TUD_USBTMC_IF_DESCRIPTOR(2, 2, 5, TUD_USBTMC_PROTOCOL_STD),
    TUD_USBTMC_BULK_DESCRIPTORS(0x03, 0x83, 64),
};
static_assert(sizeof(Config) == ConfigSize);

uint32_t generation = 0;
bool dtrAsserted = false;

volatile uint32_t &reg(uintptr_t address) { return *reinterpret_cast<volatile uint32_t *>(address); }

bool initializeClock() {
    using namespace openosc::fnirsi;
    reg(Clock) |= 1u;
    const uint32_t started = milliseconds();
    while (!(reg(Clock) & ClockReady))
        if (milliseconds() - started >= 20) return false;

    // The AT32 TinyUSB reference uses the undivided 48 MHz HICK and SOF trimming.
    // The scope's 240 MHz PLL remains the system clock.
    reg(Clock + 0x30) |= 1u << 25;
    reg(Clock + 0x54) |= (1u << 9) | (1u << 8);
    reg(Clock + 0x18) |= 1u << 22;
    (void)static_cast<uint32_t>(reg(Clock + 0x18));
    reg(Acc + 0x04) = 0;
    reg(Acc + 0x0C) = 7980;
    reg(Acc + 0x10) = 8000;
    reg(Acc + 0x14) = 8020;
    reg(Acc + 0x04) = 3; // Trim the oscillator using USB start-of-frame.
    return true;
}

void prepareInterrupts() {
    reg(Clock + 0x5C) &= ~1u; // Factory USB/CAN vector positions 19 and 20.
    auto *const priority = reinterpret_cast<volatile uint8_t *>(0xE000E400);
    auto *const clear = reinterpret_cast<volatile uint32_t *>(0xE000E280);
    for (const unsigned irq : UsbIrqs) {
        clear[irq / 32] = 1u << (irq % 32);
        priority[irq] = 0x60; // Same priority: one FSDEV handler drives all three entry points.
    }
}
}

namespace openosc::fnirsi {
void serviceUsbTmc();

bool initializeUsb() {
    if (tud_inited()) return true;
    if (!initializeClock()) return false;

    reg(Clock + 0x1C) |= UsbPeripheral;
    (void)static_cast<uint32_t>(reg(Clock + 0x1C));
    reg(Clock + 0x10) |= UsbPeripheral;
    reg(Clock + 0x10) &= ~UsbPeripheral;
    reg(Usb + 0x60) |= UsbPullupOff;
    delay(25); // Let the host recognize a detach after the factory IAP handoff.
    prepareInterrupts();
    const tusb_rhport_init_t setup{TUSB_ROLE_DEVICE, TUSB_SPEED_FULL};
    return tusb_init(0, &setup);
}

void serviceUsb() {
    if (!tud_inited()) return;
    tud_task_ext(0, false);
    serviceUsbTmc();
}

bool usbConnected() { return tud_inited() && tud_cdc_connected(); }

uint32_t usbSessionGeneration() { return generation; }

size_t readUsb(uint8_t *bytes, size_t count) {
    return usbConnected() && bytes && count ? tud_cdc_read(bytes, count) : 0;
}

size_t writeUsb(const uint8_t *bytes, size_t count) {
    if (!usbConnected() || !bytes || !count) return 0;
    const auto accepted = tud_cdc_write(bytes, std::min<size_t>(count, tud_cdc_write_available()));
    tud_cdc_write_flush();
    return accepted;
}
}

extern "C" uint32_t tusb_time_millis_api() { return openosc::fnirsi::milliseconds(); }

extern "C" void openosc_fnirsi_usb_irq() {
    if (reg(ExtiPending) & UsbWakeLine) reg(ExtiPending) = UsbWakeLine;
    tud_int_handler(0);
}

extern "C" void tud_mount_cb() { ++generation; }
extern "C" void tud_umount_cb() {
    dtrAsserted = false;
    ++generation;
}

extern "C" void tud_cdc_line_state_cb(uint8_t, bool dtr, bool) {
    if (dtrAsserted == dtr) return;
    dtrAsserted = dtr;
    ++generation;
    if (!dtr) {
        tud_cdc_read_flush();
        tud_cdc_write_clear();
    }
}

extern "C" const uint8_t *tud_descriptor_device_cb() {
    return reinterpret_cast<const uint8_t *>(&Device);
}

extern "C" const uint8_t *tud_descriptor_configuration_cb(uint8_t index) {
    return index == 0 ? Config : nullptr;
}

extern "C" const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t) {
    static uint16_t descriptor[32];
    constexpr const char *names[] = {"", "OpenOSC", "OpenOSC FNIRSI 2C53T", "", "SCPI Serial", "SCPI USBTMC"};
    unsigned length = 0;
    if (!index) {
        descriptor[1] = 0x0409;
        length = 1;
    } else if (index == 3) {
        const auto *const uid = reinterpret_cast<const volatile uint32_t *>(0x1FFFF7E8);
        constexpr char hex[] = "0123456789ABCDEF";
        for (unsigned word = 0; word < 3; ++word) {
            const uint32_t value = uid[word];
            for (unsigned i = 0; i < 8; ++i) descriptor[++length] = hex[(value >> (28 - i * 4)) & 15];
        }
    } else if (index < sizeof(names) / sizeof(*names)) {
        const char *text = names[index];
        while (*text && length < 31) descriptor[++length] = static_cast<uint8_t>(*text++);
    } else {
        return nullptr;
    }
    descriptor[0] = (uint16_t(TUSB_DESC_STRING) << 8) | uint16_t(2 + length * 2);
    return descriptor;
}
