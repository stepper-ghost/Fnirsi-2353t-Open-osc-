#pragma once

#include <cstddef>
#include <cstdint>

namespace openosc::fnirsi {
bool initializeUsb();
void serviceUsb();
bool usbConnected();
// Changes on port open/close or USB reset so a control session cannot inherit partial commands.
uint32_t usbSessionGeneration();
size_t readUsb(uint8_t *bytes, size_t count);
size_t writeUsb(const uint8_t *bytes, size_t count);

struct UsbTmcRead {
    size_t size;
    bool endOfMessage;
};
// Consume transport bytes once. Feed the final EOM to SCPI only after all bytes are consumed.
UsbTmcRead readUsbTmc(uint8_t *bytes, size_t count);
// The accepted bytes are copied into an owned transfer buffer, up to the host's read allowance.
size_t writeUsbTmc(const uint8_t *bytes, size_t count, bool endOfMessage = true);
uint32_t usbTmcSessionGeneration();
}
