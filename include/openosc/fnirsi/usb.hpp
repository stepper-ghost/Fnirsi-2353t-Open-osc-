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
}
