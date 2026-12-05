#pragma once
#include "openosc/companion/protocol.hpp"
#include <cstddef>
#include <cstdint>

namespace openosc::fnirsi {
bool initializeCompanion();
bool companionEnabled();
bool companionRequest(companion::Frame &frame);
bool memoryCapacity(uint32_t &bytes);
bool memoryWrite(uint32_t address, const uint8_t *bytes, size_t count);
bool memoryRead(uint32_t address, uint8_t *bytes, size_t count);
}
