#pragma once
#include <cstdint>

namespace openosc::fnirsi::spi2 {
void initialize();
void clock(uint8_t dividerCode);
void flashSelected(bool selected);
bool exchange(uint8_t outgoing, uint8_t &incoming);
bool finish();
}
