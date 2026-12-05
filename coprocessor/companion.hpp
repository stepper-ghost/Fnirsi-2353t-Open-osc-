#pragma once
#include "protocol.hpp"
#include "openosc/companion/protocol.hpp"

namespace fnirsi::link {
// A radio command is exactly one short OpenOSC COBS frame, including both delimiters.
inline bool decode_companion(const uint8_t *data, size_t size, openosc::companion::Frame &frame) {
    using openosc::companion::Wire;
    if (size < Wire::Overhead || size > Wire::Bytes || data[0] || data[size - 1] ||
        std::memchr(data + 1, 0, size - 2)) return false;
    Wire wire;
    for (size_t i = 0; i + 1 < size; ++i) wire.feed(data[i], frame);
    return wire.feed(data[size - 1], frame);
}

inline bool encode_companion(uint8_t *packet, Message message, const openosc::companion::Frame &frame) {
    uint8_t wire[openosc::companion::Wire::Bytes];
    message.length = openosc::companion::Wire::encode(frame, wire);
    return message.length && encode(packet, message, wire, message.length);
}
}
