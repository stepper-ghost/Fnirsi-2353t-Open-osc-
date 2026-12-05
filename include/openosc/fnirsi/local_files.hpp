#pragma once
#include "openosc/acquisition/frame.hpp"
#include <cstddef>
#include <cstdint>

namespace openosc::fnirsi::localFiles {
struct Entry {
    char name[13]{};
    uint32_t bytes = 0;
};

enum class Status { Ok, Unavailable, Invalid, Full, End, IoError };
Status entry(unsigned index, Entry &out);
Status visit(bool (*visitor)(const Entry &, void *), void *context);
Status read(const char *name, uint32_t offset, uint8_t *bytes, size_t capacity, size_t &count);
Status remove(const char *name);
Status save(const scope::FrameView &frame, Entry &out);
}
