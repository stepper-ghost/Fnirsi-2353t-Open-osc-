#pragma once
#include "openosc/acquisition/frame.hpp"
#include <algorithm>
#include <cstdint>

namespace openosc::fnirsi {
inline constexpr uint32_t CaptureHeaderBytes = 24;
inline void captureHeader(const scope::FrameMetadata &metadata, uint8_t (&header)[CaptureHeaderBytes]) {
    header[0] = 'O'; header[1] = 'S'; header[2] = 'C'; header[3] = '1';
    const uint32_t fields[] = {metadata.sequence, metadata.samples, metadata.samplesPerSecond.numerator,
                               metadata.samplesPerSecond.denominator, uint32_t(metadata.timingVerified)};
    for (unsigned field = 0; field < 5; ++field)
        for (unsigned byte = 0; byte < 4; ++byte)
            header[4 + field * 4 + byte] = uint8_t(fields[field] >> (byte * 8));
}

inline bool readCaptureHeader(const uint8_t (&header)[CaptureHeaderBytes], uint32_t capacity,
                              scope::FrameMetadata &metadata) {
    if (header[0] != 'O' || header[1] != 'S' || header[2] != 'C' || header[3] != '1') return false;
    const auto get = [&](unsigned field) {
        const auto *p = header + 4 + field * 4;
        return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
    };
    const auto count = get(1);
    const Rational rate{get(2), get(3)};
    const auto timing = get(4);
    if (!count || count > capacity || !rate.valid() || timing > 1) return false;
    metadata = {};
    metadata.sequence = get(0);
    metadata.samples = metadata.ring = count;
    metadata.samplesPerSecond = rate;
    metadata.timingVerified = timing;
    metadata.layout = scope::Layout::Linear;
    metadata.correctParallelAdcGlitches = false;
    return true;
}

template<class Write> bool writeCaptureSamples(const scope::FrameView &frame, Write &&write) {
    uint8_t chunk[1024];
    auto reader = frame.pairCursor();
    const auto samples = frame.metadata().samples;
    for (uint32_t point = 0; point < samples;) {
        unsigned used = 0;
        const auto count = reader.run(std::min<uint32_t>(samples - point, sizeof chunk / 2),
            [&](int16_t first, int16_t second) {
                chunk[used++] = uint8_t(first);
                chunk[used++] = uint8_t(second);
            });
        if (!count || !write(CaptureHeaderBytes + 2 * point, chunk, used)) return false;
        point += count;
    }
    return true;
}
}
