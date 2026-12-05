#pragma once

#include "openosc/data/status.hpp"

#include <cstddef>

namespace openosc::fnirsi {
inline constexpr size_t MaximumGeneratorPoints = 1024;
inline constexpr unsigned GeneratorWavePoints = 64;
inline constexpr uint32_t MaximumGeneratorSampleRate = 250000;

// Outputs a repeating table of unsigned 12-bit DAC codes.
DataStatus startGenerator(const uint16_t *samples, size_t count, Rational sampleRate, Rational &actualSampleRate);
void stopGenerator();
DataStatus serviceGenerator();
}
