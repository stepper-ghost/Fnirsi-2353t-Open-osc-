#include "openosc/acquisition/spectrum.hpp"
#include <cassert>
#include <cmath>

int main() {
    using namespace openosc::scope;
    constexpr unsigned Points = 1024;
    static_assert(SpectrumStorage::Capacity == Points);
    uint16_t samples[Points];
    for (unsigned i = 0; i < Points; ++i) {
        const auto code = std::lround(60 * std::sin(i * (2 * 3.14159265358979323846 * 80 / Points)));
        samples[i] = uint8_t(code);
    }

    FrameMetadata metadata;
    metadata.layout = Layout::Linear;
    metadata.samples = metadata.ring = Points;
    metadata.samplesPerSecond = {16384, 1};
    metadata.correctParallelAdcGlitches = false;
    metadata.timingVerified = true;
    const uint16_t *banks[4] = {samples, nullptr, nullptr, nullptr};
    const FrameView frame(metadata, banks, Points);
    SpectrumStorage storage;
    SpectrumOptions options;
    assert(Spectrum::calculate(storage, frame, options));
    assert(storage.result.bins == 513);
    assert(storage.result.hasPeak && storage.result.peakBin == 80);
    assert(std::abs(storage.result.peakHz - 1280) < .5);
    assert(std::abs(storage.result.peakCodes - 60) < .5);
}
