#pragma once

#include "openosc/acquisition/frame.hpp"

#include <algorithm>
#include <cmath>

namespace openosc::fnirsi {

struct ScopeMeasurements {
    uint32_t samples = 0;
    int16_t minimum = 0;
    int16_t maximum = 0;
    double mean = 0;
    double rms = 0;

    uint16_t peakToPeak() const { return uint16_t(maximum - minimum); }
};

struct ScopeVoltageMeasurements {
    bool valid = false;
    double minimum = 0;
    double maximum = 0;
    double mean = 0;
    double rms = 0;

    double peakToPeak() const { return maximum - minimum; }
};

// Raw readouts also work on FNIRSI records with no voltage calibration.
inline ScopeMeasurements readScopeMeasurements(const scope::FrameView &frame, scope::Channel channel) {
    if (!frame.valid() || unsigned(channel) > unsigned(scope::Channel::Ch2)) return {};

    int16_t minimum = INT16_MAX;
    int16_t maximum = INT16_MIN;
    int64_t sum = 0;
    uint64_t squares = 0;
    auto cursor = frame.cursor(channel);
    const uint32_t count = cursor.run(frame.metadata().samples, [&](int16_t code) {
        minimum = std::min(minimum, code);
        maximum = std::max(maximum, code);
        sum += code;
        squares += int32_t(code) * code;
    });
    if (!count) return {};
    return {count, minimum, maximum, double(sum) / count, std::sqrt(double(squares) / count)};
}

inline ScopeVoltageMeasurements scopeVoltages(const ScopeMeasurements &codes, const scope::ChannelMetadata &channel) {
    if (!codes.samples) return {};
    ScopeVoltageMeasurements result;
    if (!channel.volts(codes.minimum, result.minimum) || !channel.volts(codes.maximum, result.maximum))
        return {};
    const double scale = channel.voltsPerCode * channel.probeNumerator / channel.probeDenominator;
    result.mean = (codes.mean - channel.zeroCode) * scale;
    const double variance = std::max(0.0, codes.rms * codes.rms - codes.mean * codes.mean);
    result.rms = std::hypot(result.mean, std::sqrt(variance) * scale);
    result.valid = std::isfinite(result.mean) && std::isfinite(result.rms) && std::isfinite(result.peakToPeak());
    return result;
}

class ScopeViewport {
public:
    struct Window {
        uint32_t first = 0;
        uint32_t count = 0;

        bool contains(uint32_t index) const { return index >= first && index - first < count; }
    };

    static constexpr unsigned MaximumZoom = 4;

    void fit() { zoom_ = 0; first_ = 0; }
    unsigned magnification() const { return 1U << zoom_; }

    Window window(uint32_t samples) const {
        if (!samples) return {};
        const uint32_t count = std::max(uint32_t(1), samples >> zoom_);
        return {std::min(first_, samples - count), count};
    }

    void zoom(uint32_t samples, bool closer) {
        if (!samples || (closer ? zoom_ == MaximumZoom : zoom_ == 0)) return;
        const auto old = window(samples);
        zoom_ = closer ? zoom_ + 1 : zoom_ - 1;
        const auto count = window(samples).count;
        const auto center = old.first + old.count / 2;
        first_ = center > count / 2 ? std::min(center - count / 2, samples - count) : 0;
    }

    void pan(uint32_t samples, bool forward) {
        const auto visible = window(samples);
        const auto step = std::max(uint32_t(1), visible.count / 4);
        first_ = forward ? visible.first + std::min(step, samples - visible.count - visible.first)
                         : visible.first - std::min(step, visible.first);
    }

private:
    unsigned zoom_ = 0;
    uint32_t first_ = 0;
};

} // namespace openosc::fnirsi
