#pragma once

#include <cmath>

namespace openosc::fnirsi {

struct ScopeCalibrationPoint {
    double code = 0;
    double volts = 0;
};

struct ScopeCalibration {
    double voltsPerCode = 0;
    double zeroCode = 0;

    bool valid() const {
        return voltsPerCode > 0 && std::isfinite(voltsPerCode) && std::isfinite(zeroCode)
            && std::isfinite((-128 - zeroCode) * voltsPerCode) && std::isfinite((127 - zeroCode) * voltsPerCode);
    }

    // Both reference levels are measured by the operator at the same probe and hardware range.
    // Rail codes are unusable because the actual input may lie outside the converter's range.
    static ScopeCalibration fromPoints(ScopeCalibrationPoint first, ScopeCalibrationPoint second) {
        const auto validPoint = [](ScopeCalibrationPoint p) {
            return p.code > -128 && p.code < 127 && std::isfinite(p.volts);
        };
        if (!validPoint(first) || !validPoint(second) || std::abs(second.code - first.code) < 1)
            return {};
        const double gain = (second.volts - first.volts) / (second.code - first.code);
        if (!(gain > 0) || !std::isfinite(gain)) return {};

        const ScopeCalibration result{gain, first.code - first.volts / gain};
        return result.valid() ? result : ScopeCalibration{};
    }
};

} // namespace openosc::fnirsi
