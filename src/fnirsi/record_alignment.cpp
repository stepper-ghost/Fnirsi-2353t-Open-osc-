#include "openosc/fnirsi/record_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace openosc::fnirsi {
namespace {
// Adapted from the GPL-3.0 OpenScope-2C53T trigger helpers at e5fdee06679d
// (firmware/src/dsp/trig_edge.c) and the EXP-53/55/56/58 records.
constexpr uint32_t Mask = AcquisitionSamples - 1;
constexpr int Midpoint = AcquisitionSamples / 2;
constexpr int SearchRadius = 24;
constexpr unsigned PredictionOrder = 8;

int point(const AcquisitionChannel &samples, uint32_t origin, int index) {
    return samples[(origin + uint32_t(index)) & Mask];
}

bool stepSeam(const AcquisitionChannel &samples, uint32_t &origin) {
    // Keep sample zero and its two steps out of the seam estimate, as in the
    // reference decoder whose captured fixtures contain a stale first value.
    const auto jump = [&](uint32_t index) { return std::abs(int(samples[index]) - samples[index - 1]); };
    uint32_t peak = 2;
    int peakJump = jump(peak);
    for (uint32_t i = 3; i < AcquisitionSamples; ++i) {
        const int difference = jump(i);
        if (difference > peakJump) {
            peak = i;
            peakJump = difference;
        }
    }

    int runnerUp = 0;
    for (uint32_t i = 2; i < AcquisitionSamples; ++i) {
        const uint32_t distance = (i - peak) & Mask;
        if (distance > 2 && distance < AcquisitionSamples - 2)
            runnerUp = std::max(runnerUp, jump(i));
    }
    if (peakJump < 6 || peakJump < 2 * runnerUp) return false;
    origin = peak;
    return true;
}

bool predictionWeights(const AcquisitionChannel &samples, float mean, float (&coefficients)[PredictionOrder + 1]) {
    float correlation[PredictionOrder + 1]{};
    for (unsigned lag = 0; lag <= PredictionOrder; ++lag) {
        for (uint32_t i = 1; i < AcquisitionSamples; ++i) {
            const uint32_t past = (i - lag) & Mask;
            if (past) correlation[lag] += (samples[i] - mean) * (samples[past] - mean);
        }
    }

    float power = correlation[0];
    if (!(power > 0)) return false;

    // Levinson-Durbin recursion for a small circular prediction filter.
    float previous[PredictionOrder + 1];
    coefficients[0] = 1;
    for (unsigned tap = 1; tap <= PredictionOrder; ++tap) {
        float residual = correlation[tap];
        for (unsigned j = 1; j < tap; ++j) residual += coefficients[j] * correlation[tap - j];
        const float reflection = -residual / power;
        for (unsigned j = 1; j < tap; ++j) previous[j] = coefficients[j];
        for (unsigned j = 1; j < tap; ++j) coefficients[j] = previous[j] + reflection * previous[tap - j];
        coefficients[tap] = reflection;
        power *= 1 - reflection * reflection;
        if (!(power > 0)) return false;
    }
    return true;
}

bool predictionSeam(const AcquisitionChannel &samples, uint32_t &origin) {
    uint32_t total = 0;
    for (uint32_t i = 1; i < AcquisitionSamples; ++i) total += samples[i];
    const float mean = float(total) / (AcquisitionSamples - 1);
    float coefficients[PredictionOrder + 1];
    if (!predictionWeights(samples, mean, coefficients)) return false;

    const auto error = [&](uint32_t index) {
        float residual = 0;
        for (unsigned tap = 0; tap <= PredictionOrder; ++tap)
            residual += coefficients[tap] * (samples[(index - tap) & Mask] - mean);
        return std::fabs(residual);
    };

    uint32_t peak = PredictionOrder + 1;
    float peakError = 0;
    for (uint32_t i = peak; i < AcquisitionSamples; ++i) {
        const float residual = error(i);
        if (residual > peakError) {
            peak = i;
            peakError = residual;
        }
    }
    if (peak <= 2 * PredictionOrder + 1 || peakError <= 0) return false;
    for (uint32_t i = PredictionOrder + 1; i < AcquisitionSamples; ++i) {
        const uint32_t distance = (i - peak) & Mask;
        if (distance > PredictionOrder && distance < AcquisitionSamples - PredictionOrder
            && peakError < 3 * error(i)) return false;
    }

    // The highest residual can follow the onset. Walk back to its first
    // substantial predecessor inside the prediction window.
    origin = peak;
    for (unsigned offset = 1; offset <= PredictionOrder; ++offset)
        if (error(peak - offset) >= 0.35f * peakError) origin = peak - offset;
    return true;
}

int candidateCrossing(const AcquisitionChannel &samples, uint32_t origin, int level) {
    const auto value = [&](int index) { return point(samples, origin, index); };
    int best = -1;
    int before = value(Midpoint - SearchRadius - 2) + value(Midpoint - SearchRadius - 1)
        + value(Midpoint - SearchRadius) + value(Midpoint - SearchRadius + 1);
    for (int i = Midpoint - SearchRadius; i <= Midpoint + SearchRadius; ++i) {
        const int after = before - value(i - 2) + value(i + 2);
        if ((before < level * 4) != (after < level * 4)
            && (best < 0 || std::abs(i - Midpoint) < std::abs(best - Midpoint))) best = i;
        before = after;
    }
    return best;
}

int polarity(const AcquisitionChannel &samples, uint32_t origin, int crossing) {
    for (int width = 4; width <= 64; width *= 2) {
        int delta = 0;
        for (int i = 0; i < width; ++i)
            delta += point(samples, origin, crossing + i) - point(samples, origin, crossing - 1 - i);
        if (delta >= 4 * width) return 1;
        if (delta <= -4 * width) return -1;
    }
    return 0;
}

CaptureAlignment alignCrossing(const AcquisitionChannel &samples, uint32_t origin, int level) {
    const int candidate = candidateCrossing(samples, origin, level);
    if (candidate < 0) return {};
    const int slope = polarity(samples, origin, candidate);
    if (!slope) return {};

    // Tag an actual crossing, not the filtered estimate, so OpenOSC's
    // trigger marker and interpolation use the physical ADC samples.
    int best = -1;
    for (int i = Midpoint - SearchRadius; i <= Midpoint + SearchRadius; ++i) {
        const int a = point(samples, origin, i - 1);
        const int b = point(samples, origin, i);
        const bool sameSlope = slope > 0 ? a < level && b >= level : a >= level && b < level;
        if (sameSlope && (best < 0 || std::abs(i - candidate) < std::abs(best - candidate))) best = i;
    }
    return best < 0 ? CaptureAlignment{} : CaptureAlignment{origin, uint32_t(best), slope > 0, true};
}
}

CaptureAlignment alignHandover(const AcquisitionChannel &first, const AcquisitionChannel &second, uint8_t level) {
    // Try the inexpensive value step first. A smooth fast signal can hide
    // the seam in the value steps yet reveal it in the prediction residual.
    for (auto seam : {stepSeam, predictionSeam}) {
        for (const auto *channel : {&first, &second}) {
            uint32_t origin = 0;
            if (seam(*channel, origin)) {
                const auto aligned = alignCrossing(first, origin, level);
                if (aligned.valid) return aligned;
            }
        }
    }
    return {};
}
}
