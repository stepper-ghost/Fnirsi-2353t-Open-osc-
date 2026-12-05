#pragma once

#include "openosc/acquisition/frame.hpp"

#include <cstddef>
#include <cstdint>

namespace openosc::fnirsi {
struct FactoryScopeTrim {
    uint16_t baseline = 0;
    uint16_t upper = 0;

    constexpr bool valid() const { return baseline < upper && upper <= 4095; }

    // Stock vertical-position scale. This interpolates DAC/PWM codes only.
    bool referenceAt(int position, uint16_t &code) const {
        if (!valid() || position < -100 || position > 100) return false;
        code = uint16_t(baseline + uint32_t(upper - baseline) * unsigned(position + 100) / 200);
        return true;
    }
};

struct FactoryScopeCalibration {
    static constexpr uintptr_t Address = 0x08006000;
    static constexpr size_t Bytes = 4096;
    static constexpr unsigned Banks = 3, Ranges = 10;

    static constexpr unsigned bank(uint8_t stockTimebase, uint8_t stockMode) {
        if (stockTimebase >= 5) return 0;
        return (stockTimebase == 4 || stockMode == 3) ? 1 : 2;
    }

    static FactoryScopeTrim trim(const uint8_t *page, size_t size, scope::Channel channel,
                                 unsigned bankIndex, unsigned range) {
        // Stock V1.2.0 saved-settings packing, OpenScope-2C53T issue #28.
        constexpr size_t Baseline = 0x038, Upper = 0x0b0, Sentinel = 0x126;
        const unsigned c = unsigned(channel);
        if (!page || size < Sentinel + 2 || c >= 2 || bankIndex >= Banks || range >= Ranges)
            return {};
        if (page[0] != 0x55 && page[0] != 0xaa) return {};
        const auto read16 = [&](size_t offset) { return uint16_t(page[offset] | uint16_t(page[offset + 1]) << 8); };
        const uint16_t lastUpperCh2 = read16(Sentinel);
        if (!lastUpperCh2 || lastUpperCh2 == UINT16_MAX) return {};
        const size_t slot = 4 * (bankIndex * Ranges + range) + 2 * c;
        const FactoryScopeTrim result{read16(Baseline + slot), read16(Upper + slot)};
        return result.valid() ? result : FactoryScopeTrim{};
    }
};
}
