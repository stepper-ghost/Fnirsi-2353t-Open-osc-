#include "openosc/fnirsi/measurement.hpp"

#include <cassert>
#include <cstdio>
#include <fstream>

#ifdef OPENOSC_TEST_CAPTURE_FIXTURES
#include "fixtures/trig_edge_records.h"
#endif

namespace openosc::fnirsi {
// The host exercises the portable record path and unavailable-FPGA state only.
uint32_t milliseconds() { return 0; }
void delay(uint32_t) { assert(false); }
void feedWatchdog() { assert(false); }
}

int main(int argc, char **argv) {
    using namespace openosc;
    using namespace openosc::fnirsi;

    assert(!acquisitionRate(LastAcquisitionTimebase + 1).valid());
    assert(!acquisitionRate(UINT8_MAX).valid());
    for (uint8_t code = FirstAcquisitionTimebase; code <= 0x04; ++code)
        assert(acquisitionRate(code).value() == 125'000'000);
    assert(acquisitionRate(0x05).value() == 50'000'000);
    assert(acquisitionRate(0x06).value() == 25'000'000);
    assert(acquisitionRate(0x0a).value() == 1'250'000);
    assert(acquisitionRate(0x0b).value() == 500'000);
    assert(acquisitionRate(0x0c).value() == 250'000);
    assert(acquisitionRate(0x0d).value() == 125'000);
    assert(acquisitionRate(DefaultTimebase).value() == 12'500);
    assert(acquisitionRate(LastAcquisitionTimebase).value() == 500);
    for (uint8_t code = 0x05; code <= LastAcquisitionTimebase; ++code)
        assert(acquisitionRate(code).value() < acquisitionRate(code - 1).value());
    assert(initializeAcquisition() == DataStatus::NoData);
    assert(serviceAcquisition(0) == DataStatus::NoData);
    assert(!acquisitionFrame().valid());
    assert(setAcquisitionTimebase(FirstAcquisitionTimebase) == DataStatus::NoData);
    assert(setAcquisitionTimebase(LastAcquisitionTimebase + 1) == DataStatus::Unsupported);
    assert(setAcquisitionTriggerLevel(128) == DataStatus::InvalidArgument);
    assert(armAcquisition() == DataStatus::NoData && !acquisitionSingleComplete());

    auto settings = acquisitionSettings();
    assert(settings.valid());
    settings.range[0] = 4;
    settings.range[1] = 9;
    settings.coupling[1] = scope::Coupling::Ac;
    settings.triggerMode = scope::TriggerMode::Single;
    settings.triggerSlope = AcquisitionSlope::Falling;
    assert(settings.valid() && configureAcquisition(settings) == DataStatus::NoData);
    settings.range[0] = 3;
    assert(!settings.valid() && configureAcquisition(settings) == DataStatus::InvalidArgument);
    assert(acquisitionSettings().range[0] == 5 && acquisitionSettings().range[1] == 5);
    AcquisitionReference referenceSetting;
    assert(acquisitionReference(scope::Channel::Ch1, referenceSetting) && referenceSetting.code == 2048
        && !referenceSetting.overridden);
    assert(acquisitionReference(scope::Channel::Ch2, referenceSetting) && referenceSetting.code == 2544
        && !referenceSetting.overridden);
    assert(!acquisitionReference(scope::Channel(2), referenceSetting) && referenceSetting.code == 2544);
    assert(setAcquisitionReferenceCode(scope::Channel(2), 500) == DataStatus::InvalidArgument);
    assert(setAcquisitionReferenceCode(scope::Channel::Ch2, 4096) == DataStatus::InvalidArgument);
    assert(setAcquisitionReferenceCode(scope::Channel::Ch2, 4095) == DataStatus::NoData);
    assert(resetAcquisitionReference(scope::Channel::Ch2) == DataStatus::NoData);
    assert(acquisitionReference(scope::Channel::Ch2, referenceSetting) && referenceSetting.code == 2544
        && !referenceSetting.overridden);

    using Factory = FactoryScopeCalibration;
    assert(Factory::bank(5, 3) == 0 && Factory::bank(4, 0) == 1
        && Factory::bank(3, 3) == 1 && Factory::bank(3, 0) == 2);
    uint8_t page[Factory::Bytes]{};
    assert(!Factory::trim(page, sizeof page, scope::Channel::Ch1, 0, 5).valid());
    page[0] = 0x55;
    const auto write16 = [&](size_t offset, uint16_t value) {
        page[offset] = uint8_t(value);
        page[offset + 1] = uint8_t(value >> 8);
    };
    write16(0x038 + 4 * 5, 1605);
    write16(0x038 + 4 * 5 + 2, 1709);
    write16(0x0b0 + 4 * 5, 3195);
    write16(0x0b0 + 4 * 5 + 2, 3294);
    assert(!Factory::trim(page, sizeof page, scope::Channel::Ch1, 0, 5).valid());
    write16(0x126, 3289); // Stock uses CH2's final endpoint as the sentinel.
    assert(!Factory::trim(page, 0x126, scope::Channel::Ch1, 0, 5).valid());
    assert(!Factory::trim(page, sizeof page, scope::Channel::Ch1, 1, 5).valid());
    const auto firstTrim = Factory::trim(page, sizeof page, scope::Channel::Ch1, 0, 5);
    const auto secondTrim = Factory::trim(page, sizeof page, scope::Channel::Ch2, 0, 5);
    assert(firstTrim.valid() && secondTrim.valid());
    uint16_t reference = 0;
    assert(firstTrim.referenceAt(-100, reference) && reference == 1605);
    assert(secondTrim.referenceAt(0, reference) && reference == 2501);
    assert(secondTrim.referenceAt(100, reference) && reference == 3294);
    assert(!secondTrim.referenceAt(101, reference));
    write16(0x0b0 + 4 * 5 + 2, 4096);
    assert(!Factory::trim(page, sizeof page, scope::Channel::Ch2, 0, 5).valid());

    if (argc == 2) {
        std::ifstream input(argv[1], std::ios::binary);
        input.read(reinterpret_cast<char *>(page), sizeof page);
        assert(input.gcount() == sizeof page);
        const auto archived = Factory::trim(page, sizeof page, scope::Channel::Ch2, 2, 9);
        assert(archived.baseline == 1700 && archived.upper == 3289);
    }

    AcquisitionChannel first{};
    AcquisitionChannel second{};
    constexpr unsigned Rotation = 313;
    constexpr unsigned Middle = AcquisitionSamples / 2;
    constexpr unsigned Mask = AcquisitionSamples - 1;
    const auto sampleIndex = [=](unsigned i) { return (i + Rotation) & Mask; };
    for (unsigned i = 0; i < AcquisitionSamples; ++i) {
        first[sampleIndex(i)] = uint8_t(25 + i / 5);
        second[sampleIndex(i)] = uint8_t(230 - i / 5);
    }
    const auto rising = alignHandover(first, second, first[sampleIndex(Middle)]);
    assert(rising.valid && rising.rising && rising.origin == Rotation && rising.triggerIndex == 510);
    const auto falling = alignHandover(second, first, second[sampleIndex(Middle)]);
    assert(falling.valid && !falling.rising && falling.origin == Rotation && falling.triggerIndex == 515);
    assert(!alignHandover(first, second, 250).valid);
    assert(!alignHandover(AcquisitionChannel{}, second, 128).valid);

    // At 31.07 periods the adjacent value step at the seam is less than
    // twice the ordinary slope steps, so linear prediction must recover it.
    const auto sine = [&](double periods) {
        for (unsigned i = 0; i < AcquisitionSamples; ++i) {
            const double phase = (double(i) - Middle) * periods * 6.283185307179586 / AcquisitionSamples;
            first[sampleIndex(i)] = uint8_t(std::lround(128 + 80 * std::sin(phase)));
        }
    };
    sine(31.07);
    const auto fast = alignHandover(first, AcquisitionChannel{}, 128);
    assert(fast.valid && fast.rising && fast.origin >= Rotation && fast.origin <= Rotation + 2
        && (fast.origin + fast.triggerIndex) % AcquisitionSamples == sampleIndex(Middle));
    sine(16);
    assert(!alignHandover(first, AcquisitionChannel{}, 128).valid);

#ifdef OPENOSC_TEST_CAPTURE_FIXTURES
    unsigned matched = 0;
    for (const auto &fixture : EDGE_FIXTURES) {
        // The reference fixture stores the post-display-transform samples.
        // Undo its 28-code subtraction for the new raw record path.
        for (unsigned i = 0; i < AcquisitionSamples; ++i) first[i] = uint8_t(fixture.rec[i] + 28);
        const auto result = alignHandover(first, AcquisitionChannel{}, uint8_t(fixture.crossing + 28));
        if (result.valid) {
            assert((result.rising ? 1 : -1) == fixture.label);
            ++matched;
        }
        assert(!alignHandover(first, AcquisitionChannel{}, 255).valid);
    }
    assert(matched * 10 >= EDGE_FIXTURE_N * 8);
    std::printf("OpenScope EXP-55/56: %u/%zu records qualified with the reference polarity\n", matched, EDGE_FIXTURE_N);
#endif

    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.samples = metadata.ring = 3;
    metadata.samplesPerSecond = acquisitionRate(DefaultTimebase);
    const uint16_t points[] = {0, 0x3f7f, 0};
    const uint16_t *banks[4] = {points, nullptr, nullptr, nullptr};

    scope::FrameView zoyi(metadata, banks, 3);
    int16_t code = -1;
    assert(zoyi.signedCode(scope::Channel::Ch1, 1, code) && code == 0);

    metadata.correctParallelAdcGlitches = false;
    scope::FrameView fnirsi(metadata, banks, 3);
    assert(fnirsi.signedCode(scope::Channel::Ch1, 1, code) && code == 127);
    assert(fnirsi.signedCode(scope::Channel::Ch2, 1, code) && code == 63);
    int16_t other = -1;
    auto cursor = fnirsi.pairCursor(1);
    assert(cursor.next(code, other) && code == 127 && other == 63);
}
