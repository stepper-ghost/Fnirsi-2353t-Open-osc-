#include "openosc/fnirsi/measurement.hpp"

#include <cassert>
#include <fstream>

namespace openosc::fnirsi {
// The host exercises the portable record path and unavailable-FPGA state only.
uint32_t milliseconds() { return 0; }
void delay(uint32_t) { assert(false); }
void feedWatchdog() { assert(false); }
}

int main(int argc, char **argv) {
    using namespace openosc;
    using namespace openosc::fnirsi;

    assert(!acquisitionRate(0x0c).valid());
    assert(!acquisitionRate(0x15).valid());
    assert(acquisitionRate(DefaultTimebase).value() == 12490);
    for (uint8_t code = 0x0e; code <= 0x14; ++code)
        assert(acquisitionRate(code).value() < acquisitionRate(code - 1).value());
    assert(initializeAcquisition() == DataStatus::NoData);
    assert(serviceAcquisition(0) == DataStatus::NoData);
    assert(!acquisitionFrame().valid());
    assert(setAcquisitionTimebase(0) == DataStatus::Unsupported);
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
