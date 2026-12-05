#include "openosc/fnirsi/measurement.hpp"

#include <cassert>

namespace openosc::fnirsi {
// The host exercises the portable record path and unavailable-FPGA state only.
uint32_t milliseconds() { return 0; }
void delay(uint32_t) { assert(false); }
void feedWatchdog() { assert(false); }
}

int main() {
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
