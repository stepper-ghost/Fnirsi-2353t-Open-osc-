#include "openosc/fnirsi/local_files.hpp"
#include "openosc/fnirsi/capture_record.hpp"
#include "ff.h"
#include "diskio.h"
#include <array>
#include <cassert>
#include <cstring>
#include <map>

namespace {
constexpr unsigned SectorBytes = 4096;
constexpr unsigned Sectors = 3584;
std::map<LBA_t, std::array<uint8_t, SectorBytes>> disk;

void word(uint8_t *bytes, unsigned offset, unsigned value) {
    bytes[offset] = uint8_t(value);
    bytes[offset + 1] = uint8_t(value >> 8);
}

void formatFixture() {
    auto &boot = disk[0];
    boot[0] = 0xeb;
    word(boot.data(), 11, SectorBytes);
    boot[13] = 1;
    word(boot.data(), 14, 1);
    boot[16] = 2;
    word(boot.data(), 17, 512);
    word(boot.data(), 19, Sectors);
    boot[21] = 0xf8;
    word(boot.data(), 22, 2);
    std::memcpy(boot.data() + 54, "FAT12   ", 8);
    word(boot.data(), 510, 0xaa55);
    for (unsigned fat : {1u, 3u}) {
        disk[fat][0] = 0xf8;
        disk[fat][1] = 0xff;
        disk[fat][2] = 0xff;
    }
}
}

extern "C" DSTATUS disk_initialize(BYTE drive) { return drive ? STA_NOINIT : 0; }
extern "C" DSTATUS disk_status(BYTE drive) { return disk_initialize(drive); }
extern "C" DRESULT disk_read(BYTE drive, BYTE *data, LBA_t lba, UINT count) {
    assert(!drive && count && lba < Sectors && count <= Sectors - lba);
    while (count--) {
        std::memcpy(data, disk[lba++].data(), SectorBytes);
        data += SectorBytes;
    }
    return RES_OK;
}
extern "C" DRESULT disk_write(BYTE drive, const BYTE *data, LBA_t lba, UINT count) {
    assert(!drive && count && lba && lba < Sectors && count <= Sectors - lba);
    while (count--) {
        std::memcpy(disk[lba++].data(), data, SectorBytes);
        data += SectorBytes;
    }
    return RES_OK;
}
extern "C" DRESULT disk_ioctl(BYTE drive, BYTE command, void *data) {
    if (drive) return RES_PARERR;
    if (command == GET_SECTOR_COUNT) *static_cast<LBA_t *>(data) = Sectors;
    else if (command != CTRL_SYNC) return RES_PARERR;
    return RES_OK;
}

int main() {
    using namespace openosc;
    using namespace openosc::fnirsi;
    localFiles::Entry entry;
    assert(localFiles::entry(0, entry) == localFiles::Status::Unavailable);
    formatFixture();
    assert(localFiles::entry(0, entry) == localFiles::Status::End);
    scope::FrameMetadata metadata;
    metadata.layout = scope::Layout::Linear;
    metadata.correctParallelAdcGlitches = false;
    metadata.samples = metadata.ring = 3;
    metadata.samplesPerSecond = {12500, 1};
    const uint16_t points[] = {0x2211, 0x4433, 0x6655};
    const uint16_t *banks[4] = {points, nullptr, nullptr, nullptr};
    const scope::FrameView frame(metadata, banks, metadata.samples);
    assert(localFiles::save(frame, entry) == localFiles::Status::Ok);
    assert(std::strcmp(entry.name, "CAP00000.BIN") == 0);
    assert(entry.bytes == CaptureHeaderBytes + 6);
    assert(localFiles::save(frame, entry) == localFiles::Status::Ok);
    assert(std::strcmp(entry.name, "CAP00001.BIN") == 0);
    assert(localFiles::entry(1, entry) == localFiles::Status::Ok);
    assert(std::strcmp(entry.name, "CAP00001.BIN") == 0);
    uint8_t bytes[64];
    size_t read = 0;
    assert(localFiles::read("CAP00000.BIN", 0, bytes, sizeof bytes, read) == localFiles::Status::Ok);
    assert(read == CaptureHeaderBytes + 6);
    uint8_t header[CaptureHeaderBytes];
    std::memcpy(header, bytes, sizeof header);
    scope::FrameMetadata recalled;
    assert(readCaptureHeader(header, 1024, recalled));
    assert(recalled.valid());
    assert(recalled.samples == 3 && recalled.samplesPerSecond.numerator == 12500);
    assert(!recalled.channels[0].calibrated && !recalled.correctParallelAdcGlitches);
    assert(!readCaptureHeader(header, 2, recalled));
    header[20] = 2;
    assert(!readCaptureHeader(header, 1024, recalled));
    header[0] = 0;
    assert(!readCaptureHeader(header, 1024, recalled));
    const uint8_t expected[] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    assert(std::memcmp(bytes + CaptureHeaderBytes, expected, sizeof expected) == 0);
    assert(localFiles::read("CAP00000.BIN", read, bytes, sizeof bytes, read) == localFiles::Status::End);
    assert(localFiles::remove("../STOCK.DAT") == localFiles::Status::Invalid);
    assert(localFiles::remove("CAP00000.BIN") == localFiles::Status::Ok);
    assert(localFiles::entry(0, entry) == localFiles::Status::Ok);
    assert(std::strcmp(entry.name, "CAP00001.BIN") == 0);
    assert(localFiles::entry(1, entry) == localFiles::Status::End);
}
