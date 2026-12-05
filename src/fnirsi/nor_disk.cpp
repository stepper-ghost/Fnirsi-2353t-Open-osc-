#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/spi2.hpp"
#include "ff.h"
#include "diskio.h"
#include <algorithm>
#include <cstring>

namespace {
using namespace openosc::fnirsi;
constexpr uint32_t UserBase = 0x200000, FlashEnd = 0x1000000;
constexpr unsigned SectorBytes = 4096, PageBytes = 256;
constexpr uint32_t Sectors = (FlashEnd - UserBase) / SectorBytes;
bool initialized = false;

class Transaction {
public:
    Transaction() { spi2::clock(3); spi2::flashSelected(true); } // APB1/16 at 120 MHz
    ~Transaction() { if (selected_) end(); }
    bool byte(uint8_t tx, uint8_t &rx) { return spi2::exchange(tx, rx); }
    bool byte(uint8_t tx) { uint8_t unused; return byte(tx, unused); }
    bool address(uint8_t op, uint32_t at) {
        return byte(op) && byte(uint8_t(at >> 16)) && byte(uint8_t(at >> 8)) && byte(uint8_t(at));
    }
    bool end() {
        const auto idle = spi2::finish();
        spi2::flashSelected(false);
        selected_ = false;
        return idle;
    }
private:
    bool selected_ = true;
};

bool readNor(uint32_t address, uint8_t *bytes, unsigned count) {
    Transaction frame;
    if (!frame.address(0x03, address)) return false;
    for (unsigned i = 0; i < count; ++i)
        if (!frame.byte(0xff, bytes[i])) return false;
    return frame.end();
}

bool readStatus(uint8_t &status) {
    Transaction frame;
    return frame.byte(0x05) && frame.byte(0xff, status) && frame.end();
}

bool waitIdle(uint32_t timeout) {
    const auto start = milliseconds();
    do {
        uint8_t status;
        if (!readStatus(status)) return false;
        if (!(status & 1)) return true;
        feedWatchdog();
        delay(1);
    } while (milliseconds() - start < timeout);
    return false;
}

bool enableWrite() {
    {
        Transaction frame;
        if (!frame.byte(0x06) || !frame.end()) return false;
    }
    uint8_t status;
    return readStatus(status) && (status & 3) == 2;
}

bool erase(uint32_t address) {
    if (!enableWrite()) return false;
    Transaction frame;
    return frame.address(0x20, address) && frame.end() && waitIdle(1000);
}

bool program(uint32_t address, const uint8_t *bytes) {
    if (!enableWrite()) return false;
    Transaction frame;
    if (!frame.address(0x02, address)) return false;
    for (unsigned i = 0; i < PageBytes; ++i)
        if (!frame.byte(bytes[i])) return false;
    return frame.end() && waitIdle(20);
}

bool writeSector(uint32_t address, const uint8_t *bytes) {
    uint8_t part[PageBytes];
    bool unchanged = true, mustErase = false;
    for (unsigned offset = 0; offset < SectorBytes; offset += sizeof part) {
        if (!readNor(address + offset, part, sizeof part)) return false;
        for (unsigned i = 0; i < sizeof part; ++i) {
            unchanged &= part[i] == bytes[offset + i];
            mustErase |= (part[i] & bytes[offset + i]) != bytes[offset + i];
        }
    }
    if (unchanged) return true;
    if (mustErase && !erase(address)) return false;
    for (unsigned offset = 0; offset < SectorBytes; offset += sizeof part) {
        if (!readNor(address + offset, part, sizeof part)) return false;
        if (std::memcmp(part, bytes + offset, sizeof part) == 0) continue;
        if (!program(address + offset, bytes + offset)) return false;
        if (!readNor(address + offset, part, sizeof part)
            || std::memcmp(part, bytes + offset, sizeof part) != 0) return false;
        feedWatchdog();
    }
    return true;
}

bool addressOf(LBA_t lba, UINT count, uint32_t &address) {
    if (lba >= Sectors || !count || count > Sectors - lba) return false;
    address = UserBase + uint32_t(lba) * SectorBytes;
    return true;
}
}

extern "C" DSTATUS disk_initialize(BYTE drive) {
    if (drive != 0) return STA_NOINIT;
    if (initialized) return 0;
    spi2::initialize();
    if (!waitIdle(20)) return STA_NOINIT;
    Transaction frame;
    uint8_t manufacturer, device, density;
    initialized = frame.byte(0x9f) && frame.byte(0xff, manufacturer) &&
        frame.byte(0xff, device) && frame.byte(0xff, density) && frame.end() &&
        manufacturer == 0xef && device == 0x40 && density == 0x18;
    return initialized ? 0 : STA_NOINIT;
}

extern "C" DSTATUS disk_status(BYTE drive) { return drive == 0 && initialized ? 0 : STA_NOINIT; }

extern "C" DRESULT disk_read(BYTE drive, BYTE *bytes, LBA_t lba, UINT count) {
    uint32_t address;
    if (drive || !bytes || !addressOf(lba, count, address)) return RES_PARERR;
    if (!initialized) return RES_NOTRDY;
    for (unsigned i = 0; i < count; ++i) {
        if (!readNor(address + i * SectorBytes, bytes + i * SectorBytes, SectorBytes)) return RES_ERROR;
        feedWatchdog();
    }
    return RES_OK;
}

extern "C" DRESULT disk_write(BYTE drive, const BYTE *bytes, LBA_t lba, UINT count) {
    uint32_t address;
    // The volume boot sector and the complete factory assets volume are protected.
    if (drive || !bytes || !lba || !addressOf(lba, count, address)) return RES_PARERR;
    if (!initialized) return RES_NOTRDY;
    for (unsigned i = 0; i < count; ++i)
        if (!writeSector(address + i * SectorBytes, bytes + i * SectorBytes)) return RES_ERROR;
    return RES_OK;
}

extern "C" DRESULT disk_ioctl(BYTE drive, BYTE command, void *data) {
    if (drive) return RES_PARERR;
    if (!initialized) return RES_NOTRDY;
    if (command == CTRL_SYNC) return waitIdle(20) ? RES_OK : RES_ERROR;
    if (!data) return RES_PARERR;
    if (command == GET_SECTOR_COUNT) *static_cast<LBA_t *>(data) = Sectors;
    else if (command == GET_SECTOR_SIZE) *static_cast<WORD *>(data) = SectorBytes;
    else if (command == GET_BLOCK_SIZE) *static_cast<DWORD *>(data) = 1;
    else return RES_PARERR;
    return RES_OK;
}
