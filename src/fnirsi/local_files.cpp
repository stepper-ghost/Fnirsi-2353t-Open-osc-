#include "openosc/fnirsi/local_files.hpp"
#include "openosc/fnirsi/capture_record.hpp"
#include "ff.h"
#include "diskio.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace openosc::fnirsi::localFiles {
namespace {
constexpr char Directory[] = "0:/OPENOSC";
constexpr unsigned FirstExtension = 8;
constexpr unsigned SlotCount = 100000;
FATFS filesystem;
bool mounted = false;
unsigned nextSlot = 0;

bool captureName(const char *name) {
    if (std::strlen(name) != 12 || std::memcmp(name, "CAP", 3)
        || std::memcmp(name + FirstExtension, ".BIN", 4)) return false;
    for (unsigned i = 3; i < FirstExtension; ++i)
        if (name[i] < '0' || name[i] > '9') return false;
    return true;
}

Status translate(FRESULT result) {
    switch (result) {
    case FR_OK: return Status::Ok;
    case FR_NO_FILE: case FR_NO_PATH: return Status::End;
    case FR_NOT_READY: case FR_NO_FILESYSTEM: case FR_WRITE_PROTECTED: return Status::Unavailable;
    case FR_DENIED: return Status::Full;
    case FR_INVALID_NAME: return Status::Invalid;
    default: return Status::IoError;
    }
}

Status mount() {
    if (mounted) return Status::Ok;
    if (disk_initialize(0)) return Status::Unavailable;
    uint8_t boot[FF_MAX_SS];
    if (disk_read(0, boot, 0, 1) != RES_OK) return Status::IoError;
    // The known stock user FAT12 superfloppy occupies the second 14 MiB.
    const auto word = [&](unsigned offset) { return unsigned(boot[offset]) | unsigned(boot[offset + 1]) << 8; };
    if (word(11) != FF_MAX_SS || word(19) != 3584 || word(510) != 0xaa55) return Status::Unavailable;
    const auto result = f_mount(&filesystem, "0:", 1);
    if (result != FR_OK) return translate(result);
    mounted = filesystem.fs_type == FS_FAT12 && filesystem.volbase == 0;
    if (!mounted) f_mount(nullptr, "0:", 0);
    return mounted ? Status::Ok : Status::Unavailable;
}

void makePath(char (&path)[24], const char *name) {
    std::snprintf(path, sizeof path, "%s/%s", Directory, name);
}

bool writeAll(FIL &file, const uint8_t *bytes, UINT count) {
    UINT stored = 0;
    return f_write(&file, bytes, count, &stored) == FR_OK && stored == count;
}
}

Status visit(bool (*visitor)(const Entry &, void *), void *context) {
    if (!visitor) return Status::Invalid;
    if (const auto status = mount(); status != Status::Ok) return status;
    DIR directory;
    auto result = f_opendir(&directory, Directory);
    if (result != FR_OK) return translate(result);
    FILINFO info{};
    for (;;) {
        result = f_readdir(&directory, &info);
        if (result != FR_OK || !info.fname[0]) break;
        if ((info.fattrib & AM_DIR) || !captureName(info.fname)) continue;
        Entry entry;
        std::memcpy(entry.name, info.fname, sizeof entry.name);
        entry.bytes = info.fsize;
        if (!visitor(entry, context)) break;
    }
    const auto closed = f_closedir(&directory);
    if (result != FR_OK || closed != FR_OK) return Status::IoError;
    return Status::Ok;
}

Status entry(unsigned index, Entry &out) {
    out = {};
    struct Selection { unsigned index; Entry &out; };
    Selection selection{index, out};
    const auto status = visit([](const Entry &file, void *context) {
        auto &selection = *static_cast<Selection *>(context);
        if (selection.index-- != 0) return true;
        selection.out = file;
        return false;
    }, &selection);
    if (status != Status::Ok) return status;
    return out.name[0] ? Status::Ok : Status::End;
}

Status read(const char *name, uint32_t offset, uint8_t *bytes, size_t capacity, size_t &count) {
    count = 0;
    if (!name || !bytes || !capacity || !captureName(name)) return Status::Invalid;
    if (const auto status = mount(); status != Status::Ok) return status;
    char path[24];
    makePath(path, name);
    FIL file;
    if (const auto result = f_open(&file, path, FA_READ); result != FR_OK) return translate(result);
    UINT got = 0;
    auto result = FR_OK;
    if (offset >= f_size(&file)) {
        return f_close(&file) == FR_OK ? Status::End : Status::IoError;
    }
    const auto length = UINT(std::min<size_t>(capacity, f_size(&file) - offset));
    result = f_lseek(&file, offset);
    if (result == FR_OK) result = f_read(&file, bytes, length, &got);
    if (f_close(&file) != FR_OK || result != FR_OK) return Status::IoError;
    count = got;
    return Status::Ok;
}

Status remove(const char *name) {
    if (!name || !captureName(name)) return Status::Invalid;
    if (const auto status = mount(); status != Status::Ok) return status;
    char path[24];
    makePath(path, name);
    FILINFO info;
    if (const auto result = f_stat(path, &info); result != FR_OK) return translate(result);
    if (info.fattrib & AM_DIR) return Status::Invalid;
    return translate(f_unlink(path));
}

Status save(const scope::FrameView &frame, Entry &out) {
    out = {};
    if (!frame.valid() || !frame.pairs()) return Status::Invalid;
    if (const auto status = mount(); status != Status::Ok) return status;
    const auto setup = f_mkdir(Directory);
    if (setup != FR_OK && setup != FR_EXIST) return translate(setup);

    char name[13], finalPath[24], tempPath[24];
    FIL file;
    bool opened = false;
    // Resume the search from the next free slot, including after an AT32 reset.
    for (; nextSlot < SlotCount; ++nextSlot) {
        std::snprintf(name, sizeof name, "CAP%05u.BIN", nextSlot);
        makePath(finalPath, name);
        FILINFO info;
        const auto final = f_stat(finalPath, &info);
        if (final == FR_OK) continue;
        if (final != FR_NO_FILE) return translate(final);
        std::memcpy(name + FirstExtension, ".TMP", 5);
        makePath(tempPath, name);
        const auto temp = f_open(&file, tempPath, FA_WRITE | FA_CREATE_NEW);
        if (temp == FR_EXIST) continue;
        if (temp != FR_OK) return translate(temp);
        opened = true;
        break;
    }
    if (!opened) return Status::Full;
    uint8_t header[CaptureHeaderBytes];
    captureHeader(frame.metadata(), header);
    const bool written = writeAll(file, header, sizeof header) &&
        writeCaptureSamples(frame, [&](uint32_t, const uint8_t *bytes, unsigned count) {
            return writeAll(file, bytes, count);
        });
    const auto closed = f_close(&file);
    if (closed != FR_OK) return translate(closed);
    if (!written) {
        f_unlink(tempPath);
        return Status::IoError;
    }
    const auto renamed = f_rename(tempPath, finalPath);
    if (renamed != FR_OK) return translate(renamed);
    std::memcpy(name + FirstExtension, ".BIN", 5);
    std::memcpy(out.name, name, sizeof out.name);
    out.bytes = CaptureHeaderBytes + 2 * frame.metadata().samples;
    ++nextSlot;
    return Status::Ok;
}
}
