#include "openosc/fnirsi/coprocessor.hpp"
#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/spi2.hpp"
#include "coprocessor/companion.hpp"
#include <cstring>

namespace openosc::fnirsi {
namespace {
namespace link = ::fnirsi::link;
#if defined(OPENOSC_FNIRSI_SPI_CS_PORT) || defined(OPENOSC_FNIRSI_SPI_CS_PIN) || \
    defined(OPENOSC_FNIRSI_SPI_READY_PORT) || defined(OPENOSC_FNIRSI_SPI_READY_PIN)
#if !defined(OPENOSC_FNIRSI_SPI_CS_PORT) || !defined(OPENOSC_FNIRSI_SPI_CS_PIN) || !defined(OPENOSC_FNIRSI_SPI_READY_PORT) || !defined(OPENOSC_FNIRSI_SPI_READY_PIN)
#error Specify both validated AT32 coprocessor pin port/index pairs
#endif
constexpr bool Wired = true;
constexpr unsigned CsPort = OPENOSC_FNIRSI_SPI_CS_PORT, CsPin = OPENOSC_FNIRSI_SPI_CS_PIN;
constexpr unsigned ReadyPort = OPENOSC_FNIRSI_SPI_READY_PORT, ReadyPin = OPENOSC_FNIRSI_SPI_READY_PIN;
#else
constexpr bool Wired = false;
constexpr unsigned CsPort = 0, CsPin = 0, ReadyPort = 1, ReadyPin = 0;
#endif
static_assert(CsPort < 5 && ReadyPort < 5 && CsPin < 16 && ReadyPin < 16);
static_assert(!Wired || (CsPort != ReadyPort || CsPin != ReadyPin));
static_assert(!Wired || (!(CsPort == 1 && CsPin >= 12) && !(ReadyPort == 1 && ReadyPin >= 12)));
constexpr bool reserved(unsigned port, unsigned pin) {
    // PC2: FPGA. PC3/PB9: buzzer. PB1: battery. PB8/PD6: LCD backlight/reset.
    return (port == 2 && (pin == 2 || pin == 3)) || (port == 1 && (pin == 1 || pin == 8 || pin == 9))
        || (port == 3 && pin == 6);
}
static_assert(!Wired || (!reserved(CsPort, CsPin) && !reserved(ReadyPort, ReadyPin)),
              "The coprocessor pins overlap a documented board function");
constexpr unsigned Apb2Enable = 0x40021018;
bool synchronized = false;
uint32_t sequence = 0;
uint8_t commandSequence = 0;
alignas(4) uint8_t packet[link::Packet];

volatile uint32_t &reg(unsigned address) { return *reinterpret_cast<volatile uint32_t *>(address); }
unsigned gpio(unsigned port) { return 0x40010800 + 0x400 * port; }
void pinMode(unsigned port, unsigned pin, unsigned mode) {
    auto &config = reg(gpio(port) + (pin >= 8 ? 4 : 0));
    const auto shift = (pin % 8) * 4;
    config = (config & ~(15u << shift)) | (mode << shift);
}
void pinWrite(unsigned port, unsigned pin, bool high) {
    reg(gpio(port) + (high ? 0x10 : 0x14)) = 1u << pin;
}
bool ready() { return reg(gpio(ReadyPort) + 8) & (1u << ReadyPin); }

template<class Test> bool until(Test &&test, uint32_t timeout) {
    const auto start = milliseconds();
    while (!test()) {
        if (milliseconds() - start >= timeout) return false;
    }
    return true;
}

bool slot(bool send, uint32_t readyTimeout = 20) {
    if (!until([] { return ready(); }, readyTimeout)) return false;
    spi2::clock(6); // APB1/128. The flash uses the same bus at a different speed.
    pinWrite(CsPort, CsPin, false);
    bool ok = true;
    for (size_t i = 0; i < link::Packet; ++i) {
        uint8_t received;
        if (!spi2::exchange(send ? packet[i] : 0, received)) { ok = false; break; }
        if (!send) packet[i] = received;
    }
    if (!spi2::finish()) ok = false;
    pinWrite(CsPort, CsPin, true);
    return until([] { return !ready(); }, 2) && ok;
}

bool transfer(uint8_t opcode, uint32_t address, uint16_t length,
              const uint8_t *data, size_t count, uint16_t &replyLength, uint32_t readyTimeout = 20) {
    if (!Wired) return false;
    if (!synchronized && !slot(false)) return false; // Discard any interrupted reply first.
    const link::Message request{opcode, 0, ++sequence, address, length};
    if (!link::encode(packet, request, data, count)) return false;
    link::Message reply;
    synchronized = slot(true) && slot(false, readyTimeout) && link::decode(packet, sizeof packet, reply)
        && reply.seq == request.seq && reply.op == (opcode | 0x80) && reply.address == address;
    if (!synchronized || reply.status != uint8_t(link::Status::Ok)) return false;
    replyLength = reply.length;
    return true;
}
}

bool initializeCompanion() {
    if (!Wired) return false;
    reg(Apb2Enable) |= (1u << (CsPort + 2)) | (1u << (ReadyPort + 2));
    pinWrite(CsPort, CsPin, true);
    pinMode(CsPort, CsPin, 3);
    pinWrite(ReadyPort, ReadyPin, false);
    pinMode(ReadyPort, ReadyPin, 8);
    spi2::initialize();
    synchronized = false;
    return true;
}
bool companionEnabled() { return Wired; }

bool companionRequest(companion::Frame &frame) {
    frame.sequence = ++commandSequence;
    uint8_t wire[companion::Wire::Bytes];
    const auto count = companion::Wire::encode(frame, wire);
    uint16_t replyLength;
    const uint32_t timeout = frame.command == companion::Command::Exchange ? 20 : 350;
    if (!count || !transfer(uint8_t(link::Op::Companion), 0, uint16_t(count), wire, count, replyLength, timeout)) return false;
    companion::Frame reply;
    if (!link::decode_companion(packet + link::Header, replyLength, reply)
        || reply.sequence != frame.sequence || reply.command != frame.command || !reply.size) return false;
    frame = reply;
    return true;
}

bool memoryCapacity(uint32_t &bytes) {
    bytes = 0;
    uint16_t length;
    if (!transfer(uint8_t(link::Op::Info), 0, 0, nullptr, 0, length) || length != 4) return false;
    bytes = link::get32(packet + link::Header);
    return true;
}

bool memoryWrite(uint32_t address, const uint8_t *bytes, size_t count) {
    uint16_t length;
    return bytes && count && count <= link::Payload
        && transfer(uint8_t(link::Op::Write), address, uint16_t(count), bytes, count, length) && !length;
}

bool memoryRead(uint32_t address, uint8_t *bytes, size_t count) {
    uint16_t length;
    if (!bytes || !count || count > link::Payload
        || !transfer(uint8_t(link::Op::Read), address, uint16_t(count), nullptr, 0, length) || length != count) return false;
    std::memcpy(bytes, packet + link::Header, count);
    return true;
}
}
