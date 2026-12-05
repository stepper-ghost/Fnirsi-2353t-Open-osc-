#include "openosc/fnirsi/usb.hpp"
#include "tusb.h"

#include <cassert>
#include <cstring>

namespace openosc::fnirsi {
void serviceUsbTmc();
}

namespace {
bool mounted = true;
bool queueReply = true;
unsigned armed = 0;
const uint8_t *transmitted = nullptr;
size_t transmittedSize = 0;
bool transmittedEnd = false, transmittedTerminator = false;

void openInterface() {
    armed = 0;
    mounted = queueReply = true;
    transmitted = nullptr;
    transmittedSize = 0;
    tud_usbtmc_open_cb(2);
    assert(armed == 1);
}

void startWrite(size_t count, bool eom) {
    usbtmc_msg_request_dev_dep_out header{};
    header.header.MsgID = USBTMC_MSGID_DEV_DEP_MSG_OUT;
    header.TransferSize = count;
    header.bmTransferAttributes.EOM = eom;
    assert(tud_usbtmc_msgBulkOut_start_cb(&header));
}

void requestRead(size_t count, bool terminator = false) {
    usbtmc_msg_request_dev_dep_in request{};
    request.header.MsgID = USBTMC_MSGID_DEV_DEP_MSG_IN;
    request.TransferSize = count;
    request.bmTransferAttributes.TermCharEnabled = terminator;
    request.TermChar = '\n';
    assert(tud_usbtmc_msgBulkIn_request_cb(&request));
}

void messageBoundaryAfterConsumerDrainsFinalPacket() {
    using openosc::fnirsi::readUsbTmc;
    openInterface();
    startWrite(66, true);
    uint8_t source[64]{};
    source[0] = 0x11;
    source[32] = 0x22;
    assert(tud_usbtmc_msg_data_cb(source, sizeof source, false));
    uint8_t sink[32]{};
    auto packet = readUsbTmc(sink, sizeof sink);
    assert(packet.size == 32 && !packet.endOfMessage && sink[0] == 0x11 && armed == 1);
    packet = readUsbTmc(sink, sizeof sink);
    assert(packet.size == 32 && !packet.endOfMessage && sink[0] == 0x22 && armed == 2);

    uint8_t end[] = {0x33, 0x44};
    assert(tud_usbtmc_msg_data_cb(end, sizeof end, true));
    packet = readUsbTmc(sink, 1);
    assert(packet.size == 1 && !packet.endOfMessage && sink[0] == 0x33 && armed == 2);
    packet = readUsbTmc(sink, 1);
    assert(packet.size == 1 && packet.endOfMessage && sink[0] == 0x44 && armed == 3);
    packet = readUsbTmc(sink, sizeof sink);
    assert(!packet.size && !packet.endOfMessage && armed == 3);
}

void transfersWithoutEomLeaveTheMessageOpen() {
    using openosc::fnirsi::readUsbTmc;
    openInterface();
    startWrite(1, false);
    uint8_t source = 'A', sink = 0;
    assert(tud_usbtmc_msg_data_cb(&source, 1, true));
    auto packet = readUsbTmc(&sink, 1);
    assert(packet.size == 1 && !packet.endOfMessage && sink == 'A');

    startWrite(1, true);
    source = 'B';
    assert(tud_usbtmc_msg_data_cb(&source, 1, true));
    packet = readUsbTmc(&sink, 1);
    assert(packet.size == 1 && packet.endOfMessage && sink == 'B');
}

void byteCountAndEomFollowTheHostsAllowance() {
    using openosc::fnirsi::writeUsbTmc;
    openInterface();
    uint8_t reply[] = {'A', 'B', 'C', 'D', '\n'};
    assert(writeUsbTmc(reply, sizeof reply) == 0);

    requestRead(3);
    queueReply = false;
    assert(writeUsbTmc(reply, sizeof reply) == 0);
    queueReply = true;
    assert(writeUsbTmc(reply, sizeof reply) == 3);
    assert(transmittedSize == 3 && !transmittedEnd && !transmittedTerminator);
    reply[0] = 'Z';
    assert(std::memcmp(transmitted, "ABC", 3) == 0); // USB owns the saved reply bytes.
    assert(writeUsbTmc(reply + 3, 2) == 0);
    assert(tud_usbtmc_msgBulkIn_complete_cb() && armed == 2);

    requestRead(512, true);
    assert(writeUsbTmc(reply + 3, 2) == 2);
    assert(transmittedSize == 2 && transmittedEnd && transmittedTerminator);
    assert(std::memcmp(transmitted, "D\n", 2) == 0);
}

void truncationAndAbortResetTheSession() {
    using namespace openosc::fnirsi;
    openInterface();
    uint32_t previous = usbTmcSessionGeneration();
    startWrite(2, true);
    uint8_t byte = 0;
    assert(!tud_usbtmc_msg_data_cb(&byte, 1, true));
    assert(usbTmcSessionGeneration() != previous);
    assert(!readUsbTmc(&byte, 1).endOfMessage);

    previous = usbTmcSessionGeneration();
    requestRead(3);
    uint8_t status = 0;
    assert(tud_usbtmc_initiate_abort_bulk_in_cb(&status) && status == USBTMC_STATUS_SUCCESS);
    assert(usbTmcSessionGeneration() != previous && writeUsbTmc(&byte, 1) == 0);
    usbtmc_check_abort_bulk_rsp_t abort{};
    abort.USBTMC_status = USBTMC_STATUS_SUCCESS;
    assert(tud_usbtmc_check_abort_bulk_in_cb(&abort));
    serviceUsbTmc();
    assert(armed == 2);

    previous = usbTmcSessionGeneration();
    mounted = false;
    serviceUsbTmc();
    assert(usbTmcSessionGeneration() != previous);
}
}

extern "C" bool tud_mounted() { return mounted; }
extern "C" bool tud_suspended() { return false; }

extern "C" bool tud_usbtmc_start_bus_read() {
    ++armed;
    return true;
}

extern "C" bool tud_usbtmc_transmit_dev_msg_data(const void *data, size_t count, bool eom, bool terminator) {
    if (!queueReply) return false;
    transmitted = static_cast<const uint8_t *>(data);
    transmittedSize = count;
    transmittedEnd = eom;
    transmittedTerminator = terminator;
    return true;
}

int main() {
    assert(tud_usbtmc_get_capabilities_cb()->bmDevCapabilities.canEndBulkInOnTermChar);
    messageBoundaryAfterConsumerDrainsFinalPacket();
    transfersWithoutEomLeaveTheMessageOpen();
    byteCountAndEomFollowTheHostsAllowance();
    truncationAndAbortResetTheSession();
}
