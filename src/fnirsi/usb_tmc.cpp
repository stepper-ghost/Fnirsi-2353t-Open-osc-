#include "openosc/fnirsi/usb.hpp"
#include "tusb.h"

#include <algorithm>
#include <cstring>

namespace {
constexpr size_t BulkPacketBytes = 64;

constexpr auto Capabilities = [] {
    usbtmc_response_capabilities_t capabilities{};
    capabilities.USBTMC_status = USBTMC_STATUS_SUCCESS;
    capabilities.bcdUSBTMC = USBTMC_VERSION;
    capabilities.bmDevCapabilities.canEndBulkInOnTermChar = 1;
    return capabilities;
}();

struct ReceivedPacket {
    uint8_t bytes[BulkPacketBytes];
    size_t cursor = 0, size = 0;
    bool pending = false, endOfMessage = false;
} received;

struct ReadRequest {
    size_t allowance = 0;
    bool useTerminator = false;
    uint8_t terminator = 0;
} requested;

// The USB class keeps a pointer until tx completes, independent of the SCPI output buffer.
uint8_t transmit[256];
uint32_t generation = 0, remainingWrite = 0;
bool opened = false, arm = false, incomingEnd = false;

void resetTransfer() {
    ++generation;
    received.cursor = received.size = 0;
    received.pending = received.endOfMessage = false;
    requested = {};
    remainingWrite = 0;
    incomingEnd = false;
}

void armRead() {
    if (opened && arm && !received.pending && tud_usbtmc_start_bus_read()) arm = false;
}

bool forgetOnAbort(uint8_t *status) {
    resetTransfer();
    *status = USBTMC_STATUS_SUCCESS;
    // The TinyUSB state machine rearms after the abort handshake.
    return true;
}
}

namespace openosc::fnirsi {
void serviceUsbTmc() {
    if (opened && !tud_mounted()) {
        resetTransfer();
        opened = arm = false;
    }
    armRead();
}

uint32_t usbTmcSessionGeneration() { return generation; }

UsbTmcRead readUsbTmc(uint8_t *bytes, size_t count) {
    if (!received.pending || !bytes || !count) return {};
    const size_t copied = std::min(count, received.size - received.cursor);
    std::memcpy(bytes, received.bytes + received.cursor, copied);
    received.cursor += copied;
    if (received.cursor != received.size) return {copied, false};

    const bool eom = received.endOfMessage;
    received.pending = false;
    arm = true;
    armRead();
    return {copied, eom};
}

size_t writeUsbTmc(const uint8_t *bytes, size_t count, bool endOfMessage) {
    if (!opened || !tud_ready() || !requested.allowance || !bytes || !count) return 0;
    size_t accepted = std::min({count, sizeof transmit, requested.allowance});
    bool matched = false;
    if (requested.useTerminator) {
        const auto *match = static_cast<const uint8_t *>(std::memchr(bytes, requested.terminator, accepted));
        if (match) {
            accepted = size_t(match - bytes) + 1;
            matched = true;
        }
    }
    std::memcpy(transmit, bytes, accepted);
    if (!tud_usbtmc_transmit_dev_msg_data(transmit, accepted, endOfMessage && accepted == count, matched)) return 0;
    requested = {};
    return accepted;
}
}

extern "C" const usbtmc_response_capabilities_t *tud_usbtmc_get_capabilities_cb() {
    return &Capabilities;
}

extern "C" void tud_usbtmc_open_cb(uint8_t) {
    resetTransfer();
    opened = arm = true;
    armRead();
}

extern "C" bool tud_usbtmc_msgBulkOut_start_cb(const usbtmc_msg_request_dev_dep_out *header) {
    if (header->header.MsgID != USBTMC_MSGID_DEV_DEP_MSG_OUT || received.pending) return false;
    remainingWrite = header->TransferSize;
    incomingEnd = header->bmTransferAttributes.EOM;
    return true;
}

extern "C" bool tud_usbtmc_msg_data_cb(void *data, size_t size, bool transferComplete) {
    if (received.pending || size > sizeof received.bytes || size > remainingWrite
        || (transferComplete && size != remainingWrite)) {
        resetTransfer();
        return false;
    }
    remainingWrite -= uint32_t(size);
    std::memcpy(received.bytes, data, size);
    received.cursor = 0;
    received.size = size;
    received.pending = true;
    received.endOfMessage = transferComplete && incomingEnd;
    return true;
}

extern "C" bool tud_usbtmc_msgBulkIn_request_cb(const usbtmc_msg_request_dev_dep_in *request) {
    if (request->header.MsgID != USBTMC_MSGID_DEV_DEP_MSG_IN || requested.allowance) return false;
    requested = {request->TransferSize, bool(request->bmTransferAttributes.TermCharEnabled), request->TermChar};
    // Preserve a read request received before the application has prepared its reply.
    return true;
}

extern "C" bool tud_usbtmc_msgBulkIn_complete_cb() {
    arm = true;
    armRead();
    return true;
}

extern "C" void tud_usbtmc_bulkOut_clearFeature_cb() {
    resetTransfer();
    arm = true;
    armRead();
}

extern "C" void tud_usbtmc_bulkIn_clearFeature_cb() {
    resetTransfer();
    arm = true;
}

extern "C" bool tud_usbtmc_initiate_abort_bulk_in_cb(uint8_t *status) {
    return forgetOnAbort(status);
}

extern "C" bool tud_usbtmc_initiate_abort_bulk_out_cb(uint8_t *status) {
    return forgetOnAbort(status);
}

extern "C" bool tud_usbtmc_initiate_clear_cb(uint8_t *status) {
    return forgetOnAbort(status);
}

extern "C" bool tud_usbtmc_check_abort_bulk_in_cb(usbtmc_check_abort_bulk_rsp_t *reply) {
    if (reply->USBTMC_status == USBTMC_STATUS_SUCCESS) arm = true;
    return true;
}

extern "C" bool tud_usbtmc_check_abort_bulk_out_cb(usbtmc_check_abort_bulk_rsp_t *reply) {
    if (reply->USBTMC_status == USBTMC_STATUS_SUCCESS) arm = true;
    return true;
}

extern "C" bool tud_usbtmc_check_clear_cb(usbtmc_get_clear_status_rsp_t *reply) {
    reply->USBTMC_status = USBTMC_STATUS_SUCCESS;
    reply->bmClear.BulkInFifoBytes = 0;
    arm = true;
    return true;
}

extern "C" bool tud_usbtmc_notification_complete_cb() { return true; }

extern "C" bool tud_usbtmc_indicator_pulse_cb(const tusb_control_request_t *, uint8_t *status) {
    *status = USBTMC_STATUS_FAILED;
    return true;
}
