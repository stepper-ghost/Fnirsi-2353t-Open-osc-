#include "companion.hpp"
#include "radio_commands.hpp"
#include "sleep_timer.hpp"
#include "watchdog.hpp"
#include "bootloader_random.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include <cstdio>

#if !CONFIG_IDF_TARGET_ESP32S3 || !CONFIG_SPIRAM_MODE_OCT
#error The FNIRSI coprocessor targets ESP32-S3 with octal PSRAM
#endif

namespace {
namespace link = fnirsi::link;
namespace osc = openosc::companion;
constexpr char Tag[] = "fnirsi_spi";
constexpr auto Host = SPI2_HOST;
#if defined(OPENOSC_FNIRSI_XIAO_ESP32S3)
// Seeed XIAO ESP32-S3 base board, using only castellated edge pads.
constexpr char BoardName[] = "Seeed XIAO ESP32-S3";
constexpr auto ChipSelect = GPIO_NUM_4; // D3
constexpr auto Ready = GPIO_NUM_5;      // D4
constexpr auto Clock = GPIO_NUM_7;      // D8
constexpr auto Mosi = GPIO_NUM_9;       // D10
constexpr auto Miso = GPIO_NUM_8;       // D9
#else
constexpr char BoardName[] = "Waveshare ESP32-S3-Zero-N8R8";
constexpr auto ChipSelect = GPIO_NUM_10;
constexpr auto Ready = GPIO_NUM_9;
constexpr auto Clock = GPIO_NUM_12;
constexpr auto Mosi = GPIO_NUM_11;
constexpr auto Miso = GPIO_NUM_13;
#endif
// Room for one extra DMA word so overlong clocks cannot be reported as a valid slot.
constexpr size_t DmaBytes = link::Packet + 4;
static_assert(link::Packet % 4 == 0);
static_assert(configTICK_RATE_HZ == 1000, "READY low timing requires a 1 kHz tick");
DMA_ATTR uint8_t rx[DmaBytes]{}, tx[DmaBytes]{};

uint32_t milliseconds() { return esp_timer_get_time() / 1000; }

void spiReady(spi_slave_transaction_t *) { gpio_set_level(Ready, 1); }
void spiDone(spi_slave_transaction_t *) { gpio_set_level(Ready, 0); }

void initializeSpi() {
    ESP_LOGI(Tag, "%s, SPI GPIOs SCK=%d MOSI=%d MISO=%d CS=%d READY=%d",
             BoardName, int(Clock), int(Mosi), int(Miso), int(ChipSelect), int(Ready));
    ESP_ERROR_CHECK(gpio_set_level(Ready, 0));
    ESP_ERROR_CHECK(gpio_set_direction(Ready, GPIO_MODE_OUTPUT));
    spi_bus_config_t bus{};
    bus.mosi_io_num = Mosi;
    bus.miso_io_num = Miso;
    bus.sclk_io_num = Clock;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = DmaBytes;
    spi_slave_interface_config_t device{};
    device.spics_io_num = ChipSelect;
    device.mode = 0;
    device.queue_size = 1;
    device.post_setup_cb = spiReady;
    device.post_trans_cb = spiDone;
    ESP_ERROR_CHECK(spi_slave_initialize(Host, &bus, &device, SPI_DMA_CH_AUTO));
    ESP_ERROR_CHECK(gpio_set_pull_mode(ChipSelect, GPIO_PULLUP_ONLY));
}

class Radios {
public:
    bool initialize() {
        if (nvs_flash_init() != ESP_OK) return false;
        trustedHosts_.load();
        if (!network_.initialize()) return false;
        // The companion reports the per-module WPA2 password over SPI with Status.
        if (!std::strcmp(network_.apPassword(), osc::DefaultApPassword)) {
            uint16_t entropy[3];
            bootloader_random_enable();
            esp_fill_random(entropy, sizeof entropy);
            bootloader_random_disable();
            char secret[13];
            std::snprintf(secret, sizeof secret, "%04x%04x%04x",
                          unsigned(entropy[0]), unsigned(entropy[1]), unsigned(entropy[2]));
            if (!network_.setApPassword(secret, milliseconds())) return false;
        }
        ready_ = true;
        return true;
    }

    void poll(uint32_t now) {
        if (!linked_) return;
        network_.poll(now);
        bluetooth_.poll(now);
        if (network_.mode() == osc::Mode::Off && !bluetooth_.enabled()) return;
        idle_.poll(now, network_.idle(), network_.apHasClients() || bluetooth_.connected() || bridge_.session());
        if (idle_.due(now)) turnOff(now);
    }

    osc::Frame command(const osc::Frame &request, uint32_t now) {
        using osc::Command;
        using osc::Result;
        osc::Frame reply{request.sequence, request.command, 1, {uint8_t(Result::Ok)}};
        const auto result = [&](Result value) {
            reply.data[0] = uint8_t(value);
            return reply;
        };
        if (!ready_) return result(Result::Failed);
        if (request.command == Command::Hello) {
            if (request.size != 4 || std::memcmp(request.data, "OSC1", 4)) return result(Result::Invalid);
            bridge_.close();
            linked_ = true;
            idle_.stayAwake(now);
            status(reply, 0);
            return reply;
        }
        if (!linked_) return result(Result::Sleeping);
        if (request.command == Command::Sleep && !request.size) {
            turnOff(now);
            return result(Result::Sleeping);
        }
        if (request.command == Command::Status && request.size > 1) return result(Result::Invalid);
        const uint8_t flags = request.command == Command::Status && request.size == 1 ? request.data[0] : 0;
        if ((flags & osc::UserActivity) || (request.command != Command::Status && request.command != Command::Exchange))
            idle_.activity(now);
        if (idle_.pending()) return result(Result::Sleeping);
        if (request.command == Command::Status) status(reply, flags);
        else if (!osc::radioCommand(request, reply, now, network_, bluetooth_, bridge_, false))
            return result(Result::Failed);
        return reply;
    }

private:
    void turnOff(uint32_t now) {
        bluetooth_.enable(false, network_.name(), network_.passkey());
        network_.mode(osc::Mode::Off, now);
        bridge_.close();
        linked_ = false;
    }

    void status(osc::Frame &reply, uint8_t flags) {
        osc::SignalLevels levels{};
        if (flags & osc::IncludeSignalLevels) {
            levels = network_.signalLevels();
            levels.ble = bluetooth_.rssi();
        }
        osc::writeRadioStatus(reply, network_, bluetooth_, bridge_, flags, levels);
    }

    osc::Bridge bridge_;
    osc::ScpiTrustedHosts trustedHosts_;
    osc::Network network_{bridge_, trustedHosts_};
    osc::Bluetooth bluetooth_{bridge_};
    osc::SleepTimer idle_{0};
    bool ready_ = false, linked_ = false;
};

class Slave {
public:
    void run() {
        if (!radios_.initialize()) ESP_LOGE(Tag, "Wireless initialization failed");
        constexpr auto caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
        const auto bytes = heap_caps_get_largest_free_block(caps);
        if (bytes) store_ = static_cast<uint8_t *>(heap_caps_calloc(1, bytes, caps));
        if (store_) capacity_ = bytes;
        ESP_LOGI(Tag, "Measurement store capacity: %lu bytes (volatile PSRAM)", (unsigned long)capacity_);
        initializeSpi();
        spi_slave_transaction_t slot{};
        slot.length = DmaBytes * 8;
        slot.rx_buffer = rx;
        slot.tx_buffer = tx;
        ESP_ERROR_CHECK(spi_slave_queue_trans(Host, &slot, 0));
        for (;;) {
            osc::Watchdog::feed();
            spi_slave_transaction_t *finished = nullptr;
            const auto outcome = spi_slave_get_trans_result(Host, &finished, pdMS_TO_TICKS(2));
            const uint32_t now = milliseconds();
            if (outcome != ESP_ERR_TIMEOUT) {
                ESP_ERROR_CHECK(outcome);
                complete(finished->trans_len, now);
                // READY has been lowered by the ISR. Hold it low for at least one full tick.
                vTaskDelay(pdMS_TO_TICKS(2));
                slot.trans_len = 0;
                ESP_ERROR_CHECK(spi_slave_queue_trans(Host, &slot, 0));
            }
            radios_.poll(now);
        }
    }

private:
    void complete(size_t bits, uint32_t now) {
        std::memset(tx, 0, sizeof tx);
        if (response_) {
            // Any response-phase slot terminates that phase, even when clipped by the master.
            response_ = false;
            return;
        }
        const bool fullSlot = bits == link::Packet * 8;
        if (fullSlot && link::idle(rx, link::Packet)) return;
        response_ = true;
        link::Message request{};
        if (!fullSlot || !link::decode(rx, link::Packet, request) || request.status || (request.op & 0x80)) {
            link::Message invalid{};
            invalid.op = 0x80;
            invalid.status = uint8_t(link::Status::Invalid);
            link::encode(tx, invalid);
            return;
        }
        if (request.op == uint8_t(link::Op::Companion)) radio(request, now);
        else link::handle_memory(rx, request, tx, store_, capacity_);
    }

    void radio(const link::Message &request, uint32_t now) {
        link::Message reply = request;
        reply.op |= 0x80;
        reply.length = 0;
        osc::Frame frame{};
        if (request.address || !link::decode_companion(rx + link::Header, request.length, frame)) {
            reply.status = uint8_t(link::Status::Invalid);
            link::encode(tx, reply);
            return;
        }
        // Exchange consumes input and appends output. Replay the last exact request after a lost reply.
        if (request.seq == lastSequence_ && request.length == lastSize_ &&
            !std::memcmp(rx + link::Header, lastRequest_, lastSize_)) {
            std::memcpy(tx, lastReply_, sizeof lastReply_);
            return;
        }
        if (!link::encode_companion(tx, reply, radios_.command(frame, now))) return;
        lastSequence_ = request.seq;
        lastSize_ = request.length;
        std::memcpy(lastRequest_, rx + link::Header, lastSize_);
        std::memcpy(lastReply_, tx, sizeof lastReply_);
    }

    Radios radios_;
    uint8_t *store_ = nullptr;
    uint32_t capacity_ = 0, lastSequence_ = 0;
    size_t lastSize_ = 0;
    uint8_t lastRequest_[osc::Wire::Bytes]{}, lastReply_[link::Packet]{};
    bool response_ = false;
};
}

extern "C" void app_main() {
    osc::Watchdog watchdog;
    ESP_ERROR_CHECK(watchdog.registered() ? ESP_OK : ESP_FAIL);
    static Slave slave;
    slave.run();
}
