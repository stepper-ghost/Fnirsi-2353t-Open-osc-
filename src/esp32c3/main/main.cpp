#include "bluetooth.hpp"
#include "network.hpp"
#include "network_identity.hpp"
#include "portal.hpp"
#include "radio_commands.hpp"
#include "signal_snapshot.hpp"
#include "openosc/companion/protocol.hpp"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "ota/boot.hpp"
#include "ota/web_network.hpp"
#include "sleep_timer.hpp"
#include "watchdog.hpp"
#include "swd/pins.h"
#include "swd/swd_service.hpp"
#include <cstdio>
#include "freertos/task.h"

namespace openosc::companion {
namespace {
constexpr gpio_num_t Receive = gpio_num_t(COMPANION_SWCLK), Transmit = gpio_num_t(COMPANION_SWDIO);
constexpr gpio_num_t Recovery = gpio_num_t(COMPANION_RECOVERY);
constexpr uart_port_t Uart = UART_NUM_1;
// Keep the web admin reachable after a handoff while the STM32 reconnects.
constexpr uint32_t ReconnectGraceMs = 120000;
constexpr uint32_t DevelopmentAccessMs = 12000;
constexpr uint32_t WebSwdQuietMs = 1000;
uint32_t milliseconds() { return esp_timer_get_time() / 1000; }
[[noreturn]] void sleep() {
    gpio_reset_pin(Transmit);
    gpio_set_direction(Transmit, GPIO_MODE_INPUT);
    gpio_reset_pin(Receive);
    gpio_set_direction(Receive, GPIO_MODE_INPUT);
    gpio_set_pull_mode(Receive, GPIO_PULLDOWN_ONLY);
    for (unsigned i = 0; i < 25 && gpio_get_level(Receive); ++i) vTaskDelay(1);
    if (gpio_get_level(Receive)) {
        // Avoid repeatedly waking on a held-high SWCLK.
        ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(2000000));
    } else {
        ESP_ERROR_CHECK(esp_deep_sleep_enable_gpio_wakeup(1ull << Receive, ESP_GPIO_WAKEUP_GPIO_HIGH));
    }
    esp_deep_sleep_start();
}

bool recoveryRequested() {
    gpio_set_direction(Recovery, GPIO_MODE_INPUT);
    gpio_set_pull_mode(Recovery, GPIO_PULLUP_ONLY);
    // Physically pull GPIO5 low during an ESP reset to enable a standalone probe.
    vTaskDelay(10);
    return !gpio_get_level(Recovery);
}

// The Speeds[] the UART's clock divides to within 1% (read back from its divider): a bit each.
unsigned speedMask = 1;
// The RX FIFO (SOC_UART_FIFO_LEN, 128 bytes) is drained from this level: room for the interrupt's
// latency at the fastest speed (96 bytes, 264 us at 4 Mbaud).
constexpr int RxFullThreshold = 32;
void startUart() {
    uart_config_t config{};
    config.baud_rate = Baud;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_2;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(Uart, &config));
    ESP_ERROR_CHECK(uart_set_pin(Uart, UART_PIN_NO_CHANGE, Receive, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_set_line_inverse(Uart, UART_SIGNAL_RXD_INV));
    gpio_set_pull_mode(Receive, GPIO_PULLDOWN_ONLY);
    // Room for long frames (Stream) arriving while the loop serves the network.
    ESP_ERROR_CHECK(uart_driver_install(Uart, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_set_rx_timeout(Uart, 2));
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(Uart, RxFullThreshold));
    speedMask = 1;
    for (unsigned i = 1; i < SpeedCount; ++i) {
        uint32_t actual = 0;
        if (uart_set_baudrate(Uart, Speeds[i]) == ESP_OK && uart_get_baudrate(Uart, &actual) == ESP_OK &&
            actual >= Speeds[i] - Speeds[i] / 100 && actual <= Speeds[i] + Speeds[i] / 100) speedMask |= 1u << i;
    }
    ESP_ERROR_CHECK(uart_set_baudrate(Uart, Baud));
}

class Controller {
public:
    Controller() { trustedScpiHosts_.load(); }
    [[noreturn]] void standalone() {
        if (!network_.initialize()) sleep();
        const bool wifi = network_.mode(Mode::AccessPoint, milliseconds());
        const bool ble = bluetooth_.enable(true, network_.name(), network_.passkey());
        if (!wifi && !ble) sleep();
        std::printf("Wireless SWD recovery mode\nAP: %s  Wi-Fi password: %s\nBLE PIN: %06lu\n",
                    network_.name(), network_.apPassword(), (unsigned long)network_.passkey());
        std::fflush(stdout);
        probe();
        bluetooth_.shutdown();
        network_.shutdown();
        sleep();
    }
    [[noreturn]] void run(Mode resume, bool developmentBoot) {
        remote_.initialize();
        const auto boot = milliseconds();
        uint32_t reconnectAt = boot;
        uint32_t lastInputAt = boot;
        uint32_t bridgeActivity = bridge_.activity();
        SleepTimer sleepTimer(boot);
        bool initialized = resume != Mode::Off || developmentBoot;
        bool linked = false;
        if (initialized) {
            if (!network_.initialize()) sleep();
            network_.mode(resume == Mode::Off ? network_.startupMode() : resume, boot);
        }
        for (;;) {
            Watchdog::feed();
            uint8_t input[512];
            int count = uart_read_bytes(Uart, input, 1, 1);
            if (count == 1) {
                const int available = uart_read_bytes(Uart, input + 1, sizeof input - 1, 0);
                if (available > 0) count += available;
            }
            auto now = milliseconds();
            if (count > 0) lastInputAt = now;
            if (initialized) {
                if (network_.developmentAllowed() && now - developmentStatusAt_ >= DevelopmentAccessMs)
                    network_.clearDevelopmentAccess();
                const auto activity = bridge_.activity();
                if (activity != bridgeActivity) {
                    bridgeActivity = activity;
                    sleepTimer.activity(now);
                }
                if (network_.developmentEnabled()) sleepTimer.stayAwake(now);
                else sleepTimer.poll(now, network_.idle(), network_.apHasClients() || bluetooth_.connected() ||
                                     portal_.hasClients() || portal_.updating() || files_.active() || bridge_.session() ||
                                     (linked && network_.mode() == Mode::Station && remote_.enabled()));
                if (!sleepTimer.pending() && reply_.data[0] == uint8_t(Result::Sleeping)) haveReply_ = false;
            }
            // The agreed speed with no valid frame for a while: back to Baud, where the instrument
            // returns after a failed transfer.
            if (speed_ && now - lastFrame_ >= SpeedRevertMs) setSpeed(0, now);
            bool sleepConfirmed = false;
            for (int i = 0; i < count; ++i) {
                Frame frame;
                const auto kind = wire_.feed(input[i], frame, long_);
                if (kind == Receiver::Kind::None) continue;
                lastFrame_ = now;
                if (kind == Receiver::Kind::Long) {
                    if (linked) stream(sleepTimer);
                    continue;
                }
                if (frame.command == Command::FetchReply) {
                    if (frame.size) continue;
                    if (!haveReply_ || frame.sequence != reply_.sequence) { // Not held: the request never came.
                        if (linked) sendReply({frame.sequence, Command::FetchReply, 1, {uint8_t(Result::Invalid)}});
                        continue;
                    }
                    sendReply(reply_);
                    repeatedFetch(frame.sequence, now);
                    if (reply_.command == Command::Link && switchTo_ < SpeedCount) { // After its Ok has gone out.
                        uart_wait_tx_done(Uart, pdMS_TO_TICKS(10) + 1);
                        setSpeed(switchTo_, now);
                        switchTo_ = SpeedCount;
                    }
                    if (reply_.command == Command::ReleaseLink && reply_.data[0] == uint8_t(Result::Ok)) {
                        uart_wait_tx_done(Uart, pdMS_TO_TICKS(60) + 1);
                        gpio_reset_pin(Transmit);
                        network_.clearDevelopmentAccess();
                        bridge_.close();
                        linked = haveReply_ = false;
                        reconnectAt = now;
                        if (speed_) setSpeed(0, now); // The instrument comes back at Baud.
                    }
                    if (sleepTimer.pending() && reply_.data[0] == uint8_t(Result::Sleeping)) {
                        sleepConfirmed = true;
                        break;
                    }
                    continue;
                }
                if (frame.command == Command::Hello && (frame.size != 4 || std::memcmp(frame.data, "OSC1", 4))) continue;
                if (!linked) {
                    if ((!initialized || developmentBoot) && frame.command != Command::Hello) continue;
                    if ((!initialized && !network_.initialize()) ||
                        uart_set_pin(Uart, Transmit, Receive, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
                        sleep();
                    linked = initialized = true;
                    sleepTimer.activity(now);
                }
                if (frame.command == Command::EnterSwd) {
                    if (!sleepTimer.pending() && !portal_.updating() && !frame.size && haveReply_ && reply_.command == Command::PrepareSwd &&
                        frame.sequence == uint8_t(reply_.sequence + 1u) && prepared_ && int32_t(now - prepared_) < 0) {
                        switchToProbe(false);
                        linked = false;
                        reconnectAt = now = milliseconds();
                        sleepTimer.activity(now);
                        break;
                    }
                    continue;
                }
                if (!haveReply_ || reply_.sequence != frame.sequence || reply_.command != frame.command) {
                    reply_ = {frame.sequence, frame.command, 1, {uint8_t(Result::Ok)}};
                    const bool user = frame.command == Command::Status ? (frame.size == 1 && (frame.data[0] & UserActivity))
                                                                      : frame.command != Command::Exchange;
                    if (frame.command == Command::Sleep && !frame.size && !network_.developmentEnabled()) sleepTimer.request(now);
                    else if (user) sleepTimer.activity(now);
                    if (sleepTimer.pending()) reply_.data[0] = uint8_t(Result::Sleeping);
                    else handle(frame, now);
                    haveReply_ = true;
                }
            }
            if (!initialized) {
                if (uint32_t(now - boot) >= 2500) break;
                continue;
            }
            if (!linked && now - reconnectAt >= ReconnectGraceMs && !network_.developmentEnabled() && !portal_.updating()) break;
            // Give the instrument time to fetch the sleep status. A continuous capture can defer
            // replies indefinitely, so the ESP still sleeps when the grace period expires.
            if (sleepConfirmed || sleepTimer.due(now)) break;
            const auto swdReady = [&] {
                // A connected instrument may hold SWCLK as a UART output while waiting for a trigger.
                return network_.developmentEnabled() && !linked && now - reconnectAt >= WebSwdQuietMs &&
                       now - lastInputAt >= WebSwdQuietMs && !portal_.updating() && !files_.active();
            };
            PortalRequest change;
            if (network_.receive(change)) {
                if (change.action == PortalRequest::Action::StartSwd) {
                    if (swdReady()) {
                        portal_.swdResult(switchToProbe(true));
                        reconnectAt = now = milliseconds();
                    }
                } else apply(change, now);
                sleepTimer.activity(now);
            }
            network_.poll(now);
            const auto ip = network_.ipv4();
            remote_.poll(linked && remote_.enabled() && network_.mode() == Mode::Station &&
                         ip && !portal_.updating() && Network::utc());
            sampleSignal(now);
            portal_.poll(ip != 0, swdReady());
            bluetooth_.poll(now);
        }
        remote_.poll(false);
        uart_wait_tx_done(Uart, pdMS_TO_TICKS(60) + 1);
        portal_.stop(); bluetooth_.shutdown(); network_.shutdown();
        uart_driver_delete(Uart);
        sleep();
    }

private:
    bool switchToProbe(bool checkReadoutProtection) {
        uart_wait_tx_done(Uart, pdMS_TO_TICKS(10) + 1);
        uart_driver_delete(Uart);
        gpio_reset_pin(Transmit);
        gpio_reset_pin(Receive);
        network_.clearDevelopmentAccess();
        vTaskDelay(pdMS_TO_TICKS(25) + 1); // Let the STM32 finish handing off its pins.
        const bool started = probe(checkReadoutProtection);
        startUart();
        wire_.reset();
        speed_ = fetches_ = 0;
        switchTo_ = SpeedCount;
        haveReply_ = false;
        prepared_ = 0;
        return started;
    }

    bool probe(bool checkReadoutProtection = false) {
        {
            SwdService service(bridge_, milliseconds());
            if (checkReadoutProtection && !service.readoutUnprotected()) return false;
            const uint32_t timeout = (network_.idle() ? network_.idle() : 5u) * 60000u;
            remote_.poll(false);
            portal_.stop();
            bluetooth_.disconnect();
            network_.useDebugPort(true);
            bridge_.close();
            for (;;) {
                Watchdog::feed();
                const auto now = milliseconds();
                network_.poll(now);
                bluetooth_.poll(now);
                if (!service.poll(now, timeout)) break;
                vTaskDelay(1);
            }
        }
        bluetooth_.disconnect();
        network_.useDebugPort(false);
        bridge_.close();
        return true;
    }

    // About once a second, and at once when a link the reading belongs to comes or goes.
    SignalSnapshot::Reading sampleSignal(uint32_t now) {
        const auto mode = network_.mode();
        const bool ble = bluetooth_.enabled();
        const auto context = SignalSnapshot::context(mode, network_.ipv4(), network_.apHasClients(), ble, bluetooth_.connected());
        const bool sampleWifi = signal_.takeSample(now, context);
        auto reading = signal_.load();
        const auto rssi = bluetooth_.rssi();
        if (sampleWifi) reading = {network_.signalLevels(), mode, ble};
        else if (rssi == reading.levels.ble) return reading;
        reading.levels.ble = rssi;
        signal_.store(reading);
        return reading;
    }
    void status(uint8_t requestFlags) {
        uint8_t details = 0;
        if ((requestFlags & IncludeDevelopment) && network_.developmentAllowed()) {
            details |= DevelopmentAvailable;
            if (network_.developmentEnabled()) details |= DevelopmentEnabled;
        }
        const auto levels = requestFlags & IncludeSignalLevels ? sampleSignal(milliseconds()).levels : SignalLevels{};
        writeRadioStatus(reply_, network_, bluetooth_, bridge_, requestFlags, levels,
                         files_.active() ? Flag::FileRequest : 0, details);
    }
    // The instrument's output in a long frame: answered like any request (its reply cached by sequence).
    void stream(SleepTimer &sleepTimer) {
        if (haveReply_ && reply_.sequence == long_.sequence && reply_.command == long_.command) return;
        reply_ = {long_.sequence, long_.command, 1, {uint8_t(Result::Ok)}};
        if (sleepTimer.pending()) reply_.data[0] = uint8_t(Result::Sleeping);
        else if (long_.command == Command::Stream) bridge_.stream(long_, reply_);
        else reply_.data[0] = uint8_t(Result::Invalid);
        haveReply_ = true;
    }
    void sendReply(const Frame &frame) {
        uint8_t encoded[Wire::Bytes];
        const size_t size = Wire::encode(frame, encoded);
        // A FIFO interrupt can deliver the grant while the instrument is still turning its DMA
        // around from transmit to receive. Give its receive timer time to start at the faster rates.
        if (speed_) esp_rom_delay_us(50);
        uart_write_bytes(Uart, encoded, size);
    }
    // Baud when the agreed speed cannot be set.
    void setSpeed(unsigned index, uint32_t now) {
        if (uart_set_baudrate(Uart, Speeds[index]) != ESP_OK) index = 0;
        if (!index) uart_set_baudrate(Uart, Baud);
        speed_ = index;
        lastFrame_ = now;
        fetches_ = 0;
    }
    // The same reply asked for again and again at an agreed speed (not one backlog read at once):
    // it does not reach the instrument, which looks for it at Baud too.
    void repeatedFetch(uint8_t sequence, uint32_t now) {
        if (sequence != fetched_) { fetched_ = sequence; fetches_ = 0; fetchAt_ = now; return; }
        if (!speed_ || now - fetchAt_ < FetchSpacingMs) return;
        fetchAt_ = now;
        if (++fetches_ >= RepeatedFetches) {
            uart_wait_tx_done(Uart, pdMS_TO_TICKS(10) + 1);
            setSpeed(0, now);
        }
    }
    void apply(const PortalRequest &request, uint32_t now) {
        switch (request.action) {
        case PortalRequest::Action::Join: network_.join(request.ssid, request.password, now); break;
        case PortalRequest::Action::Mode: network_.mode(Mode(request.mode), now); break;
        case PortalRequest::Action::Services:
            if (request.ble != UINT8_MAX) bluetooth_.enable(request.ble, network_.name(), network_.passkey());
            if (request.tcp != UINT8_MAX) network_.setTcp(request.tcp);
            if (request.idle != UINT8_MAX) network_.setIdle(request.idle);
            break;
        case PortalRequest::Action::Time: Network::setUtc(request.epoch); break;
        case PortalRequest::Action::WifiPower: network_.setWifiPower(request.power); break;
        case PortalRequest::Action::ApPassword: network_.setApPassword(request.password, now); break;
        case PortalRequest::Action::Development: network_.setDevelopment(request.mode, now); break;
        case PortalRequest::Action::StartSwd: break; // Handled in the main loop with the GPIO link state.
        }
    }
    void handle(const Frame &r, uint32_t now) {
        bool ok = true;
        switch (r.command) {
        case Command::Hello:
            bridge_.close();
            network_.clearDevelopmentAccess();
            status(0);
            break;
        case Command::Status: {
            const uint8_t flags = r.size == 1 ? r.data[0] : 0;
            if (flags & IncludeDevelopment) {
                network_.confirmDevelopmentAccess(bool(flags & ReadoutUnprotected));
                developmentStatusAt_ = now;
            }
            status(flags);
            break;
        }
        case Command::DevelopmentMode:
            ok = !portal_.updating() && r.size == 1 && r.data[0] < 2 && network_.setDevelopment(r.data[0], now);
            break;
        case Command::Sleep:
            if (!r.size && network_.developmentEnabled()) {
                reply_.data[0] = uint8_t(Result::DevelopmentActive);
                return;
            }
            ok = false;
            break;
        case Command::ReleaseLink:
            ok = !r.size && network_.developmentEnabled();
            break;
        case Command::FileExchange: files_.exchange(r, reply_); break;
        case Command::Link: // The speed takes effect once this reply is fetched.
            ok = r.size == 2 && r.data[0] == LinkVersion && r.data[1] < SpeedCount && (speedMask & (1u << r.data[1]));
            if (ok) { reply_.data[1] = LinkVersion; reply_.data[2] = r.data[1]; reply_.size = 3; switchTo_ = r.data[1]; }
            break;
        case Command::PrepareSwd:
            ok = !portal_.updating() && r.size == 0 && (network_.ipv4() || bluetooth_.enabled());
            if (ok) prepared_ = now + 5000;
            break;
        default: ok = radioCommand(r, reply_, now, network_, bluetooth_, bridge_, portal_.updating()); break;
        }
        if (!ok) reply_.data[0] = uint8_t(Result::Failed);
    }
    Bridge bridge_;
    ScpiTrustedHosts trustedScpiHosts_;
    Network network_{bridge_, trustedScpiHosts_};
    RemoteScpi remote_{bridge_};
    FileMailbox files_;
    SignalSnapshot signal_;
    Portal portal_{network_, files_, remote_, signal_, trustedScpiHosts_};
    Bluetooth bluetooth_{bridge_};
    Receiver wire_;
    LongFrame long_{};
    Frame reply_{};
    unsigned speed_ = 0, switchTo_ = SpeedCount, fetches_ = 0; // Speeds[] indices (SpeedCount: none); repeated fetches.
    uint32_t lastFrame_ = 0, fetchAt_ = 0;
    uint8_t fetched_ = 0;
    bool haveReply_ = false;
    uint32_t prepared_ = 0, developmentStatusAt_ = 0;
};
}
}

extern "C" void app_main() {
    using namespace openosc::companion;
    Watchdog watchdog;
    if (!watchdog.registered() || nvs_flash_init() != ESP_OK || !ota::validApplication()) {
        ota::selectRecovery();
        esp_restart();
    }
    const auto wake = esp_sleep_get_wakeup_cause();
    const bool standalone = wake == ESP_SLEEP_WAKEUP_UNDEFINED && recoveryRequested();
    const auto resume = ota::loadWebNetwork();
    if (resume.mode != Mode::Off) ota::clearWebNetwork();
    // A timer wake on a held-high SWCLK leaves the radio off until a power-up or an instrument wake.
    const bool developmentBoot = (wake == ESP_SLEEP_WAKEUP_UNDEFINED || wake == ESP_SLEEP_WAKEUP_GPIO) && savedDevelopment();
    if (!standalone && !developmentBoot && resume.mode == Mode::Off && wake != ESP_SLEEP_WAKEUP_GPIO) sleep();
    static Controller controller;
    if (standalone) controller.standalone();
    startUart();
    controller.run(resume.mode, developmentBoot);
}
