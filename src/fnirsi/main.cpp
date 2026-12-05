#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/coprocessor.hpp"
#include "openosc/fnirsi/generator.hpp"
#include "openosc/fnirsi/measurement.hpp"
#include "openosc/fnirsi/meter.hpp"
#include "openosc/fnirsi/ui.hpp"
#include "openosc/acquisition/spectrum.hpp"
#include "openosc/decode/job.hpp"
#include "openosc/scpi/parser.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace openosc::fnirsi {
namespace {
namespace radio = openosc::companion;
using decoding::Protocol;

scope::SpectrumStorage spectrum;
scope::FrameMailbox mailbox;
decoding::DecodeJob decode;
scpi::Parser parser;
DataStatus acquisition = DataStatus::NoData;
bool held = false, fft = false;
enum class Instrument { Scope, Meter, Generator };
Instrument instrument = Instrument::Scope;
MeterFunction meterFunction = MeterFunction::VoltageDc;
enum class Wave { Sine, Square, Triangle, Saw };
Wave waveformType = Wave::Sine;
constexpr unsigned WavePoints = 64;
uint32_t generatorHz = 1000;
Rational actualGeneratorHz;
DataStatus generatorStatus = DataStatus::NoData;
uint8_t channel = 0, timebase = DefaultTimebase;
bool connected = false, wifi = false, ble = false;
const char *storage = "PSRAM idle";
uint32_t nextRecord = 0, lastRecord = UINT32_MAX;
char wireless[96] = "Radio off";
uint8_t session = 0, credit = 0;
bool sessionLost = false;
uint32_t radioAt = 0, radioStatusAt = 0;
unsigned radioFailures = 0;
int scpiError = 0;
char output[256];
size_t outputAt = 0, outputEnd = 0;
uint8_t inputBytes[radio::Stream];
size_t inputAt = 0, inputEnd = 0;
bool renderNext = true;
uint32_t lastShown = 0;

constexpr const char *Protocols[] = {
    "OFF", "UART", "I2C", "SPI", "LIN", "CAN", "RS232", "RS485",
    "DMX512", "ONEWIRE", "MODBUS", "WS2812", "IR", "MDIO"
};
static_assert(sizeof Protocols / sizeof *Protocols == unsigned(Protocol::Count));

bool same(const char *a, const char *b) { return std::strcmp(a, b) == 0; }
bool number(const char *text, uint32_t &value) {
    if (*text < '0' || *text > '9') return false;
    char *end;
    const auto parsed = std::strtoull(text, &end, 10);
    if (*end || parsed > UINT32_MAX) return false;
    value = uint32_t(parsed);
    return true;
}

bool signedCode(const char *text, int16_t &code) {
    char *end;
    const long parsed = std::strtol(text, &end, 10);
    if (end == text || *end || parsed < -127 || parsed > 126) return false;
    code = int16_t(parsed);
    return true;
}

bool command(radio::Command op, const uint8_t *bytes, uint8_t count) {
    radio::Frame request;
    request.command = op;
    request.size = count;
    if (count) std::memcpy(request.data, bytes, count);
    return companionRequest(request) && request.data[0] == uint8_t(radio::Result::Ok);
}

void setProtocol(Protocol protocol) {
    auto options = decode.settings();
    options.protocol = protocol;
    options.enabled = protocol != Protocol::Off;
    options.channel = channel;
    decode.configure(options);
    renderNext = true;
}

void setHeld(bool value) { held = value; }

void resetRecord() {
    decode.invalidate();
    spectrum.result = {};
    clearUiRecord();
    renderNext = true;
}

bool applyTimebase(uint8_t code) {
    if (instrument != Instrument::Scope || setAcquisitionTimebase(code) != DataStatus::Ok) return false;
    timebase = code;
    resetRecord();
    return true;
}

void changeTimebase(bool faster) {
    for (int next = int(timebase) + (faster ? -1 : 1); next >= 0 && next <= UINT8_MAX; next += faster ? -1 : 1) {
        if (!acquisitionRate(uint8_t(next)).valid()) continue;
        applyTimebase(uint8_t(next));
        return;
    }
}

void put32(uint8_t *bytes, uint32_t word) {
    for (unsigned i = 0; i < 4; ++i) bytes[i] = uint8_t(word >> (8 * i));
}

bool saveFrame(const scope::FrameView &frame, uint32_t address) {
    if (instrument != Instrument::Scope || !frame.valid() || !frame.pairs()) {
        storage = "No paired record";
        return false;
    }
    const auto &m = frame.metadata();
    uint32_t capacity;
    uint8_t header[24]{};
    if (!memoryCapacity(capacity) || !capacity) { storage = "PSRAM unavailable"; return false; }
    const uint32_t length = sizeof header + 2 * m.samples;
    if (address > capacity || length > capacity - address) { storage = "PSRAM full"; return false; }
    storage = "PSRAM write failed";
    if (!memoryWrite(address, header, sizeof header)) return false;
    uint8_t bytes[1024];
    auto reader = frame.pairCursor();
    for (uint32_t i = 0; i < m.samples;) {
        unsigned used = 0;
        const auto count = reader.run(std::min<uint32_t>(m.samples - i, sizeof bytes / 2),
            [&](int16_t first, int16_t second) {
                bytes[used++] = uint8_t(first);
                bytes[used++] = uint8_t(second);
            });
        if (!count || !memoryWrite(address + sizeof header + 2 * i, bytes, used)) return false;
        i += count;
    }
    std::memcpy(header, "OSC1", 4);
    put32(header + 4, m.sequence);
    put32(header + 8, m.samples);
    put32(header + 12, m.samplesPerSecond.numerator);
    put32(header + 16, m.samplesPerSecond.denominator);
    put32(header + 20, m.timingVerified ? 1 : 0);
    if (!memoryWrite(address, header, sizeof header)) return false;
    lastRecord = address;
    if (address + length > nextRecord) nextRecord = address + length;
    storage = "Record saved to PSRAM";
    return true;
}

void returnToScope() {
    if (instrument == Instrument::Meter) stopMeter();
    if (instrument == Instrument::Generator) stopGenerator();
    instrument = Instrument::Scope;
    held = false;
    resetRecord();
    acquisition = resumeAcquisition();
}

constexpr MeterFunction MeterModes[] = {MeterFunction::VoltageDc, MeterFunction::Resistance,
                                        MeterFunction::Diode, MeterFunction::Capacitance};
constexpr const char *MeterNames[] = {"Multimeter | DC voltage", "Multimeter | Resistance",
                                     "Multimeter | Diode", "Multimeter | Capacitance"};
constexpr unsigned MeterModeCount = sizeof MeterModes / sizeof *MeterModes;

unsigned meterModeIndex(MeterFunction function) {
    unsigned index = 0;
    while (index < MeterModeCount && MeterModes[index] != function) ++index;
    return index;
}

bool enterMeter(MeterFunction function) {
    if (!meterFunctionSupported(function)) return false;
    if (instrument == Instrument::Generator) stopGenerator();
    if (instrument == Instrument::Meter) stopMeter();
    if (!startMeter(function)) { returnToScope(); return false; }
    meterFunction = function;
    instrument = Instrument::Meter;
    return true;
}

void adjust(bool increase) {
    if (instrument == Instrument::Scope) changeTimebase(increase);
    if (instrument == Instrument::Meter) {
        const unsigned next = (meterModeIndex(meterFunction) + (increase ? 1 : MeterModeCount - 1)) % MeterModeCount;
        enterMeter(MeterModes[next]);
    }
}

bool startWave(uint32_t frequency, Wave shape) {
    if (!frequency || frequency > MaximumGeneratorSampleRate / WavePoints) return false;
    uint16_t wave[WavePoints];
    for (unsigned i = 0; i < WavePoints; ++i) {
        const float phase = float(i) / WavePoints;
        float code = 0;
        switch (shape) {
        case Wave::Sine: code = std::sin(6.28318530718f * phase); break;
        case Wave::Square: code = i < WavePoints / 2 ? 1.f : -1.f; break;
        case Wave::Triangle: code = 1.f - 4.f * std::abs(phase - .5f); break;
        case Wave::Saw: code = 2.f * phase - 1.f; break;
        }
        wave[i] = uint16_t(2048.f + 256.f * code);
    }
    if (instrument == Instrument::Meter) stopMeter();
    Rational actualSamples;
    generatorStatus = startGenerator(wave, WavePoints, {frequency * WavePoints, 1}, actualSamples);
    if (generatorStatus != DataStatus::Ok) { returnToScope(); return false; }
    generatorHz = frequency;
    waveformType = shape;
    actualSamples.scaled(1, WavePoints, actualGeneratorHz);
    instrument = Instrument::Generator;
    return true;
}

void action(UiAction input) {
    switch (input) {
    case UiAction::ToggleHold: if (instrument == Instrument::Scope) setHeld(!held); break;
    case UiAction::TimebaseSlower: adjust(false); break;
    case UiAction::TimebaseFaster: adjust(true); break;
    case UiAction::SelectCh1: channel = 0; setProtocol(decode.settings().protocol); break;
    case UiAction::SelectCh2: channel = 1; setProtocol(decode.settings().protocol); break;
    case UiAction::ToggleFft: fft = !fft; renderNext = true; break;
    case UiAction::NextDecoder: setProtocol(Protocol((unsigned(decode.settings().protocol) + 1) % unsigned(Protocol::Count))); break;
    case UiAction::SaveCapture: saveFrame(acquisitionFrame(), nextRecord); break;
    case UiAction::ToggleWifi: {
        if (!connected) break;
        const uint8_t mode = uint8_t(wifi ? radio::Mode::Off : radio::Mode::AccessPoint);
        if (command(radio::Command::Mode, &mode, 1)) {
            wifi = !wifi;
            const uint8_t tcp = wifi;
            command(radio::Command::Tcp, &tcp, 1);
        }
        radioStatusAt = 0;
        break;
    }
    case UiAction::ToggleBle: {
        if (!connected) break;
        const uint8_t value = !ble;
        if (command(radio::Command::Bluetooth, &value, 1)) ble = value;
        radioStatusAt = 0;
        break;
    }
    case UiAction::ToggleMeter:
        if (instrument == Instrument::Meter) returnToScope();
        else enterMeter(meterFunction);
        break;
    case UiAction::ToggleGenerator:
        if (instrument == Instrument::Generator) returnToScope();
        else startWave(generatorHz, waveformType);
        break;
    case UiAction::PowerOff:
        if (instrument == Instrument::Generator) stopGenerator();
        if (instrument == Instrument::Meter) stopMeter();
        if (connected) command(radio::Command::Sleep, nullptr, 0);
        powerOff();
    case UiAction::None: break;
    }
}

template<class... Args> void response(const char *format, Args... args) {
    const int size = std::snprintf(output, sizeof output, format, args...);
    outputAt = 0;
    outputEnd = size > 0 ? std::min<size_t>(size, sizeof output - 1) : 0;
}

void waveform(const char *argument) {
    uint32_t first;
    const auto frame = acquisitionFrame();
    if (!number(argument, first)) { scpiError = -222; return; }
    if (instrument != Instrument::Scope || !frame.valid() || first >= frame.metadata().samples) { scpiError = -230; return; }
    auto cursor = frame.cursor(scope::Channel(channel), first);
    size_t used = 0;
    cursor.run(24, [&](int16_t sample) {
        const auto wrote = std::snprintf(output + used, sizeof output - used, "%s%d", used ? "," : "", int(sample));
        if (wrote > 0) used += size_t(wrote);
    });
    output[used++] = '\n';
    outputAt = 0;
    outputEnd = used;
}

void readMemory(const char *argument) {
    uint32_t address;
    if (!number(argument, address)) { scpiError = -222; return; }
    uint8_t bytes[32];
    if (!memoryRead(address, bytes, sizeof bytes)) { scpiError = -230; return; }
    const char digits[] = "0123456789ABCDEF";
    for (size_t i = 0; i < sizeof bytes; ++i) {
        output[2 * i] = digits[bytes[i] >> 4];
        output[2 * i + 1] = digits[bytes[i] & 15];
    }
    output[2 * sizeof bytes] = '\n';
    outputAt = 0;
    outputEnd = 2 * sizeof bytes + 1;
}

void decoderPayload(const char *argument) {
    char *end;
    const unsigned long eventIndex = std::strtoul(argument, &end, 10);
    uint32_t offset;
    if (end == argument || *end != ',' || !number(end + 1, offset)) { scpiError = -222; return; }
    const auto *result = decode.results().published();
    if (!result || eventIndex >= result->count()) { scpiError = -230; return; }
    const auto &event = result->event(unsigned(eventIndex));
    const unsigned bytes = event.count * decoding::protocols::elementBytes(event.format);
    if (event.payload == UINT16_MAX || offset >= bytes) { scpiError = -230; return; }
    const auto *data = result->pool(event.payload) + offset;
    const unsigned count = std::min<unsigned>(bytes - offset, 64);
    for (unsigned i = 0; i < count; ++i) std::snprintf(output + i * 2, 3, "%02X", unsigned(data[i]));
    outputAt = 0;
    outputEnd = count * 2 + 1;
    output[outputEnd - 1] = '\n';
}

void dispatch(const scpi::Command &q) {
    const char *h = q.header;
    if (q.error) {
        scpiError = q.error;
        if (q.query) response("ERROR,%d\n", scpiError);
        return;
    }
    if (q.query && same(h, "*IDN")) response("OpenOSC,FNIRSI 2C53T,0,DEV\n");
    else if (q.query && same(h, "*OPC")) response("1\n");
    else if (!q.query && same(h, "*CLS")) scpiError = 0;
    else if (q.query && (same(h, "SYST:ERR") || same(h, "SYSTEM:ERROR"))) {
        response("%d,%s\n", scpiError, scpiError ? "\"Command or data error\"" : "\"No error\"");
        scpiError = 0;
    } else if (!q.query && same(h, "RUN")) setHeld(false);
    else if (!q.query && same(h, "STOP")) setHeld(true);
    else if (q.query && same(h, "ACQ:STATE")) response("%u\n", unsigned(acquisition));
    else if (q.query && same(h, "WAV:PRE")) {
        const auto frame = acquisitionFrame();
        if (instrument != Instrument::Scope || !frame.valid()) scpiError = -230;
        else {
            const auto &m = frame.metadata();
            response("%lu,%lu,%lu,%u,ADC_CODES\n", static_cast<unsigned long>(m.samples),
                static_cast<unsigned long>(m.samplesPerSecond.numerator),
                static_cast<unsigned long>(m.samplesPerSecond.denominator), unsigned(m.timingVerified));
        }
    } else if (q.query && same(h, "WAV:DATA")) waveform(q.argument);
    else if (!q.query && same(h, "WAV:SOUR")) {
        if (same(q.argument, "CH1")) action(UiAction::SelectCh1);
        else if (same(q.argument, "CH2")) action(UiAction::SelectCh2);
        else scpiError = -222;
    } else if (!q.query && same(h, "WAV:TIME")) {
        uint32_t code;
        if (!number(q.argument, code) || code > UINT8_MAX || !applyTimebase(uint8_t(code))) scpiError = -222;
    } else if (!q.query && same(h, "TRIG:LEV")) {
        int16_t code;
        if (instrument != Instrument::Scope || !signedCode(q.argument, code)
            || setAcquisitionTriggerLevel(code) != DataStatus::Ok) scpiError = -222;
        else resetRecord();
    } else if (!q.query && same(h, "FFT:STATE") && (same(q.argument, "0") || same(q.argument, "1"))) {
        fft = same(q.argument, "1");
        renderNext = true;
    } else if (q.query && same(h, "FFT:PEAK")) {
        const auto frame = acquisitionFrame();
        if (instrument == Instrument::Scope && fft && frame.valid() && frame.metadata().timingVerified && spectrum.result.hasPeak) {
            const auto peak = spectrum.result.peakHz;
            response("%lu\n", static_cast<unsigned long>(peak + 0.5));
        } else scpiError = -230;
    } else if (!q.query && same(h, "DEC:MODE")) {
        for (unsigned p = 0; p < unsigned(Protocol::Count); ++p) {
            if (same(q.argument, Protocols[p])) { setProtocol(Protocol(p)); return; }
        }
        scpiError = -222;
    } else if (!q.query && same(h, "DEC:BAUD")) {
        uint32_t baud;
        auto settings = decode.settings();
        if (!number(q.argument, baud)) { scpiError = -222; return; }
        settings.uart.baud = baud;
        if (!settings.valid()) { scpiError = -222; return; }
        decode.configure(settings);
        renderNext = true;
    } else if (q.query && same(h, "DEC:STAT")) {
        const auto *result = decode.results().published();
        response("%u,%u\n", result ? unsigned(result->status) : 0, result ? result->count() : 0);
    } else if (q.query && same(h, "DEC:EVEN")) {
        uint32_t index;
        const auto *result = decode.results().published();
        if (!number(q.argument, index)) scpiError = -222;
        else if (!result || index >= result->count()) scpiError = -230;
        else {
            const auto &event = result->event(index);
            response("%lu,%lu,%u,%lu,%lu,%u,%u\n", static_cast<unsigned long>(event.first),
                static_cast<unsigned long>(event.last), unsigned(event.kind), static_cast<unsigned long>(event.field),
                static_cast<unsigned long>(event.aux), unsigned(event.flags), unsigned(event.count));
        }
    } else if (q.query && same(h, "DEC:DATA")) {
        decoderPayload(q.argument);
    } else if (!q.query && same(h, "MEM:SAVE")) {
        uint32_t address = nextRecord;
        if (*q.argument && !number(q.argument, address)) scpiError = -222;
        else if (!saveFrame(acquisitionFrame(), address)) scpiError = -230;
    } else if (q.query && same(h, "MEM:LAST")) {
        if (lastRecord == UINT32_MAX) scpiError = -230;
        else response("%lu\n", static_cast<unsigned long>(lastRecord));
    } else if (q.query && same(h, "MEM:CAP")) {
        uint32_t bytes;
        if (memoryCapacity(bytes)) response("%lu\n", static_cast<unsigned long>(bytes));
        else scpiError = -230;
    } else if (q.query && same(h, "MEM:DATA")) readMemory(q.argument);
    else if (!q.query && same(h, "INST:SCOPE")) returnToScope();
    else if (!q.query && same(h, "DMM:FUNC")) {
        uint32_t function;
        if (!number(q.argument, function) || function > unsigned(MeterFunction::Temperature)
            || !enterMeter(MeterFunction(function))) scpiError = -222;
    } else if (q.query && same(h, "DMM:READ")) {
        if (instrument == Instrument::Meter) response("%s\n", meterReading());
        else scpiError = -230;
    } else if (!q.query && same(h, "GEN:OUTP")) {
        if (same(q.argument, "OFF")) {
            if (instrument == Instrument::Generator) returnToScope();
        } else if (!same(q.argument, "ON") || !startWave(generatorHz, waveformType)) scpiError = -222;
    } else if (!q.query && same(h, "GEN:FREQ")) {
        uint32_t frequency;
        if (!number(q.argument, frequency) || !frequency || frequency > MaximumGeneratorSampleRate / WavePoints)
            scpiError = -222;
        else if (instrument == Instrument::Generator && !startWave(frequency, waveformType)) scpiError = -222;
        else generatorHz = frequency;
    } else if (q.query && same(h, "GEN:FREQ")) {
        response("%lu\n", static_cast<unsigned long>(instrument == Instrument::Generator
            ? actualGeneratorHz.value() + 0.5 : generatorHz));
    } else if (!q.query && same(h, "GEN:FUNC")) {
        constexpr const char *names[] = {"SIN", "SQU", "TRI", "SAW"};
        for (unsigned i = 0; i < sizeof names / sizeof *names; ++i) {
            if (!same(q.argument, names[i])) continue;
            if (instrument == Instrument::Generator && !startWave(generatorHz, Wave(i))) scpiError = -222;
            else waveformType = Wave(i);
            return;
        }
        scpiError = -222;
    } else scpiError = -113;

    // A query with unavailable data must still finish the host read.
    if (q.query && scpiError && outputAt == outputEnd) response("ERROR,%d\n", scpiError);
}

void readRadioStatus() {
    radio::Frame frame;
    frame.command = radio::Command::Status;
    frame.size = 1;
    frame.data[0] = radio::IncludeWifiSettings;
    if (!companionRequest(frame) || frame.size < radio::NetworkNameOffset
        || frame.data[0] != uint8_t(radio::Result::Ok)) return;
    const uint8_t mode = frame.data[1];
    wifi = mode != uint8_t(radio::Mode::Off);
    ble = frame.data[2] & radio::Flag::Ble;
    const unsigned long passkey = radio::get32(frame.data + 9);
    unsigned offset = radio::NetworkNameOffset;
    if (offset >= frame.size) return;
    ++offset; // TX power.
    unsigned passBytes = 0;
    const char *password = "";
    if (mode == uint8_t(radio::Mode::AccessPoint)) {
        if (offset >= frame.size) return;
        passBytes = frame.data[offset++];
        if (passBytes > radio::PasswordBytes || offset + passBytes > frame.size) return;
        password = reinterpret_cast<const char *>(frame.data + offset);
        offset += passBytes;
    }
    const auto *name = reinterpret_cast<const char *>(frame.data + offset);
    const int nameBytes = frame.size - offset;
    if (mode == uint8_t(radio::Mode::AccessPoint))
        std::snprintf(wireless, sizeof wireless, "%.*s / %.*s", nameBytes, name, int(passBytes), password);
    else if (wifi)
        std::snprintf(wireless, sizeof wireless, "Wi-Fi %.*s", nameBytes, name);
    else
        std::snprintf(wireless, sizeof wireless, "%s", ble ? "BLE" : "Radio off");
    if (ble) {
        const auto size = std::strlen(wireless);
        std::snprintf(wireless + size, sizeof wireless - size, " | PIN %06lu", passkey);
    }
}

void pollRadio(uint32_t now) {
    if (!companionEnabled() || int32_t(now - radioAt) < 0) return;
    radioAt = now + (session ? 25 : 250);
    if (!connected) {
        const uint8_t hello[] = {'O','S','C','1'};
        connected = command(radio::Command::Hello, hello, sizeof hello);
        if (connected) {
            radioFailures = 0;
            radioStatusAt = 0;
        }
        return;
    }
    if (int32_t(now - radioStatusAt) >= 0) {
        radioStatusAt = now + 2000;
        readRadioStatus();
    }
    radio::Frame frame;
    frame.command = radio::Command::Exchange;
    frame.data[0] = session;
    frame.data[1] = inputAt == inputEnd ? sizeof inputBytes : 0;
    frame.data[2] = sessionLost;
    const size_t count = sessionLost ? 0 : std::min<size_t>({outputEnd - outputAt, credit, radio::Stream});
    std::memcpy(frame.data + 3, output + outputAt, count);
    frame.size = uint8_t(count + 3);
    if (!companionRequest(frame) || frame.size < 3 || frame.data[0] != uint8_t(radio::Result::Ok)) {
        sessionLost = true;
        if (++radioFailures >= 3) connected = false;
        return;
    }
    radioFailures = 0;
    outputAt += count;
    if (session != frame.data[1] || sessionLost) {
        parser.reset();
        outputAt = outputEnd = 0;
        inputAt = inputEnd = 0;
        scpiError = 0;
    }
    sessionLost = false;
    session = frame.data[1];
    credit = frame.data[2];
    if (frame.size > 3 && inputAt == inputEnd) {
        inputAt = 0;
        inputEnd = frame.size - 3;
        std::memcpy(inputBytes, frame.data + 3, inputEnd);
    }
}

void serviceRecord(uint32_t now) {
    if (!held && mailbox.state() == scope::FrameMailbox::State::Idle) {
        const auto result = serviceAcquisition(now);
        if (result != DataStatus::Busy || !acquisitionFrame().valid()) acquisition = result;
    }
    const auto frame = acquisitionFrame();
    if (frame.valid() && (renderNext || frame.metadata().sequence != lastShown)) {
        renderNext = false;
        lastShown = frame.metadata().sequence;
        if (fft) {
            scope::SpectrumOptions settings;
            settings.channel = channel;
            scope::Spectrum::calculate(spectrum, frame, settings);
            if (!frame.metadata().timingVerified) spectrum.result.binHz = 0;
            showSpectrum(spectrum);
        } else showFrame(frame);
        if (decode.wants(frame.metadata()) && mailbox.begin()) {
            if (mailbox.publish(frame)) {
                scope::FrameLease lease;
                if (mailbox.acquire(lease)) decode.offer(lease);
            } else mailbox.cancel();
        }
    }
    decode.step({nullptr, 0, now});
    if (const auto *result = decode.results().published()) {
        char text[64];
        if (result->status == decoding::DecodeStatus::NoScale) std::snprintf(text, sizeof text, "Decoder needs voltage calibration");
        else if (result->status == decoding::DecodeStatus::Timing) std::snprintf(text, sizeof text, "Decoder timing unavailable");
        else if (result->status == decoding::DecodeStatus::Done && result->count()) {
            const auto &event = result->event(result->count() - 1);
            if (event.payload != UINT16_MAX && event.count)
                std::snprintf(text, sizeof text, "%u events | Last payload %02X", result->count(), unsigned(*result->pool(event.payload)));
            else std::snprintf(text, sizeof text, "%u events | Last field %lX", result->count(), static_cast<unsigned long>(event.field));
        } else std::snprintf(text, sizeof text, "Decoder state %u | %u events", unsigned(result->status), result->count());
        showDecode(text);
    } else showDecode("");
}
}
}

int main() {
    using namespace openosc::fnirsi;
    if (!initializeBoard()) for (;;) __asm__ volatile ("wfi");
    initializeDisplay();
    if (!initializeUi()) for (;;) feedWatchdog();
    initializeCompanion();
    acquisition = initializeAcquisition();
    decode.useRawThresholds(true);
    for (;;) {
        const auto now = milliseconds();
        feedWatchdog();
        action(serviceUi(now));
        pollRadio(now);
        while (inputAt < inputEnd && parser.feed(inputBytes[inputAt])) ++inputAt;
        if (outputAt == outputEnd) {
            openosc::scpi::Command request;
            if (parser.take(request)) dispatch(request);
        }
        if (instrument == Instrument::Scope) serviceRecord(now);
        else if (instrument == Instrument::Meter) serviceMeter(now);
        else generatorStatus = serviceGenerator();
        UiStatus status{};
        status.acquisition = acquisition;
        status.held = instrument == Instrument::Scope && held;
        status.fft = fft;
        status.decoder = decode.settings().enabled ? Protocols[unsigned(decode.settings().protocol)] : nullptr;
        status.storage = storage;
        status.wireless = !companionEnabled() ? "SPI pins unset" : !connected ? "ESP32 unavailable" : wireless;
        char generatorText[64];
        if (instrument == Instrument::Meter) {
            status.instrument = MeterNames[meterModeIndex(meterFunction)];
            status.reading = meterReading();
        } else if (instrument == Instrument::Generator) {
            status.instrument = "Signal generator";
            if (generatorStatus == openosc::DataStatus::Ok) {
                std::snprintf(generatorText, sizeof generatorText, "%lu Hz | 256 DAC codes peak",
                    static_cast<unsigned long>(actualGeneratorHz.value() + 0.5));
            } else {
                std::snprintf(generatorText, sizeof generatorText, "Output stopped");
            }
            status.reading = generatorText;
        }
        showUiStatus(status);
    }
}
