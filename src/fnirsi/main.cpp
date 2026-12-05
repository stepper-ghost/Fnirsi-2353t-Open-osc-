#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/capture_record.hpp"
#include "openosc/fnirsi/coprocessor.hpp"
#include "openosc/fnirsi/generator.hpp"
#include "openosc/fnirsi/local_files.hpp"
#include "openosc/fnirsi/measurement.hpp"
#include "openosc/fnirsi/meter.hpp"
#include "openosc/fnirsi/scope_tools.hpp"
#include "openosc/fnirsi/ui.hpp"
#include "openosc/fnirsi/usb.hpp"
#include "openosc/acquisition/spectrum.hpp"
#include "openosc/data/decimal.hpp"
#include "openosc/decode/job.hpp"
#include "openosc/scpi/parser.hpp"
#include "openosc/update/crc32.hpp"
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
struct ScpiSession {
    scpi::Parser parser;
    int error = 0;
    char output[256];
    size_t outputAt = 0, outputEnd = 0;
    uint8_t input[radio::Stream];
    size_t inputAt = 0, inputEnd = 0;

    void reset() {
        parser.reset();
        error = 0;
        inputAt = inputEnd = outputAt = outputEnd = 0;
    }

    template<class... Args> void response(const char *format, Args... args) {
        const int size = std::snprintf(output, sizeof output, format, args...);
        outputAt = 0;
        outputEnd = size > 0 ? std::min<size_t>(size, sizeof output - 1) : 0;
    }

    void hex(const uint8_t *bytes, size_t count) {
        const char digits[] = "0123456789ABCDEF";
        for (size_t i = 0; i < count; ++i) {
            output[2 * i] = digits[bytes[i] >> 4];
            output[2 * i + 1] = digits[bytes[i] & 15];
        }
        output[2 * count] = '\n';
        outputAt = 0;
        outputEnd = 2 * count + 1;
    }
};
ScpiSession radioScpi, usbScpi;
DataStatus acquisition = DataStatus::NoData;
bool held = false, fft = false;
enum class Instrument { Scope, Meter, Generator };
Instrument instrument = Instrument::Scope;
MeterFunction meterFunction = MeterFunction::VoltageDc;
enum class Wave { Sine, Square, Triangle, Saw };
Wave waveformType = Wave::Sine;
constexpr unsigned WavePoints = 64;
constexpr uint32_t MaximumGeneratorFrequency = MaximumGeneratorSampleRate / WavePoints;
uint32_t generatorHz = 1000;
Rational actualGeneratorHz;
DataStatus generatorStatus = DataStatus::NoData;
uint8_t channel = 0, timebase = DefaultTimebase;
int16_t triggerLevel = 0;
bool triggerLevelKnown = false;
bool connected = false, wifi = false, ble = false;
const char *storage = "No saved captures";
char fileSaved[36];
uint32_t nextRecord = 0, lastRecord = UINT32_MAX;
bool autoSave = false;
uint32_t logSequence = UINT32_MAX, logged = 0;
char wireless[96] = "Radio off";
uint8_t session = 0, credit = 0;
bool sessionLost = false;
uint32_t radioAt = 0, radioStatusAt = 0;
unsigned radioFailures = 0;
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

bool saveFrame(const scope::FrameView &frame, uint32_t address) {
    if (instrument != Instrument::Scope || !frame.valid() || !frame.pairs()) {
        storage = "No paired record";
        return false;
    }
    const auto &m = frame.metadata();
    uint32_t capacity;
    uint8_t header[CaptureHeaderBytes]{};
    if (!memoryCapacity(capacity) || !capacity) { storage = "PSRAM unavailable"; return false; }
    const uint32_t length = sizeof header + 2 * m.samples;
    if (address > capacity || length > capacity - address) { storage = "PSRAM full"; return false; }
    storage = "PSRAM write failed";
    if (!memoryWrite(address, header, sizeof header)) return false;
    if (!writeCaptureSamples(frame, [&](uint32_t offset, const uint8_t *bytes, unsigned count) {
        return memoryWrite(address + offset, bytes, count);
    })) return false;
    captureHeader(m, header);
    if (!memoryWrite(address, header, sizeof header)) return false;
    lastRecord = address;
    if (address + length > nextRecord) nextRecord = address + length;
    storage = "Record saved to PSRAM";
    return true;
}

bool saveLocal() {
    localFiles::Entry file;
    if (instrument != Instrument::Scope) return false;
    const auto status = localFiles::save(acquisitionFrame(), file);
    switch (status) {
    case localFiles::Status::Ok:
        std::snprintf(fileSaved, sizeof fileSaved, "Flash: %s", file.name);
        storage = fileSaved;
        return true;
    case localFiles::Status::Full: storage = "Local storage full"; break;
    case localFiles::Status::Unavailable: storage = "Local storage unavailable"; break;
    case localFiles::Status::Invalid: storage = "No paired record"; break;
    default: storage = "Local save failed"; break;
    }
    return false;
}

bool applyTriggerLevel(int16_t value) {
    if (instrument != Instrument::Scope || setAcquisitionTriggerLevel(value) != DataStatus::Ok) return false;
    triggerLevel = value;
    triggerLevelKnown = true;
    resetRecord();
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
                                        MeterFunction::Diode, MeterFunction::Capacitance,
                                        MeterFunction::Continuity, MeterFunction::Temperature};
constexpr const char *MeterNames[] = {"Multimeter | DC voltage", "Multimeter | Resistance",
                                     "Multimeter | Diode", "Multimeter | Capacitance",
                                     "Multimeter | Continuity", "Multimeter | Internal temperature"};
constexpr unsigned MeterModeCount = sizeof MeterModes / sizeof *MeterModes;
static_assert(sizeof MeterNames / sizeof *MeterNames == MeterModeCount);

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

bool startWave(uint32_t frequency, Wave shape) {
    if (!frequency || frequency > MaximumGeneratorFrequency) return false;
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

void adjust(bool increase) {
    if (instrument == Instrument::Scope) changeTimebase(increase);
    if (instrument == Instrument::Meter) {
        const unsigned next = (meterModeIndex(meterFunction) + (increase ? 1 : MeterModeCount - 1)) % MeterModeCount;
        enterMeter(MeterModes[next]);
    }
    if (instrument == Instrument::Generator) {
        const uint32_t frequency = increase ? std::min(generatorHz + 100, MaximumGeneratorFrequency)
            : (generatorHz > 100 ? generatorHz - 100 : 1);
        if (frequency != generatorHz) startWave(frequency, waveformType);
    }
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
    case UiAction::SaveCapture:
        if (connected) saveFrame(acquisitionFrame(), nextRecord);
        else saveLocal();
        break;
    case UiAction::RefreshScope: renderNext = true; break;
    case UiAction::TriggerLevelUp: applyTriggerLevel(int16_t(std::min(126, triggerLevel + 1))); break;
    case UiAction::TriggerLevelDown: applyTriggerLevel(int16_t(std::max(-127, triggerLevel - 1))); break;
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

void waveform(ScpiSession &io, const char *argument) {
    uint32_t first;
    const auto frame = acquisitionFrame();
    if (!number(argument, first)) { io.error = -222; return; }
    if (instrument != Instrument::Scope || !frame.valid() || first >= frame.metadata().samples) { io.error = -230; return; }
    auto cursor = frame.cursor(scope::Channel(channel), first);
    size_t used = 0;
    cursor.run(24, [&](int16_t sample) {
        const auto wrote = std::snprintf(io.output + used, sizeof io.output - used, "%s%d", used ? "," : "", int(sample));
        if (wrote > 0) used += size_t(wrote);
    });
    io.output[used++] = '\n';
    io.outputAt = 0;
    io.outputEnd = used;
}

void readMemory(ScpiSession &io, const char *argument) {
    uint32_t address;
    if (!number(argument, address)) { io.error = -222; return; }
    uint8_t bytes[32];
    if (!memoryRead(address, bytes, sizeof bytes)) { io.error = -230; return; }
    io.hex(bytes, sizeof bytes);
}

void decoderPayload(ScpiSession &io, const char *argument) {
    char *end;
    const unsigned long eventIndex = std::strtoul(argument, &end, 10);
    uint32_t offset;
    if (end == argument || *end != ',' || !number(end + 1, offset)) { io.error = -222; return; }
    const auto *result = decode.results().published();
    if (!result || eventIndex >= result->count()) { io.error = -230; return; }
    const auto &event = result->event(unsigned(eventIndex));
    const unsigned bytes = event.count * decoding::protocols::elementBytes(event.format);
    if (event.payload == UINT16_MAX || offset >= bytes) { io.error = -230; return; }
    const auto *data = result->pool(event.payload) + offset;
    const unsigned count = std::min<unsigned>(bytes - offset, 64);
    io.hex(data, count);
}

void fileCatalog(ScpiSession &io, const char *argument) {
    uint32_t first = 0;
    if (*argument && !number(argument, first)) { io.error = -222; return; }
    localFiles::Entry file;
    const auto status = localFiles::entry(first, file);
    if (status == localFiles::Status::End) io.response("END\n");
    else if (status != localFiles::Status::Ok) io.error = -250;
    else io.response("%s,%lu\n", file.name, static_cast<unsigned long>(file.bytes));
}

void fileData(ScpiSession &io, const char *argument) {
    char name[13]{};
    const char *comma = std::strchr(argument, ',');
    uint32_t offset;
    if (!comma || comma - argument != 12 || !number(comma + 1, offset)) { io.error = -222; return; }
    std::memcpy(name, argument, sizeof name - 1);
    uint8_t bytes[64];
    size_t read;
    const auto status = localFiles::read(name, offset, bytes, sizeof bytes, read);
    if (status == localFiles::Status::End) io.response("END\n");
    else if (status != localFiles::Status::Ok) io.error = -250;
    else io.hex(bytes, read);
}

constexpr uintptr_t FactoryCalibrationAddress = 0x08006000;
constexpr size_t FactoryCalibrationBytes = 4096;

bool calibrate(const char *text) {
    double values[4];
    for (unsigned i = 0; i < 4; ++i) {
        while (*text == ' ' || *text == '\t') ++text;
        const bool negative = *text == '-';
        if (negative || *text == '+') ++text;
        double value = 0;
        unsigned digits = 0;
        while (*text >= '0' && *text <= '9') {
            if (++digits > 9) return false;
            value = value * 10 + (*text++ - '0');
        }
        if (*text == '.') {
            ++text;
            for (double place = .1; *text >= '0' && *text <= '9'; place *= .1) {
                if (++digits > 18) return false;
                value += (*text++ - '0') * place;
            }
        }
        while (*text == ' ' || *text == '\t') ++text;
        if (!digits || (i < 3 ? *text != ',' : *text != '\0')) return false;
        if (i < 3) ++text;
        values[i] = negative ? -value : value;
    }
    return setAcquisitionCalibration(scope::Channel(channel), {values[0], values[1]}, {values[2], values[3]})
        == DataStatus::Ok;
}

void measureVolts(ScpiSession &io) {
    const auto frame = acquisitionFrame();
    if (instrument != Instrument::Scope || !frame.valid()) { io.error = -230; return; }
    const auto stats = readScopeMeasurements(frame, scope::Channel(channel));
    const auto &scale = frame.metadata().channels[channel];
    double low, high;
    if (!stats.samples || !scale.volts(stats.minimum, low) || !scale.volts(stats.maximum, high)) {
        io.error = -230;
        return;
    }
    char first[28], second[28], difference[28];
    if (!Decimal::number(low, first, sizeof first) || !Decimal::number(high, second, sizeof second)
        || !Decimal::number(high - low, difference, sizeof difference)) { io.error = -230; return; }
    io.response("%s,%s,%s\n", first, second, difference);
}

void dispatch(ScpiSession &io, const scpi::Command &q) {
    const char *h = q.header;
    if (q.error) {
        io.error = q.error;
        if (q.query) io.response("ERROR,%d\n", io.error);
        return;
    }
    if (q.query && same(h, "*IDN")) io.response("OpenOSC,FNIRSI 2C53T,0,DEV\n");
    else if (q.query && same(h, "*OPC")) io.response("1\n");
    else if (!q.query && same(h, "*CLS")) io.error = 0;
    else if (q.query && (same(h, "SYST:ERR") || same(h, "SYSTEM:ERROR"))) {
        io.response("%d,%s\n", io.error, io.error ? "\"Command or data error\"" : "\"No error\"");
        io.error = 0;
    } else if (!q.query && same(h, "RUN")) setHeld(false);
    else if (!q.query && same(h, "STOP")) setHeld(true);
    else if (q.query && same(h, "ACQ:STATE")) io.response("%u\n", unsigned(acquisition));
    else if (q.query && same(h, "WAV:PRE")) {
        const auto frame = acquisitionFrame();
        if (instrument != Instrument::Scope || !frame.valid()) io.error = -230;
        else {
            const auto &m = frame.metadata();
            io.response("%lu,%lu,%lu,%u,ADC_CODES\n", static_cast<unsigned long>(m.samples),
                static_cast<unsigned long>(m.samplesPerSecond.numerator),
                static_cast<unsigned long>(m.samplesPerSecond.denominator), unsigned(m.timingVerified));
        }
    } else if (q.query && same(h, "WAV:DATA")) waveform(io, q.argument);
    else if (!q.query && same(h, "WAV:SOUR")) {
        if (same(q.argument, "CH1")) action(UiAction::SelectCh1);
        else if (same(q.argument, "CH2")) action(UiAction::SelectCh2);
        else io.error = -222;
    } else if (!q.query && same(h, "WAV:TIME")) {
        uint32_t code;
        if (!number(q.argument, code) || code > UINT8_MAX || !applyTimebase(uint8_t(code))) io.error = -222;
    } else if (!q.query && same(h, "TRIG:LEV")) {
        int16_t code;
        if (!signedCode(q.argument, code) || !applyTriggerLevel(code)) io.error = -222;
    } else if (q.query && same(h, "TRIG:LEV")) {
        if (!triggerLevelKnown) io.error = -230;
        else io.response("%d\n", int(triggerLevel));
    } else if (q.query && same(h, "MEAS:RAW")) {
        const auto frame = acquisitionFrame();
        if (instrument != Instrument::Scope || !frame.valid()) io.error = -230;
        else {
            const auto stats = readScopeMeasurements(frame, scope::Channel(channel));
            if (!stats.samples) io.error = -230;
            else io.response("%lu,%d,%d,%d,%ld,%ld\n", static_cast<unsigned long>(stats.samples),
                int(stats.minimum), int(stats.maximum), int(stats.peakToPeak()),
                std::lround(stats.mean * 1000), std::lround(stats.rms * 1000));
        }
    } else if (q.query && same(h, "MEAS:VOLT")) {
        measureVolts(io);
    } else if (!q.query && same(h, "CAL:USER")) {
        if (instrument != Instrument::Scope || !calibrate(q.argument)) io.error = -222;
        else resetRecord();
    } else if (!q.query && same(h, "CAL:USER:CLE")) {
        if (*q.argument || clearAcquisitionCalibration(scope::Channel(channel)) != DataStatus::Ok) io.error = -222;
        else resetRecord();
    } else if (q.query && same(h, "CAL:USER")) {
        io.response("%u\n", unsigned(acquisitionCalibration(scope::Channel(channel)).valid()));
    } else if (!q.query && same(h, "FFT:STATE") && (same(q.argument, "0") || same(q.argument, "1"))) {
        fft = same(q.argument, "1");
        renderNext = true;
    } else if (q.query && same(h, "FFT:PEAK")) {
        const auto frame = acquisitionFrame();
        if (instrument == Instrument::Scope && fft && frame.valid() && frame.metadata().timingVerified && spectrum.result.hasPeak) {
            const auto peak = spectrum.result.peakHz;
            io.response("%lu\n", static_cast<unsigned long>(peak + 0.5));
        } else io.error = -230;
    } else if (!q.query && same(h, "DEC:MODE")) {
        for (unsigned p = 0; p < unsigned(Protocol::Count); ++p) {
            if (same(q.argument, Protocols[p])) { setProtocol(Protocol(p)); return; }
        }
        io.error = -222;
    } else if (!q.query && same(h, "DEC:BAUD")) {
        uint32_t baud;
        auto settings = decode.settings();
        if (!number(q.argument, baud)) { io.error = -222; return; }
        settings.uart.baud = baud;
        if (!settings.valid()) { io.error = -222; return; }
        decode.configure(settings);
        renderNext = true;
    } else if (q.query && same(h, "DEC:STAT")) {
        const auto *result = decode.results().published();
        io.response("%u,%u\n", result ? unsigned(result->status) : 0, result ? result->count() : 0);
    } else if (q.query && same(h, "DEC:EVEN")) {
        uint32_t index;
        const auto *result = decode.results().published();
        if (!number(q.argument, index)) io.error = -222;
        else if (!result || index >= result->count()) io.error = -230;
        else {
            const auto &event = result->event(index);
            io.response("%lu,%lu,%u,%lu,%lu,%u,%u\n", static_cast<unsigned long>(event.first),
                static_cast<unsigned long>(event.last), unsigned(event.kind), static_cast<unsigned long>(event.field),
                static_cast<unsigned long>(event.aux), unsigned(event.flags), unsigned(event.count));
        }
    } else if (q.query && same(h, "DEC:DATA")) {
        decoderPayload(io, q.argument);
    } else if (!q.query && same(h, "MEM:SAVE")) {
        uint32_t address = nextRecord;
        if (*q.argument && !number(q.argument, address)) io.error = -222;
        else if (!saveFrame(acquisitionFrame(), address)) io.error = -230;
    } else if (q.query && same(h, "MEM:LAST")) {
        if (lastRecord == UINT32_MAX) io.error = -230;
        else io.response("%lu\n", static_cast<unsigned long>(lastRecord));
    } else if (q.query && same(h, "MEM:CAP")) {
        uint32_t bytes;
        if (memoryCapacity(bytes)) io.response("%lu\n", static_cast<unsigned long>(bytes));
        else io.error = -230;
    } else if (!q.query && same(h, "MEM:LOG")) {
        if (same(q.argument, "OFF") || same(q.argument, "0")) {
            autoSave = false;
            storage = "PSRAM recording stopped";
        } else if ((same(q.argument, "ON") || same(q.argument, "1")) && connected) {
            if (!autoSave) {
                const auto frame = acquisitionFrame();
                logSequence = frame.valid() ? frame.metadata().sequence : UINT32_MAX;
                logged = 0;
                autoSave = true;
            }
        } else io.error = -222;
    } else if (q.query && same(h, "MEM:LOG")) {
        io.response("%u,%lu\n", unsigned(autoSave), static_cast<unsigned long>(logged));
    } else if (q.query && same(h, "MEM:DATA")) readMemory(io, q.argument);
    else if (!q.query && same(h, "FILE:SAVE")) {
        if (*q.argument) io.error = -222;
        else if (!saveLocal()) io.error = -250;
    } else if (q.query && same(h, "FILE:CAT")) fileCatalog(io, q.argument);
    else if (q.query && same(h, "FILE:DATA")) fileData(io, q.argument);
    else if (!q.query && same(h, "FILE:DEL")) {
        if (localFiles::remove(q.argument) != localFiles::Status::Ok) io.error = -250;
    } else if (q.query && &io == &usbScpi && same(h, "CAL:FACT:CRC")) {
        const auto *page = reinterpret_cast<const void *>(FactoryCalibrationAddress);
        io.response("%08lX\n", static_cast<unsigned long>(Crc32::compute(page, FactoryCalibrationBytes)));
    } else if (q.query && &io == &usbScpi && same(h, "CAL:FACT:DATA")) {
        uint32_t offset;
        if (!number(q.argument, offset) || offset >= FactoryCalibrationBytes) io.error = -222;
        else io.hex(reinterpret_cast<const uint8_t *>(FactoryCalibrationAddress + offset),
                    std::min<size_t>(64, FactoryCalibrationBytes - offset));
    }
    else if (!q.query && same(h, "INST:SCOPE")) returnToScope();
    else if (!q.query && same(h, "DMM:FUNC")) {
        uint32_t function;
        if (!number(q.argument, function) || function > unsigned(MeterFunction::Temperature)
            || !enterMeter(MeterFunction(function))) io.error = -222;
    } else if (q.query && same(h, "DMM:READ")) {
        if (instrument == Instrument::Meter) io.response("%s\n", meterReading());
        else io.error = -230;
    } else if (!q.query && same(h, "GEN:OUTP")) {
        if (same(q.argument, "OFF")) {
            if (instrument == Instrument::Generator) returnToScope();
        } else if (!same(q.argument, "ON") || !startWave(generatorHz, waveformType)) io.error = -222;
    } else if (!q.query && same(h, "GEN:FREQ")) {
        uint32_t frequency;
        if (!number(q.argument, frequency) || !frequency || frequency > MaximumGeneratorFrequency)
            io.error = -222;
        else if (instrument == Instrument::Generator && !startWave(frequency, waveformType)) io.error = -222;
        else generatorHz = frequency;
    } else if (q.query && same(h, "GEN:FREQ")) {
        io.response("%lu\n", static_cast<unsigned long>(instrument == Instrument::Generator
            ? actualGeneratorHz.value() + 0.5 : generatorHz));
    } else if (!q.query && same(h, "GEN:FUNC")) {
        constexpr const char *names[] = {"SIN", "SQU", "TRI", "SAW"};
        for (unsigned i = 0; i < sizeof names / sizeof *names; ++i) {
            if (!same(q.argument, names[i])) continue;
            if (instrument == Instrument::Generator && !startWave(generatorHz, Wave(i))) io.error = -222;
            else waveformType = Wave(i);
            return;
        }
        io.error = -222;
    } else io.error = -113;

    // A query with unavailable data must still finish the host read.
    if (q.query && io.error && io.outputAt == io.outputEnd) io.response("ERROR,%d\n", io.error);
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
    frame.data[1] = radioScpi.inputAt == radioScpi.inputEnd ? sizeof radioScpi.input : 0;
    frame.data[2] = sessionLost;
    const size_t count = sessionLost ? 0 : std::min<size_t>({radioScpi.outputEnd - radioScpi.outputAt, credit, radio::Stream});
    std::memcpy(frame.data + 3, radioScpi.output + radioScpi.outputAt, count);
    frame.size = uint8_t(count + 3);
    if (!companionRequest(frame) || frame.size < 3 || frame.data[0] != uint8_t(radio::Result::Ok)) {
        sessionLost = true;
        if (++radioFailures >= 3) connected = false;
        return;
    }
    radioFailures = 0;
    radioScpi.outputAt += count;
    if (session != frame.data[1] || sessionLost) radioScpi.reset();
    sessionLost = false;
    session = frame.data[1];
    credit = frame.data[2];
    if (frame.size > 3 && radioScpi.inputAt == radioScpi.inputEnd) {
        radioScpi.inputAt = 0;
        radioScpi.inputEnd = frame.size - 3;
        std::memcpy(radioScpi.input, frame.data + 3, radioScpi.inputEnd);
    }
}

void pollUsb() {
    serviceUsb();
    static uint32_t generation = 0;
    const auto current = usbSessionGeneration();
    if (current != generation) {
        generation = current;
        usbScpi.reset();
    }
    if (!usbConnected()) return;
    const auto pending = usbScpi.outputEnd - usbScpi.outputAt;
    if (pending) usbScpi.outputAt += writeUsb(
        reinterpret_cast<const uint8_t *>(usbScpi.output + usbScpi.outputAt), pending);
    if (usbScpi.inputAt == usbScpi.inputEnd) {
        usbScpi.inputAt = 0;
        usbScpi.inputEnd = readUsb(usbScpi.input, sizeof usbScpi.input);
    }
}

void serviceScpi(ScpiSession &io) {
    while (io.inputAt < io.inputEnd && io.parser.feed(io.input[io.inputAt])) ++io.inputAt;
    if (io.outputAt == io.outputEnd) {
        scpi::Command request;
        if (io.parser.take(request)) dispatch(io, request);
    }
}

void serviceRecord(uint32_t now) {
    if (!held && mailbox.state() == scope::FrameMailbox::State::Idle) {
        const auto result = serviceAcquisition(now);
        if (result != DataStatus::Busy || !acquisitionFrame().valid()) acquisition = result;
    }
    const auto frame = acquisitionFrame();
    if (autoSave && frame.valid() && frame.metadata().sequence != logSequence) {
        logSequence = frame.metadata().sequence;
        if (saveFrame(frame, nextRecord)) {
            ++logged;
            storage = "Recording captures to PSRAM";
        } else {
            autoSave = false; // The failed transport may have received the last write.
        }
    }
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
        const unsigned sources = decode.settings().sources();
        bool scaleKnown = sources != 0 && frame.metadata().timingVerified;
        for (unsigned i = 0; i < 2; ++i)
            if ((sources & (1u << i)) && !frame.metadata().channels[i].calibrated) scaleKnown = false;
        decode.useRawThresholds(!scaleKnown);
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
    triggerLevel = acquisitionTriggerLevel();
    triggerLevelKnown = acquisition == openosc::DataStatus::Ok;
    initializeUsb();
    decode.useRawThresholds(true);
    for (;;) {
        const auto now = milliseconds();
        feedWatchdog();
        action(serviceUi(now));
        pollRadio(now);
        pollUsb();
        serviceScpi(usbScpi);
        serviceScpi(radioScpi);
        if (instrument == Instrument::Scope) serviceRecord(now);
        else if (instrument == Instrument::Meter) serviceMeter(now);
        else generatorStatus = serviceGenerator();
        UiStatus status{};
        status.acquisition = acquisition;
        status.held = instrument == Instrument::Scope && held;
        status.fft = fft;
        status.selectedChannel = channel;
        status.triggerLevel = triggerLevel;
        status.triggerLevelKnown = triggerLevelKnown;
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
