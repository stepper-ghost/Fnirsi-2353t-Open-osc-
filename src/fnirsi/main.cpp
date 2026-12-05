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
#include "openosc/acquisition/timebases.hpp"
#include "openosc/data/decimal.hpp"
#include "openosc/decode/job.hpp"
#include "openosc/decode/export/csv_stream.hpp"
#include "openosc/generator/arbitrary.hpp"
#include "openosc/measurement/dmm/function.hpp"
#include "openosc/scpi/engine.hpp"
#include "openosc/storage/layout.hpp"
#include "openosc/update/crc32.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>

namespace openosc::fnirsi {
namespace {
namespace radio = openosc::companion;
using decoding::Protocol;

scope::SpectrumStorage spectrum;
scope::FrameMailbox mailbox;
decoding::DecodeJob decode;
struct ExtensionReply {
    bool calibrationRead = false;
    int error = 0;
    char output[256];
    size_t outputAt = 0, outputEnd = 0;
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
DataStatus acquisition = DataStatus::NoData;
bool held = false, fft = false;
enum class Instrument { Scope, Meter, Generator };
Instrument instrument = Instrument::Scope;
MeterFunction meterFunction = MeterFunction::VoltageDc;
using Wave = generator::Shape;
constexpr unsigned WavePoints = 64;
constexpr uint32_t MaximumGeneratorFrequency = MaximumGeneratorSampleRate / WavePoints;
generator::Settings generatorPreset = [] {
    generator::Settings settings;
    settings.level = generator::Level::Custom;
    settings.minimumCode = 1792;
    settings.maximumCode = 2304;
    settings.arbitrarySamplesPerSecond = 10000;
    return settings;
}();
generator::ArbitraryBanks::Table arbitraryStorage[2]{};
generator::ArbitraryBanks arbitrary(arbitraryStorage);
generator::ArbitraryBlock arbitraryBlock;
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
DataStatus meterState = DataStatus::NoData;
dmm::Result meterLive, meterHeld;
dmm::RelativeReading meterRelative;
dmm::Statistics meterStats;
bool meterHolding;
uint32_t meterSequence;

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

bool applyAcquisitionSettings(const AcquisitionSettings &settings) {
    if (instrument != Instrument::Scope || configureAcquisition(settings) != DataStatus::Ok) return false;
    timebase = settings.timebase;
    triggerLevel = settings.triggerLevel;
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
    meterState = DataStatus::NoData;
    meterLive = meterHeld = {};
    meterHolding = false;
    meterRelative.clear();
    meterStats.reset();
    meterSequence = meterReadingSequence();
    meterFunction = function;
    instrument = Instrument::Meter;
    return true;
}

void updateMeter(uint32_t now) {
    meterState = serviceMeter(now);
    if (meterReadingSequence() == meterSequence) return;
    meterSequence = meterReadingSequence();
    meterLive = {};
    meterLive.sequence = meterSequence;
    meterLive.timestampUs = uint64_t(meterReadingTimeMs()) * 1000;
    meterLive.primary.status = meterState;
    switch (meterFunction) {
    case MeterFunction::VoltageDc: meterLive.kind = dmm::Kind::Dc; break;
    case MeterFunction::Resistance: meterLive.kind = dmm::Kind::Resistance; break;
    case MeterFunction::Diode: meterLive.kind = dmm::Kind::Diode; break;
    case MeterFunction::Capacitance: meterLive.kind = dmm::Kind::Capacitance; break;
    case MeterFunction::Continuity: meterLive.kind = dmm::Kind::Continuity; break;
    default: break;
    }
    if (meterState != DataStatus::Ok) return;
    const auto text = meterReading();
    const auto *separator = std::strchr(text, ' ');
    if (!separator || size_t(separator - text) >= sizeof meterLive.mainText) {
        meterLive.primary.status = DataStatus::InvalidPacket;
        return;
    }
    std::memcpy(meterLive.mainText, text, size_t(separator - text));
    const char *unit = separator + 1;
    if (meterFunction == MeterFunction::VoltageDc) unit = "V";
    if (meterFunction == MeterFunction::Temperature) unit = "degC";
    std::snprintf(meterLive.unit, sizeof meterLive.unit, "%s", unit);
    std::snprintf(meterLive.rawUnit, sizeof meterLive.rawUnit, "%s", unit);
    const char *point = std::strchr(meterLive.mainText, '.');
    meterLive.decimals = point ? std::strlen(point + 1) : 0;
    if (!UnitParser::parse(meterLive.mainText, unit, meterLive.primary)) {
        meterLive.primary.status = DataStatus::InvalidPacket;
        return;
    }
    meterStats.push(meterLive.primary);
}

bool generatorRequest(const generator::Settings &settings, bool enable) {
    if (!settings.valid() || generator::Levels::pwm(settings)
        || settings.arbitrarySamplesPerSecond > MaximumGeneratorSampleRate) return false;
    Rational rate = {settings.arbitrarySamplesPerSecond, 1};
    if (!settings.arbitrary() && (!settings.frequencyHz.scaled(WavePoints, 1, rate)
        || rate.value() > MaximumGeneratorSampleRate)) return false;
    if (enable) {
        uint16_t wave[WavePoints];
        const uint16_t *samples = arbitrary.samples();
        const unsigned points = settings.arbitrary() ? arbitrary.points() : WavePoints;
        if (!settings.arbitrary()) {
            if (!generator::WaveTable::build(settings, wave, WavePoints)) return false;
            samples = wave;
        }
        if (!samples) return false;
        if (instrument == Instrument::Meter) stopMeter();
        Rational actualSamples;
        generatorStatus = startGenerator(samples, points, rate, actualSamples);
        if (generatorStatus != DataStatus::Ok) return false;
        actualSamples.scaled(1, points, actualGeneratorHz);
        instrument = Instrument::Generator;
    }
    generatorPreset = settings;
    return true;
}

bool startWave(uint32_t frequency, Wave shape) {
    if (!frequency || frequency > MaximumGeneratorFrequency) return false;
    auto settings = generatorPreset;
    settings.frequencyHz = {frequency, 1};
    settings.shape = shape;
    return generatorRequest(settings, true);
}

void adjust(bool increase) {
    if (instrument == Instrument::Scope) changeTimebase(increase);
    if (instrument == Instrument::Meter) {
        const unsigned next = (meterModeIndex(meterFunction) + (increase ? 1 : MeterModeCount - 1)) % MeterModeCount;
        enterMeter(MeterModes[next]);
    }
    if (instrument == Instrument::Generator && !generatorPreset.arbitrary()) {
        const auto current = uint32_t(generatorPreset.frequencyHz.value() + 0.5);
        const uint32_t frequency = increase ? std::min(current + 100, MaximumGeneratorFrequency)
            : (current > 100 ? current - 100 : 1);
        if (frequency != current) startWave(frequency, generatorPreset.shape);
    }
}

void action(UiAction input) {
    switch (input) {
    case UiAction::ToggleHold:
        if (instrument != Instrument::Scope) break;
        if (acquisitionSingleComplete() && armAcquisition() == DataStatus::Ok) setHeld(false);
        else setHeld(!held);
        break;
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
    case UiAction::RangeDown:
    case UiAction::RangeUp:
    case UiAction::ToggleCoupling:
    case UiAction::NextTriggerMode:
    case UiAction::NextTriggerSlope: {
        auto settings = acquisitionSettings();
        if (input == UiAction::RangeDown && settings.range[channel] > FirstAcquisitionRange) --settings.range[channel];
        else if (input == UiAction::RangeUp && settings.range[channel] < LastAcquisitionRange) ++settings.range[channel];
        else if (input == UiAction::ToggleCoupling)
            settings.coupling[channel] = settings.coupling[channel] == scope::Coupling::Dc ? scope::Coupling::Ac : scope::Coupling::Dc;
        else if (input == UiAction::NextTriggerMode) settings.triggerMode = scope::TriggerMode((unsigned(settings.triggerMode) + 1) % 3);
        else if (input == UiAction::NextTriggerSlope) settings.triggerSlope = AcquisitionSlope((unsigned(settings.triggerSlope) + 1) % 3);
        else break;
        applyAcquisitionSettings(settings);
        break;
    }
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
        else generatorRequest(generatorPreset, true);
        break;
    case UiAction::PowerOff:
        if (instrument == Instrument::Generator) stopGenerator();
        if (instrument == Instrument::Meter) stopMeter();
        if (connected) command(radio::Command::Sleep, nullptr, 0);
        powerOff();
    case UiAction::None: break;
    }
}

void waveform(ExtensionReply &io, const char *argument) {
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

void readMemory(ExtensionReply &io, const char *argument) {
    uint32_t address;
    if (!number(argument, address)) { io.error = -222; return; }
    uint8_t bytes[32];
    if (!memoryRead(address, bytes, sizeof bytes)) { io.error = -230; return; }
    io.hex(bytes, sizeof bytes);
}

void decoderPayload(ExtensionReply &io, const char *argument) {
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

void fileCatalog(ExtensionReply &io, const char *argument) {
    uint32_t first = 0;
    if (*argument && !number(argument, first)) { io.error = -222; return; }
    localFiles::Entry file;
    const auto status = localFiles::entry(first, file);
    if (status == localFiles::Status::End) io.response("END\n");
    else if (status != localFiles::Status::Ok) io.error = -250;
    else io.response("%s,%lu\n", file.name, static_cast<unsigned long>(file.bytes));
}

void fileData(ExtensionReply &io, const char *argument) {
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

void measureVolts(ExtensionReply &io) {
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

void dispatch(ExtensionReply &io, const scpi::Command &q) {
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
    else if (q.query && same(h, "WAV:LEG:PRE")) {
        const auto frame = acquisitionFrame();
        if (instrument != Instrument::Scope || !frame.valid()) io.error = -230;
        else {
            const auto &m = frame.metadata();
            io.response("%lu,%lu,%lu,%u,ADC_CODES\n", static_cast<unsigned long>(m.samples),
                static_cast<unsigned long>(m.samplesPerSecond.numerator),
                static_cast<unsigned long>(m.samplesPerSecond.denominator), unsigned(m.timingVerified));
        }
    } else if (q.query && same(h, "WAV:DATA")) waveform(io, q.argument);
    else if (!q.query && same(h, "WAV:LEG:SOUR")) {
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
    } else if (q.query && io.calibrationRead && same(h, "CAL:FACT:CRC")) {
        const auto *page = reinterpret_cast<const void *>(FactoryCalibrationAddress);
        io.response("%08lX\n", static_cast<unsigned long>(Crc32::compute(page, FactoryCalibrationBytes)));
    } else if (q.query && io.calibrationRead && same(h, "CAL:FACT:TRIM")) {
        const auto trim = factoryAcquisitionTrim(scope::Channel(channel));
        if (trim.valid()) io.response("%u,%u\n", unsigned(trim.baseline), unsigned(trim.upper));
        else io.error = -230;
    } else if (q.query && io.calibrationRead && same(h, "CAL:FACT:DATA")) {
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
        } else if (!same(q.argument, "ON") || !generatorRequest(generatorPreset, true)) io.error = -222;
    } else if (!q.query && same(h, "GEN:FREQ")) {
        uint32_t frequency;
        if (!number(q.argument, frequency) || !frequency || frequency > MaximumGeneratorFrequency)
            io.error = -222;
        else {
            auto settings = generatorPreset;
            settings.frequencyHz = {frequency, 1};
            if (!generatorRequest(settings, instrument == Instrument::Generator)) io.error = -222;
        }
    } else if (q.query && same(h, "GEN:FREQ")) {
        io.response("%lu\n", static_cast<unsigned long>(instrument == Instrument::Generator
            ? actualGeneratorHz.value() + 0.5 : generatorPreset.frequencyHz.value() + 0.5));
    } else if (!q.query && same(h, "GEN:FUNC")) {
        constexpr const char *names[] = {"SIN", "SQU", "TRI", "SAW"};
        for (unsigned i = 0; i < sizeof names / sizeof *names; ++i) {
            if (!same(q.argument, names[i])) continue;
            constexpr Wave shapes[] = {Wave::Sine, Wave::Square, Wave::Triangle, Wave::Sawtooth};
            auto settings = generatorPreset;
            settings.shape = shapes[i];
            if (!generatorRequest(settings, instrument == Instrument::Generator)) io.error = -222;
            return;
        }
        io.error = -222;
    } else io.error = -113;

    // A query with unavailable data must still finish the host read.
    if (q.query && io.error && io.outputAt == io.outputEnd) io.response("ERROR,%d\n", io.error);
}

bool extensionHeader(const scpi::Command &q) {
    const char *h = q.header;
    constexpr const char *prefixes[] = {"FILE:", "MEM:", "GEN:", "CAL:"};
    for (const char *prefix : prefixes)
        if (!std::strncmp(h, prefix, std::strlen(prefix))) return true;
    return same(h, "INST:SCOPE") || same(h, "ACQ:STATE") || same(h, "WAV:LEG:PRE") || same(h, "WAV:LEG:SOUR") ||
        same(h, "WAV:TIME") || (same(h, "WAV:DATA") && *q.argument) ||
        same(h, "TRIG:LEV") || same(h, "MEAS:RAW") || same(h, "MEAS:VOLT") ||
        same(h, "FFT:STATE") || same(h, "FFT:PEAK") || same(h, "DEC:MODE") ||
        same(h, "DEC:BAUD") || same(h, "DEC:EVEN") || (same(h, "DEC:DATA") && *q.argument) ||
        same(h, "DMM:FUNC") || same(h, "DMM:READ");
}

uint64_t timePerDivision(uint8_t code) {
    const auto fs = acquisitionRate(code);
    return fs.valid() ? uint64_t(AcquisitionSamples * 1e8 / fs.value() + .5) : 0;
}

bool remotePanel = false;

class InstrumentBackend : public scpi::Backend {
public:
    explicit InstrumentBackend(bool calibrationRead = false) : calibrationRead_(calibrationRead) {}

    bool multimeter() const override { return instrument == Instrument::Meter; }
    MeasurementMode screen() const override {
        if (instrument == Instrument::Meter) return MeasurementMode::Multimeter;
        return instrument == Instrument::Generator ? MeasurementMode::Generator : MeasurementMode::Oscilloscope;
    }
    bool screen(MeasurementMode mode) override {
        if (mode == screen()) return true;
        if (mode == MeasurementMode::Oscilloscope) { returnToScope(); return true; }
        if (mode == MeasurementMode::Multimeter) return enterMeter(meterFunction);
        if (mode != MeasurementMode::Generator) return false;
        if (instrument == Instrument::Meter) { stopMeter(); instrument = Instrument::Scope; }
        instrument = Instrument::Generator;
        generatorStatus = DataStatus::NoData;
        return true;
    }
    const ScopeRequest &scopeRequest() const override {
        const auto hw = acquisitionSettings();
        requested_ = {};
        requested_.recordPoints = AcquisitionSamples * 2;
        requested_.rollAuto = false;
        requested_.longerRecord = false;
        requested_.timebaseNs = timePerDivision(hw.timebase);
        requested_.trigger.mode = hw.triggerMode;
        requested_.trigger.position = 500;
        requested_.trigger.level = hw.triggerLevel;
        requested_.trigger.edge = hw.triggerSlope == AcquisitionSlope::Falling ? scope::Edge::Falling : scope::Edge::Rising;
        for (unsigned i = 0; i < 2; ++i) {
            requested_.frontend.range[i] = hw.range[i];
            requested_.frontend.coupling[i] = hw.coupling[i];
        }
        return requested_;
    }
    bool configureScope(const ScopeRequest &request) override {
        if (instrument != Instrument::Scope || request.recordPoints != AcquisitionSamples * 2 ||
            !request.frontend.enabled[0] || !request.frontend.enabled[1] ||
            request.frontend.interleave || request.frontend.rangeBoost ||
            request.frontend.position[0] != 80 || request.frontend.position[1] != 80 ||
            request.probeNumerator[0] != 1 || request.probeNumerator[1] != 1 ||
            request.probeDenominator[0] != 1 || request.probeDenominator[1] != 1 ||
            request.trigger.channel != scope::Channel::Ch1 || request.trigger.position != 500 ||
            request.trigger.type != scope::TriggerType::Edge || request.trigger.reject || request.rolling()) return false;
        auto settings = acquisitionSettings();
        bool found = request.timebaseNs == timePerDivision(settings.timebase);
        if (!found) {
            for (unsigned code = 0x0d; code <= 0x14; ++code) {
                if (scope::Timebases::nearest(timePerDivision(uint8_t(code))) != request.timebaseNs) continue;
                settings.timebase = uint8_t(code);
                found = true;
                break;
            }
        }
        if (!found) return false;
        for (unsigned i = 0; i < 2; ++i) {
            if (request.frontend.range[i] < FirstAcquisitionRange || request.frontend.range[i] > LastAcquisitionRange)
                return false;
            settings.range[i] = uint8_t(request.frontend.range[i]);
            settings.coupling[i] = request.frontend.coupling[i];
        }
        settings.triggerMode = request.trigger.mode;
        settings.triggerLevel = request.trigger.level;
        return applyAcquisitionSettings(settings);
    }
    const scope::FrameMetadata *configuration() const override {
        const auto current = acquisitionFrame();
        if (!current.valid()) return nullptr;
        configuration_ = current.metadata();
        configuration_.timebaseNs = timePerDivision(acquisitionSettings().timebase);
        return &configuration_;
    }
    bool run(bool single) override {
        if (instrument != Instrument::Scope) return false;
        auto settings = acquisitionSettings();
        if (single) settings.triggerMode = scope::TriggerMode::Single;
        else if (settings.triggerMode == scope::TriggerMode::Single) settings.triggerMode = scope::TriggerMode::Auto;
        if (!applyAcquisitionSettings(settings) || armAcquisition() != DataStatus::Ok) return false;
        setHeld(false);
        return true;
    }
    void stop() override { setHeld(true); }
    bool held() const override { return isHeld() || acquisitionSingleComplete(); }
    bool waiting() const override { return instrument == Instrument::Scope && !held() && acquisition == DataStatus::Busy; }
    bool triggered() const override { return acquisitionFrame().metadata().triggered; }
    uint32_t frameSequence() const override {
        const auto frame = acquisitionFrame();
        return frame.valid() ? frame.metadata().sequence : 0;
    }
    const scope::FrameView *frame(bool refresh) override {
        if (frame_.valid() && !refresh) return &frame_;
        const auto current = acquisitionFrame();
        if (instrument != Instrument::Scope || !current.valid() || !current.pairs()) return nullptr;
        const auto count = current.metadata().samples;
        if (count > AcquisitionSamples) return nullptr;
        unsigned written = 0;
        auto cursor = current.pairCursor();
        if (cursor.run(count, [&](int16_t first, int16_t second) {
            samples_[written++] = uint16_t(uint8_t(first)) | (uint16_t(uint8_t(second)) << 8);
        }) != count) return nullptr;
        auto metadata = current.metadata();
        metadata.layout = scope::Layout::Linear;
        metadata.ring = metadata.samples;
        metadata.origin = 0;
        metadata.timebaseNs = timePerDivision(acquisitionSettings().timebase);
        const uint16_t *banks[4]{samples_};
        frame_ = {metadata, banks, count};
        return &frame_;
    }
    void releaseFrame() override { frame_ = {}; }
    bool leased() const override { return frame_.valid(); }

    const dmm::Result &meter() const override {
        meter_ = multimeter() ? (meterHolding ? meterHeld : meterLive) : dmm::Result{};
        meter_.packetHold = multimeter() && meterHolding;
        meter_.peerRelative = meterRelative.matches(meter_);
        meter_.primary = meterRelative.apply(meter_);
        if (!meterHolding && meterState != DataStatus::Ok) meter_.primary.status = meterState;
        return meter_;
    }
    DataStatus meterStatus() const override { return meter().primary.status; }
    bool selectFunction(dmm::Function function) override {
        switch (function) {
        case dmm::Function::VoltageDc: return enterMeter(MeterFunction::VoltageDc);
        case dmm::Function::Resistance: return enterMeter(MeterFunction::Resistance);
        case dmm::Function::Continuity: return enterMeter(MeterFunction::Continuity);
        case dmm::Function::Diode: return enterMeter(MeterFunction::Diode);
        case dmm::Function::Capacitance: return enterMeter(MeterFunction::Capacitance);
        case dmm::Function::Temperature: return enterMeter(MeterFunction::Temperature);
        default: return false;
        }
    }
    bool setAuto(bool) override { return false; }
    bool setRange(unsigned) override { return false; }
    bool holdMeter(bool enabled) override {
        if (!multimeter() || (enabled && !meter().primary.valid())) return false;
        if (enabled && !meterHolding) meterHeld = meterLive;
        meterHolding = enabled;
        return true;
    }
    bool relativeMeter(bool enabled) override {
        if (!multimeter()) return false;
        if (!enabled) { meterRelative.clear(); return true; }
        return meter().primary.valid() && meterRelative.capture(meterHolding ? meterHeld : meterLive);
    }
    dmm::StatisticsView meterStatistics() const override {
        if (!multimeter()) return {};
        const auto &shown = meterHolding ? meterHeld : meterLive;
        return dmm::StatisticsView::of(meterStats, shown.primary.quantity, meterRelative.offset(shown));
    }
    void resetMeterStatistics() override { meterStats.reset(); }
    bool busy() const override { return false; }
    DataStatus operationStatus() const override {
        return multimeter() ? meterStatus() : instrument == Instrument::Generator ? generatorStatus : acquisition;
    }
    generator::Snapshot generator() const override {
        generator::Snapshot state;
        state.requested = generatorPreset;
        state.status = instrument == Instrument::Generator ? generatorStatus : DataStatus::NoData;
        state.enabled = instrument == Instrument::Generator && generatorStatus == DataStatus::Ok;
        state.timerHz = CoreClockHz;
        state.arbitraryPoints = arbitrary.points();
        state.arbitrarySource = arbitrary.source();
        state.arbitraryRevision = arbitrary.revision();
        state.arbitrarySamples = arbitrary.samples();
        return state;
    }
    bool configureGenerator(const generator::Settings &settings) override {
        return generatorRequest(settings, generator().enabled);
    }
    bool output(bool enabled) override {
        if (enabled) return generatorRequest(generatorPreset, true);
        if (instrument == Instrument::Generator) { stopGenerator(); generatorStatus = DataStatus::NoData; }
        return true;
    }
    bool generatorStartup() const override { return false; }
    bool generatorStartup(bool restore) override { return !restore; }
    bool remote() const override { return remotePanel; }
    bool remote(bool enabled) override { remotePanel = enabled; return true; }

    int16_t arbitraryBegin(const void *owner, uint32_t) override {
        using Stage = generator::ArbitraryBanks::Stage;
        const auto result = arbitrary.begin(owner, generator::ArbitraryBanks::None, generator::ArbitraryBanks::None);
        if (result == Stage::Pending) return scpi::BlockSink::Wait;
        if (result != Stage::Ready) return -221;
        arbitraryBlock.begin();
        return 0;
    }
    void arbitraryByte(const void *owner, uint8_t value) override {
        generator::OutputStage stage(*this, owner);
        arbitraryBlock.byte(value, stage);
    }
    bool putArbitrary(const void *owner, unsigned index, uint16_t value) { return arbitrary.put(owner, index, value); }
    int16_t arbitraryCommit(const void *owner) override {
        if (const auto error = arbitraryBlock.error()) { arbitrary.abort(owner); return error; }
        generator::ArbitraryBanks::Undo undo{};
        if (!arbitrary.commit(owner, arbitraryBlock.points(), generator::ArbitrarySource::Remote, undo)) return -200;
        if (generator().enabled && generatorPreset.arbitrary() && !generatorRequest(generatorPreset, true)) {
            arbitrary.rollback(undo);
            return -221;
        }
        return 0;
    }
    void arbitraryAbort(const void *owner) override { arbitrary.abort(owner); }
    size_t arbitraryRead(uint32_t revision, uint32_t offset, uint8_t *out, size_t capacity) override {
        if (!arbitrary.loaded() || revision != arbitrary.revision() || offset >= arbitrary.points() * 2u) return 0;
        const size_t count = std::min<size_t>(capacity, arbitrary.points() * 2u - offset);
        for (size_t i = 0; i < count; ++i) {
            const size_t index = offset + i;
            out[i] = uint8_t(arbitrary.samples()[index / 2] >> ((index & 1) * 8));
        }
        return count;
    }

    bool decodeReport(scpi::DecodeReport &report) const override {
        const auto *result = decode.results().published();
        report.enabled = decode.settings().enabled;
        report.protocol = Protocols[unsigned(decode.settings().protocol)];
        report.status = decode.running() ? "BUSY" : "IDLE";
        if (!result) return true;
        constexpr const char *states[] = {"IDLE","BUSY","DONE","CANCELLED","NOSCALE","RANGE","CHOFF","UNSUPPORTED","TIMING","COUPLING"};
        report.result = true;
        report.status = states[unsigned(result->status)];
        report.events = result->count();
        report.lost = result->lost();
        report.dropped = result->dropped;
        report.overflows = result->overflows;
        report.clipped = result->clipped;
        report.processed = result->processed;
        report.samples = result->samples;
        report.sequence = result->key().sequence;
        report.generation = result->key().generation;
        report.origin = result->key().origin;
        report.fingerprint = result->key().fingerprint;
        report.timestampUs = result->key().timestampUs;
        report.settingsHash = result->settingsHash();
        report.fsNumerator = result->samplesPerSecond.numerator;
        report.fsDenominator = result->samplesPerSecond.denominator;
        report.revision = decode.results().revision();
        return true;
    }
    bool decodeSettings(decoding::Settings &settings) const override { settings = decode.settings(); return true; }
    int16_t configureDecode(const decoding::Settings &settings) override {
        if (!settings.valid()) return -222;
        decode.configure(settings);
        renderNext = true;
        return 0;
    }
    uint32_t decodeExport(int16_t &error) override {
        if (!decode.results().acquire(decodeLease_)) { error = -230; return 0; }
        decodeBytes_ = 0;
        const auto *result = decode.results().leased(decodeLease_);
        auto context = exportContext(*result);
        if (!decodeCsv_.begin(*result, context)) {
            decodeEnd(decodeLease_.ticket);
            error = -230;
            return 0;
        }
        return decodeLease_.ticket;
    }
    int decodeMeasure(uint32_t ticket, uint32_t &bytes) override {
        if (!validExport(ticket)) return -1;
        uint8_t scratch[256];
        decodeBytes_ += uint32_t(decodeCsv_.read(scratch, sizeof scratch));
        if (!decodeCsv_.done()) return 0;
        bytes = decodeBytes_;
        const auto *result = decode.results().leased(decodeLease_);
        return decodeCsv_.begin(*result, exportContext(*result)) ? 1 : -1;
    }
    size_t decodeRead(uint32_t ticket, uint8_t *out, size_t capacity) override {
        return validExport(ticket) ? decodeCsv_.read(out, capacity) : 0;
    }
    void decodeEnd(uint32_t ticket) override {
        if (decodeLease_.ticket != ticket) return;
        decodeCsv_.end();
        decode.results().release(decodeLease_);
        decodeLease_ = {};
    }
    int fileList(const char *folder, uint32_t start, char *out, size_t capacity,
                 uint32_t &count, uint32_t &total) override {
        if (strcasecmp(folder, openosc::storage::Layout::Captures) || !capacity) return -241;
        *out = 0;
        struct Page { char *out; size_t capacity; uint32_t start, count = 0, total = 0; size_t used = 0; bool full = false; };
        Page page{out, capacity, start};
        const auto status = localFiles::visit([](const localFiles::Entry &file, void *context) {
            auto &page = *static_cast<Page *>(context);
            if (page.total++ < page.start || page.full) return true;
            char text[38];
            const auto used = std::snprintf(text, sizeof text, "%s\"%s\",%lu",
                page.count ? "," : "", file.name, static_cast<unsigned long>(file.bytes));
            if (used < 0 || size_t(used) >= page.capacity - page.used) {
                page.full = true;
                return true;
            }
            std::memcpy(page.out + page.used, text, size_t(used) + 1);
            page.used += size_t(used);
            ++page.count;
            return true;
        }, &page);
        if (status != localFiles::Status::Ok && status != localFiles::Status::End) return -250;
        count = page.count;
        total = page.total;
        return 0;
    }
    int fileOpen(const char *path, uint32_t &bytes) override {
        const char *name = captureName(path);
        if (!name) return -257;
        size_t used = 0;
        if (localFiles::read(name, 0, file_, sizeof file_, used) != localFiles::Status::Ok) return -256;
        uint8_t extra;
        size_t count = 0;
        if (used == sizeof file_ && localFiles::read(name, uint32_t(used), &extra, 1, count) != localFiles::Status::End)
            return -250;
        fileBytes_ = bytes = uint32_t(used);
        return 0;
    }
    size_t fileRead(uint32_t offset, uint8_t *out, size_t capacity) override {
        if (offset >= fileBytes_) return 0;
        const auto count = std::min<size_t>(fileBytes_ - offset, capacity);
        std::memcpy(out, file_ + offset, count);
        return count;
    }
    void fileClose() override { fileBytes_ = 0; }
    int fileDelete(const char *path) override {
        const auto *name = captureName(path);
        return name && localFiles::remove(name) == localFiles::Status::Ok ? 0 : -256;
    }
    scpi::SpectrumReading spectrumReading() const override {
        const auto &data = spectrum.result;
        if (!fft || !data.valid) return {};
        const auto metadata = acquisitionFrame().metadata();
        scpi::SpectrumReading reading;
        reading.amplitudes = spectrum.amplitude;
        reading.revision = metadata.sequence;
        reading.channel = channel;
        reading.bins = data.bins;
        reading.averaged = data.averaged;
        reading.window = unsigned(spectrum.cachedWindow);
        reading.binHz = metadata.timingVerified ? data.binHz : 0;
        reading.peakHz = metadata.timingVerified ? data.peakHz : 0;
        reading.hasPeak = metadata.timingVerified && data.hasPeak && data.binHz > 0;
        if (metadata.channels[channel].calibrated) reading.voltsPerCode = metadata.channels[channel].voltsPerCode;
        return reading;
    }
    scpi::InstrumentFeatures instrumentFeatures() const override { return {"FNIRSI 2C53T", board::Current::Features}; }
    const char *serial() const override { return "0"; }
    const char *version() const override { return "FNIRSI-DEV"; }

    bool extension(const scpi::Command &command, char *out, size_t size, int16_t &error) override {
        unsigned input = 0;
        const bool range = scpi::Header::matches(command.header, "CHANnel#:RANGe", &input);
        const bool scale = range || scpi::Header::matches(command.header, "CHANnel#:SCALe", &input);
        if (scale) {
            if (input < 1 || input > 2) error = -114;
            else if (!command.query) error = -221;
            else {
                const auto trim = acquisitionCalibration(scope::Channel(input - 1));
                if (!trim.valid()) error = -230;
                else if (!Decimal::number(trim.voltsPerCode * (range ? 256 : 32), out, size)) error = -200;
            }
            return true;
        }
        if (scpi::Header::matches(command.header, "CHANnel#:CODE", &input)) {
            if (input < 1 || input > 2) { error = -114; return true; }
            auto settings = acquisitionSettings();
            if (command.query) std::snprintf(out, size, "%u", unsigned(settings.range[input - 1]));
            else {
                uint32_t code;
                if (!number(command.argument, code) || code < FirstAcquisitionRange || code > LastAcquisitionRange) error = -222;
                else {
                    settings.range[input - 1] = uint8_t(code);
                    if (!applyAcquisitionSettings(settings)) error = -221;
                }
            }
            return true;
        }
        if (scpi::Header::matches(command.header, "SYSTem:DMM:RANGe:LIST")) {
            if (command.query) std::snprintf(out, size, "0");
            else error = -109;
            return true;
        }
        if (scpi::Header::matches(command.header, "TRIGger:EDGE:SLOPe")) {
            auto settings = acquisitionSettings();
            if (command.query) {
                constexpr const char *names[] = {"EITH", "POS", "NEG"};
                std::snprintf(out, size, "%s", names[unsigned(settings.triggerSlope)]);
                return true;
            }
            if (scpi::Header::word(command.argument, "POSitive")) settings.triggerSlope = AcquisitionSlope::Rising;
            else if (scpi::Header::word(command.argument, "NEGative")) settings.triggerSlope = AcquisitionSlope::Falling;
            else if (scpi::Header::word(command.argument, "EITHer")) settings.triggerSlope = AcquisitionSlope::Either;
            else { error = -224; return true; }
            if (!applyAcquisitionSettings(settings)) error = -221;
            return true;
        }
        if (scpi::Header::matches(command.header, "SYSTem:CAPabilities")) {
            if (!command.query) error = -109;
            else std::snprintf(out, size, "MODEL=FNIRSI 2C53T,FW=%s,CHAN=2,REC=%u,GEN=DAC,DMM=20000,"
                "INTL=NONE,PAR=0,UPL=0,INST=0,DATA=WAVE;ENV;VIEW;MEAS;SPEC;DEC,CAL=USER",
                version(), unsigned(AcquisitionSamples * 2));
            return true;
        }
        if (!extensionHeader(command)) return false;
        ExtensionReply io;
        io.calibrationRead = calibrationRead_;
        dispatch(io, command);
        error = int16_t(io.error);
        auto count = io.outputEnd;
        if (count && io.output[count - 1] == '\n') --count;
        if (count >= size - 1) { error = -200; return true; }
        std::memcpy(out, io.output, count);
        out[count] = 0;
        return true;
    }

private:
    static const char *captureName(const char *path) {
        const auto n = std::strlen(openosc::storage::Layout::Captures);
        return !strncasecmp(path, openosc::storage::Layout::Captures, n) && path[n] == '/' ? path + n + 1 : nullptr;
    }
    static decoding::exporting::CsvContext exportContext(const decoding::ResultSet &result) {
        using Context = decoding::exporting::CsvContext;
        Context context;
        context.firmware = "OpenOSC FNIRSI";
        context.reference = result.triggered ? Context::TimeReference::Trigger : Context::TimeReference::Start;
        context.triggerIndex = result.triggerIndex;
        return context;
    }
    bool validExport(uint32_t ticket) {
        return decodeLease_.ticket == ticket && decode.results().leased(decodeLease_);
    }
    static bool isHeld() { return ::openosc::fnirsi::held; }
    bool calibrationRead_;
    mutable ScopeRequest requested_;
    mutable scope::FrameMetadata configuration_;
    mutable dmm::Result meter_;
    scope::FrameView frame_;
    uint16_t samples_[AcquisitionSamples];
    decoding::ResultLease decodeLease_;
    decoding::exporting::DecodeCsvStream decodeCsv_;
    uint32_t decodeBytes_ = 0, fileBytes_ = 0;
    uint8_t file_[CaptureHeaderBytes + 2 * AcquisitionSamples];
};

struct ScpiTransport {
    explicit ScpiTransport(scpi::Engine::Transport transport, bool calibrationRead = false)
        : backend(calibrationRead), engine(backend, transport) {}
    void reset() {
        engine.reset();
        inputAt = inputEnd = outputAt = outputEnd = 0;
        endMessage = false;
    }
    void poll(uint32_t now) {
        while (inputAt < inputEnd && engine.feed(input[inputAt], now)) ++inputAt;
        if (inputAt == inputEnd && endMessage && engine.endMessage(now)) endMessage = false;
        if (outputAt == outputEnd) engine.poll(now);
    }
    void stage() {
        if (outputAt != outputEnd) return;
        outputAt = 0;
        outputEnd = engine.read(output, sizeof output);
    }

    InstrumentBackend backend;
    scpi::Engine engine;
    uint8_t input[radio::Stream], output[256];
    size_t inputAt = 0, inputEnd = 0, outputAt = 0, outputEnd = 0;
    bool endMessage = false;
};

ScpiTransport radioScpi(scpi::Engine::Transport::Companion), usbScpi(scpi::Engine::Transport::Usb, true),
              tmcScpi(scpi::Engine::Transport::Usb);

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
    radioScpi.stage();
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
    usbScpi.stage();
    const auto pending = usbScpi.outputEnd - usbScpi.outputAt;
    if (pending) usbScpi.outputAt += writeUsb(
        reinterpret_cast<const uint8_t *>(usbScpi.output + usbScpi.outputAt), pending);
    if (usbScpi.inputAt == usbScpi.inputEnd) {
        usbScpi.inputAt = 0;
        usbScpi.inputEnd = readUsb(usbScpi.input, sizeof usbScpi.input);
    }
}

void pollTmc() {
    static uint32_t generation = 0;
    const auto current = usbTmcSessionGeneration();
    if (current != generation) {
        generation = current;
        tmcScpi.reset();
    }
    tmcScpi.stage();
    const size_t pending = tmcScpi.outputEnd - tmcScpi.outputAt;
    if (pending) {
        const bool last = !tmcScpi.engine.available() && !tmcScpi.engine.more();
        tmcScpi.outputAt += writeUsbTmc(tmcScpi.output + tmcScpi.outputAt, pending, last);
    }
    if (tmcScpi.inputAt == tmcScpi.inputEnd && !tmcScpi.endMessage) {
        const auto read = readUsbTmc(tmcScpi.input, sizeof tmcScpi.input);
        tmcScpi.inputAt = 0;
        tmcScpi.inputEnd = read.size;
        tmcScpi.endMessage = read.endOfMessage;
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
        showFrame(frame, fft, channel, held || acquisitionSingleComplete());
        if (!frame.metadata().timingVerified) spectrum.result.binHz = 0;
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
    if (!initializeUi(spectrum)) for (;;) feedWatchdog();
    initializeCompanion();
    acquisition = initializeAcquisition();
    triggerLevel = acquisitionTriggerLevel();
    triggerLevelKnown = acquisition == openosc::DataStatus::Ok;
    initializeUsb();
    decode.useRawThresholds(true);
    for (;;) {
        const auto now = milliseconds();
        feedWatchdog();
        const auto key = serviceUi(now);
        if (!remotePanel || key == UiAction::PowerOff) action(key);
        pollRadio(now);
        pollUsb();
        pollTmc();
        usbScpi.poll(now);
        tmcScpi.poll(now);
        radioScpi.poll(now);
        if (instrument == Instrument::Scope) serviceRecord(now);
        else if (instrument == Instrument::Meter) updateMeter(now);
        else generatorStatus = serviceGenerator();
        UiStatus status{};
        status.acquisition = acquisition;
        status.held = instrument == Instrument::Scope && (held || acquisitionSingleComplete());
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
            const auto &shown = usbScpi.backend.meter();
            if ((shown.packetHold || shown.peerRelative) && shown.primary.valid()) {
                char value[22];
                openosc::NumericValue scale;
                if (openosc::UnitParser::parse("1", shown.unit, scale) &&
                    openosc::Decimal::fixed(shown.primary.si / scale.si, shown.decimals, value, sizeof value)) {
                    std::snprintf(generatorText, sizeof generatorText, "%s %s%s%s", value, shown.unit,
                        shown.packetHold ? " HOLD" : "", shown.peerRelative ? " REL" : "");
                    status.reading = generatorText;
                }
            }
        } else if (instrument == Instrument::Generator) {
            status.instrument = "Signal generator";
            if (generatorStatus == openosc::DataStatus::Ok) {
                std::snprintf(generatorText, sizeof generatorText, "%lu Hz | DAC",
                    static_cast<unsigned long>(actualGeneratorHz.value() + 0.5));
            } else {
                std::snprintf(generatorText, sizeof generatorText, "Output stopped");
            }
            status.reading = generatorText;
        }
        showUiStatus(status);
    }
}
