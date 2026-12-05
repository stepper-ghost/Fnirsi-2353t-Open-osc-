#pragma once

#include "openosc/acquisition/frame.hpp"
#include "openosc/acquisition/spectrum.hpp"

namespace openosc::dmm {
class History;
class RelativeReading;
class Statistics;
struct Result;
}
namespace openosc::generator { struct Settings; struct Snapshot; }
namespace openosc::scope { struct BodePoint; struct BodeSettings; }
namespace openosc::decoding { class ResultSet; class ResultSets; struct Settings; }

namespace openosc::fnirsi {

enum class UiAction : uint8_t {
    None, ToggleHold, TimebaseSlower, TimebaseFaster, SelectCh1, SelectCh2,
    ToggleFft, NextDecoder, SaveCapture, RecallCapture, ToggleWifi, ToggleBle, PowerOff,
    ToggleMeter, ToggleGenerator,
    RefreshScope, TriggerLevelUp, TriggerLevelDown,
    RangeDown, RangeUp, ToggleCoupling, NextTriggerMode, NextTriggerSlope,
    MeterHoldToggle, MeterRelativeToggle, MeterStatsReset, MeterNextHoldMode,
    GeneratorOutputToggle, GeneratorNextShape,
    GeneratorFrequencyDown, GeneratorFrequencyUp, GeneratorDutyDown, GeneratorDutyUp,
    GeneratorLevelDown, GeneratorLevelUp,
    BodeToggle, BacklightStep,
};

struct UiStatus {
    DataStatus acquisition = DataStatus::NoData;
    bool held = false;
    bool fft = false;
    const char* decoder = nullptr;
    const decoding::ResultSet* decodeResults = nullptr;
    const decoding::ResultSets* decodeSets = nullptr;
    const decoding::Settings* decodeSettings = nullptr;
    const char* storage = nullptr;
    const char* wireless = nullptr;
    const char* detail = nullptr;
    const char* instrument = nullptr;
    const char* reading = nullptr;
    unsigned selectedChannel = 0;
    int16_t triggerLevel = 0;
    bool triggerLevelKnown = false;
    const dmm::Result* meter = nullptr;
    const dmm::Statistics* meterStatistics = nullptr;
    const dmm::RelativeReading* meterRelative = nullptr;
    const dmm::History* meterHistory = nullptr;
    const char* meterHoldMode = nullptr;
    uint64_t meterTrendTimeUs = 0;
    bool meterHeld = false;
    const generator::Snapshot* generator = nullptr;
    const scope::BodePoint* bodePoints = nullptr;
    unsigned bodeMeasured = 0;
    unsigned bodeCount = 0;
    uint32_t bodeRevision = 0;
    const char* bodeStatus = nullptr;
    const scope::BodeSettings* bodeRun = nullptr;
    const generator::Settings* bodeExcitation = nullptr;
    unsigned brightness = 0;
};

// Call after initializeDisplay().
bool initializeUi(scope::SpectrumStorage& spectrum);
UiAction serviceUi(uint32_t now);
void showFrame(const scope::FrameView& frame, bool fft, unsigned channel, bool held);
void clearUiRecord();
void showDecode(const char* summary);
void showUiStatus(const UiStatus& status);

struct UiMemory {
    uint32_t freeBytes;
    uint32_t largestFreeBlock;
    uint32_t peakUsedBytes;
};
UiMemory uiMemory();

} // namespace openosc::fnirsi
