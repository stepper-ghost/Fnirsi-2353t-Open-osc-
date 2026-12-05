#pragma once

#include "openosc/acquisition/frame.hpp"
#include "openosc/acquisition/spectrum.hpp"

namespace openosc::fnirsi {

enum class UiAction : uint8_t {
    None, ToggleHold, TimebaseSlower, TimebaseFaster, SelectCh1, SelectCh2,
    ToggleFft, NextDecoder, SaveCapture, ToggleWifi, ToggleBle, PowerOff,
    ToggleMeter, ToggleGenerator,
    RefreshScope, TriggerLevelUp, TriggerLevelDown,
    RangeDown, RangeUp, ToggleCoupling, NextTriggerMode, NextTriggerSlope,
};

struct UiStatus {
    DataStatus acquisition = DataStatus::NoData;
    bool held = false;
    bool fft = false;
    const char* decoder = nullptr;
    const char* storage = nullptr;
    const char* wireless = nullptr;
    const char* detail = nullptr;
    const char* instrument = nullptr;
    const char* reading = nullptr;
    unsigned selectedChannel = 0;
    int16_t triggerLevel = 0;
    bool triggerLevelKnown = false;
};

// Call after initializeDisplay().
bool initializeUi(scope::SpectrumStorage& spectrum);
UiAction serviceUi(uint32_t now);
void showFrame(const scope::FrameView& frame, bool fft, unsigned channel, bool held);
void clearUiRecord();
void showDecode(const char* summary);
void showUiStatus(const UiStatus& status);

} // namespace openosc::fnirsi
