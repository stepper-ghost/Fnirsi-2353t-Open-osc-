#include "openosc/fnirsi/bode.hpp"
#include "openosc/fnirsi/board.hpp"
#include "openosc/fnirsi/measurement.hpp"
#include "openosc/generator/waveform.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace openosc::fnirsi {
namespace {
using Sweep = scope::BodeSweep;
using Point = scope::BodePoint;
using TriggerMode = scope::TriggerMode;

uint8_t sweepTimebase(double frequencyHz) {
    uint8_t best = UINT8_MAX;
    double bestScore = std::numeric_limits<double>::infinity();
    // Explicitly restrict the sweep to the measured slow rate ladder. Its
    // trigger chronology and paired CH1/CH2 data are documented by EXP-53/54.
    for (uint8_t code = 0x0e; code <= 0x14; ++code) {
        const double rate = acquisitionRate(code).value();
        const double cycles = AcquisitionSamples * frequencyHz / rate;
        if (cycles < scope::BodeTone::MinimumCycles || frequencyHz > scope::BodeTone::MaximumFraction * rate)
            continue;
        // About ten cycles, preferring a visible seam over an integer span.
        const double score = std::fabs(std::log(cycles / 10.5))
            + (std::fabs(cycles - std::round(cycles)) < 0.1 ? 0.5 : 0.0);
        if (score < bestScore) {
            bestScore = score;
            best = code;
        }
    }
    return best;
}

class Port final : public scope::BodePort {
public:
    void begin(uint16_t low, uint16_t high, uint32_t now) {
        low_ = low;
        high_ = high;
        nowMs_ = now;
        clockUs_ = 0;
        output_ = DataStatus::NoData;
        captureFailed_ = false;
    }

    void advanceClock(uint32_t now) {
        const uint32_t elapsed = now - nowMs_;
        if (int32_t(elapsed) < 0) return; // A caller may use an earlier tick snapshot.
        clockUs_ += uint64_t(elapsed) * 1000;
        nowMs_ = now;
    }

    void service() { output_ = serviceGenerator(); }

    bool tune(uint64_t millihertz) override {
        uint16_t wave[GeneratorWavePoints];
        generator::Settings waveform;
        waveform.shape = generator::Shape::Sine;
        waveform.level = generator::Level::Custom;
        waveform.minimumCode = low_;
        waveform.maximumCode = high_;
        waveform.frequencyHz = {uint32_t(millihertz), 1000};
        if (!generator::WaveTable::build(waveform, wave, GeneratorWavePoints)) return false;
        const Rational desired{uint32_t(millihertz * GeneratorWavePoints), 1000};
        Rational actual;
        output_ = startGenerator(wave, GeneratorWavePoints, desired, actual);
        actualHz_ = actual.value() / GeneratorWavePoints;
        advanceClock(milliseconds());
        return output_ == DataStatus::Ok;
    }

    Tuning tuned(double &actualHz) override {
        if (output_ != DataStatus::Ok || !(actualHz_ > 0)) return Tuning::Failed;
        actualHz = actualHz_;
        return Tuning::Ready;
    }

    Drive drive() const override {
        if (output_ == DataStatus::Ok) return Drive::Playing;
        if (output_ == DataStatus::HardwareError || output_ == DataStatus::Timeout) return Drive::Underrun;
        return Drive::Stopped;
    }

    bool configure(const ScopeRequest &) override {
        auto capture = acquisitionSettings();
        capture.timebase = sweepTimebase(actualHz_);
        capture.triggerMode = TriggerMode::Auto;
        capture.triggerSlope = AcquisitionSlope::Either;
        if (configureAcquisition(capture) != DataStatus::Ok) return false;
        // Restart even when adjacent frequencies chose the same timebase.
        // A buffer held under the previous excitation is never measured.
        if (resumeAcquisition() != DataStatus::Ok) return false;
        advanceClock(milliseconds());
        haveHandover_ = false;
        return true;
    }

    uint64_t nowUs() const override { return clockUs_; }

    bool captureFailed() const override { return captureFailed_; }

    bool frame(scope::FrameLease &lease) override {
        if (lease.valid() || mailbox_.state() != scope::FrameMailbox::State::Idle) return false;
        const auto status = serviceAcquisition(nowMs_);
        captureFailed_ = status != DataStatus::Ok && status != DataStatus::Busy && status != DataStatus::NoData;
        if (status != DataStatus::Ok) return false;
        const auto frame = acquisitionFrame();
        if (!frame.valid() || !frame.pairs()) return false;
        auto metadata = frame.metadata();
        if (metadata.layout != scope::Layout::Linear || !metadata.timingVerified || !metadata.triggered
            || !metadata.channels[0].calibrated || !metadata.channels[1].calibrated) return false;

        // A handover gives the firmware a complete record. The next one was
        // captured after this handover, irrespective of how long it was held
        // before the MCU polled it. This is a conservative first-sample bound
        // for the shared sweep's settling check.
        const bool ready = haveHandover_;
        metadata.timestampUs = lastHandoverUs_;
        lastHandoverUs_ = clockUs_;
        haveHandover_ = true;
        if (!ready || !mailbox_.begin()) return false;

        const uint16_t *banks[4] = {frame.bank(0), nullptr, nullptr, nullptr};
        const scope::FrameView qualified(metadata, banks, metadata.ring);
        if (mailbox_.publish(qualified)) return mailbox_.acquire(lease);
        mailbox_.cancel();
        return false;
    }

private:
    scope::FrameMailbox mailbox_;
    double actualHz_ = 0;
    uint64_t clockUs_ = 0, lastHandoverUs_ = 0;
    uint32_t nowMs_ = 0;
    uint16_t low_ = 0, high_ = 0;
    DataStatus output_ = DataStatus::NoData;
    bool haveHandover_ = false, captureFailed_ = false;
};

struct Session {
    Sweep sweep;
    Port port;
    Point points[BodeMaximumPoints];
    AcquisitionSettings original;
    DataStatus status = DataStatus::NoData;
};
static_assert(sizeof(Session) <= 2560, "FNIRSI Bode sweep must stay within its RAM budget");
Session session;

void finish(DataStatus result) {
    // Leave the physical output off before restoring the user's acquisition.
    stopGenerator();
    auto restored = configureAcquisition(session.original);
    if (restored == DataStatus::HardwareError && resumeAcquisition() == DataStatus::Ok)
        restored = configureAcquisition(session.original);
    session.status = restored == DataStatus::Ok ? result : restored;
}
}

DataStatus startBode(const scope::BodeSettings &settings, uint16_t minimumCode, uint16_t maximumCode) {
    if (session.sweep.running() || acquisitionSingleComplete()) return DataStatus::Busy;
    if (minimumCode >= maximumCode || maximumCode > 4095
        || settings.startMillihertz < BodeMinimumMillihertz || settings.stopMillihertz > BodeMaximumMillihertz
        || settings.startMillihertz >= settings.stopMillihertz
        || !settings.pointsPerDecade || settings.pointsPerDecade > 50
        || settings.settleMs > 2000 || !settings.averages || settings.averages > scope::BodeSettings::MaximumAverages)
        return DataStatus::InvalidArgument;
    if (!acquisitionCalibration(scope::Channel::Ch1).valid() || !acquisitionCalibration(scope::Channel::Ch2).valid())
        return DataStatus::Uncalibrated;
    if (serviceGenerator() != DataStatus::NoData) return DataStatus::Busy;
    const auto armed = armAcquisition();
    if (armed != DataStatus::Ok) return armed;

    const auto original = acquisitionSettings();
    ScopeRequest request;
    for (unsigned c = 0; c < 2; ++c) {
        request.frontend.range[c] = original.range[c];
        request.frontend.coupling[c] = original.coupling[c];
    }
    auto grid = scope::BodeGrid::of(settings, BodeMinimumMillihertz, BodeMaximumMillihertz);
    grid.count = std::min(grid.count, BodeMaximumPoints);
    // Keep the calibrated circuit settings. The slowest 1024-point record
    // takes about 2 s and at least two handovers are needed after every tune.
    constexpr Sweep::Policy policy{false, false, 12000, 256};
    if (!session.sweep.start(settings, grid, request, session.points, policy)) return DataStatus::InvalidArgument;
    session.original = original;
    session.port.begin(minimumCode, maximumCode, milliseconds());
    session.status = DataStatus::Busy;
    return DataStatus::Ok;
}

void cancelBode() {
    if (!session.sweep.running()) return;
    session.sweep.cancel();
    finish(DataStatus::NoData);
}

void serviceBode(uint32_t now) {
    if (!session.sweep.running()) return;
    session.port.advanceClock(now);
    session.port.service();
    if (session.sweep.step(session.port)) return;
    if (session.sweep.state() == Sweep::State::Done) {
        const bool valid = std::any_of(session.points, session.points + session.sweep.index(),
                                       [](const Point &point) { return point.valid(); });
        finish(valid ? DataStatus::Ok : DataStatus::NoData);
    } else {
        finish(DataStatus::HardwareError);
    }
}

BodeSnapshot bodeSnapshot() {
    return {session.sweep.state(), session.sweep.failure(), session.status, session.points,
            session.sweep.index(), session.sweep.count()};
}
}
