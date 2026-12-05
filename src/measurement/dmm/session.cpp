#include "openosc/measurement/dmm/session.hpp"
#include "openosc/measurement/dmm/function.hpp"
#include "openosc/measurement/dmm/ranges.hpp"
#include "openosc/data/decimal.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace openosc::dmm {
namespace {
Result asTemperature(const Result &packet, const TemperatureSettings &settings, bool thermocouple,
                     std::optional<int16_t> mcuJunction) {
    Result result;
    result.sequence = packet.sequence;
    result.timestampUs = packet.timestampUs;
    result.packetHold = packet.packetHold;
    result.currentInput = packet.currentInput;
    result.peerRelative = !thermocouple && packet.peerRelative;
    result.primary = {0, Quantity::Temperature, DataStatus::NoReading};
    const char *unit = TemperatureUnits::unit(settings.fahrenheit);
    std::strcpy(result.unit, unit);
    std::strcpy(result.rawUnit, unit);
    std::strcpy(result.mainText, "--");
    const bool source = !thermocouple || (Functions::identify(packet) == Function::MillivoltsDc && !packet.peerRelative);
    if (!source) return result;
    result.primary.status = packet.primary.status;
    if (!packet.primary.valid()) return result;
    double celsius = packet.primary.si;
    if (thermocouple) {
        const bool manual = settings.source == JunctionSource::Manual;
        if (!manual && !mcuJunction) {
            result.primary.status = DataStatus::NoReading;
            return result;
        }
        const double junction = manual ? settings.junctionCelsius() : *mcuJunction / 10.0;
        if (!Thermocouple::junctionInRange(settings.type, junction)) {
            result.primary.status = DataStatus::NoReading;
            return result;
        }
        if (!Thermocouple::convert(packet.primary.si, junction, settings.type, celsius)) {
            result.primary.status = DataStatus::Overload;
            return result;
        }
    }
    result.decimals = 1;
    result.primary.si = celsius;
    const double shown = TemperatureUnits::display(celsius, unit, result.peerRelative);
    result.rawMagnitude = unsigned(std::lround(std::fabs(shown) * 10));
    Decimal::fixed(shown, result.decimals, result.mainText, sizeof result.mainText);
    return result;
}
}

void Session::resetTemperatureReading(uint64_t nowUs) {
    userHold_ = frozen_ = false;
    relative_.clear();
    reselect();
    expire(nowUs);
    shown_ = (thermocouple_ || latest_.primary.quantity == Quantity::Temperature)
                 ? asTemperature(Result{}, temperatureSettings_, true, mcuJunction()) : Result{};
    shown_.primary.status = DataStatus::NoData;
}
void Session::configureTemperature(TemperatureSettings settings, uint64_t nowUs) {
    if (!settings.valid()) return;
    const bool compensationChanged = settings.source != temperatureSettings_.source || settings.type != temperatureSettings_.type ||
        (settings.source == JunctionSource::Manual && settings.junctionDeciC != temperatureSettings_.junctionDeciC);
    const bool changed = settings.fahrenheit != temperatureSettings_.fahrenheit || (thermocouple_ && compensationChanged);
    temperatureSettings_ = settings;
    if (thermocouple_ && !settings.configured()) thermocouple(false, nowUs);
    else if (changed && (thermocouple_ || shown_.primary.quantity == Quantity::Temperature)) resetTemperatureReading(nowUs);
}
void Session::thermocouple(bool enabled, uint64_t nowUs) {
    if (enabled == thermocouple_ || (enabled && !temperatureSettings_.configured())) return;
    thermocouple_ = enabled;
    resetTemperatureReading(nowUs);
}

void History::merge(Range &into, const Range &from) {
    if (into.empty()) { into = from; return; }
    into.minimum = std::min(into.minimum, from.minimum);
    into.maximum = std::max(into.maximum, from.maximum);
}
unsigned History::advance(uint64_t timeUs) {
    const uint32_t slot = slotOf(timeUs), latest = slotOf(latestUs_);
    if (any_ && slot + Columns <= latest) return Columns; // Older than the window.
    // A newer slot: the slots passed since the newest reading have none of their own yet.
    if (any_ && slot > latest) {
        for (uint32_t k = 0; k < std::min<uint32_t>(slot - latest, Columns); ++k) {
            const unsigned index = (slot - k) % Columns;
            columns_[index] = Range{};
            overloads_[index] = false;
        }
    }
    if (!any_ || timeUs > latestUs_) latestUs_ = timeUs;
    any_ = true;
    return slot % Columns;
}
void History::push(double value, uint64_t timeUs) {
    if (!std::isfinite(value)) return;
    const auto index = advance(timeUs);
    if (index == Columns) return;
    const float reading = float(value);
    merge(columns_[index], {reading, reading});
}
void History::overload(uint64_t timeUs) {
    if (!any_) return; // Before the first reading there is no curve to break.
    const auto index = advance(timeUs);
    if (index != Columns) overloads_[index] = true;
}
bool History::span(unsigned index) {
    if (index >= SpanCount) index = SpanCount - 1;
    if (index == span_) return false;
    Range previous[Columns]; // About 2 KiB of stack, only for the key press: not kept in DTCM.
    std::copy(std::begin(columns_), std::end(columns_), std::begin(previous));
    const auto previousOverloads = overloads_;
    const uint64_t before = spanUs();
    const uint32_t oldLatest = slotOf(latestUs_);
    span_ = index;
    for (auto &column : columns_) column = Range{};
    overloads_.reset();
    if (!any_) return true;
    const uint32_t latest = slotOf(latestUs_);
    const uint32_t first = latest + 1 >= Columns ? latest + 1 - Columns : 0;
    uint32_t oldest = UINT32_MAX; // The first new slot with readings.
    for (unsigned i = 0; i < Columns; ++i) {
        if (oldLatest + i < Columns - 1) continue; // Before time 0.
        const uint32_t old = oldLatest + i - (Columns - 1);
        const auto &column = previous[old % Columns];
        const bool overload = previousOverloads[old % Columns], valid = !column.empty();
        if (!valid && !overload) continue;
        // The old column's time [start, end), within the readings kept, in new slots.
        const uint64_t start = uint64_t(old) * before / Columns, end = (uint64_t(old) + 1) * before / Columns;
        // Finer: only one envelope is known for the coarse column's whole time, so it is a flat step at
        // its middle over that time (thin, not a band; no slope drawn between readings never taken).
        // Its part older than the new window is dropped. Coarser: the envelopes merge.
        Range level = column;
        if (valid && spanUs() < before) level.minimum = level.maximum = column.minimum + (column.maximum - column.minimum) / 2;
        uint32_t from = slotOf(start), to = slotOf((end > start ? end : start + 1) - 1);
        if (to > latest) to = latest;
        if (from < first) from = first;
        for (uint32_t slot = from; slot <= to; ++slot) {
            const unsigned index = slot % Columns;
            if (overload) overloads_[index] = true;
            if (valid) {
                merge(columns_[index], level);
                oldest = std::min(oldest, slot);
            }
        }
    }
    any_ = oldest != UINT32_MAX || overloads_.any();
    if (!any_) latestUs_ = 0;
    // A HOLD mark with no curve left before it is dropped too (it does not come back on a longer span).
    for (auto &mark : marks_)
        if (mark && slotOf(mark - 1) <= oldest) mark = 0;
    return true;
}
bool History::column(unsigned index, uint64_t endUs, Column &output) const {
    if (!any_ || index >= Columns) return false;
    const uint32_t latest = slotOf(latestUs_), end = slotOf(endUs > latestUs_ ? endUs : latestUs_);
    if (end + index < Columns - 1) return false; // Before time 0.
    const uint32_t slot = end + index - (Columns - 1);
    // Newer than the newest reading, or older than the slots kept.
    if (slot > latest || slot + Columns <= latest) return false;
    const unsigned at = slot % Columns;
    const auto &column = columns_[at];
    const bool overload = overloads_[at];
    if (column.empty() && !overload) return false;
    output = {column, overload};
    return true;
}
bool OverloadSettle::skip(const Result &result, bool held) {
    const bool resistance = result.kind == Kind::Resistance && result.primary.quantity == Quantity::Resistance;
    unsigned range = NoRange;
    if (!resistance || !Ranges::current(result, &range)) range = NoRange;
    const bool settled = range != NoRange && range == previous_;
    previous_ = range;
    if (!resistance || held) return false;
    if (result.primary.status == DataStatus::Overload) { left_ = Skipped; return false; }
    if (!left_) return false;
    // A manual range does not hunt, and the range the last packet settled on holds: shown at once.
    if (result.range == RangeMode::Manual || settled) { left_ = 0; return false; }
    --left_;
    return true;
}
void Session::reselect() {
    resetStatistics(); // The charge stays: only a confirmed packet of another function resets it.
    settle_.clear();
    detector_.reselect(); // The old function's snapshot and window go with the selection.
    awaiting_ = false;
}
Function Session::awaited() const { return awaiting_ ? awaited_ : Function::Unknown; }
void Session::restart(Function function, uint64_t untilUs) {
    reselect();
    if (!charge_.counting(function)) charge_.interrupt(); // Another function is awaited: no interval across the change.
    awaited_ = function;
    awaitUntilUs_ = untilUs;
    awaiting_ = true;
}
bool Session::accept(const uint8_t *packet, size_t bytes, uint64_t timestampUs, bool functionPending) {
    Result candidate;
    if (!Decoder::decode(packet, bytes, candidate)) {
        charge_.interrupt(); // A reading was lost: no interval across it.
        return false; // Nothing else changes.
    }
    candidate.timestampUs = timestampUs;
    rawBytes_ = uint8_t(bytes < sizeof raw_ ? bytes : sizeof raw_);
    std::memcpy(raw_, packet, rawBytes_);
    return acceptResult(candidate, functionPending, true);
}
bool Session::acceptDecoded(Result candidate, bool functionPending) {
    rawBytes_ = 0;
    return acceptResult(candidate, functionPending, false);
}
void Session::clearReadings() {
    hold(false);
    relative_.clear();
    detector_.cancel();
    reselect();
    latest_ = shown_ = held_ = {};
    frozen_ = contextKnown_ = false;
    function_ = ~0U;
    rawBytes_ = 0;
    freshFromUs_ = 0;
    trendPaused_ = trendHoldSeen_ = false;
    liveAnchorUs_ = trendAnchorUs_ = 0;
    resetCharge();
}
bool Session::acceptResult(Result candidate, bool functionPending, bool settleResistance) {
    candidate.sequence = ++sequence_;
    const uint64_t timestampUs = candidate.timestampUs;
    latest_ = candidate;
    trendClock(timestampUs); // The DMM's own HOLD starts or ends with this packet.
    // Keep the wire result for DMM command confirmation. The rest of the session works in the
    // displayed quantity, so HOLD, REL, statistics and history see temperature, not millivolts.
    if (thermocouple_ || candidate.primary.quantity == Quantity::Temperature)
        candidate = asTemperature(candidate, temperatureSettings_, thermocouple_, mcuJunction());
    // The hold mode sees the packet in the context it settles (before HOLD's stop: a mode's cycle never
    // freezes with the display). While a function command is in flight the hold window cannot use
    // this reading. A local REL that this packet's function change clears does not apply to it.
    const auto function = Functions::identify(candidate);
    const bool known = function != Function::Unknown;
    const bool functionChanged = known && function_ != ~0U && (unsigned(function) != function_ || candidate.currentInput != functionCurrent_);
    const bool settles = (known && function == awaited_) || timestampUs >= awaitUntilUs_;
    // The charge reads the packet itself: the manual HOLD, the hold modes and the local REL only change
    // what is shown. A selection not yet confirmed is not integrated.
    charge_.observe(candidate, timestampUs, !awaiting_ || settles);
    // After a resistance overload, settling readings are skipped: nothing below sees them (display, hold
    // mode, statistics, trend). Under HOLD the settling waits, as the factory decodes nothing then.
    if (functionChanged) settle_.clear();
    if (settleResistance && settle_.skip(candidate, userHold_ || candidate.packetHold)) return true;
    shown_ = candidate;
    detector_.observe(candidate, {relative_.active() && !functionChanged, candidate.packetHold,
                                  functionPending || (awaiting_ && !settles)});
    if (held()) {
        if (!frozen_) {
            held_ = candidate;
            frozen_ = true;
        }
        return true;
    }
    frozen_ = false;
    // The context of the accumulated readings, compared only here: under HOLD nothing accumulates,
    // so a reading of another function or REL state that arrives then restarts the period on
    // resume, not while the held display still shows the old one. Function: V, mV, A, mA/uA (DC
    // or AC each), resistance, continuity, diode (kind 5 and 7 alike), capacitance.
    const bool changed = functionChanged || (contextKnown_ && candidate.peerRelative != contextPeerRelative_);
    if (changed) { relative_.clear(); resetStatistics(); }
    if (known) { function_ = unsigned(function); functionCurrent_ = candidate.currentInput; }
    contextPeerRelative_ = candidate.peerRelative; contextKnown_ = true;
    // After a selection, the first reading of the selected function (or the selector's deadline) seeds.
    if (awaiting_ && settles) awaiting_ = false;
    if (awaiting_) return true;
    // OL breaks the trend curve. The next valid reading in this context continues the statistics
    // (GitHub #218). Other invalid readings, including the "--." placeholder, are skipped.
    if (candidate.primary.status == DataStatus::Overload) history_.overload(trendTime(timestampUs));
    if (!candidate.primary.valid()) return true;
    if (trendQuantity_ != candidate.primary.quantity) { history_.reset(); trendQuantity_ = candidate.primary.quantity; }
    if (stats_.push(candidate.primary, DisplayPrefix::exponent(Resolution::of(candidate).quantum())))
        history_.push(candidate.primary.si, trendTime(timestampUs));
    return true;
}
bool Session::hold(bool enabled) {
    if (enabled && !shown_.primary.valid())
        return false;
    if (enabled) detector_.cancel(); // One HOLD at a time: the manual one ends a mode's cycle.
    userHold_ = enabled;
    trendHoldSeen_ = trendHoldSeen_ || enabled;
    if (enabled && !frozen_) {
        held_ = shown_;
        frozen_ = true;
    }
    if (!held())
        frozen_ = false;
    return true;
}
DataStatus Session::status(uint64_t nowUs, uint64_t staleAfterUs) const {
    if (!latest_.sequence)
        return DataStatus::NoData;
    if (nowUs < latest_.timestampUs || nowUs - latest_.timestampUs > staleAfterUs || latest_.timestampUs < freshFromUs_)
        return DataStatus::Stale;
    return displayed().primary.status;
}
bool Command::encode(CommandGroup group, uint8_t (&bytes)[2]) {
    static constexpr uint8_t codes[] = {0x50, 0x40, 0x80, 0x60, 0x90, 0x10, 0x22, 0x20, 0x30, 0x21};
    const unsigned index = static_cast<unsigned>(group);
    if (index >= sizeof codes)
        return false;
    bytes[0] = bytes[1] = codes[index];
    return true;
}
} // namespace openosc::dmm
