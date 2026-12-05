#include "openosc/scpi/engine.hpp"
#include "openosc/data/decimal.hpp"
#include "openosc/platform/usb_trace.hpp"
#include <cstdarg>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <cmath>

namespace openosc::scpi {
bool Engine::feed(uint8_t byte, uint32_t now) {
    inputHeld_ = !parser_.feed(byte);
    if (inputHeld_) return false;
    inputAt_ = now; inputPending_ = parser_.inBlock() || byte != '\n'; return true; // An LF inside a block is data.
}
bool Engine::endMessage(uint32_t now) {
    inputHeld_ = !parser_.endMessage();
    if (inputHeld_) return false;
    inputAt_ = now; inputPending_ = false; return true;
}
void Engine::abortInput() { parser_.reset(); dropBlock(); inputPending_ = inputHeld_ = false; }
void Engine::endDecode() {
    if (decodeTicket_) backend_.decodeEnd(decodeTicket_);
    decodeTicket_ = decodeTotal_ = decodeSent_ = 0;
    decodeBinary_ = waitingDecode_ = false;
}
void Engine::endFile() {
    fileClosePending_ |= fileBinary_;
    if (stage_) releaseStage(this);
    fileBinary_ = false; fileRead_ = fileBytes_ = 0; stage_ = nullptr; stageAt_ = stageEnd_ = 0;
}
void Engine::closeFile() {
    if (!fileClosePending_) return;
    fileClosePending_ = false;
    backend_.fileClose();
}
void Engine::fillStage() {
    closeFile();
    if (!fileBinary_ || fileRead_ == fileBytes_) return;
    const size_t ready = stageEnd_ - stageAt_;
    if (ready > StageBytes / 2) return;
    // Keep any tail from a full USB packet so the same transfer can continue after a refill.
    if (ready && stageAt_) std::memmove(stage_, stage_ + stageAt_, ready);
    stageAt_ = 0;
    stageEnd_ = uint16_t(ready);
    const size_t n = backend_.fileRead(fileRead_, stage_ + ready, std::min<size_t>(fileBytes_ - fileRead_, StageBytes - ready));
    if (!n) { padding_ += fileBytes_ - fileRead_; fileRead_ = fileBytes_; errors_.push(-250); return; } // Shrunk or unreadable.
    fileRead_ += uint32_t(n);
    stageEnd_ = uint16_t(ready + n);
}
void Engine::endScreen() {
    if (screenTicket_) backend_.screenEnd(screenTicket_);
    screenTicket_ = 0;
}
void Engine::discardOutput() {
    ++generation_;
    endMeasure(); backend_.releaseFrame();
    endDecode(); endScreen(); endFile(); endWave();
    responseSize_ = responseAt_ = binaryBytes_ = binarySent_ = padding_ = screenAt_ = arbitraryAt_ = arbitraryBytes_ = 0;
    binary_ = suffix_ = waitingOperation_ = waitingReading_ = waitingWaveform_ = waitingGenerator_ = screenBinary_ = arbitraryBinary_ = false;
    completion_ = Completion::None;
}
void Engine::reset() {
    ++generation_;
    endMeasure(); abortInput(); errors_.clear(); backend_.endSession(); endDecode(); endScreen(); endFile(); endWave();
    responseSize_ = responseAt_ = binaryBytes_ = binarySent_ = padding_ = screenAt_ = arbitraryAt_ = arbitraryBytes_ = 0;
    binary_ = suffix_ = waitingOperation_ = waitingReading_ = false;
    waitingWaveform_ = waitingGenerator_ = screenBinary_ = arbitraryBinary_ = false;
    completion_ = Completion::None;
    waveStart_ = 1; waveStop_ = 0; wavePoints_ = 0; wavePeak_ = false; waveChannel_ = preambleChannels_ = 0; ese_ = sre_ = 0;
    profileKnown_ = false;
    generatorFaultsKnown_ = false; // A new session reports only the generator's stops from now on.
}
size_t Engine::unstaged() const {
    const size_t file = fileBinary_ ? fileBytes_ - fileRead_ : 0;
    const size_t peaks = waveMore() ? binaryBytes_ - binarySent_ - (waveEnd_ - waveAt_) : 0;
    const size_t bytes = file + peaks;
    return bytes + size_t(bytes && suffix_);
}
size_t Engine::available() const {
    return responseSize_ - responseAt_ + (binary_ ? (peakStream_ ? waveEnd_ - waveAt_ : binaryBytes_ - binarySent_) : 0) +
           (decodeBinary_ ? decodeTotal_ - decodeSent_ : 0) +
           (screenBinary_ ? ScreenBytes - screenAt_ : 0) + (arbitraryBinary_ ? arbitraryBytes_ - arbitraryAt_ : 0) + (fileBinary_ ? stageEnd_ - stageAt_ : 0) + padding_ + unsigned(suffix_ && !more()); // The LF only with the file's last bytes.
}
size_t Engine::read(uint8_t *output, size_t capacity) {
    if (!output || !capacity) return 0;
    size_t used = 0;
    while (used < capacity && responseAt_ < responseSize_) output[used++] = response_[responseAt_++];
    // A definite block keeps its announced length: if its source goes while it is sent, zeros complete
    // it (padding_), the LF ends it and -230 is queued; the lease goes back once, the session stays.
    // Raw points come from the pinned record here; peak pairs only from the stage fillWave() made.
    if (binary_ && used < capacity && responseAt_ == responseSize_ && binarySent_ < binaryBytes_) {
        if (peakStream_) {
            const size_t n = std::min<size_t>(waveEnd_ - waveAt_, capacity - used);
            if (n) { std::memcpy(output + used, waveStage_ + waveAt_, n); used += n; waveAt_ = uint16_t(waveAt_ + n); binarySent_ += uint32_t(n); }
        } else {
            const auto *source = backend_.frame(false);
            if (!pinned(source)) lostBlock();
            while (used < capacity && binarySent_ < binaryBytes_) {
                const auto &segment = segments_[segmentAt_];
                if (pointAt_ == segment.count) { ++segmentAt_; pointAt_ = 0; continue; }
                int16_t code = 0;
                if (!source->signedCode(scope::Channel(segment.channel), segment.first + pointAt_ * segment.stride, code)) { lostBlock(); break; }
                output[used++] = uint8_t(code + 128); ++binarySent_; ++pointAt_;
            }
        }
    }
    if (decodeBinary_ && used < capacity && responseAt_ == responseSize_) {
        const size_t want = decodeTotal_ - decodeSent_ < capacity - used ? decodeTotal_ - decodeSent_ : capacity - used;
        const size_t n = want ? backend_.decodeRead(decodeTicket_, output + used, want) : 0;
        if (want && !n) { padding_ = decodeTotal_ - decodeSent_; endDecode(); errors_.push(-230); } // Cancelled (Off, a new source).
        else {
            used += n; decodeSent_ += uint32_t(n);
            if (decodeSent_ == decodeTotal_ && decodeTicket_) { backend_.decodeEnd(decodeTicket_); decodeTicket_ = 0; }
        }
    }
    // DISP:DATA?: the leased BMP; a lease that went (expired and taken) pads the block like a lost frame.
    if (screenBinary_ && used < capacity && responseAt_ == responseSize_ && screenAt_ < ScreenBytes) {
        const size_t want = std::min<size_t>(ScreenBytes - screenAt_, capacity - used);
        const size_t n = screenTicket_ ? backend_.screenRead(screenTicket_, screenAt_, output + used, want) : 0;
        if (!n) { padding_ = ScreenBytes - screenAt_; screenAt_ = ScreenBytes; errors_.push(-230); }
        else { used += n; screenAt_ += uint32_t(n); }
        if (screenAt_ == ScreenBytes) endScreen(); // Every byte sent (or owed as padding): the buffer is free.
    }
    // SOUR:ARB:DATA?: the waveform loaded when it was asked; another one loaded meanwhile pads it.
    if (arbitraryBinary_ && used < capacity && responseAt_ == responseSize_ && arbitraryAt_ < arbitraryBytes_) {
        const size_t want = std::min<size_t>(arbitraryBytes_ - arbitraryAt_, capacity - used);
        const size_t n = backend_.arbitraryRead(arbitraryRevision_, arbitraryAt_, output + used, want);
        if (!n) { padding_ += arbitraryBytes_ - arbitraryAt_; arbitraryAt_ = arbitraryBytes_; errors_.push(-230); }
        else { used += n; arbitraryAt_ += uint32_t(n); }
    }
    if (fileBinary_ && used < capacity && responseAt_ == responseSize_ && stageAt_ < stageEnd_) { // Staged bytes only.
        const size_t n = std::min<size_t>(stageEnd_ - stageAt_, capacity - used);
        std::memcpy(output + used, stage_ + stageAt_, n); used += n; stageAt_ = uint16_t(stageAt_ + n);
    }
    while (used < capacity && padding_) { output[used++] = 0; --padding_; }
    if (used < capacity && suffix_ && !padding_ && (!binary_ || binarySent_ == binaryBytes_) && (!decodeBinary_ || decodeSent_ == decodeTotal_) &&
        (!screenBinary_ || screenAt_ == ScreenBytes) && (!arbitraryBinary_ || arbitraryAt_ == arbitraryBytes_) && fileDone()) {
        output[used++] = '\n'; suffix_ = false; binary_ = false; decodeBinary_ = false; screenBinary_ = false; arbitraryBinary_ = false;
        endFile(); endWave();
    }
    if (!available()) responseSize_ = responseAt_ = 0;
    outputAt_ = now_; return used;
}
size_t Engine::readBurst(uint8_t *output, size_t capacity) {
    const size_t used = read(output, capacity);
    if (!output || used == capacity || !waveMore()) return used;
    fillWave();
    return used + read(output + used, capacity - used);
}
bool Engine::expire(uint32_t now) {
    if (!available() && fileDone() && !waveMore()) return false;
    if (int32_t(now - outputAt_) >= 10000) { discardOutput(); errors_.push(-410); } // The output only: the session stays.
    return true;
}
void Engine::idle(uint32_t now) {
    now_ = now; // Reads stamp outputAt_ with now_ (poll() may not run here).
    const auto recent = [&](uint32_t at) { const int32_t age = int32_t(now - at); return age > -10000 && age < 10000; }; // Never set: old.
    if (expire(now) || recent(inputAt_) || recent(frameAt_) || recent(outputAt_)) return;
    if (measuring_ || waitingDecode_ || waitingWaveform_) { discardOutput(); errors_.push(-410); }
    else backend_.releaseFrame();
    preambleChannels_ = 0;
}
void Engine::yieldFrame() {
    if (!backend_.leased()) return;
    backend_.releaseFrame();
    preambleChannels_ = 0;
}
void Engine::poll(uint32_t now) {
    now_ = now;
    followParallel();
    // USB re-enumerates for the new identity. The wireless stream stays open and must still
    // complete any reply already started and dispatch commands queued behind the mode change.
    if (transport_ != Transport::Companion && profileKnown_ && profile_ != meterProfile()) {
        reset(); closeFile(); return;
    }
    profile_ = meterProfile(); profileKnown_ = true;
    // A stop the generator made by itself (DAC underrun, a setting above the clock's limit): -240 once
    // when the count moved (at most one a poll, never repeated for a stop already reported).
    const uint32_t faults = backend_.generator().faults;
    if (generatorFaultsKnown_ && faults != generatorFaults_) errors_.push(-240);
    generatorFaults_ = faults; generatorFaultsKnown_ = true;
    // The transport retries refused input when dispatch makes room in the queue.
    if (inputHeld_ && parser_.holding()) inputAt_ = now;
    if (inputPending_ && int32_t(now - inputAt_) >= 3000) { // A block cut short (or after #0) too: its stage goes.
        errors_.push(parser_.inBlock() ? -161 : -102);
        abortInput();
    }
    fillStage(); // The next file bytes, here in the foreground.
    fillWave();  // And the next peak pairs.
    if (expire(now)) return;
    if (waitingDecode_) { // The CSV's size, a bounded slice a pass; then the definite block's header.
        const int known = backend_.decodeMeasure(decodeTicket_, decodeTotal_);
        if (!known && int32_t(now - deadline_) < 0) return;
        waitingDecode_ = false;
        if (known != 1) { endDecode(); error(-230, true); return; }
        char count[16]; std::snprintf(count, sizeof count, "%lu", (unsigned long)decodeTotal_);
        reply("#%u%s", unsigned(std::strlen(count)), count);
        decodeSent_ = 0; decodeBinary_ = true;
        if (!decodeTotal_) { backend_.decodeEnd(decodeTicket_); decodeTicket_ = 0; }
        return;
    }
    if (measuring_) { stepMeasure(); return; }
    if (waitingWaveform_) {
        Command command; std::snprintf(command.header,sizeof command.header,"WAV:%s",pendingWave_);
        command.query = true; waveformCommand(command); return;
    }
    if (waitingGenerator_) {
        const auto status = backend_.generator().status;
        if (status == DataStatus::Busy && int32_t(now - generatorDeadline_) < 0) return;
        waitingGenerator_ = false;
        if (status == DataStatus::Busy || status == DataStatus::Timeout || status == DataStatus::HardwareError) errors_.push(-240);
    }
    if (waitingOperation_) {
        if (backend_.busy() && int32_t(now - deadline_) < 0) return;
        waitingOperation_ = false;
        if (backend_.busy() || backend_.operationStatus() != DataStatus::Ok) errors_.push(-200);
    }
    if (waitingReading_) {
        if (backend_.meter().sequence == readingSequence_ && int32_t(now - deadline_) < 0) return;
        waitingReading_ = false;
        if (backend_.meter().sequence == readingSequence_) error(-230, true);
        else meterReading(false);
        return;
    }
    if (completion_ != Completion::None) {
        const bool pending = backend_.busy() || backend_.generator().status == DataStatus::Busy || (scopeRuns() && !backend_.held() &&
            backend_.scopeRequest().trigger.mode == scope::TriggerMode::Single);
        if (pending && int32_t(now - deadline_) < 0) return;
        const auto action = completion_; completion_ = Completion::None;
        if (pending) { error(-230,action == Completion::Query); if (available()) return; }
        else if (action == Completion::Query) { reply("1"); return; }
        else if (action == Completion::Event) errors_.complete();
    }
    if (uint32_t(now - frameAt_) >= 10000) { backend_.releaseFrame(); preambleChannels_ = 0; }
    Command command;
    if (parser_.take(command)) dispatch(command);
}
int16_t Engine::blockBegin(const Command &c, uint32_t bytes) {
    // upload_ is held from uploadBegin to the dispatch of its command, and nothing comes in between: the
    // parser holds this session's next block until that command is taken, and USB input does not run inside
    // its FAT write (InstrumentUsb::poll holds polling_). Kept because blockByte routes by upload_: no other
    // block's bytes may ever reach the upload's stage.
    if (upload_) return Wait;
    if (Header::matches(c.header, "MMEMory:UPLoad:DATA")) return uploadBegin(c, bytes);
    if (Header::matches(c.header, "SOURce:ARBitrary:DATA")) return arbitraryBegin(c, bytes);
    return -168;
}
void Engine::dispatch(const Command &c) {
    uint32_t head; std::memcpy(&head, c.header, sizeof head);
    usbtrace::mark(usbtrace::Tag::Command, head);
    if (c.error) { error(c.error, c.query); return; }
    if (c.block) { if (!uploadCommand(c)) arbitraryCommand(c); return; } // Only MMEM:UPL:DATA and SOUR:ARB:DATA take a block (blockBegin).
    char extensionReply[ReplyBytes]{};
    int16_t extensionError = 0;
    if (backend_.extension(c, extensionReply, sizeof extensionReply, extensionError)) {
        if (extensionError) error(extensionError, c.query && !extensionReply[0]);
        if (extensionReply[0]) reply("%s", extensionReply);
        return;
    }
    if (settingsCommand(c)) return; // The path is an argument to both the query and the write.
    const bool queryArgument = Header::matches(c.header, "WAVeform:MEASure") || Header::matches(c.header, "WAVeform:ENVelope") ||
                               Header::matches(c.header, "WAVeform:VIEW") ||
                               Header::matches(c.header, "MMEMory:CATalog") ||
                               Header::matches(c.header, "MMEMory:DATA") ||
                               Header::matches(c.header, "DECode:LIN:LENGth");
    if (c.query && *c.argument && !queryArgument && !menuQuery(c.header)) { error(-108,true); return; }
    if (common(c) || systemCommand(c) || uploadCommand(c) || generatorCommand(c) || decodeCommand(c) ||
        analysisDataCommand(c) || menuCommand(c)) return;
    if (meterPrefixed(c)) return;
    if (!parallelLatched_) {
        if (backend_.multimeter() ? meterCommand(c) : scopeStateCommand(c) || scopeCommand(c)) return;
    } else {
        // Parallel: SYST:DMM:... and the scope's commands in either profile. An unprefixed DMM profile
        // command only in the DMM profile, before the scope's (AUTO is the DMM's there, AUToscale's
        // short form in the scope profile); DMM: names it in both.
        if (meterSystemCommand(c) || (meterProfile() && meterProfileCommand(c)) || scopeStateCommand(c) || scopeCommand(c)) return;
    }
    error(-113, c.query);
}
void Engine::followParallel() {
    const bool on = backend_.parallel();
    if (on && !parallelLatched_) parallelMeter_ = profileKnown_ ? profile_ : backend_.multimeter();
    parallelLatched_ = on;
}
void Engine::reply(const char *format, ...) {
    const size_t offset = scopeReply_ ? scopeReply_->size : 0;
    const size_t space = (scopeReply_ ? sizeof response_ : ReplyBytes) - offset;
    va_list args; va_start(args, format);
    const int length = std::vsnprintf(response_ + offset, space, format, args); va_end(args);
    if (scopeReply_) {
        if (length <= 0 || size_t(length) >= space) scopeReply_->failed = true;
        else {
            scopeReply_->size += size_t(length);
            response_[scopeReply_->size++] = '|';
        }
        return;
    }
    if (length < 0 || size_t(length) >= ReplyBytes - 1) { errors_.push(-200); return; }
    responseSize_ = size_t(length); responseAt_ = 0; binary_ = false; suffix_ = true; outputAt_ = now_;
}
void Engine::number(double value) {
    char text[56];
    if (Decimal::number(value,text,sizeof text)) reply("%s",text); else error(-230,true);
}
void Engine::error(int16_t code, bool query) {
    if (!scopeReply_ || code != -230) errors_.push(code);
    if (query) reply("NAN");
}
bool Engine::argument(const Command &c, double &value, Header::Unit unit) {
    if (!*c.argument) { error(-109, c.query); return false; }
    if (!Header::number(c.argument, value, unit)) { error(-104, c.query); return false; }
    return true;
}
bool Engine::boolean(const Command &c, bool &value) {
    if (!Header::boolean(c.argument, value)) { error(*c.argument ? -224 : -109, c.query); return false; }
    return true;
}
bool Engine::apply(const ScopeRequest &request, bool level) {
    backend_.releaseFrame();
    preambleChannels_ = 0;
    if (!(level ? backend_.setTrigger(request) : backend_.configureScope(request))) { error(-222); return false; }
    return true;
}
const scope::FrameView *Engine::frame(bool refresh) {
    const auto *value = backend_.frame(refresh); frameAt_ = now_;
    return value && value->valid() ? value : nullptr;
}
void Engine::waitOperation() { waitingOperation_ = backend_.busy(); deadline_ = now_ + OperationMs; }
void Engine::waitGenerator() {
    waitingGenerator_ = backend_.generator().status == DataStatus::Busy; generatorDeadline_ = now_ + GeneratorMs;
}
uint8_t Engine::statusByte() const {
    const uint8_t base = (available() || more() ? 16 : 0) | (!errors_.empty() ? 4 : 0) | ((errors_.event() & ese_) ? 32 : 0);
    return base | ((base & sre_) ? 64 : 0);
}
} // namespace openosc::scpi
