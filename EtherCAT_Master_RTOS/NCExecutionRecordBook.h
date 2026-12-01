#pragma once

#include "NCExecutionRecordWire.h"
#include <cstddef>
#include <cstdint>
#include <limits>

// Owned by the supervisory NC thread. The recorder never writes motion, PLC or alarm state.
// Occurrences are distinct even when a loop, macro or subprogram executes the same source line.
class NCExecutionRecordBook
{
    using WireEvent = NCExecutionRecordWire::Event;
    using Result = NCExecutionRecordWire::Status;

public:
    using Stamp = NCExecutionRecordWire::Stamp;

    void BeginRun(const char* program, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        namespace W = NCExecutionRecordWire;
        if (run_.runId) EndRun(W::Interrupted, 0, at);
        run_ = NewEvent(W::RunStart, at);
        run_.runId = Next(runSerial_);
        W::SetText(run_.program, sizeof(run_.program), program, run_.flags);
        runHold_ = HoldClock{};
        held_ = false;
        blockSerial_ = rangeSerial_ = topRange_ = 0;
        Emit(run_);
    }

    void EndRun(Result status, int alarm = 0, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        namespace W = NCExecutionRecordWire;
        if (!run_.runId) return;
        for (auto& block : blocks_) {
            if (!block.event.blockId) continue;
            if (status == W::Completed) block.event.flags |= W::Incomplete;
            EndBlock(block.event.blockId, status == W::Completed ? W::Interrupted : status, alarm, false, at);
        }
        while (topRange_) {
            Range* range = FindRange(topRange_);
            if (!range) break;
            topRange_ = range->event.parentRangeInstance;
            range->event.flags |= W::Incomplete;
            FinishRange(*range, status == W::Completed ? W::Unmatched : status, alarm, at);
        }
        run_.kind = W::RunEnd;
        Finish(run_, runHold_, status, alarm, at);
        Emit(run_);
        run_.runId = 0;
        held_ = false;
    }

    std::uint64_t BeginBlock(int g, int line, const char* text, int e = -1,
        Stamp at = NCExecutionRecordWire::Now(), const char* sourceProgram = nullptr) noexcept
    {
        return BeginMember(g, line, text, e, at, sourceProgram, true);
    }

    bool HasOpenRange() const noexcept { return topRange_ != 0; }

    // A queued positioning move can outlive the closing marker. It extends the
    // range's elapsed time without adding a machining block to the operator's report.
    std::uint64_t BeginRangeMember(int line, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        return HasOpenRange() ? BeginMember(-1, line, nullptr, -1, at, nullptr, false) : 0;
    }

private:
    std::uint64_t BeginMember(int g, int line, const char* text, int e, Stamp at,
        const char* sourceProgram, bool machining) noexcept
    {
        namespace W = NCExecutionRecordWire;
        if (!run_.runId) return 0;
        Block* slot = nullptr;
        for (auto& b : blocks_) if (!b.event.blockId) { slot = &b; break; }
        if (!slot) {
            Issue(0, line, "Block record capacity exceeded", at);
            return 0;
        }
        slot->event = ChildEvent(W::BlockStart, at);
        slot->hold = HoldClock{};
        slot->machining = machining;
        slot->event.blockId = Next(blockSerial_);
        slot->event.gCode = g;
        slot->event.sourceLine = line;
        slot->event.firstE = slot->event.lastE = e;
        slot->event.rangeInstance = topRange_;
        if (sourceProgram && *sourceProgram)
            W::SetText(slot->event.program, sizeof(slot->event.program), sourceProgram, slot->event.flags);
        W::SetText(slot->event.text, sizeof(slot->event.text), text, slot->event.flags);
        if (held_) slot->hold.Begin(at);
        bool first = true;
        ForAncestors(topRange_, [&](Range& r) {
            if (first) { slot->event.rangeId = r.event.rangeId; first = false; }
            ++r.pendingBlocks;
            if (machining) ++r.event.blockCount;
        });
        if (machining) {
            ++run_.blockCount;
            Emit(slot->event);
        }
        return slot->event.blockId;
    }

public:
    void ChangeE(std::uint64_t id, int e, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        namespace W = NCExecutionRecordWire;
        Block* b = FindBlock(id);
        if (!b || !b->machining || e < 0 || e == b->event.lastE) return;
        if (b->event.firstE < 0) b->event.firstE = e;
        b->event.lastE = e;
        WireEvent event = b->event;
        event.kind = W::EChanged;
        SetEnd(event, at);
        Emit(event);
    }

    void SetFlushCounts(std::uint64_t id, std::uint64_t periodic, std::uint64_t forced,
        Stamp = NCExecutionRecordWire::Now()) noexcept
    {
        Block* b = FindBlock(id);
        if (!b || !b->machining) return;
        // Re-reading a receipt must not earn credit again. A regression has no known delta.
        if (periodic < b->event.periodicFlushes || forced < b->event.forcedFlushes) {
            FlagIncomplete(*b);
            return;
        }
        const auto dp = periodic - b->event.periodicFlushes;
        const auto df = forced - b->event.forcedFlushes;
        if (!dp && !df) return;
        b->event.periodicFlushes = periodic;
        b->event.forcedFlushes = forced;
        AddCounts(run_, dp, df);
        ForAncestors(b->event.rangeInstance, [&](Range& r) { AddCounts(r.event, dp, df); });
    }

    void MarkBlockIncomplete(std::uint64_t id, Stamp = NCExecutionRecordWire::Now()) noexcept
    {
        if (Block* b = FindBlock(id)) FlagIncomplete(*b);
    }

    void EndBlock(std::uint64_t id, Result result, int alarm = 0, bool unqualified = false,
        Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        namespace W = NCExecutionRecordWire;
        Block* b = FindBlock(id);
        if (!b) return;
        b->event.kind = W::BlockEnd;
        b->event.endLine = b->event.sourceLine;
        if (unqualified) b->event.flags |= W::Unqualified;
        Finish(b->event, b->hold, result, alarm, at);
        if (b->machining) Emit(b->event);
        const auto memberFlags = b->event.flags & (W::Incomplete | W::ClockUnavailable);
        run_.flags |= memberFlags;
        std::uint64_t ancestor = b->event.rangeInstance;
        b->event.blockId = 0;
        while (Range* r = FindRange(ancestor)) {
            ancestor = r->event.parentRangeInstance;
            r->event.flags |= memberFlags;
            r->lastMemberEnd = Later(r->lastMemberEnd, at);
            if (result != W::Completed && r->memberStatus == W::Completed) {
                r->memberStatus = result;
                r->memberAlarm = alarm;
            }
            if (r->pendingBlocks) --r->pendingBlocks;
            if (r->closed && !r->pendingBlocks) {
                FinishRange(*r, r->memberStatus, r->memberAlarm, Later(r->closeStamp, r->lastMemberEnd));
            }
        }
    }

    void SetHold(bool held, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        if (!run_.runId || held_ == held) return;
        held_ = held;
        const auto update = [held, at](WireEvent& e, HoldClock& h) {
            if (held) h.Begin(at); else h.End(e, at);
        };
        update(run_, runHold_);
        for (auto& b : blocks_) if (b.event.blockId) update(b.event, b.hold);
        for (auto& r : ranges_) if (r.event.rangeInstance) update(r.event, r.hold);
    }

    bool OpenRange(int id, int line, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        namespace W = NCExecutionRecordWire;
        if (!run_.runId) return false;
        bool duplicate = false;
        unsigned depth = 0;
        ForAncestors(topRange_, [&](Range& r) { ++depth; duplicate |= r.event.rangeId == id; });
        if (id < 1 || id > 9999 || duplicate || depth >= MaxDepth) {
            Issue(id, line, duplicate ? "Range already open" : depth >= MaxDepth ?
                  "Range nesting limit exceeded" : "Range ID out of bounds", at);
            return false;
        }
        for (auto& r : ranges_) {
            if (r.event.rangeInstance) continue;
            r = Range{};
            r.event = ChildEvent(W::RangeStart, at);
            r.event.rangeInstance = Next(rangeSerial_);
            r.event.parentRangeInstance = topRange_;
            r.event.rangeId = id;
            r.event.sourceLine = line;
            topRange_ = r.event.rangeInstance;
            if (held_) r.hold.Begin(at);
            Emit(r.event);
            return true;
        }
        Issue(id, line, "Range record capacity exceeded", at);
        return false;
    }

    bool CloseRange(int id, int line, Stamp at = NCExecutionRecordWire::Now()) noexcept
    {
        Range* r = FindRange(topRange_);
        if (!r || r->event.rangeId != id) {
            if (run_.runId) Issue(id, line, "No matching innermost open range", at);
            return false;
        }
        topRange_ = r->event.parentRangeInstance;
        r->event.endLine = line;
        r->closed = true;
        r->closeStamp = at;
        if (!r->pendingBlocks) FinishRange(*r, r->memberStatus, r->memberAlarm, Later(at, r->lastMemberEnd));
        return true;
    }

private:
    struct HoldClock {
        std::uint64_t since = 0;
        bool active = false;
        void Begin(Stamp at) noexcept { if (!active) { since = at.monoUs; active = true; } }
        void End(WireEvent& event, Stamp at) noexcept {
            if (!active) return;
            if (since && at.monoUs >= since) event.holdUs += at.monoUs - since;
            else event.flags |= NCExecutionRecordWire::ClockUnavailable;
            active = false;
        }
    };
    struct Block { WireEvent event{}; HoldClock hold{}; bool machining = false; };
    struct Range {
        WireEvent event{}; HoldClock hold{}; Stamp closeStamp{}, lastMemberEnd{};
        unsigned pendingBlocks = 0;
        Result memberStatus = NCExecutionRecordWire::Completed;
        int memberAlarm = 0;
        bool closed = false;
    };
    static constexpr unsigned MaxDepth = 16;
    // Same number of in-flight blocks as the NC lifecycle ledger.
    Block blocks_[256]{};
    Range ranges_[32]{};
    WireEvent run_{};
    HoldClock runHold_{};
    bool held_ = false;
    std::uint64_t runSerial_ = 0, blockSerial_ = 0, rangeSerial_ = 0, topRange_ = 0;

    static Stamp Later(Stamp a, Stamp b) noexcept { return a.monoUs >= b.monoUs ? a : b; }
    static std::uint64_t Next(std::uint64_t& sequence) noexcept {
        if (++sequence == 0) ++sequence;
        return sequence;
    }
    static WireEvent NewEvent(unsigned kind, Stamp at) noexcept {
        WireEvent event{};
        event.kind = kind;
        event.rangeId = event.gCode = event.sourceLine = event.endLine = -1;
        event.firstE = event.lastE = -1;
        event.startMonoUs = at.monoUs;
        event.startUtcMs = at.utcMs;
        if (!at.monoUs || !at.utcMs) event.flags |= NCExecutionRecordWire::ClockUnavailable;
        return event;
    }
    WireEvent ChildEvent(unsigned kind, Stamp at) const noexcept {
        WireEvent event = NewEvent(kind, at);
        event.runId = run_.runId;
        NCExecutionRecordWire::SetText(event.program, sizeof(event.program), run_.program, event.flags);
        event.flags |= run_.flags & NCExecutionRecordWire::TextTruncated;
        return event;
    }
    static void SetEnd(WireEvent& event, Stamp at) noexcept {
        // Do not manufacture an endpoint if the time source is unavailable.
        if (!at.monoUs || !at.utcMs || at.monoUs < event.startMonoUs)
            event.flags |= NCExecutionRecordWire::ClockUnavailable;
        event.endMonoUs = at.monoUs;
        event.endUtcMs = at.utcMs;
    }
    static void Finish(WireEvent& event, HoldClock& hold, Result result, int alarm, Stamp at) noexcept {
        SetEnd(event, at);
        hold.End(event, at);
        if (event.startMonoUs && at.monoUs >= event.startMonoUs &&
            event.holdUs > at.monoUs - event.startMonoUs) {
            event.holdUs = at.monoUs - event.startMonoUs;
            event.flags |= NCExecutionRecordWire::Incomplete;
        }
        event.status = result;
        event.alarm = alarm;
    }
    void Emit(WireEvent& event) noexcept {
        if (!NCExecutionRecordWire::Publish(event)) {
            run_.flags |= NCExecutionRecordWire::Incomplete;
            event.flags |= NCExecutionRecordWire::Incomplete;
        }
    }
    void FinishRange(Range& r, Result result, int alarm, Stamp at) noexcept {
        r.event.kind = NCExecutionRecordWire::RangeEnd;
        Finish(r.event, r.hold, result, alarm, at);
        run_.flags |= r.event.flags & (NCExecutionRecordWire::ClockUnavailable | NCExecutionRecordWire::Incomplete);
        Emit(r.event);
        const auto flags = r.event.flags & (NCExecutionRecordWire::ClockUnavailable | NCExecutionRecordWire::Incomplete);
        ForAncestors(r.event.parentRangeInstance, [flags](Range& parent) { parent.event.flags |= flags; });
        r.event.rangeInstance = 0;
    }
    static void AddCounts(WireEvent& e, std::uint64_t p, std::uint64_t f) noexcept {
        const auto maximum = (std::numeric_limits<std::uint64_t>::max)();
        if (p > maximum - e.periodicFlushes || f > maximum - e.forcedFlushes) {
            e.flags |= NCExecutionRecordWire::Incomplete;
            return;
        }
        e.periodicFlushes += p;
        e.forcedFlushes += f;
    }
    Block* FindBlock(std::uint64_t id) noexcept {
        if (id) for (auto& b : blocks_) if (b.event.blockId == id) return &b;
        return nullptr;
    }
    Range* FindRange(std::uint64_t id) noexcept {
        if (id) for (auto& r : ranges_) if (r.event.rangeInstance == id) return &r;
        return nullptr;
    }
    template<class Function> void ForAncestors(std::uint64_t id, Function fn) noexcept {
        while (Range* r = FindRange(id)) { fn(*r); id = r->event.parentRangeInstance; }
    }
    void FlagIncomplete(Block& b) noexcept {
        b.event.flags |= NCExecutionRecordWire::Incomplete;
        run_.flags |= NCExecutionRecordWire::Incomplete;
        ForAncestors(b.event.rangeInstance, [](Range& r) { r.event.flags |= NCExecutionRecordWire::Incomplete; });
    }
    void Issue(int id, int line, const char* message, Stamp at) noexcept {
        namespace W = NCExecutionRecordWire;
        run_.flags |= W::Incomplete;
        ForAncestors(topRange_, [](Range& r) { r.event.flags |= W::Incomplete; });
        WireEvent e = ChildEvent(W::RangeError, at);
        e.rangeId = id;
        e.parentRangeInstance = topRange_;
        e.sourceLine = e.endLine = line;
        e.flags |= W::Incomplete;
        e.status = W::Unmatched;
        SetEnd(e, at);
        W::SetText(e.text, sizeof(e.text), message, e.flags);
        Emit(e);
    }
};
