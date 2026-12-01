#pragma once

#include "EDMExecutionFeedbackChannel.h"

// A copy of one exchange outcome. Only failed process-data cycles are published.
// None and an unavailable snapshot provide no evidence about transmission.
struct EtherCatPdoExchangeTrace
{
    enum class Stage : unsigned {
        None, Arguments, FrameLength, OutputBegin, OutputFinalize, ProbeSeal,
        NicSend, Receive, QueueStopped, ResponseWkc, Injected, LrwFallback
    };
    Stage stage = Stage::None;
    unsigned detail = 0U, attempts = 0U;
    int rxLength = 0;
    bool txAccepted = false, cleanEmpty = false;
    unsigned nicOutcome = ~0U, nicError = 0U;
    // Missing evidence on a receive-deadline check only (zero elsewhere):
    // TX receipt, runtime eligibility, clock/deadline, observed NIC call,
    // exclusively empty receipts, clean wait, and bounded receive-call time.
    unsigned missProofFlags = 0U;
    int lrw = 0, expectedLrw = 0, dcWkc = 0;
};

inline const char* EtherCatPdoExchangeStageName(EtherCatPdoExchangeTrace::Stage stage) noexcept
{
    using Stage = EtherCatPdoExchangeTrace::Stage;
    switch (stage) {
    case Stage::Arguments: return "ARGUMENTS";
    case Stage::FrameLength: return "FRAME_LENGTH";
    case Stage::OutputBegin: return "OUTPUT_BEGIN";
    case Stage::OutputFinalize: return "OUTPUT_FINALIZE";
    case Stage::ProbeSeal: return "PROBE_SEAL";
    case Stage::NicSend: return "NIC_SEND";
    case Stage::Receive: return "RECEIVE";
    case Stage::QueueStopped: return "QUEUE_STOPPED";
    case Stage::ResponseWkc: return "RESPONSE_WKC";
    case Stage::Injected: return "DIAGNOSTIC_INJECTION";
    case Stage::LrwFallback: return "LRW_FALLBACK";
    default: return "UNOBSERVED";
    }
}

// Written by the PDO owner only. Slots are keyed by the motion tick, which
// increments after the wire call. A collision can discard, never relabel, data.
class EtherCatPdoExchangeHistory
{
public:
    void RecordInvalid(std::uint64_t tick, EtherCatPdoExchangeTrace trace,
        int lrw, int expectedLrw, int dcWkc, bool combined, bool injected) noexcept
    {
        using Stage = EtherCatPdoExchangeTrace::Stage;
        if (injected || !combined) {
            trace = EtherCatPdoExchangeTrace{};
            trace.stage = injected ? Stage::Injected : Stage::LrwFallback;
        } else if (lrw >= 0 && trace.stage == Stage::None) {
            trace.stage = Stage::ResponseWkc;
        }
        trace.lrw = lrw;
        trace.expectedLrw = expectedLrw;
        trace.dcWkc = dcWkc;
        (void)slots_[tick % SlotCount].Publish(Sample{tick, trace});
    }

    bool Read(std::uint64_t tick, EtherCatPdoExchangeTrace& trace) const noexcept
    {
        Sample sample{};
        if (!tick || !slots_[tick % SlotCount].Read(sample).Ready() || sample.tick != tick) {
            trace = EtherCatPdoExchangeTrace{};
            return false;
        }
        trace = sample.trace;
        return true;
    }
private:
    struct Sample { std::uint64_t tick = 0ULL; EtherCatPdoExchangeTrace trace{}; };
    static constexpr unsigned SlotCount = 128U;
    std::array<EDM53::Channel<Sample>, SlotCount> slots_{};
};

bool TryReadEtherCatPdoExchangeTrace(std::uint64_t tick, EtherCatPdoExchangeTrace& trace) noexcept;
