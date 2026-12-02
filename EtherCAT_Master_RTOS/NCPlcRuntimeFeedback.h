#pragma once

#include <array>
#include <cstdint>

struct NCPlcRuntimeFeedback
{
    static constexpr int FirstS = 240;
    enum Flag : unsigned
    {
        HoldSettled = 1U << 0,
        StartBoundaryReady = 1U << 1,
        GapValid = 1U << 2,
        ShortInputValid = 1U << 3
    };
    static constexpr int FlagCount = 4;

    static constexpr int FirstR = 920;
    enum Field
    {
        State = 0,
        HoldReason,
        CompletedLine,
        CompletionSequence,
        AlarmCode,
        AlarmAxis,
        AlarmCount,
        GapSource,
        GapVoltageMv,
        GapAgeUs,
        ProcessG,
        ProcessE,
        ProcessP,
        ProcessB,
        ProcessPhase,
        ProcessFlushCount,
        WordCount
    };
    enum class HoldCause : std::int32_t
    {
        None = 0,
        SingleBlock = 1,
        M00 = 2,
        M01 = 3,
        FeedHold = 4,
        Home = 5,
        Other = 6
    };

    static constexpr bool OwnsS(int point) noexcept
    {
        return point >= FirstS && point < FirstS + FlagCount;
    }
    static constexpr bool OwnsR(int point) noexcept
    {
        return point >= FirstR && point < FirstR + WordCount;
    }

    // Invalid state, no motion/short/GAP proof, no completed boundary.
    unsigned flags = 0U;
    std::array<std::int32_t, WordCount> words{
        -1, 0, 0, 0, 0, -1, 0, 0, 0, -1, 0, -1, -1, -1, -1, -1
    };
};
