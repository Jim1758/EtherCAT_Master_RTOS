#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace HmiElectrode
{
    constexpr std::uint32_t Magic = 0x31434C45U; // ELC1
    constexpr std::uint32_t ResultValid = 1U << 0U;
    constexpr std::uint32_t OrientationValid = 1U << 1U;
    constexpr std::uint32_t Simulated = 1U << 2U;
    constexpr std::uint32_t ReferenceValid = 1U << 3U;

    enum class State : std::uint32_t { None, Running, Held, Completed, Failed, Interrupted };
    enum class SaveState : std::uint32_t { None, Persisted, Failed };

    struct alignas(8) Page
    {
        std::uint32_t magic, bytes, sequence, flags;
        std::uint64_t boot, clockMs, runToken, programGeneration, sessionId, referenceRevision;
        std::uint32_t gCode, targetH;
        State state;
        SaveState saveState;
        std::uint32_t alarmCode, faultCode, hitCount, axisMask, phase, toolMask;
        double center[3], offset[3], sizeU, sizeV, errorMm, angleDegrees, zDifference;
        double reference[3], referenceDiameter;
    };

    static_assert(sizeof(Page) == 224U, "Electrode wire size.");
    static_assert(offsetof(Page, sequence) == 8U && offsetof(Page, boot) == 16U &&
        offsetof(Page, runToken) == 32U && offsetof(Page, referenceRevision) == 56U,
        "Electrode wire identity offsets.");
    static_assert(offsetof(Page, gCode) == 64U && offsetof(Page, state) == 72U &&
        offsetof(Page, saveState) == 76U && offsetof(Page, phase) == 96U &&
        offsetof(Page, toolMask) == 100U, "Electrode wire status offsets.");
    static_assert(offsetof(Page, center) == 104U && offsetof(Page, offset) == 128U &&
        offsetof(Page, sizeU) == 152U && offsetof(Page, zDifference) == 184U &&
        offsetof(Page, reference) == 192U && offsetof(Page, referenceDiameter) == 216U,
        "Electrode wire value offsets.");

    inline bool IsElectrodeCode(int code) noexcept
    {
        return code == 208 || code == 209 || code == 212;
    }

    inline bool MatchesMdiMeasurement(std::uint64_t runToken, std::uint64_t generation,
        std::uint64_t executionRun, std::uint64_t measurementCache, std::uint64_t measurementRun,
        int code, std::uint64_t sessionId, bool mdiOwner) noexcept
    {
        return runToken != 0U && generation != 0U && generation == measurementCache &&
            executionRun != 0U && executionRun == measurementRun &&
            IsElectrodeCode(code) && (sessionId == 0U || mdiOwner);
    }

    inline bool MatchesReferenceWitness(bool persisted, std::size_t rowLength, const double* liveRow,
        const double* witnessRow, const double* datum, double diameter) noexcept
    {
        if (!persisted || rowLength != 8U || !std::isfinite(diameter) || diameter <= 0.0) return false;
        for (unsigned axis = 0U; axis < 3U; ++axis)
            if (!std::isfinite(liveRow[axis]) || liveRow[axis] != witnessRow[axis] ||
                !std::isfinite(datum[axis])) return false;
        return true;
    }

    Page* Get() noexcept;
}
