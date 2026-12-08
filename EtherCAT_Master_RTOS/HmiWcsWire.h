#pragma once

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <type_traits>

namespace HmiWcs
{
    constexpr std::uint32_t Magic = 0x31534357U; // WCS1, little endian.
    constexpr std::uint32_t Version = 1U;
    constexpr std::uint32_t AxisBits = 0xffU;
    constexpr std::uint32_t MaximumRequestAgeMs = 1500U;
    constexpr std::size_t AxisCount = 8U;
    constexpr std::size_t WcsCount = 60U;
    constexpr std::uint32_t WorkpieceMagic = 0x314b5257U; // WRK1, little endian.
    constexpr std::size_t WorkpieceCount = 100U;
    constexpr std::size_t WorkpieceFieldCount = 6U;
    constexpr std::int32_t WorkpieceTargetBase = 1000;
    constexpr std::uint32_t WorkpieceFieldBits = 0x3fU;
    constexpr std::uint32_t WorkpieceAngleBits = 0x38U;
    constexpr std::uint32_t ElectrodeOffsetMagic = 0x31464f48U; // HOF1, little endian.
    constexpr std::size_t ElectrodeOffsetCount = 100U;
    constexpr std::int32_t ElectrodeOffsetTargetBase = 2000;

    enum class State : std::int32_t { Idle = 0, Request = 1, Completed = 2 };
    enum class Kind : std::int32_t { ApplyAndSave = 1, RetrySave = 2 };
    enum class Result : std::uint32_t
    {
        None = 0, Success = 1, Invalid = 2, NotIdle = 3, Stale = 4,
        Unsupported = 5, Conflict = 6, SaveFailed = 7
    };
    enum StatusFlags : std::uint32_t { Applied = 1U, Saved = 2U, Writable = 4U };
    enum ConfirmFlags : std::uint32_t { ConfirmExt = 1U, ConfirmG959 = 2U };

    // The HMI publishes requestState last, under the existing NC command lease.
    // All status and table fields are published by the NC owner under sequence.
    struct alignas(8) Request
    {
        std::uint64_t requestId;
        std::uint64_t expectedBoot;
        std::uint64_t expectedRevision;
        std::int32_t expectedMode;
        std::int32_t expectedNcState;
        std::int32_t expectedCurrentWcs;
        std::int32_t expectedUnit;
        std::int32_t kind;
        std::int32_t targetCode; // EXT=0, native WCS G-code, 1000+W, or 2000+H.
        std::uint32_t axisMask;
        std::uint32_t rotaryMask;
        std::uint32_t confirmation;
        std::uint32_t issuedAtMs; // Low QPC milliseconds from the final coherent status read.
        double targets[AxisCount]; // Native mm or degrees, independent of display units.
        std::uint64_t priorApplyRequestId;
    };

    struct alignas(8) Page
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::uint32_t sequence;
        std::uint64_t boot;
        std::uint32_t heartbeat; // Low QPC milliseconds.
        std::uint32_t result;
        std::uint64_t replyId;
        std::uint64_t currentRevision;
        std::int32_t mode;
        std::int32_t ncState;
        std::int32_t currentWcs;
        std::int32_t unit;
        std::uint32_t statusFlags;
        std::uint32_t axisExists;
        std::uint32_t rotary;
        std::uint32_t captureMask;
        std::int32_t requestState;
        std::uint32_t reserved; // WRK1 when this publisher owns a WorkpieceTail, otherwise zero.
        Request request;
        double capture[AxisCount];
        double ext[AxisCount];
        double wcs[WcsCount][AxisCount];
    };

    struct alignas(8) WorkpieceTail
    {
        std::uint32_t magic;
        std::uint32_t bytes;
        std::int32_t activeW; // Interpreter G168 W, or 0 while G169 is in effect.
        std::uint32_t reserved;
        double rows[WorkpieceCount][WorkpieceFieldCount]; // Native XYZ mm, IJK degrees.
    };

    struct alignas(8) ExtendedPage
    {
        Page prefix;
        WorkpieceTail workpiece;
    };

    // Read-only HMI companion. A previous HMI may keep an old, smaller WCS
    // object open across a core restart. This companion has its own name.
    struct alignas(8) WorkpiecePage
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::uint32_t sequence;
        std::uint64_t boot;
        std::uint64_t revision;
        std::int32_t activeW;
        std::uint32_t reserved;
        double rows[WorkpieceCount][WorkpieceFieldCount]; // Native XYZ mm, IJK degrees.
    };

    // Published alongside the primary WCS sequence. Edits still use Page::request.
    struct alignas(8) ElectrodeOffsetPage
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::uint32_t sequence;
        std::uint64_t boot;
        std::uint64_t revision;
        std::int32_t activeH; // H1-H100 while G43/G44 is in effect, otherwise 0.
        std::uint32_t reserved;
        double rows[ElectrodeOffsetCount][AxisCount]; // Native mm or degrees.
    };

    struct SaveRetry
    {
        std::uint64_t appliedRequestId = 0U;
        std::uint64_t appliedRevision = 0U;
        std::int32_t targetCode = -1;
    };

    static_assert(std::is_standard_layout<Page>::value && std::is_trivially_copyable<Page>::value,
        "WCS setup page must be a plain wire record.");
    static_assert(sizeof(Page) == 4192U && alignof(Page) == 8U && sizeof(Request) == 136U,
        "WCS setup wire size/alignment.");
    static_assert(offsetof(Page, sequence) == 12U && offsetof(Page, boot) == 16U &&
        offsetof(Page, heartbeat) == 24U && offsetof(Page, result) == 28U &&
        offsetof(Page, replyId) == 32U && offsetof(Page, currentRevision) == 40U &&
        offsetof(Page, mode) == 48U && offsetof(Page, ncState) == 52U &&
        offsetof(Page, currentWcs) == 56U && offsetof(Page, unit) == 60U &&
        offsetof(Page, statusFlags) == 64U && offsetof(Page, axisExists) == 68U &&
        offsetof(Page, rotary) == 72U && offsetof(Page, captureMask) == 76U &&
        offsetof(Page, requestState) == 80U && offsetof(Page, reserved) == 84U &&
        offsetof(Page, request) == 88U &&
        offsetof(Page, capture) == 224U && offsetof(Page, ext) == 288U &&
        offsetof(Page, wcs) == 352U, "WCS setup wire page offsets.");
    static_assert(offsetof(Request, requestId) == 0U && offsetof(Request, expectedBoot) == 8U &&
        offsetof(Request, expectedRevision) == 16U && offsetof(Request, expectedMode) == 24U &&
        offsetof(Request, expectedNcState) == 28U && offsetof(Request, expectedCurrentWcs) == 32U &&
        offsetof(Request, expectedUnit) == 36U && offsetof(Request, kind) == 40U &&
        offsetof(Request, targetCode) == 44U && offsetof(Request, axisMask) == 48U &&
        offsetof(Request, rotaryMask) == 52U && offsetof(Request, confirmation) == 56U &&
        offsetof(Request, issuedAtMs) == 60U && offsetof(Request, targets) == 64U &&
        offsetof(Request, priorApplyRequestId) == 128U, "WCS setup wire request offsets.");
    static_assert(std::is_standard_layout<ExtendedPage>::value &&
        std::is_trivially_copyable<ExtendedPage>::value && alignof(ExtendedPage) == 8U &&
        sizeof(ExtendedPage) == 9008U && sizeof(WorkpieceTail) == 4816U,
        "Workpiece setup wire size/alignment.");
    static_assert(offsetof(ExtendedPage, prefix) == 0U && offsetof(ExtendedPage, workpiece) == 4192U &&
        offsetof(WorkpieceTail, magic) == 0U && offsetof(WorkpieceTail, bytes) == 4U &&
        offsetof(WorkpieceTail, activeW) == 8U && offsetof(WorkpieceTail, reserved) == 12U &&
        offsetof(WorkpieceTail, rows) == 16U, "Workpiece setup tail offsets.");
    static_assert(std::is_standard_layout<WorkpiecePage>::value &&
        std::is_trivially_copyable<WorkpiecePage>::value && alignof(WorkpiecePage) == 8U &&
        sizeof(WorkpiecePage) == 4840U, "Workpiece companion wire size/alignment.");
    static_assert(offsetof(WorkpiecePage, magic) == 0U && offsetof(WorkpiecePage, version) == 4U &&
        offsetof(WorkpiecePage, bytes) == 8U && offsetof(WorkpiecePage, sequence) == 12U &&
        offsetof(WorkpiecePage, boot) == 16U && offsetof(WorkpiecePage, revision) == 24U &&
        offsetof(WorkpiecePage, activeW) == 32U && offsetof(WorkpiecePage, reserved) == 36U &&
        offsetof(WorkpiecePage, rows) == 40U, "Workpiece companion wire offsets.");
    static_assert(std::is_standard_layout<ElectrodeOffsetPage>::value &&
        std::is_trivially_copyable<ElectrodeOffsetPage>::value && alignof(ElectrodeOffsetPage) == 8U &&
        sizeof(ElectrodeOffsetPage) == 6440U, "Electrode offset companion wire size/alignment.");
    static_assert(offsetof(ElectrodeOffsetPage, magic) == 0U && offsetof(ElectrodeOffsetPage, version) == 4U &&
        offsetof(ElectrodeOffsetPage, bytes) == 8U && offsetof(ElectrodeOffsetPage, sequence) == 12U &&
        offsetof(ElectrodeOffsetPage, boot) == 16U && offsetof(ElectrodeOffsetPage, revision) == 24U &&
        offsetof(ElectrodeOffsetPage, activeH) == 32U && offsetof(ElectrodeOffsetPage, reserved) == 36U &&
        offsetof(ElectrodeOffsetPage, rows) == 40U, "Electrode offset companion wire offsets.");

    inline bool IsWorkpieceCode(std::int32_t code) noexcept
    {
        return code >= 1 && code <= static_cast<std::int32_t>(WorkpieceCount);
    }

    inline bool IsWorkpieceTarget(std::int32_t target) noexcept
    {
        return target > WorkpieceTargetBase &&
            target <= WorkpieceTargetBase + static_cast<std::int32_t>(WorkpieceCount);
    }

    inline bool IsElectrodeOffsetCode(std::int32_t code) noexcept
    {
        return code >= 1 && code <= static_cast<std::int32_t>(ElectrodeOffsetCount);
    }

    inline bool IsElectrodeOffsetTarget(std::int32_t target) noexcept
    {
        return target > ElectrodeOffsetTargetBase &&
            target <= ElectrodeOffsetTargetBase + static_cast<std::int32_t>(ElectrodeOffsetCount);
    }

    inline std::int32_t ActiveElectrodeOffset(std::int32_t lengthMode, std::int32_t currentH) noexcept
    {
        return (lengthMode == 43 || lengthMode == 44) && IsElectrodeOffsetCode(currentH) ? currentH : 0;
    }

    inline std::uint32_t RequiredConfirmation(std::int32_t targetCode) noexcept
    {
        if (targetCode == 0) return ConfirmExt;
        if (targetCode == 959) return ConfirmG959;
        return 0U;
    }

    inline bool IsFreshRequest(std::uint64_t nowMs, std::uint32_t issuedAtMs) noexcept
    {
        // Unsigned subtraction preserves short deadlines across a 32-bit wrap.
        return nowMs != 0U && issuedAtMs != 0U &&
            static_cast<std::uint32_t>(nowMs) - issuedAtMs <= MaximumRequestAgeMs;
    }

    inline double RoundNativeStorageValue(double value) noexcept
    {
        // Match the managed preview: invariant four-digit native persistence.
        // At this magnitude the native double has no fractional storage digit.
        return std::fabs(value) < 1.0e16 ? std::round(value * 10000.0) / 10000.0 : value;
    }

    Page* Get() noexcept;
    ExtendedPage* GetExtended() noexcept;
    WorkpiecePage* GetWorkpiece() noexcept;
    ElectrodeOffsetPage* GetElectrodeOffsets() noexcept;
}
