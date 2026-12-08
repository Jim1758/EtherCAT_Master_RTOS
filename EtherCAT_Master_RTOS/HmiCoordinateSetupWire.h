#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace HmiCoordinateSetup
{
    constexpr std::uint32_t Magic = 0x44524F43U; // CORD, little endian.
    constexpr std::uint32_t Version = 1U;
    constexpr std::uint32_t AxisBits = 0xffU;

    enum class State : std::int32_t { Idle = 0, Request = 1, Completed = 2 };
    enum class Kind : std::int32_t { SetOrigins = 1, SelectWcs = 2 };
    enum class Result : std::uint32_t
    {
        Applied = 1, Invalid = 2, NotIdle = 3, Stale = 4, Unsupported = 5, Conflict = 6
    };

    // State is published last by each producer. Only the NC owner writes the
    // header, revision and result. The existing NC writer lease serializes SDK
    // producers, which only write request fields while State is Idle/Completed.
    // targets[] contain native lengths (mm) or rotary degrees, independent of G20.
    struct alignas(8) Page
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::int32_t state;
        std::uint64_t bootId;
        std::uint32_t publicationHeartbeat;
        std::uint32_t result;
        std::uint64_t requestId;
        std::uint64_t expectedBoot;
        std::int32_t kind;
        std::int32_t expectedMode;
        std::int32_t expectedNcState;
        std::int32_t expectedWcs;
        std::int32_t expectedUnit;
        std::uint32_t axisMask;
        std::uint32_t rotaryMask;
        std::int32_t targetWcs;
        double targets[8];
        std::uint64_t currentCoordinateRevision;
        std::uint64_t expectedCoordinateRevision;
    };

    static_assert(std::is_standard_layout<Page>::value && std::is_trivially_copyable<Page>::value,
        "Native coordinate setup page must remain a fixed wire contract.");
    static_assert(sizeof(Page) == 160 && alignof(Page) == 8, "Coordinate setup wire size/alignment.");
    static_assert(offsetof(Page, state) == 12 && offsetof(Page, bootId) == 16 &&
        offsetof(Page, publicationHeartbeat) == 24 && offsetof(Page, result) == 28 &&
        offsetof(Page, requestId) == 32 && offsetof(Page, expectedBoot) == 40 &&
        offsetof(Page, kind) == 48 && offsetof(Page, expectedMode) == 52 &&
        offsetof(Page, expectedNcState) == 56 && offsetof(Page, expectedWcs) == 60 &&
        offsetof(Page, expectedUnit) == 64 && offsetof(Page, axisMask) == 68 &&
        offsetof(Page, rotaryMask) == 72 && offsetof(Page, targetWcs) == 76 &&
        offsetof(Page, targets) == 80 && offsetof(Page, currentCoordinateRevision) == 144 &&
        offsetof(Page, expectedCoordinateRevision) == 152, "Coordinate setup wire offsets.");

    Page* Get() noexcept;
}
