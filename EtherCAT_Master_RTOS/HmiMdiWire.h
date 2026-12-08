#pragma once

#include <cstddef>
#include <cstdint>

namespace HmiMdi
{
    constexpr std::uint32_t Magic = 0x3149444DU; // MDI1
    constexpr std::uint32_t RequestPublished = 1U;
    constexpr std::uint32_t ManualMotionRequestMarker = 0x314E414DU; // MAN1
    // Published in macroPc when no macro is active. Legacy readers ignore negative PCs.
    constexpr std::int32_t ManualMotionCapability = -2147483647 - 1;
    constexpr std::uint64_t RequestLifetimeMs = 550U;
    constexpr std::uint64_t PendingStartLifetimeMs = 2000U;
    constexpr std::size_t TextCapacity = 2048U;

    enum class Result : std::uint32_t
    {
        None = 0U, StartAccepted, LoadRejected, StartRejected, Conflict, Stale, Invalid
    };

    enum class RunState : std::uint32_t
    {
        None = 0U, Running, Held, Completed, Interrupted, AwaitingStart
    };

    struct alignas(8) Page
    {
        std::uint32_t magic, bytes;
        std::uint64_t boot, clockMs;
        std::uint32_t statusSequence;
        Result result;
        std::uint64_t ackToken, runToken;
        RunState runState;
        std::int32_t mainPc, macroPc;
        char macroName[64];
        std::uint32_t requestState, textLength, reserved;
        std::uint64_t requestBoot, issuedMs, requestToken;
        char text[TextCapacity];
    };

    static_assert(sizeof(Page) == 2208U, "MDI wire size.");
    static_assert(offsetof(Page, boot) == 8U && offsetof(Page, clockMs) == 16U,
        "MDI wire boot and clock.");
    static_assert(offsetof(Page, statusSequence) == 24U && offsetof(Page, result) == 28U &&
        offsetof(Page, ackToken) == 32U && offsetof(Page, runToken) == 40U && offsetof(Page, runState) == 48U,
        "MDI wire observation offsets.");
    static_assert(offsetof(Page, mainPc) == 52U && offsetof(Page, macroPc) == 56U &&
        offsetof(Page, macroName) == 60U, "MDI wire program position.");
    static_assert(offsetof(Page, requestState) == 124U && offsetof(Page, textLength) == 128U &&
        offsetof(Page, reserved) == 132U &&
        offsetof(Page, requestBoot) == 136U && offsetof(Page, issuedMs) == 144U &&
        offsetof(Page, requestToken) == 152U && offsetof(Page, text) == 160U,
        "MDI wire command offsets.");

    inline bool IsFresh(std::uint64_t now, std::uint64_t boot, std::uint64_t expectedBoot,
        std::uint64_t issued, std::uint64_t token, std::uint64_t lastIssued) noexcept
    {
        return now != 0U && boot != 0U && boot == expectedBoot &&
            issued != 0U && issued <= now && now - issued < RequestLifetimeMs &&
            token != 0U && issued > lastIssued;
    }

    inline bool IsValidText(const char* text, std::size_t length) noexcept
    {
        if (length == 0U || length >= TextCapacity || text[length] != '\0') return false;
        bool hasContent = false;
        for (std::size_t index = 0U; index < length; ++index)
        {
            const auto ch = static_cast<unsigned char>(text[index]);
            if (ch == '\r')
            {
                if (index + 1U >= length || text[index + 1U] != '\n') return false;
            }
            else if (ch != '\n' && ch != '\t')
            {
                if (ch < ' ' || ch > '~') return false;
                if (ch != ' ') hasContent = true;
            }
        }
        return hasContent;
    }

    Page* Get() noexcept;
}
