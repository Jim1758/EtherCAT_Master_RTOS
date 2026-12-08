#pragma once

#include <cstddef>
#include <cstdint>

namespace HmiNavigationMode
{
    constexpr std::uint32_t Magic = 0x314D564EU; // NVM1
    enum class Result : std::uint32_t { None, Applied, Rejected, Stale };
    struct alignas(8) Page
    {
        std::uint32_t sequence, magic, bytes, reserved;
        std::uint64_t boot, clockMs, ackToken;
        Result result;
        std::uint32_t requestState, target, originMode, originState, originAlarmRevision;
        std::uint64_t requestBoot, issuedMs, requestToken;
    };
    static_assert(sizeof(Page) == 88U && offsetof(Page, boot) == 16U &&
        offsetof(Page, ackToken) == 32U && offsetof(Page, result) == 40U &&
        offsetof(Page, requestState) == 44U && offsetof(Page, target) == 48U &&
        offsetof(Page, requestBoot) == 64U && offsetof(Page, requestToken) == 80U,
        "Navigation mode channel ABI must match the HMI.");

    Page* Get() noexcept;
}

namespace HmiPlcEdit
{
    constexpr std::uint32_t Magic = 0x31454450U; // PDE1
    enum class Result : std::uint32_t { None, Applied, Rejected, Stale, Changed };
    struct alignas(8) Page
    {
        std::uint32_t sequence, magic, bytes;
        Result result;
        std::uint64_t boot, clockMs, ackToken;
        std::uint32_t requestState, reserved, bank, index;
        std::int32_t expected, desired;
        std::uint32_t logicCrc, logicGeneration;
        std::uint64_t requestBoot, issuedMs, requestToken;
    };
    static_assert(sizeof(Page) == 96U && offsetof(Page, result) == 12U &&
        offsetof(Page, boot) == 16U && offsetof(Page, ackToken) == 32U &&
        offsetof(Page, requestState) == 40U && offsetof(Page, bank) == 48U &&
        offsetof(Page, expected) == 56U && offsetof(Page, logicCrc) == 64U &&
        offsetof(Page, requestBoot) == 72U && offsetof(Page, requestToken) == 88U,
        "PLC edit channel ABI must match the HMI.");

    Page* Get() noexcept;
}

namespace HmiMacroEdit
{
    constexpr std::uint32_t Magic = 0x3145444DU; // MDE1
    constexpr std::uint32_t VoltageTelemetryIndex = 990U;
    enum class Result : std::uint32_t { None, Applied, Rejected, Stale, Changed };
    struct alignas(8) Page
    {
        std::uint32_t sequence, magic, bytes;
        Result result;
        std::uint64_t boot, clockMs, ackToken;
        std::uint32_t requestState, index;
        std::uint64_t monitorSession;
        double expected, desired;
        std::uint64_t requestBoot, issuedMs, requestToken;
    };
    static_assert(sizeof(Page) == 96U && offsetof(Page, result) == 12U &&
        offsetof(Page, boot) == 16U && offsetof(Page, clockMs) == 24U &&
        offsetof(Page, ackToken) == 32U && offsetof(Page, requestState) == 40U &&
        offsetof(Page, index) == 44U && offsetof(Page, monitorSession) == 48U &&
        offsetof(Page, expected) == 56U && offsetof(Page, desired) == 64U &&
        offsetof(Page, requestBoot) == 72U && offsetof(Page, issuedMs) == 80U &&
        offsetof(Page, requestToken) == 88U,
        "MACRO edit channel ABI must match the HMI.");

    Page* Get() noexcept;
    bool IsAllowed(std::uint32_t index, double desired) noexcept;
}
