#pragma once

#include <cstddef>
#include <cstdint>

namespace HmiNcLoad
{
    constexpr std::uint32_t Magic = 0x31444C4EU; // NLD1
    constexpr std::uint32_t Version = 1U;
    constexpr std::uint32_t RequestPending = 1U;
    constexpr std::uint64_t RequestLifetimeMs = 2000U;
    constexpr std::size_t NameCapacity = 64U;
    constexpr std::size_t MaximumBaseNameLength = 60U;

    enum class Result : std::uint32_t
    {
        None, Loaded, Rejected, Conflict, Stale, InvalidName
    };

    struct alignas(8) Request
    {
        std::uint64_t token, expectedBoot, issuedMs;
        char name[NameCapacity];
        std::uint64_t reserved;
    };

    struct alignas(8) Page
    {
        std::uint32_t magic, version, bytes, sequence;
        std::uint64_t boot, clockMs, ackToken, cacheGeneration;
        Result result;
        std::uint32_t reserved0, requestState, reserved1;
        Request request;
    };

    static_assert(sizeof(Page) == 160U && sizeof(Request) == 96U, "NC LOAD companion size.");
    static_assert(offsetof(Page, sequence) == 12U && offsetof(Page, boot) == 16U &&
        offsetof(Page, clockMs) == 24U && offsetof(Page, ackToken) == 32U &&
        offsetof(Page, cacheGeneration) == 40U && offsetof(Page, result) == 48U &&
        offsetof(Page, requestState) == 56U && offsetof(Page, request) == 64U &&
        offsetof(Request, expectedBoot) == 8U && offsetof(Request, issuedMs) == 16U &&
        offsetof(Request, name) == 24U && offsetof(Request, reserved) == 88U,
        "NC LOAD companion ABI offsets.");

    inline bool IsFresh(const Request& request, std::uint64_t boot, std::uint64_t now) noexcept
    {
        return request.token != 0U && request.expectedBoot == boot && boot != 0U &&
            request.issuedMs != 0U && now >= request.issuedMs &&
            now - request.issuedMs <= RequestLifetimeMs;
    }

    inline char Upper(char value) noexcept
    {
        return value >= 'a' && value <= 'z' ? static_cast<char>(value - 'a' + 'A') : value;
    }

    inline bool IsValidName(const Request& request, std::size_t& length) noexcept
    {
        const auto& name = request.name;
        length = 0U;
        if (request.reserved != 0U) return false;

        bool nonSpace = false;
        for (; length < NameCapacity && name[length] != '\0'; ++length)
        {
            const char ch = name[length];
            if (ch < ' ' || ch > '~' || ch == '<' || ch == '>' || ch == ':' ||
                ch == '"' || ch == '/' || ch == '\\' || ch == '|' || ch == '?' || ch == '*')
                return false;
            nonSpace = nonSpace || ch != ' ';
        }
        if (!nonSpace || length > MaximumBaseNameLength ||
            (length == 1U && name[0] == '.') ||
            (length == 2U && name[0] == '.' && name[1] == '.') ||
            (length >= 3U && name[length - 3U] == '.' &&
                Upper(name[length - 2U]) == 'N' && Upper(name[length - 1U]) == 'C'))
            return false;

        for (std::size_t i = length + 1U; i < NameCapacity; ++i)
            if (name[i] != '\0') return false;

        std::size_t stemLength = 0U;
        while (stemLength < length && name[stemLength] != '.') ++stemLength;
        while (stemLength && name[stemLength - 1U] == ' ') --stemLength;
        const auto sameStem = [&](const char* illegal, std::size_t chars) noexcept
        {
            if (stemLength != chars) return false;
            for (std::size_t i = 0; i < chars; ++i)
                if (Upper(name[i]) != illegal[i]) return false;
            return true;
        };
        if (sameStem("CON", 3U) || sameStem("PRN", 3U) || sameStem("AUX", 3U) ||
            sameStem("NUL", 3U) || sameStem("CONIN$", 6U) || sameStem("CONOUT$", 7U))
            return false;
        return !(stemLength == 4U && name[3] >= '1' && name[3] <= '9' &&
            ((Upper(name[0]) == 'C' && Upper(name[1]) == 'O' && Upper(name[2]) == 'M') ||
             (Upper(name[0]) == 'L' && Upper(name[1]) == 'P' && Upper(name[2]) == 'T')));
    }

    Page* Get() noexcept;
}
