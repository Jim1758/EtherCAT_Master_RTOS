#pragma once
#include <cstdint>

namespace G213PLC
{
constexpr unsigned RequestBit = 8U; // Extends the coherent NC EDM output image.
constexpr unsigned RequestWord = RequestBit | 2U; // S208 and the existing S92 enable request.
constexpr unsigned PermitBit = 1U, PowerOnBit = 2U, PowerOffBit = 4U;
constexpr std::uint64_t HardwareMaxAgeMs = 10U;
constexpr std::uint64_t PublisherMaxAgeMs = 50U;

inline bool Fresh(std::uint64_t nowMs, std::uint64_t capturedMs, std::uint64_t maximumAgeMs) noexcept
{
    return capturedMs != 0U && nowMs >= capturedMs && nowMs - capturedMs <= maximumAgeMs;
}

inline std::uint64_t PackFeedback(std::uint64_t capturedMs, bool permit, bool on, bool off) noexcept
{
    if (!capturedMs || capturedMs > (UINT64_MAX >> 3U) || (on && off)) return 0U;
    return (capturedMs << 3U) | (permit ? PermitBit : 0U) |
        (on ? PowerOnBit : 0U) | (off ? PowerOffBit : 0U);
}

inline bool ReadFeedback(std::uint64_t word, std::uint64_t nowMs, bool& permit, bool& on, bool& off) noexcept
{
    permit = on = off = false;
    if (!Fresh(nowMs, word >> 3U, HardwareMaxAgeMs)) return false;
    const auto flags = static_cast<unsigned>(word & 7U);
    if ((flags & (PowerOnBit | PowerOffBit)) == (PowerOnBit | PowerOffBit)) return false;
    permit = (flags & PermitBit) != 0U;
    on = (flags & PowerOnBit) != 0U;
    off = (flags & PowerOffBit) != 0U;
    return true;
}
}
