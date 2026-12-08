#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

class PLCManager;

namespace PlcExtensionPage
{
    constexpr std::uint32_t Magic = 0x45434C50U; // "PLCE" on the wire
    constexpr std::uint32_t Version = 1;
    constexpr std::uint32_t AlarmCapability = 1;
    constexpr std::uint32_t DoubleCapability = 2;
    constexpr std::uint32_t ScanCurrentFlag = 1;
    constexpr unsigned AlarmCount = 2000;
    constexpr unsigned AlarmWordCount = (AlarmCount + 63U) / 64U;
    constexpr unsigned DoubleCount = 1000;

    using AlarmBits = std::array<std::uint64_t, AlarmWordCount>;

    struct Page
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::uint32_t capabilities;
        std::uint32_t sequence;
        std::uint32_t plcRunCount;
        std::uint64_t bootId;
        std::uint64_t alarmChangeSequence;
        std::uint32_t status;
        std::array<std::uint32_t, 5> reserved;
        AlarmBits activeAlarms;
        AlarmBits latchedAlarms;
        std::array<double, DoubleCount> doubleRegisters;
    };

    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559, "L must be binary64");
    static_assert(std::is_standard_layout<Page>::value && std::is_trivially_copyable<Page>::value,
        "PLC extension page must be a fixed wire image");
    static_assert(offsetof(Page, sequence) == 16 && offsetof(Page, plcRunCount) == 20 &&
        offsetof(Page, bootId) == 24 && offsetof(Page, alarmChangeSequence) == 32 && offsetof(Page, status) == 40 &&
        offsetof(Page, activeAlarms) == 64 && offsetof(Page, latchedAlarms) == 320 &&
        offsetof(Page, doubleRegisters) == 576 && sizeof(Page) == 8576, "PLC extension ABI mismatch");

    // Defined in SHMManager.cpp. The existing HMI task owns publication.
    void Publish(const PLCManager& plc);
}
