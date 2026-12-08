#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

class PLCManager;

namespace PlcMonitorPage
{
    constexpr std::uint32_t Magic = 0x314D4C50U; // PLM1
    constexpr std::uint32_t Version = 1U;
    constexpr std::uint32_t LogicLoaded = 1U;
    constexpr std::uint32_t RuntimeFault = 2U;
    constexpr std::uint32_t LogicLoadFailed = 4U;
    constexpr std::size_t FloatCount = 1000U;
    constexpr std::size_t VariablePageSize = 200U;

    struct Variable
    {
        std::uint32_t hash;
        std::uint32_t dataType; // 1=BOOL, 2=INT, 3=DINT, 4=REAL, 5=LREAL
        double value;
    };

    struct Page
    {
        std::uint32_t magic;
        std::uint32_t version;
        std::uint32_t bytes;
        std::uint32_t sequence;
        std::uint64_t bootId;
        std::uint32_t plcRunCount;
        std::uint32_t logicGeneration;
        std::uint32_t logicCrc32;
        std::uint32_t logicSize;
        std::uint32_t flags;
        std::uint32_t varTotal;
        std::uint32_t varStart;
        std::uint32_t varCount;
        std::uint32_t requestedVarStart; // Only a monitor selection hint; never used by the PLC VM.
        std::uint32_t reserved;
        std::array<float, FloatCount> floatRegisters;
        std::array<Variable, VariablePageSize> variables;
    };

    static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559 &&
        sizeof(double) == 8U && std::numeric_limits<double>::is_iec559, "PLC monitor requires IEEE 754 values");
    static_assert(std::is_standard_layout<Page>::value && std::is_trivially_copyable<Page>::value,
        "PLC monitor must be a fixed wire image");
    static_assert(sizeof(Variable) == 16U && offsetof(Variable, value) == 8U, "PLC VAR row layout changed");
    static_assert(offsetof(Page, sequence) == 12U && offsetof(Page, bootId) == 16U &&
        offsetof(Page, plcRunCount) == 24U && offsetof(Page, logicGeneration) == 28U &&
        offsetof(Page, logicCrc32) == 32U && offsetof(Page, logicSize) == 36U &&
        offsetof(Page, flags) == 40U && offsetof(Page, varTotal) == 44U && offsetof(Page, varStart) == 48U &&
        offsetof(Page, varCount) == 52U && offsetof(Page, requestedVarStart) == 56U &&
        offsetof(Page, floatRegisters) == 64U &&
        offsetof(Page, variables) == 4064U && sizeof(Page) == 7264U, "PLC monitor page layout changed");

    // Defined in SHMManager.cpp. Only the HMI supervisory task publishes it.
    void Publish(const PLCManager& plc);
}
