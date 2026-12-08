#pragma once

#include "NCPreparedBlockQueueShadow.h"
#include "NCMachiningTimePolicy.h"
#include "NCWorkCoordinateCode.h"
#include <cstring>

namespace HmiManualMotion
{
    namespace Source
    {
        constexpr char Axes[] = "XYZCUV";

        inline bool TryReadBlock(const NCProgramCache& cache, int pc, NCBlock& block) noexcept
        {
            const auto* line = cache.TryGetLine(pc);
            if (line == nullptr) return false;
            const auto& parsed = line->parsedBlock;
            return !parsed.isEmpty && !parsed.isBlockSkip && !parsed.hasPlcSyntax &&
                !parsed.duplicateAddressMask && parsed.gCount == 1 && parsed.mCount == 0 &&
                NCPreparedBlockQueueShadow::TryBuildLiteralBlock(parsed, block) &&
                block.gCode >= 0 && NCMachiningTimePolicy::ExactIntegerLiteral(
                    parsed.gExpressions[0], static_cast<unsigned>(block.gCode));
        }

        inline bool HasOnlyWords(const NCBlock& block, const char* allowed) noexcept
        {
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) && std::strchr(allowed, word) == nullptr) return false;
            return true;
        }

        inline bool HasSelector(const NCProgramCache& cache, int pc, const NCBlock& block,
            char address) noexcept
        {
            const double value = block.val(address);
            const char allowed[] = { address, '\0' };
            return block.has(address) && HasOnlyWords(block, allowed) &&
                value >= 1.0 && value <= 100.0 &&
                NCMachiningTimePolicy::ExactIntegerLiteral(cache.TryGetLine(pc)->parsedBlock.expression(address),
                    static_cast<unsigned>(value));
        }

        inline bool IsHome(const NCProgramCache& cache) noexcept
        {
            NCBlock block{};
            if (!TryReadBlock(cache, 0, block) || block.gCode != 81 ||
                !block.has('P') || !HasOnlyWords(block, "PXYZCUV"))
                return false;
            const auto& parsed = cache.TryGetLine(0)->parsedBlock;
            if (!NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('P'), 1U)) return false;
            for (char axis : Axes)
                if (block.has(axis) && !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression(axis), 1U))
                    return false;
            return true;
        }
    }

    // Accept only a complete Manual-page command: HOME, or modal setup and exactly
    // one final rapid. The caller supplies the live pre-existing work rotation.
    inline bool IsValidSource(const NCProgramCache& cache, bool rotatedWorkFrame = false) noexcept
    {
        const auto count = cache.Size();
        if (count == 1U) return Source::IsHome(cache);
        if (count < 3U || count > 6U) return false;

        NCBlock block{};
        if (!Source::TryReadBlock(cache, 0, block) ||
            (block.gCode != 20 && block.gCode != 21) || !Source::HasOnlyWords(block, "") ||
            !Source::TryReadBlock(cache, 1, block) ||
            (block.gCode != 90 && block.gCode != 91) || !Source::HasOnlyWords(block, ""))
            return false;
        const bool incremental = block.gCode == 91;

        const int last = static_cast<int>(count - 1U);
        if (!Source::TryReadBlock(cache, last, block) || !Source::HasOnlyWords(block, Source::Axes) ||
            !(block.has('X') || block.has('Y') || block.has('Z') ||
                block.has('C') || block.has('U') || block.has('V')))
            return false;
        if (count == 3U) return block.gCode == 53 && !incremental;
        if (block.gCode != 0) return false;
        const bool explicitXyz = block.has('X') && block.has('Y') && block.has('Z');

        if (!Source::TryReadBlock(cache, 2, block) ||
            !IsNCWorkCoordinateCode(block.gCode) || !Source::HasOnlyWords(block, ""))
            return false;

        int pc = 3;
        if (pc < last)
        {
            if (!Source::TryReadBlock(cache, pc, block)) return false;
            if (block.gCode == 43)
            {
                if (!Source::HasSelector(cache, pc, block, 'H')) return false;
                ++pc;
                if (pc < last && !Source::TryReadBlock(cache, pc, block)) return false;
            }
        }
        if (pc < last)
        {
            if (block.gCode != 168 || !Source::HasSelector(cache, pc, block, 'W'))
                return false;
            rotatedWorkFrame = true;
            ++pc;
        }
        return pc == last && (!incremental || !rotatedWorkFrame || explicitXyz);
    }
}
