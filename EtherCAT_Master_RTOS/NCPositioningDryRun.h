#pragma once

#include "GCodeParser.h"
#include "NCMachiningTimePolicy.h"

#include <cmath>
#include <limits>

namespace NCPositioningDryRun
{
    inline bool IsPositioningOrCoordinateG(int code) noexcept
    {
        // Extended work coordinate families use the same handler as G54–G59.
        if (code >= 54 && code <= 959 && code % 100 >= 54 && code % 100 <= 59)
            return true;

        switch (code)
        {
        case 0: case 7: case 28: case 30: case 32: case 53: case 161:
            return true; // Explicit positioning and reference return.
        case 15: case 16: case 17: case 18: case 19: case 20: case 21: case 22:
        case 40: case 43: case 44: case 49: case 50: case 51:
        case 68: case 69: case 90: case 91: case 92:
        case 150: case 151: case 162: case 163: case 168: case 169:
            return true; // Coordinate and compensation settings used by positioning.
        case 66: case 67:
            return true; // Modal macro changes affect the next positioning block.
        default:
            return false;
        }
    }

    inline bool AllowsG(int code) noexcept
    {
        if (IsPositioningOrCoordinateG(code)) return true;
        switch (code)
        {
        case 4: case 12:
            return true; // Dwell and exact-stop barriers.
        case 65: case 182: case 183:
            return true; // Macro flow and execution records.
        default:
            return false;
        }
    }

    inline bool AllowsM(int code) noexcept
    {
        switch (code)
        {
        case 0: case 1: case 2: case 30: case 98: case 99:
            return true; // Core-owned program flow. Other M functions can act through PLC.
        default:
            return false;
        }
    }

    inline bool IsMacroCall(int code) noexcept
    {
        return code == 65 || code == 66;
    }

    inline bool TryReadLiteralCode(const std::string& expression, int& code) noexcept
    {
        double value = 0.0;
        if (!NCMachiningTimePolicy::LiteralNumber(expression, value)) return false;
        const double rounded = std::round(value);
        // Use the same integer tolerance as NCExpressionResolver.
        if (std::fabs(value - rounded) > 1.0e-9 ||
            rounded < static_cast<double>((std::numeric_limits<int>::min)()) ||
            rounded > static_cast<double>((std::numeric_limits<int>::max)()))
            return false;
        code = static_cast<int>(rounded);
        return true;
    }

    inline bool SkipAuthored(const NCParsedBlock& row) noexcept
    {
        if (row.controlType != NCParsedControlType::NONE)
            return row.controlType == NCParsedControlType::PLC_WRITE ||
                row.controlType == NCParsedControlType::PLC_WAIT;

        bool macroCall = false;
        bool unresolvedG = false;
        for (int index = 0; index < row.gCount && index < NC_MAX_G_CODES_PER_BLOCK; ++index)
        {
            int code = 0;
            if (!TryReadLiteralCode(row.gExpressions[index], code))
            {
                unresolvedG = true;
                continue;
            }
            if (!AllowsG(code)) return true;
            macroCall = macroCall || IsMacroCall(code);
        }
        for (int index = 0; index < row.mCount && index < NC_MAX_M_CODES_PER_BLOCK; ++index)
        {
            int code = 0;
            if (TryReadLiteralCode(row.mExpressions[index], code) && !AllowsM(code))
                return true;
        }

        if (!macroCall && !unresolvedG && (row.has('E') || row.has('S') || row.has('T')))
            return true;
        // Explicit positioning is required. A bare axis word following a
        // skipped process row must not inherit any positioning mode.
        if (row.gCount == 0 && row.mCount == 0)
        {
            for (char address = 'A'; address <= 'Z'; ++address)
                if (address != 'N' && row.has(address)) return true;
        }
        return false;
    }

    inline bool SkipResolved(const NCBlock& row) noexcept
    {
        bool macroCall = false;
        const auto evaluateG = [&](int code)
        {
            macroCall = macroCall || IsMacroCall(code);
            return AllowsG(code);
        };
        if (row.hasG && !evaluateG(row.gCode)) return true;
        for (int index = 0; index < row.gCount && index < NC_MAX_G_CODES_PER_BLOCK; ++index)
            if (!evaluateG(row.gCodes[index])) return true;
        for (int index = 0; index < row.mCount && index < NC_MAX_M_CODES_PER_BLOCK; ++index)
            if (!AllowsM(row.mCode[index])) return true;

        return !macroCall && (row.has('E') || row.has('S') || row.has('T'));
    }

    inline bool HasPositioningOrCoordinateG(const NCParsedBlock& row) noexcept
    {
        for (int index = 0; index < row.gCount && index < NC_MAX_G_CODES_PER_BLOCK; ++index)
        {
            int code = 0;
            // An unresolved companion G word can change the coordinate mode.
            if (!TryReadLiteralCode(row.gExpressions[index], code) || IsPositioningOrCoordinateG(code))
                return true;
        }
        return false;
    }

    inline bool HasPositioningOrCoordinateG(const NCBlock& row) noexcept
    {
        if (row.hasG && IsPositioningOrCoordinateG(row.gCode)) return true;
        for (int index = 0; index < row.gCount && index < NC_MAX_G_CODES_PER_BLOCK; ++index)
            if (IsPositioningOrCoordinateG(row.gCodes[index])) return true;
        return false;
    }
}
