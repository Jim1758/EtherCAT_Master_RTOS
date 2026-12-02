#pragma once

#include "AlarmManager.h"
#include "GCodeParser.h"
#include "NCMachiningTimePolicy.h"

namespace NCPositionHelix
{
inline bool IsCode(int code) noexcept { return code == 34 || code == 35; }

inline int LiteralAlarm(const NCParsedBlock& parsed, const NCBlock& block) noexcept
{
    if (parsed.error != NCParseError::NONE || parsed.controlType != NCParsedControlType::NONE ||
        parsed.dependsOnMacroState || parsed.hasPlcSyntax || !parsed.plcReads.empty() ||
        parsed.duplicateAddressMask || parsed.isEmpty || parsed.isBlockSkip ||
        parsed.gCount != 1 || parsed.mCount != 0 || block.gCount != 1 || !block.hasG ||
        !IsCode(block.gCode) || block.gCodes[0] != block.gCode || block.mCount != 0 ||
        block.isEmpty || block.isGoto || block.isBlockSkip ||
        !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.gExpressions[0],
            static_cast<unsigned>(block.gCode)))
        return AlarmManager::NC_HELIX_POSITION_LITERAL;

    for (char word = 'A'; word <= 'Z'; ++word)
    {
        if (parsed.has(word) != block.has(word)) return AlarmManager::NC_HELIX_POSITION_LITERAL;
        if (!block.has(word)) continue;
        switch (word)
        {
        case 'N': case 'X': case 'Y': case 'Z': case 'K': case 'Q': case 'F':
            break;
        default:
            return AlarmManager::NC_HELIX_POSITION_WORD_SCOPE;
        }
        double authored = 0.0;
        if (!NCMachiningTimePolicy::LiteralNumber(parsed.expression(word), authored) ||
            authored != block.val(word))
            return AlarmManager::NC_HELIX_POSITION_PRECISION;
    }

    if (!block.has('K') || block.val('K') == 0.0)
        return AlarmManager::NC_HELIX_POSITION_LEAD;
    if (block.has('Q') && (block.val('Q') != 1.0 ||
        !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('Q'), 1U)))
        return AlarmManager::NC_HELIX_POSITION_SELECTOR;
    if (!block.has('X') && !block.has('Y') && !block.has('Z'))
        return AlarmManager::NC_HELIX_POSITION_LINEAR_TRAVEL;
    if (block.has('F') && block.val('F') <= 0.0)
        return AlarmManager::NC_HELIX_POSITION_FEED;
    return AlarmManager::NONE;
}
}
