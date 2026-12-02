#pragma once

#include "AlarmManager.h"
#include "GCodeParser.h"
#include "NCMachiningTimePolicy.h"

// NC-only syntax checks shared by the immutable M00 lookahead and dispatch.
namespace NCG33Source
{
inline int WordsAlarm(const NCBlock& b) noexcept
{
    if(!b.hasG || b.gCode!=33 || b.gCount!=1 || b.gCodes[0]!=33 || b.mCount ||
       b.isEmpty || b.isGoto || b.isBlockSkip) return AlarmManager::EDM_ADMIT_LITERAL;
    if(!b.has('K') || !std::isfinite(b.val('K')) || b.val('K')==0.0)
        return AlarmManager::EDM_G33_LEAD;
    if(b.has('Q') && b.val('Q')!=1.0 && b.val('Q')!=2.0 && b.val('Q')!=3.0)
        return AlarmManager::EDM_G33_SELECTOR;
    if(!b.has('X') && !b.has('Y') && !b.has('Z')) return AlarmManager::EDM_G33_LINEAR_TRAVEL;
    if(b.has('B') && b.val('B')!=2.0) return AlarmManager::EDM_ADMIT_B_INVALID;
    for(char address='A';address<='Z';++address) {
        if(!b.has(address)) continue;
        if(!NCMachiningTimePolicy::AllowedAddress(33,address)) return AlarmManager::EDM_ADMIT_WORD_SCOPE;
        if(!std::isfinite(b.val(address))) return AlarmManager::EDM_ADMIT_WORD_RANGE;
    }
    return AlarmManager::NONE;
}
inline int LiteralAlarm(const NCParsedBlock& parsed,const NCBlock& b) noexcept
{
    const int alarm=WordsAlarm(b);
    if(alarm) return alarm;
    if(!NCMachiningTimePolicy::ExactIntegerLiteral(parsed.gExpressions[0],33U))
        return AlarmManager::EDM_ADMIT_LITERAL;
    if(b.has('Q') && !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('Q'),static_cast<unsigned>(b.val('Q'))))
        return AlarmManager::EDM_G33_SELECTOR;
    if(b.has('B') && !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('B'),2U))
        return AlarmManager::EDM_ADMIT_B_INVALID;
    return AlarmManager::NONE;
}
}
