#pragma once

#include "AlarmManager.h"
#include "NCPlcExchange.h"
#include "GCodeParser.h"

inline int NCPlcResultAlarm(NCPlcResult result) noexcept
{
    switch (result)
    {
    case NCPlcResult::Ok:        return 0;
    case NCPlcResult::Offline:   return AlarmManager::NC_PLC_UNAVAILABLE;
    case NCPlcResult::Stale:     return AlarmManager::NC_PLC_STALE;
    case NCPlcResult::Unmapped:  return AlarmManager::NC_PLC_UNMAPPED;
    case NCPlcResult::ReadOnly:  return AlarmManager::NC_PLC_WRITE_DENIED;
    case NCPlcResult::ReadDenied:return AlarmManager::NC_PLC_READ_DENIED;
    case NCPlcResult::Range:     return AlarmManager::NC_PLC_ADDRESS;
    default:                     return AlarmManager::NC_PLC_TRANSACTION;
    }
}

inline int NCPlcParseAlarm(NCParseError error) noexcept
{
    switch (error)
    {
    case NCParseError::NONE:                   return 0;
    case NCParseError::INVALID_PLC_ADDRESS:    return AlarmManager::NC_PLC_ADDRESS;
    case NCParseError::PLC_READ_ONLY:          return AlarmManager::NC_PLC_WRITE_DENIED;
    case NCParseError::INVALID_PLC_STATEMENT:  return AlarmManager::NC_PLC_PLACEMENT;
    case NCParseError::INVALID_PLC_EXPRESSION: return AlarmManager::SYNTAX_ERROR;
    default:                                   return AlarmManager::SYNTAX_ERROR;
    }
}
