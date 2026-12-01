#pragma once
#include "AlarmManager.h"
#include "G80Cycle.h"
#include "NCG80Block.h"

namespace G80AlarmDetail {
inline int Config(G80::ConfigFailure cause) noexcept
{
    switch(cause) {
    case G80::ConfigFailure::Open: return AlarmManager::G80_CFG_OPEN;
    case G80::ConfigFailure::Read: return AlarmManager::G80_CFG_READ;
    case G80::ConfigFailure::FileSize: return AlarmManager::G80_CFG_LENGTH;
    case G80::ConfigFailure::LineLength: return AlarmManager::G80_CFG_LINE;
    case G80::ConfigFailure::Assignment: return AlarmManager::G80_CFG_ASSIGN;
    case G80::ConfigFailure::NameOrValue: return AlarmManager::G80_CFG_TEXT;
    case G80::ConfigFailure::Duplicate: return AlarmManager::G80_CFG_DUP;
    case G80::ConfigFailure::Unknown: return AlarmManager::G80_CFG_KEY;
    case G80::ConfigFailure::InvalidValue: return AlarmManager::G80_CFG_VALUE;
    case G80::ConfigFailure::MissingKey: return AlarmManager::G80_CFG_MISSING_KEY;
    case G80::ConfigFailure::Exception: return AlarmManager::G80_CONFIG_EXCEPTION;
    default: return AlarmManager::G80_CONFIG_FILE;
    }
}
inline int Syntax(NCG80::Error error) noexcept
{
    switch (error) {
    case NCG80::Error::Shape: return AlarmManager::G80_BLOCK_SHAPE;
    case NCG80::Error::Duplicate: return AlarmManager::G80_DUPLICATE;
    case NCG80::Error::UnknownWord: return AlarmManager::G80_UNKNOWN_WORD;
    case NCG80::Error::NonFinite: return AlarmManager::G80_WORD_NOT_FINITE;
    case NCG80::Error::Direction: return AlarmManager::G80_NO_DIRECTION;
    case NCG80::Error::Mode: return AlarmManager::G80_INVALID_P;
    case NCG80::Error::Fast: return AlarmManager::G80_INVALID_J;
    case NCG80::Error::Retreat: return AlarmManager::G80_INVALID_K;
    case NCG80::Error::Origin: return AlarmManager::G80_INVALID_A;
    case NCG80::Error::MissingOriginValue: return AlarmManager::G80_L_MISSING;
    case NCG80::Error::OrphanValue: return AlarmManager::G80_L_WITHOUT_A1;
    case NCG80::Error::Feed: return AlarmManager::G80_INVALID_F;
    case NCG80::Error::Source: return AlarmManager::G80_INVALID_Q;
    default: return AlarmManager::G_Code_Invalid_parameter;
    }
}
inline int Cycle(G80::Fault fault) noexcept
{
    switch (fault) {
    case G80::Fault::SourceLost: return AlarmManager::G80_SOURCE_LOST;
    case G80::Fault::PdoLost: return AlarmManager::G80_PDO_LOST;
    case G80::Fault::NonMonotonicTick: return AlarmManager::G80_TICK_ORDER;
    case G80::Fault::SourceSequenceRegression: return AlarmManager::G80_SAMPLE_ORDER;
    case G80::Fault::InitialContact: return AlarmManager::G80_INITIAL_CONTACT;
    case G80::Fault::ApproachContact: return AlarmManager::G80_APPROACH_CONTACT;
    case G80::Fault::SearchDistanceExceeded: return AlarmManager::G80_SEARCH_DISTANCE;
    case G80::Fault::CycleTimeout: return AlarmManager::G80_CYCLE_TIMEOUT;
    case G80::Fault::TravelLimit: return AlarmManager::G80_TRAVEL_LIMIT;
    case G80::Fault::Busy: return AlarmManager::G80_CYCLE_BUSY;
    case G80::Fault::Disabled: return AlarmManager::G80_DISABLED_RUNNING;
    case G80::Fault::InvalidRequest: return AlarmManager::G80_INVALID_REQUEST;
    case G80::Fault::Cancelled: return AlarmManager::G80_CANCELLED;
    case G80::Fault::ReleaseTimeout: return AlarmManager::G80_CONTACT_NOT_RELEASED;
    case G80::Fault::MeanErrorExceeded: return AlarmManager::G80_REPEAT_ERROR;
    case G80::Fault::SettleTimeout: return AlarmManager::G80_SETTLE_TIMEOUT;
    default: return AlarmManager::G80_RUNTIME_FAULT;
    }
}
inline int Cycle(const G80::Feedback& feedback) noexcept
{
    if(feedback.fault==G80::Fault::NonMonotonicTick && feedback.clockRegressed)
        return AlarmManager::G80_CLOCK_REVERSED;
    return Cycle(feedback.fault);
}
}
