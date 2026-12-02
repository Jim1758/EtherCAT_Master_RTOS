#pragma once
#include "AlarmManager.h"
#include "MotionCore_G76Sphere.h"
#include "EDMManualGapZPhysicalSource.h"

// These selectors are called only on the rejection path. The recorded code and
// axis survive cancellation so the RT and NC reports share one diagnosis.
namespace EDMRuntimeAlarm {
inline int Gap(const EDM382Source::ObservationFailure& failure) noexcept
{
    using Gate=EDM382Source::ObservationGate;
    switch(failure.gate){
    case Gate::Idle:return AlarmManager::RT_GAP_IDLE;
    case Gate::TransportPause:return AlarmManager::RT_GAP_TRANSPORT_PAUSE;
    case Gate::Backwards:return AlarmManager::RT_GAP_TIME_REVERSED;
    case Gate::Adapter:break;
    }
    switch(failure.reason){
    case EDM63::Reason::AwaitBegin: return AlarmManager::RT_GAP_BEGIN;
    case EDM63::Reason::AwaitProducer: return AlarmManager::RT_GAP_PRODUCER;
    case EDM63::Reason::AwaitFresh: return AlarmManager::RT_GAP_FRESH;
    case EDM63::Reason::Configuration: return AlarmManager::RT_GAP_CONFIG;
    case EDM63::Reason::CalibrationRequired: return AlarmManager::RT_GAP_CAL;
    case EDM63::Reason::Generation: return AlarmManager::RT_GAP_GENERATION;
    case EDM63::Reason::ReadFailure: return AlarmManager::RT_GAP_READ;
    case EDM63::Reason::TransportInvalid: return AlarmManager::RT_GAP_TRANSPORT;
    case EDM63::Reason::ProducerClock: return AlarmManager::RT_GAP_PRODUCER_CLOCK;
    case EDM63::Reason::ObserverClock: return AlarmManager::RT_GAP_OBSERVER_CLOCK;
    case EDM63::Reason::FrequencyMismatch: return AlarmManager::RT_GAP_FREQUENCY;
    case EDM63::Reason::SourceStatus: return AlarmManager::RT_GAP_SAMPLE_STATUS;
    case EDM63::Reason::ProducerChanged: return AlarmManager::RT_GAP_PRODUCER_CHANGED;
    case EDM63::Reason::RouteChanged: return AlarmManager::RT_GAP_ROUTE;
    case EDM63::Reason::Sequence: return AlarmManager::RT_GAP_SEQUENCE;
    case EDM63::Reason::SourceClock: return AlarmManager::RT_GAP_SOURCE_CLOCK;
    case EDM63::Reason::RawRange: return AlarmManager::RT_GAP_RAW;
    case EDM63::Reason::Conversion: return AlarmManager::RT_GAP_CONVERSION;
    case EDM63::Reason::Scope: return AlarmManager::RT_GAP_SCOPE;
    case EDM63::Reason::Revoked: return AlarmManager::RT_GAP_REVOKED;
    case EDM63::Reason::Stale: return AlarmManager::RT_GAP_AGE;
    case EDM63::Reason::None: return AlarmManager::RT_GAP_RECEIPT;
    }
    return AlarmManager::RT_GAP_RECEIPT;
}
inline int Input(const MotionG76SphereFeedback& report) noexcept
{
    using Gate=MotionG76SphereInputGate;
    using Miss=MotionG76TransportMissDisposition;
    if(report.transportMissDisposition==Miss::LimitExceeded && report.transportMissCount>report.transportMissLimit)
        return AlarmManager::RT_PDO_LIMIT;
    const auto gate=report.firstInputFault.valid?report.firstInputFault.gate:Gate::None;
    if(report.transportMissDisposition==Miss::StateNotEligible && gate==Gate::PdoCycleInvalid)
        return AlarmManager::RT_PDO_PAUSE_REJECTED;
    if(report.transportMissDisposition==Miss::RequalificationFailed &&
        (gate==Gate::InputSourceInvalid||gate==Gate::PdoCycleInvalid||gate==Gate::None))
        return AlarmManager::RT_PDO_RECOVERY;
    switch(gate){
    case Gate::None:break;
    case Gate::ClaimMissing: return AlarmManager::RT_CLAIM;
    case Gate::RequestUnavailable: return AlarmManager::RT_REQUEST_READ;
    case Gate::SessionMissing: return AlarmManager::RT_SESSION;
    case Gate::PdoCycleInvalid: return AlarmManager::RT_PDO;
    case Gate::PdoNotContiguous: return AlarmManager::RT_PDO_CONTIGUOUS;
    case Gate::PowerNotInhibited: return AlarmManager::RT_POWER;
    case Gate::ClockInvalid: return AlarmManager::RT_CLOCK_INVALID;
    case Gate::ClockFrequencyMissing: return AlarmManager::RT_CLOCK_FREQUENCY;
    case Gate::ClockTimeMissing: return AlarmManager::RT_CLOCK_TIME;
    case Gate::ContextsMissing: return AlarmManager::RT_CONTEXTS;
    case Gate::AxisMissing: return AlarmManager::RT_AXIS_MISSING;
    case Gate::AxisFirstCycle: return AlarmManager::RT_AXIS_FIRST;
    case Gate::AxisFault: return AlarmManager::RT_AXIS_FAULT;
    case Gate::AxisLag: return AlarmManager::RT_AXIS_LAG;
    case Gate::ServoSnapshotUnavailable: return AlarmManager::RT_SERVO_READ;
    case Gate::ServoStatus: return AlarmManager::RT_SERVO_STATUS;
    case Gate::ServoMode: return AlarmManager::RT_SERVO_MODE;
    case Gate::ScalePointerMissing: return AlarmManager::RT_SCALE_MISSING;
    case Gate::ScaleNonfinite: return AlarmManager::RT_SCALE_VALUE;
    case Gate::ScaleDeviation: return AlarmManager::RT_SCALE_DEVIATION;
    case Gate::NominalNonfinite: return AlarmManager::RT_NOMINAL;
    case Gate::NativeNonfinite: return AlarmManager::RT_NATIVE;
    case Gate::InputSourceInvalid: return AlarmManager::RT_SOURCE_INVALID;
    case Gate::InputPdoInvalid: return AlarmManager::RT_STEP_PDO;
    case Gate::InputPowerNotInhibited: return AlarmManager::RT_STEP_POWER;
    case Gate::InputTickMismatch: return AlarmManager::RT_INPUT_TICK;
    case Gate::InputScopeMismatch: return AlarmManager::RT_INPUT_SCOPE;
    case Gate::AdmissionTickMissing: return AlarmManager::RT_LOAD_TICK;
    case Gate::AdmissionTimeMissing: return AlarmManager::RT_LOAD_TIME;
    case Gate::AdmissionCancelled: return AlarmManager::RT_LOAD_CANCEL;
    case Gate::AdmissionPhysicalSequenceMismatch: return AlarmManager::RT_LOAD_SEQUENCE;
    case Gate::AdmissionTickBackwards: return AlarmManager::RT_LOAD_BACKWARDS;
    case Gate::AdmissionActualNonfinite: return AlarmManager::RT_LOAD_POSITION;
    }
    return AlarmManager::RT_INPUT;
}
inline int Cycle(const NCG76SphereCycle::Feedback& cycle) noexcept
{
    using namespace NCG76SphereCycle;
    if(cycle.fault==Fault::Clock && cycle.clockFault.valid){
        const auto reasons=cycle.clockFault.reasonBits;
        if(reasons&TickNonIncreasing)return AlarmManager::RT_TICK_STALLED;
        if(reasons&TickGap)return AlarmManager::RT_TICK_SKIPPED;
        if(reasons&TimeNonIncreasing)return AlarmManager::RT_TIME_STALLED;
        if(reasons&IntervalTooShort)return AlarmManager::RT_TICK_SHORT;
        if(reasons&IntervalTooLong)return AlarmManager::RT_TICK_LONG;
    }
    switch(cycle.fault){
    case Fault::InvalidRequest: return AlarmManager::RT_INTERPOLATION_REQUEST;
    case Fault::SourceLost: return AlarmManager::RT_CYCLE_SOURCE;
    case Fault::PdoLost: return AlarmManager::RT_CYCLE_PDO;
    case Fault::PowerNotInhibited: return AlarmManager::RT_CYCLE_POWER;
    case Fault::Clock: return AlarmManager::RT_CYCLE_CLOCK;
    case Fault::PhysicalSequence: return AlarmManager::RT_PHYS_SEQUENCE;
    case Fault::IntentSequence: return AlarmManager::RT_INTENT_SEQUENCE;
    case Fault::Numeric: return AlarmManager::RT_CYCLE_NUMERIC;
    case Fault::TravelLimit: return AlarmManager::RT_CYCLE_TRAVEL;
    case Fault::SettleTimeout: return AlarmManager::RT_SETTLE_TIMEOUT;
    case Fault::CycleTimeout: return AlarmManager::RT_CYCLE_TIMEOUT;
    case Fault::RepeatedHold: return AlarmManager::RT_REPEAT_HOLD;
    case Fault::Cancelled: return AlarmManager::RT_CANCELLED;
    case Fault::ReturnHandoffState:return AlarmManager::RT_RETURN_HANDOFF_STATE;
    case Fault::ReturnHandoffCount:return AlarmManager::RT_RETURN_HANDOFF_COUNT;
    case Fault::FlushPathLocate:return AlarmManager::RT_FLUSH_PATH_LOCATE;
    case Fault::FlushPathEndpoint:return AlarmManager::RT_FLUSH_PATH_ENDPOINT;
    case Fault::FlushArcTravel:return AlarmManager::RT_FLUSH_ARC_TRAVEL;
    case Fault::FlushArcProfile:return AlarmManager::RT_FLUSH_ARC_PROFILE;
    case Fault::FlushLegCount:return AlarmManager::RT_FLUSH_LEG_COUNT;
    case Fault::FlushAxisBudget:return AlarmManager::RT_FLUSH_AXIS_BUDGET;
    case Fault::ContourCenter:return AlarmManager::RT_CONTOUR_CENTER;
    case Fault::HoldCapture:return AlarmManager::RT_HOLD_CAPTURE;
    case Fault::ReturnAdvance:return AlarmManager::RT_RETURN_ADVANCE;
    case Fault::TimeLimit:
    case Fault::ShortRetreatBoundaryTimeout:return AlarmManager::RT_DEADLINE_RETIRE;
    case Fault::None:break;
    }
    return AlarmManager::RT_CYCLE;
}
inline bool AlreadyReported(const MotionG76SphereFeedback* receipt,std::uint64_t session,
    const MotionExecutionIdentity& identity,const MotionOwnerLease& owner,std::uint64_t frame,
    int line,int alarm,int axis) noexcept
{
    return receipt && receipt->runtimeAlarmReported && receipt->accepted && receipt->terminal &&
        !receipt->completed && receipt->runtimeFault && receipt->runtimeAlarmCode==alarm &&
        receipt->runtimeAlarmAxis==axis && receipt->runtimeAlarmSourceLine==line &&
        session && receipt->session==session && receipt->translationGeneration==frame &&
        identity.IsAssigned() && identity.source==MotionCommandSource::NC_MEMORY &&
        receipt->identity.Matches(identity) && receipt->identity.source==identity.source &&
        receipt->identity.sourceBlockId==identity.sourceBlockId && owner.IsValid() && receipt->owner.Matches(owner);
}
inline bool IsRuntimeDetail(int code) noexcept
{
    return (code>=AlarmManager::RT_INPUT && code<=AlarmManager::RT_OBSERVER_INVALID) ||
        (code>=AlarmManager::RT_PARENT_BINDING && code<=AlarmManager::RT_SPINDLE_SPEED_REQUAL);
}
inline int Process(NCG76SphereGapProcess::Reason reason) noexcept
{
    using Reason=NCG76SphereGapProcess::Reason;
    switch(reason){
    case Reason::Disabled:return AlarmManager::RT_PROC_DISABLED;
    case Reason::Configuration:return AlarmManager::RT_PROC_CONFIG;
    case Reason::Lifecycle:return AlarmManager::RT_PROC_LIFECYCLE;
    case Reason::Session:return AlarmManager::RT_PROC_SESSION;
    case Reason::Clock:return AlarmManager::RT_PROC_CLOCK;
    case Reason::Source:return AlarmManager::RT_PROC_SOURCE;
    case Reason::Power:return AlarmManager::RT_PROC_POWER;
    case Reason::Input:return AlarmManager::RT_PROC_INPUT;
    case Reason::Cancelled:return AlarmManager::RT_PROC_CANCEL;
    case Reason::Terminal:return AlarmManager::RT_PROC_END;
    case Reason::None:break;
    }
    return AlarmManager::RT_OBSERVER_INVALID;
}
inline int Select(std::uint32_t fault,const MotionG76SphereFeedback& report,const NCG76SphereCycle::Feedback& cycle) noexcept
{
    switch(fault){
    case 1U:return Input(report);
    case 2U:return AlarmManager::RT_AUTHORITY;
    case 3U:return report.session && cycle.session==report.session?Cycle(cycle):AlarmManager::RT_CYCLE;
    case 4U:return AlarmManager::RT_SETTLE;
    case 5U:return AlarmManager::RT_PARENT_TIMEOUT;
    case 6U:return AlarmManager::RT_CONTROL;
    case 7U:return AlarmManager::RT_START_TIMEOUT;
    case 8U:return AlarmManager::RT_START_TRAVEL;
    case 9U:return AlarmManager::RT_FLUSH_CONFIG;
    default:return AlarmManager::RT_CYCLE;
    }
}
}
