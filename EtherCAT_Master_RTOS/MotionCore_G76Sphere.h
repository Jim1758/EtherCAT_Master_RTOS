#pragma once
#include "NCG76SphereCycle.h"
#include "NCG76SphereRetreat.h"
#include "NCG76BallFlushRoute.h"
#include "NCG76CenterB2Route.h"
#include "NCG76SpherePath.h"
#include "NCG76SphereGapProcess.h"
#include "MotionExecutionContract.h"
#include "MotionServoHandoffDiagnostic.h"
#include "EDMCoordinatedAxes384.h"
#include "NCG76PhysicalGapAdmission.h"
// EDM386_GAP_FAULT_TRACE_BEGIN
#include "EDMGapPhysicalSource.h"
// EDM386_GAP_FAULT_TRACE_END
#include <array>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <cstring>
#include <limits>
#include <type_traits>

// EDM286 FIX1: a stationary rotary axis owns two representations: the NC
// native spelling (which may be modulo-reduced) and its accepted raw pulse.
// Prove the pair once; never reconstruct a stationary command from the angle.
namespace MotionG76SphereFixedAxes
{
inline bool SameBits(double a,double b) noexcept {return std::memcmp(&a,&b,sizeof(double))==0;}
inline bool MatchesNative(double native,double pulse,double resolution,double lead,
    bool moduloAxis,double modulo) noexcept
{
    if(!std::isfinite(native)||!std::isfinite(pulse)||!std::isfinite(resolution)||resolution<=0.0||
        !std::isfinite(lead)||lead<=0.0||(moduloAxis&&(!std::isfinite(modulo)||modulo<=0.0)))return false;
    const double ppu=resolution/lead,rawNative=pulse*lead/resolution,forward=native*ppu;
    if(!std::isfinite(ppu)||ppu<=0.0||!std::isfinite(rawNative)||!std::isfinite(forward))return false;
    if(forward==pulse||native==rawNative)return true;
    if(!moduloAxis)return false;
    double represented=std::fmod(rawNative,modulo);if(represented<0.0)represented+=modulo;
    return std::isfinite(represented)&&native==represented;
}
inline bool FeedbackNative(double referenceNative,double referencePulse,double observedPulse,
    double ppu,double& native) noexcept
{
    if(!std::isfinite(referenceNative)||!std::isfinite(referencePulse)||!std::isfinite(observedPulse)||
        !std::isfinite(ppu)||ppu<=0.0)return false;
    const double delta=observedPulse-referencePulse;
    if(!std::isfinite(delta))return false;
    // Keep signed zero and the exact frozen spelling at the reference. Do not
    // modulo the delta: a real whole-turn error must remain a whole-turn error.
    native=delta==0.0?referenceNative:referenceNative+delta/ppu;
    return std::isfinite(native);
}
inline bool CommandPulse(double native,double referenceNative,double referencePulse,double& pulse) noexcept
{
    if(!std::isfinite(native)||!std::isfinite(referenceNative)||!std::isfinite(referencePulse)||
        !SameBits(native,referenceNative))return false;
    pulse=referencePulse;return true;
}
// EDM384: a moving native auxiliary axis retains its accepted pulse origin.
// Modulo spelling belongs to admission, never to interpolation. This helper
// adds no motion permission and checks pulse rounding against the admitted
// native coordinate error budget, never against a servo arrival window.
inline bool CommandPulseRelative(double native,double referenceNative,double referencePulse,
    double ppu,double& pulse,double maximumNativeError=1.e-9) noexcept
{
    if(!std::isfinite(native)||!std::isfinite(referenceNative)||!std::isfinite(referencePulse)||
       !std::isfinite(ppu)||ppu<=0.0||!std::isfinite(maximumNativeError)||maximumNativeError<0.0)return false;
    if(SameBits(native,referenceNative)){pulse=referencePulse;return true;}
    const double nativeDelta=native-referenceNative;
    const double requestedDelta=nativeDelta*ppu;
    const double candidate=referencePulse+requestedDelta;
    const double representedDelta=candidate-referencePulse;
    if(!std::isfinite(nativeDelta)||nativeDelta==0.0||!std::isfinite(requestedDelta)||
       (requestedDelta==0.0&&nativeDelta!=0.0)||!std::isfinite(candidate)||!std::isfinite(representedDelta)||
       (representedDelta!=0.0&&(representedDelta<0.0)!=(requestedDelta<0.0)))return false;
    // The entire path's admitted native error budget also covers sub-tick
    // quantization at a large continuous pulse origin. A smaller-than-ULP
    // sub-tick may legitimately send the same pulse; it must not acquire a
    // per-increment relative-error test or silently exceed the path budget.
    const double pulseError=representedDelta-requestedDelta;
    const double nativeError=std::fabs(pulseError/ppu);
    const double reconstructed=referenceNative+representedDelta/ppu;
    if(!std::isfinite(pulseError)||!std::isfinite(nativeError)||nativeError>maximumNativeError||
       !std::isfinite(reconstructed)||std::fabs(reconstructed-native)>maximumNativeError)return false;
    pulse=candidate;return true;
}
}

// EDM293: software NIC-handoff evidence for the SIM-only observer. This is
// neither drive reception nor a discharge/work/flush completion receipt.
namespace MotionG76SphereProcessSend
{
inline bool ExactNonzeroSend(const MotionServoHandoffSample& sample,
    MotionExecutionEpoch epoch,const MotionOwnerLease& owner,std::uint32_t mask,
    std::uint64_t tick,bool physicalZManual=false,
    std::uint32_t nominalMovingMask=0xffffffffU,std::uint32_t sealedSpindles=0U) noexcept
{
    (void)physicalZManual; // Mode/source authority is checked by the parent adapter.
    const bool allowedMask=(mask&7U)==7U&&(mask&~0x3fU)==0U;
    // Old callers prove moving XYZ only. New mixed-axis callers explicitly
    // identify this tick's nonzero nominal velocity axes; a PID holding
    // correction on a fixed axis must not earn discharge-work time.
    const std::uint32_t moving=nominalMovingMask==0xffffffffU?(mask&7U):nominalMovingMask;
    if((sealedSpindles&~0x38U)||(sealedSpindles&mask)||
       (sample.slotMask&sealedSpindles)!=sealedSpindles||(sample.observedMask&sealedSpindles)!=sealedSpindles||
       (sample.sourceInputMask&sealedSpindles)!=sealedSpindles)return false;
    if(!epoch||!owner.IsValid()||!allowedMask||!moving||(moving&~mask)!=0U||!tick||!sample.sequence||!sample.frameGeneration||
       sample.sourceTick!=tick||sample.epoch!=epoch||sample.owner!=static_cast<std::uint32_t>(owner.owner)||
       sample.ownerGeneration!=owner.generation||sample.idleScope||sample.scrubbed||
       !sample.finalChecked||!sample.attempted||!sample.apiAccepted||
       (sample.slotMask&~0xffU)!=0U||(sample.slotMask&mask)!=mask||
       (sample.observedMask&mask)!=mask||(sample.sourceInputMask&mask)!=mask)return false;
    bool nonzero=false;
    // The physical PDO frame may contain logically disabled drives. Its slot
    // mask is a superset of this parent's installed logical axes; those extra
    // slots must still carry zero proposed/copied velocity, never work credit.
    for(unsigned axis=0U;axis<8U;++axis){
        if(sealedSpindles&(1U<<axis)){
            if((sample.sourceStatusWord[axis]&0x006FU)!=0x0027U||sample.sourceMode[axis]!=9||
               sample.proposedVelocity[axis]!=sample.copiedVelocity[axis])return false;
            continue; // Spindle rotation never earns EDM distance or work time.
        }
        if(!(mask&(1U<<axis))){
            if(sample.proposedVelocity[axis]!=0||sample.copiedVelocity[axis]!=0)return false;
            continue;
        }
        if((sample.sourceStatusWord[axis]&0x006FU)!=0x0027U||sample.sourceMode[axis]!=9||
           sample.proposedVelocity[axis]!=sample.copiedVelocity[axis])return false;
        if(moving&(1U<<axis))nonzero=nonzero||sample.copiedVelocity[axis]!=0;
    }
    return nonzero;
}
}

// Bound the geometry required at admission. Physical stroke headroom is
// resolved from the stopped command and frozen travel limits in Cycle.
namespace MotionG76SphereFlush
{
inline bool AxisEnvelope(const NCG76SphereRuntimeGeometry::Geometry& geometry,
    const NCG76SphereCycle::FlushConfig& config,unsigned axis,double& minimum,double& maximum,
    unsigned retreatMode=0U) noexcept
{
    double height=config.enabled?config.heightMm:0.0;
    // EDM306 admits every height this same parent may select, before any
    // ordinal begins. A later deep flush cannot widen its frozen travel bound.
    if(config.deepFlushEnabled){
        if(!config.enabled||!std::isfinite(config.deepFlushHeightMm)||config.deepFlushHeightMm<=0.0)return false;
        height=(std::max)(height,config.deepFlushHeightMm);
    }
    if(geometry.frame.physicalZManual){
        // The candidate height is limited at each stopped physical anchor.
        // Admit the nominal geometry and all required intermediate corners.
        return NCG76SphereCycle::RequiredPhysicalFlushEnvelope(geometry,retreatMode,config.enabled,axis,minimum,maximum);
    }
    // EDM307 single line/arc parents use the canonical per-kind envelope.
    // Arc B0 must cover every possible stopped tangent, and B1 is machine +Z.
    if(retreatMode!=0U||geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere)
        return NCG76SphereRetreat::AxisEnvelope(geometry,retreatMode,
            height,axis,minimum,maximum);
    if(axis>=8U)return false;
    minimum=geometry.boundsMinMCS[axis];maximum=geometry.boundsMaxMCS[axis];
    if(config.enabled&&axis<3U){
        const double offset=-geometry.axis[axis]*height;
        minimum=std::nextafter((std::min)(minimum,minimum+offset),
            -(std::numeric_limits<double>::infinity)());
        maximum=std::nextafter((std::max)(maximum,maximum+offset),
            (std::numeric_limits<double>::infinity)());
    }
    return std::isfinite(minimum)&&std::isfinite(maximum)&&minimum<=maximum;
}
}

// EDM308: the configured curve and native pumps supply one immutable
// admission ceiling. Optional program F is a separate nominal-only cap.
namespace MotionG76SphereParameterFeeds
{
inline bool Matches(const NCG76SphereCycle::Request& request,
    const NCG76SphereGapProcess::Config& config) noexcept
{
    if(request.physicalZManual!=config.physicalZManual)return false;
    if(config.orbitFeedsEnabled&&((request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere&&
        request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)||
       request.parameterFeeds||(!request.physicalZManual&&!NCG76SphereGapProcess::Valid(config))))return false;
    if(request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
       (!NCG76OrbitContour::ModeP(request.geometry)||!config.enabled||!config.signedMotionEnabled||
        !config.orbitFeedsEnabled||request.parameterFeeds))return false;
    if(request.parameterFeeds!=config.parameterFeeds)return false;
    if(!NCG76SphereCycle::ValidNominalFeedCap(request))return false;
    if(NCG76SphereCycle::IsPhysicalOrbit(request)){
        const unsigned p=request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere?50U:
            request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral?
            NCG76SphereRuntimeGeometry::SphericalSpiralMode(request.geometry):
            NCG76OrbitContour::ModeP(request.geometry);
        double orbitCeiling=0.0;
        return NCG76SphereGapProcess::ResolveOrbitMachiningCeiling(config,p,orbitCeiling)&&
            request.feedMmMin==orbitCeiling&&request.geometry.feedMmMin==orbitCeiling;
    }
    if(!request.parameterFeeds)return true;
    double ceiling=0.0;
    return NCG76SphereGapProcess::ResolveParameterMotionCeiling(config,ceiling)&&
        request.feedMmMin==ceiling&&request.geometry.feedMmMin==ceiling;
}
}

// EDM340: both sidecar and active Request retain exact, nonmodal clock data.
namespace MotionG76SphereMachiningTime
{
inline NCMachiningTime::Config Config(const NCG76SphereCycle::Request& request) noexcept
{NCMachiningTime::Config value{};value.totalLimitUs=request.totalLimitUs;value.additionalUs=request.additionalUs;return value;}
inline bool Matches(const NCMachiningTime::Config& value,const NCG76SphereCycle::Request& request) noexcept
{return NCMachiningTime::ValidConfig(value)&&NCMachiningTime::SameConfig(value,Config(request));}
// A finite E29 budget cannot publish another live/Passed/D outcome after its
// last allowed rejected sweep. Zero retains the released unlimited contract.
// Current coverage may belong to the next partial sweep; only Passed must
// expose the same final percentage as the retained completed-sweep decision.
inline bool RetryBudgetEvidenceQualified(const NCG76SphereCycle::Feedback& f,
    unsigned rounds,std::uint32_t threshold,unsigned retryLimit) noexcept
{
    if(!retryLimit)return true;
    const auto& e=f.orbitEvaluation;
    if(!NCG76OrbitCompletion::ValidConfig(rounds,threshold,retryLimit)||
       f.orbitRetryLimit!=retryLimit||f.orbitRequiredPasses!=rounds||f.orbitTargetPercentScaled!=threshold||
       f.orbitCompletionState==static_cast<std::uint8_t>(NCG76OrbitCompletion::State::RetryExhausted)||
       e.failedAttempts>retryLimit||
       !NCG76OrbitCompletion::ValidAttemptEvidence(e,f.orbitAttemptCount,rounds,threshold,f.orbitQualifiedPasses))return false;
    return f.orbitCompletionState!=static_cast<std::uint8_t>(NCG76OrbitCompletion::State::Passed)||
        (e.lastAvailable&&e.lastAccepted&&f.orbitPercentAvailable&&e.lastPercentScaled==f.orbitPercentScaled);
}
// EDM366: process failure is a distinct, physically completed whole-sweep
// outcome. This is not a Passed inspection, a D endpoint or a runtime fault.
inline bool RetryExhaustionStateQualified(const NCG76SphereCycle::Feedback& f,
    unsigned rounds,std::uint32_t threshold,unsigned retryLimit) noexcept
{
    using namespace NCMachiningTime;
    const auto& e=f.orbitEvaluation;
    if(!rounds||!retryLimit||!NCG76OrbitCompletion::ValidConfig(rounds,threshold,retryLimit)||
       !f.session||!f.tick||f.orbitRetryLimit!=retryLimit||
       f.orbitRequiredPasses!=rounds||f.orbitTargetPercentScaled!=threshold||
       f.orbitCompletionState!=static_cast<std::uint8_t>(NCG76OrbitCompletion::State::RetryExhausted)||
       f.phase!=NCG76SphereCycle::Phase::Complete||f.fault!=NCG76SphereCycle::Fault::None||
       f.timeLimitReached||f.timedCompletion||f.held||f.holdActive||f.flushActive||
       f.gapHistoryActive||f.inspectionJogActive||f.orbitCompletionActive||
       !f.orbitPercentAvailable||f.orbitPercentScaled>=threshold||f.orbitQualifiedPasses!=0U||
       !e.lastAvailable||e.lastAccepted||e.failedAttempts!=static_cast<std::uint64_t>(retryLimit)+1ULL||
       e.lastPercentScaled!=f.orbitPercentScaled||
       !NCG76OrbitCompletion::ValidAttemptEvidence(e,f.orbitAttemptCount,rounds,threshold,0U)||
       !ValidConfig({f.totalLimitUs,f.additionalUs})||f.totalElapsedUs>f.totalLimitUs||
       f.additionalElapsedUs!=f.additionalUs||f.totalPauseReason||f.additionalPauseReason||
       f.timePhase!=static_cast<std::uint8_t>(TimePhase::Completed))return false;
    if(f.totalLimitUs?(f.totalElapsedUs>=f.totalLimitUs||
        f.totalTimerState!=static_cast<std::uint8_t>(TimerState::Completed)):f.totalTimerState!=0U)return false;
    if(f.additionalUs?f.additionalTimerState!=static_cast<std::uint8_t>(TimerState::Completed):
        f.additionalTimerState!=0U)return false;
    return f.finishRequiredCount==0U&&f.finishVerifiedCount==0U&&f.finishAttemptCount==0ULL&&
        f.finishForcedCompletedCount==0ULL&&f.finishReworkCount==0ULL&&f.finishPhase==0U&&!f.finishActive;
}
inline bool RetryExhaustionQualified(const NCG76SphereCycle::Feedback& f,
    const NCG76SphereCycle::Request& r) noexcept
{
    return RetryExhaustionStateQualified(f,r.orbitInspectionRounds,r.orbitThresholdScaled,r.orbitRetryLimit)&&
        r.session&&f.session==r.session&&f.totalLimitUs==r.totalLimitUs&&f.additionalUs==r.additionalUs&&
        r.geometry.valid&&(r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere||
            r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour||
            r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)&&
        f.completedLayers==r.geometry.circleLayerCount;
}
// EDM359: D is a successful timed end, independently identified from a
// fulfilled H/L finish. The original admitted geometry is never rewritten.
inline bool TimeLimitReachedQualified(const NCG76SphereCycle::Feedback& f,
    const NCG76SphereCycle::Request& r) noexcept
{
    using namespace NCMachiningTime;
    if(!f.timeLimitReached||!r.session||f.session!=r.session||!f.tick||
       !r.totalLimitUs||!ValidConfig(Config(r))||f.fault!=NCG76SphereCycle::Fault::None||
       f.totalLimitUs!=r.totalLimitUs||f.totalElapsedUs!=r.totalLimitUs||
       f.totalTimerState!=static_cast<std::uint8_t>(TimerState::Completed)||f.totalPauseReason!=0U||
       f.additionalUs!=r.additionalUs||f.additionalElapsedUs>r.additionalUs||
       (f.timePhase!=static_cast<std::uint8_t>(TimePhase::TimedFinishing)&&
        f.timePhase!=static_cast<std::uint8_t>(TimePhase::Completed)))return false;
    if(!r.additionalUs){
        if(f.additionalElapsedUs||f.additionalTimerState||f.additionalPauseReason)return false;
    }else if(f.additionalElapsedUs==r.additionalUs){
        if(f.additionalTimerState!=static_cast<std::uint8_t>(TimerState::Completed)||f.additionalPauseReason)return false;
    }else if(f.additionalTimerState!=static_cast<std::uint8_t>(TimerState::Paused)||
             f.additionalPauseReason!=static_cast<std::uint8_t>(PauseReason::Fault))return false;
    if(!NCG76OrbitCompletion::ValidConfig(r.orbitInspectionRounds,r.orbitThresholdScaled,r.orbitRetryLimit)||
       f.orbitRetryLimit!=r.orbitRetryLimit||
       !RetryBudgetEvidenceQualified(f,r.orbitInspectionRounds,r.orbitThresholdScaled,r.orbitRetryLimit)||
       f.orbitRequiredPasses!=r.orbitInspectionRounds||f.orbitTargetPercentScaled!=r.orbitThresholdScaled||
       f.orbitCompletionActive||f.orbitPercentAvailable||f.orbitPercentScaled||
       f.orbitQualifiedPasses>r.orbitInspectionRounds||f.orbitAttemptCount<f.orbitQualifiedPasses)return false;
    if(r.orbitInspectionRounds){
        if(f.orbitCompletionState!=static_cast<std::uint8_t>(NCG76OrbitCompletion::State::StoppedByTime))return false;
    }else if(f.orbitCompletionState||f.orbitQualifiedPasses||f.orbitAttemptCount)return false;
    if(f.finishRequiredCount>99U||f.finishVerifiedCount>f.finishRequiredCount||
       f.finishForcedCompletedCount>f.finishAttemptCount||f.finishVerifiedCount>f.finishForcedCompletedCount||
       f.finishActive)return false;
    if(f.finishRequiredCount){
        if(f.finishPhase!=static_cast<std::uint8_t>(NCG76SphereCycle::FinishPhase::StoppedByTime))return false;
    }else if(f.finishPhase||f.finishVerifiedCount||f.finishAttemptCount||
             f.finishForcedCompletedCount||f.finishReworkCount)return false;
    return true;
}
inline bool TimedCompletionQualified(const NCG76SphereCycle::Feedback& f,
    const NCG76SphereCycle::Request& r) noexcept
{
    return f.timedCompletion&&TimeLimitReachedQualified(f,r)&&
        f.phase==NCG76SphereCycle::Phase::Complete&&
        f.timePhase==static_cast<std::uint8_t>(NCMachiningTime::TimePhase::Completed)&&
        !f.held&&!f.holdActive&&!f.flushActive&&!f.gapHistoryActive&&!f.inspectionJogActive;
}
inline bool TerminalQualified(const NCG76SphereCycle::Feedback& feedback,const NCG76SphereCycle::Request& request) noexcept
{
    if(!NCG76OrbitCompletion::ValidConfig(request.orbitInspectionRounds,request.orbitThresholdScaled,request.orbitRetryLimit)||
       feedback.orbitRetryLimit!=request.orbitRetryLimit)return false;
    if(feedback.orbitCompletionState==static_cast<std::uint8_t>(NCG76OrbitCompletion::State::RetryExhausted))
        return RetryExhaustionQualified(feedback,request);
    if(!RetryBudgetEvidenceQualified(feedback,request.orbitInspectionRounds,
        request.orbitThresholdScaled,request.orbitRetryLimit))return false;
    if(feedback.timeLimitReached||feedback.timedCompletion)
        return TimedCompletionQualified(feedback,request);
    using namespace NCMachiningTime;
    if(feedback.orbitRequiredPasses!=request.orbitInspectionRounds||
       feedback.orbitTargetPercentScaled!=request.orbitThresholdScaled)return false;
    if(request.orbitInspectionRounds){
        if(request.orbitInspectionRounds>99U||request.orbitThresholdScaled<10000000U||request.orbitThresholdScaled>100000000U||
           feedback.orbitCompletionState!=4U||feedback.orbitCompletionActive||!feedback.orbitPercentAvailable||
           feedback.orbitQualifiedPasses!=request.orbitInspectionRounds||
           feedback.orbitAttemptCount<feedback.orbitQualifiedPasses||
           feedback.orbitPercentScaled<request.orbitThresholdScaled||feedback.orbitPercentScaled>100000000U)return false;
    }else if(request.orbitThresholdScaled||feedback.orbitCompletionState||feedback.orbitCompletionActive||
        feedback.orbitPercentAvailable||feedback.orbitPercentScaled||feedback.orbitQualifiedPasses||feedback.orbitAttemptCount)return false;
    if(feedback.totalLimitUs!=request.totalLimitUs||feedback.additionalUs!=request.additionalUs||
       feedback.totalElapsedUs>request.totalLimitUs||feedback.additionalElapsedUs>request.additionalUs)return false;
    if(!request.totalLimitUs&&!request.additionalUs)
        return feedback.totalElapsedUs==0ULL&&feedback.additionalElapsedUs==0ULL&&
            feedback.totalTimerState==0U&&feedback.additionalTimerState==0U&&
            feedback.timePhase==(request.orbitInspectionRounds?static_cast<std::uint8_t>(TimePhase::Completed):0U);
    if(feedback.timePhase!=static_cast<std::uint8_t>(TimePhase::Completed))return false;
    if(request.totalLimitUs?(feedback.totalTimerState!=static_cast<std::uint8_t>(TimerState::Completed)||
        feedback.totalElapsedUs>=request.totalLimitUs):feedback.totalTimerState!=0U)return false;
    return request.additionalUs?(feedback.additionalTimerState==static_cast<std::uint8_t>(TimerState::Completed)&&
        feedback.additionalElapsedUs==request.additionalUs):feedback.additionalTimerState==0U;
}
}

enum class MotionG76SphereAdmissionGate : std::uint8_t
{
    None,Request,Frame,Compensation,OwnerDrain,AxisConfiguration,NativeBaseline,
    Travel,RuntimeRequest,Reservation,Publication,Enqueue,FlushEnvelope,DrainProof
};
struct MotionG76SphereAdmission
{
    MotionG76SphereAdmissionGate gate=MotionG76SphereAdmissionGate::None;
    int axis=-1;
};
inline const char* MotionG76SphereAdmissionGateName(MotionG76SphereAdmissionGate gate) noexcept
{
    switch(gate){
    case MotionG76SphereAdmissionGate::None:return "NONE";
    case MotionG76SphereAdmissionGate::Request:return "REQUEST";
    case MotionG76SphereAdmissionGate::Frame:return "FRAME";
    case MotionG76SphereAdmissionGate::Compensation:return "COMPENSATION";
    case MotionG76SphereAdmissionGate::DrainProof:return "DRAIN_PROOF";
    case MotionG76SphereAdmissionGate::OwnerDrain:return "OWNER_OR_DRAIN";
    case MotionG76SphereAdmissionGate::AxisConfiguration:return "AXIS_CONFIG";
    case MotionG76SphereAdmissionGate::NativeBaseline:return "NATIVE_BASELINE";
    case MotionG76SphereAdmissionGate::Travel:return "TRAVEL";
    case MotionG76SphereAdmissionGate::RuntimeRequest:return "RUNTIME_REQUEST";
    case MotionG76SphereAdmissionGate::Reservation:return "RESERVATION";
    case MotionG76SphereAdmissionGate::Publication:return "PUBLICATION";
    case MotionG76SphereAdmissionGate::Enqueue:return "ENQUEUE";
    case MotionG76SphereAdmissionGate::FlushEnvelope:return "FLUSH_ENVELOPE";
    default:return "UNKNOWN";}
}

// EDM296: bounded observations only; these fields never grant motion authority.
enum class MotionG76SphereInputStage : std::uint8_t {None,Observe,Admission,Step};
enum class MotionG76SphereInputGate : std::uint8_t
{
    None,ClaimMissing,RequestUnavailable,SessionMissing,PdoCycleInvalid,PdoNotContiguous,
    PowerNotInhibited,ClockInvalid,ClockFrequencyMissing,ClockTimeMissing,ContextsMissing,
    AxisMissing,AxisFirstCycle,AxisFault,AxisLag,ServoSnapshotUnavailable,ServoStatus,ServoMode,
    ScalePointerMissing,ScaleNonfinite,ScaleDeviation,NominalNonfinite,NativeNonfinite,
    InputSourceInvalid,InputPdoInvalid,InputPowerNotInhibited,InputTickMismatch,InputScopeMismatch,
    AdmissionTickMissing,AdmissionTimeMissing,AdmissionCancelled,AdmissionPhysicalSequenceMismatch,
    AdmissionTickBackwards,AdmissionActualNonfinite
};
namespace MotionG76SphereInputFlags
{
enum : std::uint32_t {
    Claim=1U,Running=2U,RequestRead=4U,PdoCycleValid=8U,Contiguous=16U,
    PowerInhibited=32U,ClockValid=64U,ClockFrequency=128U,ClockNow=256U,Contexts=512U,
    SourceValid=1024U,InputPdoValid=2048U,InputPowerInhibited=4096U,Cancelled=8192U,
    TickMatches=16384U,ScopeMatches=32768U,PhysicalSequenceMatches=65536U,AdmissionTickValid=131072U
};
}
struct MotionG76SphereInputDiagnostic
{
    std::uint64_t tick=0ULL,inputTick=0ULL,physicalSequence=0ULL,nowUs=0ULL,clockFrequency=0ULL;
    std::uint64_t inputSession=0ULL,expectedSession=0ULL;
    MotionExecutionIdentity inputIdentity{};
    std::uint32_t flags=0U,validAxisMask=0U;
    std::int32_t rawPosition=0;
    std::uint16_t statusWord=0U;
    MotionG76SphereInputStage stage=MotionG76SphereInputStage::None;
    MotionG76SphereInputGate gate=MotionG76SphereInputGate::None;
    std::int8_t axis=-1,mode=0;
    bool valid=false;
    NCG76SphereCycle::Phase phaseBeforeFault=NCG76SphereCycle::Phase::Idle;
    bool returnGapWorkBeforeFault=false,emptyRxProved=false;
};
// EDM386_GAP_FAULT_TRACE_BEGIN
// First-fault data copied before cancellation. Never a source of permission.
// Conversion is recomputed by P50 from these immutable values, outside RT.
struct MotionG76SphereGapInputFault
{
    EDMAnalogInput::Snapshot sample{};
    EDMGapInput::Profile profile{};
    std::uint64_t adapterSequence=0ULL,adapterCapturedUs=0ULL;
    std::uint64_t frameSequence=0ULL,frameCapturedUs=0ULL;
    EDM63::State adapterState=EDM63::State::AwaitBegin;
    EDM63::Reason adapterReason=EDM63::Reason::AwaitBegin;
    bool captured=false,readSucceeded=false,profileConfigured=false,sourceReady=false;
};
static_assert(sizeof(MotionG76SphereGapInputFault)<=320U,"First GAP fault must remain bounded.");
static_assert(std::is_trivially_copyable<MotionG76SphereGapInputFault>::value,"GAP fault must be plain data.");
// EDM386_GAP_FAULT_TRACE_END
static_assert(sizeof(MotionG76SphereInputDiagnostic)<=128U,"P50 first input fault must remain a bounded small value.");
static_assert(std::is_trivially_copyable<MotionG76SphereInputDiagnostic>::value,"P50 input diagnostics must remain POD transport data.");
inline const char* MotionG76SphereInputStageName(MotionG76SphereInputStage stage) noexcept
{
    switch(stage){case MotionG76SphereInputStage::None:return "NONE";
    case MotionG76SphereInputStage::Observe:return "OBSERVE";case MotionG76SphereInputStage::Admission:return "ADMISSION";
    case MotionG76SphereInputStage::Step:return "STEP";default:return "UNKNOWN";}
}
inline const char* MotionG76SphereInputGateName(MotionG76SphereInputGate gate) noexcept
{
    switch(gate){
#define G76_INPUT_GATE_NAME(name) case MotionG76SphereInputGate::name:return #name
    G76_INPUT_GATE_NAME(None);G76_INPUT_GATE_NAME(ClaimMissing);G76_INPUT_GATE_NAME(RequestUnavailable);
    G76_INPUT_GATE_NAME(SessionMissing);G76_INPUT_GATE_NAME(PdoCycleInvalid);G76_INPUT_GATE_NAME(PdoNotContiguous);
    G76_INPUT_GATE_NAME(PowerNotInhibited);G76_INPUT_GATE_NAME(ClockInvalid);G76_INPUT_GATE_NAME(ClockFrequencyMissing);
    G76_INPUT_GATE_NAME(ClockTimeMissing);G76_INPUT_GATE_NAME(ContextsMissing);G76_INPUT_GATE_NAME(AxisMissing);
    G76_INPUT_GATE_NAME(AxisFirstCycle);G76_INPUT_GATE_NAME(AxisFault);G76_INPUT_GATE_NAME(AxisLag);
    G76_INPUT_GATE_NAME(ServoSnapshotUnavailable);G76_INPUT_GATE_NAME(ServoStatus);G76_INPUT_GATE_NAME(ServoMode);
    G76_INPUT_GATE_NAME(ScalePointerMissing);G76_INPUT_GATE_NAME(ScaleNonfinite);G76_INPUT_GATE_NAME(ScaleDeviation);
    G76_INPUT_GATE_NAME(NominalNonfinite);G76_INPUT_GATE_NAME(NativeNonfinite);G76_INPUT_GATE_NAME(InputSourceInvalid);
    G76_INPUT_GATE_NAME(InputPdoInvalid);G76_INPUT_GATE_NAME(InputPowerNotInhibited);G76_INPUT_GATE_NAME(InputTickMismatch);
    G76_INPUT_GATE_NAME(InputScopeMismatch);G76_INPUT_GATE_NAME(AdmissionTickMissing);G76_INPUT_GATE_NAME(AdmissionTimeMissing);
    G76_INPUT_GATE_NAME(AdmissionCancelled);G76_INPUT_GATE_NAME(AdmissionPhysicalSequenceMismatch);
    G76_INPUT_GATE_NAME(AdmissionTickBackwards);G76_INPUT_GATE_NAME(AdmissionActualNonfinite);
#undef G76_INPUT_GATE_NAME
    default:return "UNKNOWN";}
}

enum class MotionG76TransportMissDisposition : std::uint8_t {
    None, Paused, Resumed, LimitExceeded, StateNotEligible, RequalificationFailed
};

enum class MotionG76RecoveryQualification : std::uint8_t {
    None, AwaitingSource, AwaitingSafeGap, AwaitingZero, InputRejected,
    AxisMoving, Settling, PositionMismatch, PathInterlock, AwaitingSpindle,
    OutputHandoff, Ready
};

// Called only with fresh, scoped feedback while the group's zero image is
// fenced. A five-frame range bounds motion over four intervals without
// making one encoder-count difference on one interval the release decision.
struct MotionG76DropoutPulseWindow
{
    enum class Result { Awaiting, Stable, Moving, Invalid };

    void Reset() noexcept
    {
        lastTick_ = 0ULL;
        mask_ = 0U;
        count_ = next_ = 0U;
        axis_ = -1;
        spanPulses_ = 0.0;
    }

    Result Observe(std::uint64_t tick, const NCG76SphereCycle::Point8& pulseFeedback, std::uint32_t mask) noexcept
    {
        if (!tick || !mask || (mask & ~0xffU) || (lastTick_ && tick <= lastTick_)) {
            Reset();
            return Result::Invalid;
        }
        if (mask != mask_ || (lastTick_ && tick - lastTick_ != 1ULL)) Reset();
        for (unsigned i = 0U; i < pulseFeedback.size(); ++i) {
            if ((mask & (1U << i)) && !std::isfinite(pulseFeedback[i])) {
                Reset();
                return Result::Invalid;
            }
        }
        lastTick_ = tick;
        mask_ = mask;
        history_[next_] = pulseFeedback;
        if (++next_ == SampleLimit) next_ = 0U;
        if (count_ < SampleLimit) ++count_;
        if (count_ < SampleLimit) return Result::Awaiting;

        axis_ = -1;
        spanPulses_ = 0.0;
        for (unsigned i = 0U; i < pulseFeedback.size(); ++i) {
            if (!(mask & (1U << i))) continue;
            double low = pulseFeedback[i], high = pulseFeedback[i];
            for (const auto& sample : history_) {
                if (sample[i] < low) low = sample[i];
                if (sample[i] > high) high = sample[i];
            }
            const double span = high - low;
            if (!std::isfinite(span)) {
                Reset();
                return Result::Invalid;
            }
            if (axis_ < 0 || span > spanPulses_) {
                axis_ = static_cast<int>(i);
                spanPulses_ = span;
            }
        }
        return spanPulses_ > MaximumSpanPulses ? Result::Moving : Result::Stable;
    }

    std::uint8_t Count() const noexcept { return count_; }
    int Axis() const noexcept { return axis_; }
    double SpanPulses() const noexcept { return spanPulses_; }

private:
    static constexpr std::uint8_t SampleLimit = 5U;
    static constexpr double MaximumSpanPulses = 4.0;
    std::array<NCG76SphereCycle::Point8, SampleLimit> history_{};
    std::uint64_t lastTick_ = 0ULL;
    std::uint32_t mask_ = 0U;
    std::uint8_t count_ = 0U, next_ = 0U;
    int axis_ = -1;
    double spanPulses_ = 0.0;
};

// EDM286: one custom AIR parent. Internal layers/HOLD legs never enter the
// NC ledger. All feedback is published by the RT owner as a bounded value.
struct MotionG76SphereFeedback
{
    NCG76SphereCycle::Feedback cycle{};
    NCG76SphereGapProcess::Feedback processShadow{};
    MotionExecutionIdentity identity{};
    MotionOwnerLease owner{};
    std::array<double,8U> endpointMCS{},commandMCS{},velocityNative{},actualMCS{};
    // EDM359: separately published RT completion goal; the admitted source
    // target remains immutable even when D ends before reaching that target.
    std::array<double,8U> timedCompletionEndpoint{};
    std::array<double,8U> holdRetreatAnchorMCS{},holdProcessPointMCS{};
    bool holdInspectionJogReady=false,holdRecoveryResumeReady=false;
    std::uint16_t transportStandstillSamples=0U; // Saturated observation in the existing alignment gap.
    std::uint32_t holdInspectionAxisMask=0U;
    // Diagnostic copy of the producer's installed-window-clamped tolerances;
    // feedback never grants start authority or changes the frozen request.
    double positionToleranceMm=0.0,rotaryToleranceDeg=0.0;
    std::uint64_t session=0ULL,inputSequence=0ULL,holdSequence=0ULL,startSequence=0ULL;
    // EDM307: RT-published lineage of the completed analytic parent. These
    // values do not authorize a continuation without exact endpoint/drain
    // release and matching owner, epoch, adjacent source and frozen config.
    std::uint64_t translationGeneration=0ULL;
    std::uint64_t initialIntervalWorkUs=0ULL,completedFlushOffset=0ULL;
    // Observations only: the loader's consumed endpoint release is authority.
    std::uint64_t previousParentSession=0ULL;
    std::int32_t previousParentPC=-1;
    NCG76SphereRuntimeGeometry::Kind nominalKind=NCG76SphereRuntimeGeometry::Kind::Sphere;
    std::int8_t runtimeAlarmAxis=-1;
    std::uint16_t runtimeAlarmCode=0U;
    std::uint32_t runtimeFault=0U;
    std::int32_t runtimeAlarmSourceLine=0;
    MotionG76SphereInputDiagnostic firstInputFault{};
    // EDM386_GAP_FAULT_TRACE_BEGIN
    MotionG76SphereGapInputFault firstGapInputFault{};
    // EDM386_GAP_FAULT_TRACE_END
    std::uint32_t inputValidAxisMask=0U;
    bool accepted=false,started=false,terminal=false,completed=false,endpointCommitted=false;
    // RT receipt: deadline braking, physical zero settle and group retirement all succeeded.
    bool timeLimitStopped=false;
    // RT receipts for a qualified short which exhausted every legal retreat.
    // The timer and source evidence survive observer withdrawal on the fault.
    bool shortRetreatBoundaryStopped=false,shortRetreatBoundaryWaiting=false;
    bool shortRetreatBoundaryShortValid=false,shortRetreatBoundaryShortActive=false;
    std::uint8_t shortRetreatBoundaryPhase=0U;
    std::uint8_t transportStopSpanQuarterPulses=0U; // Existing pad. 255 indicates saturation.
    std::uint32_t shortRetreatBoundaryElapsedUs=0U,shortRetreatBoundaryTimeoutUs=0U;
    double shortRetreatBoundaryVoltageV=0.0,shortRetreatBoundaryDemandMmMin=0.0;
    std::uint64_t transportPauseTick=0ULL,transportResumeTick=0ULL;
    std::uint32_t transportPauseCount=0U,transportRetryCount=0U;
    std::uint64_t transportLastRetryTick=0ULL,transportPauseBudgetUs=0ULL;
    // Historical last-valid collision observation captured before a loss.
    // The sample flag never asserts that GAP is valid in the missing exchange.
    std::uint64_t transportLastValidTick=0ULL;
    std::int32_t transportLastValidGapMv=0;
    bool transportLastValidShort=false,transportLastValidSample=false;
    bool transportShortBlocked=false,transportBudgetExpired=false;
    bool transportPaused=false;
    bool runtimeAlarmReported=false; // This RT terminal fault called AlarmManager::Trigger.
    MotionG76RecoveryQualification transportQualification=MotionG76RecoveryQualification::None;
    bool transportMechanicalStopped=false;
    // Two existing 32-bit alignment slots carry an exact RT station without
    // moving the fields consumed by the other feedback readers.
    std::uint32_t layeredWashFloorHigh=0xbff00000U; // -1.0 means absent.
    // Separate RT receipts; birth process generation and physical PID banks stay immutable.
    std::uint64_t liveCurveTuningGeneration=0ULL,liveFlushTuningGeneration=0ULL;
    // Distinct receipts: immediate recipe/curve, whole flush configuration,
    // and G76 criteria. They never replace birth geometry/source authority.
    std::uint64_t liveRecipeSequence=0ULL,liveFlushRecipeSequence=0ULL,liveOrbitRecipeSequence=0ULL;
    // RT-owned return-control observations only; no motion or E5 authority.
    std::uint32_t returnGapCaptureCount=0U,returnGapHandoffCount=0U;
    bool returnGapControlActive=false,returnGapHandoffPending=false;
    // Persistent auxiliary-work context, also retained as a successful D
    // endpoint receipt. The canonical cursor remains in cycle.nominal*.
    bool returnGapMachiningActive=false;
    std::int8_t transportStopPulseAxis=-1; // Existing pad. No full short window when negative.
    std::uint32_t layeredWashFloorLow=0U;
    double returnGapMachiningTopZ=0.0;
    double returnGapMachiningLengthMm=0.0;
    std::uint8_t returnGapMachiningReturnPhase=0U;
    // Bounded misses use the existing padding before the double-aligned stations.
    std::uint8_t transportMissCount=0U,transportMissPeak=0U,transportMissLimit=0U;
    MotionG76TransportMissDisposition transportMissDisposition=MotionG76TransportMissDisposition::None;
    // These observation fields fit the existing three-byte alignment gap.
    std::int8_t macroGainRegion=0;
    std::uint16_t macroAppliedE=0;
    double returnGapMachiningStartStationMm=0.0,returnGapMachiningEndStationMm=0.0;
    void SetLayeredWashFloor(double station) noexcept
    {
        std::uint64_t bits=0ULL;
        static_assert(sizeof(bits)==sizeof(station),"The retained station requires native 64-bit precision.");
        std::memcpy(&bits,&station,sizeof(bits));
        layeredWashFloorHigh=static_cast<std::uint32_t>(bits>>32U);
        layeredWashFloorLow=static_cast<std::uint32_t>(bits);
    }
    double LayeredWashFloor() const noexcept
    {
        const std::uint64_t bits=(static_cast<std::uint64_t>(layeredWashFloorHigh)<<32U)|layeredWashFloorLow;
        double station=0.0;
        std::memcpy(&station,&bits,sizeof(bits));return station;
    }

};
static_assert(offsetof(MotionG76SphereFeedback,runtimeFault)==offsetof(MotionG76SphereFeedback,nominalKind)+4U,
    "RT alarm detail must fit the existing feedback alignment gap.");
static_assert(offsetof(MotionG76SphereFeedback,firstInputFault)==offsetof(MotionG76SphereFeedback,runtimeFault)+8U,
    "Fault source line must fit the existing input-alignment gap.");
static_assert(sizeof(MotionG76SphereFeedback)<=2048U,"P50 diagnostics must fit the existing bounded feedback channel.");

namespace MotionG76SphereShortRetreat
{
inline bool StoppedQualified(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request) noexcept
{
    const auto& f=report.cycle;
    if(!request.physicalZManual||!report.shortRetreatBoundaryStopped||!report.accepted||
       !report.started||!report.terminal||report.completed||report.endpointCommitted||
       report.runtimeFault!=11U||!request.session||report.session!=request.session||
       f.session!=request.session||!f.tick||f.phase!=NCG76SphereCycle::Phase::Fault||
       f.fault!=NCG76SphereCycle::Fault::ShortRetreatBoundaryTimeout||
       !report.shortRetreatBoundaryShortValid||!report.shortRetreatBoundaryShortActive||
       !report.shortRetreatBoundaryTimeoutUs||
       report.shortRetreatBoundaryElapsedUs<report.shortRetreatBoundaryTimeoutUs||
       !report.processShadow.sourceSequence||
       !std::isfinite(report.shortRetreatBoundaryVoltageV)||
       !std::isfinite(report.shortRetreatBoundaryDemandMmMin)||report.shortRetreatBoundaryDemandMmMin>=0.0)
        return false;
    for(unsigned i=0U;i<8U;++i)
        if(!std::isfinite(report.commandMCS[i])||!std::isfinite(report.actualMCS[i])||
           report.velocityNative[i]!=0.0)return false;
    return true;
}
}

namespace MotionG76SphereMachiningTime
{
// Bind the successful D receipt to the actual final commanded endpoint.
// This adds no authority: callers still prove identity/owner/epoch, fresh
// physical zero settlement, the terminal ledger and exact drain/barrier.
inline bool TimedCompletionEndpointMatches(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request) noexcept
{
    if(!TimedCompletionQualified(report.cycle,request)||
       std::memcmp(report.endpointMCS.data(),report.timedCompletionEndpoint.data(),sizeof(report.endpointMCS))!=0)
        return false;
    const auto& g=request.geometry;const auto& f=report.cycle;
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||report.returnGapMachiningActive)return true;
    using P=NCG76SphereCycle::Phase;
    if(f.nominalPhase==P::Orbit||f.nominalPhase==P::ReturnCenter)
        return std::memcmp(report.endpointMCS.data(),g.endMCS.data(),sizeof(report.endpointMCS))==0;
    if(f.nominalPhase!=P::InitialDepth||!std::isfinite(f.nominalProgressMm)||
       !std::isfinite(f.nominalLengthMm)||f.nominalLengthMm<=0.0||
       f.nominalProgressMm<0.0||f.nominalProgressMm>f.nominalLengthMm||
       std::fabs(f.nominalLengthMm-g.travelMm)>g.arithmeticErrorBoundMm)return false;
    NCG76SphereRetreat::Span span{};NCG76SphereCycle::Point8 point{},center{};
    if(!NCG76SphereRetreat::GetSpan(g,NCG76SphereRetreat::Stage::InitialDepth,0U,span)||
       !NCG76SphereRetreat::Evaluate(g,span,f.nominalProgressMm/f.nominalLengthMm,point,center))return false;
    for(unsigned a=0U;a<8U;++a){
        const double budget=a<3U?g.arithmeticErrorBoundMm:0.0;
        if(!std::isfinite(report.endpointMCS[a])||std::fabs(point[a]-report.endpointMCS[a])>budget)return false;
    }
    return true;
}
// Reconstruct the immutable canonical work checkpoint and the exact analytic
// return stroke. These observations never replace source/owner/zero proofs.
inline bool AuxiliaryCanonicalCheckpoint(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request,NCG76SphereRetreat::Span& span,
    NCG76SphereCycle::Point8& point,NCG76SphereCycle::Point8& center) noexcept
{
    using P=NCG76SphereCycle::Phase;using S=NCG76SphereRetreat::Stage;
    const auto& f=report.cycle;const auto& g=request.geometry;
    S stage{};
    if(f.nominalPhase==P::ContourNominal)stage=S::ContourNominal;
    else if(f.nominalPhase==P::ContourFinish)stage=S::ContourFinish;
    else if(f.nominalPhase>=P::InitialDepth&&f.nominalPhase<=P::AdvanceCenter)
        stage=static_cast<S>(static_cast<unsigned>(f.nominalPhase)-static_cast<unsigned>(P::InitialDepth));
    else return false;
    const bool sectorOrbit=g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&
        NCG76SphereRuntimeGeometry::QuadrantRestricted(g)&&stage==S::Orbit;
    const unsigned piece=sectorOrbit?f.nominalPieceIndex:NCG76SphereRetreat::NoPiece;
    if((sectorOrbit&&piece>=NCG76SphereRuntimeGeometry::QuadrantPieceCount(g))||
       !std::isfinite(f.nominalProgressMm)||!std::isfinite(f.nominalLengthMm)||f.nominalLengthMm<=0.0||
       f.nominalProgressMm<0.0||f.nominalProgressMm>f.nominalLengthMm||
       !NCG76SphereRetreat::GetSpan(g,stage,f.layerIndex,span,piece)||
       std::fabs(f.nominalLengthMm-span.length)>8.0*g.arithmeticErrorBoundMm)return false;
    return NCG76SphereRetreat::Evaluate(g,span,f.nominalProgressMm/f.nominalLengthMm,point,center);
}
// Each acknowledged nested wash can add another E6 on the same visited route.
// The live root floor witnesses the exact interval, including those earlier washes.
inline bool UsesLayeredWashFloor(const NCG76SphereCycle::Request& request,
    const NCG76SphereCycle::Feedback& feedback) noexcept
{
    const auto& g=request.geometry;
    return NCG76SphereRetreat::LayeredSphereWash(g,request.retreatMode)||
        (request.retreatMode==2U&&feedback.flushCenterRoute&&
         (NCG76SphereRuntimeGeometry::SphericalSpiralMode(g)!=0U||
          (g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&feedback.flushPreviousParentsUsed==0U)));
}
inline bool LayeredWashFloorQualified(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request,double origin,double start,double tolerance) noexcept
{
    const auto& f=report.cycle;
    const double floor=report.LayeredWashFloor();
    const double allowance=NCG76SphereCycle::MaximumFlushHeightMm(request)*f.flushCount;
    if(f.flushPreviousParentsUsed!=0U){
        // A pole-first B2 reaches this block's exact entry before borrowing.
        // The accepted return has already re-entered its own shaft or spiral.
        if(request.retreatMode!=2U||NCG76SphereRuntimeGeometry::SphericalSpiralMode(request.geometry)==0U||
           !f.flushCenterRoute||!f.holdRecoveryEnabled||f.previousParentHistoryActive||floor!=0.0||
           f.flushPreviousParentsUsed>f.holdAvailableCount||f.holdAvailableCount>15U)return false;
    }
    return f.retreatMode==request.retreatMode&&f.flushCount!=0U&&
        std::isfinite(floor)&&std::isfinite(allowance)&&allowance>0.0&&floor>=0.0&&
        floor<f.flushAnchorStationMm&&floor<=start+tolerance&&floor>=origin-allowance-tolerance;
}
inline bool CenterB2TimedStroke(const NCG76SphereCycle::Request& request,
    const MotionG76SphereFeedback& report,const NCG76SphereRetreat::Span& captured,
    double start,double end,double station,double tolerance,
    NCG76SphereCycle::Point8& endpoint,NCG76SphereCycle::Point8& top) noexcept
{
    using namespace NCG76CenterB2Route;
    const auto& g=request.geometry;const auto& feedback=report.cycle;
    const bool layered=NCG76SphereRetreat::LayeredSphereWash(g,request.retreatMode);
    Route route{};double anchor=0.0,floor=0.0,applied=0.0;
    if((!layered&&request.retreatMode!=2U)||feedback.retreatMode!=request.retreatMode||
       !Bind(g,captured.stage,captured.layer,captured.pieceIndex,feedback.nominalProgressMm,
            feedback.nominalLengthMm,route,anchor,feedback.completedLayers>captured.layer)||
       !std::isfinite(feedback.flushAnchorStationMm)||std::fabs(anchor-feedback.flushAnchorStationMm)>tolerance||
       end>anchor+tolerance)return false;
    if(UsesLayeredWashFloor(request,feedback)){
        const double origin=request.retreatMode==4U?anchor:(std::min)(route.lead,anchor);
        if(!LayeredWashFloorQualified(report,request,origin,start,tolerance))return false;
    }else if(!Plan(route,anchor,NCG76SphereCycle::MaximumFlushHeightMm(request),floor,applied)||
             start<floor-tolerance)return false;
    // Each recorded motion is a single axial, spoke, circular or meridian
    // stroke. Merely agreeing at a seam cannot connect two such strokes.
    NCG76SphereRetreat::Span first{},last{},firstLocal{},lastLocal{};
    return SpanAt(g,route,start,false,first,firstLocal)&&SpanAt(g,route,end,true,last,lastLocal)&&
        first.stage==last.stage&&first.layer==last.layer&&first.pieceIndex==last.pieceIndex&&
        firstLocal.start==lastLocal.start&&firstLocal.end==lastLocal.end&&
        PointAt(g,route,station,endpoint)&&PointAt(g,route,start,top);
}
inline bool AnalyticAuxiliaryTimedEndpointWithinStroke(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request) noexcept
{
    using P=NCG76SphereCycle::Phase;using K=NCG76SphereRuntimeGeometry::Kind;
    using Point=NCG76SphereCycle::Point8;using Vector=NCG76SphereCycle::Point3;
    const auto& f=report.cycle;const auto& g=request.geometry;
    if(!report.returnGapMachiningActive||!request.physicalZManual||
       !NCG76PhysicalGapAdmission::AdmitsGeometry(g,request.retreatMode)||
       !TimedCompletionQualified(f,request)||!std::isfinite(g.arithmeticErrorBoundMm)||
       g.arithmeticErrorBoundMm<=0.0||!std::isfinite(report.returnGapMachiningLengthMm)||
       report.returnGapMachiningLengthMm<=0.0||!std::isfinite(report.returnGapMachiningTopZ))return false;
    const auto role=static_cast<P>(report.returnGapMachiningReturnPhase);
    if(role!=P::FlushReturn&&role!=P::FlushFromCenter&&role!=P::FlushPathReturn)return false;
    NCG76SphereRetreat::Span canonicalSpan{};Point canonical{},center{},expected{},top{};
    if(!AuxiliaryCanonicalCheckpoint(report,request,canonicalSpan,canonical,center))return false;
    const double metricBudget=8.0*(std::max)(g.arithmeticErrorBoundMm,g.coordinateErrorBoundMm);
    const auto matches=[&](const Point& candidate) noexcept {
        for(unsigned a=0U;a<8U;++a){
            const double budget=a<3U?metricBudget+NCG76SphereRuntimeGeometry::NativeAxisErrorBound(g,a):
                NCG76SphereRuntimeGeometry::NativeAxisErrorBound(g,a);
            if(!std::isfinite(candidate[a])||!std::isfinite(report.endpointMCS[a])||
               !std::isfinite(budget)||budget<0.0||std::fabs(candidate[a]-report.endpointMCS[a])>budget)return false;
        }
        return true;
    };
    const unsigned routeMode=NCG76SphereCycle::EffectiveFlushRouteMode(request);
    const bool ballCenter=NCG76SphereRetreat::BallHubWash(g,request.retreatMode);
    const bool layered=NCG76SphereRetreat::LayeredSphereWash(g,request.retreatMode);
    if(f.flushCenterRoute&&request.retreatMode!=2U&&!layered)return false;
    if(routeMode==2U||ballCenter){
        const double start=report.returnGapMachiningStartStationMm,end=report.returnGapMachiningEndStationMm;
        if(role!=P::FlushPathReturn||!std::isfinite(start)||!std::isfinite(end)||start<0.0||end<=start||
           std::fabs((end-start)-report.returnGapMachiningLengthMm)>metricBudget||
           !std::isfinite(f.phaseLengthMm)||!std::isfinite(f.phaseProgressMm)||
           std::fabs(f.phaseLengthMm-report.returnGapMachiningLengthMm)>metricBudget||
           f.phaseLengthMm<=0.0||f.phaseProgressMm<0.0||f.phaseProgressMm>f.phaseLengthMm)return false;
        const double station=start+(end-start)*(f.phaseProgressMm/f.phaseLengthMm);
        if(f.flushCenterRoute){
            if(!CenterB2TimedStroke(request,report,canonicalSpan,start,end,station,metricBudget,expected,top))return false;
        }else if(ballCenter){
            NCG76BallFlushRoute::Route route{};bool axial=false,outward=false;
            double anchor=0.0,floor=0.0,applied=0.0;
            if(!NCG76BallFlushRoute::Bind(g,canonicalSpan.stage,canonicalSpan.layer,route,axial,outward)||
               !NCG76BallFlushRoute::Cursor(route,axial,outward,f.nominalProgressMm,f.nominalLengthMm,anchor)||
               !std::isfinite(f.flushAnchorStationMm)||std::fabs(anchor-f.flushAnchorStationMm)>metricBudget||
               f.flushPreviousParentsUsed!=0U||
               !NCG76BallFlushRoute::Plan(route,request.retreatMode,anchor,
                   NCG76SphereCycle::MaximumFlushHeightMm(request),floor,applied)||
               start<floor-metricBudget||end>anchor+metricBudget||(start<route.lead&&end>route.lead)||
               !NCG76BallFlushRoute::PointAt(g,route,station,expected)||!NCG76BallFlushRoute::PointAt(g,route,start,top))
                return false;
        }else{
            NCG76SphereRetreat::Span pathSpan{},endSpan{};Point unused{};
            const double anchor=canonicalSpan.start+f.nominalProgressMm;
            if(layered&&(!std::isfinite(f.flushAnchorStationMm)||std::fabs(f.flushAnchorStationMm-anchor)>metricBudget||
               !LayeredWashFloorQualified(report,request,anchor,start,metricBudget)))return false;
            if(end>anchor+metricBudget||
               !NCG76SphereRetreat::Locate(g,start,false,pathSpan)||
               !NCG76SphereRetreat::Locate(g,end,true,endSpan)||pathSpan.stage!=endSpan.stage||
               pathSpan.layer!=endSpan.layer||pathSpan.pieceIndex!=endSpan.pieceIndex||
               end>pathSpan.end+metricBudget)return false;
            if(!NCG76SphereRetreat::Evaluate(g,pathSpan,NCG76SphereRetreat::Fraction(pathSpan,station),expected,unused)||
               !NCG76SphereRetreat::Evaluate(g,pathSpan,NCG76SphereRetreat::Fraction(pathSpan,start),top,unused))return false;
        }
    }else{
        if(role==P::FlushPathReturn)return false;
        Point endpoint=canonical;Vector direction=g.axis;
        const bool radialMode=NCG76OrbitContour::IsRadial(g);
        const bool centerContour=g.kind==K::OrbitContour&&routeMode>=3U;
        if(centerContour){
            if(!NCG76OrbitContour::CenterFlushAxis(g,direction))return false;
            if(radialMode&&!NCG76SphereRetreat::RadialClearanceHub(g,canonicalSpan.stage,canonicalSpan.layer,
                f.nominalProgressMm/f.nominalLengthMm,canonical,center))return false;
        }else if(g.kind==K::OrbitContour){
            if(request.retreatMode!=0U||role!=P::FlushReturn)return false;
            if(f.nominalPhase==P::Orbit){
                Vector curvature{};Point point{};
                const double angle=NCG76SphereRuntimeGeometry::TwoPi*(f.nominalProgressMm/f.nominalLengthMm);
                if(!NCG76SphereRuntimeGeometry::CircleAt(g,0U,angle,point,direction,curvature))return false;
            }else if(canonicalSpan.stage==NCG76SphereRetreat::Stage::ContourNominal&&
                NCG76OrbitContour::HasGrowingPolygon(g)&&
                NCG76OrbitContour::IsGrowthCurveLeg(g,canonicalSpan.layer)){
                Vector curvature{};Point point{},unused{};
                if(!NCG76OrbitContour::GrowthCurveAt(g,canonicalSpan.layer,f.nominalProgressMm/f.nominalLengthMm,
                    point,unused,direction,curvature))return false;
            }else{
                Point begin{},finish{},unused{};
                if(!NCG76SphereRetreat::Evaluate(g,canonicalSpan,0.0,begin,unused)||
                   !NCG76SphereRetreat::Evaluate(g,canonicalSpan,1.0,finish,unused))return false;
                for(unsigned a=0U;a<3U;++a)direction[a]=(finish[a]-begin[a])/canonicalSpan.length;
            }
        }else if(g.kind!=K::Sphere)return false;
        if((g.kind==K::Sphere||centerContour)&&routeMode>=3U){
            Vector radial{};for(unsigned a=0U;a<3U;++a)radial[a]=canonical[a]-center[a];
            const double radius=std::sqrt(radial[0]*radial[0]+radial[1]*radial[1]+radial[2]*radial[2]);
            if(!std::isfinite(radius))return false;
            Point waypoint=center;
            if(routeMode==4U&&!radialMode)for(unsigned a=0U;a<3U;++a)waypoint[a]-=direction[a]*radius;
            if(centerContour&&role==P::FlushReturn&&routeMode==4U&&!radialMode&&
               report.returnGapMachiningLengthMm+radius>NCG76SphereCycle::MaximumFlushHeightMm(request)+metricBudget)return false;
            if(role==P::FlushReturn)endpoint=waypoint;
            else{
                Vector delta{};double length=0.0;
                for(unsigned a=0U;a<3U;++a){delta[a]=canonical[a]-waypoint[a];length+=delta[a]*delta[a];}
                length=std::sqrt(length);
                if(!std::isfinite(length)||length<=0.0||
                   std::fabs(length-report.returnGapMachiningLengthMm)>metricBudget)return false;
                for(unsigned a=0U;a<3U;++a)direction[a]=delta[a]/length;
            }
        }else if(role!=P::FlushReturn)return false;
        unsigned pivot=0U;for(unsigned a=1U;a<3U;++a)if(std::fabs(direction[a])>std::fabs(direction[pivot]))pivot=a;
        if(!std::isfinite(direction[pivot])||direction[pivot]==0.0)return false;
        const double offset=(report.endpointMCS[pivot]-endpoint[pivot])/direction[pivot];
        if(!std::isfinite(offset)||offset>metricBudget||offset< -report.returnGapMachiningLengthMm-metricBudget)return false;
        if(centerContour&&(!std::isfinite(f.phaseProgressMm)||!std::isfinite(f.phaseLengthMm)||
            f.phaseLengthMm<=0.0||f.phaseProgressMm<0.0||f.phaseProgressMm>f.phaseLengthMm||
            std::fabs(f.phaseLengthMm-report.returnGapMachiningLengthMm)>metricBudget||
            std::fabs(offset-(f.phaseProgressMm-f.phaseLengthMm))>metricBudget))return false;
        if(role==P::FlushReturn&&report.returnGapMachiningLengthMm>NCG76SphereCycle::MaximumFlushHeightMm(request)+metricBudget)return false;
        expected=endpoint;top=endpoint;
        for(unsigned a=0U;a<3U;++a){expected[a]+=direction[a]*offset;top[a]-=direction[a]*report.returnGapMachiningLengthMm;}
    }
    return matches(expected)&&std::isfinite(top[2])&&std::fabs(top[2]-report.returnGapMachiningTopZ)<=metricBudget;
}
// A timed auxiliary stop is qualified on its original admitted G01 return
// stroke, not by pretending that it is on the authored cutting path. All
// identity, final-zero, native-axis and travel proofs remain mandatory.
inline bool AuxiliaryTimedEndpointWithinStroke(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request) noexcept
{
    const auto& f=report.cycle;const auto& g=request.geometry;
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::Line)return AnalyticAuxiliaryTimedEndpointWithinStroke(report,request);
    if(!report.returnGapMachiningActive||!request.physicalZManual||request.retreatMode>4U||
       g.kind!=NCG76SphereRuntimeGeometry::Kind::Line||!g.valid||
       !TimedCompletionQualified(f,request)||f.nominalPhase!=NCG76SphereCycle::Phase::InitialDepth||
       !std::isfinite(g.travelMm)||g.travelMm<=0.0||
       !std::isfinite(f.nominalProgressMm)||!std::isfinite(f.nominalLengthMm)||
       f.nominalProgressMm<0.0||f.nominalProgressMm>f.nominalLengthMm||
       !std::isfinite(g.arithmeticErrorBoundMm)||g.arithmeticErrorBoundMm<=0.0||
       std::fabs(f.nominalLengthMm-g.travelMm)>g.arithmeticErrorBoundMm||
       !std::isfinite(report.returnGapMachiningTopZ)||
       !std::isfinite(report.returnGapMachiningLengthMm)||report.returnGapMachiningLengthMm<=0.0)return false;
    NCG76SphereCoordinates::Point8 ratio{},canonical=g.startMCS;
    if(!NCG76SphereRuntimeGeometry::LineNativeRatio(g,ratio))return false;
    for(unsigned a=0U;a<6U;++a)if(ratio[a]!=0.0)canonical[a]+=f.nominalProgressMm*ratio[a];
    auto direction=ratio;
    if(request.retreatMode==1U){direction={};direction[2]=-1.0;}
    unsigned pivot=8U;double largest=0.0;
    for(unsigned a=0U;a<6U;++a)if(g.frame.translation.axisIdentity.exists[a]&&
        g.frame.translation.axisIdentity.nativeUnit[a]==1U&&std::fabs(direction[a])>largest){
        pivot=a;largest=std::fabs(direction[a]);
    }
    if(pivot>=6U)return false;
    const double offset=(report.endpointMCS[pivot]-canonical[pivot])/direction[pivot];
    const double metricBudget=8.0*g.arithmeticErrorBoundMm;
    if(!std::isfinite(offset)||offset>metricBudget||offset< -report.returnGapMachiningLengthMm-metricBudget)return false;
    for(unsigned a=0U;a<8U;++a){
        const double point=report.endpointMCS[a];
        const double budget=NCG76SphereRuntimeGeometry::NativeAxisErrorBound(g,a)+std::fabs(direction[a])*metricBudget;
        const double expected=canonical[a]+direction[a]*offset;
        if(!std::isfinite(canonical[a])||!std::isfinite(point)||!std::isfinite(expected)||
           !std::isfinite(budget)||budget<0.0||std::fabs(point-expected)>budget)return false;
    }
    const double topZ=canonical[2]-direction[2]*report.returnGapMachiningLengthMm;
    const double zBudget=NCG76SphereRuntimeGeometry::NativeAxisErrorBound(g,2U)+std::fabs(direction[2])*metricBudget;
    return std::isfinite(topZ)&&std::fabs(topZ-report.returnGapMachiningTopZ)<=zBudget;
}
inline bool CompletedEndpointQualified(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request) noexcept
{
    const auto& f=report.cycle;const auto& g=request.geometry;
    if(!request.session||report.session!=request.session||f.session!=request.session||!f.tick||
       !report.accepted||!report.started||!report.terminal||!report.completed||report.runtimeFault||
       !report.identity.IsAssigned()||!report.owner.IsValid()||report.timeLimitStopped||f.phase!=NCG76SphereCycle::Phase::Complete||
       f.fault!=NCG76SphereCycle::Fault::None||f.held||f.holdActive||f.flushActive||
       f.gapHistoryActive||f.inspectionJogActive||!g.valid||report.nominalKind!=g.kind||
       report.translationGeneration!=g.frame.translation.generation||
       !NCMachiningTime::ValidConfig(Config(request))||!TerminalQualified(f,request))return false;
    if(f.timedCompletion){
        if(!TimedCompletionEndpointMatches(report,request)||f.completedLayers>g.circleLayerCount)return false;
    }else if(f.completedLayers!=g.circleLayerCount||
        std::memcmp(report.endpointMCS.data(),g.endMCS.data(),sizeof(report.endpointMCS))!=0)return false;
    const auto& identity=g.frame.translation.axisIdentity;
    if(!IsNCAxisIdentitySnapshotValid(identity)||(EDM384Axes::ExistingMask(identity)&7U)!=7U||
       identity.exists[6]||identity.exists[7])return false;
    const bool auxiliaryTimedEndpoint=AuxiliaryTimedEndpointWithinStroke(report,request);
    if(f.timedCompletion&&report.returnGapMachiningActive&&!auxiliaryTimedEndpoint)return false;
    for(unsigned a=0U;a<8U;++a){
        const double endpoint=report.endpointMCS[a],actual=report.actualMCS[a];
        if(!std::isfinite(endpoint)||!std::isfinite(actual)||
           !MotionG76SphereFixedAxes::SameBits(endpoint,report.commandMCS[a])||report.velocityNative[a]!=0.0||
           !std::isfinite(g.boundsMinMCS[a])||!std::isfinite(g.boundsMaxMCS[a])||
           g.boundsMinMCS[a]>g.boundsMaxMCS[a]||
           (!auxiliaryTimedEndpoint&&(endpoint<g.boundsMinMCS[a]||endpoint>g.boundsMaxMCS[a])))return false;
        if((request.travelMask&(1U<<a))&&(!std::isfinite(request.travelMin[a])||!std::isfinite(request.travelMax[a])||
           request.travelMin[a]>request.travelMax[a]||endpoint<request.travelMin[a]||endpoint>request.travelMax[a]))return false;
        const bool present=a<6U&&identity.exists[a]==1U;
        if(!present){
            if(!MotionG76SphereFixedAxes::SameBits(endpoint,g.startMCS[a])||
               !MotionG76SphereFixedAxes::SameBits(actual,endpoint))return false;
            continue;
        }
        // Only an admitted coordinated line can move auxiliary native axes.
        // Arcs/orbit parents retain their existing fixed auxiliary geometry.
        if(a>=3U&&g.kind!=NCG76SphereRuntimeGeometry::Kind::Line&&
           !MotionG76SphereFixedAxes::SameBits(endpoint,g.startMCS[a]))return false;
        const double tolerance=identity.nativeUnit[a]==1U?request.positionToleranceMm:request.rotaryToleranceDeg;
        if(!std::isfinite(tolerance)||tolerance<=0.0||std::fabs(actual-endpoint)>tolerance)return false;
    }
    return true;
}
inline bool TimeLimitStoppedQualified(const MotionG76SphereFeedback& report,const NCG76SphereCycle::Request& request) noexcept
{
    using namespace NCMachiningTime;
    const auto& f=report.cycle;
    if(!report.timeLimitStopped||!report.accepted||!report.started||!report.terminal||report.completed||
       report.endpointCommitted||report.runtimeFault!=10U||!request.session||report.session!=request.session||
       f.session!=request.session||!f.tick||f.phase!=NCG76SphereCycle::Phase::Fault||
       f.fault!=NCG76SphereCycle::Fault::TimeLimit||!ValidConfig(Config(request))||!request.totalLimitUs||
       f.totalLimitUs!=request.totalLimitUs||f.totalElapsedUs!=request.totalLimitUs||
       f.additionalUs!=request.additionalUs||f.additionalElapsedUs>request.additionalUs||
       f.totalTimerState!=static_cast<std::uint8_t>(TimerState::Expired)||
       f.timePhase!=static_cast<std::uint8_t>(TimePhase::TimedOut))return false;
    for(unsigned i=0U;i<8U;++i)
        if(!std::isfinite(report.commandMCS[i])||!std::isfinite(report.actualMCS[i])||
           report.velocityNative[i]!=0.0)return false;
    return true;
}
}
