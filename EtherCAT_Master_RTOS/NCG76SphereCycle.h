#pragma once
#include "NCG76PhysicalOrbitCoverage.h"
#include "NCG76SphereRuntimeGeometry.h"
#include "NCG76BallFlushRoute.h"
#include "NCG76CenterB2Route.h"
#include "NCG76SphereDeepFlush.h"
#include "HoldConfig.h"
#include "EDMFlushAxisLimits.h"
#include "EDMCoordinatedGapSource.h"
#include "EDMCoordinatedAxes384.h"
#include "EDMAxisMotionLimits385.h"
#include "NCMachiningTime.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <type_traits>

class MotionCore;

// EDM286: one bounded analytic P50 parent. Pure commanded trajectory only;
// ownership, frame identity, PDO provenance, power inhibition and final-send
// evidence are independently supplied/proved by the production adapter.
namespace NCG76SphereCycle
{
using Point8 = std::array<double,8U>;
using Point3 = std::array<double,3U>;
using Native6 = EDM384Axes::Native6;
using Geometry = NCG76SphereRuntimeGeometry::Geometry;

enum class Phase : std::uint8_t
{
    Idle, InitialDepth, InitialRetreat, CircleEntry, Orbit, ReturnCenter,
    AdvanceCenter, Settle, HoldBrake, HoldSettle, HoldToCenter, HoldToStart,
    HeldAtStart, ResumeToCenter, ResumeToAnchor, FaultBrake, FaultSettle,
    Complete, Fault,
    // Appended to retain the published values of all existing phases. A HOLD
    // on a resume leg brakes that excursion without replacing the original
    // nominal checkpoint, then returns through its center to the start.
    ResumeBrake,
    // EDM294: AIR-only E5 excursion. Nominal geometry remains one parent.
    FlushBrake, FlushSettle, FlushLift, FlushReturn, FlushHoldBrake,
    // EDM300: one previously completed nominal leg, within this same parent.
    GapHistorySettle, GapHistory,
    // EDM301: E5-selected center and same-parent retained-path excursions.
    FlushToCenter, FlushFromCenter, FlushPathRetreat, FlushPathReturn,
    // EDM331: opt-in common machining HOLD recovery and inspection detour.
    RecoveryBrake, RecoverySettle, RecoveryMove,
    InspectionJog, InspectionJogBrake, InspectionJogReturn,
    // EDM340: controlled deadline stop preserves the active analytic leg.
    TimeLimitBrake, TimeLimitSettle,
    // EDM341: 25 native exact-stop P11 legs; layerIndex is the local leg.
    ContourNominal,
    // EDM342/343: one exact straight side of the final P12/P13 contour. The local
    // layerIndex is a side ordinal, not a P50 layer or an analytic circle.
    ContourFinish,
    // EDM359: D ends normally after the admitted history/flush return and
    // current-center return. Existing published phase values stay unchanged.
    TimedHistoryReturn, TimedReturnCenter,
    // Actual GAP work on a bounded return leg, before its canonical path join.
    ReturnGapMachining,
    HeldAtCapturedPoint
};
inline bool IsHeldPhase(Phase phase) noexcept
{ return phase==Phase::HeldAtStart || phase==Phase::HeldAtCapturedPoint; }
enum class HoldRoute : std::uint8_t { Unselected, CapturedPoint, TaperCenterline, RetainedProcessPath };
enum class Fault : std::uint8_t
{
    None, InvalidRequest, SourceLost, PdoLost, PowerNotInhibited, Clock,
    PhysicalSequence, IntentSequence, Numeric, TravelLimit, SettleTimeout,
    CycleTimeout, RepeatedHold, Cancelled, TimeLimit, ShortRetreatBoundaryTimeout,
    ReturnHandoffState, ReturnHandoffCount, FlushPathLocate, FlushPathEndpoint, FlushArcTravel,
    FlushArcProfile, FlushLegCount, FlushAxisBudget, ContourCenter, HoldCapture, ReturnAdvance,
    FlushHistoryUnavailable
};
enum class FinishPhase : std::uint8_t { Disabled, Machining, ForcedFlush, Recheck, Passed, Fault, StoppedByTime };
enum class FlushOrigin : std::uint8_t { None, Periodic, Finish };

struct Request
{
    Geometry geometry{};
    std::uint64_t session = 0ULL;
    double feedMmMin = 0.0, returnFeedMmMin = 0.0;
    double velocityCapMmS = 0.0, accelerationMmS2 = 0.0, decelerationMmS2 = 0.0;
    Point8 travelMin{}, travelMax{};
    std::uint32_t travelMask = 0U, retreatMode = 0U;
    double positionToleranceMm = 0.001;
    // Fixed C/U/V use the specified +/-0.005 degree rotary arrival tolerance.
    // The RT adapter still tightens this to each installed in-position window.
    double rotaryToleranceDeg = 0.005;
    unsigned settleSamples = 3U;
    double minimumSettleSeconds = 0.05, settleTimeoutSeconds = 5.0, maximumCycleSeconds = 86400.0;
    // Physical cycles use the upper value to bound interpolation and dwell
    // credit. PDO continuity and source freshness qualify the data separately.
    std::uint64_t minimumTickUs = 50ULL, maximumTickUs = 1000ULL;
    // EDM308: line/arc machining uses the frozen condition and pump speed
    // envelope. An authored F is optional and caps nominal GAP motion only;
    // it never slows an independent flushing or return pump.
    bool parameterFeeds = false;
    bool physicalZManual = false; // EDM382: explicit physical-GAP/manual-power Z lane.
    // Packed into existing Request padding; no publication size increase.
    std::uint8_t orbitInspectionRounds=0U;
    // EDM366: E29 retries after the first rejected complete sweep;0 is unlimited.
    std::uint8_t orbitRetryLimit=0U;
    std::uint32_t orbitThresholdScaled=0U;
    // Optional authored F for nominal line, arc and physical G76 machining.
    double nominalFeedCapMmMin = 0.0;
    // Exact microseconds from nonmodal D/H minute literals; zero disables.
    std::uint64_t totalLimitUs=0ULL,additionalUs=0ULL;
    // Physical G76 uses the captured E6 field maximum in millionths of a mm.
    // -1 selects the legacy path limit when no catalog limit is attached.
    std::int64_t recipeFlushHeightLimitScaled=-1LL;
    std::uint32_t concurrentSpindleMask=0U; // Physical slots owned by independent rotary speed commands.
    bool ballTopDown = false; // P51/P52: cut the return after the outward path reaches the rim.
};

struct Input
{
    std::uint64_t tick = 0ULL, nowUs = 0ULL, physicalSequence = 0ULL;
    std::uint64_t holdSequence = 0ULL, startSequence = 0ULL;
    Point8 actualMCS{};
    bool sourceValid = false, pdoValid = false, powerInhibited = false;
    bool hold = false, cancel = false;
    bool physicalSettled = false, zeroFinalSend = false;
    // The RT adapter has a confirmed PDO return and prior scoped wire zero.
    bool heldClockRequalificationAllowed = false;
    std::uint64_t zeroSendTick = 0ULL;
    std::uint64_t flushRequestSequence = 0ULL;
    double signedGapSpeedMmMin = 0.0;
    // Current qualified physical G76 clearance feed. Zero is unavailable.
    double orbitPositioningFeedMmMin = 0.0;
    bool gapValid = false;
    // Qualified machining short from the exact GAP observation whose demand
    // this callback consumes. A negative N-curve demand alone is insufficient.
    bool qualifiedShort = false;
    // EDM386: one coherent, already-qualified physical GAP observation for
    // the B0 straight-Z return owner. Capture is an absolute voltage.
    bool gapReturnMonitoring = false;
    double gapVoltageV = 0.0, gapReferenceV = 0.0, gapReturnCaptureV = 0.0;
    std::uint64_t acceptedSendTick = 0ULL;
};

struct Output
{
    Point8 commandMCS{}, velocityNative{}, accelerationNative{};
    bool active = false, complete = false, stopped = true;
    bool faulted = false, emergencyStopRequired = false, cancelled = false;
    bool zeroDemand = true;
};

// EDM306 FIX1: first-fault evidence only. This snapshot never changes the
// admitted timing limits or rebases a parent after a delayed callback.
enum ClockFaultBits : std::uint32_t
{
    TickNonIncreasing = 1U, TickGap = 2U, TimeNonIncreasing = 4U,
    IntervalTooShort = 8U, IntervalTooLong = 16U
};
struct ClockFaultSnapshot
{
    std::uint64_t previousTick = 0ULL, currentTick = 0ULL;
    std::uint64_t previousNowUs = 0ULL, currentNowUs = 0ULL;
    std::uint64_t previousPhysicalSequence = 0ULL, currentPhysicalSequence = 0ULL;
    std::uint64_t deltaUs = 0ULL, minimumTickUs = 0ULL, maximumTickUs = 0ULL;
    std::uint32_t reasonBits = 0U;
    bool deltaValid = false, valid = false;
};
static_assert(sizeof(ClockFaultSnapshot) <= 128U,
    "P50 first clock-fault evidence must remain bounded value data");
static_assert(std::is_trivially_copyable<ClockFaultSnapshot>::value,
    "P50 first clock-fault evidence cannot acquire ownership");

struct Feedback
{
    Phase phase = Phase::Idle, nominalPhase = Phase::InitialDepth;
    Fault fault = Fault::None;
    std::uint8_t nominalPieceIndex = 255U; // Restricted P50 Orbit piece; consumes existing alignment padding.
    HoldRoute holdRoute = HoldRoute::Unselected;
    std::uint64_t session = 0ULL, tick = 0ULL, holdSequence = 0ULL, resumeSequence = 0ULL;
    unsigned layerIndex = 0U, completedLayers = 0U;
    double nominalProgressMm = 0.0, nominalLengthMm = 0.0;
    double phaseProgressMm = 0.0, phaseLengthMm = 0.0, speedMmS = 0.0;
    bool held = false, holdActive = false;
    std::uint64_t flushRequestSequence = 0ULL, flushCompletedSequence = 0ULL, flushAbandonedSequence = 0ULL;
    unsigned flushCount = 0U;
    // Display-only copy in existing feedback padding. Motion uses the original double.
    float flushRequestedHeightMm = 0.0f;
    std::uint64_t flushOrdinal = 0ULL;
    double flushSelectedHeightMm = 0.0;
    bool flushDeepActive = false;
    std::uint8_t flushPreviousParentsUsed = 0U;
    bool flushCenterRoute = false;
    bool flushHistoryWaitSeen = false; // Sticky for the parent; occupies existing alignment padding.
    unsigned retreatMode = 0U;
    std::uint64_t flushLegSequence = 0ULL;
    double flushPathStationMm = 0.0, flushAnchorStationMm = 0.0;
    bool flushActive = false, flushCheckpointSaved = false;
    double flushSelectedFeedMmMin = 0.0, flushTargetFeedMmMin = 0.0, flushRemainingMm = 0.0;
    bool flushApproachActive = false, flushInitialSlowActive = false;
    // RT-owned generation distinguishes a new held-position requalification
    // even if NC observes it only after the full settle has finished again.
    std::uint64_t heldRequalificationSequence = 0ULL;
    // Signed nominal velocity is separate from the legacy speed magnitude.
    double signedSpeedMmS = 0.0;
    bool gapMotionEnabled = false, gapApplied = false;
    bool gapHistoryActive = false;
    // EDM309: one completed primitive is replayed as an excursion owned by
    // the current parent. These fields never retire/complete its old NC row.
    bool previousParentHistoryReady = false, previousParentHistoryActive = false;
    double previousParentProgressMm = 0.0, previousParentLengthMm = 0.0;
    std::uint64_t historyBoundarySequence = 0ULL, historyReturnSequence = 0ULL;
    ClockFaultSnapshot clockFault{};
    std::uint32_t holdDeclaredCount=0U,holdEffectiveCount=0U,holdAvailableCount=0U;
    std::uint32_t inspectionTraceCount=0U;
    std::uint8_t holdRecoveryPhase=0U;
    bool holdRecoveryEnabled=false,holdRecoveryPaused=false,inspectionJogActive=false,inspectionTraceValid=false;
    // EDM335: per-parent consecutive finish checks, separate from E5 work and
    // periodic/deep-flush ordinals. A forced return alone is not a passed check.
    std::uint32_t finishRequiredCount=0U,finishVerifiedCount=0U;
    std::uint64_t finishAttemptCount=0ULL,finishForcedCompletedCount=0ULL,finishReworkCount=0ULL;
    std::uint8_t finishPhase=0U,flushOrigin=0U;
    bool finishActive=false;
    // Authoritative RT clocks, separate from the existing wall watchdog/E5.
    std::uint64_t totalLimitUs=0ULL,totalElapsedUs=0ULL,additionalUs=0ULL,additionalElapsedUs=0ULL;
    std::uint8_t timePhase=0U,totalTimerState=0U,additionalTimerState=0U;
    std::uint8_t totalPauseReason=0U,additionalPauseReason=0U;
    std::uint32_t orbitRequiredPasses=0U,orbitQualifiedPasses=0U;
    std::uint64_t orbitAttemptCount=0ULL;
    std::uint32_t orbitPercentScaled=0U,orbitTargetPercentScaled=0U;
    std::uint8_t orbitCompletionState=0U;
    bool orbitPercentAvailable=false,orbitCompletionActive=false;
    // D is a normal stop condition, distinct from geometric completion.
    bool timeLimitReached=false,timedCompletion=false;
    // Uses the remaining padding before the EDM365 evidence; old offsets stay fixed.
    std::uint8_t orbitRetryLimit=0U;
    // EDM365: append diagnostic-only evidence without moving old feedback fields.
    NCG76OrbitCompletion::AttemptEvidence orbitEvaluation{};
};
static_assert(sizeof(Feedback) <= 512U, "P50 pure-cycle feedback remains bounded");

inline bool HasParkedContourHistory(const Feedback& feedback) noexcept
{
    const auto phase=feedback.nominalPhase;
    const bool parkedPhase=(phase==Phase::ContourNominal&&feedback.layerIndex>0U)||
        ((phase==Phase::CircleEntry||phase==Phase::Orbit)&&feedback.layerIndex==0U)||
        phase==Phase::ContourFinish;
    return parkedPhase&&feedback.gapHistoryActive&&!feedback.previousParentHistoryActive&&
        feedback.nominalProgressMm==0.0&&feedback.historyBoundarySequence>feedback.historyReturnSequence;
}
inline bool SuspendsForGapHistory(const Feedback& feedback) noexcept
{
    return feedback.gapHistoryActive&&feedback.phase!=Phase::ReturnGapMachining;
}

inline bool HasCapturedHoldRoute(const Feedback& f,bool physicalOrbit) noexcept
{
    if(f.holdRoute==HoldRoute::CapturedPoint)return true;
    return f.holdRecoveryPaused&&(f.holdRoute==HoldRoute::TaperCenterline||
        (physicalOrbit&&f.holdRoute==HoldRoute::RetainedProcessPath));
}

// Separate from Request: the existing motion publication remains below its
// unchanged 4096-byte bound. Height is physical native mm, not authored scale.
struct FlushConfig
{
    double heightMm = 0.0, feedMmMin = 0.0;
    // Independent E5 excursion ramp seconds; zero inherits the frozen axis budget.
    double accelerationTimeSeconds=0.0,decelerationTimeSeconds=0.0;
    Native6 axisAccelerationTimeSeconds{},axisDecelerationTimeSeconds{};
    std::uint8_t axisRampMask=0U;
    double settleTimeSeconds=0.05;
    // Each axis uses native mm or degrees; the path station remains millimetres.
    Native6 axisVelocityMmS{},axisAccelerationMmS2{},axisDecelerationMmS2{};
    EDM385::AxisLimits axisModeLimits{};
    std::uint32_t axisMask=7U;
    bool axisLimitsEnabled=false;
    // Cooked native mm/min: the NC recipe binder applies percentages once.
    double centerRetreatFeedMmMin = 0.0, axisRetreatFeedMmMin = 0.0;
    double centerReturnFeedMmMin = 0.0, axisReturnFeedMmMin = 0.0, pathRetreatFeedMmMin = 0.0;
    double finalApproachFeedMmMin = 0.0, finalApproachDistanceMm = 0.0;
    double initialSlowFeedMmMin = 0.0, initialSlowDistanceMm = 0.0;
    std::uint32_t deepFlushCycleInterval = 0U;
    double deepFlushHeightMm = 0.0;
    bool enabled = false, independentFeedsEnabled = false, finalApproachEnabled = false, initialSlowEnabled = false, deepFlushEnabled = false;
};

// Optional SIM-only signed progress control. This changes neither Request nor
// the admitted geometry/travel envelope. Cross-leg mode is one adjacent,
// already completed nominal leg only. EDM309 may additionally borrow one
// RT-proved completed primitive during admission; its old NC row stays closed.
struct GapConfig {
    bool enabled = false, crossLegRetreatEnabled = false;
    // Frozen per parent. Zero disables only the exhausted-retreat watchdog.
    std::uint64_t shortRetreatBoundaryTimeoutUs = 3000000ULL;
    // EDM307: RT-proved continuity across completed line/arc parents only.
    // The current parent's count remains local; this offset selects deep
    // flush ordinals without resetting at every short G01/G02/G03 block.
    std::uint64_t completedFlushOffset = 0ULL;
    // Admission-only external storage. Begin copies the geometry into the
    // Cycle and clears this pointer before any periodic interpolation work.
    const Geometry* previousPrimitive = nullptr;
};

// Validation is an admission operation, not part of the 250-us tick.
inline bool ValidateRequest(const Request& request) noexcept;
inline bool ValidateFlushConfig(const Request& request,const FlushConfig& config) noexcept;
inline bool ValidateLiveFlushConfig(const Request& request,const FlushConfig& config,
    std::uint32_t finishRequiredCount=0U) noexcept;
inline bool ValidateLiveFlushValues(const Request& request,const FlushConfig& config,
    std::uint32_t finishRequiredCount) noexcept;

inline unsigned EffectiveFlushRouteMode(const Request& request) noexcept
{return NCG76SphereRetreat::RouteMode(request.geometry,request.retreatMode);}

// Frozen leg roles are sufficient for the GAP observer; it never retains an
// RT geometry pointer. Per-layer axial advances and the final taper plunge
// can cut, while each inward spoke is a geometric return.
struct RadialWorkLayout
{
    unsigned mode=0U, directions=0U, nominalCount=0U;
    bool taperLead=false,zeroDepth=false,topDown=false;
    void Bind(const Geometry& geometry,bool topDownFinish=false) noexcept
    {
        mode=NCG76OrbitContour::IsRadial(geometry)?NCG76OrbitContour::ModeP(geometry):0U;
        zeroDepth=mode&&NCG76OrbitContour::IsZeroDepthExpansion(geometry);
        topDown=mode==52U&&topDownFinish;
        if(!mode){directions=nominalCount=0U;taperLead=false;return;}
        directions=NCG76OrbitContour::RadialDirectionCount(geometry);
        nominalCount=NCG76OrbitContour::NominalLegCountFor(geometry);
        taperLead=mode>=11U&&mode<=17U&&nominalCount==directions*2U+2U;
    }
    bool Taper() const noexcept {return mode>=11U&&mode<=17U;}
    bool AxialNominal(unsigned index) const noexcept
    {
        if(index>=nominalCount||directions==0U||zeroDepth)return false;
        if(mode<10U)return index%(directions*2U+1U)==0U;
        if(Taper())return (taperLead&&index==0U)||index+1U==nominalCount;
        return index==0U;
    }
    bool Cutting(Phase phase,unsigned index) const noexcept
    {
        if(!directions)return false;
        if(phase==Phase::ContourNominal){
            if(index>=nominalCount)return false;
            if(AxialNominal(index))return true;
            if(topDown)return true; // The first outward stroke clears the same inward meridian.
            if(mode<10U)return (index%(directions*2U+1U))%2U==1U;
            const unsigned lead=Taper()?(taperLead?1U:0U):(zeroDepth?0U:1U);
            return (index-lead)%2U==0U;
        }
        if(phase==Phase::ContourFinish)
            return index<2U*directions&&(index%2U==0U)==(!topDown&&(Taper()||mode==52U||mode==54U));
        return phase==Phase::ReturnCenter&&Taper();
    }
};

class Cycle
{
public:
    unsigned EffectiveFlushRouteMode() const noexcept
    {return NCG76SphereCycle::EffectiveFlushRouteMode(request_);}
    bool Begin(const Request& request,const Input& input,const FlushConfig* flush = nullptr,
        const GapConfig* gap = nullptr) noexcept;
    Output Step(const Input& input) noexcept;
    bool CanQuarantinePhysicalLine() const noexcept;
    bool CanRemainTransportPaused(std::uint64_t nowUs,EDM88::SpindleRecoveryDwell spindleDwell={}) const noexcept;
    bool TransportStopReference(const Point8& actual,Point8& reference,double& position,
        bool allowAdvance) const noexcept;
    bool RequalifyPhysicalLine(const Input& fresh,std::uint64_t maxTransportGapUs=100000ULL,
        bool allowAdvance=false,EDM88::SpindleRecoveryDwell spindleDwell={}) noexcept;
    // RT-owned numerical pump edit. An in-flight wash retains all of its
    // existing leg profiles; the latest feeds are adopted before the next one.
    bool UpdateFlushFeeds(const FlushConfig& config) noexcept;
    bool HasPendingFlushFeeds() const noexcept {return pendingFlushFeeds_;}
    bool UpdateLiveFlushConfig(const FlushConfig& config) noexcept;
    bool HasPendingLiveFlushConfig() const noexcept {return pendingFlushFeeds_;}
    bool UpdateLiveOrbitCompletion(std::uint32_t threshold,std::uint8_t retry) noexcept;
    bool HasPendingLiveOrbitCompletion() const noexcept {return pendingLiveOrbitCriteria_;}
    std::uint32_t LiveOrbitThresholdScaled() const noexcept {return liveOrbitCriteria_?liveOrbitThreshold_:request_.orbitThresholdScaled;}
    std::uint8_t LiveOrbitRetryLimit() const noexcept {return liveOrbitCriteria_?liveOrbitRetry_:request_.orbitRetryLimit;}
    std::uint64_t ArchivedOrbitAttempts() const noexcept {return archivedOrbitAttempts_;}
    std::uint64_t ArchivedOrbitFailures() const noexcept {return archivedOrbitFailures_;}
    const NCG76OrbitCompletion::SweepDiagnostic& LastOrbitSweepDiagnostic() const noexcept
    {return lastOrbitSweepDiagnostic_;}
    const Feedback& Current() const noexcept { return feedback_; }
    bool ShortRetreatBoundaryWaiting() const noexcept { return shortRetreatBoundary_.waiting; }
    std::uint64_t ShortRetreatBoundaryElapsedUs() const noexcept { return shortRetreatBoundary_.elapsedUs; }
    std::uint64_t ShortRetreatBoundaryStartUs() const noexcept { return shortRetreatBoundary_.startUs; }
    std::uint64_t ShortRetreatBoundaryTimeoutUs() const noexcept { return gap_.shortRetreatBoundaryTimeoutUs; }
    // EDM339: the forward cursor is saved during historical GAP motion; the
    // live leg may instead be an earlier pure depth or circle-entry segment.
    Phase ResolveGapFeedPhase() const noexcept
    {
        // A deep B2 return can touch an axial lead while its growth
        // or rim cursor is parked. The returned span owns the GAP gain.
        if((feedback_.phase==Phase::FlushPathReturn||feedback_.phase==Phase::ReturnGapMachining)&&
           leg_.returnGapFeedPhase!=Phase::Idle)return leg_.returnGapFeedPhase;
        if(feedback_.phase==Phase::FlushReturn&&returnGapWork_.washing&&
           returnGapWork_.pathLeg.returnGapFeedPhase!=Phase::Idle)return returnGapWork_.pathLeg.returnGapFeedPhase;
        if(radialWork_.mode==54U&&!BorrowedFlushGeometry()){
            // P54's B2 return first descends the axial lead to the hub,
            // then follows the retained ray. Contact can take over on either.
            auto returning=feedback_.phase;
            if(returning==Phase::ReturnGapMachining||
               (returning==Phase::FlushReturn&&returnGapWork_.washing&&returnGapWork_.centerStage==CenterWashStage::None))
                returning=returnGapWork_.returnPhase;
            if(returning==Phase::FlushReturn)return Phase::InitialDepth;
            if(returning==Phase::FlushFromCenter)return Phase::Orbit;
        }
        const Phase phase=feedback_.gapHistoryActive?previousPhase_:feedback_.nominalPhase;
        const unsigned index=feedback_.gapHistoryActive?previousLayer_:feedback_.layerIndex;
        if(radialWork_.mode&&phase==Phase::ContourNominal)
            return radialWork_.AxialNominal(index)?Phase::InitialDepth:Phase::Orbit;
        if(phase==Phase::ContourNominal){
            if(NCG76OrbitContour::IsCenterApproachLeg(request_.geometry,index))return Phase::InitialDepth;
            return index+1U<NCG76OrbitContour::NominalLegCountFor(request_.geometry)?
                Phase::Orbit:Phase::ReturnCenter;
        }
        return phase==Phase::ContourFinish||
            (request_.ballTopDown&&phase==Phase::ReturnCenter&&
             request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)?Phase::Orbit:phase;
    }
    const Output& Command() const noexcept { return output_; }
    const Point8& TimedCompletionEndpoint() const noexcept {return machiningTime_.endpoint;}
    const NCG76SphereRuntimeGeometry::Geometry& Geometry() const noexcept { return request_.geometry; }
    bool AdmitsAuxiliaryReplayOutput(unsigned axis,double* nativeError=nullptr) const noexcept;
    bool ZeroDemand() const noexcept { return output_.zeroDemand; }
    // The admitted leg owns its mode through braking and zero-speed settle.
    bool UsingFlushAxisLimits() const noexcept { return leg_.flushAxisLimits; }
    bool B2FlushArcTrackingActive() const noexcept
    { return flushArcPace_.tick!=0ULL&&flushArcPace_.tick==feedback_.tick&&IsPhysicalB2FlushArc(); }
    bool ReturnGapControlActive() const noexcept
    { return feedback_.flushActive && !feedback_.holdActive &&
        ((returnGapLatched_ && DetailReturnGapPhase()) ||
         (returnGapAwaitingSend_ && (feedback_.phase==savedPhase_||feedback_.phase==Phase::ReturnGapMachining))); }
    bool ReturnGapMachiningActive() const noexcept { return returnGapWork_.active; }
    double ReturnGapMachiningTopZ() const noexcept { return returnGapWork_.active?returnGapWork_.pathLeg.start[2]:0.0; }
    double ReturnGapMachiningLengthMm() const noexcept { return returnGapWork_.active?returnGapWork_.pathLeg.length:0.0; }
    std::uint8_t ReturnGapMachiningReturnPhase() const noexcept
    { return static_cast<std::uint8_t>(returnGapWork_.active?returnGapWork_.returnPhase:Phase::Idle); }
    double ReturnGapMachiningStartStationMm() const noexcept
    { return returnGapWork_.active&&returnGapWork_.returnPhase==Phase::FlushPathReturn?flushPathLegStart_:0.0; }
    double ReturnGapMachiningEndStationMm() const noexcept
    { return returnGapWork_.active&&returnGapWork_.returnPhase==Phase::FlushPathReturn?flushPathLegEnd_:0.0; }
    bool ReturnGapHandoffPending() const noexcept { return returnGapAwaitingSend_; }
    std::uint32_t ReturnGapCaptureCount() const noexcept { return returnGapCaptureCount_; }
    std::uint32_t ReturnGapHandoffCount() const noexcept { return returnGapHandoffCount_; }
    bool ConfigureFinishVerification(std::uint32_t requiredCount) noexcept;
    // completedOldestFirst is immutable RT-owned storage. It must outlive
    // this admitted parent, including its HOLD, inspection and return route.
    bool ConfigureHoldRecovery(const NCHoldRecovery::Config& config,std::uint32_t declaredCount,
        const NCG76SphereRuntimeGeometry::Geometry* completedOldestFirst,std::uint32_t completedCount) noexcept;
    bool BeginInspectionJog(unsigned axis,double signedVelocityMmMin) noexcept;
    bool EndInspectionJog() noexcept;
    bool CanInspectionJog() const noexcept;
    bool InspectionTravelAvailable() const noexcept;
    bool IsHoldRecoveryPaused() const noexcept
    {return recovery_.active&&(recovery_.stage==RecoveryStage::PauseBraking||
        recovery_.stage==RecoveryStage::PauseSettle||recovery_.stage==RecoveryStage::Paused);}
    const Point8& HoldRetreatAnchor() const noexcept {return recovery_.retreatAnchor;}
    const Point8& HoldProcessPoint() const noexcept {return recovery_.nominalAnchor;}
    const Point8& HoldPausedPoint() const noexcept {return recovery_.processPoint;}
    void Reset() noexcept
    {
        // The Cycle is RT-owned persistent storage. Reconstruct it in place,
        // without materializing another complete Cycle on the 32 KiB stack.
        static_assert(std::is_trivially_destructible<Cycle>::value,
            "P50 reset must not acquire destruction side effects");
        this->~Cycle();::new (static_cast<void*>(this)) Cycle{};
    }

private:
    friend class ::MotionCore;
    // The sole production friend supplies its immutable, already producer-
    // and consumer-admitted geometry cache. Public callers take full checks.
    bool ConfigureHoldRecoveryAdmitted(const NCHoldRecovery::Config& config,std::uint32_t declaredCount,
        const NCG76SphereRuntimeGeometry::Geometry* completedOldestFirst,std::uint32_t completedCount) noexcept;
    bool ConfigureInspectionTravel(const Point8& minimum,const Point8& maximum,std::uint32_t mask) noexcept;
    bool IsInspectionTravelActive() const noexcept;
    enum class SettleAction : std::uint8_t
    { BeginNominal, NextNominal, HoldCenter, HoldStart, Held, ResumeCenter, ResumeAnchor, RestoreNominal, Complete, Fault,
      CaptureFlush, FlushReturn, RestoreAfterFlush, EnterGapHistory, RestoreGapHistory, NextFlushLeg, RestorePrimitivePause,
      RecoveryContinue, FinishCheck, TimeCheck, TimeLimitFault, TimedStop, TimedHistoryRestored, TimedComplete,
      ReturnGapContinue, ReturnGapPrevious };
    struct ProfilePart
    {
        double length=0.0, initialSpeed=0.0, finalSpeed=0.0, peak=0.0;
        double accelerationTime=0.0, cruiseTime=0.0, decelerationTime=0.0;
        double accelerationDistance=0.0, duration=0.0;
        double acceleration=0.0,deceleration=0.0; // Each staged target owns its ramp.
    };
    struct Leg
    {
        Point8 start{},end{},center{};
        Point3 direction{};
        double length = 0.0, position = 0.0, speed = 0.0;
        double speedLimit = 0.0, acceleration = 0.0, deceleration = 0.0;
        double basePosition = 0.0, elapsed = 0.0, peak = 0.0;
        double accelerationTime = 0.0, cruiseTime = 0.0, decelerationTime = 0.0;
        double accelerationDistance = 0.0;
        double accelerationNow = 0.0;
        double stopPosition = 0.0, stopTime = 0.0, stopElapsed = 0.0, stopDirection = 1.0;
        bool circle = false;
        bool growth = false;
        Phase returnGapFeedPhase = Phase::Idle;
        double growthFrom = 0.0, growthTo = 0.0; // Fractions of this curve's arc length.
        bool flushAxisLimits = false;
        unsigned circleLayer = 0U;
        unsigned growthLayer = 0U;
        // A clipped polygon can require walking its outline to find this side.
        // Freeze the side with the stroke so the 250 us evaluator never does that work.
        NCG76OrbitContour::PolygonGrowthCurve polygonGrowth{};
        // Restricted P50 rings retain one exact stop-delimited boundary piece.
        // This value travels with saved/history/recovery legs across all pauses.
        unsigned boundaryPiece = NCG76SphereRetreat::NoPiece;
        double circleStartAngle = 0.0, circleEndAngle = NCG76SphereRuntimeGeometry::TwoPi;
        ProfilePart approachPrefix{}, approachTail{};
        double approachStart = 0.0, approachSpeed = 0.0;
        bool approachProfile = false;
    };
    bool InsideTravel(const Point8& point) const noexcept;
    bool AtCommand(const Point8& actual) const noexcept;
    static double GrowthFractionAt(const Leg& leg,double position) noexcept;
    bool InitializeGrowth(Leg& next,const NCG76SphereCycle::Geometry& geometry,unsigned layer,double from,double to,
        const Point8& end) noexcept;
    bool EvaluateGrowthLeg(const NCG76SphereCycle::Geometry& geometry,const Leg& leg,double position,
        Point8& point,Point3& tangent,Point3& curvature) const noexcept;
    bool StartFlushGrowth(const NCG76SphereCycle::Geometry& geometry,unsigned layer,double from,double to,
        const Point8& end,Phase phase,double feed) noexcept;
    bool StartProfile(Leg& leg) noexcept;
    bool BuildProfilePart(double length,double startSpeed,double endSpeed,double speedLimit,
        double acceleration,double deceleration,ProfilePart& part) noexcept;
    bool ConfigureFlushProfile(Phase phase) noexcept;
    bool FlushOutboundStartDistance(Phase phase,double& distance) const noexcept;
    double FlushFeed(Phase phase) const noexcept;
    bool EvaluateProfilePart(const ProfilePart& part,double elapsed,double& position,double& speed,double& acceleration) const noexcept;
    bool InitializeLine(const Point8& end,Leg& next) noexcept;
    bool LimitNativeLine(Leg& next,const NCG76SphereRuntimeGeometry::Geometry* limitGeometry=nullptr) const noexcept;
    bool NativeRatio(const Leg& leg,Native6& ratio) const noexcept;
    bool StartLine(const Point8& end,Phase phase,double feed,
        double acceleration=0.0,double deceleration=0.0) noexcept;
    double FlushAcceleration(double targetSpeed,bool circle=false,const Native6* direction=nullptr) const noexcept;
    double FlushDeceleration(double targetSpeed,bool circle=false,const Native6* direction=nullptr) const noexcept;
    double FlushRampTime(bool acceleration,bool circle,const Native6& direction) const noexcept;
    bool StartNominal(Phase phase) noexcept;
    bool StartSphericalStroke(Phase phase,double from,double to,double feed,unsigned layer=0U) noexcept;
    bool StartBoundaryPiece(Phase phase,unsigned pieceIndex) noexcept;
    bool MachiningWorkPhase(Phase phase) const noexcept;
    bool EvaluateLeg() noexcept;
    bool AdvanceLeg(double dt,bool brake,bool& finished) noexcept;
    bool AdvanceGap(double dt,double signedTarget,bool& finished,bool flushReturn=false,bool gapControlled=true,
        double accelerationLimit=0.0,double decelerationLimit=0.0) noexcept;
    bool IsPhysicalB2FlushArc() const noexcept;
    bool AdvanceB2FlushArc(const Input& input,double dt,double signedTarget,bool& finished,bool gapControlled) noexcept;
    void ClearShortRetreatBoundary() noexcept;
    bool ObserveShortRetreatBoundary(const Input& input,std::uint64_t deltaUs) noexcept;
    bool ReturnGapEligible() const noexcept;
    bool AdvanceReturnGap(const Input& input,double dt,bool& finished) noexcept;
    bool TryReturnGapHandoff(const Input& input) noexcept;
    bool TryReturnGapNominalJoin(const Input& input) noexcept;
    Fault AcknowledgeReturnGapHandoff(const Input& input) noexcept;
    bool DetailReturnGapPhase() const noexcept;
    bool ProjectReturnLeg(const Leg& target,double& position,double& speed,double& acceleration) const noexcept;
    bool ReturnHandoffReady(const Leg& target,double position,double speed,double acceleration,const Input& input) const noexcept;
    bool BeginReturnGapMachining(const Input& input) noexcept;
    enum class CenterWashStage : std::uint8_t { None, ToCenter, Lift, ReturnAxis, ReturnToWork, ToRadialTop };
    bool CenterReturnWashEnabled() const noexcept;
    bool CenterReturnWashRouteValid() const noexcept;
    bool StartCenterWashLeg(CenterWashStage stage) noexcept;
    bool ContinueCenterWash() noexcept;
    bool StartReturnGapWashLeg(bool returning) noexcept;
    bool B2ReturnStation(double position,double& station) const noexcept;
    bool B2ReturnWashAvailable() const noexcept;
    bool CaptureB2ReturnWash() noexcept;
    void RestoreB2ReturnEnvelope() noexcept;
    void CaptureReturnGapWash(const Input& input) noexcept;
    void ContinueReturnGapMachining(const Input& input) noexcept;
    bool CanReturnGapPrevious() const noexcept;
    void ContinueReturnGapPrevious(const Input& input) noexcept;
    bool BrakeEndpoint(double& stopTime,double& stopPosition) const noexcept;
    bool StartBrake(Phase phase) noexcept;
    void StartSettle(Phase phase,SettleAction action,const Input& input) noexcept;
    bool Settled(const Input& input,double dt,double elapsedDt) noexcept;
    void ContinueAfterSettle(const Input& input) noexcept;
    void NextNominal(const Input& input) noexcept;
    void RefreshMachiningTimeFeedback() noexcept;
    bool UpdateMachiningTime(const Input&,std::uint64_t deltaUs,bool holdEdge) noexcept;
    void BeginTimeLimitStop(const Input&) noexcept;
    void ContinueTimedStop(const Input&) noexcept;
    void CompleteTimed(const Input&) noexcept;
    bool HandleAdditionalEndpoint(const Input&) noexcept;
    void CompleteSphereWithAdditional(const Input&) noexcept;
    void CompleteContourWithAdditional(const Input&) noexcept;
    void ApplyLiveOrbitCriteria(std::uint32_t,std::uint8_t) noexcept;
    bool ApplyPendingLiveOrbitCriteria() noexcept;
    void RefreshOrbitCompletionFeedback() noexcept;
    void ObserveOrbitCompletion(const Input&,bool holdEdge) noexcept;
    bool BeginOrbitInspectionSweep(const Input&,bool atPerimeter=false) noexcept;
    bool StartJoinedBottomLap(const Input&) noexcept;
    void FinishOrbitInspectionCircle() noexcept;
    void CompleteOrbitInspectionSweep(const Input&,bool atPerimeter=false) noexcept;
    void CaptureOrbitSweepDiagnostic(const Input&,bool atPerimeter,bool accepted) noexcept;
    void CheckFinishEndpoint(const Input& input) noexcept;
    void BeginFinishFlush(const Input& input) noexcept;
    bool ObserveFinishProgress(double previousPosition) noexcept;
    void BeginHold(const Input& input) noexcept;
    void BeginPrimitiveHold(const Input& input) noexcept;
    void CapturePrimitiveHold(const Input& input) noexcept;
    void SaveHoldAnchor(const Input& input) noexcept;
    void BeginFlush(const Input& input) noexcept;
    void CaptureFlush(const Input& input) noexcept;
    bool FlushDistanceAvailable() const noexcept;
    bool BallHubWash() const noexcept {return NCG76SphereRetreat::BallHubWash(request_.geometry,request_.retreatMode);}
    NCG76BallFlushRoute::Route ballFlushRoute_{},ballHoldRoute_{};
    NCG76CenterB2Route::Route centerB2Route_{},centerHoldRoute_{};
    bool centerHoldRouteBound_=false,layeredWashSurfaceLeg_=false;
    const NCG76CenterB2Route::Route* ActiveCenterHoldRoute(const NCG76SphereRuntimeGeometry::Geometry& g) const noexcept;
    bool LayeredSphereWash() const noexcept
    {return NCG76SphereRetreat::LayeredSphereWash(request_.geometry,request_.retreatMode);}
    bool CenterB2Wash() const noexcept {return feedback_.flushCenterRoute;}
    bool IssuedCenterB2Wash() const noexcept
    {return CenterB2Wash()&&(feedback_.flushCheckpointSaved||returnGapWork_.active);}
    bool BallWashPlanAt(const NCG76BallFlushRoute::Route&,double station,double requested,double& floor,double& applied) const noexcept;
    bool SameParentHistoryFlushAvailable(const Leg& historyLeg) const noexcept;
    double NextFlushHeight(bool& deep,std::uint64_t& ordinal) const noexcept;
    bool StartFlushPathLeg(bool reverse) noexcept;
    bool StartFlushSpan(const NCG76SphereRuntimeGeometry::Geometry&,const NCG76SphereRetreat::Span&,
        double start,double finish,Phase,const Point8* exactEnd=nullptr,
        const NCG76SphereRetreat::Span* local=nullptr,const NCG76CenterB2Route::Route* centerRoute=nullptr) noexcept;
    struct PreviousFlushState {
        unsigned ordinal=0U,firstOrdinal=0U,used=0U;
        double floor=0.0,station=0.0,start=0.0,end=0.0;
        double localDistance=0.0,outwardDistance=0.0,spokeDistance=0.0;
        bool planned=false,active=false,returning=false,rejoined=false;
    } previousFlush_{};
    bool PreviousFlushPlanned() const noexcept {return previousFlush_.planned;}
    const NCG76SphereRuntimeGeometry::Geometry* BorrowedFlushGeometry() const noexcept
    {return previousFlush_.active&&previousFlush_.ordinal<recovery_.historyCount?
        &recovery_.history[previousFlush_.ordinal]:nullptr;}
    bool PreviousFlushTotal(const NCG76SphereRuntimeGeometry::Geometry&,double&) const noexcept;
    bool PreviousFlushPoint(const NCG76SphereRuntimeGeometry::Geometry&,double,Point8&) const noexcept;
    double PlanPreviousFlush(double requested,double local,PreviousFlushState&,bool allowLocalPartial=false) const noexcept;
    double CenterB2Plan(const NCG76CenterB2Route::Route&,double station,double requested,
        PreviousFlushState&,double& floor) const noexcept;
    bool StartPreviousFlush() noexcept;
    bool DrivePreviousFlush(bool returning) noexcept;
    bool CanReverseBorrowedReturn() const noexcept;
    bool ReverseBorrowedReturn() noexcept;
    bool OrientPreviousFlushReturn() noexcept;
    double BorrowedReturnRemaining() const noexcept;
    bool CanReenterBorrowedReturn() const noexcept;
    bool ReenterBorrowedReturn() noexcept;
    bool PlanRadialB2(const Point8& anchor,const Point8& hub,Point8& top) noexcept;
    bool CaptureRadialB2() noexcept;
    void NextFlushLeg(const Input& input) noexcept;
    bool StartFlushLine(const Point8& end,Phase phase) noexcept;
    void HoldDuringFlush(const Input& input) noexcept;
    bool CanEnterGapHistory() const noexcept;
    bool PreviousLegJoinsNominal(const Leg& nominal) const noexcept;
    void BeginGapHistory(const Input& input) noexcept;
    bool SeedPreviousPrimitive(const NCG76SphereRuntimeGeometry::Geometry& geometry) noexcept;
    const NCG76SphereRuntimeGeometry::Geometry& ActiveLegGeometry() const noexcept
    {return recovery_.evaluationGeometry?*recovery_.evaluationGeometry:
        BorrowedFlushGeometry()?*BorrowedFlushGeometry():previousPrimitiveLegActive_?previousPrimitive_:request_.geometry;}
    double LegCoordinateError() const noexcept
    {return (std::max)(request_.geometry.coordinateErrorBoundMm,ActiveLegGeometry().coordinateErrorBoundMm);}
    void Fail(Fault fault,bool emergency=true) noexcept;
    void RefreshOutput() noexcept;
    enum class RecoveryStage:std::uint8_t
    {None,Capture,BridgeOutPath,BridgeOutLines,Retreat,Held,Jog,JogStopping,JogSettle,
     JogReturn,Forward,BridgeInPath,BridgeInLines,Restore,PauseBraking,PauseSettle,Paused,HeldRequalify};
    struct RecoveryPaceObservation {
        std::uint64_t tick=0;
        double followingErrorMm=0.0,trackingLimitMmS=0.0,approachLimitMmS=-1.0,targetMmS=0.0;
    };
    struct RecoveryState {
        NCHoldRecovery::Config config{};
        const NCG76SphereRuntimeGeometry::Geometry* history=nullptr;
        const NCG76SphereRuntimeGeometry::Geometry* evaluationGeometry=nullptr;
        const NCG76SphereRuntimeGeometry::Geometry* bridgeGeometry=nullptr;
        std::uint32_t historyCount=0U,targetOrdinal=0U,ordinal=0U;
        std::uint32_t sourceOrdinal=0U;
        bool borrowedFlushSource=false;
        RecoveryStage stage=RecoveryStage::None,pausedStage=RecoveryStage::None;
        Phase sourcePhase=Phase::Idle,pausedMovePhase=Phase::Idle;
        SettleAction sourceAction=SettleAction::BeginNominal;
        Leg sourceLeg{},pausedMoveLeg{};
        Feedback sourceFeedback{};
        Point8 processPoint{},nominalAnchor{},retreatAnchor{},jogStart{};
        Point8 inspectionMinimum{},inspectionMaximum{};
        std::array<Point8,3U> bridgePoints{};
        // Stop-delimited, actually commanded XYZ detours. No endpoint chord
        // or incomplete journal is allowed to authorize inspection return.
        std::array<Point8,64U> inspectionPoints{};
        unsigned bridgeCount=0U,bridgeIndex=0U,inspectionCount=0U,inspectionIndex=0U;
        double nominalStation=0.0,pathStation=0.0,pathTarget=0.0;
        double legStartStation=0.0,legEndStation=0.0;
        double bridgeStartStation=0.0,bridgeEndStation=0.0;
        double inspectionFeed=0.0,trackingWaitSeconds=0.0,trackingWaitStation=0.0;
        RecoveryPaceObservation pace{};
        bool enabled=false,active=false,captured=false,brakingCapture=false,jogStop=false,inspectionTravelReady=false;
        bool retreatConfigured=false;
        bool rewindToHeldAnchor=false;
    } recovery_{};
    const NCG76SphereRuntimeGeometry::Geometry& RecoveryGeometry(unsigned ordinal) const noexcept;
    bool RecoveryTotal(const NCG76SphereRuntimeGeometry::Geometry&,double&) const noexcept;
    bool RecoveryStation(Phase,unsigned,const Leg&,double&) const noexcept;
    bool StartRecoveryLine(const Point8&,bool returning,Phase=Phase::RecoveryMove) noexcept;
    bool StartRecoveryPath(const NCG76SphereRuntimeGeometry::Geometry&,double,double,bool returning) noexcept;
    void StepRecoveryMove(const Input&,double dt) noexcept;
    bool BeginRecoveryHold(const Input&) noexcept;
    bool PhysicalStoppedStation(double& station,bool contourApproachOnly) noexcept;
    bool PrepareHoldOnIssuedFlush() noexcept;
    bool PrepareHoldOnCenterReturn() noexcept;
    bool IsStoppedJoinedReentry() const noexcept;
    bool PrepareRadialHoldRoute() noexcept;
    void PreparePhysicalOrbitHoldRoute() noexcept;
    bool CaptureRecoveryStop(const Input&) noexcept;
    void ContinueRecovery(const Input&) noexcept;
    bool RewindRecoveryReturn(const Input&) noexcept;
    void DriveRecoveryPath(const Input&,bool returning) noexcept;
    void RestoreRecoveryCheckpoint(const Input&) noexcept;
    void StepRecovery(const Input&,double dt,double elapsedDt,bool holdEdge) noexcept;
    bool RequalifyLateHeldClock(const Input&) noexcept;
    void RefreshRecoveryFeedback() noexcept;

    Request request_{};
    FlushConfig flush_{};
    FlushConfig pendingFlushConfig_{};
    bool pendingFlushFeeds_=false;
    GapConfig gap_{};
    struct ShortRetreatBoundaryState {
        std::uint64_t startUs=0ULL,elapsedUs=0ULL,lastTick=0ULL;
        bool waiting=false;
    } shortRetreatBoundary_{};
    struct FlushArcPaceState {
        std::uint64_t tick=0ULL;
        double waitSeconds=0.0,waitStation=0.0;
        Phase phase=Phase::Idle;
        bool reverse=false;
    } flushArcPace_{};
    Output output_{};
    Feedback feedback_{};
    Leg leg_{}, savedLeg_{};
    bool returnGapLatched_=false,returnGapAwaitingSend_=false,historyReturnContact_=false;
    std::uint64_t returnGapHandoffTick_=0ULL;
    std::uint32_t returnGapCaptureCount_=0U,returnGapHandoffCount_=0U;
    struct ReturnGapWorkState {
        Leg pathLeg{},workLeg{};
        Point8 workAnchor{}, centerWashTop{};
        double retreatPosition=0.0;
        double b2RootAnchor=0.0,b2RootFloor=0.0;
        double b2WorkSpanStart=0.0,b2WorkSpanEnd=0.0;
        bool b2WashActive=false;
        std::uint64_t previousFlushHighWater=0ULL;
        Phase returnPhase=Phase::Idle;
        CenterWashStage centerStage=CenterWashStage::None;
        bool active=false,washing=false,returning=false;
    } returnGapWork_{};
    // Persistent, bounded history: no stack array, allocator or prior parent.
    Leg previousLeg_{}, historyNominalLeg_{};
    Phase previousPhase_ = Phase::Idle;
    unsigned previousLayer_ = 0U;
    bool previousLegValid_ = false;
    NCG76SphereRuntimeGeometry::Geometry previousPrimitive_{};
    bool previousPrimitiveLegActive_ = false;
    struct FinishState { bool forcedFlush=false,returnedPending=false,reworkLatched=false; } finish_{};
    struct MachiningTimeState {
        std::uint64_t totalElapsedUs=0ULL,additionalElapsedUs=0ULL;
        NCMachiningTime::PauseReason totalPause=NCMachiningTime::PauseReason::None;
        NCMachiningTime::PauseReason additionalPause=NCMachiningTime::PauseReason::Waiting;
        bool additionalStarted=false,additionalSatisfied=false,additionalSweeping=false,totalExpired=false;
        Point8 endpoint{};
        bool endpointReady=false,historyReturn=false;
    } machiningTime_{};
    RadialWorkLayout radialWork_{};
    // Each polar third and the finishing rim must independently meet E16.
    // Only the first forward traversal of a station can classify its length.
    struct SphericalZones {
        std::array<double,5> edge{};
        std::array<double,4> excluded{},error{};
        double frontier=0.0;
        bool Begin(const NCG76P51::Curve& curve,bool descending=false) noexcept
        {
            edge={{0.0,NCG76P51::StationAtPolarFraction(curve,1.0/3.0),
                NCG76P51::StationAtPolarFraction(curve,2.0/3.0),
                NCG76P51::GrowthLength(curve),NCG76P51::Length(curve)}};
            if(descending){
                const auto outward=edge;
                for(unsigned z=0U;z<edge.size();++z)edge[z]=outward.back()-outward[4U-z];
            }
            frontier=0.0;excluded.fill(0.0);error.fill(0.0);
            for(unsigned z=0U;z<4U;++z)if(!std::isfinite(edge[z+1U])||edge[z+1U]<=edge[z])return false;
            return true;
        }
        void Observe(double previous,double station,bool connected,bool qualified) noexcept
        {
            if(station<=frontier)return;
            // A hole in the station stream is excluded even if the first
            // sample after the interruption is electrically qualified.
            const double end=connected&&qualified?
                (std::max)(frontier,(std::min)(previous,station)):station;
            if(end>frontier)for(unsigned z=0U;z<4U;++z){
                const double width=(std::min)(end,edge[z+1U])-(std::max)(frontier,edge[z]);
                if(width<=0.0)continue;
                const double add=width-error[z],sum=excluded[z]+add;
                error[z]=(sum-excluded[z])-add;excluded[z]=sum;
            }
            frontier=station;
        }
        std::uint32_t Percent(unsigned z) const noexcept
        {
            const double length=edge[z+1U]-edge[z];
            const double visited=(std::min)(edge[z+1U],frontier)-edge[z];
            return NCG76OrbitCompletion::PhysicalPercent(visited-excluded[z],length);
        }
        std::uint32_t MinimumPercent() const noexcept
        {
            std::uint32_t worst=NCG76OrbitCompletion::FullPercent;
            for(unsigned z=0U;z<4U;++z)worst=(std::min)(worst,Percent(z));
            return worst;
        }
    } sphericalZones_{};
    struct OrbitInspectionState {
        unsigned radialSpoke=0U;
        std::uint32_t minimumSpokePercent=NCG76OrbitCompletion::FullPercent;
        NCG76OrbitCompletion::Coverage coverage{};
        NCG76OrbitCompletion::PhysicalCoverage physicalCoverage{};
        double voltageThresholdV=0.0;
        bool physicalVoltageRule=false,voltageThresholdValid=false;
        std::uint32_t QualifiedPercent(double credited) const noexcept
        {return physicalVoltageRule?NCG76OrbitCompletion::PhysicalPercent(credited,expectedLength):
            NCG76OrbitCompletion::Percent(credited,expectedLength);}
        bool BeginCoverage(double length) noexcept
        {return physicalVoltageRule?physicalCoverage.Begin(length):coverage.Begin(length);}
        double CurrentQualifiedLength() const noexcept
        {return physicalVoltageRule?physicalCoverage.QualifiedLength():coverage.QualifiedLength();}
        double expectedLength=0.0,qualifiedLength=0.0,lastStation=0.0;
        unsigned expectedCircles=0U,closedCircles=0U;
        std::uint32_t qualifiedPasses=0U,percent=0U;
        std::uint64_t attempts=0ULL;
        // Execution-owned count; diagnostic evidence only observes this value.
        std::uint64_t failedSweeps=0ULL;
        NCG76OrbitCompletion::State state=NCG76OrbitCompletion::State::Disabled;
        bool active=false,lastStationValid=false,circleOpen=false,percentAvailable=false,attemptInvalid=false;
        bool awaitingCenter=false;
        NCG76OrbitCompletion::AttemptEvidence evaluation{};
        NCG76OrbitCompletion::SweepDiagnostic diagnostic{};
    } orbitInspection_{};
    // A recipe edit reconstructs OrbitInspectionState. The last completed
    // snapshot and its session sequence survive until the whole Cycle resets.
    NCG76OrbitCompletion::SweepDiagnostic lastOrbitSweepDiagnostic_{};
    bool previousInspectionLap_=false;
    std::uint32_t liveOrbitThreshold_=0U,pendingOrbitThreshold_=0U;
    std::uint8_t liveOrbitRetry_=0U,pendingOrbitRetry_=0U;
    bool liveOrbitCriteria_=false,pendingLiveOrbitCriteria_=false;
    std::uint64_t archivedOrbitAttempts_=0ULL,archivedOrbitFailures_=0ULL;
    Point8 savedAnchor_{}, savedCenter_{};
    Point8 flushTop_{}, flushWaypoint_{};
    double flushPathTarget_ = 0.0, flushPathLegStart_ = 0.0, flushPathLegEnd_ = 0.0;
    unsigned flushRouteIndex_ = 0U;
    Phase savedPhase_ = Phase::InitialDepth;
    // G01/G02/G03 HOLD pauses the current real leg in place. No nominal or
    // excursion chord is generated, and a flush keeps its selected identity.
    Phase primitivePausedPhase_ = Phase::Idle;
    SettleAction primitivePausedAction_ = SettleAction::BeginNominal;
    bool primitivePaused_ = false;
    SettleAction settleAction_ = SettleAction::BeginNominal;
    std::uint64_t lastTick_ = 0ULL,lastNowUs_ = 0ULL,lastPhysical_ = 0ULL;
    std::uint64_t lastHold_ = 0ULL,lastStart_ = 0ULL,heldStartFloor_ = 0ULL,settleTick_ = 0ULL,settlePhysical_ = 0ULL;
    std::uint64_t flushHighWater_ = 0ULL;
    unsigned settledSamples_ = 0U;
    double elapsed_ = 0.0,settleElapsed_ = 0.0,settleProvedSeconds_ = 0.0;
    bool initialized_ = false,lastHoldLevel_ = false;
};
} // namespace NCG76SphereCycle

namespace NCG76SphereCycle
{
namespace Detail
{
inline bool Positive(double value) noexcept { return std::isfinite(value) && value>0.0; }
inline bool IsHelix(const Geometry& geometry) noexcept
{ return NCG76SphereRuntimeGeometry::ArcAxialTravelMm(geometry)!=0.0; }
inline double ArcCurvatureSpeed(const Geometry& geometry,double radius,double budget) noexcept
{
    if(!IsHelix(geometry))return std::sqrt(budget)*std::sqrt(radius);
    // A circular helix has curvature r / (ds/dtheta)^2.
    const double lengthPerRadian=geometry.travelMm/geometry.arcSweepRad;
    return std::sqrt(budget)*(lengthPerRadian/std::sqrt(radius));
}
template<std::size_t N> inline bool Finite(const std::array<double,N>& point) noexcept
{ for(double value:point)if(!std::isfinite(value))return false;return true; }
inline double Norm(const Point3& value) noexcept
{ return std::hypot(std::hypot(value[0],value[1]),value[2]); }
inline std::uint32_t ClassifyClockFault(std::uint64_t previousTick,
    std::uint64_t previousNowUs,const Input& input,
    std::uint64_t minimumTickUs,std::uint64_t maximumTickUs) noexcept
{
    std::uint32_t reasons = 0U;
    if(input.tick <= previousTick) reasons |= TickNonIncreasing;
    else if(input.tick - previousTick != 1ULL) reasons |= TickGap;
    if(input.nowUs <= previousNowUs) reasons |= TimeNonIncreasing;
    else {
        const std::uint64_t delta = input.nowUs - previousNowUs;
        if(delta < minimumTickUs) reasons |= IntervalTooShort;
        if(maximumTickUs && delta > maximumTickUs) reasons |= IntervalTooLong;
    }
    return reasons;
}
inline bool IsBoundedHeldClockDelay(std::uint64_t intervalUs,std::uint64_t normalLimitUs) noexcept
{
    // Permit one additional nominal 250-us EtherCAT period only at standstill.
    return intervalUs>normalLimitUs&&intervalUs-normalLimitUs<=250ULL;
}
inline bool IsNominal(Phase phase) noexcept
{ return (phase>=Phase::InitialDepth && phase<=Phase::AdvanceCenter)||
    phase==Phase::ContourNominal||phase==Phase::ContourFinish; }
inline bool IsFallbackHoldTransit(Phase phase) noexcept
{
    return phase==Phase::HoldToCenter||phase==Phase::HoldToStart||
        phase==Phase::ResumeToCenter||phase==Phase::ResumeToAnchor;
}
inline bool IsRecovery(Phase phase) noexcept
{return phase>=Phase::RecoveryBrake&&phase<=Phase::InspectionJogReturn;}
inline bool IsExcursion(Phase phase) noexcept
{ return phase==Phase::HoldToCenter || phase==Phase::HoldToStart || phase==Phase::ResumeToCenter || phase==Phase::ResumeToAnchor ||
    phase==Phase::FlushLift || phase==Phase::FlushReturn || phase==Phase::FlushToCenter ||
    phase==Phase::FlushFromCenter || phase==Phase::FlushPathRetreat || phase==Phase::FlushPathReturn ||
    phase==Phase::TimedHistoryReturn || phase==Phase::TimedReturnCenter; }
inline bool IsSettling(Phase phase) noexcept
{ return phase==Phase::Settle || phase==Phase::HoldSettle || phase==Phase::FaultSettle || phase==Phase::FlushSettle ||
    phase==Phase::GapHistorySettle || phase==Phase::RecoverySettle || phase==Phase::TimeLimitSettle; }
inline unsigned NominalWorkEndIndex(const Geometry& geometry) noexcept
{
    const unsigned count=NCG76OrbitContour::NominalLegCountFor(geometry);
    return count?count-1U:24U;
}
inline bool IsFlushWorkPhase(Phase phase,unsigned layer=0U,unsigned finishLegCount=4U,
    unsigned nominalWorkEndIndex=24U,bool restricted=false) noexcept
{ return phase==Phase::InitialDepth || phase==Phase::CircleEntry || phase==Phase::Orbit ||
    (phase==Phase::ContourNominal&&layer<nominalWorkEndIndex)||
    (phase==Phase::ContourFinish&&(restricted?(finishLegCount>=1U&&finishLegCount<=56U):
        (finishLegCount>=3U&&finishLegCount<=12U))&&layer<finishLegCount); }
inline bool IsFlushMotionPhase(Phase phase) noexcept
{return phase==Phase::FlushToCenter||phase==Phase::FlushLift||phase==Phase::FlushReturn||
    phase==Phase::FlushFromCenter||phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn;}
inline bool IsFlushReturnPhase(Phase phase) noexcept
{return phase==Phase::FlushReturn||phase==Phase::FlushFromCenter||phase==Phase::FlushPathReturn;}
// Convert native line-coordinate discrepancies to an already-admitted metric
// projection bound. Degrees remain in native units until divided by their
// own degrees/mm ratio; stationary and absent coordinates stay exact.
inline bool MixedLineProjection(const Geometry& geometry,const Point8& candidate,const Point8& anchor,
    double metricBudget,double& projection) noexcept
{
    projection=0.0;
    if(geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Line||!Positive(geometry.travelMm)||!Positive(metricBudget))return false;
    const auto& identity=geometry.frame.translation.axisIdentity;
    const double infinity=std::numeric_limits<double>::infinity();
    for(unsigned axis=0U;axis<8U;++axis){
        const double delta=axis<6U?geometry.endMCS[axis]-geometry.startMCS[axis]:0.0;
        if(axis>=6U||!identity.exists[axis]||delta==0.0){
            if(std::memcmp(&candidate[axis],&anchor[axis],sizeof(double))!=0)return false;
            continue;
        }
        const double ratio=std::fabs(delta/geometry.travelMm);
        const double nativeError=NCG76SphereRuntimeGeometry::NativeAxisErrorBound(geometry,axis);
        const double error=std::fabs(candidate[axis]-anchor[axis]);
        if(!Positive(ratio)||!std::isfinite(nativeError)||nativeError<0.0||!std::isfinite(error))return false;
        const double nativeSpan=std::nextafter(metricBudget*ratio,infinity);
        const double nativeBudget=std::nextafter(nativeSpan+nativeError,infinity);
        if(!std::isfinite(nativeBudget)||error>nativeBudget)return false;
        const double excess=error>nativeError?(error-nativeError)/ratio:0.0;
        const double upper=excess==0.0?0.0:std::nextafter(std::nextafter(excess,infinity),infinity);
        if(!std::isfinite(upper)||upper>metricBudget)return false;
        projection=(std::max)(projection,upper);
    }
    return true;
}
// A stopped interior cursor can be closer to an endpoint than the global
// station representation can retain. Coalesce only that station identity,
// under the existing physical arithmetic budget; never rewrite the cursor or
// its exact saved command. The final return still targets that saved command.
inline bool ResolveStoppedFlushStation(const Geometry& geometry,NCG76SphereRetreat::Stage stage,
    unsigned layer,double progress,double length,const Point8& anchor,double height,double& station,
    unsigned pieceIndex=NCG76SphereRetreat::NoPiece) noexcept
{
    if(!Positive(length)||!std::isfinite(progress)||progress<0.0||progress>length||
       !Finite(anchor)||!Positive(height))return false;
    const double fraction=progress/length;
    if(NCG76SphereRetreat::Station(geometry,stage,layer,fraction,station,pieceIndex))return true;
    if(!(fraction>0.0&&fraction<1.0))return false;
    NCG76SphereRetreat::Span span{};
    if(!NCG76SphereRetreat::GetSpan(geometry,stage,layer,span,pieceIndex))return false;
    const double rounded=span.start+(span.end-span.start)*fraction;
    const bool atStart=rounded==span.start,atEnd=rounded==span.end;
    if(!atStart&&!atEnd)return false;
    const double residual=atStart?progress:length-progress;
    const double budget=(std::min)(geometry.arithmeticErrorBoundMm,height/64.0);
    const double endpointStation=atStart?span.start:span.end;
    const double interiorStation=std::nextafter(endpointStation,atStart?
        std::numeric_limits<double>::infinity():-std::numeric_limits<double>::infinity());
    const double stationUlp=std::fabs(interiorStation-endpointStation);
    if(!Positive(budget)||!Positive(stationUlp)||!std::isfinite(residual)||residual<0.0||
       residual>(std::min)(budget,stationUlp))return false;
    Point8 endpoint{},center{};
    if(!NCG76SphereRetreat::Evaluate(geometry,span,atStart?0.0:1.0,endpoint,center))return false;
    // Exact coordinate aliases can retain the endpoint station unchanged.
    if(std::memcmp(endpoint.data(),anchor.data(),sizeof(Point8))==0){station=rounded;return true;}
    // The local residual fits within one global station ULP.
    // Three reconstructed machine coordinates on a quadratic side have
    // separate rounding errors, covered by the admitted frame budget.
    const bool boundedCurve=(NCG76OrbitContour::HasGrowingPolygon(geometry)||NCG76OrbitContour::IsBallMeridian(geometry))&&
        NCG76SphereRetreat::IsContourCurve(geometry,stage,layer);
    const double projectionBudget=boundedCurve?budget:(std::min)(budget,stationUlp);
    bool mixedLine=false;
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line)
        for(unsigned axis=3U;axis<6U;++axis)mixedLine=mixedLine||geometry.endMCS[axis]!=geometry.startMCS[axis];
    Point3 error{};double endpointProjection=0.0;
    if(mixedLine){if(!MixedLineProjection(geometry,endpoint,anchor,projectionBudget,endpointProjection))return false;}
    else{
        if(std::memcmp(endpoint.data()+3U,anchor.data()+3U,5U*sizeof(double))!=0)return false;
        for(unsigned axis=0U;axis<3U;++axis)error[axis]=endpoint[axis]-anchor[axis];
        if(!Finite(error)||Norm(error)>projectionBudget)return false;
    }
    // A distinct stopped point must never gain unvisited station distance.
    // Use the representable floor, and prove its coordinate projection under
    // the SAME admitted error budget; no new physical phase or cursor change.
    double floor=atStart?span.start:interiorStation;
    double mappedResidualUpper=0.0;
    if(atEnd&&boundedCurve&&(!NCG76SphereRetreat::ConservativeEndStation(span,length,residual,true,floor,mappedResidualUpper)||
       span.end-floor>budget))return false;
    if(atEnd&&!(floor>span.start&&floor<span.end))return false;
    Point8 projected{};
    if(!NCG76SphereRetreat::Evaluate(geometry,span,NCG76SphereRetreat::Fraction(span,floor),projected,center))return false;
    double projection=0.0;
    if(mixedLine){if(!MixedLineProjection(geometry,projected,anchor,projectionBudget,projection))return false;}
    else{
        if(std::memcmp(projected.data()+3U,anchor.data()+3U,5U*sizeof(double))!=0)return false;
        for(unsigned axis=0U;axis<3U;++axis)error[axis]=projected[axis]-anchor[axis];
        projection=Norm(error);
    }
    const double target=floor-height;
    const double distanceError=std::fabs((floor-target)-height);
    if(!Finite(error)||!std::isfinite(target)||!std::isfinite(distanceError)||
       projection>projectionBudget||projection+distanceError+mappedResidualUpper>budget)return false;
    station=floor;return true;
}
}

inline NCG76SphereRetreat::Stage RecoveryNominalStage(Phase phase) noexcept
{
    return phase==Phase::ContourFinish?NCG76SphereRetreat::Stage::ContourFinish:
        phase==Phase::ContourNominal?NCG76SphereRetreat::Stage::ContourNominal:
        static_cast<NCG76SphereRetreat::Stage>(static_cast<unsigned>(phase)-static_cast<unsigned>(Phase::InitialDepth));
}

inline bool Cycle::MachiningWorkPhase(Phase phase) const noexcept
{
    if(radialWork_.mode)return radialWork_.Cutting(phase,feedback_.layerIndex);
    if(request_.ballTopDown&&phase==Phase::ReturnCenter&&
       request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)return true;
    return Detail::IsFlushWorkPhase(phase,feedback_.layerIndex,NCG76OrbitContour::FinishLegCount(request_.geometry),
        Detail::NominalWorkEndIndex(request_.geometry),NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry))||
        (request_.physicalZManual&&request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&phase==Phase::AdvanceCenter);
}

inline bool IsPhysicalOrbit(const Request& r) noexcept
{
    using Kind=NCG76SphereRuntimeGeometry::Kind;
    return r.physicalZManual&&(r.geometry.kind==Kind::Sphere||r.geometry.kind==Kind::OrbitContour||r.geometry.kind==Kind::SphericalSpiral);
}
inline double MaximumAuthoredFeedMmMin(bool physicalEdm) noexcept
{
    return physicalEdm?NCG76Sphere::MaximumNativeFeedMmMin:100.0;
}
inline bool ValidNominalFeedCap(const Request& r) noexcept
{
    const double cap=r.nominalFeedCapMmMin;
    if(!std::isfinite(cap)||cap<0.0)return false;
    if(IsPhysicalOrbit(r))return !r.parameterFeeds&&cap<=NCG76Sphere::MaximumNativeFeedMmMin;
    if(!r.parameterFeeds)return cap==0.0;
    using Kind=NCG76SphereRuntimeGeometry::Kind;
    return (r.geometry.kind==Kind::Line||(r.geometry.kind==Kind::Arc&&r.retreatMode==2U))&&
        cap<=MaximumAuthoredFeedMmMin(r.physicalZManual);
}
// The source geometry retains its bound feed. Live G76 demand may grow
// beyond that birth value while the native/curvature and authored F limits
// stay fixed for the active leg.
inline double NominalLegFeed(const Request& r,double frozenFeed) noexcept
{
    if(IsPhysicalOrbit(r))return r.nominalFeedCapMmMin>0.0?r.nominalFeedCapMmMin:NCG76Sphere::MaximumNativeFeedMmMin;
    return r.parameterFeeds&&r.nominalFeedCapMmMin>0.0?(std::min)(frozenFeed,r.nominalFeedCapMmMin):frozenFeed;
}

inline bool ValidRecipeFlushHeightLimit(const Request& r) noexcept
{
    using Kind=NCG76SphereRuntimeGeometry::Kind;
    if(r.recipeFlushHeightLimitScaled==-1LL)return true;
    if(r.recipeFlushHeightLimitScaled<0LL||!r.physicalZManual)return false;
    return r.parameterFeeds?(r.geometry.kind==Kind::Line||r.geometry.kind==Kind::Arc):
        (r.geometry.kind==Kind::Sphere||r.geometry.kind==Kind::OrbitContour||r.geometry.kind==Kind::SphericalSpiral);
}
inline bool ValidateRequest(const Request& r) noexcept
{
    const bool sphericalSpiral=r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral;
    if(r.ballTopDown&&NCG76SphereRuntimeGeometry::SphericalSpiralMode(r.geometry)!=51U&&
       !NCG76OrbitContour::IsBallMeridian(r.geometry))return false;
    if((sphericalSpiral||NCG76OrbitContour::IsBallRadial(r.geometry))&&(!NCG76Mode::BallRetreatAllowed(r.retreatMode)||
       r.parameterFeeds||r.concurrentSpindleMask||r.geometry.quadrantMask!=15U))return false;
    if(!ValidRecipeFlushHeightLimit(r))return false;
    if(r.concurrentSpindleMask){
        const auto& frame=r.geometry.frame;
        const auto& axes=frame.translation.axisIdentity;
        if(!r.physicalZManual||(r.concurrentSpindleMask&~0x38U)||
           (r.concurrentSpindleMask&~EDM384Axes::ExistingMask(axes))||
           (frame.fixedEccentric&&(r.concurrentSpindleMask&8U))||
           (r.travelMask&r.concurrentSpindleMask))return false;
        for(unsigned axis=3U;axis<6U;++axis)if(r.concurrentSpindleMask&(1U<<axis)){
            if(!EDM384Axes::IsRotary(axes,axis)||r.geometry.startMCS[axis]!=r.geometry.endMCS[axis])return false;
        }
    }
    if(r.physicalZManual!=r.geometry.frame.physicalZManual)return false;
    if(r.physicalZManual){
        const auto kind=r.geometry.kind;
        const bool line=kind==NCG76SphereRuntimeGeometry::Kind::Line&&r.retreatMode<=4U;
        const bool arc=kind==NCG76SphereRuntimeGeometry::Kind::Arc&&r.retreatMode==2U;
        const bool sphere=kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&
            (r.retreatMode==0U||r.retreatMode==2U||r.retreatMode==3U||r.retreatMode==4U);
        const bool contour=kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
            NCG76SphereRetreat::ValidMode(r.geometry,r.retreatMode);
        if((!line&&!arc&&!sphere&&!contour&&!sphericalSpiral)||r.geometry.travelMm<=0.0)return false;
    }
    if(!NCMachiningTime::ValidConfig({r.totalLimitUs,r.additionalUs}))return false;
    if(!NCG76OrbitCompletion::ValidConfig(r.orbitInspectionRounds,r.orbitThresholdScaled,r.orbitRetryLimit)||
       (r.orbitInspectionRounds&&!sphericalSpiral&&r.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere&&
        r.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour))return false;
    if(r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
       (r.parameterFeeds||
        NCG76OrbitContour::FinishEnabled(r.geometry)!=(r.additionalUs!=0ULL||r.orbitInspectionRounds!=0U)||
        !NCG76SphereRetreat::ValidMode(r.geometry,r.retreatMode)))return false;
    if(NCG76SphereRuntimeGeometry::HasJoinedBottomContour(r.geometry)&&
       (!NCG76SphereRuntimeGeometry::SupportsJoinedBottomContour(r.geometry,r.retreatMode)||
        (!r.additionalUs&&!r.orbitInspectionRounds)))return false;
    if(!ValidNominalFeedCap(r))return false;
    if(!r.session || !NCG76SphereRuntimeGeometry::Valid(r.geometry) ||
       !Detail::Positive(r.feedMmMin) || r.feedMmMin!=r.geometry.feedMmMin ||
       !Detail::Positive(r.returnFeedMmMin) || r.returnFeedMmMin>r.feedMmMin ||
       !Detail::Positive(r.velocityCapMmS) || !Detail::Positive(r.accelerationMmS2) ||
       !Detail::Positive(r.decelerationMmS2) || !std::isfinite(r.accelerationMmS2+r.decelerationMmS2) ||
       !std::isfinite(1.0/r.accelerationMmS2+1.0/r.decelerationMmS2) ||
       !Detail::Positive(r.positionToleranceMm) || !Detail::Positive(r.rotaryToleranceDeg) ||
       !r.settleSamples || r.settleSamples>1000000U ||
       !std::isfinite(r.minimumSettleSeconds) || r.minimumSettleSeconds<0.0 ||
       !Detail::Positive(r.settleTimeoutSeconds) || !Detail::Positive(r.maximumCycleSeconds) ||
       r.minimumSettleSeconds>r.settleTimeoutSeconds ||
       r.maximumCycleSeconds<r.settleTimeoutSeconds || !r.minimumTickUs ||
       r.minimumTickUs>r.maximumTickUs || r.maximumTickUs>1000000ULL ||
       r.settleTimeoutSeconds<=static_cast<double>(r.maximumTickUs)*1e-6 ||
       !NCG76SphereRetreat::ValidMode(r.geometry,r.retreatMode) || (r.travelMask&~0xffU)!=0U || !Detail::Finite(r.travelMin) || !Detail::Finite(r.travelMax)) return false;
    for(unsigned a=0U;a<8U;++a)
        if((r.travelMask&(1U<<a)) &&
           (r.travelMin[a]>=r.travelMax[a] || r.geometry.boundsMinMCS[a]<r.travelMin[a] ||
            r.geometry.boundsMaxMCS[a]>r.travelMax[a])) return false;
    return true;
}

inline double MaximumFlushHeightMm(const Request& request) noexcept
{
    if(request.recipeFlushHeightLimitScaled>=0LL)
        return static_cast<double>(request.recipeFlushHeightLimitScaled)/1000000.0;
    return request.parameterFeeds&&
        (request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line||
         request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc)?10.0:2.0;
}

inline double FlushFeedCeiling(const Request& request,const FlushConfig& config) noexcept
{
    const auto kind=request.geometry.kind;
    if(request.physicalZManual&&!request.parameterFeeds&&
       (kind==NCG76SphereRuntimeGeometry::Kind::Sphere||kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour||
        kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)&&
       config.axisLimitsEnabled&&(config.axisMask&7U)==7U&&
       (config.axisMask&~EDM384Axes::ExistingMask(request.geometry.frame.translation.axisIdentity))==0U&&
       !(config.axisMask&request.concurrentSpindleMask)){
        const EDM384Axes::Budget installed{config.axisVelocityMmS,config.axisAccelerationMmS2,
            config.axisDecelerationMmS2,config.axisMask};
        // Physical G76's authored F is a machining ceiling. Independent pump
        // feeds retain a finite protocol ceiling and every real native-axis
        // MAX/A/D check; an unguarded AIR request cannot borrow this opt-in.
        if(EDM384Axes::Valid(installed))return 100000.0;
    }
    return request.feedMmMin;
}

// A flat B2 contour has no axial entry to lend to an early flush. Its lift
// may consume only the already visited prefix, with a resolvable endpoint.
inline double RetainedFlushHeight(const Geometry& geometry,double station,double requested,bool allowPartial) noexcept
{
    if(!allowPartial)return station>=requested?requested:0.0;
    const double height=(std::min)(station,requested);
    const double ulp=std::nextafter(station,std::numeric_limits<double>::infinity())-station;
    return height>64.0*(std::max)(ulp,geometry.coordinateErrorBoundMm)?height:0.0;
}

inline bool RequiredPhysicalFlushEnvelope(const Geometry& g,unsigned mode,bool enabled,unsigned axis,
    double& low,double& high) noexcept
{
    const bool corner=enabled&&NCG76SphereRetreat::RouteMode(g,mode)==4U&&!NCG76OrbitContour::IsRadial(g);
    return NCG76SphereRetreat::AxisEnvelope(g,mode,corner?g.radiusMm:0.0,axis,low,high);
}

// Prove the fixed route and its arithmetic for both selected heights. On a
// physical machine E6 is a request: retained path and directional headroom
// are resolved after braking, at the point from which this wash actually starts.
inline bool ValidateFlushHeight(const Request& r,double height) noexcept
{
    const unsigned routeMode=EffectiveFlushRouteMode(r);
    if(!ValidRecipeFlushHeightLimit(r)||!Detail::Positive(height)||height>MaximumFlushHeightMm(r)||
       !NCG76SphereRetreat::ValidMode(r.geometry,r.retreatMode))return false;
    // Zero G01 can only settle and complete. Typed configuration remains
    // checked, while no unused lift or retained-path capacity is invented.
    if(r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&r.geometry.travelMm==0.0)return true;
    if(routeMode==2U||((r.physicalZManual||NCG76OrbitContour::IsBallRadial(r.geometry))&&r.retreatMode==2U)){
        double maximum=0.0;
        if(!NCG76SphereRetreat::MaximumFlushStation(r.geometry,maximum))return false;
        height=RetainedFlushHeight(r.geometry,maximum,height,
            r.physicalZManual||NCG76SphereRetreat::LayeredSphereWash(r.geometry,r.retreatMode)||
            NCG76SphereRetreat::BallHubWash(r.geometry,r.retreatMode)||
            NCG76OrbitContour::IsBallRadial(r.geometry)||NCG76OrbitContour::IsZeroDepthExpansion(r.geometry));
        if(!Detail::Positive(height))return false;
        const double ulp=std::nextafter(maximum,std::numeric_limits<double>::infinity())-maximum;
        const double delta=maximum-(maximum-height);
        const double budget=(std::min)(r.geometry.arithmeticErrorBoundMm,height/64.0);
        return Detail::Positive(budget)&&ulp<=budget&&height>64.0*(std::max)(ulp,r.geometry.coordinateErrorBoundMm)&&
            Detail::Positive(delta)&&std::fabs(delta-height)<=budget;
    }
    if(routeMode==4U&&!NCG76OrbitContour::IsRadial(r.geometry)&&height<r.geometry.radiusMm)return false;
    if(r.physicalZManual){
        // The nominal box (and mandatory B4 45-degree corner) is immutable.
        // Extra straight lift is clipped against the frozen travel intersection
        // at the stopped anchor. Requiring full E6 at every possible anchor
        // would reject valid height edits on shallow cuts and near axis limits.
        for(unsigned a=0U;a<6U;++a)if(r.travelMask&(1U<<a)){
            double low=0.0,high=0.0;
            if(!RequiredPhysicalFlushEnvelope(r.geometry,r.retreatMode,true,a,low,high)||
               low<r.travelMin[a]||high>r.travelMax[a])return false;
        }
    }
    // G02/G03 B0 freezes its instantaneous tangent only after braking.
    // Admit every possible tangent direction for this immutable arc before
    // motion starts. B1 has the separate, fixed machine +Z meaning.
    if((r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc||
        r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)&&routeMode==0U){
        Point3 error{};bool resolved=false;
        for(unsigned a=0U;a<3U;++a){
            const double low=r.geometry.boundsMinMCS[a]-height,high=r.geometry.boundsMaxMCS[a]+height;
            const double outwardLow=std::nextafter(low,-std::numeric_limits<double>::infinity());
            const double outwardHigh=std::nextafter(high,std::numeric_limits<double>::infinity());
            if(!std::isfinite(outwardLow)||!std::isfinite(outwardHigh)||
               (!r.physicalZManual&&(r.travelMask&(1U<<a))&&(outwardLow<r.travelMin[a]||outwardHigh>r.travelMax[a])))return false;
            const double lo=r.geometry.boundsMinMCS[a]-low,hi=high-r.geometry.boundsMaxMCS[a];
            resolved=resolved||lo>0.0||hi>0.0;
            error[a]=(std::max)(std::fabs(lo-height),std::fabs(hi-height));
        }
        const double budget=(std::min)(r.geometry.arithmeticErrorBoundMm,height/64.0);
        return resolved&&Detail::Positive(budget)&&Detail::Norm(error)<=budget;
    }
    if(r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&(routeMode==0U||routeMode==3U||routeMode==4U)){
        Point8 ratio{};if(!NCG76SphereRuntimeGeometry::LineNativeRatio(r.geometry,ratio))return false;
        const double budget=(std::min)(r.geometry.arithmeticErrorBoundMm,height/64.0);
        if(!Detail::Positive(budget))return false;
        bool resolved=false;
        for(unsigned axis=0U;axis<6U;++axis){
            const double lift=-ratio[axis]*height;
            const double low=r.geometry.boundsMinMCS[axis]+(std::min)(0.0,lift);
            const double high=r.geometry.boundsMaxMCS[axis]+(std::max)(0.0,lift);
            if(!std::isfinite(lift)||!std::isfinite(low)||!std::isfinite(high))return false;
            const double outwardLow=std::nextafter(low,-std::numeric_limits<double>::infinity());
            const double outwardHigh=std::nextafter(high,std::numeric_limits<double>::infinity());
            if(!std::isfinite(outwardLow)||!std::isfinite(outwardHigh)||
               (!r.physicalZManual&&(r.travelMask&(1U<<axis))&&(outwardLow<r.travelMin[axis]||outwardHigh>r.travelMax[axis])))return false;
            if(lift==0.0)continue;
            const double lo=(r.geometry.boundsMinMCS[axis]+lift)-r.geometry.boundsMinMCS[axis];
            const double hi=(r.geometry.boundsMaxMCS[axis]+lift)-r.geometry.boundsMaxMCS[axis];
            const double nativeBudget=std::fabs(ratio[axis])*budget+NCG76SphereRuntimeGeometry::NativeAxisErrorBound(r.geometry,axis);
            if(!std::isfinite(lo)||!std::isfinite(hi)||!std::isfinite(nativeBudget)||
               std::fabs(lo-lift)>nativeBudget||std::fabs(hi-lift)>nativeBudget)return false;
            resolved=resolved||lo!=0.0||hi!=0.0;
        }
        return resolved;
    }
    Point3 lift{},machiningAxis=r.geometry.axis;
    const bool contourCenter=r.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        (routeMode==3U||routeMode==4U);
    if(contourCenter&&!NCG76OrbitContour::CenterFlushAxis(r.geometry,machiningAxis))return false;
    if(routeMode==1U)lift[2]=height;
    else for(unsigned a=0U;a<3U;++a)lift[a]=-machiningAxis[a]*height;
    if(!Detail::Finite(lift) || !Detail::Positive(Detail::Norm(lift)))return false;
    bool resolvedLow=false,resolvedHigh=false;Point3 rounding{};
    for(unsigned a=0U;a<3U;++a)
    {
        const double low=r.geometry.boundsMinMCS[a]+(std::min)(0.0,lift[a]);
        const double high=r.geometry.boundsMaxMCS[a]+(std::max)(0.0,lift[a]);
        if(!std::isfinite(low) || !std::isfinite(high))return false;
        double outwardLow=std::nextafter(low,-std::numeric_limits<double>::infinity());
        double outwardHigh=std::nextafter(high,std::numeric_limits<double>::infinity());
        if(contourCenter&&!NCG76SphereRetreat::AxisEnvelope(r.geometry,r.retreatMode,height,a,outwardLow,outwardHigh))return false;
        if(!std::isfinite(outwardLow) || !std::isfinite(outwardHigh))return false;
        if(!r.physicalZManual&&(r.travelMask&(1U<<a)) && (outwardLow<r.travelMin[a] || outwardHigh>r.travelMax[a]))return false;
        const double lowDelta=(r.geometry.boundsMinMCS[a]+lift[a])-r.geometry.boundsMinMCS[a];
        const double highDelta=(r.geometry.boundsMaxMCS[a]+lift[a])-r.geometry.boundsMaxMCS[a];
        if(!std::isfinite(lowDelta) || !std::isfinite(highDelta))return false;
        rounding[a]=(std::max)(std::fabs(lowDelta-lift[a]),std::fabs(highDelta-lift[a]));
        resolvedLow=resolvedLow||lowDelta!=0.0;resolvedHigh=resolvedHigh||highDelta!=0.0;
    }
    const double budget=(std::min)(r.geometry.arithmeticErrorBoundMm,height/64.0);
    return resolvedLow && resolvedHigh && Detail::Positive(budget) && Detail::Norm(rounding)<=budget;
}

// The signed ratio points OUT of the cut in native units per millimetre.
inline bool LimitPhysicalFlushLift(const Request& r,const Point8& origin,const Point8& outward,double& height) noexcept
{
    if(!r.physicalZManual)return true;
    if(!Detail::Finite(origin)||!Detail::Finite(outward)||!Detail::Positive(height))return false;
    for(unsigned a=0U;a<6U;++a)if(r.travelMask&(1U<<a)){
        if(origin[a]<r.travelMin[a]||origin[a]>r.travelMax[a])return false;
        const double ratio=outward[a];
        if(ratio==0.0)continue;
        const double bound=ratio>0.0?r.travelMax[a]:r.travelMin[a];
        const double target=origin[a]+ratio*height;
        if(std::isfinite(target)&&(ratio>0.0?target<=bound:target>=bound))continue;
        // Leave one representable coordinate inside the inclusive boundary
        // so the multiply/add used to construct the native target stays inside.
        const double inside=std::nextafter(bound,origin[a]);
        const double available=(inside-origin[a])/ratio;
        if(!Detail::Positive(available))return false;
        height=(std::min)(height,std::nextafter(available,0.0));
    }
    return Detail::Positive(height);
}

inline bool ValidateFlushConfig(const Request& r,const FlushConfig& config) noexcept
{
    const double feedCeiling=FlushFeedCeiling(r,config);
    if(!EDM385::Valid(config.axisModeLimits)||(!config.axisLimitsEnabled&&!EDM385::Empty(config.axisModeLimits)))return false;
    if(!std::isfinite(config.accelerationTimeSeconds)||config.accelerationTimeSeconds<0.0||
       !std::isfinite(config.decelerationTimeSeconds)||config.decelerationTimeSeconds<0.0)return false;
    if((config.axisRampMask&~0x3fU)!=0U||!config.axisMask||(config.axisMask&~0x3fU)!=0U||!std::isfinite(config.settleTimeSeconds)||config.settleTimeSeconds<0.0||
       config.settleTimeSeconds+static_cast<double>(r.maximumTickUs)*1.e-6>=r.settleTimeoutSeconds)return false;
    for(unsigned axis=0U;axis<6U;++axis){
        const double a=config.axisAccelerationTimeSeconds[axis],d=config.axisDecelerationTimeSeconds[axis];
        if(!std::isfinite(a)||a<0.0||!std::isfinite(d)||d<0.0||
           (!(config.axisRampMask&(1U<<axis))&&(a!=0.0||d!=0.0)))return false;
        const double v=config.axisVelocityMmS[axis],acc=config.axisAccelerationMmS2[axis],dec=config.axisDecelerationMmS2[axis];
        if(config.axisLimitsEnabled&&(config.axisMask&(1U<<axis))){if(!Detail::Positive(v)||!Detail::Positive(acc)||!Detail::Positive(dec))return false;}
        else if(v!=0.0||acc!=0.0||dec!=0.0)return false;
    }
    const double maximumHeight=MaximumFlushHeightMm(r);
    // E6=0 disables only periodic flushing. The source B route and its GAP
    // history remain valid, including a subsequent parent admitted with E6=0.
    // NC L finish verification independently requires a positive flush image.
    if(!config.enabled)return ValidateLiveFlushValues(r,config,0U)&&ValidateRequest(r);
    if(config.independentFeedsEnabled){
        const double feeds[]={config.centerRetreatFeedMmMin,config.axisRetreatFeedMmMin,
            config.centerReturnFeedMmMin,config.axisReturnFeedMmMin,config.pathRetreatFeedMmMin};
        for(double feed:feeds)if(!Detail::Positive(feed)||feed>feedCeiling)return false;
    }
    if(config.finalApproachEnabled&&(!Detail::Positive(config.finalApproachFeedMmMin)||
        config.finalApproachFeedMmMin>feedCeiling||!std::isfinite(config.finalApproachDistanceMm)||
        config.finalApproachDistanceMm<0.0))return false;
    if(config.initialSlowEnabled){
        if(!config.independentFeedsEnabled||!Detail::Positive(config.initialSlowFeedMmMin)||
           !Detail::Positive(config.initialSlowFeedMmMin/60.0)||config.initialSlowFeedMmMin>feedCeiling||
           !Detail::Positive(config.initialSlowDistanceMm)||config.initialSlowDistanceMm>900.0)return false;
    }else if(config.initialSlowFeedMmMin!=0.0||config.initialSlowDistanceMm!=0.0)return false;
    if(config.deepFlushEnabled){
        if(!config.independentFeedsEnabled||config.deepFlushCycleInterval==0U||config.deepFlushCycleInterval>20U||
           !Detail::Positive(config.deepFlushHeightMm)||config.deepFlushHeightMm>maximumHeight)return false;
    }else if(config.deepFlushCycleInterval!=0U||config.deepFlushHeightMm!=0.0)return false;
    if(!ValidateRequest(r) || !Detail::Positive(config.heightMm) || config.heightMm>maximumHeight ||
       !Detail::Positive(config.feedMmMin) || config.feedMmMin>feedCeiling ||
       r.settleTimeoutSeconds<=(std::max)(0.05,r.minimumSettleSeconds)+static_cast<double>(r.maximumTickUs)*1.e-6)return false;
    return ValidateFlushHeight(r,config.heightMm)&&
        (!config.deepFlushEnabled||ValidateFlushHeight(r,config.deepFlushHeightMm));
}

// Live E6 may disable periodic flushing while the parent keeps its B route
// for GAP history. Geometry and protection remain the admitted parent image.
// This bounded value/height check is also used by the RT-owned setter; the NC
// admission wrapper below additionally validates the complete Request.
inline bool ValidateLiveFlushValues(const Request& r,const FlushConfig& config,
    std::uint32_t finishRequiredCount) noexcept
{
    if(!ValidRecipeFlushHeightLimit(r)||finishRequiredCount>99U||(!config.enabled&&finishRequiredCount)||
       !EDM385::Valid(config.axisModeLimits)||(!config.axisLimitsEnabled&&!EDM385::Empty(config.axisModeLimits))||
       !std::isfinite(config.accelerationTimeSeconds)||config.accelerationTimeSeconds<0.0||
       !std::isfinite(config.decelerationTimeSeconds)||config.decelerationTimeSeconds<0.0||
       (config.axisRampMask&~0x3fU)!=0U||!config.axisMask||(config.axisMask&~0x3fU)!=0U||
       !std::isfinite(config.settleTimeSeconds)||config.settleTimeSeconds<0.0||
       config.settleTimeSeconds+static_cast<double>(r.maximumTickUs)*1.e-6>=r.settleTimeoutSeconds)return false;
    for(unsigned axis=0U;axis<6U;++axis){
        const double a=config.axisAccelerationTimeSeconds[axis],d=config.axisDecelerationTimeSeconds[axis];
        if(!std::isfinite(a)||a<0.0||!std::isfinite(d)||d<0.0||
           (!(config.axisRampMask&(1U<<axis))&&(a!=0.0||d!=0.0)))return false;
        const double v=config.axisVelocityMmS[axis],acc=config.axisAccelerationMmS2[axis],dec=config.axisDecelerationMmS2[axis];
        if(config.axisLimitsEnabled&&(config.axisMask&(1U<<axis))){
            if(!Detail::Positive(v)||!Detail::Positive(acc)||!Detail::Positive(dec))return false;
        }else if(v!=0.0||acc!=0.0||dec!=0.0)return false;
    }
    const double feedCeiling=FlushFeedCeiling(r,config);
    const auto feed=[&](double v) noexcept {return Detail::Positive(v)&&Detail::Positive(v/60.0)&&v<=feedCeiling;};
    const double independent[]={config.centerRetreatFeedMmMin,config.axisRetreatFeedMmMin,
        config.centerReturnFeedMmMin,config.axisReturnFeedMmMin,config.pathRetreatFeedMmMin};
    if(!config.enabled){
        if(config.heightMm!=0.0||config.feedMmMin!=0.0||config.independentFeedsEnabled||config.finalApproachEnabled||
           config.initialSlowEnabled||config.deepFlushEnabled||config.deepFlushCycleInterval||config.deepFlushHeightMm!=0.0||
           config.finalApproachFeedMmMin!=0.0||config.finalApproachDistanceMm!=0.0||
           config.initialSlowFeedMmMin!=0.0||config.initialSlowDistanceMm!=0.0)return false;
        for(double v:independent)if(v!=0.0)return false;
        return true;
    }
    const double maximum=MaximumFlushHeightMm(r);
    if(!Detail::Positive(config.heightMm)||config.heightMm>maximum||!feed(config.feedMmMin)||
       !ValidateFlushHeight(r,config.heightMm)||
       r.settleTimeoutSeconds<=(std::max)(0.05,r.minimumSettleSeconds)+static_cast<double>(r.maximumTickUs)*1.e-6)return false;
    for(double v:independent)if(config.independentFeedsEnabled?!feed(v):v!=0.0)return false;
    if(config.finalApproachEnabled){
        if(!config.independentFeedsEnabled||!feed(config.finalApproachFeedMmMin)||
           !std::isfinite(config.finalApproachDistanceMm)||config.finalApproachDistanceMm<0.0)return false;
    }else if(config.finalApproachFeedMmMin!=0.0||config.finalApproachDistanceMm!=0.0)return false;
    if(config.initialSlowEnabled){
        if(!config.independentFeedsEnabled||!feed(config.initialSlowFeedMmMin)||
           !Detail::Positive(config.initialSlowDistanceMm)||config.initialSlowDistanceMm>900.0)return false;
    }else if(config.initialSlowFeedMmMin!=0.0||config.initialSlowDistanceMm!=0.0)return false;
    if(config.deepFlushEnabled){
        if(!config.independentFeedsEnabled||!config.deepFlushCycleInterval||config.deepFlushCycleInterval>20U||
           !Detail::Positive(config.deepFlushHeightMm)||config.deepFlushHeightMm>maximum||
           !ValidateFlushHeight(r,config.deepFlushHeightMm))return false;
    }else if(config.deepFlushCycleInterval||config.deepFlushHeightMm!=0.0)return false;
    return true;
}
inline bool ValidateLiveFlushConfig(const Request& r,const FlushConfig& config,
    std::uint32_t finishRequiredCount) noexcept
{
    return ValidateRequest(r)&&ValidateLiveFlushValues(r,config,finishRequiredCount)&&
        (!config.enabled||ValidateFlushConfig(r,config));
}

inline bool SameFlushFeedEnvelope(const FlushConfig& a,const FlushConfig& b) noexcept
{
    const auto same=[](double x,double y) noexcept {return std::memcmp(&x,&y,sizeof(double))==0;};
    if(a.enabled!=b.enabled||a.independentFeedsEnabled!=b.independentFeedsEnabled||
       a.finalApproachEnabled!=b.finalApproachEnabled||a.initialSlowEnabled!=b.initialSlowEnabled||
       a.deepFlushEnabled!=b.deepFlushEnabled||a.deepFlushCycleInterval!=b.deepFlushCycleInterval||
       a.axisRampMask!=b.axisRampMask||a.axisMask!=b.axisMask||a.axisLimitsEnabled!=b.axisLimitsEnabled||
       !EDM385::Same(a.axisModeLimits,b.axisModeLimits)||!same(a.heightMm,b.heightMm)||
       !same(a.accelerationTimeSeconds,b.accelerationTimeSeconds)||
       !same(a.decelerationTimeSeconds,b.decelerationTimeSeconds)||!same(a.settleTimeSeconds,b.settleTimeSeconds)||
       !same(a.finalApproachDistanceMm,b.finalApproachDistanceMm)||
       !same(a.initialSlowDistanceMm,b.initialSlowDistanceMm)||!same(a.deepFlushHeightMm,b.deepFlushHeightMm))return false;
    for(unsigned axis=0U;axis<6U;++axis)
        if(!same(a.axisAccelerationTimeSeconds[axis],b.axisAccelerationTimeSeconds[axis])||
           !same(a.axisDecelerationTimeSeconds[axis],b.axisDecelerationTimeSeconds[axis])||
           !same(a.axisVelocityMmS[axis],b.axisVelocityMmS[axis])||
           !same(a.axisAccelerationMmS2[axis],b.axisAccelerationMmS2[axis])||
           !same(a.axisDecelerationMmS2[axis],b.axisDecelerationMmS2[axis]))return false;
    return true;
}
inline bool Cycle::UpdateFlushFeeds(const FlushConfig& config) noexcept
{
    if(!initialized_||!output_.active||output_.faulted||output_.complete||
       !SameFlushFeedEnvelope(flush_,config))return false;
    const auto validFeed=[&](double value) noexcept {
        return Detail::Positive(value)&&Detail::Positive(value/60.0)&&value<=FlushFeedCeiling(request_,config);
    };
    const auto same=[](double x,double y) noexcept {return std::memcmp(&x,&y,sizeof(double))==0;};
    // Revalidate only the changed numerical feeds. The unchanged envelope was
    // fully admitted at Begin; no geometry walk or path replan occurs here.
    if(config.enabled?!validFeed(config.feedMmMin):!same(config.feedMmMin,flush_.feedMmMin))return false;
    const double incoming[]={config.centerRetreatFeedMmMin,config.axisRetreatFeedMmMin,
        config.centerReturnFeedMmMin,config.axisReturnFeedMmMin,config.pathRetreatFeedMmMin};
    const double current[]={flush_.centerRetreatFeedMmMin,flush_.axisRetreatFeedMmMin,
        flush_.centerReturnFeedMmMin,flush_.axisReturnFeedMmMin,flush_.pathRetreatFeedMmMin};
    for(unsigned i=0U;i<5U;++i)
        if(config.independentFeedsEnabled?!validFeed(incoming[i]):!same(incoming[i],current[i]))return false;
    if(config.finalApproachEnabled?!validFeed(config.finalApproachFeedMmMin):
       !same(config.finalApproachFeedMmMin,flush_.finalApproachFeedMmMin))return false;
    if(config.initialSlowEnabled?!validFeed(config.initialSlowFeedMmMin):
       !same(config.initialSlowFeedMmMin,flush_.initialSlowFeedMmMin))return false;
    const bool unchanged=same(config.feedMmMin,flush_.feedMmMin)&&
        same(config.centerRetreatFeedMmMin,flush_.centerRetreatFeedMmMin)&&
        same(config.axisRetreatFeedMmMin,flush_.axisRetreatFeedMmMin)&&
        same(config.centerReturnFeedMmMin,flush_.centerReturnFeedMmMin)&&
        same(config.axisReturnFeedMmMin,flush_.axisReturnFeedMmMin)&&
        same(config.pathRetreatFeedMmMin,flush_.pathRetreatFeedMmMin)&&
        same(config.finalApproachFeedMmMin,flush_.finalApproachFeedMmMin)&&
        same(config.initialSlowFeedMmMin,flush_.initialSlowFeedMmMin);
    if(unchanged){pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};return true;}
    if(feedback_.flushActive||feedback_.flushCheckpointSaved){
        pendingFlushConfig_=config;pendingFlushFeeds_=true;return true;
    }
    flush_=config;pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};return true;
}

inline bool SameLiveFlushEnvelope(const FlushConfig& birth,const FlushConfig& candidate) noexcept
{
    FlushConfig normalized=candidate;
    normalized.enabled=birth.enabled;normalized.independentFeedsEnabled=birth.independentFeedsEnabled;
    normalized.finalApproachEnabled=birth.finalApproachEnabled;normalized.initialSlowEnabled=birth.initialSlowEnabled;
    normalized.deepFlushEnabled=birth.deepFlushEnabled;normalized.deepFlushCycleInterval=birth.deepFlushCycleInterval;
    normalized.heightMm=birth.heightMm;normalized.deepFlushHeightMm=birth.deepFlushHeightMm;
    normalized.finalApproachDistanceMm=birth.finalApproachDistanceMm;
    normalized.initialSlowDistanceMm=birth.initialSlowDistanceMm;
    return SameFlushFeedEnvelope(birth,normalized);
}
inline bool SameLiveFlushConfig(const FlushConfig& a,const FlushConfig& b) noexcept
{
    const auto same=[](double x,double y) noexcept {return std::memcmp(&x,&y,sizeof(double))==0;};
    return SameFlushFeedEnvelope(a,b)&&same(a.feedMmMin,b.feedMmMin)&&
        same(a.centerRetreatFeedMmMin,b.centerRetreatFeedMmMin)&&same(a.axisRetreatFeedMmMin,b.axisRetreatFeedMmMin)&&
        same(a.centerReturnFeedMmMin,b.centerReturnFeedMmMin)&&same(a.axisReturnFeedMmMin,b.axisReturnFeedMmMin)&&
        same(a.pathRetreatFeedMmMin,b.pathRetreatFeedMmMin)&&same(a.finalApproachFeedMmMin,b.finalApproachFeedMmMin)&&
        same(a.initialSlowFeedMmMin,b.initialSlowFeedMmMin);
}
inline bool Cycle::UpdateLiveFlushConfig(const FlushConfig& config) noexcept
{
    if(!initialized_||!output_.active||output_.faulted||output_.complete||
       !SameLiveFlushEnvelope(flush_,config)||!ValidateLiveFlushValues(request_,config,feedback_.finishRequiredCount))return false;
    if(SameLiveFlushConfig(flush_,config)){
        pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};return true;
    }
    if(feedback_.flushActive||feedback_.flushCheckpointSaved){
        pendingFlushConfig_=config;pendingFlushFeeds_=true;return true;
    }
    flush_=config;pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};return true;
}

inline bool Cycle::InsideTravel(const Point8& point) const noexcept
{
    if(!Detail::Finite(point))return false;
    const bool inspection=IsInspectionTravelActive();
    for(unsigned a=0U;a<8U;++a){
        if(inspection&&a<3U){
            if(point[a]<recovery_.inspectionMinimum[a]||point[a]>recovery_.inspectionMaximum[a])return false;
        }else if((request_.travelMask&(1U<<a)) && (point[a]<request_.travelMin[a] || point[a]>request_.travelMax[a]))return false;
    }
    return true;
}
inline bool Cycle::AtCommand(const Point8& actual) const noexcept
{
    if(!Detail::Finite(actual))return false;
    const auto& identity=request_.geometry.frame.translation.axisIdentity;
    for(unsigned a=0U;a<6U;++a)if(identity.exists[a])
        if(std::fabs(actual[a]-output_.commandMCS[a])>(identity.nativeUnit[a]==1U?
            request_.positionToleranceMm:request_.rotaryToleranceDeg))return false;
    return true;
}
inline void Cycle::Fail(Fault fault,bool emergency) noexcept
{
    if(fault!=Fault::ShortRetreatBoundaryTimeout)ClearShortRetreatBoundary();
    pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};pendingLiveOrbitCriteria_=false;
    if(recovery_.enabled){
        recovery_.active=false;recovery_.evaluationGeometry=nullptr;
        feedback_.holdRecoveryPhase=10U;feedback_.inspectionJogActive=false;
        feedback_.inspectionTraceValid=false;
    }
    if(feedback_.flushActive)
    {
        if(!finish_.forcedFlush)feedback_.flushAbandonedSequence=feedback_.flushRequestSequence;
        feedback_.flushActive=false;
    }
    if(feedback_.finishRequiredCount){feedback_.finishActive=false;feedback_.finishPhase=static_cast<std::uint8_t>(FinishPhase::Fault);}
    finish_.forcedFlush=finish_.returnedPending=false;
    if(request_.orbitInspectionRounds){
        orbitInspection_.active=false;orbitInspection_.percentAvailable=false;orbitInspection_.percent=0U;
        orbitInspection_.state=NCG76OrbitCompletion::State::Fault;
    }
    feedback_.flushCheckpointSaved=false;
    returnGapLatched_=returnGapAwaitingSend_=historyReturnContact_=false;returnGapHandoffTick_=0ULL;
    returnGapWork_=ReturnGapWorkState{};
    feedback_.gapHistoryActive=false;
    feedback_.previousParentHistoryReady=false;previousPrimitiveLegActive_=false;
    feedback_.timedCompletion=false;
    feedback_.fault=fault;feedback_.phase=Phase::Fault;feedback_.held=false;
    leg_.speed=0.0;leg_.accelerationNow=0.0;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);
    output_.emergencyStopRequired=emergency;output_.cancelled=fault==Fault::Cancelled;
    RefreshOutput();
}
inline void Cycle::RefreshOutput() noexcept
{
    RefreshOrbitCompletionFeedback();
    const auto phase=feedback_.phase;
    if(!BorrowedFlushGeometry()&&feedback_.flushActive&&feedback_.flushCheckpointSaved&&
       (phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn||phase==Phase::FlushHoldBrake))
    {
        const double fraction=leg_.length==0.0?1.0:leg_.position/leg_.length;
        feedback_.flushPathStationMm=leg_.position==leg_.length?flushPathLegEnd_:
            flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*fraction;
    }
    feedback_.flushSelectedFeedMmMin=feedback_.flushTargetFeedMmMin=feedback_.flushRemainingMm=0.0;
    feedback_.flushApproachActive=feedback_.flushInitialSlowActive=false;
    if(feedback_.flushActive&&feedback_.flushCheckpointSaved&&Detail::IsFlushMotionPhase(phase)){
        feedback_.flushSelectedFeedMmMin=leg_.speedLimit*60.0;
        feedback_.flushTargetFeedMmMin=feedback_.flushSelectedFeedMmMin;
        feedback_.flushRemainingMm=BorrowedFlushGeometry()?
            (previousFlush_.returning?BorrowedReturnRemaining():previousFlush_.outwardDistance+leg_.position):
            phase==Phase::FlushPathReturn||phase==Phase::FlushPathRetreat?
            feedback_.flushAnchorStationMm-feedback_.flushPathStationMm:leg_.length-leg_.position;
        if(flush_.finalApproachEnabled&&flush_.finalApproachDistanceMm>0.0&&Detail::IsFlushReturnPhase(phase)){
            feedback_.flushApproachActive=feedback_.flushRemainingMm<=flush_.finalApproachDistanceMm;
            const double slow=(std::min)(leg_.speedLimit,flush_.finalApproachFeedMmMin/60.0);
            const double distance=(std::max)(0.0,leg_.approachStart-leg_.position);
            const double cap=std::sqrt(slow*slow+2.0*leg_.deceleration*distance);
            feedback_.flushTargetFeedMmMin=60.0*(std::min)(leg_.speedLimit,cap);
        }
        // E20 is measured from the original stopped anchor along the whole
        // outbound route, including B3/B4's center/diagonal leg. A geometry
        // corner never restarts the initial low-speed distance.
        if(flush_.initialSlowEnabled&&flush_.initialSlowDistanceMm>0.0&&
           (phase==Phase::FlushLift||phase==Phase::FlushToCenter||phase==Phase::FlushPathRetreat)){
            double start=0.0;
            if(FlushOutboundStartDistance(phase,start)){
                const double distance=start+leg_.position;
                feedback_.flushInitialSlowActive=distance<flush_.initialSlowDistanceMm||
                    (distance==flush_.initialSlowDistanceMm&&leg_.position==leg_.length&&leg_.approachStart==leg_.length);
                if(feedback_.flushInitialSlowActive)feedback_.flushTargetFeedMmMin=60.0*
                    (std::min)(leg_.speedLimit,flush_.initialSlowFeedMmMin/60.0);
            }
        }
    }
    output_.active=initialized_ && phase!=Phase::Idle && phase!=Phase::Complete && phase!=Phase::Fault;
    output_.complete=phase==Phase::Complete;output_.faulted=phase==Phase::Fault;
    output_.stopped=leg_.speed==0.0;
    output_.zeroDemand=Detail::IsSettling(phase) || IsHeldPhase(phase) ||
        phase==Phase::Complete || phase==Phase::Fault || phase==Phase::Idle;
    feedback_.held=IsHeldPhase(phase);
    feedback_.phaseProgressMm=leg_.position;feedback_.phaseLengthMm=leg_.length;feedback_.speedMmS=std::fabs(leg_.speed);
    feedback_.signedSpeedMmS=leg_.speed;
    feedback_.previousParentHistoryActive=feedback_.gapHistoryActive&&previousPrimitiveLegActive_;
    feedback_.previousParentLengthMm=feedback_.previousParentHistoryReady?previousPrimitive_.travelMm:0.0;
    feedback_.previousParentProgressMm=feedback_.previousParentHistoryReady?
        (previousPrimitiveLegActive_?leg_.position:previousPrimitive_.travelMm):0.0;
    if(((!MachiningWorkPhase(phase)&&phase!=Phase::GapHistory&&phase!=Phase::ReturnGapMachining)||feedback_.flushActive)&&
       !ReturnGapControlActive())feedback_.gapApplied=false;
    if(feedback_.holdActive)feedback_.gapApplied=false;
    // History movement is an excursion around the unchanged forward cursor.
    // Piece identity and scalar progress always come from the same saved leg.
    const Leg* nominalLeg=nullptr;
    if(feedback_.gapHistoryActive)nominalLeg=&historyNominalLeg_;
    else if(returnGapWork_.active)nominalLeg=&savedLeg_;
    else if(feedback_.flushActive&&feedback_.flushCheckpointSaved)nominalLeg=&savedLeg_;
    else if(Detail::IsNominal(phase)||phase==Phase::HoldBrake||phase==Phase::FlushBrake||
        (phase==Phase::FlushSettle&&!feedback_.flushCheckpointSaved)||(phase==Phase::Settle&&!feedback_.holdActive))nominalLeg=&leg_;
    else if(feedback_.holdActive)nominalLeg=&savedLeg_;
    if(nominalLeg){feedback_.nominalProgressMm=nominalLeg->position;feedback_.nominalLengthMm=nominalLeg->length;}
    feedback_.nominalPieceIndex=nominalLeg&&request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&
        NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)&&feedback_.nominalPhase==Phase::Orbit&&
        nominalLeg->boundaryPiece<255U?static_cast<std::uint8_t>(nominalLeg->boundaryPiece):255U;
    if(recovery_.enabled)RefreshRecoveryFeedback();
    RefreshMachiningTimeFeedback();
}
inline bool Cycle::StartProfile(Leg& leg) noexcept
{
    leg.approachProfile=false;leg.approachStart=leg.approachSpeed=0.0;
    leg.basePosition=leg.position;leg.elapsed=0.0;leg.speed=0.0;leg.accelerationNow=0.0;
    const double remaining=leg.length-leg.position;
    if(!std::isfinite(remaining) || remaining<0.0)return false;
    if(remaining==0.0)
    {leg.peak=leg.accelerationTime=leg.cruiseTime=leg.decelerationTime=leg.accelerationDistance=0.0;return true;}
    const double reciprocal=1.0/leg.acceleration+1.0/leg.deceleration;
    const double triangle=std::sqrt((2.0*remaining)/reciprocal);
    leg.peak=(std::min)(leg.speedLimit,triangle);
    if(!Detail::Positive(leg.peak))return false;
    leg.accelerationTime=leg.peak/leg.acceleration;
    leg.decelerationTime=leg.peak/leg.deceleration;
    leg.accelerationDistance=0.5*leg.accelerationTime*leg.peak;
    const double decelerationDistance=0.5*leg.decelerationTime*leg.peak;
    const double cruiseDistance=(std::max)(0.0,remaining-leg.accelerationDistance-decelerationDistance);
    leg.cruiseTime=cruiseDistance/leg.peak;
    const double total=leg.accelerationTime+leg.cruiseTime+leg.decelerationTime;
    return Detail::Positive(leg.accelerationTime) && Detail::Positive(leg.decelerationTime) &&
        std::isfinite(leg.accelerationDistance) && std::isfinite(decelerationDistance) &&
        std::isfinite(leg.cruiseTime) && leg.cruiseTime>=0.0 && Detail::Positive(total) && total<=request_.maximumCycleSeconds;
}
// A staged flush profile has two analytic parts sharing one nonzero boundary
// velocity. A timer callback crossing E13/E20 evaluates the second part directly;
// no artificial zero velocity, extra phase or physical settle is inserted.
inline bool Cycle::BuildProfilePart(double length,double startSpeed,double endSpeed,double speedLimit,
    double acceleration,double deceleration,ProfilePart& part) noexcept
{
    part=ProfilePart{};part.length=length;part.initialSpeed=startSpeed;part.finalSpeed=endSpeed;
    part.acceleration=acceleration;part.deceleration=deceleration;
    if(!std::isfinite(length)||length<0.0||!std::isfinite(startSpeed)||startSpeed<0.0||
       !std::isfinite(endSpeed)||endSpeed<0.0||!Detail::Positive(speedLimit)||
       !Detail::Positive(acceleration)||!Detail::Positive(deceleration)||startSpeed>speedLimit||endSpeed>speedLimit)return false;
    if(length==0.0)return startSpeed==endSpeed;
    const double peakSquared=(2.0*length+startSpeed*(startSpeed/acceleration)+
        endSpeed*(endSpeed/deceleration))/(1.0/acceleration+1.0/deceleration);
    if(!std::isfinite(peakSquared)||peakSquared<=0.0)return false;
    part.peak=(std::min)(speedLimit,std::sqrt(peakSquared));
    // Endpoint speed was independently bounded by both adjacent lengths.
    // Remove only square-root roundoff when that bound is exactly active.
    part.peak=(std::max)(part.peak,(std::max)(startSpeed,endSpeed));
    part.accelerationTime=(part.peak-startSpeed)/acceleration;
    part.decelerationTime=(part.peak-endSpeed)/deceleration;
    part.accelerationDistance=(part.peak+startSpeed)*part.accelerationTime*0.5;
    const double decelDistance=(part.peak+endSpeed)*part.decelerationTime*0.5;
    const double rounding=64.0*(std::numeric_limits<double>::epsilon)()*(std::max)(length,
        (std::max)(part.accelerationDistance,decelDistance));
    const double cruiseDistance=length-part.accelerationDistance-decelDistance;
    if(!std::isfinite(cruiseDistance)||cruiseDistance < -rounding)return false;
    part.cruiseTime=(std::max)(0.0,cruiseDistance)/part.peak;
    part.duration=part.accelerationTime+part.cruiseTime+part.decelerationTime;
    return std::isfinite(part.accelerationDistance)&&std::isfinite(part.cruiseTime)&&Detail::Positive(part.duration)&&
        part.duration<=request_.maximumCycleSeconds;
}
inline bool Cycle::EvaluateProfilePart(const ProfilePart& part,double elapsed,double& position,double& speed,double& acceleration) const noexcept
{
    if(!std::isfinite(elapsed)||elapsed<0.0)return false;
    if(elapsed>=part.duration){position=part.length;speed=part.finalSpeed;acceleration=0.0;return true;}
    if(elapsed<part.accelerationTime){
        position=part.initialSpeed*elapsed+0.5*part.acceleration*elapsed*elapsed;
        speed=part.initialSpeed+part.acceleration*elapsed;acceleration=part.acceleration;
    }else if(elapsed<part.accelerationTime+part.cruiseTime){
        position=part.accelerationDistance+part.peak*(elapsed-part.accelerationTime);
        speed=part.peak;acceleration=0.0;
    }else{
        const double remaining=part.duration-elapsed;
        position=part.length-part.finalSpeed*remaining-0.5*part.deceleration*remaining*remaining;
        speed=part.finalSpeed+part.deceleration*remaining;acceleration=-part.deceleration;
    }
    return std::isfinite(position)&&std::isfinite(speed)&&std::isfinite(acceleration);
}
inline double Cycle::FlushFeed(Phase phase) const noexcept
{
    if(!flush_.independentFeedsEnabled)return flush_.feedMmMin;
    if((BallHubWash()||LayeredSphereWash())&&(phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn)){
        const bool arm=LayeredSphereWash()?layeredWashSurfaceLeg_:
            (std::min)(flushPathLegStart_,flushPathLegEnd_)>=ballFlushRoute_.lead;
        if(phase==Phase::FlushPathRetreat)phase=arm?Phase::FlushToCenter:Phase::FlushLift;
        else phase=arm?Phase::FlushFromCenter:Phase::FlushReturn;
    }
    double feed=flush_.feedMmMin;
    if(phase==Phase::FlushToCenter)feed=flush_.centerRetreatFeedMmMin;
    else if(phase==Phase::FlushFromCenter)feed=flush_.centerReturnFeedMmMin;
    else if(phase==Phase::FlushLift)feed=flush_.axisRetreatFeedMmMin;
    else if(phase==Phase::FlushReturn||phase==Phase::FlushPathReturn)feed=flush_.axisReturnFeedMmMin;
    else if(phase==Phase::FlushPathRetreat)feed=flush_.pathRetreatFeedMmMin;
    return (std::min)(feed,FlushFeedCeiling(request_,flush_));
}
// Physical path distance already completed before this outbound leg. All
// sources are frozen per flush; no catalog, allocation or layer walk on RT.
inline bool Cycle::FlushOutboundStartDistance(Phase phase,double& distance) const noexcept
{
    distance=0.0;
    if(phase==Phase::FlushPathRetreat&&BorrowedFlushGeometry())distance=previousFlush_.outwardDistance;
    else if(phase==Phase::FlushPathRetreat)distance=feedback_.flushAnchorStationMm-flushPathLegStart_;
    else if(phase==Phase::FlushLift&&(EffectiveFlushRouteMode()==3U||EffectiveFlushRouteMode()==4U)){
        const bool centerWash=returnGapWork_.centerStage==CenterWashStage::Lift;
        if(centerWash&&returnGapWork_.returnPhase!=Phase::FlushFromCenter)return true;
        const auto& anchor=centerWash?returnGapWork_.workAnchor:savedAnchor_;
        Point3 radial{};for(unsigned a=0U;a<3U;++a)radial[a]=flushWaypoint_[a]-anchor[a];
        distance=Detail::Norm(radial);
    }else if(phase!=Phase::FlushLift&&phase!=Phase::FlushToCenter)return false;
    return std::isfinite(distance)&&distance>=0.0;
}
inline bool Cycle::ConfigureFlushProfile(Phase phase) noexcept
{
    // A manual HOLD brake uses the existing safety budget. On an explicit
    // resume, restore this still-frozen E5 ramp before rebuilding its profile.
    // A growth stroke can use every XYZ axis, including the plunge axis.
    const Native6 xyz{{1.0,1.0,1.0,0.0,0.0,0.0}};
    const auto ramp=[&](bool accelerate,double speed) noexcept {
        const Native6* direction=leg_.growth?&xyz:nullptr;
        const double value=accelerate?FlushAcceleration(speed,leg_.circle,direction):
            FlushDeceleration(speed,leg_.circle,direction);
        if(!leg_.growth)return value;
        // Preserve the tangential budget reserved at admission after applying
        // slow-prefix/approach ramps and after resuming a stopped profile.
        return (std::min)(value,accelerate?leg_.acceleration:leg_.deceleration);
    };
    if(Detail::IsFlushMotionPhase(phase)&&(flush_.accelerationTimeSeconds>0.0||flush_.decelerationTimeSeconds>0.0||flush_.axisRampMask||flush_.axisLimitsEnabled)){
        const double a=ramp(true,leg_.speedLimit);
        const double d=ramp(false,leg_.speedLimit);
        if(leg_.acceleration!=a||leg_.deceleration!=d){
            leg_.acceleration=a;leg_.deceleration=d;
            if(IsPhysicalB2FlushArc()&&!LimitNativeLine(leg_)){Fail(Fault::FlushAxisBudget);return false;}
            if(!StartProfile(leg_)){Fail(Fault::Numeric);return false;}
        }
    }
    const bool outward=phase==Phase::FlushLift||phase==Phase::FlushToCenter||phase==Phase::FlushPathRetreat;
    const bool initial=outward&&flush_.initialSlowEnabled&&flush_.initialSlowDistanceMm>0.0;
    const bool final=Detail::IsFlushReturnPhase(phase)&&flush_.finalApproachEnabled&&flush_.finalApproachDistanceMm>0.0;
    const double remaining=leg_.length-leg_.position;
    if((!initial&&!final)||remaining==0.0)return true;
    if(!std::isfinite(remaining)||remaining<0.0){Fail(Fault::Numeric);return false;}
    double prefix=0.0,slow=0.0;
    if(initial){
        double completed=0.0;
        if(!FlushOutboundStartDistance(phase,completed)){Fail(Fault::Numeric);return false;}
        completed+=leg_.position;
        prefix=(std::min)(remaining,(std::max)(0.0,flush_.initialSlowDistanceMm-completed));
        slow=(std::min)(leg_.speedLimit,flush_.initialSlowFeedMmMin/60.0);
    }else{
        double tail=(std::min)(leg_.length,flush_.finalApproachDistanceMm);
        if(phase==Phase::FlushPathReturn&&BorrowedFlushGeometry()){
            const double after=(std::max)(0.0,previousFlush_.outwardDistance-(previousFlush_.end-previousFlush_.start));
            tail=(std::min)(leg_.length,(std::max)(0.0,flush_.finalApproachDistanceMm-after));
        }else if(phase==Phase::FlushPathReturn){
            const double zone=feedback_.flushAnchorStationMm-flush_.finalApproachDistanceMm;
            if(zone>=flushPathLegEnd_)tail=0.0;
            else if(zone<=flushPathLegStart_)tail=leg_.length;
            else tail=leg_.length*((flushPathLegEnd_-zone)/(flushPathLegEnd_-flushPathLegStart_));
        }
        prefix=(std::min)(remaining,(std::max)(0.0,leg_.length-tail-leg_.position));
        slow=(std::min)(leg_.speedLimit,flush_.finalApproachFeedMmMin/60.0);
    }
    if(!std::isfinite(prefix)||prefix<0.0||prefix>remaining||!Detail::Positive(slow))
    {Fail(Fault::Numeric);return false;}
    // The shared pair always follows geometric travel order. Outbound is a
    // low-speed prefix then normal tail; return is normal then E13 slow tail.
    // A timer crossing either boundary evaluates the second part directly.
    leg_.approachStart=leg_.position+prefix;leg_.approachSpeed=slow;
    if((initial?prefix==0.0:prefix==remaining)||slow>=leg_.speedLimit)return true;
    const double tail=remaining-prefix;
    const double prefixSpeed=initial?slow:leg_.speedLimit,tailSpeed=initial?leg_.speedLimit:slow;
    const double prefixA=ramp(true,prefixSpeed),prefixD=ramp(false,prefixSpeed);
    const double tailA=ramp(true,tailSpeed),tailD=ramp(false,tailSpeed);
    const double boundary=(std::min)(slow,(std::min)(std::sqrt(prefixA)*std::sqrt(2.0*prefix),
        std::sqrt(tailD)*std::sqrt(2.0*tail)));
    if(!BuildProfilePart(prefix,0.0,boundary,prefixSpeed,prefixA,prefixD,leg_.approachPrefix)||
       !BuildProfilePart(tail,boundary,0.0,tailSpeed,tailA,tailD,leg_.approachTail)||
       leg_.approachPrefix.duration+leg_.approachTail.duration>request_.maximumCycleSeconds)
    {Fail(Fault::Numeric);return false;}
    leg_.approachProfile=true;return true;
}
inline double Cycle::GrowthFractionAt(const Leg& leg,double position) noexcept
{
    if(position==0.0)return leg.growthFrom;
    if(position==leg.length)return leg.growthTo;
    return leg.growthFrom+(leg.growthTo-leg.growthFrom)*(position/leg.length);
}
inline double ContinuousCurveLength(const Geometry& geometry,unsigned layer) noexcept
{
    return geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral?
        NCG76P51::Length(geometry.sphericalSpiral):NCG76OrbitContour::GrowthCurveLength(geometry,layer);
}
inline double ContinuousCurveCurvatureBound(const Geometry& geometry,unsigned layer) noexcept
{
    return geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral?
        NCG76P51::CurvatureBound(geometry.sphericalSpiral):NCG76OrbitContour::GrowthCurveCurvatureBound(geometry,layer);
}
inline bool ContinuousCurveAt(const Geometry& geometry,unsigned layer,double fraction,Point8& point,
    Point3& tangent,Point3& curvature) noexcept
{
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)
        return NCG76SphereRuntimeGeometry::SphericalSpiralAt(geometry,
            fraction*NCG76P51::Length(geometry.sphericalSpiral),point,tangent,curvature);
    Point8 center{};
    return NCG76OrbitContour::GrowthCurveAt(geometry,layer,fraction,point,center,tangent,curvature);
}
inline bool Cycle::InitializeGrowth(Leg& next,const NCG76SphereCycle::Geometry& geometry,unsigned layer,
    double from,double to,const Point8& end) noexcept
{
    if(!std::isfinite(from)||!std::isfinite(to)||from<0.0||from>1.0||to<0.0||to>1.0||from==to||
       !InsideTravel(end))return false;
    next=Leg{};
    if(NCG76OrbitContour::HasGrowingPolygon(geometry)&&
       !NCG76OrbitContour::BuildPolygonGrowthCurve(geometry,layer,next.polygonGrowth))return false;
    const bool polygon=next.polygonGrowth.length>0.0;
    // Accept a saved endpoint only on this same arc, up to the frame's
    // established floating-point error. Do not bridge a discontinuity by
    // snapping the first or last outgoing command to an unrelated point.
    const auto matches=[&](double fraction,const Point8& saved) noexcept {
        Point8 canonical{};
        Point3 tangent{},curvature{},offset{};
        const bool evaluated=polygon?
            NCG76OrbitContour::EvaluatePolygonGrowthCurve(next.polygonGrowth,fraction,canonical,tangent,curvature):
            ContinuousCurveAt(geometry,layer,fraction,canonical,tangent,curvature);
        if(!evaluated||!NCG76OrbitContour::Detail::SameFixed(saved,canonical))return false;
        for(unsigned axis=0U;axis<3U;++axis)offset[axis]=saved[axis]-canonical[axis];
        return Detail::Norm(offset)<=geometry.arithmeticErrorBoundMm;
    };
    if(!matches(from,output_.commandMCS)||!matches(to,end))return false;
    next.growth=true;
    next.growthLayer=layer;
    next.growthFrom=from;
    next.growthTo=to;
    next.start=output_.commandMCS;
    next.end=end;
    next.length=std::fabs(to-from)*(polygon?next.polygonGrowth.length:ContinuousCurveLength(geometry,layer));
    return Detail::Positive(next.length);
}
inline bool Cycle::EvaluateGrowthLeg(const NCG76SphereCycle::Geometry& geometry,const Leg& leg,
    double position,Point8& point,Point3& tangent,Point3& curvature) const noexcept
{
    if(!leg.growth||!Detail::Positive(leg.length)||!std::isfinite(position)||
       position<0.0||position>leg.length)return false;
    const double fraction=GrowthFractionAt(leg,position);
    const bool evaluated=leg.polygonGrowth.length>0.0?
        NCG76OrbitContour::EvaluatePolygonGrowthCurve(leg.polygonGrowth,fraction,point,tangent,curvature):
        ContinuousCurveAt(geometry,leg.growthLayer,fraction,point,tangent,curvature);
    if(!evaluated)return false;
    if(leg.growthTo<leg.growthFrom)for(auto& value:tangent)value=-value;
    // Sub-strokes retain their previously transmitted endpoints exactly.
    if(position==0.0)point=leg.start;
    else if(position==leg.length)point=leg.end;
    return true;
}
inline bool Cycle::NativeRatio(const Leg& leg,Native6& ratio) const noexcept
{
    ratio=Native6{};if(!Detail::Positive(leg.length)||leg.circle||leg.growth)return false;
    for(unsigned axis=0U;axis<6U;++axis){
        const double delta=leg.end[axis]-leg.start[axis];ratio[axis]=delta/leg.length;
        if(!std::isfinite(ratio[axis])||(delta!=0.0&&ratio[axis]==0.0))return false;
    }
    return true;
}
inline bool Cycle::InitializeLine(const Point8& end,Leg& next) noexcept
{
    if(!InsideTravel(end)){Fail(Fault::TravelLimit);return false;}
    next=Leg{};next.start=output_.commandMCS;next.end=end;
    if(!EDM384Axes::LinearDistance(request_.geometry.frame.translation.axisIdentity,next.start,next.end,next.length))
    {Fail(Fault::Numeric);return false;}
    if(next.length==0.0){
        for(unsigned axis=0U;axis<8U;++axis)if(next.start[axis]!=next.end[axis]){Fail(Fault::Numeric);return false;}
    }else{
        Native6 ratio{};if(!NativeRatio(next,ratio)){Fail(Fault::Numeric);return false;}
        for(unsigned a=0U;a<3U;++a)next.direction[a]=ratio[a];
    }
    return true;
}
inline bool Cycle::LimitNativeLine(Leg& next,const NCG76SphereRuntimeGeometry::Geometry* limitGeometry) const noexcept
{
    if(next.length==0.0)return true;
    if(next.growth){
        const auto& geometry=limitGeometry?*limitGeometry:ActiveLegGeometry();
        const bool polygon=next.polygonGrowth.length>0.0;
        const double curvature=polygon?next.polygonGrowth.curvatureBound:
            ContinuousCurveCurvatureBound(geometry,next.growthLayer);
        if(!std::isfinite(curvature)||curvature<0.0||(!polygon&&curvature==0.0))return false;
        double budget=(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        if(flush_.axisLimitsEnabled){
            const EDM384Axes::Budget installed{flush_.axisVelocityMmS,flush_.axisAccelerationMmS2,
                flush_.axisDecelerationMmS2,flush_.axisMask};
            EDM384Axes::Budget axes{};
            if(!EDM385::ResolveBudget(installed,flush_.axisModeLimits,next.flushAxisLimits,axes)||
               (axes.mask&7U)!=7U)return false;
            for(unsigned axis=0U;axis<3U;++axis){
                budget=(std::min)(budget,(std::min)(axes.acceleration[axis],axes.deceleration[axis]));
                next.speedLimit=(std::min)(next.speedLimit,axes.velocity[axis]);
            }
        }
        // Unit arc tangent and curvature bound apply in every native direction.
        // Reserve half for tangential ramps and half for the v² curvature term.
        const double tangentBudget=0.5*budget;
        if(curvature>0.0)next.speedLimit=(std::min)(next.speedLimit,std::sqrt(tangentBudget)/std::sqrt(curvature));
        next.acceleration=(std::min)(next.acceleration,tangentBudget);
        next.deceleration=(std::min)(next.deceleration,tangentBudget);
        return Detail::Positive(next.speedLimit)&&Detail::Positive(next.acceleration)&&Detail::Positive(next.deceleration);
    }
    if(!flush_.axisLimitsEnabled)return true;
    const EDM384Axes::Budget installed{flush_.axisVelocityMmS,flush_.axisAccelerationMmS2,flush_.axisDecelerationMmS2,flush_.axisMask};
    EDM384Axes::Budget axes{};
    if(!EDM385::ResolveBudget(installed,flush_.axisModeLimits,next.flushAxisLimits,axes))return false;
    if(next.circle){
        const auto& geometry=limitGeometry?*limitGeometry:ActiveLegGeometry();
        if(Detail::IsHelix(geometry)){
            for(unsigned axis=0U;axis<3U;++axis){
                const double tangent=geometry.maxCircleTangentAbs[axis];
                const double curvature=geometry.maxCircleCurvatureAbs[axis];
                if(!std::isfinite(tangent)||tangent<0.0||!std::isfinite(curvature)||curvature<0.0)return false;
                if(tangent==0.0&&curvature==0.0)continue;
                if(!(axes.mask&(1U<<axis)))return false;
                double ramp=(std::min)(axes.acceleration[axis],axes.deceleration[axis]);
                if(curvature>0.0){
                    // Reserve equal native-axis budgets for the ramp and v^2 curvature.
                    ramp*=0.5;
                    next.speedLimit=(std::min)(next.speedLimit,std::sqrt(ramp)/std::sqrt(curvature));
                }
                if(tangent>0.0){
                    next.speedLimit=(std::min)(next.speedLimit,EDM384Axes::Quotient(axes.velocity[axis],tangent));
                    const double tangentialRamp=EDM384Axes::Quotient(ramp,tangent);
                    next.acceleration=(std::min)(next.acceleration,tangentialRamp);
                    next.deceleration=(std::min)(next.deceleration,tangentialRamp);
                }
            }
            return Detail::Positive(next.speedLimit)&&Detail::Positive(next.acceleration)&&Detail::Positive(next.deceleration);
        }
        // Keep the legacy curve exactly when no mode ceiling is requested.
        // With explicit caps reserve half of each axis's symmetric budget for
        // tangent acceleration and half for its normal v^2/r component.
        bool explicitMovingCeiling=false;
        for(unsigned a=0U;a<3U;++a){
            const double requestedAcceleration=next.flushAxisLimits?flush_.axisModeLimits.flushAcceleration[a]:flush_.axisModeLimits.machiningAcceleration[a];
            const double requestedDeceleration=next.flushAxisLimits?flush_.axisModeLimits.flushDeceleration[a]:flush_.axisModeLimits.machiningDeceleration[a];
            if((geometry.u[a]!=0.0||geometry.v[a]!=0.0)&&(requestedAcceleration>0.0||requestedDeceleration>0.0))explicitMovingCeiling=true;
        }
        if(!explicitMovingCeiling)return true;
        const double angle=std::fabs(next.circleEndAngle-next.circleStartAngle);
        const double radius=next.length/angle;
        if(!Detail::Positive(angle)||!Detail::Positive(radius))return false;
        for(unsigned a=0U;a<3U;++a){
            const double tangent=std::hypot(geometry.u[a],geometry.v[a]);
            if(!std::isfinite(tangent))return false;
            if(tangent==0.0)continue;
            if(!(axes.mask&(1U<<a)))return false;
            const double budget=0.5*(std::min)(axes.acceleration[a],axes.deceleration[a]);
            const double ramp=EDM384Axes::Quotient(budget,tangent);
            const double normalSpeed=std::sqrt(radius)*std::sqrt(ramp);
            if(!Detail::Positive(ramp)||!Detail::Positive(normalSpeed))return false;
            next.speedLimit=(std::min)(next.speedLimit,(std::min)(normalSpeed,EDM384Axes::Quotient(axes.velocity[a],tangent)));
            next.acceleration=(std::min)(next.acceleration,ramp);
            next.deceleration=(std::min)(next.deceleration,ramp);
        }
    }else{
        Native6 ratio{};if(!NativeRatio(next,ratio))return false;
        EDM384Axes::Limits limits{};if(!EDM384Axes::LimitsForRatio(axes,ratio,limits))return false;
        next.speedLimit=(std::min)(next.speedLimit,limits.velocity);
        if(gap_.enabled){
            // A straight EDM leg has no normal v^2/r component. Its own
            // acceleration and deceleration budgets apply in full; signed
            // GAP reversals still use the smaller pair in AdvanceGap.
            next.acceleration=(std::min)(next.acceleration,limits.acceleration);
            next.deceleration=(std::min)(next.deceleration,limits.deceleration);
        }else{
            // Preserve the historical AIR/non-GAP trajectory policy.
            const double ramp=0.5*(std::min)(limits.acceleration,limits.deceleration);
            next.acceleration=(std::min)(next.acceleration,ramp);next.deceleration=(std::min)(next.deceleration,ramp);
        }
    }
    return Detail::Positive(next.speedLimit)&&Detail::Positive(next.acceleration)&&Detail::Positive(next.deceleration);
}
inline bool Cycle::StartLine(const Point8& end,Phase phase,double feed,double acceleration,double deceleration) noexcept
{
    Leg next{};if(!InitializeLine(end,next))return false;
    next.flushAxisLimits=Detail::IsFlushMotionPhase(phase);
    if(IsPhysicalOrbit(request_)&&(Detail::IsFallbackHoldTransit(phase)||phase==Phase::TimedReturnCenter))
        feed=NominalLegFeed(request_,feed);
    next.speedLimit=(std::min)(feed/60.0,request_.velocityCapMmS);
    next.acceleration=acceleration>0.0?(std::min)(acceleration,request_.accelerationMmS2):request_.accelerationMmS2;
    next.deceleration=deceleration>0.0?(std::min)(deceleration,request_.decelerationMmS2):request_.decelerationMmS2;
    if(Detail::IsFlushMotionPhase(phase)&&next.length>0.0&&flush_.axisLimitsEnabled){
        Native6 ratio{};if(!NativeRatio(next,ratio)){Fail(Fault::Numeric);return false;}
        next.acceleration=FlushAcceleration(next.speedLimit,false,&ratio);
        next.deceleration=FlushDeceleration(next.speedLimit,false,&ratio);
    }
    if(!LimitNativeLine(next)||!Detail::Positive(next.speedLimit)||!StartProfile(next)){Fail(Fault::Numeric);return false;}
    leg_=next;feedback_.phase=phase;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);
    RefreshOutput();return true;
}
inline bool Cycle::StartBoundaryPiece(Phase phase,unsigned pieceIndex) noexcept
{
    const auto& geometry=request_.geometry;
    const bool contour=geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour;
    if(!NCG76SphereRuntimeGeometry::QuadrantRestricted(geometry)||
       (contour?phase!=Phase::ContourFinish:geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere||phase!=Phase::Orbit))
    {Fail(Fault::Numeric);return false;}
    const unsigned layerIndex=contour?0U:feedback_.layerIndex;
    NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
    if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(geometry,layerIndex,pieceIndex,piece)||
       output_.commandMCS!=piece.start||!Detail::Positive(piece.length))
    {Fail(Fault::Numeric);return false;}
    feedback_.nominalPhase=phase;
    const double feed=NominalLegFeed(request_,request_.feedMmMin);
    if(!piece.circle){
        if(!StartLine(piece.end,phase,feed))return false;
        leg_.center=piece.center;leg_.boundaryPiece=pieceIndex;
    }else{
        Leg next{};next.circle=true;next.circleLayer=layerIndex;next.boundaryPiece=pieceIndex;
        next.start=piece.start;next.end=piece.end;next.center=piece.center;next.length=piece.length;
        next.circleStartAngle=piece.circleStartAngle;next.circleEndAngle=piece.circleEndAngle;
        NCG76SphereRuntimeGeometry::Layer layer{};
        if(!NCG76SphereRuntimeGeometry::LayerAt(geometry,layerIndex,layer)){Fail(Fault::Numeric);return false;}
        const double budget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        next.acceleration=next.deceleration=budget;
        const double radialSpeed=std::sqrt(budget)*std::sqrt(layer.radiusMm);
        next.speedLimit=(std::min)((std::min)(feed/60.0,request_.velocityCapMmS),radialSpeed);
        if(!Detail::Positive(radialSpeed)||!Detail::Positive(next.speedLimit)||!LimitNativeLine(next)||!StartProfile(next))
        {Fail(Fault::Numeric);return false;}
        leg_=next;feedback_.phase=phase;
        output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();
    }
    if(!contour&&orbitInspection_.active&&pieceIndex==0U){
        const double length=NCG76SphereRuntimeGeometry::QuadrantPathLength(geometry,layerIndex);
        if(!orbitInspection_.BeginCoverage(length)){Fail(Fault::Numeric);return false;}
        orbitInspection_.circleOpen=true;orbitInspection_.lastStationValid=false;
    }
    return true;
}
inline bool Cycle::StartSphericalStroke(Phase phase,double from,double to,double feed,unsigned layer) noexcept
{
    const auto& geometry=request_.geometry;
    Point8 endpoint{};Point3 tangent{},curvature{};Leg next{};
    if(!ContinuousCurveAt(geometry,layer,to,endpoint,tangent,curvature)||
       !InitializeGrowth(next,geometry,layer,from,to,endpoint)){Fail(Fault::Numeric);return false;}
    next.speedLimit=(std::min)(feed/60.0,request_.velocityCapMmS);
    next.acceleration=request_.accelerationMmS2;next.deceleration=request_.decelerationMmS2;
    if(!LimitNativeLine(next)||!StartProfile(next)){Fail(Fault::Numeric);return false;}
    leg_=next;feedback_.phase=phase;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
}
inline bool Cycle::StartNominal(Phase phase) noexcept
{
    const double nominalFeed=NominalLegFeed(request_,request_.feedMmMin);
    const double returnFeed=NominalLegFeed(request_,request_.returnFeedMmMin);
    const bool contour=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour;
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        feedback_.nominalPhase=phase;
        const auto& geometry=request_.geometry;
        if(phase==Phase::InitialDepth)return StartLine(geometry.endMCS,phase,nominalFeed);
        if(phase!=Phase::Orbit&&phase!=Phase::ReturnCenter){Fail(Fault::InvalidRequest);return false;}
        const bool forward=phase==Phase::Orbit;
        return StartSphericalStroke(phase,forward?0.0:1.0,forward?1.0:0.0,
            forward||request_.ballTopDown?nominalFeed:returnFeed);
    }
    if(contour&&(phase==Phase::InitialDepth||phase==Phase::ContourNominal)){
        Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
        if(feedback_.layerIndex>=NCG76OrbitContour::NominalLegCountFor(request_.geometry)||
           !NCG76OrbitContour::NominalLegAt(request_.geometry,feedback_.layerIndex,
               begin,end,center,length,prefix)||output_.commandMCS!=begin)
        {Fail(Fault::Numeric);return false;}
        feedback_.nominalPhase=Phase::ContourNominal;
        const bool cutting=radialWork_.mode?radialWork_.Cutting(Phase::ContourNominal,feedback_.layerIndex):
            feedback_.layerIndex<Detail::NominalWorkEndIndex(request_.geometry);
        if(NCG76OrbitContour::IsGrowthCurveLeg(request_.geometry,feedback_.layerIndex)){
            Leg next{};
            if(!InitializeGrowth(next,request_.geometry,feedback_.layerIndex,0.0,1.0,end)){
                Fail(Fault::Numeric);return false;
            }
            next.center=center;
            next.speedLimit=(std::min)((cutting?nominalFeed:returnFeed)/60.0,request_.velocityCapMmS);
            next.acceleration=request_.accelerationMmS2;
            next.deceleration=request_.decelerationMmS2;
            if(!LimitNativeLine(next)||!StartProfile(next)){Fail(Fault::Numeric);return false;}
            leg_=next;
            feedback_.phase=Phase::ContourNominal;
            output_.velocityNative.fill(0.0);
            output_.accelerationNative.fill(0.0);
            RefreshOutput();
            return true;
        }
        if(!StartLine(end,Phase::ContourNominal,cutting?nominalFeed:returnFeed))return false;
        leg_.center=center;return true;
    }
    if(request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere&&!contour){
        if(phase!=Phase::InitialDepth||feedback_.layerIndex!=0U){Fail(Fault::Numeric);return false;}
        feedback_.nominalPhase=phase;
        if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line)
            return StartLine(request_.geometry.endMCS,phase,nominalFeed);
        if(request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Arc){Fail(Fault::Numeric);return false;}
        Leg next{};next.circle=true;next.start=request_.geometry.startMCS;next.end=request_.geometry.endMCS;
        next.center=request_.geometry.startMCS;
        for(unsigned a=0U;a<3U;++a)next.center[a]=request_.geometry.arcCenterMCS[a];
        next.circleEndAngle=request_.geometry.arcSweepRad;next.length=request_.geometry.travelMm;
        const double normalBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        next.acceleration=next.deceleration=normalBudget;
        const double radialSpeed=Detail::ArcCurvatureSpeed(request_.geometry,request_.geometry.radiusMm,normalBudget);
        next.speedLimit=(std::min)((std::min)(nominalFeed/60.0,request_.velocityCapMmS),radialSpeed);
        if(!Detail::Positive(next.length)||!Detail::Positive(next.speedLimit)||!Detail::Positive(radialSpeed)||!LimitNativeLine(next)||!StartProfile(next))
        {Fail(Fault::Numeric);return false;}
        leg_=next;feedback_.phase=phase;
        output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
    }
    if(contour&&NCG76OrbitContour::IsStraightSideContour(request_.geometry)){
        // Each straight finish side is independently stopped and qualified.
        // P16 uses its admitted Q count; no polygon is routed through CircleAt.
        const unsigned finishLegCount=NCG76OrbitContour::FinishLegCount(request_.geometry);
        const bool restricted=NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry);
        if((!(machiningTime_.additionalStarted&&machiningTime_.additionalSweeping)&&!orbitInspection_.active)||
           (radialWork_.mode?finishLegCount!=2U*radialWork_.directions:
            restricted?(finishLegCount<1U||finishLegCount>56U):(finishLegCount<3U||finishLegCount>12U)))
        {Fail(Fault::Numeric);return false;}
        Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
        if(phase==Phase::ContourFinish){
            if(restricted&&!radialWork_.mode)return StartBoundaryPiece(phase,feedback_.layerIndex);
            if(feedback_.layerIndex>=finishLegCount||!NCG76OrbitContour::FinishLegAt(request_.geometry,
                feedback_.layerIndex,begin,end,center,length,prefix)||output_.commandMCS!=begin)
            {Fail(Fault::Numeric);return false;}
        }else{
            if(feedback_.layerIndex!=0U||(phase!=Phase::CircleEntry&&phase!=Phase::ReturnCenter)||
               !NCG76OrbitContour::FinishVertexAt(request_.geometry,
                   phase==Phase::ReturnCenter?finishLegCount:0U,end))
            {Fail(Fault::Numeric);return false;}
            center=request_.geometry.endMCS;
            begin=phase==Phase::CircleEntry?center:end;
            if(phase==Phase::ReturnCenter)end=center;
            if(output_.commandMCS!=begin){Fail(Fault::Numeric);return false;}
        }
        feedback_.nominalPhase=phase;
        const bool cutting=radialWork_.mode?radialWork_.Cutting(phase,feedback_.layerIndex):phase!=Phase::ReturnCenter;
        const double feed=cutting?nominalFeed:returnFeed;
        if(phase==Phase::ContourFinish&&NCG76OrbitContour::IsBallMeridian(request_.geometry)){
            if(!StartSphericalStroke(phase,0.0,1.0,feed,feedback_.layerIndex+1U))return false;
        }else if(!StartLine(end,phase,feed))return false;
        leg_.center=center;
        if(radialWork_.mode&&phase==Phase::ContourFinish&&orbitInspection_.active&&cutting){
            unsigned spoke=0U;bool outward=false;
            if(!NCG76OrbitContour::RadialFinishStroke(request_.geometry,feedback_.layerIndex,spoke,outward)||
               outward==radialWork_.topDown||spoke>=12U||orbitInspection_.circleOpen||
               (orbitInspection_.diagnostic.radialVisited&(1U<<spoke))||
               !orbitInspection_.BeginCoverage(leg_.length)){Fail(Fault::Numeric);return false;}
            orbitInspection_.radialSpoke=spoke;
            orbitInspection_.circleOpen=true;
            orbitInspection_.lastStation=0.0;
            orbitInspection_.lastStationValid=true;
        }
        return true;
    }
    if(contour&&((!(machiningTime_.additionalStarted&&machiningTime_.additionalSweeping)&&!orbitInspection_.active)||
        feedback_.layerIndex!=0U||(phase!=Phase::CircleEntry&&phase!=Phase::Orbit&&phase!=Phase::ReturnCenter)))
    {Fail(Fault::Numeric);return false;}
    NCG76SphereRuntimeGeometry::Layer layer{};
    if(!NCG76SphereRuntimeGeometry::LayerAt(request_.geometry,feedback_.layerIndex,layer))
    {Fail(Fault::Numeric);return false;}
    feedback_.nominalPhase=phase;
    if(phase==Phase::InitialDepth)return StartLine(request_.geometry.endMCS,phase,nominalFeed);
    if(phase==Phase::InitialRetreat)return StartLine(layer.center,phase,nominalFeed);
    if(phase==Phase::CircleEntry)
    {
        Point8 point{};Point3 tangent{},curvature{};
        if(!NCG76SphereRuntimeGeometry::CircleAt(request_.geometry,feedback_.layerIndex,0.0,point,tangent,curvature))
        {Fail(Fault::Numeric);return false;}
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)){
            NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
            if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(request_.geometry,feedback_.layerIndex,0U,piece))
            {Fail(Fault::Numeric);return false;}
            point=piece.start;
        }
        if(!StartLine(point,phase,nominalFeed))return false;
        leg_.center=layer.center;return true;
    }
    if(phase==Phase::Orbit)
    {
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry))return StartBoundaryPiece(phase,0U);
        Leg next{};next.circle=true;next.circleLayer=feedback_.layerIndex;next.start=next.end=output_.commandMCS;next.center=layer.center;
        next.length=layer.arcLengthMm;
        // Around a circle an individual axis may decelerate while the scalar
        // path speed accelerates. Use the smaller physical cap in both scalar
        // directions; reserve half for tangent and half for normal v^2/r.
        const double normalBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        next.acceleration=next.deceleration=normalBudget;
        const double radialSpeed=std::sqrt(normalBudget)*std::sqrt(layer.radiusMm);
        next.speedLimit=(std::min)((std::min)(nominalFeed/60.0,request_.velocityCapMmS),radialSpeed);
        if(!Detail::Positive(next.length) || !Detail::Positive(radialSpeed) || !Detail::Positive(next.speedLimit) ||
           !LimitNativeLine(next)||!StartProfile(next)) {Fail(Fault::Numeric);return false;}
        leg_=next;feedback_.phase=phase;
        if(orbitInspection_.active){
            if(!orbitInspection_.BeginCoverage(leg_.length)){Fail(Fault::Numeric);return false;}
            orbitInspection_.circleOpen=true;orbitInspection_.lastStationValid=false;
        }
        output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
    }
    if(phase==Phase::ReturnCenter)
    {
        if(!StartLine(layer.center,phase,contour?returnFeed:nominalFeed))return false;
        leg_.center=layer.center;return true;
    }
    if(phase==Phase::AdvanceCenter)
    {
        NCG76SphereRuntimeGeometry::Layer next{};
        if(!NCG76SphereRuntimeGeometry::LayerAt(request_.geometry,feedback_.layerIndex+1U,next))
        {Fail(Fault::Numeric);return false;}
        return StartLine(next.center,phase,nominalFeed);
    }
    Fail(Fault::Numeric);return false;
}
inline bool Cycle::EvaluateLeg() noexcept
{
    Point3 tangent{},curvature{};Native6 ratio{};
    if(leg_.growth){
        if(!EvaluateGrowthLeg(ActiveLegGeometry(),leg_,leg_.position,output_.commandMCS,tangent,curvature))return false;
        for(unsigned axis=0U;axis<3U;++axis)ratio[axis]=tangent[axis];
    }else if(leg_.circle){
        const double fraction=leg_.position/leg_.length;
        const double angle=leg_.position==0.0?leg_.circleStartAngle:leg_.position==leg_.length?leg_.circleEndAngle:
            (std::max)((std::min)(leg_.circleStartAngle,leg_.circleEndAngle),
                (std::min)((std::max)(leg_.circleStartAngle,leg_.circleEndAngle),
                    leg_.circleStartAngle+fraction*(leg_.circleEndAngle-leg_.circleStartAngle)));
        const auto& geometry=ActiveLegGeometry();
        if(!NCG76SphereRuntimeGeometry::CircleAt(geometry,leg_.circleLayer,angle,output_.commandMCS,tangent,curvature))return false;
        if(leg_.position==leg_.length)output_.commandMCS=leg_.end;
        else if(leg_.position==0.0)output_.commandMCS=leg_.start;
        if(leg_.circleEndAngle<leg_.circleStartAngle)for(double& x:tangent)x=-x;
        for(unsigned axis=0U;axis<3U;++axis)ratio[axis]=tangent[axis];
    }else{
        if(leg_.length>0.0&&!NativeRatio(leg_,ratio))return false;
        if(leg_.position==leg_.length)output_.commandMCS=leg_.end;
        else if(leg_.position==0.0)output_.commandMCS=leg_.start;
        else{
            output_.commandMCS=leg_.start;
            for(unsigned axis=0U;axis<6U;++axis)if(ratio[axis]!=0.0)
                output_.commandMCS[axis]=leg_.start[axis]+leg_.position*ratio[axis];
        }
    }
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);
    for(unsigned axis=0U;axis<6U;++axis){
        output_.velocityNative[axis]=ratio[axis]*leg_.speed;
        output_.accelerationNative[axis]=ratio[axis]*leg_.accelerationNow+
            (axis<3U?curvature[axis]*leg_.speed*leg_.speed:0.0);
    }
    return InsideTravel(output_.commandMCS)&&Detail::Finite(output_.velocityNative)&&Detail::Finite(output_.accelerationNative);
}
inline bool Cycle::AdvanceLeg(double dt,bool brake,bool& finished) noexcept
{
    finished=false;
    const double previous=leg_.position;
    if(brake)
    {
        leg_.stopElapsed+=dt;
        if(leg_.stopElapsed>=leg_.stopTime)
        {leg_.position=leg_.stopPosition;leg_.speed=0.0;leg_.accelerationNow=0.0;finished=true;}
        else
        {
            const double remaining=leg_.stopTime-leg_.stopElapsed;
            leg_.position=leg_.stopPosition-leg_.stopDirection*0.5*leg_.deceleration*remaining*remaining;
            leg_.speed=leg_.stopDirection*leg_.deceleration*remaining;leg_.accelerationNow=-leg_.stopDirection*leg_.deceleration;
        }
    }
    else if(leg_.approachProfile)
    {
        leg_.elapsed+=dt;
        const double total=leg_.approachPrefix.duration+leg_.approachTail.duration;
        if(leg_.elapsed>=total)
        {leg_.position=leg_.length;leg_.speed=0.0;leg_.accelerationNow=0.0;finished=true;}
        else if(leg_.elapsed<leg_.approachPrefix.duration)
        {
            if(!EvaluateProfilePart(leg_.approachPrefix,leg_.elapsed,
                leg_.position,leg_.speed,leg_.accelerationNow))return false;
            leg_.position+=leg_.basePosition;
        }
        else
        {
            if(!EvaluateProfilePart(leg_.approachTail,leg_.elapsed-leg_.approachPrefix.duration,
                leg_.position,leg_.speed,leg_.accelerationNow))return false;
            leg_.position+=leg_.approachStart;
        }
    }
    else
    {
        leg_.elapsed+=dt;
        const double total=leg_.accelerationTime+leg_.cruiseTime+leg_.decelerationTime;
        if(leg_.elapsed>=total)
        {leg_.position=leg_.length;leg_.speed=0.0;leg_.accelerationNow=0.0;finished=true;}
        else if(leg_.elapsed<leg_.accelerationTime)
        {
            leg_.position=leg_.basePosition+0.5*leg_.acceleration*leg_.elapsed*leg_.elapsed;
            leg_.speed=leg_.acceleration*leg_.elapsed;leg_.accelerationNow=leg_.acceleration;
        }
        else if(leg_.elapsed<leg_.accelerationTime+leg_.cruiseTime)
        {
            leg_.position=leg_.basePosition+leg_.accelerationDistance+leg_.peak*(leg_.elapsed-leg_.accelerationTime);
            leg_.speed=leg_.peak;leg_.accelerationNow=0.0;
        }
        else
        {
            const double remaining=total-leg_.elapsed;
            leg_.position=leg_.length-0.5*leg_.deceleration*remaining*remaining;
            leg_.speed=leg_.deceleration*remaining;leg_.accelerationNow=-leg_.deceleration;
        }
    }
    const double tolerance=(std::max)(8.0*LegCoordinateError(),
        64.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,leg_.length));
    const bool reverse=brake&&leg_.stopDirection<0.0;
    if(!std::isfinite(leg_.position) || !std::isfinite(leg_.speed) || (!reverse&&leg_.speed<0.0) ||
       leg_.position<0.0-tolerance || leg_.position>leg_.length+tolerance ||
       (reverse?leg_.position>previous+tolerance:leg_.position<previous-tolerance))return false;
    leg_.position=reverse?(std::max)(0.0,(std::min)(previous,leg_.position)):
        (std::min)(leg_.length,(std::max)(previous,leg_.position));
    return EvaluateLeg();
}
inline bool Cycle::AdvanceGap(double dt,double signedTarget,bool& finished,bool flushReturn,bool gapControlled,
    double accelerationLimit,double decelerationLimit) noexcept
{
    finished=false;feedback_.gapApplied=gapControlled;
    if(!Detail::Positive(dt)||!std::isfinite(signedTarget)||!std::isfinite(leg_.speed)||
       !std::isfinite(leg_.position)||leg_.position<0.0||leg_.position>leg_.length)return false;
    const double acceleration=accelerationLimit>0.0?accelerationLimit:(std::min)(leg_.acceleration,leg_.deceleration);
    // A captured return may already be following an asymmetric pump ramp.
    // Keep its admitted D for braking, while never increasing speed faster
    // than its A. Ordinary nominal GAP retains its original symmetric budget.
    const double deceleration=decelerationLimit>0.0?decelerationLimit:
        flushReturn?leg_.deceleration:acceleration;
    const double target=(std::max)(-leg_.speedLimit,(std::min)(leg_.speedLimit,signedTarget/60.0));
    const double old=leg_.speed,speed=std::fabs(old);
    // Reversal is always two distinct passes: brake to zero, then accelerate
    // in the new direction. HOLD/flush may interrupt either side of that zero.
    const bool reversing=old!=0.0&&target*old<0.0;
    const double goal=reversing?0.0:std::fabs(target);
    const double direction=old<0.0?-1.0:old>0.0?1.0:target<0.0?-1.0:1.0;
    const double remaining=direction>0.0?leg_.length-leg_.position:leg_.position;
    const double tolerance=(std::max)(8.0*LegCoordinateError(),
        64.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,leg_.length));
    const double stopDistance=0.5*speed*(speed/deceleration),step=deceleration*dt,upStep=acceleration*dt;
    if(!Detail::Positive(acceleration)||!Detail::Positive(deceleration)||!std::isfinite(stopDistance)||!std::isfinite(step)||!std::isfinite(upStep)||
       stopDistance>remaining+tolerance)return false;
    if(speed==0.0&&(goal==0.0||remaining==0.0))
    {
        leg_.accelerationNow=0.0;
        if(remaining==0.0&&direction>0.0&&target>0.0)finished=true;
        return EvaluateLeg();
    }
    const double speedRounding=64.0*std::numeric_limits<double>::epsilon()*(std::max)(speed,step);
    // Once the endpoint stop envelope is tight, stay on the exact maximum
    // deceleration solution. Re-solving its quadratic at tiny remaining
    // distances magnifies harmless coordinate rounding into a speed error.
    if(remaining-stopDistance<=tolerance&&speed>step+speedRounding)
    {
        const double next=speed-step;
        leg_.position+=direction*0.5*(speed+next)*dt;
        leg_.speed=direction*next;leg_.accelerationNow=-direction*deceleration;
        if(leg_.position<0.0-tolerance||leg_.position>leg_.length+tolerance)return false;
        leg_.position=(std::max)(0.0,(std::min)(leg_.length,leg_.position));
        return EvaluateLeg();
    }
    // If braking ends within this callback, integrate only its real duration
    // and hold for the rest. A full-tick trapezoid would overshoot a nearby
    // endpoint even though the continuous stop is physically feasible.
    if(speed<=step+speedRounding&&(remaining<0.5*speed*dt||remaining-stopDistance<=tolerance))
    {
        leg_.position+=direction*stopDistance;leg_.speed=0.0;leg_.accelerationNow=0.0;
        if(remaining-stopDistance<=tolerance)
        {leg_.position=direction>0.0?leg_.length:0.0;finished=direction>0.0&&target>0.0;}
        return EvaluateLeg();
    }
    // The prospective velocity must still be able to stop AFTER this entire
    // trapezoidal step: dt*(v0+v1)/2 + v1^2/(2*a) <= remaining.
    // The stable positive root avoids subtracting almost equal quantities.
    const double c=2.0*deceleration*remaining-step*speed;
    if(!std::isfinite(c)||c<0.0)return false;
    const double divisor=std::sqrt(step*step+4.0*c)+step;
    const double endpointCap=divisor>0.0?2.0*c/divisor:0.0;
    const double lower=(std::max)(0.0,speed-step),upper=speed+upStep;
    // Near a boundary, a distance-rounding residual is magnified by division
    // through a tiny speed. Compare the unavoidable next-step STOP DISTANCE,
    // in the admitted geometry's metric error budget, rather than adding an
    // arbitrary speed tolerance or allowing stronger acceleration.
    const double unavoidable=0.5*(speed+lower)*dt+0.5*lower*(lower/deceleration);
    if(!std::isfinite(endpointCap)||!std::isfinite(unavoidable)||unavoidable>remaining+tolerance)return false;
    const double next=(std::max)(lower,(std::min)(goal,(std::min)(upper,endpointCap)));
    leg_.position+=direction*0.5*(speed+next)*dt;
    leg_.speed=direction*next;leg_.accelerationNow=direction*(next-speed)/dt;
    if(leg_.position<0.0-tolerance||leg_.position>leg_.length+tolerance)return false;
    leg_.position=(std::max)(0.0,(std::min)(leg_.length,leg_.position));
    return EvaluateLeg();
}
inline bool Cycle::IsPhysicalB2FlushArc() const noexcept
{
    // Some G76 B3/B4 modes reuse the retained-path walker.
    if(!request_.physicalZManual||request_.retreatMode!=2U||!leg_.circle||feedback_.holdActive||EffectiveFlushRouteMode()!=2U)
        return false;
    const auto phase=feedback_.phase;
    return (feedback_.flushActive&&(phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn))||
        (phase==Phase::ReturnGapMachining&&returnGapWork_.returnPhase==Phase::FlushPathReturn);
}
inline bool Cycle::AdvanceB2FlushArc(const Input& input,double dt,double signedTarget,bool& finished,bool gapControlled) noexcept
{
    const double trackingWindow=(std::min)(request_.positionToleranceMm,
        NCHoldRecovery::EffectiveTrackingWindowMm(recovery_.config,request_.positionToleranceMm));
    Point3 following{};
    for(unsigned axis=0U;axis<3U;++axis)
        following[axis]=output_.commandMCS[axis]-input.actualMCS[axis];
    const double followingError=Detail::Norm(following);
    double acceleration=(std::min)(leg_.acceleration,leg_.deceleration);
    double deceleration=leg_.deceleration;
    double requestedSpeed=(std::min)(leg_.speedLimit,std::fabs(signedTarget)/60.0);
    const double speed=std::fabs(leg_.speed);
    if(!gapControlled&&leg_.approachSpeed>0.0){
        // The frozen E slow zones still apply when progress is feedback-paced.
        // Use the smaller admitted ramps through both subspans so each command
        // can brake within the next zone even if its limit changes at the join.
        if(leg_.approachProfile){
            const auto& prefix=leg_.approachPrefix;
            const auto& tail=leg_.approachTail;
            acceleration=(std::min)(acceleration,(std::min)(prefix.acceleration,tail.acceleration));
            deceleration=(std::min)(deceleration,(std::min)(prefix.deceleration,tail.deceleration));
        }
        if(feedback_.phase==Phase::FlushPathRetreat){
            if(leg_.position<leg_.approachStart)
                requestedSpeed=(std::min)(requestedSpeed,leg_.approachSpeed);
        }else{
            const double remaining=(std::max)(0.0,leg_.approachStart-leg_.position);
            const double linear=0.5*deceleration*dt;
            const double c=2.0*deceleration*remaining+leg_.approachSpeed*leg_.approachSpeed-2.0*linear*speed;
            const double beforeSlow=c>0.0?c/(std::sqrt(linear*linear+c)+linear):0.0;
            requestedSpeed=(std::min)(requestedSpeed,(std::max)(leg_.approachSpeed,beforeSlow));
        }
    }
    if(!Detail::Positive(acceleration)||!Detail::Positive(deceleration)||
       !Detail::Positive(trackingWindow)||!std::isfinite(signedTarget))return false;
    const double arrivalSeconds=(std::max)(0.05,request_.minimumSettleSeconds);
    const bool reverse=signedTarget<0.0;
    const double remaining=reverse?leg_.position:leg_.length-leg_.position;
    const double arrivalLimit=(std::max)(request_.positionToleranceMm,remaining)/arrivalSeconds;
    requestedSpeed=(std::min)(requestedSpeed,arrivalLimit);
    const double room=trackingWindow-followingError;
    const double longestTick=static_cast<double>(request_.maximumTickUs)*1.e-6;
    const double linear=0.5*deceleration*(dt+longestTick);
    const double c=deceleration*(2.0*room-dt*speed);
    if(!Detail::Positive(linear)||!std::isfinite(c))return false;
    // Reserve the full step and a controlled stop, including the final
    // braking half-step on the longest admitted callback. XYZ distance is
    // bounded by the travelled arc length even when the lead turns or reverses.
    const double trackingLimit=c>0.0&&room>LegCoordinateError()?
        c/(std::sqrt(linear*linear+c)+linear):0.0;
    auto& pace=flushArcPace_;
    if(pace.phase!=feedback_.phase||pace.tick!=input.tick-1ULL||pace.reverse!=reverse)pace.waitSeconds=0.0;
    pace.tick=input.tick;pace.phase=feedback_.phase;pace.reverse=reverse;
    const double timeout=request_.settleTimeoutSeconds;
    const double ramp=(std::min)(acceleration,deceleration);
    const double reachableSpeed=reverse&&remaining==0.0?0.0:(std::min)(requestedSpeed,ramp*timeout);
    const double progress=(std::min)(trackingWindow,reachableSpeed*(timeout-0.5*reachableSpeed/ramp));
    const double progressSpeed=progress/timeout;
    const double idealC=deceleration*(2.0*trackingWindow-dt*speed);
    const bool tooSlow=trackingLimit<progressSpeed&&idealC>=progressSpeed*(progressSpeed+2.0*linear);
    if(tooSlow&&pace.waitSeconds==0.0)pace.waitStation=leg_.position;
    // A recipe-directed pause or reversal does not become an encoder-stall
    // fault. Dither near the outside of the window cannot clear a real wait.
    if(progress>0.0&&(tooSlow||pace.waitSeconds>0.0)&&followingError>0.5*trackingWindow&&
       trackingLimit<requestedSpeed&&std::fabs(leg_.position-pace.waitStation)<progress){
        pace.waitSeconds+=dt;
        if(pace.waitSeconds>timeout){Fail(Fault::SettleTimeout);return false;}
    }else pace.waitSeconds=0.0;
    const double target=std::copysign((std::min)(requestedSpeed,trackingLimit)*60.0,signedTarget);
    return AdvanceGap(dt,target,finished,true,gapControlled,acceleration,deceleration);
}
inline void Cycle::ClearShortRetreatBoundary() noexcept
{ shortRetreatBoundary_=ShortRetreatBoundaryState{}; }
inline bool Cycle::ObserveShortRetreatBoundary(const Input& input,std::uint64_t deltaUs) noexcept
{
    const Phase phase=feedback_.phase;
    const bool nominal=gap_.enabled&&!feedback_.flushActive&&
        (MachiningWorkPhase(phase)||phase==Phase::GapHistory);
    const bool returnWork=phase==Phase::ReturnGapMachining&&!returnGapWork_.washing;
    const bool returnControl=ReturnGapControlActive();
    const bool boundary=request_.physicalZManual&&gap_.enabled&&gap_.shortRetreatBoundaryTimeoutUs&&
        input.qualifiedShort&&input.gapValid&&std::isfinite(input.signedGapSpeedMmMin)&&
        input.signedGapSpeedMmMin<0.0&&!input.hold&&!feedback_.holdActive&&!feedback_.held&&
        !recovery_.active&&!primitivePaused_&&!machiningTime_.totalExpired&&
        !returnGapAwaitingSend_&&(nominal||returnWork||returnControl)&&
        leg_.position==0.0&&leg_.speed==0.0&&output_.commandMCS==leg_.start&&
        !CanEnterGapHistory()&&!CanReturnGapPrevious()&&input.physicalSettled&&
        input.zeroFinalSend&&input.tick>0ULL&&input.zeroSendTick==input.tick-1ULL&&
        AtCommand(input.actualMCS);
    if(!boundary){ClearShortRetreatBoundary();return true;}
    auto& state=shortRetreatBoundary_;
    // The first fully proved stationary callback starts the interval. A
    // skipped physical callback cannot contribute unobserved dwell credit.
    if(!state.waiting||state.lastTick==0ULL||input.tick-state.lastTick!=1ULL){
        state.startUs=input.nowUs;state.elapsedUs=0ULL;state.waiting=true;
    }else{
        const auto remaining=gap_.shortRetreatBoundaryTimeoutUs-state.elapsedUs;
        state.elapsedUs+=(std::min)(deltaUs,remaining);
    }
    state.lastTick=input.tick;
    if(state.elapsedUs<gap_.shortRetreatBoundaryTimeoutUs)return true;
    // Position, physical settle and the immediately preceding complete zero
    // send are already proved. Retain evidence while retiring this parent.
    Fail(Fault::ShortRetreatBoundaryTimeout,false);return false;
}
inline bool Cycle::BrakeEndpoint(double& stopTime,double& stopPosition) const noexcept
{
    if(!Detail::Positive(leg_.deceleration))return false;
    stopTime=std::fabs(leg_.speed)/leg_.deceleration;
    stopPosition=leg_.position+0.5*stopTime*leg_.speed;
    const double tolerance=(std::max)(8.0*LegCoordinateError(),
        64.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,leg_.length));
    if(!std::isfinite(stopTime) || !std::isfinite(stopPosition) ||
       stopPosition<0.0-tolerance || stopPosition>leg_.length+tolerance)
        return false;
    stopPosition=(std::max)(0.0,(std::min)(leg_.length,stopPosition));
    return true;
}
inline bool Cycle::StartBrake(Phase phase) noexcept
{
    // HOLD cancels the E5 excursion. Its brake retains the original axis
    // budget rather than inheriting a deliberately slow flush-only ramp.
    const bool holdFromFlush=phase==Phase::FlushHoldBrake||
        (phase==Phase::RecoveryBrake&&feedback_.flushActive&&Detail::IsFlushMotionPhase(feedback_.phase));
    if(holdFromFlush&&(flush_.accelerationTimeSeconds>0.0||flush_.decelerationTimeSeconds>0.0||flush_.axisRampMask||flush_.axisLimitsEnabled)){
        const double a=leg_.circle?0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2):request_.accelerationMmS2;
        const double d=leg_.circle?a:request_.decelerationMmS2;
        // Keep any faster, already admitted excursion braking budget. Falling
        // back to a slower nominal ramp near its endpoint could overshoot.
        leg_.acceleration=(std::max)(leg_.acceleration,a);
        leg_.deceleration=(std::max)(leg_.deceleration,d);
    }
    if(!LimitNativeLine(leg_)){Fail(Fault::Numeric);return false;}
    double stopTime=0.0,stopPosition=0.0;
    if(!BrakeEndpoint(stopTime,stopPosition)){Fail(Fault::Numeric);return false;}
    leg_.stopTime=stopTime;leg_.stopPosition=stopPosition;leg_.stopElapsed=0.0;
    leg_.stopDirection=leg_.speed<0.0?-1.0:1.0;
    feedback_.phase=phase;RefreshOutput();return true;
}
inline void Cycle::StartSettle(Phase phase,SettleAction action,const Input& input) noexcept
{
    // EDM329: a retained B2 HOLD can finish its final brake step here. Seal
    // that stopped path station before changing to HoldSettle; otherwise
    // the command is at the stop while feedback retains the previous tick.
    const bool retainedPathHold=feedback_.phase==Phase::FlushHoldBrake&&EffectiveFlushRouteMode()==2U&&
        feedback_.flushActive&&feedback_.flushCheckpointSaved;
    if(!BorrowedFlushGeometry()&&(feedback_.phase==Phase::FlushPathRetreat||feedback_.phase==Phase::FlushPathReturn||retainedPathHold))
    {
        const double fraction=leg_.length==0.0?1.0:leg_.position/leg_.length;
        feedback_.flushPathStationMm=leg_.position==leg_.length?flushPathLegEnd_:
            flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*fraction;
    }
    feedback_.phase=phase;settleAction_=action;settleTick_=input.tick;settlePhysical_=input.physicalSequence;
    settledSamples_=0U;settleElapsed_=0.0;settleProvedSeconds_=0.0;
    leg_.speed=0.0;leg_.accelerationNow=0.0;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();
}
inline bool Cycle::Settled(const Input& input,double dt,double elapsedDt) noexcept
{
    settleElapsed_+=elapsedDt;
    if(settleElapsed_>request_.settleTimeoutSeconds) {Fail(Fault::SettleTimeout);return false;}
    const bool proof=input.tick>settleTick_ && input.physicalSequence>settlePhysical_ &&
        input.physicalSettled && input.zeroFinalSend && input.zeroSendTick>=settleTick_ &&
        input.zeroSendTick<input.tick && input.tick-input.zeroSendTick==1ULL && AtCommand(input.actualMCS);
    settledSamples_=proof?settledSamples_+1U:0U;
    settleProvedSeconds_=proof?settleProvedSeconds_+dt:0.0;
    // Flush motion always needs the full physical zero proof, including pure
    // callers whose legacy AIR Request uses a smaller test-only settle count.
    const bool strict=feedback_.phase==Phase::RecoverySettle||feedback_.phase==Phase::FlushSettle||
        feedback_.phase==Phase::TimeLimitSettle||feedback_.phase==Phase::GapHistorySettle||
        (machiningTime_.totalExpired&&feedback_.phase==Phase::HoldSettle)||
        (request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere&&feedback_.phase==Phase::HoldSettle);
    const bool normalFlush=feedback_.phase==Phase::FlushSettle&&!feedback_.holdActive&&
        !machiningTime_.totalExpired&&feedback_.flushOrigin==static_cast<std::uint8_t>(FlushOrigin::Periodic)&&
        (settleAction_==SettleAction::CaptureFlush||settleAction_==SettleAction::NextFlushLeg||
         settleAction_==SettleAction::RestoreAfterFlush);
    const unsigned requiredSamples=normalFlush?3U:strict?(std::max)(200U,request_.settleSamples):request_.settleSamples;
    const double requiredSeconds=normalFlush?flush_.settleTimeSeconds:strict?(std::max)(0.05,request_.minimumSettleSeconds):request_.minimumSettleSeconds;
    return settledSamples_>=requiredSamples && settleProvedSeconds_>=requiredSeconds;
}
inline void Cycle::NextNominal(const Input& input) noexcept
{
    const bool perimeter=orbitInspection_.active&&feedback_.nominalPhase==Phase::Orbit&&
        request_.physicalZManual&&EffectiveFlushRouteMode()==4U&&
        request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        NCG76OrbitContour::ModeP(request_.geometry)==11U&&
        !NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry);
    const auto& geometry=request_.geometry;
    const bool joined=NCG76SphereRuntimeGeometry::HasJoinedBottomContour(geometry);
    const Phase nominal=feedback_.nominalPhase;
    const bool atGrowthEnd=joined&&nominal==Phase::ContourNominal&&
        feedback_.layerIndex+2U==NCG76OrbitContour::NominalLegCountFor(geometry);
    const bool atLapEnd=joined&&(nominal==Phase::Orbit||(nominal==Phase::ContourFinish&&
        feedback_.layerIndex+1U==NCG76OrbitContour::FinishLegCount(geometry)));
    if(perimeter||atGrowthEnd||atLapEnd){
        if(!gap_.enabled||!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))
        {Fail(Fault::SourceLost);return;}
        // A nonpositive GAP at the seam still owns motion along this very arc.
        // Leave the ledger open until a fresh forward endpoint is proved.
        // A radial return has completed by the certified hub position. A new
        // ray takes its own signed GAP demand from that point.
        if(input.signedGapSpeedMmMin<=0.0&&(!radialWork_.mode||radialWork_.Cutting(nominal,feedback_.layerIndex))){
            feedback_.phase=nominal;RefreshOutput();return;
        }
    }
    if(radialWork_.mode&&nominal==Phase::ContourFinish&&orbitInspection_.active&&
       radialWork_.Cutting(nominal,feedback_.layerIndex)){
        // Only an actually reached and settled tip closes a spoke.
        if(leg_.position!=leg_.length||leg_.speed!=0.0||output_.commandMCS!=leg_.end||
           !AtCommand(input.actualMCS)){Fail(Fault::Numeric);return;}
        FinishOrbitInspectionCircle();
        if(output_.faulted)return;
    }
    previousInspectionLap_=false;
    // Only a normal forward leg which has completed its ordinary physical
    // stop proof becomes history. HOLD/flush/replayed motion never replaces it.
    if(gap_.crossLegRetreatEnabled&&(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere||
        request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||
        request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour))
    {
        previousLegValid_=Detail::IsNominal(feedback_.nominalPhase)&&leg_.speed==0.0&&
            leg_.position==leg_.length&&leg_.length>0.0;
        if(previousLegValid_)
        {previousLeg_=leg_;previousPhase_=feedback_.nominalPhase;previousLayer_=feedback_.layerIndex;}
    }
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        if(nominal==Phase::InitialDepth){
            if(request_.orbitInspectionRounds&&!request_.additionalUs)(void)BeginOrbitInspectionSweep(input);
            else (void)StartNominal(Phase::Orbit);
        }else if(nominal==Phase::Orbit){
            if(gap_.enabled&&(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))){Fail(Fault::SourceLost);return;}
            if(gap_.enabled&&input.signedGapSpeedMmMin<=0.0){feedback_.phase=nominal;RefreshOutput();return;}
            if(request_.ballTopDown&&
               (leg_.position!=leg_.length||leg_.speed!=0.0||output_.commandMCS!=leg_.end||!AtCommand(input.actualMCS))){
                Fail(Fault::Numeric);return;
            }
            if(orbitInspection_.active){
                if(request_.ballTopDown){
                    if(orbitInspection_.circleOpen||!orbitInspection_.BeginCoverage(leg_.length)){Fail(Fault::Numeric);return;}
                    orbitInspection_.circleOpen=true;
                    orbitInspection_.lastStation=0.0;orbitInspection_.lastStationValid=true;
                }else FinishOrbitInspectionCircle();
            }
            if(!output_.faulted)(void)StartNominal(Phase::ReturnCenter);
        }else if(nominal==Phase::ReturnCenter&&output_.commandMCS==geometry.endMCS&&AtCommand(input.actualMCS)){
            if(request_.ballTopDown){
                if(leg_.position!=leg_.length||leg_.speed!=0.0){Fail(Fault::Numeric);return;}
                if(gap_.enabled&&(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))){Fail(Fault::SourceLost);return;}
                if(gap_.enabled&&input.signedGapSpeedMmMin<=0.0){feedback_.phase=nominal;RefreshOutput();return;}
                if(orbitInspection_.active){FinishOrbitInspectionCircle();if(output_.faulted)return;}
            }
            feedback_.completedLayers=1U;
            if(orbitInspection_.active)CompleteOrbitInspectionSweep(input);
            else if(request_.additionalUs&&!machiningTime_.additionalSatisfied){
                machiningTime_.additionalStarted=machiningTime_.additionalSweeping=true;
                machiningTime_.additionalPause=NCMachiningTime::PauseReason::Qualification;
                (void)StartNominal(Phase::Orbit);
            }else{
                machiningTime_.additionalSweeping=false;
                if(request_.orbitInspectionRounds)(void)BeginOrbitInspectionSweep(input);
                else{feedback_.phase=Phase::Complete;RefreshOutput();}
            }
        }else Fail(Fault::Numeric);
        return;
    }
    if(atGrowthEnd||atLapEnd){
        if(orbitInspection_.active){
            if(!atLapEnd){Fail(Fault::Numeric);return;}
            if(!radialWork_.mode)FinishOrbitInspectionCircle();
            if(!output_.faulted)CompleteOrbitInspectionSweep(input,true);
        }else if(request_.additionalUs&&!machiningTime_.additionalSatisfied){
            machiningTime_.additionalStarted=machiningTime_.additionalSweeping=true;
            machiningTime_.additionalPause=NCMachiningTime::PauseReason::Qualification;
            (void)StartJoinedBottomLap(input);
        }else if(request_.orbitInspectionRounds){
            (void)BeginOrbitInspectionSweep(input,true);
        }else{
            feedback_.layerIndex=0U;(void)StartNominal(Phase::ReturnCenter);
        }
        return;
    }
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour){
        if(feedback_.nominalPhase==Phase::ContourNominal){
            if(feedback_.layerIndex>=NCG76OrbitContour::NominalLegCountFor(request_.geometry)){Fail(Fault::Numeric);return;}
            if(feedback_.layerIndex+1U<NCG76OrbitContour::NominalLegCountFor(request_.geometry)){
                ++feedback_.layerIndex;(void)StartNominal(Phase::ContourNominal);return;
            }
            if(request_.additionalUs||request_.orbitInspectionRounds){CompleteContourWithAdditional(input);return;}
            output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
            leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();return;
        }
        if(feedback_.nominalPhase==Phase::CircleEntry){
            (void)StartNominal(NCG76OrbitContour::IsStraightSideContour(request_.geometry)?
                Phase::ContourFinish:Phase::Orbit);return;
        }
        if(feedback_.nominalPhase==Phase::ContourFinish){
            const unsigned finishLegCount=NCG76OrbitContour::FinishLegCount(request_.geometry);
            const bool restricted=NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry);
            if(!NCG76OrbitContour::IsStraightSideContour(request_.geometry)||
               (radialWork_.mode?finishLegCount!=2U*radialWork_.directions:
                restricted?(finishLegCount<1U||finishLegCount>56U):(finishLegCount<3U||finishLegCount>12U))||
               feedback_.layerIndex>=finishLegCount)
            {Fail(Fault::Numeric);return;}
            if(feedback_.layerIndex+1U<finishLegCount){
                ++feedback_.layerIndex;(void)StartNominal(Phase::ContourFinish);return;
            }
            if(NCG76OrbitContour::IsBallRadial(geometry)){
                CompleteContourWithAdditional(input);return;
            }
            if(orbitInspection_.active)FinishOrbitInspectionCircle();
            feedback_.layerIndex=0U;(void)StartNominal(Phase::ReturnCenter);return;
        }
        if(feedback_.nominalPhase==Phase::Orbit){
            if(orbitInspection_.active){
                FinishOrbitInspectionCircle();if(output_.faulted)return;
                if(perimeter){CompleteOrbitInspectionSweep(input,true);return;}
            }
            (void)StartNominal(Phase::ReturnCenter);return;
        }
        if(feedback_.nominalPhase==Phase::ReturnCenter){CompleteContourWithAdditional(input);return;}
        Fail(Fault::Numeric);return;
    }
    if(request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){
        if(feedback_.nominalPhase!=Phase::InitialDepth){Fail(Fault::Numeric);return;}
        if(HandleAdditionalEndpoint(input))return;
        if(feedback_.finishRequiredCount){CheckFinishEndpoint(input);return;}
        output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
        leg_.speed=0.0;RefreshOutput();return;
    }
    switch(feedback_.nominalPhase)
    {
    case Phase::InitialDepth:(void)StartNominal(Phase::InitialRetreat);break;
    case Phase::InitialRetreat:(void)StartNominal(Phase::CircleEntry);break;
    case Phase::CircleEntry:(void)StartNominal(Phase::Orbit);break;
    case Phase::Orbit:
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)&&
           leg_.boundaryPiece+1U<NCG76SphereRuntimeGeometry::QuadrantPieceCount(request_.geometry)){
            (void)StartBoundaryPiece(Phase::Orbit,leg_.boundaryPiece+1U);return;
        }
        if(orbitInspection_.active)FinishOrbitInspectionCircle();
        else if(request_.orbitInspectionRounds&&!machiningTime_.additionalSweeping){
            orbitInspection_.expectedLength+=NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)?
                NCG76SphereRuntimeGeometry::QuadrantPathLength(request_.geometry,feedback_.layerIndex):leg_.length;
            ++orbitInspection_.expectedCircles;
        }
        (void)StartNominal(Phase::ReturnCenter);break;
    case Phase::ReturnCenter:(void)StartNominal(Phase::AdvanceCenter);break;
    case Phase::AdvanceCenter:
        if(!machiningTime_.additionalSweeping&&!orbitInspection_.active)++feedback_.completedLayers;
        if(feedback_.layerIndex+1U==request_.geometry.circleLayerCount)
        {
            if(request_.additionalUs||request_.orbitInspectionRounds){CompleteSphereWithAdditional(input);return;}
            output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
            leg_.speed=0.0;RefreshOutput();
        }
        else {++feedback_.layerIndex;(void)StartNominal(Phase::CircleEntry);}
        break;
    default:Fail(Fault::Numeric);break;
    }
    (void)input;
}
inline void Cycle::CapturePrimitiveHold(const Input& input) noexcept
{
    // The current leg remains persistent storage throughout this hold. Its
    // exact stopped scalar cursor and analytic arc angles are never replaced
    // with an excursion to the block's start or a straight return chord.
    if(!feedback_.flushCheckpointSaved&&!returnGapWork_.active){
        savedLeg_=leg_;savedPhase_=feedback_.nominalPhase;
        savedAnchor_=savedCenter_=output_.commandMCS;
    }
    StartSettle(Phase::HoldSettle,SettleAction::Held,input);
}
inline void Cycle::BeginPrimitiveHold(const Input& input) noexcept
{
    feedback_.holdSequence=input.holdSequence;
    if(primitivePaused_){
        if(feedback_.phase==Phase::HeldAtStart)heldStartFloor_=input.startSequence;
        else if(feedback_.phase==Phase::HoldSettle&&settleAction_==SettleAction::RestorePrimitivePause)
            StartSettle(Phase::HoldSettle,SettleAction::Held,input);
        return;
    }
    primitivePaused_=true;primitivePausedPhase_=feedback_.phase;primitivePausedAction_=settleAction_;
    feedback_.holdActive=true;
    if(leg_.speed!=0.0)(void)StartBrake(feedback_.flushActive?Phase::FlushHoldBrake:Phase::HoldBrake);
    else CapturePrimitiveHold(input);
}
inline void Cycle::SaveHoldAnchor(const Input& input) noexcept
{
    if(primitivePaused_){CapturePrimitiveHold(input);return;}
    savedLeg_=leg_;savedPhase_=feedback_.gapHistoryActive?Phase::GapHistory:feedback_.nominalPhase;
    savedAnchor_=output_.commandMCS;
    savedCenter_=feedback_.gapHistoryActive?historyNominalLeg_.center:
        (savedPhase_==Phase::CircleEntry || savedPhase_==Phase::Orbit || savedPhase_==Phase::ContourFinish || savedPhase_==Phase::ReturnCenter)
        ?leg_.center:savedAnchor_;
    feedback_.holdActive=true;
    StartSettle(Phase::HoldSettle,SettleAction::HoldCenter,input);
}
inline void Cycle::BeginHold(const Input& input) noexcept
{
    if(request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){BeginPrimitiveHold(input);return;}
    feedback_.holdSequence=input.holdSequence;feedback_.holdActive=true;
    if(leg_.speed==0.0)SaveHoldAnchor(input);
    else (void)StartBrake(Phase::HoldBrake);
}
inline double Cycle::NextFlushHeight(bool& deep,std::uint64_t& ordinal) const noexcept
{
    ordinal=gap_.completedFlushOffset+static_cast<std::uint64_t>(feedback_.flushCount)+1ULL;
    deep=flush_.deepFlushEnabled&&ordinal%flush_.deepFlushCycleInterval==0ULL;
    return deep?flush_.deepFlushHeightMm:flush_.heightMm;
}
inline void Cycle::BeginFlush(const Input& input) noexcept
{
    returnGapLatched_=historyReturnContact_=false;
    if(returnGapWork_.active&&feedback_.phase==Phase::ReturnGapMachining){
        returnGapWork_.washing=true;returnGapWork_.previousFlushHighWater=flushHighWater_;
    }
    // Freeze the successful-completion ordinal and exact chosen height before
    // braking. HOLD/abandon retains this evidence but never advances count.
    feedback_.flushSelectedHeightMm=NextFlushHeight(feedback_.flushDeepActive,feedback_.flushOrdinal);
    feedback_.flushRequestedHeightMm=static_cast<float>(feedback_.flushSelectedHeightMm);
    feedback_.flushPreviousParentsUsed=0U;
    if(!returnGapWork_.washing)feedback_.flushCenterRoute=false;
    flushHighWater_=input.flushRequestSequence;
    feedback_.flushRequestSequence=flushHighWater_;
    feedback_.flushOrigin=static_cast<std::uint8_t>(FlushOrigin::Periodic);
    feedback_.flushActive=true;feedback_.flushCheckpointSaved=false;
    if(leg_.speed==0.0)StartSettle(Phase::FlushSettle,SettleAction::CaptureFlush,input);
    else (void)StartBrake(Phase::FlushBrake);
}
// The branch travel of B3 is independent of its requested axial jet height.
// B4 consumes the request from the stopped point. Both use only this parent.
inline bool Cycle::BallWashPlanAt(const NCG76BallFlushRoute::Route& route,double station,double requested,
    double& floor,double& applied) const noexcept
{
    if(!NCG76BallFlushRoute::Plan(route,request_.retreatMode,station,requested,floor,applied))return false;
    const double origin=request_.retreatMode==3U?(std::min)(station,route.lead):station;
    const auto& g=request_.geometry;
    return RetainedFlushHeight(g,origin,applied,true)>0.0&&
        std::fabs((origin-floor)-applied)<=(std::min)(g.arithmeticErrorBoundMm,applied/64.0);
}
inline double Cycle::CenterB2Plan(const NCG76CenterB2Route::Route& route,double station,double requested,
    PreviousFlushState& plan,double& floor) const noexcept
{
    if(!std::isfinite(station)||station<0.0||station>(route.lead+route.spoke)+route.arc)return 0.0;
    // B4 measures E6 from the cut point. B2 and B3 start counting
    // only at the verified shaft after clearing the current ring and spoke.
    const double origin=request_.retreatMode==4U?station:(std::min)(route.lead,station);
    const double selected=PlanPreviousFlush(requested,origin,plan,true);
    if(!Detail::Positive(selected))return 0.0;
    floor=origin-plan.localDistance;
    if(floor<0.0||(plan.planned&&floor!=0.0)||
       (plan.localDistance>0.0&&(!(floor<origin)||std::fabs((origin-floor)-plan.localDistance)>
           (std::min)(request_.geometry.arithmeticErrorBoundMm,plan.localDistance/64.0))))return 0.0;
    plan.spokeDistance=station-origin;
    return selected;
}
inline bool Cycle::FlushDistanceAvailable() const noexcept
{
    // A late criterion edit can reopen an inspection after terminal center proof.
    // Its return to the rim has no ordinary forward working-path flush station.
    if(NCG76SphereRuntimeGeometry::HasJoinedBottomContour(request_.geometry)&&
       feedback_.nominalPhase==Phase::CircleEntry)return false;
    if(returnGapWork_.active&&feedback_.phase==Phase::ReturnGapMachining){
        if(returnGapWork_.b2RootAnchor>0.0&&returnGapWork_.returnPhase==Phase::FlushPathReturn)
            return !returnGapWork_.washing&&B2ReturnWashAvailable();
        if(request_.retreatMode==2U&&NCG76SphereRetreat::UsesRadialClearance(request_.geometry)&&
            CenterReturnWashEnabled()&&CenterReturnWashRouteValid()){
            double seconds=0.0,stop=0.0;
            if(returnGapWork_.washing||!BrakeEndpoint(seconds,stop)||!Detail::Positive(leg_.length))return false;
            const bool spoke=returnGapWork_.returnPhase==Phase::FlushFromCenter;
            if(spoke&&stop>0.0)return true;
            Point8 base=spoke?flushWaypoint_:leg_.start;
            if(!spoke){
                if(stop==leg_.length)base=leg_.end;
                else for(unsigned a=0U;a<3U;++a)base[a]+=(leg_.end[a]-base[a])*(stop/leg_.length);
            }
            PreviousFlushState plan{};bool deep=false;std::uint64_t ordinal=0ULL;
            return PlanPreviousFlush(NextFlushHeight(deep,ordinal),
                NCG76OrbitContour::Detail::Distance(request_.geometry.startMCS,base),plan)>0.0;
        }
        const double stop=leg_.position+0.5*leg_.speed*(std::fabs(leg_.speed)/leg_.deceleration);
        const double tolerance=8.0*(std::max)(LegCoordinateError(),request_.geometry.arithmeticErrorBoundMm);
        const bool priorLift=CenterReturnWashEnabled()&&CenterReturnWashRouteValid()&&
            returnGapWork_.returnPhase==Phase::FlushFromCenter&&flushWaypoint_!=flushTop_;
        return !returnGapWork_.washing&&std::isfinite(stop)&&stop<=leg_.length+tolerance&&
            (stop>tolerance||(priorLift&&stop>=-tolerance));
    }
    const bool radialB2=(request_.physicalZManual||NCG76OrbitContour::IsBallRadial(request_.geometry))&&
        request_.retreatMode==2U&&NCG76SphereRetreat::UsesRadialClearance(request_.geometry);
    if(EffectiveFlushRouteMode()!=2U&&!radialB2)return true;
    if(!Detail::Positive(leg_.length)||(!request_.physicalZManual&&leg_.speed<0.0))return false;
    const auto phase=feedback_.gapHistoryActive?previousPhase_:feedback_.nominalPhase;
    const unsigned layer=feedback_.gapHistoryActive?previousLayer_:feedback_.layerIndex;
    const auto stage=RecoveryNominalStage(phase);
    const auto piece=phase==Phase::Orbit?leg_.boundaryPiece:NCG76SphereRetreat::NoPiece;
    bool deep=false;std::uint64_t ordinal=0ULL;
    const double height=NextFlushHeight(deep,ordinal);
    if(((request_.retreatMode==2U&&!finish_.forcedFlush)||LayeredSphereWash())&&
       NCG76CenterB2Route::Eligible(request_.geometry,stage,layer,piece)){
        double seconds=0.0,stop=0.0,station=0.0,floor=0.0;
        NCG76CenterB2Route::Route route{};PreviousFlushState plan{};
        if(BrakeEndpoint(seconds,stop)&&
           NCG76CenterB2Route::Bind(request_.geometry,stage,layer,piece,stop,leg_.length,route,station,
               feedback_.completedLayers>layer)&&
           CenterB2Plan(route,station,height,plan,floor)>0.0)return true;
    }
    if(BallHubWash()){
        NCG76BallFlushRoute::Route route{};bool axial=false,outward=false;
        double seconds=0.0,stop=0.0,here=0.0,afterStop=0.0,floor=0.0,applied=0.0;
        if(!BrakeEndpoint(seconds,stop)||!NCG76BallFlushRoute::Bind(request_.geometry,stage,layer,route,axial,outward)||
           !NCG76BallFlushRoute::Cursor(route,axial,outward,leg_.position,leg_.length,here)||
           !NCG76BallFlushRoute::Cursor(route,axial,outward,stop,leg_.length,afterStop))return false;
        return BallWashPlanAt(route,(std::min)(here,afterStop),height,floor,applied);
    }
    if(radialB2){
        double seconds=0.0,stop=0.0;
        if(!BrakeEndpoint(seconds,stop)||leg_.circle||leg_.growth)return false;
        const double fraction=stop/leg_.length;
        Point8 stopped=stop==leg_.length?leg_.end:leg_.start;
        if(stop>0.0&&stop<leg_.length)
            for(unsigned a=0U;a<3U;++a)stopped[a]+=(leg_.end[a]-stopped[a])*fraction;
        Point8 hub{};
        if(!NCG76SphereRetreat::RadialClearanceHub(request_.geometry,stage,layer,fraction,stopped,hub))return false;
        if(stopped!=hub)return true;
        const double depth=NCG76OrbitContour::Detail::Distance(request_.geometry.startMCS,hub);
        PreviousFlushState plan{};
        return PlanPreviousFlush(height,depth,plan)>0.0;
    }
    double station=0.0;
    const auto available=[&](double visited) noexcept {
        PreviousFlushState plan{};
        return PlanPreviousFlush(height,visited,plan)>0.0;
    };
    if(!request_.physicalZManual)
        return NCG76SphereRetreat::Station(request_.geometry,stage,layer,leg_.position/leg_.length,station,piece)&&
            available(station);
    // A negative GAP response consumes visited distance while braking. Prove
    // the shorter prefix first. A forward brake cannot borrow unvisited travel.
    double time=0.0,stop=0.0;
    if(!BrakeEndpoint(time,stop))return false;
    const double prefix=(std::min)(stop,leg_.position);
    const bool stationed=prefix==leg_.position?
        Detail::ResolveStoppedFlushStation(request_.geometry,stage,layer,prefix,leg_.length,
            output_.commandMCS,height,station,piece):
        NCG76SphereRetreat::Station(request_.geometry,stage,layer,prefix/leg_.length,station,piece);
    return stationed&&available(station);
}
inline bool Cycle::SameParentHistoryFlushAvailable(const Leg& historyLeg) const noexcept
{
    const auto mode=EffectiveFlushRouteMode();
    // The process observer certifies parked return work only for this same
    // physical contour parent. P50 and a prior NC block own different evidence.
    if(!request_.physicalZManual||request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
       (mode!=2U&&mode!=3U&&mode!=4U)||!feedback_.gapHistoryActive||previousPrimitiveLegActive_||
       feedback_.previousParentHistoryReady||!previousLegValid_||
       historyNominalLeg_.position!=0.0||historyNominalLeg_.speed!=0.0||
       previousLeg_.position!=previousLeg_.length||previousLeg_.speed!=0.0||
       previousLeg_.end!=historyNominalLeg_.start||!PreviousLegJoinsNominal(historyNominalLeg_))return false;
    // The active or saved history leg may have braked or been reprofiled.
    // Its finite line or arc must still be the exact primitive traversed.
    return historyLeg.start==previousLeg_.start&&historyLeg.end==previousLeg_.end&&
        historyLeg.length==previousLeg_.length&&historyLeg.center==previousLeg_.center&&
        historyLeg.direction==previousLeg_.direction&&historyLeg.circle==previousLeg_.circle&&
        historyLeg.growth==previousLeg_.growth&&historyLeg.growthFrom==previousLeg_.growthFrom&&
        historyLeg.growthTo==previousLeg_.growthTo&&historyLeg.growthLayer==previousLeg_.growthLayer&&
        historyLeg.boundaryPiece==previousLeg_.boundaryPiece&&
        (!historyLeg.circle||(historyLeg.circleLayer==previousLeg_.circleLayer&&
         historyLeg.circleStartAngle==previousLeg_.circleStartAngle&&historyLeg.circleEndAngle==previousLeg_.circleEndAngle));
}
inline double Cycle::FlushRampTime(bool acceleration,bool circle,const Native6& direction) const noexcept
{
    const double fallback=acceleration?flush_.accelerationTimeSeconds:flush_.decelerationTimeSeconds;
    const auto& geometry=ActiveLegGeometry();
    const bool helix=circle&&Detail::IsHelix(geometry);
    double seconds=0.0;bool active=false;
    for(unsigned axis=0U;axis<6U;++axis){
        const bool moving=circle?(axis<3U&&(helix?geometry.maxCircleTangentAbs[axis]>0.0:
            (geometry.u[axis]!=0.0||geometry.v[axis]!=0.0))):direction[axis]!=0.0;
        if(!moving)continue;
        active=true;
        const double value=(flush_.axisRampMask&(1U<<axis))?
            (acceleration?flush_.axisAccelerationTimeSeconds[axis]:flush_.axisDecelerationTimeSeconds[axis]):fallback;
        seconds=(std::max)(seconds,value);
    }
    return active?seconds:fallback;
}
inline double Cycle::FlushAcceleration(double targetSpeed,bool circle,const Native6* direction) const noexcept
{
    Native6 unit{};if(direction)unit=*direction;else if(!circle&&leg_.length>0.0&&!NativeRatio(leg_,unit))return 0.0;
    double budget=circle?0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2):request_.accelerationMmS2;
    if(!circle&&flush_.axisLimitsEnabled&&std::any_of(unit.begin(),unit.end(),[](double value){return value!=0.0;})){
        const EDM384Axes::Budget installed{flush_.axisVelocityMmS,flush_.axisAccelerationMmS2,flush_.axisDecelerationMmS2,flush_.axisMask};
        EDM384Axes::Budget axes{};
        if(!EDM385::ResolveBudget(installed,flush_.axisModeLimits,true,axes))return 0.0;
        EDM384Axes::Limits limits{};if(!EDM384Axes::LimitsForRatio(axes,unit,limits))return 0.0;
        budget=gap_.enabled?limits.acceleration:0.5*(std::min)(limits.acceleration,limits.deceleration);
    }
    const double seconds=FlushRampTime(true,circle,unit);
    return seconds>0.0?(std::min)(targetSpeed/seconds,budget):budget;
}
inline double Cycle::FlushDeceleration(double targetSpeed,bool circle,const Native6* direction) const noexcept
{
    Native6 unit{};if(direction)unit=*direction;else if(!circle&&leg_.length>0.0&&!NativeRatio(leg_,unit))return 0.0;
    double budget=circle?0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2):request_.decelerationMmS2;
    if(!circle&&flush_.axisLimitsEnabled&&std::any_of(unit.begin(),unit.end(),[](double value){return value!=0.0;})){
        const EDM384Axes::Budget installed{flush_.axisVelocityMmS,flush_.axisAccelerationMmS2,flush_.axisDecelerationMmS2,flush_.axisMask};
        EDM384Axes::Budget axes{};
        if(!EDM385::ResolveBudget(installed,flush_.axisModeLimits,true,axes))return 0.0;
        EDM384Axes::Limits limits{};if(!EDM384Axes::LimitsForRatio(axes,unit,limits))return 0.0;
        budget=gap_.enabled?limits.deceleration:0.5*(std::min)(limits.acceleration,limits.deceleration);
    }
    const double seconds=FlushRampTime(false,circle,unit);
    return seconds>0.0?(std::min)(targetSpeed/seconds,budget):budget;
}
inline bool Cycle::StartFlushLine(const Point8& end,Phase phase) noexcept
{
    if(feedback_.flushLegSequence==(std::numeric_limits<std::uint64_t>::max)()){Fail(Fault::FlushLegCount);return false;}
    Leg next{};if(!InitializeLine(end,next))return false;
    const double targetSpeed=(std::min)(FlushFeed(phase)/60.0,request_.velocityCapMmS);
    Native6 ratio{};if(next.length>0.0&&!NativeRatio(next,ratio)){Fail(Fault::Numeric);return false;}
    const double a=FlushAcceleration(targetSpeed,false,&ratio),d=FlushDeceleration(targetSpeed,false,&ratio);
    if(!Detail::Positive(a)||!Detail::Positive(d)){Fail(Fault::FlushAxisBudget);return false;}
    if(!StartLine(end,phase,FlushFeed(phase),a,d)||!ConfigureFlushProfile(phase))return false;
    if(leg_.length>0.0)++feedback_.flushLegSequence;
    return true;
}
inline bool Cycle::StartFlushGrowth(const NCG76SphereCycle::Geometry& geometry,unsigned layer,double from,double to,
    const Point8& end,Phase phase,double feed) noexcept
{
    if(feedback_.flushLegSequence==(std::numeric_limits<std::uint64_t>::max)()){Fail(Fault::FlushLegCount);return false;}
    Leg next{};
    if(!InitializeGrowth(next,geometry,layer,from,to,end)){Fail(Fault::FlushPathEndpoint);return false;}
    next.flushAxisLimits=true;
    next.speedLimit=(std::min)(feed/60.0,request_.velocityCapMmS);
    const Native6 xyz{{1.0,1.0,1.0,0.0,0.0,0.0}};
    next.acceleration=FlushAcceleration(next.speedLimit,false,&xyz);
    next.deceleration=FlushDeceleration(next.speedLimit,false,&xyz);
    if(!LimitNativeLine(next,&geometry)||!StartProfile(next)){Fail(Fault::FlushArcProfile);return false;}
    leg_=next;
    feedback_.phase=phase;
    if(!ConfigureFlushProfile(phase))return false;
    ++feedback_.flushLegSequence;
    output_.velocityNative.fill(0.0);
    output_.accelerationNative.fill(0.0);
    RefreshOutput();
    return true;
}
inline bool Cycle::StartFlushPathLeg(bool reverse) noexcept
{
    using namespace NCG76SphereRetreat;
    const double start=feedback_.flushPathStationMm;
    Span span{},local{};
    if(CenterB2Wash()){
        if(!NCG76CenterB2Route::SpanAt(request_.geometry,centerB2Route_,start,reverse,span,local))
        {Fail(Fault::FlushPathLocate);return false;}
    }else if(BallHubWash()){
        if(!NCG76BallFlushRoute::SpanAt(request_.geometry,ballFlushRoute_,start,reverse,span,local))
        {Fail(Fault::FlushPathLocate);return false;}
    }else{
        if(!Locate(request_.geometry,start,reverse,span)){Fail(Fault::FlushPathLocate);return false;}
        local=span;
    }
    const double finish=reverse?(std::max)(flushPathTarget_,local.start):
        (std::min)(feedback_.flushAnchorStationMm,local.end);
    Point8 joint{};
    const Point8* exactEnd=!reverse&&finish==feedback_.flushAnchorStationMm?
        (returnGapWork_.b2WashActive?&returnGapWork_.workAnchor:&savedAnchor_):nullptr;
    flushPathLegStart_=start;flushPathLegEnd_=finish;
    const auto& geometry=request_.geometry;
    if(CenterB2Wash()&&!exactEnd){
        if(!NCG76CenterB2Route::PointAt(geometry,centerB2Route_,finish,joint)){Fail(Fault::FlushPathEndpoint);return false;}
        exactEnd=&joint;
    }
    if(LayeredSphereWash())layeredWashSurfaceLeg_=span.stage==Stage::CircleEntry||span.stage==Stage::Orbit||span.stage==Stage::ReturnCenter;
    if(!StartFlushSpan(geometry,span,start,finish,reverse?Phase::FlushPathRetreat:Phase::FlushPathReturn,
                       exactEnd,&local,CenterB2Wash()?&centerB2Route_:nullptr))
        return false;
    using Kind=NCG76SphereRuntimeGeometry::Kind;
    if(LayeredSphereWash())leg_.returnGapFeedPhase=layeredWashSurfaceLeg_?Phase::Orbit:Phase::InitialDepth;
    else if(CenterB2Wash()||BallHubWash())leg_.returnGapFeedPhase=local.start==0.0?Phase::InitialDepth:Phase::Orbit;
    else if(geometry.kind==Kind::OrbitContour&&!NCG76SphereRetreat::UsesRadialClearance(geometry)){
        const bool axial=span.stage==Stage::ContourNominal&&NCG76OrbitContour::IsCenterApproachLeg(geometry,span.layer);
        leg_.returnGapFeedPhase=axial?Phase::InitialDepth:Phase::Orbit;
    }else if(geometry.kind==Kind::SphericalSpiral){
        leg_.returnGapFeedPhase=span.stage==Stage::InitialDepth?Phase::InitialDepth:Phase::Orbit;
    }
    return true;
}
inline bool Cycle::StartFlushSpan(const NCG76SphereRuntimeGeometry::Geometry& geometry,
    const NCG76SphereRetreat::Span& span,double start,double finish,Phase phase,const Point8* exactEnd,
    const NCG76SphereRetreat::Span* local,const NCG76CenterB2Route::Route* centerRoute) noexcept
{
    using namespace NCG76SphereRetreat;
    const auto& cursor=local?*local:span;
    const double from=centerRoute?NCG76CenterB2Route::NominalFraction(*centerRoute,span,cursor,start):Fraction(cursor,start);
    const double to=centerRoute?NCG76CenterB2Route::NominalFraction(*centerRoute,span,cursor,finish):Fraction(cursor,finish);
    Point8 end{},center{};
    if(start==finish||!Evaluate(geometry,span,to,end,center))
    {Fail(Fault::FlushPathEndpoint);return false;}
    if(exactEnd)end=*exactEnd;
    double curveFrom=0.0,curveTo=0.0;
    if(ContinuousCurveRange(geometry,span,from,to,curveFrom,curveTo))
        return StartFlushGrowth(geometry,CurveLayer(geometry,span.stage,span.layer),curveFrom,curveTo,end,phase,FlushFeed(phase));
    double angleStart=0.0,angleEnd=0.0,arcRadius=0.0;unsigned circleLayer=0U;
    if(!ArcParameters(geometry,span,angleStart,angleEnd,arcRadius,circleLayer))return StartFlushLine(end,phase);
    if(!InsideTravel(end)){Fail(Fault::FlushArcTravel);return false;}
    Leg next{};next.circle=true;next.flushAxisLimits=true;next.circleLayer=circleLayer;
    next.boundaryPiece=span.pieceIndex;next.start=output_.commandMCS;next.end=end;
    next.center=center;next.circleStartAngle=angleStart+from*(angleEnd-angleStart);
    next.circleEndAngle=angleStart+to*(angleEnd-angleStart);
    next.length=std::fabs(to-from)*span.length;
    const double legacyBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
    const double radialSpeed=Detail::ArcCurvatureSpeed(geometry,arcRadius,legacyBudget);
    next.speedLimit=(std::min)((std::min)(FlushFeed(phase)/60.0,request_.velocityCapMmS),radialSpeed);
    next.acceleration=FlushAcceleration(next.speedLimit,true);next.deceleration=FlushDeceleration(next.speedLimit,true);
    if(!Detail::Positive(next.length)||!Detail::Positive(next.speedLimit)||!LimitNativeLine(next,&geometry)||!StartProfile(next))
    {Fail(Fault::FlushArcProfile);return false;}
    if(feedback_.flushLegSequence==(std::numeric_limits<std::uint64_t>::max)())
    {Fail(Fault::FlushLegCount);return false;}
    leg_=next;feedback_.phase=phase;if(!ConfigureFlushProfile(phase))return false;++feedback_.flushLegSequence;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
}
inline void Cycle::CaptureFlush(const Input& input) noexcept
{
    if(returnGapWork_.active&&returnGapWork_.washing){CaptureReturnGapWash(input);return;}
    const bool history=feedback_.gapHistoryActive;
    if(history&&!SameParentHistoryFlushAvailable(leg_)){Fail(Fault::Numeric);return;}
    // Stop evidence, never the earlier observer candidate, seals this anchor.
    const unsigned layer=history?previousLayer_:feedback_.layerIndex;
    savedLeg_=leg_;savedPhase_=history?previousPhase_:feedback_.nominalPhase;savedAnchor_=output_.commandMCS;
    savedCenter_=(savedPhase_==Phase::CircleEntry||savedPhase_==Phase::Orbit||savedPhase_==Phase::ContourFinish||savedPhase_==Phase::ReturnCenter)
        ?leg_.center:savedAnchor_;
    previousFlush_=PreviousFlushState{};
    feedback_.flushCheckpointSaved=true;flushRouteIndex_=0U;
    if(EffectiveFlushRouteMode()==2U){
        const auto stage=RecoveryNominalStage(savedPhase_);
        double station=0.0;
        const auto piece=savedPhase_==Phase::Orbit?savedLeg_.boundaryPiece:NCG76SphereRetreat::NoPiece;
        if((request_.retreatMode==2U&&!finish_.forcedFlush)||LayeredSphereWash()){
            NCG76CenterB2Route::Route route{};Point8 mapped{};
            if(NCG76CenterB2Route::Bind(request_.geometry,stage,layer,piece,savedLeg_.position,savedLeg_.length,route,station,
                   feedback_.completedLayers>layer)&&
               NCG76CenterB2Route::PointAt(request_.geometry,route,station,mapped)&&
               NCG76OrbitContour::Detail::SameFixed(savedAnchor_,mapped)&&
               NCG76OrbitContour::Detail::Distance(savedAnchor_,mapped)<=request_.geometry.arithmeticErrorBoundMm){
                PreviousFlushState plan{};double floor=0.0;
                const double selected=CenterB2Plan(route,station,feedback_.flushSelectedHeightMm,plan,floor);
                if(selected>0.0&&station>floor){
                    centerB2Route_=route;previousFlush_=plan;feedback_.flushCenterRoute=true;
                    feedback_.flushSelectedHeightMm=selected;
                    feedback_.flushPreviousParentsUsed=static_cast<std::uint8_t>(plan.used);
                    feedback_.flushAnchorStationMm=feedback_.flushPathStationMm=station;flushPathTarget_=floor;
                    (void)StartFlushPathLeg(true);return;
                }
            }
        }
        if(BallHubWash()){
            bool axial=false,outward=false;Point8 mapped{};
            if(!NCG76BallFlushRoute::Bind(request_.geometry,stage,layer,ballFlushRoute_,axial,outward)||
               !NCG76BallFlushRoute::Cursor(ballFlushRoute_,axial,outward,savedLeg_.position,savedLeg_.length,station)||
               !NCG76BallFlushRoute::PointAt(request_.geometry,ballFlushRoute_,station,mapped)||
               !NCG76OrbitContour::Detail::SameFixed(savedAnchor_,mapped)||
               NCG76OrbitContour::Detail::Distance(savedAnchor_,mapped)>request_.geometry.arithmeticErrorBoundMm||
               !BallWashPlanAt(ballFlushRoute_,station,feedback_.flushSelectedHeightMm,flushPathTarget_,feedback_.flushSelectedHeightMm))
            {Fail(Fault::FlushPathEndpoint);return;}
            feedback_.flushAnchorStationMm=feedback_.flushPathStationMm=station;
            (void)StartFlushPathLeg(true);return;
        }
        if(!Detail::ResolveStoppedFlushStation(request_.geometry,stage,layer,
                savedLeg_.position,savedLeg_.length,savedAnchor_,feedback_.flushSelectedHeightMm,station,
                savedPhase_==Phase::Orbit?savedLeg_.boundaryPiece:NCG76SphereRetreat::NoPiece))
        {Fail(Fault::Numeric);return;}
        const double requested=feedback_.flushSelectedHeightMm;
        feedback_.flushSelectedHeightMm=PlanPreviousFlush(requested,station,previousFlush_);
        if(!Detail::Positive(feedback_.flushSelectedHeightMm)){
            const auto kind=request_.geometry.kind;
            const bool physicalPrimitive=request_.physicalZManual&&
                (kind==NCG76SphereRuntimeGeometry::Kind::Line||kind==NCG76SphereRuntimeGeometry::Kind::Arc);
            Fail(physicalPrimitive?Fault::FlushHistoryUnavailable:Fault::Numeric);return;
        }
        feedback_.flushPreviousParentsUsed=previousFlush_.planned?
            static_cast<std::uint8_t>(previousFlush_.used):0U;
        feedback_.flushAnchorStationMm=feedback_.flushPathStationMm=station;
        flushPathTarget_=station-previousFlush_.localDistance;
        if(station==0.0&&previousFlush_.planned){(void)StartPreviousFlush();return;}
        if(!std::isfinite(flushPathTarget_)||flushPathTarget_<0.0||flushPathTarget_>=station||
           std::fabs((station-flushPathTarget_)-previousFlush_.localDistance)>
               (std::min)(request_.geometry.arithmeticErrorBoundMm,previousFlush_.localDistance/64.0))
        {Fail(Fault::Numeric);return;}
        (void)StartFlushPathLeg(true);return;
    }
    Point3 liftDirection=request_.geometry.axis;
    const bool contourCenter=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        (EffectiveFlushRouteMode()==3U||EffectiveFlushRouteMode()==4U);
    if(contourCenter){
        const auto& geometry=request_.geometry;
        if(!NCG76OrbitContour::CenterFlushAxis(geometry,liftDirection))
        {Fail(Fault::InvalidRequest);return;}
        if(NCG76OrbitContour::IsRadial(geometry)){
            if(!Detail::Positive(savedLeg_.length)||
               !NCG76SphereRetreat::RadialClearanceHub(geometry,RecoveryNominalStage(savedPhase_),layer,
                   savedLeg_.position/savedLeg_.length,savedAnchor_,savedCenter_)||!InsideTravel(savedCenter_))
            {Fail(Fault::ContourCenter);return;}
            if(request_.retreatMode==2U&&(request_.physicalZManual||NCG76OrbitContour::IsBallRadial(geometry))){
                if(!CaptureRadialB2()&&!output_.faulted)Fail(Fault::FlushPathEndpoint);
                return;
            }
        }else{
            if(savedPhase_==Phase::ContourNominal){
                // Leg.center is evaluated at the segment end. Seal the actual
                // center only after braking to the measured nominal station.
                if(!Detail::Positive(savedLeg_.length)||!NCG76OrbitContour::NominalCenterAt(geometry,
                    layer,savedLeg_.position/savedLeg_.length,savedCenter_))
                {Fail(Fault::ContourCenter);return;}
                // A center-only entry has identically zero radial displacement.
                if(NCG76OrbitContour::IsCenterApproachLeg(geometry,layer))savedCenter_=savedAnchor_;
            }else if(savedPhase_==Phase::CircleEntry||savedPhase_==Phase::Orbit||savedPhase_==Phase::ContourFinish){
                savedCenter_=geometry.endMCS;
            }else{Fail(Fault::InvalidRequest);return;}
            Point3 radial{};
            for(unsigned a=0U;a<3U;++a)radial[a]=savedAnchor_[a]-savedCenter_[a];
            const double radius=Detail::Norm(radial);
            // The admitted native target axis may carry a measured basis
            // roundoff. Bound its actual projection at R, plus coordinate arithmetic.
            const double axialBudget=geometry.arithmeticErrorBoundMm+geometry.radiusMm*std::hypot(
                NCG76SphereRuntimeGeometry::Detail::Dot(geometry.u,liftDirection),
                NCG76SphereRuntimeGeometry::Detail::Dot(geometry.v,liftDirection));
            if(!NCG76OrbitContour::Detail::SameFixed(savedAnchor_,savedCenter_)||!InsideTravel(savedCenter_)||
               !std::isfinite(radius)||radius>geometry.radiusMm+geometry.arithmeticErrorBoundMm||
               std::fabs(NCG76SphereRuntimeGeometry::Detail::Dot(radial,liftDirection))>axialBudget)
            {Fail(Fault::Numeric);return;}
        }
    }
    flushTop_=EffectiveFlushRouteMode()<=1U?savedAnchor_:savedCenter_;
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc&&EffectiveFlushRouteMode()==0U){
        Point8 nominal{};Point3 curvature{};
        if(!NCG76SphereRuntimeGeometry::NominalAt(request_.geometry,savedLeg_.position/savedLeg_.length,
            nominal,liftDirection,curvature)){Fail(Fault::Numeric);return;}
    }
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&EffectiveFlushRouteMode()==0U){
        liftDirection=savedLeg_.direction;
        if(savedLeg_.growth){
            Point8 point{};Point3 curvature{};
            if(!EvaluateGrowthLeg(request_.geometry,savedLeg_,savedLeg_.position,point,liftDirection,curvature))
            {Fail(Fault::Numeric);return;}
        }else if(savedLeg_.circle){
            Point8 point{};Point3 curvature{};
            const double angle=savedLeg_.position==savedLeg_.length?savedLeg_.circleEndAngle:
                savedLeg_.circleStartAngle+(savedLeg_.circleEndAngle-savedLeg_.circleStartAngle)*
                    (savedLeg_.position/savedLeg_.length);
            if(!NCG76SphereRuntimeGeometry::CircleAt(request_.geometry,0U,angle,point,liftDirection,curvature))
            {Fail(Fault::Numeric);return;}
        }
    }
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&
       (EffectiveFlushRouteMode()==0U||EffectiveFlushRouteMode()==3U||EffectiveFlushRouteMode()==4U)){
        // G01 B3/B4 have an exact zero center offset. Keep the canonical
        // anchor for their coalesced route and E20 outbound-distance origin.
        flushWaypoint_=savedAnchor_;
        Point8 ratio{};if(!NCG76SphereRuntimeGeometry::LineNativeRatio(request_.geometry,ratio)){Fail(Fault::Numeric);return;}
        Point8 outward{};
        for(unsigned a=0U;a<6U;++a)outward[a]=-ratio[a];
        if(!LimitPhysicalFlushLift(request_,flushTop_,outward,feedback_.flushSelectedHeightMm))
        {Fail(Fault::TravelLimit);return;}
        const double budget=(std::min)(request_.geometry.arithmeticErrorBoundMm,feedback_.flushSelectedHeightMm/64.0);
        const Point8 baseline=flushTop_;
        for(unsigned axis=0U;axis<6U;++axis)if(ratio[axis]!=0.0){
            const double lift=-ratio[axis]*feedback_.flushSelectedHeightMm;
            flushTop_[axis]=baseline[axis]+lift;
            const double nativeBudget=std::fabs(ratio[axis])*budget+
                NCG76SphereRuntimeGeometry::NativeAxisErrorBound(request_.geometry,axis);
            if(!std::isfinite(flushTop_[axis])||!std::isfinite(nativeBudget)||
               std::fabs((flushTop_[axis]-baseline[axis])-lift)>nativeBudget){Fail(Fault::Numeric);return;}
        }
        double distance=0.0;
        if(!InsideTravel(flushTop_)||!EDM384Axes::LinearDistance(request_.geometry.frame.translation.axisIdentity,
            baseline,flushTop_,distance)||!Detail::Positive(distance)||
            std::fabs(distance-feedback_.flushSelectedHeightMm)>budget){Fail(Fault::TravelLimit);return;}
        (void)StartFlushLine(flushTop_,Phase::FlushLift);return;
    }
    Point8 outward{};
    if(EffectiveFlushRouteMode()==1U)outward[2]=1.0;
    else for(unsigned a=0U;a<3U;++a)outward[a]=-liftDirection[a];
    if(!LimitPhysicalFlushLift(request_,flushTop_,outward,feedback_.flushSelectedHeightMm))
    {Fail(Fault::TravelLimit);return;}
    Point3 actualLift{},error{};
    for(unsigned a=0U;a<3U;++a){
        const double lift=outward[a]*feedback_.flushSelectedHeightMm;
        const double baseline=flushTop_[a];flushTop_[a]=baseline+lift;
        actualLift[a]=flushTop_[a]-baseline;error[a]=actualLift[a]-lift;
    }
    const double budget=(std::min)(request_.geometry.arithmeticErrorBoundMm,feedback_.flushSelectedHeightMm/64.0);
    if(!InsideTravel(flushTop_)||!Detail::Finite(error)||!Detail::Positive(Detail::Norm(actualLift))||Detail::Norm(error)>budget)
    {Fail(Fault::TravelLimit);return;}
    if(EffectiveFlushRouteMode()<=1U){(void)StartFlushLine(flushTop_,Phase::FlushLift);return;}
    flushWaypoint_=savedCenter_;
    if(EffectiveFlushRouteMode()==4U&&!NCG76OrbitContour::IsRadial(request_.geometry)){
        Point3 radial{};for(unsigned a=0U;a<3U;++a)radial[a]=savedAnchor_[a]-savedCenter_[a];
        double radius=Detail::Norm(radial);
        if(!std::isfinite(radius)||radius>feedback_.flushSelectedHeightMm+budget){Fail(Fault::Numeric);return;}
        // H==r has one apex. Coalesce only within the admitted fixed physical
        // arithmetic budget; a floating norm must not invent an extra tiny leg.
        if(std::fabs(feedback_.flushSelectedHeightMm-radius)<=budget)radius=feedback_.flushSelectedHeightMm;
        for(unsigned a=0U;a<3U;++a)flushWaypoint_[a]-=liftDirection[a]*radius;
    }
    if(!InsideTravel(flushWaypoint_)){Fail(Fault::TravelLimit);return;}
    // Coalesce exact zero legs; every nonzero corner still earns a fresh dwell.
    if(flushWaypoint_!=savedAnchor_){(void)StartFlushLine(flushWaypoint_,Phase::FlushToCenter);return;}
    flushRouteIndex_=1U;
    if(flushTop_!=flushWaypoint_){(void)StartFlushLine(flushTop_,Phase::FlushLift);return;}
    // A positive admitted E6 prevents the entire center route being stationary.
    Fail(Fault::Numeric);(void)input;
}
inline void Cycle::NextFlushLeg(const Input& input) noexcept
{
    if(BorrowedFlushGeometry()){
        auto& path=previousFlush_;
        path.station=path.end;
        if(!path.returning){
            path.outwardDistance+=path.start-path.end;
            path.returning=path.ordinal==path.firstOrdinal&&path.end==path.floor;
        }else path.outwardDistance=(std::max)(0.0,path.outwardDistance-(path.end-path.start));
        if(!DrivePreviousFlush(path.returning)){
            if(output_.faulted)return;
            // The retained return landed at the exact start of this NC block.
            if(!path.rejoined||output_.commandMCS!=request_.geometry.startMCS){Fail(Fault::FlushPathEndpoint);return;}
            if(returnGapWork_.washing){
                if(returnGapWork_.b2WashActive){
                    returnGapWork_.returning=true;flushRouteIndex_=1U;flushPathLegEnd_=0.0;
                }
                ContinueReturnGapMachining(input);return;
            }
            if(EffectiveFlushRouteMode()==2U){
                feedback_.flushPathStationMm=0.0;flushRouteIndex_=1U;
                if(feedback_.flushAnchorStationMm>0.0){(void)StartFlushPathLeg(false);return;}
                settleAction_=SettleAction::RestoreAfterFlush;ContinueAfterSettle(input);return;
            }
            flushRouteIndex_=1U; // Continue the radial axis/hub route below.
        }else return;
    }
    if(returnGapWork_.active&&returnGapWork_.washing){ContinueReturnGapMachining(input);return;}
    if(EffectiveFlushRouteMode()==2U){
        feedback_.flushPathStationMm=flushPathLegEnd_;
        if(flushRouteIndex_==0U){
            if(feedback_.flushPathStationMm==flushPathTarget_){
                if(PreviousFlushPlanned()&&!previousFlush_.rejoined){(void)StartPreviousFlush();return;}
                flushRouteIndex_=1U;
            }
            (void)StartFlushPathLeg(flushRouteIndex_==0U);return;
        }
        if(feedback_.flushPathStationMm!=feedback_.flushAnchorStationMm){(void)StartFlushPathLeg(false);return;}
        settleAction_=SettleAction::RestoreAfterFlush;ContinueAfterSettle(input);return;
    }
    if(EffectiveFlushRouteMode()<=1U){
        if(flushRouteIndex_==0U){flushRouteIndex_=1U;(void)StartFlushLine(savedAnchor_,Phase::FlushReturn);return;}
        settleAction_=SettleAction::RestoreAfterFlush;ContinueAfterSettle(input);return;
    }
    // Route 0 anchor->waypoint, 1 waypoint->top, 2 top->waypoint,
    // 3 waypoint->anchor. Exact coincident points require no invented motion.
    while(++flushRouteIndex_<4U){
        if(flushRouteIndex_==2U&&PreviousFlushPlanned()&&!previousFlush_.rejoined){
            (void)StartPreviousFlush();return;
        }
        const Point8& endpoint=flushRouteIndex_==1U?flushTop_:flushRouteIndex_==2U?flushWaypoint_:savedAnchor_;
        if(endpoint==output_.commandMCS)continue;
        const auto phase=flushRouteIndex_==1U?Phase::FlushLift:
            flushRouteIndex_==2U?Phase::FlushReturn:Phase::FlushFromCenter;
        (void)StartFlushLine(endpoint,phase);return;
    }
    settleAction_=SettleAction::RestoreAfterFlush;ContinueAfterSettle(input);
}
inline void Cycle::HoldDuringFlush(const Input& input) noexcept
{
    if(request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){BeginPrimitiveHold(input);return;}
    const bool checkpoint=feedback_.flushCheckpointSaved;
    const auto phase=feedback_.phase;
    feedback_.flushAbandonedSequence=feedback_.flushRequestSequence;
    feedback_.flushActive=false;feedback_.holdSequence=input.holdSequence;feedback_.holdActive=true;
    if(!checkpoint)
    {
        // Still on the nominal path. Continue the already established brake
        // to its real stop, then capture the same checkpoint ordinary HOLD uses.
        if(phase==Phase::FlushBrake)
        {feedback_.phase=Phase::HoldBrake;RefreshOutput();}
        else SaveHoldAnchor(input);
    }
    else
    {
        // The current line is only the flush excursion. Never replace the
        // saved nominal Leg/anchor with this line when cancelling the flush.
        if(leg_.speed!=0.0)(void)StartBrake(Phase::FlushHoldBrake);
        else StartSettle(Phase::HoldSettle,SettleAction::HoldCenter,input);
    }
}
inline bool Cycle::CanEnterGapHistory() const noexcept
{
    if(!gap_.enabled||!gap_.crossLegRetreatEnabled||feedback_.gapHistoryActive||
       !previousLegValid_||leg_.speed!=0.0||leg_.position!=0.0||
       previousLeg_.speed!=0.0||previousLeg_.position!=previousLeg_.length||
       previousLeg_.end!=leg_.start||output_.commandMCS!=leg_.start)return false;
    if(feedback_.previousParentHistoryReady)
        return EffectiveFlushRouteMode()==2U&&feedback_.nominalPhase==Phase::InitialDepth&&
            request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere;
    return PreviousLegJoinsNominal(leg_);
}
// Use the same predecessor identity to admit an excursion and to wash while
// the forward cursor is parked. A new inspection stage can reset the layer to zero.
inline bool Cycle::PreviousLegJoinsNominal(const Leg& nominal) const noexcept
{
    const auto& geometry=request_.geometry;
    // The end of an inward spoke is the hub. Reversing that completed
    // return under negative GAP would feed outward on a different arm.
    if(radialWork_.mode&&(previousPhase_==Phase::ContourFinish||previousPhase_==Phase::ContourNominal)){
        // An inward cutting leg starts at a turnaround. Do not feed through
        // that rim or from a shared pole into a different meridian under GAP.
        if(radialWork_.topDown){
            if(previousPhase_!=Phase::ContourNominal||!radialWork_.AxialNominal(previousLayer_))return false;
        }else if(!radialWork_.Cutting(previousPhase_,previousLayer_))return false;
    }
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)
        return feedback_.nominalPhase==Phase::Orbit&&previousPhase_==Phase::InitialDepth&&
            previousLayer_==0U&&nominal.growth&&nominal.growthFrom==0.0&&nominal.start==geometry.endMCS;
    const bool firstPerimeterPiece=feedback_.layerIndex==0U&&
        (feedback_.nominalPhase==Phase::Orbit||feedback_.nominalPhase==Phase::ContourFinish);
    const bool directSeam=firstPerimeterPiece&&NCG76SphereRuntimeGeometry::HasJoinedBottomContour(geometry);
    if(directSeam){
        // NextNominal saved the actually completed predecessor. At the first
        // rim entry this is the last outward segment, never the removed spoke.
        if(!previousInspectionLap_&&previousPhase_==Phase::ContourNominal)
            return previousLayer_+1U==Detail::NominalWorkEndIndex(geometry)&&!previousLeg_.circle;
        // After the next turn begins, the preceding polygon/sector piece
        // ends at this same seam. Complete circles get the arc proof below.
        if(previousInspectionLap_&&feedback_.nominalPhase==Phase::ContourFinish&&previousPhase_==Phase::ContourFinish)
            return previousLayer_+1U==NCG76OrbitContour::FinishLegCount(geometry);
    }
    if(previousLeg_.circle&&!NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)){
        // A new P11 inspection lap can directly follow one acknowledged full
        // circle. Its only predecessor at the seam is that same rim, ending
        // at the new lap's exact start. Other full circles keep their fence.
        return previousInspectionLap_&&(directSeam||(orbitInspection_.active&&orbitInspection_.circleOpen))&&
            previousPhase_==Phase::Orbit&&feedback_.nominalPhase==Phase::Orbit&&
            previousLayer_==feedback_.layerIndex&&nominal.circle&&
            previousLeg_.circleLayer==nominal.circleLayer&&previousLeg_.center==nominal.center&&
            previousLeg_.start==nominal.start&&previousLeg_.end==nominal.end&&
            previousLeg_.length==nominal.length&&previousLeg_.circleStartAngle==nominal.circleStartAngle&&
            previousLeg_.circleEndAngle==nominal.circleEndAngle;
    }
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
       feedback_.nominalPhase==Phase::ContourNominal)
        return feedback_.layerIndex>0U&&feedback_.layerIndex<Detail::NominalWorkEndIndex(request_.geometry)&&
            previousPhase_==Phase::ContourNominal&&previousLayer_+1U==feedback_.layerIndex;
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
       feedback_.nominalPhase==Phase::CircleEntry)
        return feedback_.layerIndex==0U&&previousPhase_==Phase::ContourNominal&&previousLayer_==Detail::NominalWorkEndIndex(request_.geometry);
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
       feedback_.nominalPhase==Phase::ContourFinish)
        return NCG76OrbitContour::IsStraightSideContour(request_.geometry)&&
            feedback_.layerIndex<NCG76OrbitContour::FinishLegCount(request_.geometry)&&
            (feedback_.layerIndex==0U?(previousPhase_==Phase::CircleEntry&&previousLayer_==0U):
                previousPhase_==Phase::ContourFinish&&previousLayer_+1U==feedback_.layerIndex);
    if(feedback_.nominalPhase==Phase::Orbit){
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)&&previousLayer_==feedback_.layerIndex&&
           previousPhase_==Phase::Orbit)
            return nominal.boundaryPiece!=NCG76SphereRetreat::NoPiece&&
                previousLeg_.boundaryPiece!=NCG76SphereRetreat::NoPiece&&previousLeg_.boundaryPiece+1U==nominal.boundaryPiece;
        return previousPhase_==Phase::CircleEntry&&previousLayer_==feedback_.layerIndex;
    }
    if(feedback_.nominalPhase==Phase::CircleEntry)
        return feedback_.layerIndex==0U?
            previousPhase_==Phase::InitialRetreat&&previousLayer_==0U:
            previousPhase_==Phase::AdvanceCenter&&previousLayer_+1U==feedback_.layerIndex;
    return false;
}
inline bool Cycle::SeedPreviousPrimitive(const NCG76SphereRuntimeGeometry::Geometry& geometry) noexcept
{
    using K=NCG76SphereRuntimeGeometry::Kind;
    if(!gap_.enabled||!gap_.crossLegRetreatEnabled||EffectiveFlushRouteMode()!=2U||
       (request_.geometry.kind!=K::Line&&request_.geometry.kind!=K::Arc)||
       !Detail::Positive(request_.geometry.travelMm)||
       (geometry.kind!=K::Line&&geometry.kind!=K::Arc)||!Detail::Positive(geometry.travelMm)||
       !NCG76SphereRuntimeGeometry::Valid(geometry)||
       !SameNCTranslationSnapshot(geometry.frame.translation,request_.geometry.frame.translation)||
       std::memcmp(geometry.endMCS.data(),request_.geometry.startMCS.data(),sizeof(Point8))!=0)return false;
    for(unsigned a=0U;a<8U;++a){
        if(!std::isfinite(geometry.boundsMinMCS[a])||!std::isfinite(geometry.boundsMaxMCS[a])||
           geometry.boundsMinMCS[a]>geometry.boundsMaxMCS[a]||
           ((request_.travelMask&(1U<<a))&&
               (geometry.boundsMinMCS[a]<request_.travelMin[a]||geometry.boundsMaxMCS[a]>request_.travelMax[a])))return false;
        if(a>=3U&&geometry.kind!=K::Line&&
           std::memcmp(&geometry.startMCS[a],&request_.geometry.startMCS[a],sizeof(double))!=0)return false;
    }
    previousPrimitive_=geometry;previousLeg_=Leg{};
    auto& prior=previousLeg_;prior.start=geometry.startMCS;prior.end=geometry.endMCS;
    prior.center=geometry.startMCS;prior.length=prior.position=geometry.travelMm;
    const double nominalFeed=request_.parameterFeeds&&request_.nominalFeedCapMmMin>0.0?
        (std::min)(request_.feedMmMin,request_.nominalFeedCapMmMin):request_.feedMmMin;
    prior.speedLimit=(std::min)((std::min)(nominalFeed,geometry.feedMmMin)/60.0,request_.velocityCapMmS);
    if(geometry.kind==K::Arc){
        prior.circle=true;prior.circleEndAngle=geometry.arcSweepRad;
        for(unsigned a=0U;a<3U;++a)prior.center[a]=geometry.arcCenterMCS[a];
        const double normalBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        prior.acceleration=prior.deceleration=normalBudget;
        prior.speedLimit=(std::min)(prior.speedLimit,Detail::ArcCurvatureSpeed(geometry,geometry.radiusMm,normalBudget));
    }else{
        prior.direction=geometry.axis;
        prior.acceleration=request_.accelerationMmS2;prior.deceleration=request_.decelerationMmS2;
    }
    if(!LimitNativeLine(prior,&geometry)||!Detail::Positive(prior.speedLimit)||!Detail::Positive(prior.acceleration)||!Detail::Positive(prior.deceleration))return false;
    previousPhase_=Phase::InitialDepth;previousLayer_=0U;previousLegValid_=true;
    feedback_.previousParentHistoryReady=true;return true;
}
inline void Cycle::BeginGapHistory(const Input& input) noexcept
{
    if(!CanEnterGapHistory())return;
    historyNominalLeg_=leg_;feedback_.gapHistoryActive=true;
    StartSettle(Phase::GapHistorySettle,SettleAction::EnterGapHistory,input);
}
inline void Cycle::ContinueAfterSettle(const Input& input) noexcept
{
    switch(settleAction_)
    {
    case SettleAction::BeginNominal:
        feedback_.phase=feedback_.nominalPhase;RefreshOutput();break;
    case SettleAction::RecoveryContinue:ContinueRecovery(input);break;
    case SettleAction::NextNominal:NextNominal(input);break;
    case SettleAction::FinishCheck:CheckFinishEndpoint(input);break;
    case SettleAction::TimeCheck:
        if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)CompleteContourWithAdditional(input);
        else CompleteSphereWithAdditional(input);break;
    case SettleAction::TimeLimitFault:Fail(Fault::TimeLimit,false);break;
    case SettleAction::TimedStop:ContinueTimedStop(input);break;
    case SettleAction::TimedHistoryRestored:
        if(!machiningTime_.historyReturn||!feedback_.gapHistoryActive||
           output_.commandMCS!=historyNominalLeg_.start||historyNominalLeg_.position!=0.0)
        {Fail(Fault::Numeric);break;}
        leg_=historyNominalLeg_;leg_.speed=leg_.accelerationNow=0.0;
        feedback_.gapHistoryActive=false;previousPrimitiveLegActive_=false;
        machiningTime_.historyReturn=false;
        BeginTimeLimitStop(input);break;
    case SettleAction::TimedComplete:CompleteTimed(input);break;
    case SettleAction::HoldCenter:(void)StartLine(savedCenter_,Phase::HoldToCenter,request_.returnFeedMmMin);break;
    case SettleAction::HoldStart:(void)StartLine(request_.geometry.startMCS,Phase::HoldToStart,request_.returnFeedMmMin);break;
    case SettleAction::Held:
        feedback_.phase=Phase::HeldAtStart;heldStartFloor_=input.startSequence;RefreshOutput();break;
    case SettleAction::ResumeCenter:(void)StartLine(savedCenter_,Phase::ResumeToCenter,request_.returnFeedMmMin);break;
    case SettleAction::ResumeAnchor:(void)StartLine(savedAnchor_,Phase::ResumeToAnchor,request_.returnFeedMmMin);break;
    case SettleAction::RestorePrimitivePause:
        if(!primitivePaused_||(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&!machiningTime_.totalExpired))
        {Fail(Fault::Numeric);break;}
        feedback_.holdActive=false;primitivePaused_=false;
        if(Detail::IsSettling(primitivePausedPhase_)){
            StartSettle(primitivePausedPhase_,primitivePausedAction_,input);break;
        }
        if(machiningTime_.totalExpired&&primitivePausedPhase_==Phase::TimeLimitBrake){
            StartSettle(Phase::TimeLimitSettle,SettleAction::TimedStop,input);break;
        }
        if(primitivePausedPhase_==Phase::FlushBrake){
            StartSettle(Phase::FlushSettle,SettleAction::CaptureFlush,input);break;
        }
        if(!StartProfile(leg_)){Fail(Fault::Numeric);break;}
        feedback_.phase=primitivePausedPhase_;
        if(Detail::IsFlushMotionPhase(primitivePausedPhase_)&&!ConfigureFlushProfile(primitivePausedPhase_))break;
        RefreshOutput();break;
    case SettleAction::RestoreNominal:
        leg_=savedLeg_;leg_.speed=0.0;leg_.accelerationNow=0.0;
        if(!StartProfile(leg_)) {Fail(Fault::Numeric);break;}
        output_.commandMCS=savedAnchor_;
        if(savedPhase_!=Phase::GapHistory)feedback_.nominalPhase=savedPhase_;
        feedback_.holdActive=false;
        feedback_.flushCheckpointSaved=false;
        feedback_.phase=savedPhase_;RefreshOutput();break;
    case SettleAction::Complete:feedback_.phase=Phase::Complete;RefreshOutput();break;
    case SettleAction::Fault:Fail(Fault::RepeatedHold,false);break;
    case SettleAction::CaptureFlush:CaptureFlush(input);break;
    case SettleAction::FlushReturn:(void)StartLine(savedAnchor_,Phase::FlushReturn,flush_.feedMmMin);break;
    case SettleAction::NextFlushLeg:NextFlushLeg(input);break;
    case SettleAction::ReturnGapContinue:ContinueReturnGapMachining(input);break;
    case SettleAction::ReturnGapPrevious:ContinueReturnGapPrevious(input);break;
    case SettleAction::RestoreAfterFlush:
        if((finish_.forcedFlush&&feedback_.finishForcedCompletedCount==(std::numeric_limits<std::uint64_t>::max)())||
           (!finish_.forcedFlush&&feedback_.flushCount==(std::numeric_limits<unsigned>::max)())) {Fail(Fault::Numeric);break;}
        if(feedback_.gapHistoryActive&&(output_.commandMCS!=savedAnchor_||
           savedLeg_.end!=historyNominalLeg_.start)){Fail(Fault::Numeric);break;}
        leg_=savedLeg_;leg_.speed=0.0;leg_.accelerationNow=0.0;
        if(!StartProfile(leg_)) {Fail(Fault::Numeric);break;}
        output_.commandMCS=savedAnchor_;
        if(feedback_.gapHistoryActive)feedback_.phase=Phase::GapHistory;
        else feedback_.phase=feedback_.nominalPhase=savedPhase_;
        feedback_.flushActive=false;feedback_.flushCheckpointSaved=false;
        returnGapLatched_=historyReturnContact_=false;
        feedback_.flushOrigin=static_cast<std::uint8_t>(FlushOrigin::None);
        if(finish_.forcedFlush){
            finish_.forcedFlush=false;finish_.returnedPending=true;++feedback_.finishForcedCompletedCount;
            feedback_.finishPhase=static_cast<std::uint8_t>(machiningTime_.totalExpired?FinishPhase::StoppedByTime:FinishPhase::Recheck);
            if(machiningTime_.totalExpired){finish_.returnedPending=false;BeginTimeLimitStop(input);break;}
            StartSettle(Phase::Settle,SettleAction::FinishCheck,input);break;
        }
        feedback_.flushCompletedSequence=feedback_.flushRequestSequence;++feedback_.flushCount;
        if(machiningTime_.totalExpired){BeginTimeLimitStop(input);break;}
        RefreshOutput();break;
    case SettleAction::EnterGapHistory:
        if(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin)) {Fail(Fault::SourceLost);break;}
        if(input.signedGapSpeedMmMin>=0.0)
        {
            feedback_.gapHistoryActive=false;feedback_.phase=feedback_.nominalPhase;RefreshOutput();break;
        }
        if(feedback_.historyBoundarySequence==(std::numeric_limits<std::uint64_t>::max)()) {Fail(Fault::Numeric);break;}
        ++feedback_.historyBoundarySequence;leg_=previousLeg_;
        previousPrimitiveLegActive_=feedback_.previousParentHistoryReady;
        leg_.speed=leg_.accelerationNow=0.0;feedback_.phase=Phase::GapHistory;
        if(!EvaluateLeg()) {Fail(Fault::Numeric);break;}
        RefreshOutput();break;
    case SettleAction::RestoreGapHistory:
        if(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin)) {Fail(Fault::SourceLost);break;}
        if(input.signedGapSpeedMmMin<=0.0)
        {feedback_.phase=Phase::GapHistory;RefreshOutput();break;}
        if(feedback_.historyReturnSequence==(std::numeric_limits<std::uint64_t>::max)()) {Fail(Fault::Numeric);break;}
        ++feedback_.historyReturnSequence;leg_=historyNominalLeg_;
        previousPrimitiveLegActive_=false;
        leg_.speed=leg_.accelerationNow=0.0;output_.commandMCS=leg_.start;
        feedback_.gapHistoryActive=false;feedback_.phase=feedback_.nominalPhase;RefreshOutput();break;
    }
}
inline bool Cycle::Begin(const Request& request,const Input& input,const FlushConfig* flush,const GapConfig* gap) noexcept
{
    if(output_.active)return false;
    const Request frozen=request;
    const FlushConfig frozenFlush=flush?*flush:FlushConfig{};
    const GapConfig frozenGap=gap?*gap:GapConfig{};
    // A caller must supply its retained external geometry, never a reference
    // into this object that Reset is about to reconstruct in place.
    if(frozenGap.previousPrimitive&&NCG76SphereRuntimeGeometry::Detail::Overlap(
        this,sizeof(*this),frozenGap.previousPrimitive,sizeof(*frozenGap.previousPrimitive)))return false;
    Reset();initialized_=true;request_=frozen;flush_=frozenFlush;gap_=frozenGap;
    gap_.previousPrimitive=nullptr;
    feedback_.session=frozen.session;feedback_.tick=input.tick;feedback_.gapMotionEnabled=frozenGap.enabled;
    feedback_.retreatMode=frozen.retreatMode;
    if(Detail::Finite(frozen.geometry.startMCS))output_.commandMCS=frozen.geometry.startMCS;
    if((frozenGap.crossLegRetreatEnabled&&!frozenGap.enabled)||
       (frozenGap.completedFlushOffset!=0ULL&&(!frozenGap.enabled||
            (frozen.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere||
             frozen.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)))||
       frozenGap.completedFlushOffset>(std::numeric_limits<std::uint64_t>::max)()-
            static_cast<std::uint64_t>((std::numeric_limits<unsigned>::max)())-1ULL||
       ((frozen.additionalUs||frozen.orbitInspectionRounds)&&(!frozenGap.enabled||frozen.geometry.travelMm<=0.0))||
       ((frozen.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour||IsPhysicalOrbit(frozen))&&
           (!frozenGap.enabled||(input.gapValid&&!std::isfinite(input.signedGapSpeedMmMin))))||
       !ValidateFlushConfig(frozen,frozenFlush) ||
       !input.tick || !input.nowUs || !input.physicalSequence ||
       !Detail::Finite(input.actualMCS)) {Fail(Fault::InvalidRequest,false);return false;}
    if(frozen.additionalUs||frozen.orbitInspectionRounds)
        NCG76SphereRuntimeGeometry::SelectJoinedBottomContour(request_.geometry,frozen.retreatMode);
    radialWork_.Bind(request_.geometry,request_.ballTopDown);
    if(radialWork_.mode&&!NCG76OrbitContour::IsBallRadial(request_.geometry)&&
       NCG76OrbitContour::FinishEnabled(request_.geometry)&&!NCG76SphereRuntimeGeometry::HasJoinedBottomContour(request_.geometry))
    {Fail(Fault::InvalidRequest,false);return false;}
    if(frozenGap.previousPrimitive&&!SeedPreviousPrimitive(*frozenGap.previousPrimitive))
        {Fail(Fault::InvalidRequest,false);return false;}
    if(input.cancel){Fail(Fault::Cancelled,false);return false;}
    if(!input.sourceValid){Fail(Fault::SourceLost);return false;}
    if(!input.pdoValid){Fail(Fault::PdoLost);return false;}
    if(!input.powerInhibited){Fail(Fault::PowerNotInhibited);return false;}
    if(!InsideTravel(input.actualMCS) || !AtCommand(input.actualMCS)) {Fail(Fault::TravelLimit,false);return false;}
    lastTick_=input.tick;lastNowUs_=input.nowUs;lastPhysical_=input.physicalSequence;
    lastHold_=input.holdSequence;lastStart_=input.startSequence;lastHoldLevel_=input.hold;
    if(!StartNominal(Phase::InitialDepth))return false;
    if(frozen.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&frozen.geometry.travelMm==0.0){
        StartSettle(Phase::Settle,SettleAction::Complete,input);
        if(input.hold)BeginHold(input);
    }else if(input.hold&&(IsPhysicalOrbit(request_)||LayeredSphereWash())){
        // Before optional route configuration, only a proved stop is available.
        StartSettle(Phase::Settle,SettleAction::BeginNominal,input);
        recovery_.enabled=true;
        if(!BeginRecoveryHold(input))return false;
    }else if(input.hold)BeginHold(input);
    else StartSettle(Phase::Settle,SettleAction::BeginNominal,input);
    return !output_.faulted;
}
// Only the RT transport owner may use this bounded, stopped requalification.
// Geometry, E5/flush ordinals and user machining timers never advance here.
inline bool Cycle::CanQuarantinePhysicalLine() const noexcept
{
    // The prior active session owns the entire checkpoint, including nested
    // return washes, HOLD detours, finish verification and H/L accounting.
    // Quarantine just freezes this checkpoint. It never advances any phase.
    return initialized_ && output_.active && !output_.faulted && !output_.complete &&
        request_.physicalZManual && (request_.parameterFeeds || IsPhysicalOrbit(request_)) &&
        gap_.enabled && feedback_.fault==Fault::None &&
        feedback_.phase!=Phase::FaultBrake && feedback_.phase!=Phase::FaultSettle &&
        std::isfinite(leg_.speed) && std::isfinite(leg_.position) && std::isfinite(leg_.length) &&
        leg_.position>=0.0 && leg_.position<=leg_.length;
}
// Read-only watchdog check for every quarantined callback. Repeated reads do
// not accumulate elapsed time; Requalify remains the sole baseline mutation.
inline bool Cycle::CanRemainTransportPaused(std::uint64_t nowUs,EDM88::SpindleRecoveryDwell spindleDwell) const noexcept
{
    if (!CanQuarantinePhysicalLine() || !lastNowUs_ || nowUs < lastNowUs_ ||
        !std::isfinite(elapsed_) || elapsed_ < 0.0 || !spindleDwell.Matches(request_.session) ||
        (spindleDwell.Us()&&(!request_.concurrentSpindleMask||spindleDwell.Us()>nowUs-lastNowUs_)))return false;
    const double unqualifiedSeconds=static_cast<double>(nowUs-lastNowUs_-spindleDwell.Us())*1e-6;
    const double pauseSeconds=static_cast<double>(nowUs-lastNowUs_)*1e-6;
    const double elapsed=elapsed_+pauseSeconds;
    return std::isfinite(elapsed) && elapsed<=request_.maximumCycleSeconds &&
        (!Detail::IsSettling(feedback_.phase) || settleElapsed_+unqualifiedSeconds<=request_.settleTimeoutSeconds);
}
inline bool Cycle::TransportStopReference(const Point8& actual,Point8& reference,double& position,
    bool allowAdvance) const noexcept
{
    reference=output_.commandMCS;
    position=leg_.position;
    if(!CanQuarantinePhysicalLine()||!InsideTravel(actual))return false;
    if(AtCommand(actual))return true;
    // A zero-speed fence can stop just ahead of the last command on an
    // outward B2 flush. Adopt only a small, proved advance along this leg.
    // Never infer a path across a junction, past the leg end, or in reverse.
    constexpr double MaximumAdvanceMm=0.05;
    const auto phase=feedback_.phase;
    const bool retainedPath=phase==Phase::FlushPathRetreat&&EffectiveFlushRouteMode()==2U;
    const bool radialCenter=request_.retreatMode==2U&&NCG76SphereRetreat::UsesRadialClearance(request_.geometry)&&
        (phase==Phase::FlushToCenter||phase==Phase::FlushLift);
    if(!allowAdvance||(!retainedPath&&!radialCenter)||!feedback_.flushActive||
       !feedback_.flushCheckpointSaved||leg_.circle||
       !Detail::Positive(leg_.length))return false;
    Point8 candidate=reference;
    double projected=position;
    if(leg_.growth){
        // Fit only the short, forward, already issued stroke. A bound on
        // tangent rotation prevents selecting another branch of the spiral.
        const auto& geometry=ActiveLegGeometry();
        const bool polygon=leg_.polygonGrowth.length>0.0;
        const double curvatureBound=polygon?leg_.polygonGrowth.curvatureBound:
            ContinuousCurveCurvatureBound(geometry,leg_.growthLayer);
        if(!std::isfinite(curvatureBound)||curvatureBound<0.0||(!polygon&&curvatureBound==0.0))return false;
        for(unsigned pass=0U;pass<4U;++pass){
            Point3 tangent{},curvature{};
            if(!EvaluateGrowthLeg(geometry,leg_,projected,candidate,tangent,curvature))return false;
            double along=0.0;
            for(unsigned axis=0U;axis<3U;++axis)along+=(actual[axis]-candidate[axis])*tangent[axis];
            if(!std::isfinite(along))return false;
            projected+=along;
            const double advance=projected-leg_.position;
            if(!Detail::Positive(advance)||advance>MaximumAdvanceMm||projected>=leg_.length||
               advance*curvatureBound>0.5)return false;
        }
        Point3 tangent{},curvature{};
        if(!EvaluateGrowthLeg(geometry,leg_,projected,candidate,tangent,curvature))return false;
    }else{
        Native6 ratio{};
        if(!NativeRatio(leg_,ratio)||ratio[3]!=0.0||ratio[4]!=0.0||ratio[5]!=0.0)return false;
        projected=0.0;
        for(unsigned a=0U;a<3U;++a)projected+=(actual[a]-leg_.start[a])*ratio[a];
        const double advance=projected-leg_.position;
        if(!Detail::Positive(advance)||advance>MaximumAdvanceMm||projected>=leg_.length)return false;
        candidate=leg_.start;
        for(unsigned a=0U;a<3U;++a)candidate[a]+=projected*ratio[a];
    }
    if(!InsideTravel(candidate))return false;
    const auto& identity=request_.geometry.frame.translation.axisIdentity;
    for(unsigned a=0U;a<6U;++a){
        const double tolerance=identity.nativeUnit[a]==1U?request_.positionToleranceMm:request_.rotaryToleranceDeg;
        if(identity.exists[a]&&std::fabs(actual[a]-candidate[a])>tolerance)return false;
    }
    position=projected;
    reference=candidate;
    return true;
}
inline bool Cycle::RequalifyPhysicalLine(const Input& fresh,std::uint64_t maxTransportGapUs,
    bool allowAdvance,EDM88::SpindleRecoveryDwell spindleDwell) noexcept
{
    if (!maxTransportGapUs || maxTransportGapUs > 5000000ULL || !CanQuarantinePhysicalLine() || !fresh.sourceValid || !fresh.pdoValid ||
        !fresh.powerInhibited || fresh.cancel || (fresh.hold && !lastHoldLevel_) ||
        fresh.holdSequence != lastHold_ || fresh.startSequence != lastStart_ ||
        !fresh.physicalSettled || !fresh.zeroFinalSend || fresh.tick <= lastTick_ ||
        fresh.zeroSendTick != fresh.tick - 1ULL || fresh.zeroSendTick <= lastTick_ ||
        fresh.nowUs <= lastNowUs_ ||
        fresh.nowUs - lastNowUs_ > maxTransportGapUs+spindleDwell.Us() || fresh.physicalSequence <= lastPhysical_) return false;
    Point8 reference{};
    double stoppedPosition=0.0;
    if(!TransportStopReference(fresh.actualMCS,reference,stoppedPosition,allowAdvance))return false;
    // Preserve the absolute cycle watchdog even though no path/work progress is credited.
    if (!CanRemainTransportPaused(fresh.nowUs,spindleDwell) ||
        (returnGapAwaitingSend_ && fresh.tick==(std::numeric_limits<std::uint64_t>::max)())) return false;
    const double pauseSeconds=static_cast<double>(fresh.nowUs-lastNowUs_)*1e-6;
    const auto phase=feedback_.phase;
    if (phase==Phase::FlushBrake) {
        StartSettle(Phase::FlushSettle,SettleAction::CaptureFlush,fresh);
    } else if (Detail::IsSettling(phase)) {
        // The action and absolute timeout survive; adjacent standstill proof starts anew.
        settleElapsed_+=static_cast<double>(fresh.nowUs-lastNowUs_-spindleDwell.Us())*1e-6;
        settleTick_=fresh.tick; settlePhysical_=fresh.physicalSequence;
        settledSamples_=0U; settleProvedSeconds_=0.0;
    } else if (phase==Phase::RecoveryBrake || phase==Phase::HoldBrake || phase==Phase::ResumeBrake ||
               phase==Phase::FlushHoldBrake || phase==Phase::TimeLimitBrake) {
        // The axes have already stopped at the frozen cursor. On the next
        // normal tick the existing brake handler captures that very point.
        leg_.stopPosition=leg_.position;
        leg_.stopTime=leg_.stopElapsed=0.0;
    } else if (!IsHeldPhase(phase)) {
        // Rebuild the remaining scalar profile from rest. Its original line,
        // arc, direction, excursion endpoint and saved parents stay intact.
        leg_.position=stoppedPosition;
        output_.commandMCS=reference;
        if (!StartProfile(leg_)) return false;
        if (Detail::IsFlushMotionPhase(phase) && !returnGapLatched_ &&
            !ConfigureFlushProfile(phase)) return false;
    }
    // The distance traveled by the last proposed machining image has no
    // adjacent voltage proof across the miss. Retain every earlier scored span.
    orbitInspection_.lastStationValid=false;
    // The missing exchange broke the contiguous short-at-start dwell.
    // A new proved short at this boundary must establish its own interval.
    ClearShortRetreatBoundary();
    // A quarantine zero is never the final process image that accepts a handoff.
    // The first ordinary recomputed GAP image must be serialized and accepted.
    if (returnGapAwaitingSend_) returnGapHandoffTick_=fresh.tick+1ULL;
    elapsed_+=pauseSeconds;
    lastTick_ = fresh.tick; lastNowUs_ = fresh.nowUs; lastPhysical_ = fresh.physicalSequence;
    // The confirmed zero retires both directions of the frozen GAP demand.
    // Progress and all flush/finish ledgers stay untouched.
    leg_.speed = leg_.accelerationNow = 0.0;
    output_.velocityNative.fill(0.0); output_.accelerationNative.fill(0.0);
    feedback_.tick = fresh.tick; feedback_.gapApplied = false;
    RefreshOutput();
    // This proof callback sends zero. The next machining tick uses the fresh GAP demand.
    output_.zeroDemand = true;
    return output_.active && !output_.faulted;
}
inline Output Cycle::Step(const Input& input) noexcept
{
    if(!initialized_ || !output_.active)return output_;
    feedback_.tick=input.tick;feedback_.gapApplied=false;
    if(input.cancel){Fail(Fault::Cancelled,false);return output_;}
    if(!input.sourceValid){Fail(Fault::SourceLost);return output_;}
    if(!input.pdoValid){Fail(Fault::PdoLost);return output_;}
    if(!input.powerInhibited){Fail(Fault::PowerNotInhibited);return output_;}
    const auto clockReasons=Detail::ClassifyClockFault(lastTick_,lastNowUs_,input,
        request_.minimumTickUs,request_.maximumTickUs);
    if(clockReasons==IntervalTooLong&&RequalifyLateHeldClock(input))return output_;
    const bool physicalDelay=clockReasons==IntervalTooLong&&request_.physicalZManual&&
        !feedback_.holdActive&&!feedback_.held&&
        input.physicalSequence==input.tick&&input.physicalSequence>lastPhysical_&&
        input.physicalSequence-lastPhysical_==1ULL;
    if(clockReasons&&!physicalDelay)
    {
        if(!feedback_.clockFault.valid) {
            auto& evidence=feedback_.clockFault;
            evidence.previousTick=lastTick_;evidence.currentTick=input.tick;
            evidence.previousNowUs=lastNowUs_;evidence.currentNowUs=input.nowUs;
            evidence.previousPhysicalSequence=lastPhysical_;
            evidence.currentPhysicalSequence=input.physicalSequence;
            evidence.minimumTickUs=request_.minimumTickUs;
            evidence.maximumTickUs=request_.maximumTickUs;
            evidence.reasonBits=clockReasons;
            evidence.deltaValid=input.nowUs>lastNowUs_;
            evidence.deltaUs=evidence.deltaValid?input.nowUs-lastNowUs_:0ULL;
            evidence.valid=true;
        }
        Fail(Fault::Clock);return output_;
    }
    if(input.physicalSequence<=lastPhysical_){Fail(Fault::PhysicalSequence);return output_;}
    if(input.holdSequence<lastHold_ || input.startSequence<lastStart_){Fail(Fault::IntentSequence);return output_;}
    if(!InsideTravel(input.actualMCS)){Fail(Fault::TravelLimit);return output_;}
    const auto deltaUs=input.nowUs-lastNowUs_;
    // One delayed callback is one proved sample. Do not catch up interpolation
    // or standstill credit with a long step using a single PDO/GAP sample.
    const auto stepUs=(std::min)(deltaUs,request_.maximumTickUs);
    const double dt=static_cast<double>(stepUs)*1e-6;
    const double elapsedDt=static_cast<double>(deltaUs)*1e-6;
    const bool holdEdge=(input.hold && !lastHoldLevel_) || input.holdSequence>lastHold_;
    if(holdEdge||input.hold)ClearShortRetreatBoundary();
    lastTick_=input.tick;lastNowUs_=input.nowUs;lastPhysical_=input.physicalSequence;
    lastHold_=input.holdSequence;lastStart_=input.startSequence;lastHoldLevel_=input.hold;
    elapsed_+=elapsedDt;
    if(!std::isfinite(elapsed_) || elapsed_>request_.maximumCycleSeconds){Fail(Fault::CycleTimeout);return output_;}
    const auto handoffFault=AcknowledgeReturnGapHandoff(input);
    if(handoffFault!=Fault::None){Fail(handoffFault);return output_;}

    // Apply at a fresh ordinary RT boundary, after the previous wash/abandon
    // has released its saved checkpoint. This also precedes finish washes.
    if(pendingFlushFeeds_&&!feedback_.flushActive&&!feedback_.flushCheckpointSaved){
        flush_=pendingFlushConfig_;pendingFlushFeeds_=false;pendingFlushConfig_=FlushConfig{};
    }

    if(!UpdateMachiningTime(input,deltaUs,holdEdge))return output_;
    if(!machiningTime_.totalExpired)ObserveOrbitCompletion(input,holdEdge);
    if(output_.faulted||!output_.active)return output_;

    // Physical G76 always captures its own stopped cursor. With no admitted
    // route configuration it can still hold and resume without an excursion.
    const bool capturesStoppedPath=IsPhysicalOrbit(request_)||LayeredSphereWash();
    if(holdEdge&&capturesStoppedPath)recovery_.enabled=true;
    if((!machiningTime_.totalExpired||capturesStoppedPath)&&recovery_.enabled){
        if(holdEdge&&!recovery_.active&&!feedback_.holdActive){
            if(!BeginRecoveryHold(input)){
                if(capturesStoppedPath&&!output_.faulted)Fail(Fault::HoldCapture);
                return output_;
            }
        }
        if(recovery_.active){StepRecovery(input,dt,elapsedDt,holdEdge);return output_;}
    }

    // A D-finishing return remains interruptible. Reuse the admitted
    // primitive pause-in-place even for sphere geometry; no HOLD chord is
    // allowed to replace the D endpoint or the active flush/history leg.
    if(holdEdge&&machiningTime_.totalExpired)BeginPrimitiveHold(input);
    if(holdEdge&&!machiningTime_.totalExpired)
    {
        feedback_.holdSequence=input.holdSequence;
        if(primitivePaused_)BeginPrimitiveHold(input);
        // Entry has not switched geometry yet. Abandon that request and hold
        // the current forward floor; a later negative input may request again.
        if(feedback_.phase==Phase::GapHistorySettle&&settleAction_==SettleAction::EnterGapHistory)
        {feedback_.gapHistoryActive=false;feedback_.phase=feedback_.nominalPhase;}
        if(feedback_.flushActive)HoldDuringFlush(input);
        else if(!feedback_.holdActive && (Detail::IsNominal(feedback_.phase) || feedback_.phase==Phase::ReturnGapMachining || feedback_.phase==Phase::Settle ||
            feedback_.phase==Phase::GapHistory || feedback_.phase==Phase::GapHistorySettle))
            BeginHold(input);
        else if(feedback_.phase==Phase::HeldAtStart)
            heldStartFloor_=input.startSequence;
        else if(feedback_.holdActive &&
            (feedback_.phase==Phase::ResumeToCenter || feedback_.phase==Phase::ResumeToAnchor ||
             (feedback_.phase==Phase::HoldSettle &&
              (settleAction_==SettleAction::ResumeCenter || settleAction_==SettleAction::ResumeAnchor ||
               settleAction_==SettleAction::RestoreNominal))))
        {
            // Cancel only the resume excursion. savedLeg_/savedAnchor_ remain
            // the original machining checkpoint; SaveHoldAnchor would replace
            // it with this return leg and lose nominal progress.
            if(leg_.speed!=0.0)(void)StartBrake(Phase::ResumeBrake);
            else StartSettle(Phase::HoldSettle,SettleAction::HoldCenter,input);
        }
        // HOLD while already braking/returning to the start is idempotent.
        // The return remains the requested HOLD behavior. On arrival Held
        // captures the latest START floor, so an earlier START cannot resume.
    }
    if(output_.faulted)return output_;
    // The observer's due decision is from the preceding coherent callback.
    // That callback may have finished the last eligible nominal leg already.
    // Consume its pending id at the leg's ordinary endpoint settle too, before
    // advancing the nominal state; a terminal parent can never reopen here.
    if(flush_.enabled && input.flushRequestSequence>flushHighWater_ && !feedback_.flushActive && !returnGapAwaitingSend_ &&
       !feedback_.holdActive && !feedback_.finishActive && !input.hold && !machiningTime_.totalExpired){
        const bool flushBoundary=feedback_.phase==Phase::Settle && settleAction_==SettleAction::NextNominal &&
            MachiningWorkPhase(feedback_.nominalPhase);
        const bool returnWork=feedback_.phase==Phase::ReturnGapMachining&&returnGapWork_.active;
        const bool historyWork=feedback_.phase==Phase::GapHistory||
            (feedback_.phase==Phase::GapHistorySettle&&settleAction_==SettleAction::RestoreGapHistory);
        const bool eligible=feedback_.gapHistoryActive?
            ((historyWork||returnWork)&&SameParentHistoryFlushAvailable(returnWork?savedLeg_:leg_)):
            (MachiningWorkPhase(feedback_.phase)||returnWork||flushBoundary);
        if(eligible){
            if(FlushDistanceAvailable())BeginFlush(input);
            else if(request_.physicalZManual&&EffectiveFlushRouteMode()==2U){
                const auto kind=request_.geometry.kind;
                if(kind==NCG76SphereRuntimeGeometry::Kind::Line||kind==NCG76SphereRuntimeGeometry::Kind::Arc)
                    feedback_.flushHistoryWaitSeen=true;
            }
        }
    }
    if(output_.faulted)return output_;
    const Phase phase=feedback_.phase;
    if(Detail::IsSettling(phase))
    {
        if(Settled(input,dt,elapsedDt))ContinueAfterSettle(input);
    }
    else if(phase==Phase::HeldAtStart)
    {
        // EDM297: arrival tolerance is a settle condition, not a software
        // travel boundary. A held encoder can drift just outside that window
        // while final PDO is zero. Keep the exact original-start reference
        // and let the adapter release its zero clamp so the unchanged PID can
        // reacquire it. This also withdraws held readiness until a completely
        // new physical/zero-send dwell succeeds; the saved nominal checkpoint
        // is never replaced by this stationary correction.
        if(!AtCommand(input.actualMCS))
        {
            if(feedback_.heldRequalificationSequence==(std::numeric_limits<std::uint64_t>::max)())
            {Fail(Fault::Numeric);return output_;}
            ++feedback_.heldRequalificationSequence;
            StartSettle(Phase::HoldSettle,SettleAction::Held,input);
        }
        else if(!input.hold && input.startSequence>heldStartFloor_)
        {
            feedback_.resumeSequence=input.startSequence;
            StartSettle(Phase::HoldSettle,primitivePaused_?SettleAction::RestorePrimitivePause:SettleAction::ResumeCenter,input);
        }
    }
    else if(Detail::IsNominal(phase) || Detail::IsExcursion(phase) || phase==Phase::ReturnGapMachining || phase==Phase::GapHistory || phase==Phase::HoldBrake ||
            phase==Phase::FaultBrake || phase==Phase::ResumeBrake || phase==Phase::FlushBrake || phase==Phase::FlushHoldBrake ||
            phase==Phase::TimeLimitBrake)
    {
        bool finished=false;
        const bool gapStep=gap_.enabled&&(MachiningWorkPhase(phase)||phase==Phase::GapHistory||phase==Phase::ReturnGapMachining)&&
            !feedback_.holdActive&&(!feedback_.flushActive||returnGapAwaitingSend_);
        if(gapStep&&!input.gapValid){Fail(Fault::SourceLost);return output_;}
        const double previousPosition=leg_.position;
        const bool returnGapStep=ReturnGapEligible()&&!feedback_.holdActive;
        // Clearance legs have fixed direction and do not participate in GAP or E5.
        // Use the same discrete stop-distance and acceleration law to follow
        // a changing directional positioning limit on an already moving leg.
        const bool orbitPositioning=IsPhysicalOrbit(request_)&&!gapStep&&
            (Detail::IsFallbackHoldTransit(phase)||phase==Phase::TimedHistoryReturn||phase==Phase::TimedReturnCenter||
             (Detail::IsNominal(phase)&&!feedback_.flushActive&&!feedback_.holdActive));
        const double clearanceFeed=input.orbitPositioningFeedMmMin;
        if(orbitPositioning&&(!input.gapValid||!Detail::Positive(clearanceFeed)||
            clearanceFeed>NCG76Sphere::MaximumNativeFeedMmMin))
        {Fail(Fault::SourceLost);return output_;}
        const bool trackFlushArc=IsPhysicalB2FlushArc();
        const bool advanced=gapStep?(trackFlushArc?AdvanceB2FlushArc(input,dt,input.signedGapSpeedMmMin,finished,true):
            AdvanceGap(dt,input.signedGapSpeedMmMin,finished)):
            orbitPositioning?AdvanceGap(dt,clearanceFeed,finished,false,false):
            returnGapStep?AdvanceReturnGap(input,dt,finished):
            trackFlushArc?AdvanceB2FlushArc(input,dt,leg_.speedLimit*60.0,finished,false):
            AdvanceLeg(dt,phase==Phase::HoldBrake || phase==Phase::FaultBrake || phase==Phase::ResumeBrake ||
                phase==Phase::FlushBrake || phase==Phase::FlushHoldBrake || phase==Phase::TimeLimitBrake,finished);
        if(!advanced){
            if(!output_.faulted)Fail(!gapStep&&!orbitPositioning&&returnGapStep?Fault::ReturnAdvance:Fault::Numeric);
            return output_;
        }
        if(phase==Phase::ReturnGapMachining&&!finished&&!TryReturnGapNominalJoin(input))
        {Fail(Fault::Numeric);return output_;}
        if(!finished&&input.signedGapSpeedMmMin<0.0&&CanReturnGapPrevious()){
            ClearShortRetreatBoundary();
            StartSettle(Phase::FlushSettle,SettleAction::ReturnGapPrevious,input);RefreshOutput();return output_;
        }
        if(gapStep&&phase==Phase::InitialDepth&&!ObserveFinishProgress(previousPosition))return output_;
        if(gapStep&&!finished&&phase!=Phase::GapHistory&&phase!=Phase::ReturnGapMachining&&input.signedGapSpeedMmMin<0.0&&CanEnterGapHistory())
            BeginGapHistory(input);
        // A missing accepted-send receipt may delay this new wash ACK, but
        // must never let its nominal endpoint retire the parent first.
        if(finished&&!returnGapAwaitingSend_)
        {
            if(phase==Phase::ReturnGapMachining)StartSettle(Phase::FlushSettle,SettleAction::ReturnGapContinue,input);
            else if(phase==Phase::GapHistory)StartSettle(Phase::GapHistorySettle,SettleAction::RestoreGapHistory,input);
            else if(phase==Phase::HoldBrake)SaveHoldAnchor(input);
            else if(phase==Phase::FlushHoldBrake&&primitivePaused_)CapturePrimitiveHold(input);
            else if(phase==Phase::ResumeBrake || phase==Phase::FlushHoldBrake)StartSettle(Phase::HoldSettle,SettleAction::HoldCenter,input);
            else if(phase==Phase::FlushBrake)StartSettle(Phase::FlushSettle,SettleAction::CaptureFlush,input);
            else if(phase==Phase::FlushLift||phase==Phase::FlushReturn||phase==Phase::FlushToCenter||
                phase==Phase::FlushFromCenter||phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn)
                StartSettle(Phase::FlushSettle,SettleAction::NextFlushLeg,input);
            else if(phase==Phase::TimeLimitBrake)StartSettle(Phase::TimeLimitSettle,SettleAction::TimedStop,input);
            else if(phase==Phase::TimedHistoryReturn)StartSettle(Phase::TimeLimitSettle,SettleAction::TimedHistoryRestored,input);
            else if(phase==Phase::TimedReturnCenter)StartSettle(Phase::TimeLimitSettle,SettleAction::TimedComplete,input);
            else if(phase==Phase::FaultBrake)StartSettle(Phase::FaultSettle,SettleAction::Fault,input);
            else if(phase==Phase::HoldToCenter)StartSettle(Phase::HoldSettle,SettleAction::HoldStart,input);
            else if(phase==Phase::HoldToStart)StartSettle(Phase::HoldSettle,SettleAction::Held,input);
            else if(phase==Phase::ResumeToCenter)StartSettle(Phase::HoldSettle,SettleAction::ResumeAnchor,input);
            else if(phase==Phase::ResumeToAnchor)StartSettle(Phase::HoldSettle,SettleAction::RestoreNominal,input);
            else StartSettle(Phase::Settle,SettleAction::NextNominal,input);
        }
    }
    else Fail(Fault::Numeric);
    if(!ObserveShortRetreatBoundary(input,stepUs))return output_;
    RefreshOutput();return output_;
}
} // namespace NCG76SphereCycle

#include "NCG76PreviousFlush.h"
#include "NCG76SphereReturnGap.h"
#include "NCG76SphereHoldRecovery.h"
#include "NCG76SphereFinishVerification.h"
#include "NCG76SphereLiveRecipeCompletion.h"
#include "NCG76SphereMachiningTime.h"
