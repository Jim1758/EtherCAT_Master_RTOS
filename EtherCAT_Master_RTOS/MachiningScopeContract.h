#pragma once
#include <cstdint>
#include <cstddef>
#include <type_traits>
namespace EDMGapInput { struct Profile; }
class EtherCatMaster;

// EDM379 v3: telemetry has no motion, output, alarm or discharge authority.
// Windows opens DATA read-only. CONTROL is a separate, bounded observation
// lease; its fields are never read by the servo callback.
namespace MachiningScope379
{
constexpr std::uint32_t DataMagic=0x39504353U, ControlMagic=0x39434353U;
constexpr std::uint32_t Version=3U, Capacity=8192U;
constexpr std::uint64_t LeaseNs=2000000000ULL;
enum : std::uint32_t { Idle=0U, Active=1U, Stopped=2U, LeaseExpired=3U, Rejected=4U };
enum : std::uint32_t { PdoValid=1U, AxisValid=2U, GapValid=4U, TimestampValid=8U, Rotary=16U };
// EDM380 optional extension in the v1 reserved tail. Zero capability means
// unknown; NC RUN is never interpreted as an EDM feed or energized output.
constexpr std::uint64_t ProcessStateCapability=1ULL,EdmDetailsCapability=2ULL,DepthDetailsCapability=4ULL,EncoderCapability=8ULL,
    SynchronizedAxesCapability=16ULL,B4PathCapability=32ULL;
// Optional v3 reserved-tail use: signed CiA402 position actual value, not
// an engineering-unit/compensated or unwrapped motor position. Zero is valid.
constexpr std::uint32_t EncoderValid=1U;
constexpr std::uint32_t DepthValid=1U,RoundActive=2U,PreFlushDepthValid=4U,
    FlushAnchorValid=8U,FlushDetailsValid=16U,ApproachActive=32U,ProgrammedEndValid=64U,
    PositiveFeed=128U,DepthFrozen=256U,DetailFlagsMask=511U;
constexpr std::uint32_t EdmValid=1U,GainRegionValid=2U,E5TimerValid=4U,
    E5Eligible=8U,E5GateLatched=16U,E5GateAllow=32U,E5ShortBlocked=64U,E5Pending=128U,
    EdmSuspended=256U,PeriodicFlushActive=512U,E5Mode1=1024U,FlushPhysicalMotion=2048U,
    CoreForwardEligible=4096U,FlushEnabled=8192U,EdmFlagsMask=16383U;
constexpr std::uint32_t ProcessValid=1U,ProcessSourceMode=0x100U,
    ProcessSourceRt=0x200U,ProcessSourceNc=0x300U,ProcessMaximumAgeUs=100000U;
enum class ProcessPhase : std::uint32_t { Unknown=0U,Idle=1U,Machining=2U,
    FlushBrake=3U,FlushAnchorDwell=4U,FlushOutbound=5U,FlushTopDwell=6U,
    FlushReturning=7U,FlushFinalApproach=8U,FlushReturnDwell=9U,FlushResume=10U,
    ToCenter=11U,CenterDwell=12U,ToAnchor=13U,Held=14U,Stopping=15U,
    Complete=16U,Fault=17U,ReturningToWork=18U,RapidOrJog=19U,Waiting=20U,
    ProgramRun=21U,HoldRetreat=22U,Positioning=23U };
inline ProcessPhase NcProcessPhase(std::uint32_t value) noexcept
{
    switch(value) {case 0U:return ProcessPhase::Waiting;case 1U:case 2U:return ProcessPhase::Idle;
    case 3U:return ProcessPhase::ProgramRun;case 4U:return ProcessPhase::Complete;
    case 5U:return ProcessPhase::Held;case 6U:return ProcessPhase::Stopping;
    case 7U:return ProcessPhase::Fault;default:return ProcessPhase::Unknown;}
}
struct alignas(8) Header
{
    std::uint32_t magic,version,structBytes,headerBytes,recordBytes,capacity;
    std::uint64_t bootId,qpcFrequency;
    std::uint32_t sequence,state;
    std::uint64_t session,ownerToken,writeCount,lastPdoTick;
    std::uint32_t axisIndex,periodTicks;
    std::uint64_t requestId,reserved[20];
};
struct alignas(8) Record
{
    std::uint32_t sequence,flags;
    std::uint64_t session,sampleNumber,pdoTick,sampleQpc,gapSequence,gapQpc;
    std::uint32_t axisIndex,gapAdIndex;
    double commandPosition,actualPosition,lag,commandVelocity,actualVelocity,motorRpm;
    double gapVoltage,gapReferenceVoltage,gapBoardVoltage;
    std::int32_t gapRaw;
    std::uint32_t gapReason,gapSource,processPhase,processFlags,processAgeUs;
    // v2 tail: same-callback RT evidence. Event times share the core's
    // monotonic microsecond clock; they are not the earlier PDO receipt QPC.
    std::int32_t gainRegion;
    std::uint32_t edmFlags;
    std::uint64_t parentSession,curveTick,edmNowUs,e5ElapsedUs,e5TargetUs,e5StartUs,e5DueUs;
    std::uint64_t flushAcceptedUs,flushMotionUs,e5RequestSequence;
    double filteredGapVoltage;
    // v3 tail. Extrema are accumulated on every owner PDO callback, even
    // when scope capture is stopped or decimated. Positions are physical
    // machine Z (mm); penetration is positive along the admitted Z feed.
    // Unsupported sideways/rotary/curved paths have no depth validity.
    std::uint64_t roundId,depthTick;
    std::uint32_t detailFlags,depthAxis;
    double roundStartPosition,roundDeepestPosition,roundDepthMm,preFlushDeepestPosition;
    double flushAnchorPosition,approachRemainingMm,approachDistanceMm;
    double flushSelectedFeedMmMin,flushTargetFeedMmMin,machiningPosition,programmedEndPosition;
    std::uint64_t depthUs;
    std::int32_t driveEncoderRaw;
    std::uint32_t encoderFlags;
};
struct alignas(8) Data { Header header; Record records[Capacity]; };
struct alignas(8) Control
{
    std::uint32_t magic,version,structBytes,reserved32;
    std::uint64_t bootId,ownerToken;
    std::uint32_t sequence,enabled,axisIndex,periodTicks;
    std::uint64_t heartbeat,requestId,echoBootId,echoOwnerToken,reserved[6];
};
// Optional read-only sidecar. The existing v3 DATA and CONTROL layouts stay
// exact. CONTROL.reserved[0] requests an explicit axis mask; zero selects the
// legacy single axis. CONTROL.reserved[1..2] echo owner/request so an older
// client never inherits an abandoned mask. DATA.header.reserved[1] acknowledges
// that exact mask.
// Every sidecar frame has the same session/sample/tick as its v3 record and is
// published before that record. The header only provides immutable boot/ABI
// identity, never an independently timed stream.
constexpr std::uint32_t AxesMagic=0x41504353U,AxesVersion=1U,AxesEncoderValid=32U;
struct alignas(8) AxisValue
{
    std::uint32_t flags;
    std::int32_t driveEncoderRaw;
    double commandPosition,actualPosition,lag,commandVelocity,actualVelocity,motorRpm;
    std::uint64_t reserved;
};
struct alignas(8) AxesFrame
{
    std::uint32_t sequence,axisMask;
    std::uint64_t session,sampleNumber,pdoTick;
    AxisValue axes[8];
};
struct alignas(8) AxesData { Header header; AxesFrame records[Capacity]; };
// Optional synchronized-axis path observation. A client opts in with the
// cookie and exact owner/request echoes in CONTROL.reserved[3..5]. Main
// DATA.header.reserved[2] acknowledges this only at the full PDO rate.
// AXES record reserved words at 88, 152 and 216 carry the admitted parent,
// periodic flush sequence, and low-32 stage/high-32 event mask. Old clients
// continue to receive zero in every AXES reserved word.
constexpr std::uint64_t B4PathCookie=0x344254415448504FULL;
constexpr unsigned B4PathRequestSlot=3U,B4PathOwnerSlot=4U,B4PathRequestEchoSlot=5U,B4PathAckSlot=2U;
enum class B4PathStage : std::uint32_t
{
    Unknown=0U,Nominal=1U,AnchorDwell=2U,DiagonalRetreat=3U,CenterDwell=4U,Lift=5U,
    TopDwell=6U,AxialReturn=7U,ReturnCenterDwell=8U,DiagonalReturn=9U,ReturnAnchorDwell=10U,
    LocalWash=11U
};
enum : std::uint32_t
{
    B4AnchorCaptured=1U,B4CenterProved=2U,B4TopProved=4U,B4GapCapture=8U,
    B4ReturnCenterProved=16U,B4NominalRestored=32U
};
struct B4PathObservation
{
    std::uint64_t parent=0ULL,flush=0ULL,tick=0ULL;
    B4PathStage stage=B4PathStage::Unknown;
    std::uint32_t gapCaptureCount=0U;
    bool checkpointSaved=false;
};
inline std::uint32_t B4PathEvents(const B4PathObservation& before,const B4PathObservation& now) noexcept
{
    using S=B4PathStage;
    if(!now.parent||now.parent!=before.parent||!before.tick||now.tick<=before.tick||
       now.tick-before.tick!=1ULL||!now.flush||now.flush!=before.flush||
       now.stage==S::Unknown||before.stage==S::Unknown)return 0U;
    std::uint32_t events=0U;
    const bool returning=now.stage==S::AxialReturn||now.stage==S::DiagonalReturn;
    if(before.stage==S::AnchorDwell&&!before.checkpointSaved&&now.checkpointSaved&&
       (now.stage==S::DiagonalRetreat||now.stage==S::Lift))events|=B4AnchorCaptured;
    if(before.stage==S::CenterDwell&&(now.stage==S::Lift||returning)){
        events|=B4CenterProved;
        // H==r has a single apex; there is no separate axial lift leg.
        if(returning)events|=B4TopProved;
        if(now.stage==S::DiagonalReturn)events|=B4ReturnCenterProved;
    }
    if(before.stage==S::TopDwell&&returning)events|=B4TopProved;
    if(now.gapCaptureCount>before.gapCaptureCount)events|=B4GapCapture;
    if(before.stage==S::ReturnCenterDwell&&
       (now.stage==S::DiagonalReturn||now.stage==S::Nominal))events|=B4ReturnCenterProved;
    if(now.stage==S::Nominal&&(before.stage==S::AxialReturn||before.stage==S::ReturnCenterDwell||
       before.stage==S::DiagonalReturn||before.stage==S::ReturnAnchorDwell))events|=B4NominalRestored;
    return events;
}
inline void EncodeB4Path(AxesFrame& frame,const B4PathObservation& now,std::uint32_t events) noexcept
{
    if(!now.parent||now.stage==B4PathStage::Unknown)return;
    frame.axes[0].reserved=now.parent;
    frame.axes[1].reserved=now.flush;
    frame.axes[2].reserved=static_cast<std::uint32_t>(now.stage)|(static_cast<std::uint64_t>(events)<<32U);
}
static_assert(offsetof(AxesFrame,axes)+offsetof(AxisValue,reserved)==88U &&
    offsetof(Control,reserved)+B4PathRequestSlot*sizeof(std::uint64_t)==104U &&
    offsetof(Header,reserved)+B4PathAckSlot*sizeof(std::uint64_t)==112U &&
    offsetof(AxisValue,reserved)==56U,"B4 trace optional offsets");
static_assert(sizeof(AxisValue)==64U && sizeof(AxesFrame)==544U && sizeof(AxesData)==4456704U,"Scope synchronized axes ABI sizes");
static_assert(offsetof(AxisValue,driveEncoderRaw)==4U && offsetof(AxisValue,commandPosition)==8U &&
    offsetof(AxisValue,motorRpm)==48U && offsetof(AxesFrame,session)==8U &&
    offsetof(AxesFrame,pdoTick)==24U && offsetof(AxesFrame,axes)==32U,"Scope synchronized axes ABI offsets");
static_assert(offsetof(Control,reserved)==80U && offsetof(Header,reserved)+sizeof(std::uint64_t)==104U &&
    std::is_trivially_copyable<AxesFrame>::value,"Scope synchronized request/ack offsets and fixed payload");
static_assert(sizeof(Header)==256U && sizeof(Record)==384U && sizeof(Data)==3145984U && sizeof(Control)==128U,"Scope v3 ABI size");
static_assert(offsetof(Header,sequence)==40U && offsetof(Header,requestId)==88U && offsetof(Record,gapVoltage)==112U && offsetof(Control,ownerToken)==24U && offsetof(Control,echoOwnerToken)==72U,"Scope v2 unchanged prefix ABI offsets");
static_assert(std::is_trivially_copyable<Record>::value,"Fixed telemetry payload");
static_assert(offsetof(Header,reserved)==96U && offsetof(Record,processPhase)==148U &&
    offsetof(Record,processFlags)==152U && offsetof(Record,processAgeUs)==156U,"EDM380 optional process-state offsets");
static_assert(offsetof(Record,gainRegion)==160U&&offsetof(Record,edmFlags)==164U&&
    offsetof(Record,parentSession)==168U&&offsetof(Record,curveTick)==176U&&offsetof(Record,edmNowUs)==184U&&
    offsetof(Record,e5ElapsedUs)==192U&&offsetof(Record,e5TargetUs)==200U&&offsetof(Record,e5StartUs)==208U&&
    offsetof(Record,e5DueUs)==216U&&offsetof(Record,flushAcceptedUs)==224U&&offsetof(Record,flushMotionUs)==232U&&
    offsetof(Record,e5RequestSequence)==240U&&offsetof(Record,filteredGapVoltage)==248U,"Scope v2 RT evidence offsets");
static_assert(offsetof(Record,roundId)==256U&&offsetof(Record,depthTick)==264U&&
    offsetof(Record,detailFlags)==272U&&offsetof(Record,depthAxis)==276U&&
    offsetof(Record,roundStartPosition)==280U&&offsetof(Record,roundDeepestPosition)==288U&&
    offsetof(Record,roundDepthMm)==296U&&offsetof(Record,preFlushDeepestPosition)==304U&&
    offsetof(Record,flushAnchorPosition)==312U&&offsetof(Record,approachRemainingMm)==320U&&
    offsetof(Record,approachDistanceMm)==328U&&offsetof(Record,flushSelectedFeedMmMin)==336U&&
    offsetof(Record,flushTargetFeedMmMin)==344U&&offsetof(Record,machiningPosition)==352U&&
    offsetof(Record,programmedEndPosition)==360U&&offsetof(Record,depthUs)==368U&&
    offsetof(Record,driveEncoderRaw)==376U&&offsetof(Record,encoderFlags)==380U,"Scope v3 depth/approach/encoder offsets");
inline bool ValidPeriod(std::uint32_t ticks) noexcept
{ return ticks==1U || ticks==2U || ticks==4U || ticks==8U || ticks==20U; }

// These operations live in existing DC_Runtime.cpp; no new project CPP item.
bool Initialize() noexcept;                 // P50, after normal SHM startup
void ShutdownAfterCallbacksStopped() noexcept;
bool ClientClaimed() noexcept;              // P50-only, avoids idle clock reads
void Service(std::uint32_t configuredAxes,std::uint64_t nowMasterNs) noexcept; // existing P50 10ms
bool Enabled() noexcept;                    // relaxed atomic + PDO-local stop edge
bool Begin(std::uint64_t tick,std::uint64_t nowMasterNs,std::uint32_t& axis) noexcept;
void Commit(Record& value) noexcept;         // PDO owner, bounded fixed copy
void ConfigureGapBeforeStart(const EDMGapInput::Profile& profile) noexcept;
void PublishNcState(std::uint32_t ncState,std::uint64_t nowMasterNs) noexcept; // NC/P50 owner only
void CaptureFromPdo(EtherCatMaster* master,std::uint64_t tick,std::int64_t receiptQpc,
    std::uint64_t nowMasterNs,bool pdoValid) noexcept;
}
