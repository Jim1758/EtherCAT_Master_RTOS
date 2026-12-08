#include "NCManager.h"
#include "EDMAdmissionSourceAlarm.h"
#include "EtherCatPdoExchangeTrace.h"
#include "NCG76OrbitSweepLog.h"
#include "NCGCodeSemantics.h"
#include "AlarmManager.h"
#include "EDMRuntimeAlarm.h"
#include "NCG76StartDiagnostic.h"
#include "NCG02G03ProcessArc.h"
#include "NCHoldTelemetry.h"
#include "NCMachiningTelemetry.h"
#include "NCMachiningTimePolicy.h"
#include "NCG76TimedP11Source.h"
#include "NCFinishPolicy.h"
#include "NCG33Source.h"
#include "NCG33Helix.h"
#include "EDMManualGapZConfig.h"
#include "NCG76PhysicalGapAdmission.h"
#include "EDMCoordinatedAxes384.h"
#include "NCRotaryFeedTarget.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <utility>
#include <windows.h>
#include <rtapi.h>

namespace {
void PrintSphereMemoryStage(const char* stage,int pc) noexcept
{
    PrintG76SphereMemoryDiagnostic(stage,pc,sizeof(NCTranslationSnapshot),
        sizeof(NCG76SphereCoordinates::FrozenFrame),sizeof(NCG76SphereRuntimeGeometry::Geometry),
        sizeof(NCG76SphereCycle::Request),sizeof(MotionG76SphereFeedback),sizeof(NCManager));
}
bool SameIdentity(const MotionExecutionIdentity& a,const MotionExecutionIdentity& b) noexcept
{ return a.IsAssigned()&&b.IsAssigned()&&a.Matches(b)&&a.source==b.source&&a.sourceBlockId==b.sourceBlockId; }
bool SameSource(const NCProgramCommitSnapshot& a,const NCProgramCommitSnapshot& b) noexcept
{ return a.scope==b.scope&&a.cacheGeneration==b.cacheGeneration&&a.frameId==b.frameId&&a.sourcePC==b.sourcePC; }
bool SameDouble(double a,double b) noexcept {return std::memcmp(&a,&b,sizeof(double))==0;}
// Physical-source shape policy is shared with Motion. Native geometry and
// source/provenance still pass their complete existing admission pipelines.
struct ProcessAxisTargetPolicy384
{
    std::array<double,6U> startPulse{},pulsePerNative{},rotaryModulo{};
    std::array<bool,6U> shortestPath{};
};
bool ProcessNativeLineLimits384(const NCG76SphereRuntimeGeometry::Geometry& geometry,
    const EDM384Axes::Budget& axes,unsigned retreat,EDM384Axes::Limits& output) noexcept
{
    NCG76SphereCoordinates::Point8 ratio8{};
    if(!NCG76SphereRuntimeGeometry::LineNativeRatio(geometry,ratio8))return false;
    EDM384Axes::Native6 ratio{};for(unsigned i=0U;i<6U;++i)ratio[i]=ratio8[i];
    if(!EDM384Axes::LimitsForRatio(axes,ratio,output))return false;
    if(retreat==1U){ratio.fill(0.0);ratio[2]=1.0;EDM384Axes::Limits z{};
        if(!EDM384Axes::LimitsForRatio(axes,ratio,z))return false;
        output.velocity=(std::min)(output.velocity,z.velocity);
        output.acceleration=(std::min)(output.acceleration,z.acceleration);
        output.deceleration=(std::min)(output.deceleration,z.deceleration);
        output.activeMask|=z.activeMask;
    }
    return true;
}
bool Healthy(const NCBlockLifecycleLedger& ledger) noexcept {
    const auto c=ledger.GetCounters();return !c.activeBlockOverwrite&&!c.activeSegmentIndexOverwrite&&
        !c.orphanFeedback&&!c.duplicateTerminalFeedback&&!c.terminalFeedbackConflict;
}
bool FinishTerminalQualified(const NCG76SphereCycle::Feedback& cycle,std::uint32_t required) noexcept
{
    if(cycle.timedCompletion)return cycle.timeLimitReached&&
        required<=NCFinishPolicy::MaximumForcedFlushes&&cycle.finishRequiredCount==required&&
        !cycle.finishActive&&cycle.finishVerifiedCount<=required&&
        cycle.finishForcedCompletedCount<=cycle.finishAttemptCount&&
        cycle.finishPhase==(required?6U:0U);
    return required<=NCFinishPolicy::MaximumForcedFlushes&&cycle.finishRequiredCount==required&&
        cycle.finishVerifiedCount==required&&(!required||(!cycle.finishActive&&cycle.finishPhase==4U&&
        cycle.finishAttemptCount>=required&&cycle.finishForcedCompletedCount>=required&&
        cycle.finishForcedCompletedCount<=cycle.finishAttemptCount));
}
bool OrbitTerminalQualified(const NCG76SphereCycle::Feedback& f,const NCG76SphereCycle::Request& r) noexcept
{
    if(f.orbitRetryLimit!=r.orbitRetryLimit)return false;
    if(f.timedCompletion)return MotionG76SphereMachiningTime::TimedCompletionQualified(f,r);
    if(f.orbitCompletionState==static_cast<std::uint8_t>(NCG76OrbitCompletion::State::RetryExhausted))
        return MotionG76SphereMachiningTime::RetryExhaustionQualified(f,r);
    if(f.orbitRequiredPasses!=r.orbitInspectionRounds||f.orbitTargetPercentScaled!=r.orbitThresholdScaled)return false;
    if(!r.orbitInspectionRounds)return f.orbitCompletionState==0U&&!f.orbitCompletionActive&&!f.orbitPercentAvailable&&
        f.orbitQualifiedPasses==0U&&f.orbitAttemptCount==0ULL&&f.orbitPercentScaled==0U;
    return f.orbitCompletionState==4U&&!f.orbitCompletionActive&&f.orbitPercentAvailable&&
        f.orbitQualifiedPasses==r.orbitInspectionRounds&&f.orbitAttemptCount>=r.orbitInspectionRounds&&
        f.orbitPercentScaled>=r.orbitThresholdScaled&&f.orbitPercentScaled<=NCOrbitCompletionPolicy::MaximumPercentScaled;
}
const char* ParentName(int sourceG,unsigned sourceP=50U) noexcept
{ return sourceG==33?"[G33]":sourceG==1?"[G01]":sourceG==2?"[G02]":sourceG==3?"[G03]":sourceP==1U?"[P01]":sourceP==2U?"[P02]":sourceP==3U?"[P03]":sourceP==4U?"[P04]":sourceP==5U?"[P05]":sourceP==6U?"[P06]":sourceP==7U?"[P07]":sourceP==11U?"[P11]":sourceP==12U?"[P12]":sourceP==13U?"[P13]":sourceP==14U?"[P14]":sourceP==15U?"[P15]":sourceP==16U?"[P16]":sourceP==17U?"[P17]":sourceP==21U?"[P21]":sourceP==22U?"[P22]":sourceP==23U?"[P23]":sourceP==24U?"[P24]":sourceP==25U?"[P25]":sourceP==27U?"[P27]":sourceP==26U?"[P26]":sourceP==51U?"[P51]":sourceP==52U?"[P52]":sourceP==53U?"[P53]":sourceP==54U?"[P54]":"[P50]"; }
bool SameLiteral(const NCBlock& a,const NCBlock& b) noexcept
{
    if(a.hasG!=b.hasG||a.gCode!=b.gCode||a.gCount!=b.gCount||a.mCount!=b.mCount||
        a.isEmpty!=b.isEmpty||a.isBlockSkip!=b.isBlockSkip||a.isGoto!=b.isGoto||a.gotoTarget!=b.gotoTarget)return false;
    for(char c='A';c<='Z';++c)if(a.has(c)!=b.has(c)||!SameDouble(a.val(c),b.val(c)))return false;
    for(int i=0;i<NC_MAX_G_CODES_PER_BLOCK;++i)if(a.gCodes[i]!=b.gCodes[i])return false;
    for(int i=0;i<NC_MAX_M_CODES_PER_BLOCK;++i)if(a.mCode[i]!=b.mCode[i])return false;
    return true;
}
// J is immutable geometry provenance, not a live process knob. Its public
// decimal selection is decoded independently wherever a staged or completed
// parent is checked; a valid geometry for a different mask is never enough.
bool G76QuadrantSourceMatchesGeometry(const NCBlock& source,
    const NCG76SphereRuntimeGeometry::Geometry& geometry) noexcept
{
    unsigned mask=NCG76QuadrantPolicy::FullMask;
    if(NCG76SphereSource::IsBallScan(source)){
        if(!source.hasG||source.gCode!=76||source.gCount!=1||source.gCodes[0]!=76||
           source.has('J')||geometry.quadrantMask!=NCG76QuadrantPolicy::FullMask||
           !source.has('R')||!SameDouble(source.val('R')*geometry.frame.nativeScale,geometry.radiusMm))return false;
        const double mode=source.val('P'),angle=NCG76BallScanPolicy::AngleDeg(source);
        if(NCG76Mode::IsBallRadialLiteral(mode))return geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
            NCG76OrbitContour::ModeP(geometry)==static_cast<unsigned>(mode)&&
            SameDouble(geometry.orbit.source.shapeAngleDeg,angle)&&
            NCG76BallScanPolicy::DirectionWord(source)==NCG76OrbitContour::RadialDirectionCount(geometry);
        return NCG76SphereRuntimeGeometry::SphericalSpiralMode(geometry)==static_cast<unsigned>(mode)&&
            SameDouble(geometry.sphericalSpiral.polarAngleDeg,angle)&&source.has('K')&&
            SameDouble(source.val('K')*geometry.frame.nativeScale,geometry.layerStepMm);
    }
    return source.hasG&&source.gCode==76&&source.gCount==1&&source.gCodes[0]==76&&source.has('P')&&
        NCG76QuadrantPolicy::Applies(source.val('P'))&&
        (source.val('P')==50.0?geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere:
            (geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
             source.val('P')==static_cast<double>(NCG76OrbitContour::ModeP(geometry))))&&
        NCG76QuadrantPolicy::Resolve(source.val('P'),geometry.frame.physicalZManual,
            source.has('J'),source.val('J'),mask)&&mask==geometry.quadrantMask;
}
bool BallTargetMatches(const NCG76SphereSource::Words& words,
    const NCG76SphereRuntimeGeometry::Geometry& geometry) noexcept
{
    if(!words.valid||!NCG76SphereSource::IsBallScan(words.authored)||
       !G76QuadrantSourceMatchesGeometry(words.authored,geometry))return false;
    NCG76SphereCoordinates::Point8 authored{},target{};
    for(unsigned i=0U;i<3U;++i)authored[i]=words.authoredXYZ[i];
    return NCG76SphereCoordinates::MapCoordinatedPoint(geometry.frame,authored,words.targetMask,target)==
        NCG76SphereCoordinates::Status::Ok&&NCG76SphereRuntimeGeometry::Detail::Same(target,geometry.endMCS);
}
NCG76SphereCoordinates::Point3 ContourTargetOrDirection(const NCG76TimedP11Source::Words& words,
    const NCG76SphereCoordinates::FrozenFrame& frame) noexcept
{
    if(words.zeroDepth)return words.authoredXYZ;
    NCG76SphereCoordinates::Point3 target{{frame.programStart[0],frame.programStart[1],frame.programStart[2]}};
    for(unsigned axis=0U;axis<3U;++axis)
        if(words.targetMask&(1U<<axis))target[axis]=words.authoredXYZ[axis];
    return target;
}
bool TimedP11SourceMatchesGeometry(const NCG76TimedP11Source::Words& words,
    const NCMachiningTime::Config& time,const NCG76SphereRuntimeGeometry::Geometry& geometry,
    double effectiveFeedMmMin,double radialAxialLayerStepMm,const char** failureReason=nullptr) noexcept
{
    const auto mismatch=[failureReason](const char* field) noexcept {
        if(failureReason)*failureReason=field;
        return false;
    };
    if(!words.valid||geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
       !words.authored.has('P')||!NCG76TimedP11Source::SupportedMode(words.authored.val('P'))||
       NCG76OrbitContour::ModeP(geometry)!=static_cast<unsigned>(words.authored.val('P')))
        return mismatch("SOURCE_CONTOUR_MODE");
    const unsigned mode=NCG76OrbitContour::ModeP(geometry);
    if(NCG76Mode::IsFixedRadius(mode)&&NCG76Mode::IsVector(mode)&&
       !SameDouble(geometry.layerStepMm,radialAxialLayerStepMm))
        return mismatch("SOURCE_VECTOR_AXIAL_LAYER_STEP");
    if(geometry.orbit.source.targetAxis!=NCG76OrbitContour::UsesTargetAxis(mode,geometry.frame.physicalZManual,
            geometry.orbit.source.start,geometry.orbit.source.end)||
       geometry.orbit.source.polygonSides!=words.polygonSides)
        return mismatch("SOURCE_CONTOUR_SHAPE");
    if(!SameDouble(geometry.orbit.source.radiusMm,words.radiusProgramMm)||
       !SameDouble(geometry.orbit.source.shapeAngleDeg,words.contourAngleDeg))
        return mismatch("SOURCE_RADIUS_OR_SHAPE_ANGLE");
    if(geometry.orbit.taperMode!=words.taperMode||
       !SameDouble(geometry.orbit.source.TaperAngleDeg(),words.taperAngleDeg))
        return mismatch("SOURCE_TAPER_MODE_OR_ANGLE");
    if(NCG76OrbitContour::IsZeroDepthExpansion(geometry)!=words.zeroDepth||
       (words.zeroDepth&&!NCG76SphereRuntimeGeometry::Detail::Same(geometry.startMCS,geometry.endMCS)))
        return mismatch("SOURCE_EXPANSION_DEPTH");
    if(geometry.quadrantMask!=words.quadrantMask||
       !G76QuadrantSourceMatchesGeometry(words.authored,geometry))
        return mismatch("SOURCE_QUADRANT");
    if((words.authored.has('F')&&(!SameDouble(words.feedMmMin,words.authored.val('F'))||
           (!geometry.frame.physicalZManual&&!SameDouble(words.feedMmMin,effectiveFeedMmMin))))||
       !SameDouble(geometry.orbit.source.feedMmMin,effectiveFeedMmMin)||
       !SameDouble(geometry.feedMmMin,effectiveFeedMmMin))
        return mismatch("SOURCE_FEED");
    if(geometry.orbit.finishEnabled!=(time.additionalUs!=0ULL||words.inspectionRounds!=0U))
        return mismatch("SOURCE_FINISH");
    const auto target=ContourTargetOrDirection(words,geometry.frame);
    for(unsigned axis=0U;axis<3U;++axis){
        if(!SameDouble(geometry.orbit.source.start[axis],geometry.frame.programStart[axis]))
            return mismatch("SOURCE_START_POINT");
        if(!SameDouble(geometry.orbit.source.end[axis],target[axis]))
            return mismatch(words.zeroDepth?"SOURCE_EXPANSION_DIRECTION":"SOURCE_TARGET_POINT");
    }
    return true;
}
bool ExactProcessG(const std::string& word,int expected) noexcept
{
    if(expected<0||word.empty()||word.find('\0')!=std::string::npos)return false;
    const auto space=[](char c) noexcept {return c==' '||c=='\t'||c=='\r'||c=='\n';};
    std::size_t i=0U;while(i<word.size()&&space(word[i]))++i;
    if(i<word.size()&&word[i]=='+')++i;
    const unsigned target=static_cast<unsigned>(expected);unsigned value=0U;bool digits=false;
    while(i<word.size()&&word[i]>='0'&&word[i]<='9'){
        digits=true;
        // Compare before multiplication; huge words cannot overflow into the
        // expected code, and decimal fractions never pass through binary64.
        if(value>target/10U)return false;
        value=value*10U+static_cast<unsigned>(word[i++]-'0');
        if(value>target)return false;
    }
    if(!digits||value!=target)return false;
    if(i<word.size()&&word[i]=='.'){
        ++i;
        while(i<word.size()&&word[i]>='0'&&word[i]<='9')if(word[i++]!='0')return false;
    }
    while(i<word.size()&&space(word[i]))++i;
    return i==word.size();
}
bool StationaryProcessLine(int sourceG,const NCG76SphereRuntimeGeometry::Geometry& geometry) noexcept
{
    return sourceG==1&&geometry.valid&&geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&
        geometry.travelMm==0.0&&std::memcmp(geometry.startMCS.data(),geometry.endMCS.data(),sizeof(geometry.startMCS))==0;
}
int ProcessFrameAlarm(NCG76SphereCoordinates::Status status) noexcept
{
    using S=NCG76SphereCoordinates::Status;
    switch(status){
    case S::UnsupportedUnits: return AlarmManager::EDM_ADMIT_UNITS;
    case S::UnsupportedAxisScope: return AlarmManager::EDM_ADMIT_COORD_AXES;
    case S::UnsupportedEccentric: return AlarmManager::EDM_ADMIT_COORD_ECCENTRIC;
    case S::UnsupportedWorkRotation: return AlarmManager::EDM_ADMIT_COORD_ROTATION;
    case S::UnsupportedCutter: return AlarmManager::EDM_ADMIT_COORD_CUTTER;
    case S::UnsupportedPolar: return AlarmManager::EDM_ADMIT_COORD_POLAR;
    case S::InvalidStart: return AlarmManager::EDM_ADMIT_COORD_START;
    case S::PrecisionLoss: return AlarmManager::EDM_ADMIT_COORD_PRECISION;
    case S::NumericRange: return AlarmManager::EDM_ADMIT_COORD_RANGE;
    default: return AlarmManager::EDM_ADMIT_COORD_SNAPSHOT;
    }
}
int ProcessBindingAlarm(NCG76SphereGapBinding::Reason reason) noexcept
{
    using R=NCG76SphereGapBinding::Reason;
    switch(reason){
    case R::ProcessUnavailable: return AlarmManager::EDM_ADMIT_PROCESS_OFFLINE;
    case R::ProcessInvalid: return AlarmManager::EDM_ADMIT_PROCESS_CONFIG;
    case R::RecipeUnavailable: return AlarmManager::EDM_ADMIT_RECIPE_UNAVAILABLE;
    case R::FieldRejected: return AlarmManager::EDM_ADMIT_RECIPE_FIELD;
    case R::EngineeringRange: return AlarmManager::EDM_ADMIT_RECIPE_RANGE;
    case R::CaptureChanged: return AlarmManager::EDM_ADMIT_RECIPE_CHANGED;
    case R::InvalidConfig: return AlarmManager::EDM_ADMIT_BIND_CONFIG;
    default: return AlarmManager::EDM_ADMIT_RECIPE_ROLE;
    }
}
int ProcessMotionAdmissionAlarm(MotionG76SphereAdmissionGate gate) noexcept
{
    using G=MotionG76SphereAdmissionGate;
    switch(gate){
    case G::Request: return AlarmManager::EDM_ADMIT_MOTION_REQUEST;
    case G::Frame: return AlarmManager::EDM_ADMIT_MOTION_FRAME;
    case G::Compensation: return AlarmManager::EDM_ADMIT_MOTION_COMPENSATION;
    case G::OwnerDrain: return AlarmManager::EDM_ADMIT_MOTION_OWNER;
    case G::DrainProof: return AlarmManager::EDM_ADMIT_MOTION_DRAIN;
    case G::AxisConfiguration: return AlarmManager::EDM_ADMIT_MOTION_AXIS;
    case G::NativeBaseline: return AlarmManager::EDM_ADMIT_MOTION_BASELINE;
    case G::Travel: return AlarmManager::EDM_ADMIT_MOTION_TRAVEL;
    case G::RuntimeRequest: return AlarmManager::EDM_ADMIT_MOTION_RUNTIME;
    case G::Reservation: return AlarmManager::EDM_ADMIT_MOTION_RESERVATION;
    case G::Publication: return AlarmManager::EDM_ADMIT_MOTION_PUBLICATION;
    case G::Enqueue: return AlarmManager::EDM_ADMIT_MOTION_ENQUEUE;
    case G::FlushEnvelope: return AlarmManager::EDM_ADMIT_MOTION_FLUSH;
    default: return AlarmManager::EDM_ADMIT_MOTION_REQUEST;
    }
}

// Literal and modal provenance only. This classifier cannot arm motion, GAP
// or electrical discharge; the normal stopped parent admission follows it.
bool DecodeProcessPath(const NCParsedBlock& parsed,const NCBlock& resolved,int plane,
    const NCG76SphereSource::ModalB& modal,NCBlock& literal,unsigned& mode,bool physicalEdm,int* alarm=nullptr) noexcept
{
    literal=NCBlock{};mode=0U;
    if(alarm)*alarm=AlarmManager::EDM_ADMIT_LITERAL;
    const auto invalid=[alarm](int code) noexcept {
        if(alarm)*alarm=code;
        return false;
    };
    if(parsed.error!=NCParseError::NONE||parsed.isEmpty||parsed.isBlockSkip||parsed.dependsOnMacroState||
        parsed.duplicateAddressMask||parsed.controlType!=NCParsedControlType::NONE||parsed.gCount!=1||parsed.mCount!=0||
        parsed.assignment.prefix!=0||!parsed.assignment.indexExpression.empty()||!parsed.assignment.valueExpression.empty()||
        parsed.gotoStatement.conditional||!parsed.gotoStatement.conditionExpression.empty()||!parsed.gotoStatement.targetExpression.empty())return false;
    for(std::size_t i=1U;i<parsed.gExpressions.size();++i)if(!parsed.gExpressions[i].empty())return false;
    for(const auto& word:parsed.mExpressions)if(!word.empty())return false;
    for(char c='A';c<='Z';++c)if((!parsed.has(c)&&!parsed.expression(c).empty())||
        parsed.expression(c).find('\0')!=std::string::npos)return false;
    if(!NCPreparedBlockQueueShadow::TryBuildLiteralBlock(parsed,literal)||!SameLiteral(literal,resolved)||
        !literal.hasG||literal.gCount!=1||literal.gCodes[0]!=literal.gCode||
        !NCFinishPolicy::IsProcessCode(literal.gCode)||!ExactProcessG(parsed.gExpressions[0],literal.gCode)||
        literal.mCount||literal.isEmpty||literal.isGoto||literal.isBlockSkip)return false;
    if(literal.gCode==33){
        const int cause=NCG33Source::LiteralAlarm(parsed,literal);
        if(cause)return invalid(cause);
    }
    std::uint32_t finishRequired=0U;
    if(!NCFinishPolicy::Decode(parsed,resolved,finishRequired))return invalid(AlarmManager::EDM_ADMIT_FINISH_L);
    NCMachiningTime::Config machiningTime{};
    if(!NCMachiningTimePolicy::StripValidated(parsed,resolved,literal,machiningTime))
        return invalid(EDMAdmissionSourceAlarm::Rejected(parsed,resolved,physicalEdm,AlarmManager::EDM_ADMIT_LITERAL));
    NCArcPlaneAxes axes{};if(!TryGetNCArcPlaneAxes(plane,axes))return invalid(AlarmManager::EDM_ADMIT_PLANE);
    if(literal.gCode==1&&!(literal.has('X')||literal.has('Y')||literal.has('Z')||literal.has('C')||literal.has('U')||literal.has('V')))return invalid(AlarmManager::EDM_ADMIT_LINE_AXES);
    for(char c='A';c<='Z';++c){
        if(!literal.has(c))continue;
        if(!std::isfinite(literal.val(c)))return invalid(AlarmManager::EDM_ADMIT_WORD_RANGE);
        const bool allowed=c=='N'||c=='F'||c=='B'||c=='L'||(literal.gCode==33?NCMachiningTimePolicy::AllowedAddress(33,c):literal.gCode==1?(c=='X'||c=='Y'||c=='Z'||c=='C'||c=='U'||c=='V'):
            NCG02G03ProcessArc::IsAddressSupported(plane,c));
        if(!allowed)return invalid(AlarmManager::EDM_ADMIT_WORD_SCOPE);
    }
    if(literal.has('F')&&(literal.val('F')<=0.0||
       literal.val('F')>NCG76SphereCycle::MaximumAuthoredFeedMmMin(physicalEdm)))return invalid(AlarmManager::EDM_ADMIT_F_INVALID);
    if(literal.gCode==2||literal.gCode==3){
        if(literal.has('R')){
            if(literal.has('I')||literal.has('J')||literal.has('K'))return invalid(AlarmManager::EDM_ADMIT_ARC_R_CENTER);
            if(literal.val('R')==0.0)return invalid(AlarmManager::EDM_ADMIT_ARC_R_ZERO);
            if(!literal.has(axes.uAddress)&&!literal.has(axes.vAddress))return invalid(AlarmManager::EDM_ADMIT_ARC_R_END);
        }else if(!literal.has(axes.uCenter)&&!literal.has(axes.vCenter))return invalid(AlarmManager::EDM_ADMIT_ARC_CENTER);
    }
    if(literal.has('B')){
        const double b=literal.val('B');
        if(b<0.0||b>4.0||std::floor(b)!=b||!ExactProcessG(parsed.expression('B'),static_cast<int>(b)))return invalid(AlarmManager::EDM_ADMIT_B_INVALID);
        mode=static_cast<unsigned>(b);
    }else{
        // Preserve ordinary G01's initial B0 default without manufacturing
        // modal provenance. An existing stale or unsupported B is rejected.
        if(modal.valid){
            if(!NCG76SphereSource::ValidModalB(modal))return invalid(AlarmManager::EDM_ADMIT_B_INHERIT);
            mode=modal.value;
        }
    }
    // Circular interpolation always retains its actual authored geometry.
    // Only its effective retreat route is forced to B2; never rewrite B in
    // the source block or let an inherited B3/B4 escape as an arc chord.
    if(literal.gCode!=1)mode=2U;
    if(alarm)*alarm=AlarmManager::NONE;
    return true;
}
bool BuildProcessPath(const NCBlock& block,const NCG76SphereCoordinates::FrozenFrame& frame,
    double feed,NCG76SphereRuntimeGeometry::Geometry& output,const ProcessAxisTargetPolicy384* policy=nullptr) noexcept
{
    using namespace NCG76SphereCoordinates;
    if(block.gCode==1){
        Point8 authored=frame.programStart,target{};unsigned mask=0U;
        for(unsigned axis=0U;axis<6U;++axis)if(block.has("XYZCUV"[axis])){
            authored[axis]=block.val("XYZCUV"[axis]);mask|=1U<<axis;
        }
        if(MapCoordinatedPoint(frame,authored,mask,target)!=Status::Ok)return false;
        if(frame.translation.distanceMode==90){
            for(unsigned axis=3U;axis<6U;++axis)if((mask&(1U<<axis))&&frame.translation.axisIdentity.axisType[axis]==1U){
                if(!policy)return false;
                NCRotaryAbsoluteFeedTarget resolved{};
                if(!TryResolveNCRotaryAbsoluteFeedTarget(frame.startMCS[axis],policy->startPulse[axis],target[axis],
                    policy->pulsePerNative[axis],policy->shortestPath[axis],policy->rotaryModulo[axis],resolved))return false;
                target[axis]=resolved.endMCS;
            }
        }
        return NCG76SphereRuntimeGeometry::BuildNativeCoordinatedLine(frame,target,feed,output);
    }
    return NCG02G03ProcessArc::Build(block,frame,feed,output);
}
// Formatting stays on the NC thread. RtPrintf receives only a bounded string.
void PrintParentV(int sourceG,unsigned sourceP,const char* format,va_list args) noexcept {
    char line[481]{};
    const int prefix=std::snprintf(line,sizeof(line),"%s build=EDM368 ",ParentName(sourceG,sourceP));
    if(prefix<0||static_cast<std::size_t>(prefix)>=sizeof(line))return;
    const int n=std::vsnprintf(line+prefix,sizeof(line)-static_cast<std::size_t>(prefix),format,args);
    if(n>=0&&static_cast<std::size_t>(n)<sizeof(line)-static_cast<std::size_t>(prefix))RtPrintf("%s",line);
    else RtPrintf("%s","[EDM341] event=DIAGNOSTIC_FORMAT_FAILURE\n");
}
void PrintParent(int sourceG,const char* format,...) noexcept {
    va_list args;va_start(args,format);PrintParentV(sourceG,50U,format,args);va_end(args);
}
void PrintParent(int sourceG,unsigned sourceP,const char* format,...) noexcept {
    va_list args;va_start(args,format);PrintParentV(sourceG,sourceP,format,args);va_end(args);
}

void PrintHoldMotionTrace(const MotionG76HoldMotionTrace::Record& record,int sourceG,unsigned sourceP) noexcept
{
    using Event=MotionG76HoldMotionTrace::Event;
    using Limit=MotionG76HoldMotionTrace::Limit;
    const auto& s=record.sample;
    const auto session=static_cast<unsigned long long>(record.session);
    const auto hold=static_cast<unsigned long long>(record.hold);
    const auto tick=static_cast<unsigned long long>(record.tick);
    const auto leg=static_cast<unsigned long long>(record.legTick);
    switch(record.event){
    case Event::Leg:{
        const char* shape=s.polygonGrowth?"QUADRATIC":s.meridian?"MERIDIAN":s.growth?"SPIRAL":s.circle?"ARC":"LINE";
        PrintParent(sourceG,sourceP,"event=HOLD_MOTION_LEG session=%llu hold=%llu leg=%llu direction=%s shape=%s lengthMm=%.9f startXYZ=(%.9f,%.9f,%.9f) endXYZ=(%.9f,%.9f,%.9f) limitMmMin=%.6f xyzTolMm=%.6f trackingConfiguredMm=%.6f trackingWindowMm=%.6f\n",
            session,hold,leg,s.returning?"START":"HOLD",shape,s.lengthMm,
            s.start[0],s.start[1],s.start[2],s.end[0],s.end[1],s.end[2],60.0*s.speedLimitMmS,s.toleranceMm,
            s.trackingConfiguredMm,s.trackingWindowMm);
        break;
    }
    case Event::Pace:{
        const char* reason="CLEAR";
        switch(record.limit){
        case Limit::Tracking:reason="TRACKING_LIMIT";break;
        case Limit::TrackingZero:reason="TRACKING_ZERO_TARGET";break;
        case Limit::TrackingStopped:reason="TRACKING_STOPPED";break;
        case Limit::Approach:reason="END_APPROACH";break;
        case Limit::ActualSlow:reason="ACTUAL_SPEED_LOW";break;
        case Limit::None:break;
        }
        PrintParent(sourceG,sourceP,"event=HOLD_MOTION_PACE session=%llu hold=%llu leg=%llu tick=%llu reason=%s posMm=%.9f remainingMm=%.9f pathCmdMmMin=%.6f actXYZMmMin=(%.6f,%.6f,%.6f) targetMmMin=%.6f trackMmMin=%.6f approachMmMin=%.6f followingErrorMm=%.9f\n",
            session,hold,leg,tick,reason,s.positionMm,s.lengthMm-s.positionMm,60.0*s.commandMmS,
            s.actualVelocityMmMin[0],s.actualVelocityMmMin[1],s.actualVelocityMmMin[2],s.paceValid?60.0*s.targetMmS:-1.0,
            s.paceValid?60.0*s.trackingLimitMmS:-1.0,s.approachLimitMmS<0.0?-1.0:60.0*s.approachLimitMmS,
            s.paceValid?s.followingErrorMm:-1.0);
        break;}
    case Event::Settle:
        PrintParent(sourceG,sourceP,"event=HOLD_MOTION_SETTLE session=%llu hold=%llu leg=%llu tick=%llu atLegEnd=%u posMm=%.9f\n",
            session,hold,leg,tick,s.atEnd?1U:0U,s.positionMm);
        break;
    case Event::End:
        PrintParent(sourceG,sourceP,"event=HOLD_MOTION_END session=%llu hold=%llu leg=%llu tick=%llu atLegEnd=%u settleUs=%llu trackingZeroTargetTicks=%llu trackingStoppedTicks=%llu trackingStops=%llu followingErrorMaxMm=%.9f droppedBefore=%llu\n",
            session,hold,leg,tick,s.atEnd?1U:0U,static_cast<unsigned long long>(record.settleUs),
            static_cast<unsigned long long>(record.zeroTargetTicks),static_cast<unsigned long long>(record.stoppedTicks),
            static_cast<unsigned long long>(record.stopCount),record.maxFollowingErrorMm,
            static_cast<unsigned long long>(record.droppedBefore));
        break;
    }
}

// EDM366: a passive, cumulative result observation; no gate consumes it.
void PrintOrbitRunSummary(const NCG76DHBatchDiagnostic::Batch& batch,const char* stage) noexcept
{
    if(!NCG76DHBatchDiagnostic::Valid(batch.scope)||!batch.totals.completedParents)return;
    const auto& t=batch.totals;char line[481]{};
    const int n=std::snprintf(line,sizeof(line),"[G76] build=EDM368 event=ORBIT_RUN_SUMMARY run=%llu cache=%llu epoch=%llu stage=%s completed=%llu passed=%llu disabled=%llu timed=%llu unqualified=%llu attempts=%llu failedAttempts=%llu retained=%u dropped=%llu invalid=%u discharge=0\n",
        static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
        static_cast<unsigned long long>(batch.scope.epoch),stage,
        static_cast<unsigned long long>(t.completedParents),static_cast<unsigned long long>(t.inspectionPassed),
        static_cast<unsigned long long>(t.inspectionDisabled),static_cast<unsigned long long>(t.timedCompleted),
        static_cast<unsigned long long>(t.retryExhausted),static_cast<unsigned long long>(t.attempts),
        static_cast<unsigned long long>(t.rejectedFullSweeps),batch.count,
        static_cast<unsigned long long>(batch.dropped),batch.invalid?1U:0U);
    if(n>=0&&static_cast<std::size_t>(n)<sizeof(line))RtPrintf("%s",line);
    else RtPrintf("%s","[EDM366] event=DIAGNOSTIC_FORMAT_FAILURE\n");
}
// Retain admitted G76 terminal rows after each parent so a final
// console snapshot includes earlier cases of the same run. Values are copied
// after the original terminal proof; this code cannot grant completion/STOP.
template<class State>
void RecordDHTerminal(State& s,NCG76DHBatchDiagnostic::Result result) noexcept
{
    namespace D=NCG76DHBatchDiagnostic;
    if(s.sourceG!=76||!D::SupportedMode(s.sourceP)||!s.bound)return;
    s.dhBatch.Bind({s.run,s.cache,static_cast<std::uint64_t>(s.epoch),s.owner.generation,
        static_cast<std::uint32_t>(s.owner.owner)});
    const auto& f=s.feedback.cycle;
    D::Row row{};
    row.session=s.session;row.dispatch=s.dispatch;row.pc=s.pc;row.line=s.line;
    row.modeP=s.sourceP;
    row.polygonSides=s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour?
        s.request.geometry.orbit.source.polygonSides:0U;
    row.retreatMode=s.request.retreatMode;row.hasD=s.pathSource.has('D');row.hasH=s.pathSource.has('H');row.hasL=s.pathSource.has('L');
    row.inheritedB=s.prepared.inheritedB;row.endpointCommitted=s.endpointCommitted;row.result=result;
    row.physicalInput=s.request.physicalZManual;
    row.totalLimitUs=f.totalLimitUs;row.additionalUs=f.additionalUs;
    row.totalElapsedUs=f.totalElapsedUs;row.additionalElapsedUs=f.additionalElapsedUs;row.flushes=f.flushCount;
    row.orbitRequiredPasses=f.orbitRequiredPasses;row.orbitQualifiedPasses=f.orbitQualifiedPasses;
    row.orbitAttemptCount=f.orbitAttemptCount;row.orbitPercentScaled=f.orbitPercentScaled;
    row.orbitTargetPercentScaled=f.orbitTargetPercentScaled;row.orbitCompletionState=f.orbitCompletionState;
    row.orbitActive=f.orbitCompletionActive;row.orbitPercentAvailable=f.orbitPercentAvailable;
    row.orbitEvaluation=f.orbitEvaluation;row.orbitRetryLimit=f.orbitRetryLimit;
    if(s.pathSource.has('N')){
        const double n=s.pathSource.val('N');
        if(std::isfinite(n)&&n>=0.0&&n<=2147483647.0&&std::floor(n)==n)row.sequenceN=static_cast<int>(n);
    }
    (void)s.dhBatch.Append(row);
    const auto& batch=s.dhBatch;
    PrintParent(s.sourceG,s.sourceP,"event=DH_BATCH_SUMMARY run=%llu cache=%llu rows=%u capacity=%u dropped=%llu invalid=%u trigger=%s motionAuthority=UNCHANGED discharge=0\n",
        static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
        batch.count,D::Capacity,static_cast<unsigned long long>(batch.dropped),batch.invalid?1U:0U,
        result==D::Result::Complete?"COMPLETE":result==D::Result::TimedComplete?"D_COMPLETE":result==D::Result::RetryExhausted?"RETRY_EXHAUSTED":"TIME_LIMIT");
    for(unsigned i=0U;i<batch.count&&i<D::Capacity;++i){
        const auto& r=batch.rows[i];
        PrintParent(76,r.modeP,"event=DH_BATCH_ROW run=%llu cache=%llu index=%u N=%d session=%llu dispatch=%llu pc=%d P=%u Q=%u B=%u inheritedB=%u hasD=%u hasH=%u hasL=%u result=%s endpointCommitted=%u flushes=%llu\n",
            static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
            i+1U,r.sequenceN,static_cast<unsigned long long>(r.session),static_cast<unsigned long long>(r.dispatch),
            r.pc,r.modeP,r.polygonSides,r.retreatMode,r.inheritedB?1U:0U,r.hasD?1U:0U,r.hasH?1U:0U,r.hasL?1U:0U,
            r.result==D::Result::Complete?"COMPLETE":r.result==D::Result::TimedComplete?"D_COMPLETE":r.result==D::Result::RetryExhausted?"RETRY_EXHAUSTED":"TIME_LIMIT",r.endpointCommitted?1U:0U,
            static_cast<unsigned long long>(r.flushes));
        PrintParent(76,r.modeP,"event=DH_BATCH_TIME run=%llu cache=%llu index=%u session=%llu totalLimitUs=%llu totalElapsedUs=%llu additionalUs=%llu additionalElapsedUs=%llu\n",
            static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
            i+1U,static_cast<unsigned long long>(r.session),static_cast<unsigned long long>(r.totalLimitUs),
            static_cast<unsigned long long>(r.totalElapsedUs),static_cast<unsigned long long>(r.additionalUs),
            static_cast<unsigned long long>(r.additionalElapsedUs));
        PrintParent(76,r.modeP,"event=DH_BATCH_ORBIT run=%llu cache=%llu index=%u session=%llu state=%u lSource=%s requiredPasses=%u qualifiedPasses=%u attempts=%llu available=%u percent=%.6f targetPercent=%.6f\n",
            static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
            i+1U,static_cast<unsigned long long>(r.session),r.orbitCompletionState,r.hasL?"EXPLICIT":"DEFAULT",r.orbitRequiredPasses,
            r.orbitQualifiedPasses,static_cast<unsigned long long>(r.orbitAttemptCount),r.orbitPercentAvailable?1U:0U,
            r.orbitPercentScaled/1000000.0,r.orbitTargetPercentScaled/1000000.0);
        const auto& e=r.orbitEvaluation;
        PrintParent(76,r.modeP,"event=DH_BATCH_EVAL run=%llu cache=%llu index=%u session=%llu attempts=%llu failedAttempts=%llu lastAvailable=%u lastPercent=%.6f targetPercent=%.6f lastAccepted=%u streakBefore=%u qualified=%u peak=%u retryLimit=%u\n",
            static_cast<unsigned long long>(batch.scope.run),static_cast<unsigned long long>(batch.scope.cache),
            i+1U,static_cast<unsigned long long>(r.session),static_cast<unsigned long long>(r.orbitAttemptCount),
            static_cast<unsigned long long>(e.failedAttempts),e.lastAvailable?1U:0U,
            e.lastPercentScaled/1000000.0,r.orbitTargetPercentScaled/1000000.0,e.lastAccepted?1U:0U,
            e.lastQualifiedBefore,r.orbitQualifiedPasses,e.peakQualified,static_cast<unsigned>(r.orbitRetryLimit));
    }
    PrintOrbitRunSummary(batch,"PARENT_TERMINAL");
}
struct StartupStackPattern
{
    std::array<std::uint64_t,4U> words{};
    unsigned matchedBytes=0U;
    bool readable=false;
};
// NC-only first-failure evidence. Read no word until the complete fixed-size
// candidate fits in this thread's live stack. No saved return slot is written.
void ReadStartupStackPattern(const void* slot,const NCTranslationSnapshot& expected,
    StartupStackPattern& out) noexcept
{
    out=StartupStackPattern{};
    if(slot==nullptr)return;
    const DWORD incomingError=GetLastError();
    DWORD stackBytes=0U,availableBytes=0U;
    ULONG_PTR base=0U,limit=0U,top=0U;
    const bool queried=RtGetThreadStack(GetCurrentThread(),&stackBytes,
        &availableBytes,&base,&limit,&top)!=0;
    SetLastError(incomingError);
    const ULONG_PTR address=reinterpret_cast<ULONG_PTR>(slot);
    if(!queried||!stackBytes||availableBytes>stackBytes||!limit||base<=limit||
        address<limit||address>base||sizeof(expected)>base-address)return;
    const volatile unsigned char* actual=static_cast<const volatile unsigned char*>(slot);
    const unsigned char* reference=reinterpret_cast<const unsigned char*>(&expected);
    for(std::size_t i=0U;i<sizeof(expected);++i){
        const unsigned char byte=actual[i];
        if(byte==reference[i])++out.matchedBytes;
        if(i<sizeof(out.words))out.words[i/8U]|=static_cast<std::uint64_t>(byte)<<((i%8U)*8U);
    }
    out.readable=true;
}
void PrintSphereApproachRejection(const NCG76SphereGapBinding::Binding& binding,unsigned mode,int sourceG=76,unsigned sourceP=50U) noexcept {
    PrintParent(sourceG,sourceP,"event=APPROACH_BINDING_REJECT B=%u reason=%s error=%s field=%u typedInvalid=1 discharge=0\n",
        mode,NCG76SphereGapBinding::ApproachReasonName(binding.approachReason),
        EDM58::BindingErrorName(binding.approachError),binding.approachFailedFieldId);
}
void PrintSphereInitialSlowRejection(const NCG76SphereGapBinding::Binding& binding,unsigned mode,int sourceG=76,unsigned sourceP=50U) noexcept {
    PrintParent(sourceG,sourceP,"event=INITIAL_SLOW_BINDING_REJECT B=%u reason=%s error=%s field=%u typedInvalid=1 discharge=0\n",
        mode,NCG76SphereGapBinding::ApproachReasonName(binding.initialSlowReason),
        EDM58::BindingErrorName(binding.initialSlowError),binding.initialSlowFailedFieldId);
}
void PrintSphereDeepFlushRejection(const NCG76SphereGapBinding::Binding& binding,unsigned mode,int sourceG=76,unsigned sourceP=50U) noexcept {
    PrintParent(sourceG,sourceP,"event=DEEP_FLUSH_BINDING_REJECT B=%u reason=%s error=%s field=%u typedInvalid=1 discharge=0\n",
        mode,NCG76SphereGapBinding::DeepFlushReasonName(binding.deepFlushReason),
        EDM58::BindingErrorName(binding.deepFlushError),binding.deepFlushFailedFieldId);
}
const char* RejectTypedBinding(NCG76SphereGapBinding::Binding& binding,unsigned mode,int sourceG,unsigned sourceP=50U) noexcept
{
    if(binding.approachReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        binding.config=NCG76SphereGapProcess::Config{};PrintSphereApproachRejection(binding,mode,sourceG,sourceP);
        return "TYPED_APPROACH_FIELD_INVALID";
    }
    if(binding.initialSlowReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        binding.config=NCG76SphereGapProcess::Config{};PrintSphereInitialSlowRejection(binding,mode,sourceG,sourceP);
        return "TYPED_INITIAL_SLOW_FIELD_INVALID";
    }
    if(binding.deepFlushReason==NCG76SphereGapBinding::DeepFlushReason::InvalidField){
        binding.config=NCG76SphereGapProcess::Config{};PrintSphereDeepFlushRejection(binding,mode,sourceG,sourceP);
        return "TYPED_DEEP_FLUSH_FIELD_INVALID";
    }
    return nullptr;
}
const char* HoldRouteName(const NCG76SphereCycle::Feedback& cycle,bool physical) noexcept
{
    using R=NCG76SphereCycle::HoldRoute;
    switch(cycle.holdRoute){
    case R::Unselected:return "UNSELECTED";
    case R::CapturedPoint:return "STOP_AT_CAPTURED_POINT";
    case R::TaperCenterline:return "VIA_TAPER_CENTER";
    case R::RetainedProcessPath:return physical&&cycle.retreatMode==2U?"B2_ORIGINAL_PATH":"RETAINED_PROCESS_PATH";
    default:return "UNKNOWN";
    }
}
const char* PhaseName(NCG76SphereCycle::Phase phase,const NCG76SphereCycle::Feedback* current=nullptr) noexcept {
    using P=NCG76SphereCycle::Phase;
    switch(phase){
    case P::ContourFinish:return "CONTOUR_FINISH";
    case P::ContourNominal:return "CONTOUR_NOMINAL";case P::Idle:return "IDLE";case P::InitialDepth:return "INITIAL_DEPTH";
    case P::InitialRetreat:return "INITIAL_RETREAT";case P::CircleEntry:return "CIRCLE_ENTRY";
    case P::Orbit:return "ORBIT";case P::ReturnCenter:return "RETURN_CENTER";
    case P::AdvanceCenter:return "ADVANCE_CENTER";case P::Settle:return "SETTLE";
    case P::HoldBrake:return "HOLD_BRAKE";case P::HoldSettle:return "HOLD_SETTLE";
    case P::HoldToCenter:return "HOLD_TO_CENTER";case P::HoldToStart:return "HOLD_TO_START";
    case P::HeldAtCapturedPoint:return "HELD_AT_CAPTURED_POINT";
    case P::HeldAtStart:
        if(current&&current->holdRecoveryPaused)return "HOLD_RECOVERY_PAUSED";
        if(current&&current->inspectionTraceCount)return "HELD_FOR_INSPECTION";
        return "HELD_AT_START";
    case P::ResumeToCenter:return "RESUME_TO_CENTER";
    case P::ResumeToAnchor:return "RESUME_TO_ANCHOR";case P::FaultBrake:return "FAULT_BRAKE";
    case P::FaultSettle:return "FAULT_SETTLE";case P::Complete:return "COMPLETE";case P::Fault:return "FAULT";
    case P::ResumeBrake:return "RESUME_BRAKE";
    case P::TimeLimitBrake:return "TIME_LIMIT_BRAKE";case P::TimeLimitSettle:return "TIME_LIMIT_SETTLE";
    case P::TimedHistoryReturn:return "D_HISTORY_RETURN";
    case P::TimedReturnCenter:return "D_RETURN_CENTER";
    case P::ReturnGapMachining:return "RETURN_GAP_MACHINING";
    case P::FlushBrake:return "FLUSH_BRAKE";case P::FlushSettle:return "FLUSH_SETTLE";
    case P::FlushLift:return "FLUSH_LIFT";case P::FlushReturn:return "FLUSH_RETURN";
    case P::FlushHoldBrake:return "FLUSH_HOLD_BRAKE";
    case P::GapHistorySettle:return "GAP_HISTORY_SETTLE";case P::GapHistory:return "GAP_HISTORY";
    case P::FlushToCenter:return "FLUSH_TO_CENTER";case P::FlushFromCenter:return "FLUSH_FROM_CENTER";
    case P::FlushPathRetreat:return "FLUSH_PATH_RETREAT";case P::FlushPathReturn:return "FLUSH_PATH_RETURN";
    case P::RecoveryBrake:return "HOLD_RECOVERY_BRAKE";case P::RecoverySettle:return "HOLD_RECOVERY_SETTLE";
    case P::RecoveryMove:return "HOLD_RECOVERY_PATH";case P::InspectionJog:return "HOLD_INSPECTION_JOG";
    case P::InspectionJogBrake:return "HOLD_INSPECTION_BRAKE";case P::InspectionJogReturn:return "HOLD_INSPECTION_RETURN";
    default:return "UNKNOWN";}
}
const char* RuntimeFaultName(std::uint32_t fault) noexcept {
    switch(fault){
    case 0U:return "NONE";case 1U:return "INPUT";case 2U:return "AUTHORITY";
    case 3U:return "CYCLE";case 4U:return "SETTLE";case 5U:return "PARENT_BIND_TIMEOUT";
    case 6U:return "CONTROL_INTENT";case 7U:return "START_POSITION_TIMEOUT";
    case 8U:return "START_TRAVEL";case 9U:return "FLUSH_PROCESS_SCOPE";case 10U:return "MACHINING_TIME_LIMIT";
    case 11U:return "SHORT_RETREAT_BOUNDARY_TIMEOUT";default:return "UNKNOWN";}
}
const char* CycleFaultName(NCG76SphereCycle::Fault fault) noexcept {
    using F=NCG76SphereCycle::Fault;
    switch(fault){
    case F::None:return "NONE";case F::InvalidRequest:return "INVALID_REQUEST";
    case F::SourceLost:return "SOURCE_LOST";case F::PdoLost:return "PDO_LOST";
    case F::PowerNotInhibited:return "POWER_NOT_INHIBITED";case F::Clock:return "CLOCK";
    case F::PhysicalSequence:return "PHYSICAL_SEQUENCE";case F::IntentSequence:return "INTENT_SEQUENCE";
    case F::Numeric:return "NUMERIC";case F::TravelLimit:return "TRAVEL_LIMIT";
    case F::SettleTimeout:return "SETTLE_TIMEOUT";case F::CycleTimeout:return "CYCLE_TIMEOUT";
    case F::RepeatedHold:return "REPEATED_HOLD";case F::Cancelled:return "CANCELLED";
    case F::TimeLimit:return "MACHINING_TIME_LIMIT";
    case F::ReturnHandoffState:return "RETURN_HANDOFF_STATE";
    case F::ReturnHandoffCount:return "RETURN_HANDOFF_COUNT";
    case F::FlushPathLocate:return "FLUSH_PATH_LOCATE";
    case F::FlushPathEndpoint:return "FLUSH_PATH_ENDPOINT";
    case F::FlushArcTravel:return "FLUSH_ARC_TRAVEL";
    case F::FlushArcProfile:return "FLUSH_ARC_PROFILE";
    case F::FlushLegCount:return "FLUSH_LEG_COUNT";
    case F::FlushAxisBudget:return "FLUSH_AXIS_BUDGET";
    case F::ContourCenter:return "CONTOUR_CENTER";
    case F::HoldCapture:return "HOLD_CAPTURE";
    case F::ReturnAdvance:return "RETURN_ADVANCE";
    case F::ShortRetreatBoundaryTimeout:return "SHORT_RETREAT_BOUNDARY_TIMEOUT";
    case F::FlushHistoryUnavailable:return "FLUSH_HISTORY_UNAVAILABLE";
    default:return "UNKNOWN";}
}
bool FailedSphereFeedback(const MotionG76SphereFeedback& report) noexcept {
    return report.runtimeFault||report.cycle.fault!=NCG76SphereCycle::Fault::None||
        (report.terminal&&!report.completed);
}
void PrintShortRetreatBoundary(const char* event,const MotionG76SphereFeedback& report,
    const MotionG76SphereFeedback& previous,int sourceG,unsigned sourceP) noexcept
{
    const auto phase=static_cast<NCG76SphereCycle::Phase>(report.shortRetreatBoundaryPhase);
    PrintParent(sourceG,sourceP,"event=SHORT_RETREAT_BOUNDARY_%s session=%llu tick=%llu phase=%s waiting=%u elapsedUs=%llu previousElapsedUs=%llu timeoutUs=%llu shortValid=%u shortActive=%u sourceSequence=%llu GAP=%.6f demandMmMin=%.6f localProgressMm=%.9f localLengthMm=%.9f commandX=%.5f commandY=%.5f commandZ=%.5f commandC=%.5f commandU=%.5f commandV=%.5f actualX=%.5f actualY=%.5f actualZ=%.5f actualC=%.5f actualU=%.5f actualV=%.5f stopped=%u evidence=CONSUMED_RT_SOURCE discharge=0\n",
        event,static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(report.cycle.tick),
        PhaseName(phase),report.shortRetreatBoundaryWaiting?1U:0U,
        static_cast<unsigned long long>(report.shortRetreatBoundaryElapsedUs),
        static_cast<unsigned long long>(previous.shortRetreatBoundaryElapsedUs),
        static_cast<unsigned long long>(report.shortRetreatBoundaryTimeoutUs),
        report.shortRetreatBoundaryShortValid?1U:0U,report.shortRetreatBoundaryShortActive?1U:0U,
        static_cast<unsigned long long>(report.processShadow.sourceSequence),
        report.shortRetreatBoundaryVoltageV,report.shortRetreatBoundaryDemandMmMin,
        report.cycle.phaseProgressMm,report.cycle.phaseLengthMm,
        report.commandMCS[0],report.commandMCS[1],report.commandMCS[2],report.commandMCS[3],report.commandMCS[4],report.commandMCS[5],
        report.actualMCS[0],report.actualMCS[1],report.actualMCS[2],report.actualMCS[3],report.actualMCS[4],report.actualMCS[5],
        report.shortRetreatBoundaryStopped?1U:0U);
}
// Diagnostic-only readback remains useful after the RT failure revokes its
// owner/epoch. It never grants motion or releases the NC completion barrier.
void PrintSphereRuntimeFailure(const MotionG76SphereFeedback& report,
    const NCG76SphereCycle::Request& request,int line,int sourceG=76,unsigned sourceP=50U) noexcept {
    PrintParent(sourceG,sourceP,"event=FAULT session=%llu line=%d tick=%llu phase=%s nominal=%s cycleFault=%u cause=%s runtimeFault=%u gate=%s started=%u alarm=%u axis=%d discharge=0\n",
        static_cast<unsigned long long>(report.session),line,static_cast<unsigned long long>(report.inputSequence),
        PhaseName(report.cycle.phase,&report.cycle),PhaseName(report.cycle.nominalPhase),static_cast<unsigned>(report.cycle.fault),
        CycleFaultName(report.cycle.fault),report.runtimeFault,
        RuntimeFaultName(report.runtimeFault),report.started?1U:0U,static_cast<unsigned>(report.runtimeAlarmCode),static_cast<int>(report.runtimeAlarmAxis));
    const auto& clock=report.cycle.clockFault;
    if(report.cycle.fault==NCG76SphereCycle::Fault::Clock&&clock.valid){
        // RT freezes the first violating sample before fault containment.
        // Format it here on the NC owner; later cancellation cannot replace
        // the original clock evidence with a new sample or owner rejection.
        PrintParent(sourceG,sourceP,"event=CLOCK_FAULT session=%llu reasonBits=0x%02X previousTick=%llu currentTick=%llu previousPhysical=%llu currentPhysical=%llu discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned>(clock.reasonBits),
            static_cast<unsigned long long>(clock.previousTick),static_cast<unsigned long long>(clock.currentTick),
            static_cast<unsigned long long>(clock.previousPhysicalSequence),static_cast<unsigned long long>(clock.currentPhysicalSequence));
        PrintParent(sourceG,sourceP,"event=CLOCK_INTERVAL session=%llu previousNowUs=%llu currentNowUs=%llu deltaValid=%u deltaUs=%llu minimumUs=%llu maximumUs=%llu discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(clock.previousNowUs),
            static_cast<unsigned long long>(clock.currentNowUs),clock.deltaValid?1U:0U,
            static_cast<unsigned long long>(clock.deltaUs),static_cast<unsigned long long>(clock.minimumTickUs),
            static_cast<unsigned long long>(clock.maximumTickUs));
    }
    const auto& input=report.firstInputFault;
    if(input.valid){
        // This is RT's first failing sample, frozen before cancellation. A
        // later ALARM/owner change must not replace its source with a generic
        // NC AIR_GRANT rejection or with a newer physical input snapshot.
        PrintParent(sourceG,sourceP,"event=INPUT_FAULT session=%llu tick=%llu stage=%s gate=%s axis=%d flags=0x%08X validAxisMask=0x%02X statusWord=0x%04X mode=%d rawPosition=%d phaseBeforeFault=%s auxWork=%u emptyRxProved=%u consecutive=%u maxAllowed=%u discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.tick),
            MotionG76SphereInputStageName(input.stage),MotionG76SphereInputGateName(input.gate),
            static_cast<int>(input.axis),static_cast<unsigned>(input.flags),static_cast<unsigned>(input.validAxisMask),
            static_cast<unsigned>(input.statusWord),static_cast<int>(input.mode),static_cast<int>(input.rawPosition),
            PhaseName(input.phaseBeforeFault),input.returnGapWorkBeforeFault?1U:0U,input.emptyRxProved?1U:0U,
            static_cast<unsigned>(report.transportMissCount),static_cast<unsigned>(report.transportMissLimit));
        if (input.gate == MotionG76SphereInputGate::PdoCycleInvalid) {
            EtherCatPdoExchangeTrace exchange{};
            if (TryReadEtherCatPdoExchangeTrace(input.tick, exchange)) {
                PrintParent(sourceG,sourceP,"event=PDO_EXCHANGE session=%llu tick=%llu stage=%s detail=%u lrw=%d/%d dc=%d "
                    "txAcceptProved=%u rxAttempts=%u rxLen=%d nicOutcome=%lld nicError=0x%08X cleanEmptyProved=%u missProofFlags=0x%X\n",
                    static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.tick),
                    EtherCatPdoExchangeStageName(exchange.stage),exchange.detail,exchange.lrw,exchange.expectedLrw,exchange.dcWkc,
                    exchange.txAccepted ? 1U : 0U,
                    exchange.attempts,exchange.rxLength,
                    exchange.nicOutcome == ~0U ? -1LL : static_cast<long long>(exchange.nicOutcome),
                    exchange.nicError,exchange.cleanEmpty ? 1U : 0U,exchange.missProofFlags);
            } else {
                PrintParent(sourceG,sourceP,"event=PDO_EXCHANGE session=%llu tick=%llu stage=UNOBSERVED\n",
                    static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.tick));
            }
        }
        PrintParent(sourceG,sourceP,"event=INPUT_FAULT_CLOCK session=%llu inputTick=%llu physicalSequence=%llu nowUs=%llu clockFrequency=%llu discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.inputTick),
            static_cast<unsigned long long>(input.physicalSequence),static_cast<unsigned long long>(input.nowUs),
            static_cast<unsigned long long>(input.clockFrequency));
        PrintParent(sourceG,sourceP,"event=INPUT_FAULT_SCOPE session=%llu inputSession=%llu expectedSession=%llu inputEpoch=%llu expectedEpoch=%llu inputSegment=%llu expectedSegment=%llu inputSource=%u expectedSource=%u inputBlock=%d expectedBlock=%d discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.inputSession),
            static_cast<unsigned long long>(input.expectedSession),static_cast<unsigned long long>(input.inputIdentity.epoch),
            static_cast<unsigned long long>(report.identity.epoch),static_cast<unsigned long long>(input.inputIdentity.segmentId),
            static_cast<unsigned long long>(report.identity.segmentId),static_cast<unsigned>(input.inputIdentity.source),
            static_cast<unsigned>(report.identity.source),static_cast<int>(input.inputIdentity.sourceBlockId),
            static_cast<int>(report.identity.sourceBlockId));
    }
    // EDM386_GAP_FAULT_TRACE_BEGIN
    const auto& gap=report.firstGapInputFault;
    if(input.valid&&gap.captured){
        const auto& sample=gap.sample;
        const bool ageKnown=gap.readSucceeded&&sample.capturedAtUs&&input.nowUs>=sample.capturedAtUs;
        const bool frameAgeKnown=gap.frameCapturedUs&&input.nowUs>=gap.frameCapturedUs;
        PrintParent(sourceG,sourceP,"event=GAP_ADC_FAULT session=%llu tick=%llu read=%u raw=%d AD=%u device=%u seq=%llu capturedUs=%llu ageKnown=%u ageUs=%llu sampleReason=%s configured=%u hasSample=%u transport=%u clock=%u rtClock=%u rtSample=%u discharge=0\n",
            static_cast<unsigned long long>(report.session),static_cast<unsigned long long>(input.tick),
            gap.readSucceeded?1U:0U,sample.rawCode,sample.adIndex,sample.deviceId,
            static_cast<unsigned long long>(sample.sequence),static_cast<unsigned long long>(sample.capturedAtUs),
            ageKnown?1U:0U,static_cast<unsigned long long>(ageKnown?input.nowUs-sample.capturedAtUs:0ULL),
            EDMAnalogInput::ReasonName(sample.reason),sample.configured?1U:0U,sample.hasSample?1U:0U,
            sample.transportValid?1U:0U,sample.clockValid?1U:0U,sample.rtClockValid?1U:0U,sample.rtSampleValid?1U:0U);
        PrintParent(sourceG,sourceP,"event=GAP_ADC_RECEIPT session=%llu ready=%u state=%s reason=%s adapterSeq=%llu adapterCapturedUs=%llu matchesCurrent=%u frameSeq=%llu frameCapturedUs=%llu frameAgeKnown=%u frameAgeUs=%llu maxAgeUs=1500 discharge=0\n",
            static_cast<unsigned long long>(report.session),gap.sourceReady?1U:0U,
            EDM63::StateName(gap.adapterState),EDM63::ReasonName(gap.adapterReason),
            static_cast<unsigned long long>(gap.adapterSequence),static_cast<unsigned long long>(gap.adapterCapturedUs),
            gap.readSucceeded&&sample.sequence&&sample.capturedAtUs&&gap.adapterSequence==sample.sequence&&
                gap.adapterCapturedUs==sample.capturedAtUs?1U:0U,
            static_cast<unsigned long long>(gap.frameSequence),static_cast<unsigned long long>(gap.frameCapturedUs),
            frameAgeKnown?1U:0U,static_cast<unsigned long long>(frameAgeKnown?input.nowUs-gap.frameCapturedUs:0ULL));
        const bool profileValid=gap.profileConfigured&&EDMGapInput::Validate(gap.profile);
        const bool conversionObserved=gap.readSucceeded&&sample.hasSample&&profileValid;
        const auto conversion=conversionObserved?EDMGapInput::ConvertRawValidated(gap.profile,sample.rawCode):EDMGapInput::ConversionResult{};
        PrintParent(sourceG,sourceP,"event=GAP_ADC_CONVERSION session=%llu computed=%u profileValid=%u status=%s boardMv=%d gapMv=%d boardValid=%u zeroClamped=%u gapInRange=%u origin=FROZEN_FAULT_COPY acceptedBySource=UNCONFIRMED discharge=0\n",
            static_cast<unsigned long long>(report.session),conversionObserved?1U:0U,profileValid?1U:0U,
            conversionObserved?EDMGapInput::StatusName(conversion.inputStatus):"UNOBSERVED",conversion.boardVoltageMv,
            conversion.voltageMv,conversion.boardVoltageValid?1U:0U,conversion.zeroClamped?1U:0U,conversion.gapInRange?1U:0U);
        const auto& profile=gap.profile;
        PrintParent(sourceG,sourceP,"event=GAP_ADC_CALIBRATION session=%llu installed=%u revision=%u calibration=%u rawMin=%d rawMax=%d calRawMin=%d calRawMax=%d boardMinMv=%d boardMaxMv=%d zeroClampBoardUv=%u gainMillionths=%lld offsetMv=%d minMv=%d maxMv=%d discharge=0\n",
            static_cast<unsigned long long>(report.session),gap.profileConfigured?1U:0U,profile.profileRevision,profile.calibrationRevision,
            profile.rawMin,profile.rawMax,profile.calibrationRawMin,profile.calibrationRawMax,profile.boardMvAtMin,profile.boardMvAtMax,
            profile.zeroClampBoardUv,static_cast<long long>(profile.voltageGainMillionths),profile.voltageOffsetMv,profile.gap.minMv,profile.gap.maxMv);
    }
    // EDM386_GAP_FAULT_TRACE_END
    const auto& target=report.started?report.commandMCS:request.geometry.startMCS;
    for(unsigned axis=0U;axis<6U;++axis){
        if(!request.geometry.frame.translation.axisIdentity.exists[axis]||(request.concurrentSpindleMask&(1U<<axis)))continue;
        // Motion may tighten both tolerances to the installed axis windows.
        // Report the actual frozen RT values, not the NC request defaults.
        const bool rotary=EDM384Axes::IsRotary(request.geometry.frame.translation.axisIdentity,axis);
        const double tolerance=rotary?report.rotaryToleranceDeg:report.positionToleranceMm;
        const bool sampleValid=(report.inputValidAxisMask&(1U<<axis))!=0U;
        if(!sampleValid){
            PrintParent(sourceG,sourceP,"event=FAULT_AXIS session=%llu axis=%u actual=UNAVAILABLE target=%.12f error=UNAVAILABLE tolerance=%.12f unit=%s inWindow=UNKNOWN sampleValid=0 fallbackActual=%.12g discharge=0\n",
                static_cast<unsigned long long>(report.session),axis,target[axis],tolerance,
                rotary?"deg":"mm",report.actualMCS[axis]);
            continue;
        }
        const double error=report.actualMCS[axis]-target[axis];
        PrintParent(sourceG,sourceP,"event=FAULT_AXIS session=%llu axis=%u actual=%.12f target=%.12f error=%.12f tolerance=%.12f unit=%s inWindow=%u sampleValid=1 discharge=0\n",
            static_cast<unsigned long long>(report.session),axis,report.actualMCS[axis],target[axis],
            error,tolerance,rotary?"deg":"mm",std::isfinite(tolerance)&&tolerance>0.0&&
                std::isfinite(error)&&std::fabs(error)<=tolerance?1U:0U);
    }
}
}

bool NCManager::IsG76SphereBlock(const NCBlock& block) noexcept
{
    // Supported contour modes use the native parent for both simulated and physical input.
    // Explicit quadrant intent must reach typed rejection even for an AIR,
    // mixed-G or unknown-P source; it cannot fall through to legacy motion.
    return (NCGCodeSemantics::Contains(block,76)&&
            (block.has('J')||(block.has('P')&&(block.val('P')==50.0||NCG76SphereSource::IsBallScan(block)))))||
        NCG76TimedP11Source::IsOptIn(block,EDM382::Current().enabled);
}

bool NCManager::IsEDMProcessPathCandidateSameThread(const NCBlock& block) const noexcept
{
    return !m_edm94.latched&&IsEDM171AirGrantCurrentSameThread(true)&&
        (NCGCodeSemantics::Contains(block,1)||NCGCodeSemantics::Contains(block,2)||NCGCodeSemantics::Contains(block,3)||
         (EDM382::Current().enabled&&NCGCodeSemantics::Contains(block,33)));
}

bool NCManager::IsDeclaredHoldRecoveryPathSupportedSameThread(const NCBlock& block) const noexcept
{
    // EDM331 adapters retain their original exact execution/owner contract.
    // Ordinary CNC and legacy G76 batches need their own suspension adapter;
    // an explicit G181 must never be accepted and silently ignored there.
    return IsG76SphereBlock(block)||IsEDMProcessPathCandidateSameThread(block);
}

void NCManager::ExportHoldRecoveryTelemetrySameThread(NCHoldTelemetry::Image& image) const noexcept
{
    using namespace NCHoldTelemetry;
    image=Image{};
    image.declared=IsHoldRetreatDeclarationActiveSameThread();
    image.declaredSegments=GetHoldRetreatSegmentsSameThread();
    image.capabilities=Declaration|Config|CurrentParentRecovery|PreviousParentRecovery|InspectionXYZ;
    image.phase=Phase::Idle;
    if(!m_g76Sphere||!m_g76Sphere->active){
        if(GetState()==NCState::RUN||GetState()==NCState::HOLD)image.phase=Phase::Unsupported;
        return;
    }
    const auto& state=*m_g76Sphere;
    MotionG76SphereFeedback report{};
    if(!m_motion.ReadG76SphereFeedback(report)||!state.bound||report.session!=state.session||
       !SameIdentity(report.identity,state.identity)||!report.owner.Matches(state.owner)||
       report.cycle.session!=state.session||!report.cycle.holdRecoveryEnabled){
        image.phase=Phase::Unavailable;return;
    }
    const auto& cycle=report.cycle;
    image.currentSourceG=static_cast<std::uint32_t>(state.sourceG);
    image.parentSession=state.session;
    image.runtimeSupported=true;
    image.effectiveSegments=cycle.holdEffectiveCount;
    image.availableSegments=cycle.holdAvailableCount;
    image.holdSequence=cycle.holdSequence;
    image.phase=cycle.holdRecoveryPhase<=10U?static_cast<Phase>(cycle.holdRecoveryPhase):Phase::Fault;
    image.inspectionAxisMask=report.holdInspectionAxisMask;
    image.manualTraceValid=cycle.inspectionTraceValid;
    image.canJog=GetState()==NCState::HOLD&&IsExternalReadyInterlock()&&!report.terminal&&
        !CoordSys.IsManualFrameEnabled()&&!AlarmManager::GetInstance().HasAlarm()&&report.holdInspectionJogReady&&
        (image.phase==Phase::Held||image.phase==Phase::ManualJog);
    image.canResume=GetState()==NCState::HOLD&&IsExternalReadyInterlock()&&!report.terminal&&
        !CoordSys.IsManualFrameEnabled()&&!AlarmManager::GetInstance().HasAlarm()&&report.holdRecoveryResumeReady&&
        image.phase==Phase::Held;
    image.retreatAnchorValid=cycle.holdActive&&cycle.holdRecoveryPhase>=3U&&cycle.holdRecoveryPhase<=8U;
    image.processPointValid=image.retreatAnchorValid;
    for(unsigned axis=0U;axis<3U;++axis){
        image.retreatAnchorXYZ[axis]=report.holdRetreatAnchorMCS[axis];
        image.processPointXYZ[axis]=report.holdProcessPointMCS[axis];
    }
    if(report.runtimeFault||cycle.fault!=NCG76SphereCycle::Fault::None){
        image.phase=Phase::Fault;image.canJog=image.canResume=false;
        image.retreatAnchorValid=image.processPointValid=false;
    }
    if(!Valid(image)){
        // A torn/foreign/inconsistent observation cannot look like a valid
        // zero-segment declaration or give the UI a JOG/START permission.
        image.runtimeSupported=image.canJog=image.canResume=false;
        image.effectiveSegments=image.availableSegments=0U;
        image.inspectionAxisMask=0U;image.retreatAnchorValid=image.processPointValid=false;
        image.phase=Phase::Unavailable;
    }
}

void NCManager::ClearMachiningTimeTelemetrySameThread() noexcept
{
    if(m_g76Sphere)m_g76Sphere->timeTelemetryCleared=true;
}

void NCManager::ExportMachiningTelemetrySameThread(NCMachiningTelemetry::Image& image) const noexcept
{
    namespace T=NCMachiningTelemetry;
    image=T::Image{};image.phase=T::Phase::Idle;
    image.capabilities=T::TotalLimit|T::AdditionalMachining|T::HoldPause|T::P50FullSweep;
    if(!m_g76Sphere||m_g76Sphere->timeTelemetryCleared)return;
    const auto& s=*m_g76Sphere;
    if(!s.bound||!s.session)return;
    if(s.sourceG==76&&NCG76Mode::IsFixedRadius(s.sourceP))
        image.capabilities=T::TotalLimit|T::AdditionalMachining|T::HoldPause;
    MotionG76SphereFeedback report{};
    if(!m_motion.ReadG76SphereFeedback(report)||report.session!=s.session||
       !SameIdentity(report.identity,s.identity)||!report.owner.Matches(s.owner)||
       report.cycle.session!=s.session||!report.cycle.tick){
        if(s.active)image.phase=T::Phase::Unavailable;
        return;
    }
    if(report.started&&!UpdateG76SphereCompletionViewSameThread(report)){
        image.phase=T::Phase::Unavailable;return;
    }
    const auto& f=report.cycle;
    const bool timed=MotionG76SphereMachiningTime::TimedCompletionQualified(f,s.completionViewRequest);
    const bool exhausted=MotionG76SphereMachiningTime::RetryExhaustionQualified(f,s.completionViewRequest);
    const bool timeLimit=f.fault==NCG76SphereCycle::Fault::TimeLimit||
        (f.totalLimitUs&&f.totalTimerState==static_cast<std::uint8_t>(NCMachiningTime::TimerState::Expired));
    const bool fault=report.runtimeFault||f.fault!=NCG76SphereCycle::Fault::None;
    const bool completed=report.terminal&&report.completed&&!fault;
    // A completed prior row must not present its budget as the next row's
    // clock. Keep only the final program result or an explicit alarm receipt.
    if(!s.active&&!timeLimit&&!(completed&&GetState()==NCState::P_END)&&
       !(fault&&GetState()==NCState::ALARM))return;
    if(f.totalLimitUs!=s.request.totalLimitUs||f.additionalUs!=s.request.additionalUs||
       f.totalElapsedUs>f.totalLimitUs||f.additionalElapsedUs>f.additionalUs){
        image.phase=T::Phase::Unavailable;return;
    }
    const bool straightSideContourSource=s.sourceG==76&&NCG76OrbitContour::IsStraightSideContour(s.request.geometry);
    // A quadrant-restricted circle finishes on indexed boundary pieces.
    const bool circleContourSource=s.sourceG==76&&!straightSideContourSource&&NCG76OrbitContour::IsCircleContour(s.request.geometry);
    if(s.sourceG==76&&(!s.pathSource.has('P')||s.pathSource.val('P')!=static_cast<double>(s.sourceP)||
       ((circleContourSource||straightSideContourSource)?(s.request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
           NCG76OrbitContour::ModeP(s.request.geometry)!=s.sourceP||
           (NCG76Mode::IsBallRadialLiteral(s.sourceP)?NCG76BallScanPolicy::DirectionWord(s.pathSource)!=
                static_cast<double>(NCG76OrbitContour::RadialDirectionCount(s.request.geometry)):
            NCG76Mode::IsPolygon(s.sourceP)?(!s.pathSource.has('Q')||s.pathSource.val('Q')!=
                static_cast<double>(s.request.geometry.orbit.source.polygonSides)):
                s.request.geometry.orbit.source.polygonSides!=0U)||
           report.nominalKind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||f.completedLayers!=0U||
           (f.nominalPhase==NCG76SphereCycle::Phase::ContourNominal?
                f.layerIndex>=NCG76SphereRetreat::ContourApproachCount(s.request.geometry):
                straightSideContourSource&&f.nominalPhase==NCG76SphereCycle::Phase::ContourFinish?
                    f.layerIndex>=NCG76OrbitContour::FinishLegCount(s.request.geometry):f.layerIndex!=0U)||
           (circleContourSource&&f.nominalPhase==NCG76SphereCycle::Phase::ContourFinish)||
           (straightSideContourSource&&f.nominalPhase!=NCG76SphereCycle::Phase::ContourNominal&&
                f.nominalPhase!=NCG76SphereCycle::Phase::ContourFinish&&
                f.nominalPhase!=NCG76SphereCycle::Phase::CircleEntry&&
                f.nominalPhase!=NCG76SphereCycle::Phase::ReturnCenter&&
                f.nominalPhase!=NCG76SphereCycle::Phase::Idle)):
        s.sourceP==50U?(s.request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere||
           report.nominalKind!=NCG76SphereRuntimeGeometry::Kind::Sphere):
        NCG76Mode::IsBallSpiralLiteral(s.sourceP)?(NCG76SphereRuntimeGeometry::SphericalSpiralMode(s.request.geometry)!=s.sourceP||
           report.nominalKind!=NCG76SphereRuntimeGeometry::Kind::SphericalSpiral):true))){
        image.phase=T::Phase::Unavailable;return;
    }
    image.parentSession=s.session;image.sampleTick=f.tick;
    image.currentSourceG=static_cast<std::uint32_t>(s.sourceG);
    image.currentSourceP=s.sourceG==76?s.sourceP:0U;
    image.currentSourceLine=s.line>0?static_cast<std::uint32_t>(s.line):0U;
    if(s.pathSource.has('N')){
        const double n=s.pathSource.val('N');
        if(std::isfinite(n)&&n>=0.0&&n<=2147483647.0&&std::floor(n)==n)
            image.currentSequenceN=static_cast<std::int32_t>(n);
    }
    image.parentValid=image.runtimeSupported=true;image.active=s.active&&!report.terminal;
    if(s.sourceG==76&&s.sourceP==50U){image.layerIndex=f.layerIndex;image.layerCount=s.request.geometry.circleLayerCount;}
    const auto pause=[&](std::uint8_t value) noexcept {
        using P=NCMachiningTime::PauseReason;
        switch(static_cast<P>(value)){
        case P::None:return T::PauseReason::None;
        case P::Hold:return f.inspectionJogActive?T::PauseReason::InspectionJog:T::PauseReason::Held;
        case P::Flush:return T::PauseReason::Flush;
        case P::Gap:return T::PauseReason::GapRetreat;
        case P::Returning:return T::PauseReason::Returning;
        case P::Fault:return T::PauseReason::Terminated;
        case P::Qualification:return T::PauseReason::EndpointQualification;
        case P::Waiting:return T::PauseReason::NotStarted;
        default:return T::PauseReason::Terminated;
        }
    };
    if(s.request.orbitInspectionRounds){
        if(s.sourceG!=76||f.orbitRequiredPasses!=s.request.orbitInspectionRounds||
           f.orbitTargetPercentScaled!=s.completionViewRequest.orbitThresholdScaled||
           f.orbitRetryLimit!=s.completionViewRequest.orbitRetryLimit){image=T::Image{};image.phase=T::Phase::Unavailable;return;}
        image.capabilities|=T::OrbitCompletion;
        image.orbitCompletionState=f.orbitCompletionState;
        image.orbitCompletionFlags=T::OrbitEnabledFlag|(s.request.physicalZManual?0U:T::OrbitSimulationOnlyFlag)|
            (f.orbitCompletionActive?T::OrbitActiveFlag:0U)|(f.orbitPercentAvailable?T::OrbitRatioAvailableFlag:0U);
        image.orbitPercentScaled=f.orbitPercentScaled;image.orbitTargetPercentScaled=f.orbitTargetPercentScaled;
        image.orbitQualifiedPasses=f.orbitQualifiedPasses;image.orbitRequiredPasses=f.orbitRequiredPasses;
        image.orbitAttemptCount=f.orbitAttemptCount;
        image.orbitRetryLimit=f.orbitRetryLimit;
        image.orbitEvaluationFlags=(f.orbitEvaluation.lastAvailable?1U:0U)|(f.orbitEvaluation.lastAccepted?2U:0U);
        image.orbitFailedAttemptCount=f.orbitEvaluation.failedAttempts;
        image.orbitLastPercentScaled=f.orbitEvaluation.lastPercentScaled;
        image.orbitLastQualifiedBefore=f.orbitEvaluation.lastQualifiedBefore;
        image.orbitPeakQualifiedPasses=f.orbitEvaluation.peakQualified;
        if(f.orbitRetryLimit)image.capabilities|=T::OrbitRetryLimit;
    }
    image.total.configuredUs=f.totalLimitUs;image.total.elapsedUs=f.totalElapsedUs;
    image.total.remainingUs=f.totalLimitUs-f.totalElapsedUs;
    image.total.state=static_cast<T::TimerState>(f.totalTimerState);image.total.pauseReason=pause(f.totalPauseReason);
    image.additional.configuredUs=f.additionalUs;image.additional.elapsedUs=f.additionalElapsedUs;
    image.additional.remainingUs=f.additionalUs-f.additionalElapsedUs;
    image.additional.state=static_cast<T::TimerState>(f.additionalTimerState);image.additional.pauseReason=pause(f.additionalPauseReason);
    if(exhausted){image.phase=T::Phase::Complete;image.endReason=T::EndReason::ProcessUnqualified;}
    else if(timed){image.phase=T::Phase::Complete;image.endReason=T::EndReason::TimedCompleted;}
    else if(timeLimit){image.phase=T::Phase::TimeLimit;image.endReason=T::EndReason::TimeLimit;}
    else if(fault){image.phase=T::Phase::Fault;image.endReason=f.fault==NCG76SphereCycle::Fault::Cancelled?T::EndReason::Cancelled:T::EndReason::Fault;}
    else if(completed){image.phase=T::Phase::Complete;image.endReason=T::EndReason::Completed;}
    else if(f.holdActive){
        image.phase=f.holdRecoveryPhase>=6U&&f.holdRecoveryPhase<=8U?T::Phase::Returning:T::Phase::Held;
    }else if(f.timeLimitReached){image.phase=T::Phase::TimedFinishing;
    }else if(f.orbitCompletionActive){image.phase=T::Phase::FinishVerification;
    }else{
        using P=NCMachiningTime::TimePhase;
        switch(static_cast<P>(f.timePhase)){
        case P::Additional:image.phase=T::Phase::AdditionalMachining;break;
        case P::Finishing:image.phase=T::Phase::AdditionalFinishing;break;
        case P::Verification:image.phase=T::Phase::FinishVerification;break;
        default:image.phase=T::Phase::Machining;break;
        }
    }
    const auto& batch=s.dhBatch;const auto& scope=batch.scope;
    if(!batch.invalid&&NCG76DHBatchDiagnostic::Valid(scope)&&scope.run==s.run&&scope.cache==s.cache&&
       scope.epoch==static_cast<std::uint64_t>(s.epoch)&&scope.owner==static_cast<std::uint32_t>(s.owner.owner)&&
       scope.ownerGeneration==s.owner.generation&&batch.totals.completedParents){
        image.capabilities|=T::OrbitRunStatistics;
        image.orbitRunCompletedParents=batch.totals.completedParents;
        image.orbitRunInspectionPassed=batch.totals.inspectionPassed;
        image.orbitRunInspectionDisabled=batch.totals.inspectionDisabled;
        image.orbitRunTimedCompleted=batch.totals.timedCompleted;
        image.orbitRunRetryExhausted=batch.totals.retryExhausted;
    }
    if(!T::Valid(image)){
        image=T::Image{};image.phase=T::Phase::Unavailable;
        image.capabilities=T::TotalLimit|T::AdditionalMachining|T::HoldPause|T::P50FullSweep;
    }
}

// EDM333: only the NC owner reads the immutable source receipt. The RT
// channel supplies an exact running-parent proof; the interpreter cursor and
// unversioned m_Group fields are not executing-row evidence for this display.
bool NCManager::TryGetCommittedProcessParentDisplayPCSameThread(int& pc) const noexcept
{
    pc=-1;
    const auto mode=GetMode();const auto state=GetState();
    if(mode!=NCOperationMode::MEMORY||(state!=NCState::RUN&&state!=NCState::HOLD)||
       Close_System_Com_flag||!m_macroStack.empty()||m_isG66Active||!m_g76Sphere)return false;
    const auto& s=*m_g76Sphere;
    if(!s.active||!s.submitted||!s.bound||s.completed||!s.commit||!s.session||s.pc<0||
       (!NCFinishPolicy::IsProcessCode(s.sourceG)&&s.sourceG!=76)||
       !s.run||s.run!=m_pathCoreLiveBookkeeping.currentRunToken||!s.cache||
       s.cache!=GetBaseProgramCache().GetGeneration()||!s.owner.Matches(m_programMotionLease)||
       !m_motion.IsMotionOwnerLeaseCurrent(s.owner)||m_motion.GetCurrentExecutionEpoch()!=s.epoch||
       !s.identity.IsAssigned()||s.identity.source!=MotionCommandSource::NC_MEMORY||s.identity.epoch!=s.epoch)return false;
    const auto* source=GetBaseProgramCache().TryGetLine(s.pc);
    if(source==nullptr||source->sourceLineNumber!=s.line)return false;
    MotionG76SphereFeedback report{};
    if(!m_motion.ReadG76SphereFeedback(report)||report.session!=s.session||
       !SameIdentity(report.identity,s.identity)||!report.owner.Matches(s.owner)||report.cycle.session!=s.session||
       !report.accepted||!report.started||report.terminal||report.completed||report.runtimeFault||
       report.cycle.fault!=NCG76SphereCycle::Fault::None||GetMode()!=mode||GetState()!=state)return false;
    pc=s.pc;return true;
}

bool NCManager::TryG76SphereInspectionJogSameThread(int axis,int direction)
{
    if(GetMode()!=NCOperationMode::MEMORY||GetState()!=NCState::HOLD||!m_g76Sphere||
       !m_g76Sphere->active||!m_g76Sphere->bound)return false;
    auto& state=*m_g76Sphere;MotionG76SphereFeedback report{};
    if(!m_motion.ReadG76SphereFeedback(report)||report.session!=state.session||
       !SameIdentity(report.identity,state.identity)||!report.owner.Matches(state.owner)||
       !report.cycle.holdRecoveryEnabled)return false;
    // This branch handles inspection inputs only. It never acquires a JOG
    // owner, changes mode, thaws a translation, or releases the parent.
    ForceEDMPLCOutputsOffSameThread("HOLD_INSPECTION");
    if(report.terminal||!IsG76SphereScopeCurrentSameThread())return true;
    if(axis<0||axis>2||(direction!=1&&direction!=-1)){axis=-1;direction=0;}
    if(axis>=0){
        const auto& physical=m_motion.GetAxisContext(axis);
        if(!IsExternalReadyInterlock()||Homing.IsActive()||AlarmManager::GetInstance().HasAlarm()||
           CoordSys.IsManualFrameEnabled()||!physical.isExist||!physical.isServoOn||
           physical.isFault||physical.isLagAlarm||physical.axisType!=AxisType::LINEAR||
           (direction>0&&physical.positiveTravelBlocked)||(direction<0&&physical.negativeTravelBlocked)){
            axis=-1;direction=0;
        }
    }
    if(axis>=0&&!report.holdInspectionJogReady&&!report.cycle.inspectionJogActive)return true;
    if(m_g76InspectionJogSequence==(std::numeric_limits<std::uint64_t>::max)())return true;
    (void)m_motion.RequestG76SphereInspectionJog(state.session,state.identity,state.owner,
        report.cycle.holdSequence,axis,direction,++m_g76InspectionJogSequence);
    return true;
}

bool NCManager::ValidateEDMProcessPathBlockSameThread(const NCBlock& block,int pc,int line)
{
    const auto* source=GetBaseProgramCache().TryGetLine(pc);NCBlock literal{};unsigned mode=0U;
    CoordSys.CopyTranslationSnapshot(m_ncDispatchScratch->processValidationTranslation);
    int alarm=AlarmManager::NONE;
    if(!IsEDMProcessPathCandidateSameThread(block)||!source||(line&&source->sourceLineNumber!=line))
        alarm=AlarmManager::EDM_ADMIT_SOURCE_ROW;
    else if(!m_macroStack.empty()||m_isG66Active)alarm=AlarmManager::EDM_ADMIT_MACRO;
    else if(CoordSys.activePlane!=m_ncDispatchScratch->processValidationTranslation.rotationPlane)
        alarm=AlarmManager::EDM_ADMIT_PLANE;
    else if(DecodeProcessPath(source->parsedBlock,block,CoordSys.activePlane,CaptureG76SphereModalBSameThread(),
            literal,mode,EDM382::Current().enabled,&alarm))alarm=AlarmManager::NONE;
    if(alarm!=AlarmManager::NONE){
        PrintParent(block.gCode,"event=SOURCE_REJECT pc=%d alarm=%d discharge=0\n",pc,alarm);
        RejectG76SphereSameThread("PROCESS_PATH_SOURCE",alarm,source?source->sourceLineNumber:line);return false;
    }
    if(m_g76Sphere->active){RejectG76SphereSameThread("PROCESS_PARENT_STILL_ACTIVE",AlarmManager::EDM_ADMIT_PARENT_ACTIVE,
        source->sourceLineNumber);return false;}
    return true;
}

bool NCManager::PrepareEDMProcessPathTranslationSameThread(const NCBlock& block)
{ return PrepareG76SphereTranslationSameThread(block); }

WaitConditionFunc NCManager::StartEDMProcessPathSameThread(const NCBlock& block)
{ return StartG76SphereSameThread(block); }

bool NCManager::IsCompletedEDMProcessPathTerminalAllowedSameThread(const NCBlock& block,int expectedM)
{
    const auto& s=*m_g76Sphere;const int pc=GetActiveDispatchPC();
    const auto* row=GetBaseProgramCache().TryGetLine(pc);NCBlock literal{};
    // M00 is a nonpositioning checkpoint after this exact completed parent.
    // Timed contours also require their source-bound terminal proof for M30.
    const bool analytic=NCFinishPolicy::IsProcessCode(s.sourceG);
    const bool timed=MotionG76SphereMachiningTime::TimedCompletionQualified(s.feedback.cycle,s.completionViewRequest);
    const bool sphereCheckpoint=(expectedM==0||s.request.orbitInspectionRounds!=0U||timed)&&s.sourceG==76&&s.pathSource.has('P')&&
        s.pathSource.val('P')==50.0&&s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere;
    const bool ballScan=s.sourceG==76&&NCG76SphereSource::IsBallScan(s.pathSource)&&
        G76QuadrantSourceMatchesGeometry(s.pathSource,s.request.geometry);
    const bool timedContour=s.sourceG==76&&NCG76TimedP11Source::SupportedMode(static_cast<double>(s.sourceP))&&
        s.pathSource.has('P')&&s.pathSource.val('P')==static_cast<double>(s.sourceP)&&
        NCG76OrbitContour::ModeP(s.request.geometry)==s.sourceP&&NCG76TimedP11Source::IsOptIn(s.pathSource,s.request.physicalZManual)&&
        s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        NCG76Mode::ContourRetreatAllowed(s.request.retreatMode,s.request.physicalZManual);
    if((expectedM!=0&&expectedM!=30)||(!analytic&&!sphereCheckpoint&&!timedContour&&!ballScan)||!s.completed||!s.bound||!s.endpointCommitted||
        s.active||s.staged||s.submitted||!s.session||!s.commit||!s.identity.IsAssigned()||pc<=s.pc||
        !s.feedback.terminal||!s.feedback.completed||s.feedback.runtimeFault||
        s.feedback.cycle.phase!=NCG76SphereCycle::Phase::Complete||s.feedback.cycle.fault!=NCG76SphereCycle::Fault::None||
        !row||row->parsedBlock.error!=NCParseError::NONE||row->parsedBlock.isEmpty||row->parsedBlock.isBlockSkip||
        row->parsedBlock.dependsOnMacroState||row->parsedBlock.duplicateAddressMask||
        row->parsedBlock.controlType!=NCParsedControlType::NONE||row->parsedBlock.gCount!=0||row->parsedBlock.mCount!=1||
        row->parsedBlock.assignment.prefix!=0||!row->parsedBlock.assignment.indexExpression.empty()||
        !row->parsedBlock.assignment.valueExpression.empty()||row->parsedBlock.gotoStatement.conditional||
        !row->parsedBlock.gotoStatement.conditionExpression.empty()||!row->parsedBlock.gotoStatement.targetExpression.empty()||
        !NCPreparedBlockQueueShadow::TryBuildLiteralBlock(row->parsedBlock,literal)||!SameLiteral(literal,block)||
        literal.hasG||literal.gCount||literal.mCount!=1||literal.mCode[0]!=expectedM||literal.isGoto||
        !ExactProcessG(row->parsedBlock.mExpressions[0],expectedM))return false;
    if((expectedM==0||timedContour||sphereCheckpoint||ballScan)&&(!s.request.geometry.valid||!s.feedback.accepted||!s.feedback.started||
        s.identity.source!=MotionCommandSource::NC_MEMORY||s.identity.epoch!=s.epoch||
        s.identity.sourceBlockId!=static_cast<MotionSourceBlockId>(s.pc)||s.feedback.session!=s.session||
        s.feedback.cycle.session!=s.session||!s.feedback.cycle.tick||s.feedback.cycle.holdActive||s.feedback.cycle.held||
        !SameIdentity(s.feedback.identity,s.identity)||!s.feedback.owner.Matches(s.owner)||
        s.feedback.nominalKind!=s.request.geometry.kind||
        ((s.sourceG==1||s.sourceG==33)&&s.request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Line)||
        ((s.sourceG==2||s.sourceG==3)&&s.request.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Arc)||
        (sphereCheckpoint&&(!s.request.geometry.circleLayerCount||
            (!timed&&s.feedback.cycle.completedLayers!=s.request.geometry.circleLayerCount)))||
        !OrbitTerminalQualified(s.feedback.cycle,s.completionViewRequest)||
        !FinishTerminalQualified(s.feedback.cycle,s.finishRequiredCount)||
        !MotionG76SphereMachiningTime::TerminalQualified(s.feedback.cycle,s.completionViewRequest)))return false;
    if(s.sourceG==76&&!IsG76OrbitFeedCurrentSameThread())return false;
    if(s.sourceG==76&&!G76QuadrantSourceMatchesGeometry(s.pathSource,s.request.geometry))return false;
    if(ballScan){
        const auto* parent=GetBaseProgramCache().TryGetLine(s.pc);
        NCG76SphereSource::Words words{};
        if(!parent||parent->sourceLineNumber!=s.line||s.timeTelemetryCleared||
           !SameNCTranslationSnapshot(s.frame,s.request.geometry.frame.translation)||
           NCG76SphereSource::Decode(parent->parsedBlock,s.prepared.inheritedBSource,words,s.request.physicalZManual)!=
                NCG76SphereSource::Status::Ok||!SameLiteral(words.authored,s.pathSource)||
           !BallTargetMatches(words,s.request.geometry)||words.requestedB!=s.request.retreatMode||
           NCG76BallScanPolicy::TopDown(words.authored)!=s.request.ballTopDown||
           s.prepared.requestedB!=s.request.retreatMode||
           words.explicitB!=s.prepared.explicitB||words.inheritedB!=s.prepared.inheritedB)return false;
    }
    if(s.request.orbitInspectionRounds){
        const auto* parent=GetBaseProgramCache().TryGetLine(s.pc);std::uint32_t rounds=0U;
        if(!parent||parent->sourceLineNumber!=s.line||!SameLiteral(s.orbitCompletionSource,s.pathSource)||
           !NCOrbitCompletionPolicy::Decode(parent->parsedBlock,s.pathSource,rounds,s.request.physicalZManual)||rounds!=s.request.orbitInspectionRounds||
           !s.orbitCompletionBinding.ready||
           s.feedback.cycle.orbitTargetPercentScaled!=s.completionViewRequest.orbitThresholdScaled||
           s.feedback.cycle.orbitRetryLimit!=s.completionViewRequest.orbitRetryLimit)return false;
    }
    if(timedContour){
        const auto* parent=GetBaseProgramCache().TryGetLine(s.pc);
        NCG76TimedP11Source::Words words{};NCMachiningTime::Config time{};
        if(!parent||parent->sourceLineNumber!=s.line||s.timeTelemetryCleared||
           !SameNCTranslationSnapshot(s.frame,s.request.geometry.frame.translation)||
           !NCG76SphereRuntimeGeometry::Valid(s.request.geometry)||
           NCG76TimedP11Source::Decode(parent->parsedBlock,s.pathSource,s.prepared.inheritedBSource,words,s.request.physicalZManual)!=
                NCG76TimedP11Source::Status::Ok||words.inspectionRounds!=s.request.orbitInspectionRounds||words.requestedB!=s.request.retreatMode||
           s.prepared.requestedB!=s.request.retreatMode||
           !NCMachiningTimePolicy::Decode(parent->parsedBlock,s.pathSource,time,s.request.physicalZManual)||
           !NCMachiningTime::SameConfig(time,s.machiningTime)||
           !MotionG76SphereMachiningTime::Matches(time,s.request)||
           !TimedP11SourceMatchesGeometry(words,time,s.request.geometry,s.request.feedMmMin,m_edmProcessProfile.vectorAxialLayerStepMm)||
           s.feedback.cycle.completedLayers!=0U||
           (!timed&&(s.feedback.cycle.layerIndex!=((time.additionalUs||s.request.orbitInspectionRounds)?0U:NCG76OrbitContour::NominalLegCountFor(s.request.geometry)-1U)||
           s.feedback.cycle.nominalPhase!=((time.additionalUs||s.request.orbitInspectionRounds)?NCG76SphereCycle::Phase::ReturnCenter:
                NCG76SphereCycle::Phase::ContourNominal)))||
           words.explicitB!=s.prepared.explicitB||words.inheritedB!=s.prepared.inheritedB||
           (words.inheritedB&&(words.inheritedBSource.committed.run!=s.run||
            words.inheritedBSource.committed.cache!=s.cache||
            !words.inheritedBSource.committed.lease.Matches(s.owner)||
            words.inheritedBSource.commit>=s.commit)))return false;
    }
    for(const auto& word:row->parsedBlock.gExpressions)if(!word.empty())return false;
    for(std::size_t i=1U;i<row->parsedBlock.mExpressions.size();++i)
        if(!row->parsedBlock.mExpressions[i].empty())return false;
    for(char c='A';c<='Z';++c)if((literal.has(c)&&(c!='N'||!std::isfinite(literal.val(c))))||
        (!row->parsedBlock.has(c)&&!row->parsedBlock.expression(c).empty())||
        row->parsedBlock.expression(c).find('\0')!=std::string::npos)return false;
    if(m_mode!=NCOperationMode::MEMORY||m_state!=NCState::RUN||m_isG66Active||!m_macroStack.empty()||
        Homing.IsActive()||IsFeedHoldActive()||m_g80.active||m_g76Orbit->active||m_pathFeed.pending||m_pathArc.pending||
        m_pathReplay.pending||m_pathHold.armed||m_pathHold.bound||m_cncFeed.active||m_cncFeed.selected||m_cncFeed.count||
        m_gapDryRun.active||m_gapPath.active||m_gapWindow.active||m_edm94.latched||CoordSys.IsManualFrameEnabled()||
        !IsG76SphereScopeCurrentSameThread()||m_motion.HasPendingSafetyOrRecoveryRequests()||
        !m_motion.IsGroupNCDrained()||!m_motion.IsGroupDone()||m_motion.GetCommandIngressSize()||m_motion.GetCommandReplaySize()||
        !m_motion.HasExactExecutionDrainAcknowledgement(s.epoch,s.owner))return false;
    if(!MotionG76SphereMachiningTime::CompletedEndpointQualified(s.feedback,s.completionViewRequest))return false;
    for(unsigned a=0U;a<8U;++a){
        if(s.request.concurrentSpindleMask&(1U<<a))continue;
        if(!SameDouble(CoordSys.commandedMCS[a],s.endpoint[a])||
           !SameDouble(s.endpoint[a],s.feedback.endpointMCS[a]))return false;
    }
    auto& ledger=m_edm171Air->ledger; // Reuse persistent owner-thread scratch, not the NC stack.
    if(!m_blockLifecycleLedger.TryGetSnapshot(s.dispatch,ledger)||!ledger.programCommitted||
        ledger.programCommit.sequence!=s.commit||ledger.dispatchId!=s.dispatch||ledger.sourceLineNumber!=s.line||
        ledger.motionSegmentCount!=1U||ledger.terminalFailure||ledger.motionFailedCount||!ledger.terminalSuccess||
        ledger.motionCompletedCount!=1U||ledger.motionTerminalCount!=1U||
        !ledger.motionSegments[0U].completed||!ledger.motionSegments[0U].terminal||
        !SameIdentity(ledger.motionSegments[0U].identity,s.identity))return false;
    return true;
}

NCG76SphereSource::ModalB NCManager::CaptureG76SphereModalBSameThread() const noexcept
{
    NCG76SphereSource::ModalB value{};value.value=m_g76Modal.mode;value.valid=m_g76Modal.valid;
    value.commit=m_g76Modal.commit;value.committed.run=m_g76Modal.run;value.committed.cache=m_g76Modal.cache;
    value.committed.lease=m_g76Modal.lease;value.current.run=m_pathCoreLiveBookkeeping.currentRunToken;
    value.current.cache=GetBaseProgramCache().GetGeneration();value.current.lease=m_programMotionLease;
    return value;
}

void NCManager::RejectG76SphereSameThread(const char* reason,int alarm,int sourceLine,int axisIndex,
    const MotionG76SphereFeedback* runtimeReceipt)
{
    const auto session=(m_g76Sphere->active||m_g76Sphere->staged||
        (m_g76Sphere->submitted&&!m_g76Sphere->completed))?m_g76Sphere->session:0ULL;
    const int line=sourceLine?sourceLine:m_g76Sphere->line;
    const bool submitted=m_g76Sphere->submitted&&!m_g76Sphere->completed;
    m_g76PowerInhibited=true;ForceEDMPLCOutputsOffSameThread("P50_REJECT");
    m_g76Sphere->process=NCG76SphereProcess::Envelope{};
    m_g76Sphere->gapShadow=NCG76SphereGapProcess::Feedback{};
    if(m_g76Sphere->submitted)
        (void)m_motion.RevokeG76SphereProcessShadow(m_g76Sphere->session,m_g76Sphere->identity,m_g76Sphere->owner);
    m_g76Sphere->gapShadowRevoked=true;m_g76Sphere->gapBinding.ready=false;
    m_g76Sphere->active=m_g76Sphere->staged=m_g76Sphere->resumePending=false;
    // A confirmed RT emission belongs to one submitted segment and one exact
    // alarm. All containment and NC state changes apply to both routes.
    if(!submitted||!EDMRuntimeAlarm::AlreadyReported(runtimeReceipt,session,m_g76Sphere->identity,
        m_g76Sphere->owner,m_g76Sphere->request.geometry.frame.translation.generation,line,alarm,axisIndex))
        AlarmManager::GetInstance().Trigger(alarm,line,axisIndex);
    ChangeState(NCState::ALARM);
    MotionG76SphereFeedback stopped{};
    const bool deadlineAlreadyStopped=submitted&&m_g76Sphere->bound&&
        (alarm==AlarmManager::EDM_MACHINING_TIME_LIMIT||alarm==AlarmManager::EDM_SHORT_RETREAT_BOUNDARY_TIMEOUT)&&
        m_motion.ReadG76SphereFeedback(stopped)&&
        SameIdentity(stopped.identity,m_g76Sphere->identity)&&stopped.owner.Matches(m_g76Sphere->owner)&&
        stopped.translationGeneration==m_g76Sphere->request.geometry.frame.translation.generation&&
        ((alarm==AlarmManager::EDM_MACHINING_TIME_LIMIT&&
          MotionG76SphereMachiningTime::TimeLimitStoppedQualified(stopped,m_g76Sphere->request))||
         (alarm==AlarmManager::EDM_SHORT_RETREAT_BOUNDARY_TIMEOUT&&
          MotionG76SphereShortRetreat::StoppedQualified(stopped,m_g76Sphere->request)));
    if(submitted&&!deadlineAlreadyStopped)m_motion.RequestEmergencyStopAllAxes();
    PrintParent(m_g76Sphere->sourceG,m_g76Sphere->sourceP,"event=REJECT session=%llu line=%d alarm=%d axis=%d reason=%s discharge=0\n",
        static_cast<unsigned long long>(session),line,alarm,axisIndex,reason?reason:"UNSPECIFIED");
}

bool NCManager::ValidateG76SphereBlockSameThread(const NCBlock& block,int pc,int line)
{
    const auto* source=GetBaseProgramCache().TryGetLine(pc);
    const bool physicalGap=EDM382::Current().enabled;
    if(NCG76TimedP11Source::IsOptIn(block,physicalGap)){
        NCG76TimedP11Source::Words words{};
        const auto status=source?NCG76TimedP11Source::Decode(source->parsedBlock,block,
            CaptureG76SphereModalBSameThread(),words,physicalGap):NCG76TimedP11Source::Status::InvalidSource;
        if(!source||(line&&source->sourceLineNumber!=line)||status!=NCG76TimedP11Source::Status::Ok||
           !SameLiteral(block,words.authored)||!m_macroStack.empty()||m_isG66Active||
           CoordSys.isInchMode||CoordSys.activePlane!=17){
            int sourceAlarm=AlarmManager::EDM_ADMIT_LITERAL;
            if(!source||(line&&source->sourceLineNumber!=line))sourceAlarm=AlarmManager::EDM_ADMIT_SOURCE_ROW;
            else if(!m_macroStack.empty()||m_isG66Active)sourceAlarm=AlarmManager::EDM_ADMIT_MACRO;
            else if(CoordSys.isInchMode)sourceAlarm=AlarmManager::EDM_ADMIT_UNITS;
            else if(CoordSys.activePlane!=17)sourceAlarm=AlarmManager::EDM_ADMIT_CONTOUR_PLANE;
            else if(status==NCG76TimedP11Source::Status::UnresolvedModalB)sourceAlarm=AlarmManager::EDM_ADMIT_B_INHERIT;
            else if(status==NCG76TimedP11Source::Status::UnsupportedBlock)sourceAlarm=AlarmManager::EDM_ADMIT_SOURCE_WORDS;
            else if(status==NCG76TimedP11Source::Status::InvalidScalar&&!(block.val('R')>0.0))sourceAlarm=AlarmManager::EDM_ADMIT_R_INVALID;
            else if(status==NCG76TimedP11Source::Status::InvalidScalar&&block.has('K')&&(block.val('K')< -180.0||block.val('K')>180.0))sourceAlarm=AlarmManager::EDM_ADMIT_K_INVALID;
            else if(status==NCG76TimedP11Source::Status::InvalidScalar)sourceAlarm=AlarmManager::EDM_ADMIT_F_INVALID;
            else if(status==NCG76TimedP11Source::Status::InvalidProcessOption||status==NCG76TimedP11Source::Status::InvalidSource)
                sourceAlarm=EDMAdmissionSourceAlarm::Rejected(source->parsedBlock,block,physicalGap,
                    status==NCG76TimedP11Source::Status::InvalidProcessOption?AlarmManager::EDM_ADMIT_B_INVALID:AlarmManager::EDM_ADMIT_LITERAL);
            RejectG76SphereSameThread("G76_SOURCE",sourceAlarm,source?source->sourceLineNumber:line);return false;
        }
        if(m_g76Sphere->active){RejectG76SphereSameThread("PARENT_STILL_ACTIVE",AlarmManager::EDM_ADMIT_PARENT_ACTIVE,
            source->sourceLineNumber);return false;}
        return true;
    }
    NCG76SphereSource::Words words{};
    const auto modal=CaptureG76SphereModalBSameThread();
    const auto status=source?NCG76SphereSource::Decode(source->parsedBlock,modal,words,physicalGap):
        NCG76SphereSource::Status::InvalidSource;
    bool valid=source&&(!line||source->sourceLineNumber==line)&&status==NCG76SphereSource::Status::Ok&&
        IsG76SphereBlock(block)&&block.hasG&&block.gCount==1&&block.gCode==76&&block.gCodes[0]==76&&
        block.mCount==0&&!block.isEmpty&&!block.isGoto&&!block.isBlockSkip&&
        block.gotoTarget==words.authored.gotoTarget&&m_macroStack.empty()&&!m_isG66Active;
    for(char c='A';c<='Z'&&valid;++c)valid=block.has(c)==words.authored.has(c)&&
        SameDouble(block.val(c),words.authored.val(c));
    for(int i=0;i<NC_MAX_G_CODES_PER_BLOCK&&valid;++i)valid=block.gCodes[i]==words.authored.gCodes[i];
    for(int i=0;i<NC_MAX_M_CODES_PER_BLOCK&&valid;++i)valid=block.mCode[i]==words.authored.mCode[i];
    if(!valid){
        int sourceAlarm=AlarmManager::EDM_ADMIT_LITERAL;
        if(!source||(line&&source->sourceLineNumber!=line))sourceAlarm=AlarmManager::EDM_ADMIT_SOURCE_ROW;
        else if(!m_macroStack.empty()||m_isG66Active)sourceAlarm=AlarmManager::EDM_ADMIT_MACRO;
        else if(status==NCG76SphereSource::Status::UnresolvedModalB)sourceAlarm=AlarmManager::EDM_ADMIT_B_INHERIT;
        else if(status==NCG76SphereSource::Status::UnsupportedBlock)sourceAlarm=AlarmManager::EDM_ADMIT_SOURCE_WORDS;
        else if(status==NCG76SphereSource::Status::InvalidScalar&&!(block.val('R')>0.0))sourceAlarm=AlarmManager::EDM_ADMIT_R_INVALID;
        else if(status==NCG76SphereSource::Status::InvalidScalar&&!NCG76Mode::IsBallRadialLiteral(block.val('P'))&&
                !(block.val('K')>0.0))sourceAlarm=AlarmManager::EDM_ADMIT_P50_STEP;
        else if(status==NCG76SphereSource::Status::InvalidScalar)sourceAlarm=AlarmManager::EDM_ADMIT_F_INVALID;
        else if(status==NCG76SphereSource::Status::InvalidProcessOption||status==NCG76SphereSource::Status::InvalidSource){
            const double b=block.val('B');
            const bool invalidBallB=NCG76SphereSource::IsBallScan(block)&&
                (block.has('B')||NCG76SphereSource::ValidModalB(modal))&&
                !NCG76Mode::BallRetreatAllowed(block.has('B')?b:modal.value);
            const bool badB=invalidBallB||(block.has('B')&&(b<0.0||b>4.0||std::floor(b)!=b));
            sourceAlarm=EDMAdmissionSourceAlarm::Rejected(source->parsedBlock,block,physicalGap,
                badB?AlarmManager::EDM_ADMIT_B_INVALID:AlarmManager::EDM_ADMIT_LITERAL);
        }
        RejectG76SphereSameThread("G76_SOURCE",sourceAlarm,source?source->sourceLineNumber:line);return false;
    }
    // A nonzero committed mode is never silently downgraded to B0.
    // The ball scan decoder checks its own set; B1 remains unavailable for P50.
    if(!NCG76SphereRetreat::ValidMode(words.requestedB)){RejectG76SphereSameThread("P50_B_PROCESS_NOT_RELEASED",AlarmManager::EDM_ADMIT_B_INVALID,
        source->sourceLineNumber);return false;}
    if(m_g76Sphere->active){RejectG76SphereSameThread("P50_PARENT_STILL_ACTIVE",AlarmManager::EDM_ADMIT_PARENT_ACTIVE,
        source->sourceLineNumber);return false;}
    return true;
}

bool NCManager::IsPhysicalEDMDispatchSameThread(const NCBlock& block) const noexcept
{
    return m_mode==NCOperationMode::MEMORY && m_state==NCState::RUN && EDM382::Current().enabled &&
        NCG76PhysicalGapAdmission::Authored(block) && m_macroStack.empty() && !m_isG66Active &&
        (IsG76SphereBlock(block)||IsEDMProcessPathCandidateSameThread(block));
}

bool NCManager::DeferUnpublishedEDMDispatchSameThread(int alarm) noexcept
{
    auto& r=m_edmDispatchRetry;
    const auto& s=*m_g76Sphere;
    const auto limit=m_edmProcessProfile.maxMissedPdoCycles;
    const auto startTick=r.dispatch?r.startTick:m_edmDispatchStartTick;
    if(!IsPhysicalEDMDispatchSameThread(s.pathSource)||s.active||s.submitted||s.identity.IsAssigned()||
       !s.dispatch||s.dispatch!=m_currentExecutingBlockDispatchId||s.pc!=GetActiveDispatchPC()||
       !s.run||s.run!=m_pathCoreLiveBookkeeping.currentRunToken||s.cache!=GetBaseProgramCache().GetGeneration()||
       !s.epoch||m_motion.GetCurrentExecutionEpoch()!=s.epoch||s.owner.owner!=MotionOwner::AUTO||
       !s.owner.Matches(m_programMotionLease)||!m_motion.IsMotionOwnerLeaseCurrent(s.owner)||
       m_motion.HasPendingSafetyOrRecoveryRequests()||!m_motion.IsGroupDone()||m_motion.GetCommandIngressSize()||m_motion.GetCommandReplaySize()||
       m_motion.GetMotionFeedbackOverflowCount()||m_motion.GetMotionFeedbackProducerNoticeOverflowCount()||
       m_motionFeedbackSequenceGapCount||!Healthy(m_blockLifecycleLedger)||
       IsFeedHoldActive()||AlarmManager::GetInstance().HasAlarm()||
       m_motion.ClassifyEDMDispatchPdoRetryWindow(startTick,limit)==MotionCore::EDMDispatchPdoWindow::Unqualified)return false;
    auto& ledger=m_ncDispatchScratch->readAheadLedger;
    if(!m_blockLifecycleLedger.TryGetSnapshot(s.dispatch,ledger)||
       ledger.state!=NCBlockLifecycleState::DISPATCHED||ledger.sourceLineNumber!=s.line||
       ledger.programTarget.sourcePC!=s.pc||ledger.programTarget.cacheGeneration!=s.cache||
       ledger.programCommitted||ledger.motionSegmentCount||ledger.motionCaptureOverflow||ledger.terminal)return false;
    if(!r.dispatch){
        LARGE_INTEGER now{},frequency{};
        if(!RtQueryPerformanceFrequency(&frequency)||frequency.QuadPart<=0||
           frequency.QuadPart>(std::numeric_limits<std::int64_t>::max)()/5||
           !RtQueryPerformanceCounter(&now)||now.QuadPart<=0)return false;
        r.dispatch=s.dispatch;r.startTick=startTick;r.run=s.run;r.cache=s.cache;r.pc=s.pc;r.line=s.line;
        r.owner=s.owner;r.epoch=s.epoch;r.maxMisses=limit;r.alarm=alarm;
        r.tuning=m_edmProcessTuningGeneration;r.recipe=m_recipe.Current().generation;
        r.clockFrequency=frequency.QuadPart;r.clockStart=r.clockLast=now.QuadPart;
        CoordSys.CopyTranslationSnapshot(r.frame);
        RtPrintf("[EDM-DISPATCH] event=WAIT_PDO line=%d dispatch=%llu startTick=%llu maxMisses=%u motionSubmitted=0\n",
            r.line,static_cast<unsigned long long>(r.dispatch),static_cast<unsigned long long>(r.startTick),
            static_cast<unsigned>(r.maxMisses));
    }else if(r.dispatch!=s.dispatch||r.epoch!=s.epoch||!r.owner.Matches(s.owner))return false;
    r.deferred=true;r.readyForDispatch=false;
    return true;
}

void NCManager::RetireUnpublishedEDMDispatchSameThread() noexcept
{
    auto& r=m_edmDispatchRetry;
    if(!r.dispatch)return;
    auto& ledger=m_ncDispatchScratch->readAheadLedger;
    if(m_blockLifecycleLedger.TryGetSnapshot(r.dispatch,ledger)&&ledger.state==NCBlockLifecycleState::DISPATCHED&&
       !ledger.programCommitted&&!ledger.motionSegmentCount&&ledger.programTarget.cacheGeneration==r.cache&&
       ledger.programTarget.sourcePC==r.pc)
        m_blockLifecycleLedger.MarkNCDispatchFailed(r.dispatch,static_cast<std::uint32_t>(r.alarm));
    if(m_g76Sphere&&m_g76Sphere->dispatch==r.dispatch&&!m_g76Sphere->submitted)m_g76Sphere->staged=false;
    r.dispatch=0ULL;r.deferred=false;
}

void NCManager::CheckUnpublishedEDMDispatchSameThread() noexcept
{
    auto& r=m_edmDispatchRetry;
    if(!r.dispatch)return;
    if(m_mode!=NCOperationMode::MEMORY||m_state!=NCState::RUN||IsFeedHoldActive()||
       m_motion.HasPendingSafetyOrRecoveryRequests()||
       AlarmManager::GetInstance().HasAlarm()){
        RetireUnpublishedEDMDispatchSameThread();return;
    }
    LARGE_INTEGER now{};
    const bool clockRead=RtQueryPerformanceCounter(&now)&&now.QuadPart>=r.clockLast;
    r.clockLast=now.QuadPart;
    auto& frame=m_ncDispatchScratch->processValidationTranslation;
    CoordSys.CopyTranslationSnapshot(frame);
    int alarm=AlarmManager::NONE;
    if(!clockRead)alarm=AlarmManager::EDM_ADMIT_WAIT_CLOCK;
    else if(now.QuadPart-r.clockStart>5*r.clockFrequency)alarm=AlarmManager::EDM_ADMIT_WAIT_TIMEOUT;
    else if(r.run!=m_pathCoreLiveBookkeeping.currentRunToken)alarm=AlarmManager::EDM_ADMIT_WAIT_RUN;
    else if(r.cache!=GetBaseProgramCache().GetGeneration())alarm=AlarmManager::EDM_ADMIT_WAIT_CACHE;
    else if(r.pc!=GetActiveDispatchPC())alarm=AlarmManager::EDM_ADMIT_WAIT_PC;
    else if(r.epoch!=m_motion.GetCurrentExecutionEpoch())alarm=AlarmManager::EDM_ADMIT_WAIT_EPOCH;
    else if(!r.owner.Matches(m_programMotionLease)||!m_motion.IsMotionOwnerLeaseCurrent(r.owner))alarm=AlarmManager::EDM_ADMIT_WAIT_OWNER;
    else if(r.recipe!=m_recipe.Current().generation)alarm=AlarmManager::EDM_ADMIT_WAIT_RECIPE;
    else if(r.tuning!=m_edmProcessTuningGeneration)alarm=AlarmManager::EDM_ADMIT_WAIT_TUNING;
    else if(!SameNCTranslationSnapshot(frame,r.frame))alarm=AlarmManager::EDM_ADMIT_WAIT_FRAME;
    else if(!m_motion.IsGroupDone())alarm=AlarmManager::EDM_ADMIT_WAIT_GROUP;
    else{
        const auto evidence=m_motion.ClassifyEDMDispatchPdoRetryWindow(r.startTick,r.maxMisses);
        r.readyForDispatch=evidence==MotionCore::EDMDispatchPdoWindow::Retryable;
        if(evidence!=MotionCore::EDMDispatchPdoWindow::Unqualified)return;
        alarm=AlarmManager::EDM_ADMIT_WAIT_PDO;
    }
    const int line=r.line;
    r.alarm=alarm;
    RtPrintf("[EDM-DISPATCH] event=WAIT_REJECT line=%d dispatch=%llu alarm=%d\n",
        line,static_cast<unsigned long long>(r.dispatch),alarm);
    RetireUnpublishedEDMDispatchSameThread();
    AlarmManager::GetInstance().Trigger(alarm,line);
    m_state=NCState::ALARM;
}

void NCManager::ResumeUnpublishedEDMDispatchSameThread(const NCBlock& block,int pc)
{
    auto& s=*m_g76Sphere;
    auto& ledger=m_ncDispatchScratch->readAheadLedger;
    const auto* row=GetBaseProgramCache().TryGetLine(pc);
    if(!row||row->sourceLineNumber!=s.line||s.line!=m_edmDispatchRetry.line||
       s.dispatch!=m_currentExecutingBlockDispatchId||!SameLiteral(s.pathSource,block)||
       !IsPhysicalEDMDispatchSameThread(block)||s.submitted||s.active||s.identity.IsAssigned()||
       s.dispatch!=m_edmDispatchRetry.dispatch||s.pc!=pc||!m_motion.IsGroupDone()||
       m_motion.GetCommandIngressSize()||m_motion.GetCommandReplaySize()||
       !m_blockLifecycleLedger.TryGetSnapshot(s.dispatch,ledger)||ledger.state!=NCBlockLifecycleState::DISPATCHED||
       ledger.programTarget.cacheGeneration!=s.cache||ledger.programTarget.sourcePC!=pc||ledger.sourceLineNumber!=s.line||
       ledger.programCommitted||ledger.motionSegmentCount||ledger.motionCaptureOverflow||ledger.terminal){
        RejectG76SphereSameThread("UNPUBLISHED_DISPATCH_SCOPE",AlarmManager::EDM_ADMIT_WAIT_DISPATCH);return;
    }
    const auto evidence=m_motion.ClassifyEDMDispatchPdoRetryWindow(m_edmDispatchRetry.startTick,m_edmDispatchRetry.maxMisses);
    if(evidence==MotionCore::EDMDispatchPdoWindow::Busy){
        m_edmDispatchRetry.deferred=true;m_edmDispatchRetry.readyForDispatch=false;return;
    }
    if(evidence!=MotionCore::EDMDispatchPdoWindow::Retryable){
        RejectG76SphereSameThread("UNPUBLISHED_DISPATCH_PDO",AlarmManager::EDM_ADMIT_WAIT_PDO);return;
    }
    // Earlier block setup has already run. Repeat only the unpublished stage.
    if(s.staged){
        m_waitCallback=StartG76SphereSameThread(block);
    }else{
        if(!PrepareFixedTranslationMotionSameThread(block,block.gCode))return;
        CapturePendingCommandState(pc);
        m_waitCallback=DispatchSingleGCode(block,block.gCode);
    }
    if(!m_edmDispatchRetry.deferred)UpdateSystemVariables();
}

bool NCManager::PrepareG76SphereTranslationSameThread(const NCBlock& block)
{
    const int pc=GetActiveDispatchPC();const auto* source=GetBaseProgramCache().TryGetLine(pc);
    const bool processPath=NCFinishPolicy::IsProcessCode(block.gCode);
    const bool physicalZManual=EDM382::Current().enabled;
    const bool timedContour=NCG76TimedP11Source::IsOptIn(block,physicalZManual);
    const bool ballScan=!processPath&&NCG76SphereSource::IsBallScan(block);
    if(!processPath&&!timedContour)PrintSphereMemoryStage("NC_PREPARE_ENTER",pc);
    if(processPath?!ValidateEDMProcessPathBlockSameThread(block,pc,source?source->sourceLineNumber:0):
        !ValidateG76SphereBlockSameThread(block,pc,source?source->sourceLineNumber:0))return false;
    if(EDM382::Current().configurationInvalid){
        RejectG76SphereSameThread("PHYSICAL_Z_CONFIG_INVALID_RESTART_REQUIRED",
            EDM382::FileAlarm(EDM382::Current(),AlarmManager::EDM_PROCESS_CONFIG_INVALID),source->sourceLineNumber);return false;
    }
    if(physicalZManual){
        const int line=source->sourceLineNumber;
        if(!EDM382::Valid(EDM382::Current())||!NCG76PhysicalGapAdmission::Authored(block)){
            RejectG76SphereSameThread("PHYSICAL_GAP_SOURCE",AlarmManager::EDM_ADMIT_PHYSICAL_DECL,line);return false;
        }
        if(!IsPhysicalLiveRecipeSelectionCurrentSameThread()){
            RejectG76SphereSameThread("E_CONDITION_SELECTION",AlarmManager::EDM_ADMIT_RECIPE_SELECTION,line);return false;
        }
        for(unsigned index=0U;index<8U;++index){
            const auto& axis=m_motion.GetAxisContext(static_cast<int>(index));
            if((index<3U&&(!axis.isExist||axis.axisType!=AxisType::LINEAR))||(index>=6U&&axis.isExist)||
               (index>=3U&&index<6U&&axis.isExist&&static_cast<unsigned>(axis.axisType)>2U)){
                RejectG76SphereSameThread("PHYSICAL_AXIS_LAYOUT",AlarmManager::EDM_ADMIT_AXIS_LAYOUT,line,static_cast<int>(index));
                return false;
            }
        }
        const auto& profile=m_edmGapChannel.GetProfile();
        if(profile.source!=EDMGap::Source::PHYSICAL){
            RejectG76SphereSameThread("GAP_AD_SOURCE",AlarmManager::EDM_ADMIT_AD_SOURCE,line);return false;
        }
        if(!profile.calibrationConfirmed){
            RejectG76SphereSameThread("GAP_AD_CALIBRATION",AlarmManager::EDM_ADMIT_AD_CALIBRATION,line);return false;
        }
        if(!EDMGapInput::Validate(profile)){
            RejectG76SphereSameThread("GAP_AD_PROFILE",AlarmManager::EDM_ADMIT_AD_PROFILE,line);return false;
        }
    }
    // Allocate NC-only preparation storage once per parent; no large temporary
    // session is constructed on the NC stack or on any servo callback.
    std::unique_ptr<G76SphereNCState> next(new G76SphereNCState{});
    if(m_g76Sphere)next->dhBatch=m_g76Sphere->dhBatch;
    m_g76Sphere=std::move(next);auto& s=*m_g76Sphere;
    PublishCompletedMacroReceiptSameThread();
    s.pc=pc;s.line=source->sourceLineNumber;s.dispatch=m_currentExecutingBlockDispatchId;
    s.sourceG=processPath?block.gCode:76;
    s.sourceP=processPath?0U:(timedContour||ballScan)?static_cast<unsigned>(block.val('P')):50U;s.pathSource=block;
    const auto reject=[this](const char* reason,int alarm,int axis=-1){RejectG76SphereSameThread(reason,alarm,0,axis);return false;};
    if(!NCMachiningTimePolicy::Decode(source->parsedBlock,block,s.machiningTime,physicalZManual))
        return reject("MACHINING_TIME_LITERAL",AlarmManager::EDM_ADMIT_TIME_DH);
    s.request.totalLimitUs=s.machiningTime.totalLimitUs;s.request.additionalUs=s.machiningTime.additionalUs;
    if(!processPath){
        std::uint32_t rounds=0U;
        if(!NCOrbitCompletionPolicy::Decode(source->parsedBlock,block,rounds,physicalZManual))
            return reject("ORBIT_COMPLETION_LITERAL",AlarmManager::EDM_ADMIT_ORBIT_L);
        s.orbitCompletionSource=block;
        s.orbitCompletionBinding=NCOrbitCompletionBinding::Capture(m_recipe,rounds);
        if(!s.orbitCompletionBinding.ready){
            PrintParent(s.sourceG,s.sourceP,"event=ORBIT_COMPLETION_CONFIG_REJECT line=%d E=%u lSource=%s requiredPasses=%u reason=RECIPE_BINDING\n",
                s.line,m_recipe.Current().eCode,block.has('L')?"EXPLICIT":"DEFAULT",rounds);
            return reject("ORBIT_COMPLETION_RATIO_REQUIRES_CONFIRMED_E_FIELD",AlarmManager::EDM_ADMIT_ORBIT_CONDITION);
        }
        s.request.orbitInspectionRounds=static_cast<std::uint8_t>(rounds);
        s.request.orbitThresholdScaled=rounds?static_cast<std::uint32_t>(s.orbitCompletionBinding.value):0U;
        s.request.orbitRetryLimit=rounds?s.orbitCompletionBinding.retryLimit:0U;
    }

    if(processPath&&!NCFinishPolicy::Decode(source->parsedBlock,block,s.finishRequiredCount))
        return reject("FINISH_PARAMETER_LITERAL",AlarmManager::EDM_ADMIT_FINISH_L);
    if(m_mode!=NCOperationMode::MEMORY)return reject("NC_MODE",AlarmManager::EDM_ADMIT_NC_MODE);
    if(m_state!=NCState::RUN)return reject("NC_STATE",AlarmManager::EDM_ADMIT_NC_STATE);
    const bool physicalG76=physicalZManual&&!processPath;
    if(!IsEDM171AirGrantCurrentSameThread(processPath,physicalG76?pc:-1,physicalG76?s.dispatch:0ULL))
        return reject("START_GRANT",AlarmManager::EDM_ADMIT_GRANT);
    if(!s.dispatch||s.dispatch<=m_g76Confirmation.dispatch||pc<m_g76Confirmation.firstPC)return reject("DISPATCH_SCOPE",AlarmManager::EDM_ADMIT_DISPATCH_SCOPE);
    // A one-block grant follows this dispatch through any unpublished PDO
    // retry and through the active parent. A new dispatch needs its own M00.
    if(m_g76Confirmation.physicalG76PC>=0)m_g76Confirmation.physicalG76Dispatch=s.dispatch;
    if(Homing.IsActive())return reject("HOME_ACTIVE",AlarmManager::EDM_ADMIT_HOME_ACTIVE);
    if(IsFeedHoldActive())return reject("HOLD_ACTIVE",AlarmManager::EDM_ADMIT_HOLD_ACTIVE);
    if(m_motion.HasPendingSafetyOrRecoveryRequests())return reject("SAFETY_OR_RECOVERY",AlarmManager::EDM_ADMIT_RECOVERY_PENDING);
    if(m_g80.active)return reject("G80_ACTIVE",AlarmManager::EDM_ADMIT_INSPECTION_PATH);
    if(m_g76Orbit->active||m_pathFeed.pending||m_pathArc.pending||m_pathReplay.pending||
       m_pathHold.armed||m_pathHold.bound||m_cncFeed.active||m_cncFeed.selected||m_cncFeed.count)return reject("OTHER_PATH_ACTIVE",AlarmManager::EDM_ADMIT_OTHER_PATH);
    if(m_gapDryRun.active||m_gapPath.active||m_gapWindow.active||m_edm94.latched)return reject("GAP_TEST_ACTIVE",AlarmManager::EDM_ADMIT_GAP_FIXTURE);
    if(CoordSys.toolRadiusMode!=40)return reject("CUTTER_ACTIVE",AlarmManager::EDM_ADMIT_CUTTER_ACTIVE);
    if(CoordSys.IsManualFrameEnabled())return reject("MANUAL_FRAME",AlarmManager::EDM_ADMIT_MANUAL_FRAME);
    if(m_cutterLine.leadOutRequired)return reject("CUTTER_LEADOUT",AlarmManager::EDM_ADMIT_CUTTER_ACTIVE);
    s.run=m_pathCoreLiveBookkeeping.currentRunToken;s.cache=GetBaseProgramCache().GetGeneration();
    s.owner=m_motion.GetMotionOwnerLease();s.epoch=m_motion.GetCurrentExecutionEpoch();
    if(!s.run||!s.cache)return reject("RUN_SOURCE",AlarmManager::EDM_ADMIT_RUN_SOURCE);
    if(!s.owner.IsValid()||s.owner.owner!=MotionOwner::AUTO||!s.owner.Matches(m_programMotionLease))return reject("OWNER",AlarmManager::EDM_ADMIT_OWNER);
    if(!s.epoch)return reject("EPOCH",AlarmManager::EDM_ADMIT_EPOCH);
    unsigned spindleMask=0U;
    if(!GetEDMConcurrentSpindleMaskSameThread(spindleMask)||(spindleMask&&!physicalZManual))
        return reject("CONCURRENT_SPINDLE_SCOPE",AlarmManager::EDM_ADMIT_SPINDLE_SCOPE);
    s.request.concurrentSpindleMask=spindleMask;
    if(!m_motion.IsGroupDone())return reject("GROUP_BUSY",AlarmManager::EDM_ADMIT_GROUP_BUSY);
    if(m_motion.GetCommandIngressSize())return reject("INGRESS_BUSY",AlarmManager::EDM_ADMIT_INGRESS_BUSY);
    if(m_motion.GetCommandReplaySize())return reject("REPLAY_BUSY",AlarmManager::EDM_ADMIT_REPLAY_BUSY);
    if(m_motion.GetMotionFeedbackOverflowCount())return reject("FEEDBACK_OVERFLOW",AlarmManager::EDM_ADMIT_FEEDBACK_OVERFLOW);
    if(m_motion.GetMotionFeedbackProducerNoticeOverflowCount())return reject("NOTICE_OVERFLOW",AlarmManager::EDM_ADMIT_NOTICE_OVERFLOW);
    if(m_motionFeedbackSequenceGapCount)return reject("FEEDBACK_SEQUENCE",AlarmManager::EDM_ADMIT_FEEDBACK_SEQUENCE);
    if(!Healthy(m_blockLifecycleLedger))return reject("LEDGER",AlarmManager::EDM_ADMIT_LEDGER);
    if(!m_motion.IsGroupNCDrained()||!m_motion.HasExactExecutionDrainAcknowledgement(s.epoch,s.owner)){
        if(DeferUnpublishedEDMDispatchSameThread(AlarmManager::PATH_EXECUTION_NOT_READY))return false;
        return reject("EXACT_DRAIN_OWNER_OR_TRANSPORT",AlarmManager::EDM_ADMIT_DRAIN);
    }
    s.dhBatch.Bind({s.run,s.cache,static_cast<std::uint64_t>(s.epoch),s.owner.generation,
        static_cast<std::uint32_t>(s.owner.owner)});
    CoordSys.CopyTranslationSnapshot(s.frame);
    // Every admitted source in this owner uses a frozen signed GAP binding;
    // unrelated rapid timing cannot invalidate its dimensional/travel scope.
    if(!CoordSys.IsTranslationRunBound())return reject("FRAME_UNBOUND",AlarmManager::EDM_ADMIT_FRAME_UNBOUND);
    if(!CoordSys.IsTranslationRunCurrent())return reject("FRAME_STALE",AlarmManager::EDM_ADMIT_FRAME_STALE);
    if(!IsNCTranslationSnapshotValid(s.frame))return reject("FRAME_INVALID",AlarmManager::EDM_ADMIT_FRAME_INVALID);
    if(!IsPathCoreLiveNativeConfigCurrentSameThread(true))return reject("NATIVE_CONFIG",AlarmManager::EDM_ADMIT_NATIVE_STALE);
    NCG76SphereCoordinates::Point8 start{};
    for(unsigned a=0U;a<8U;++a)start[a]=CoordSys.commandedMCS[a];
    double orbitFeedMmMin=0.0;
    if(!processPath){
        // Physical G76 geometry is admitted against the machining profile. A
        // programmed F is a separate cap on nominal cutting and orbit motion.
        s.gapBinding=NCG76SphereGapBinding::Capture(m_recipe,m_edmProcessProfile,
            m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly,false,true,physicalZManual);
        if(!s.gapBinding.ready||!s.gapBinding.config.orbitFeedsEnabled){
            PrintParent(s.sourceG,s.sourceP,"event=ORBIT_BINDING_REJECT reason=%s error=%s field=%u discharge=0\n",
                NCG76SphereGapBinding::ReasonName(s.gapBinding.reason),
                EDM58::BindingErrorName(s.gapBinding.error),s.gapBinding.failedFieldId);
            return reject("G76_ORBIT_REQUIRES_FROZEN_GAP_RECIPE",ProcessBindingAlarm(s.gapBinding.reason));
        }
        if(block.has('F')&&(!CaptureCncFeedValueSameThread(block,s.feed,physicalZManual)||
           !s.feed.programmed||!SameDouble(s.feed.feedMMMin,block.val('F'))))
            return reject("G76_CURRENT_BLOCK_F",AlarmManager::EDM_ADMIT_F_INVALID);
        if(physicalZManual||!block.has('F')){
            if(!NCG76SphereGapProcess::ResolveOrbitMachiningCeiling(s.gapBinding.config,s.sourceP,s.processMotionCeiling))
                return reject("G76_PARAMETER_FEED",AlarmManager::EDM_ADMIT_ORBIT_FEED);
            orbitFeedMmMin=s.processMotionCeiling;
        }else orbitFeedMmMin=s.feed.feedMMMin;
    }
    if(processPath){
        NCBlock literal{};unsigned mode=0U;const auto modal=CaptureG76SphereModalBSameThread();
        NCG76SphereCoordinates::FrozenFrame pathFrame{};
        if(!DecodeProcessPath(source->parsedBlock,block,s.frame.rotationPlane,modal,literal,mode,physicalZManual))
            return reject("PROCESS_PATH_SOURCE",AlarmManager::EDM_ADMIT_LITERAL);
        // E parameters and native pump bases own the motion ceiling. An
        // optional F is captured only from this authored block and caps its
        // nominal machining speed; an omitted F never reads modal F.
        s.gapBinding=NCG76SphereGapBinding::Capture(m_recipe,m_edmProcessProfile,
            m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly,true,false,physicalZManual);
        if(const char* typed=RejectTypedBinding(s.gapBinding,mode,s.sourceG,s.sourceP)){
            const int code=s.gapBinding.approachReason==NCG76SphereGapBinding::ApproachReason::InvalidField?
                AlarmManager::EDM_ADMIT_APPROACH_FIELD:s.gapBinding.initialSlowReason==NCG76SphereGapBinding::ApproachReason::InvalidField?
                AlarmManager::EDM_ADMIT_SLOW_FIELD:AlarmManager::EDM_ADMIT_DEEP_FIELD;
            return reject(typed,code);
        }
        if(physicalZManual){
            if(mode>4U)return reject("PHYSICAL_MANUAL_REQUIRES_B0_B4",AlarmManager::EDM_ADMIT_B_INVALID);
            s.request.physicalZManual=true;
        }
        if(!s.gapBinding.ready||!s.gapBinding.config.enabled||!s.gapBinding.config.signedMotionEnabled||
            !NCG76SphereGapProcess::ResolveParameterMotionCeiling(s.gapBinding.config,s.processMotionCeiling)){
            PrintParent(s.sourceG,s.sourceP,"event=PARAMETER_BINDING_REJECT reason=%s error=%s field=%u discharge=0\n",
                NCG76SphereGapBinding::ReasonName(s.gapBinding.reason),EDM58::BindingErrorName(s.gapBinding.error),s.gapBinding.failedFieldId);
            return reject("PROCESS_PATH_REQUIRES_FROZEN_GAP_RECIPE",ProcessBindingAlarm(s.gapBinding.reason));
        }
        if(block.has('F')&&(!CaptureCncFeedValueSameThread(block,s.feed,physicalZManual)||!s.feed.programmed||
            !SameDouble(s.feed.feedMMMin,literal.val('F'))))
            return reject("PROCESS_PATH_CURRENT_F_CAP",AlarmManager::EDM_ADMIT_F_INVALID);
        ProcessAxisTargetPolicy384 targetPolicy{};
        for(unsigned axis=0U;axis<6U;++axis)if(s.frame.axisIdentity.exists[axis]){
            const auto& configured=m_motion.GetAxisContext(static_cast<int>(axis));
            targetPolicy.startPulse[axis]=configured.logicalCmdPos.Load();
            targetPolicy.pulsePerNative[axis]=configured.resolution_PPR/configured.finalLead;
            targetPolicy.rotaryModulo[axis]=configured.rotaryModulo;
            targetPolicy.shortestPath[axis]=configured.axisType==AxisType::ROTARY&&configured.useShortestPath;
        }
        const auto frameStatus=NCG76SphereCoordinates::BuildFrame(s.frame,start,pathFrame,physicalZManual);
        if(frameStatus!=NCG76SphereCoordinates::Status::Ok)return reject("PROCESS_FRAME",ProcessFrameAlarm(frameStatus));
        if(s.sourceG==33){
            using Error=NCG33Helix::Error;
            Error error{};
            if(!NCG33Helix::Build(literal,pathFrame,s.processMotionCeiling,s.request.geometry,&error)){
                int alarm=AlarmManager::EDM_ADMIT_PATH_GEOMETRY;
                switch(error){
                case Error::AxisUnavailable:alarm=AlarmManager::EDM_G33_AXIS_MISSING;break;
                case Error::AxisNotRotary:alarm=AlarmManager::EDM_G33_AXIS_TYPE;break;
                case Error::Target:alarm=AlarmManager::EDM_G33_LINEAR_TRAVEL;break;
                case Error::Lead:alarm=AlarmManager::EDM_G33_LEAD;break;
                case Error::Selector:alarm=AlarmManager::EDM_G33_SELECTOR;break;
                case Error::Precision:alarm=AlarmManager::EDM_ADMIT_COORD_PRECISION;break;
                case Error::Eccentric:alarm=AlarmManager::EDM_ADMIT_COORD_ECCENTRIC;break;
                case Error::Travel:alarm=AlarmManager::EDM_ADMIT_MOTION_TRAVEL;break;
                default:break;
                }
                return reject("G33_HELIX_GEOMETRY",alarm);
            }
        }else if(!BuildProcessPath(literal,pathFrame,s.processMotionCeiling,s.request.geometry,&targetPolicy))
            return reject("PROCESS_PATH_GEOMETRY",s.sourceG==1?AlarmManager::EDM_ADMIT_PATH_GEOMETRY:AlarmManager::EDM_ADMIT_ARC_GEOMETRY);
        if(physicalZManual&&!NCG76PhysicalGapAdmission::MatchesSource(s.sourceG,s.sourceP,s.request.geometry,mode))
            return reject("PHYSICAL_GAP_SOURCE_GEOMETRY_OR_RETREAT",AlarmManager::EDM_ADMIT_RETREAT_BIND);
        // These provenance fields are shared; no P50 preparation or sphere
        // descriptor is fabricated for a real line or circular source.
        s.prepared.requestedB=mode;s.prepared.explicitB=block.has('B');s.prepared.inheritedB=!block.has('B')&&modal.valid;
        if(s.prepared.inheritedB)s.prepared.inheritedBSource=modal;
    }else if(timedContour){
        NCG76TimedP11Source::Words words{};
        NCG76SphereCoordinates::FrozenFrame pathFrame{};
        if(NCG76TimedP11Source::Decode(source->parsedBlock,block,CaptureG76SphereModalBSameThread(),words,physicalZManual)!=NCG76TimedP11Source::Status::Ok)
            return reject("CONTOUR_SOURCE",AlarmManager::EDM_ADMIT_LITERAL);
        const auto frameStatus=NCG76SphereCoordinates::BuildFrame(s.frame,start,pathFrame,physicalZManual);
        if(frameStatus!=NCG76SphereCoordinates::Status::Ok)return reject("CONTOUR_FRAME",ProcessFrameAlarm(frameStatus));
        if(words.authored.has('F')&&!SameDouble(words.feedMmMin,s.feed.feedMMMin))
            return reject("CONTOUR_FEED",AlarmManager::EDM_ADMIT_F_INVALID);
        const auto target=ContourTargetOrDirection(words,pathFrame);
        const bool finish=s.machiningTime.additionalUs!=0ULL||s.request.orbitInspectionRounds!=0U;
        if(words.taperMode==1U){
            double axialDepth=0.0,growDepth=0.0,leadFraction=0.0;
            const NCG76SphereCoordinates::Point3 begin{{pathFrame.programStart[0],pathFrame.programStart[1],pathFrame.programStart[2]}};
            const auto depth=NCG76OrbitContour::EvaluateTaperDepth(s.sourceP,begin,target,words.radiusProgramMm,
                words.taperMode,words.taperAngleDeg,axialDepth,growDepth,leadFraction,physicalZManual);
            if(depth!=NCG76OrbitContour::TaperDepthStatus::Ok){
                const bool insufficient=depth==NCG76OrbitContour::TaperDepthStatus::InsufficientDepth;
                const char* reason=insufficient?"INSUFFICIENT_TAPER_DEPTH":"P11_P17_TAPER_DEPTH_OR_PRECISION";
                const int alarm=insufficient?static_cast<int>(AlarmManager::EDM_TAPER_DEPTH_INSUFFICIENT):
                    static_cast<int>(AlarmManager::EDM_ADMIT_TAPER_PRECISION);
                PrintParent(s.sourceG,s.sourceP,"event=TAPER_CONFIG_REJECT session=%llu mode=%u angleDeg=%.9f radiusProgramMm=%.9f availableAxialDepthProgramMm=%.9f requiredConeHeightProgramMm=%.9f availableCenterLeadProgramMm=%.9f startX=%.9f startY=%.9f startZ=%.9f targetX=%.9f targetY=%.9f targetZ=%.9f reason=%s alarm=%d discharge=0\n",
                    static_cast<unsigned long long>(s.session),words.taperMode,words.taperAngleDeg,words.radiusProgramMm,
                    axialDepth,growDepth,axialDepth-growDepth,begin[0],begin[1],begin[2],target[0],target[1],target[2],reason,alarm);
                return reject(reason,alarm);
            }
        }
        const char* geometryReason=nullptr;
        const bool geometryBuilt=NCG76OrbitContour::BuildTimedContourDiagnosed(s.sourceP,pathFrame,target,
            words.radiusProgramMm,words.contourAngleDeg,orbitFeedMmMin,finish,s.request.geometry,
            words.polygonSides,words.taperMode,words.taperAngleDeg,&geometryReason,
            m_edmProcessProfile.vectorAxialLayerStepMm,words.zeroDepth);
        const bool quadrantsBuilt=geometryBuilt&&NCG76SphereRuntimeGeometry::ApplyQuadrants(s.request.geometry,
            words.quadrantMask,s.request.geometry,&geometryReason);
        if(geometryBuilt&&!quadrantsBuilt)PrintParent(s.sourceG,s.sourceP,
            "event=QUADRANT_GEOMETRY_REJECT session=%llu P=%u mask=%u radiusProgramMm=%.9f contourAngleDeg=%.9f reason=%s precisionRelaxed=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,words.quadrantMask,
            words.radiusProgramMm,words.contourAngleDeg,geometryReason?geometryReason:"CLIPPED_FEATURE_PRECISION_OR_NATIVE_ENVELOPE");
        if(!quadrantsBuilt||!TimedP11SourceMatchesGeometry(words,s.machiningTime,s.request.geometry,orbitFeedMmMin,
            m_edmProcessProfile.vectorAxialLayerStepMm,&geometryReason)){
            if(s.sourceP==11U){
                const char* stage=!geometryBuilt?"BUILD":!quadrantsBuilt?"QUADRANT":"SOURCE_MATCH";
                const char* detail=geometryReason?geometryReason:"APPLY_QUADRANTS";
                const auto& origin=pathFrame.programStart;
                const double centerTravel=std::hypot(std::hypot(target[0]-origin[0],target[1]-origin[1]),target[2]-origin[2]);
                PrintParent(s.sourceG,s.sourceP,"event=P11_GEOMETRY_REJECT line=%d stage=%s detail=%s G=%d B=%u I=%u A=%.12g R=%.12g Jmask=%u feedMmMin=%.12g centerTravelProgramMm=%.17g centerTravelPolicy=%s\n",
                    source->sourceLineNumber,stage,detail,pathFrame.translation.distanceMode,words.requestedB,words.taperMode,
                    words.taperAngleDeg,words.radiusProgramMm,words.quadrantMask,orbitFeedMmMin,centerTravel,
                    NCG76OrbitContour::UsesLegacyCenterTravelLimit(s.sourceP,pathFrame.physicalZManual)?"LEGACY_CENTER_LIMIT":"CONFIGURED_AXIS_TRAVEL");
                PrintParent(s.sourceG,s.sourceP,"event=P11_GEOMETRY_COORD line=%d G=%d programStartXYZ=(%.17g,%.17g,%.17g) programTargetXYZ=(%.17g,%.17g,%.17g) startMCS=(%.17g,%.17g,%.17g) nativeScale=%.17g\n",
                    source->sourceLineNumber,pathFrame.translation.distanceMode,origin[0],origin[1],origin[2],
                    target[0],target[1],target[2],pathFrame.startMCS[0],pathFrame.startMCS[1],pathFrame.startMCS[2],pathFrame.nativeScale);
            }
            int code=AlarmManager::EDM_ADMIT_CONTOUR_BUILD;
            if(geometryBuilt)code=quadrantsBuilt?AlarmManager::EDM_ADMIT_CONTOUR_MATCH:AlarmManager::EDM_ADMIT_CONTOUR_MASK;
            else if(geometryReason){
                if(std::strcmp(geometryReason,"PROGRAM_RADIUS")==0||std::strcmp(geometryReason,"NATIVE_RADIUS")==0)code=AlarmManager::EDM_ADMIT_R_INVALID;
                else if(std::strcmp(geometryReason,"POLYGON_SIDES")==0)code=AlarmManager::EDM_ADMIT_POLYGON_SIDES;
                else if(std::strstr(geometryReason,"CENTER_TRAVEL"))code=AlarmManager::EDM_ADMIT_CONTOUR_DEPTH;
                else if(std::strstr(geometryReason,"PRECISION"))code=AlarmManager::EDM_ADMIT_CONTOUR_PRECISION;
            }
            return reject(geometryReason?geometryReason:(geometryBuilt?"QUADRANT_OR_SOURCE":"CONTOUR_BUILD"),code);
        }
        // Contours bind B to the same source that produced their native geometry.
        s.prepared.requestedB=words.requestedB;s.prepared.explicitB=words.explicitB;
        s.prepared.inheritedB=words.inheritedB;s.prepared.inheritedBSource=words.inheritedBSource;
    }else if(ballScan){
        NCG76SphereSource::Words words{};
        if(NCG76SphereSource::Decode(source->parsedBlock,CaptureG76SphereModalBSameThread(),words,physicalZManual)!=
           NCG76SphereSource::Status::Ok||!SameLiteral(words.authored,block))
            return reject("BALL_SCAN_SOURCE",AlarmManager::EDM_ADMIT_SOURCE_WORDS);
        NCG76SphereCoordinates::FrozenFrame pathFrame{};
        const auto status=NCG76SphereCoordinates::BuildFrame(s.frame,start,pathFrame,physicalZManual);
        if(status!=NCG76SphereCoordinates::Status::Ok)return reject("BALL_SCAN_FRAME",ProcessFrameAlarm(status));
        NCG76SphereCoordinates::Point8 authored{},target{};
        for(unsigned i=0U;i<3U;++i)authored[i]=words.authoredXYZ[i];
        if(NCG76SphereCoordinates::MapCoordinatedPoint(pathFrame,authored,words.targetMask,target)!=
           NCG76SphereCoordinates::Status::Ok)return reject("BALL_SCAN_TARGET",AlarmManager::EDM_ADMIT_CONTOUR_DEPTH);
        const double radius=words.radiusMm*pathFrame.nativeScale;
        const bool built=NCG76Mode::IsBallRadialLiteral(s.sourceP)?
            NCG76SphereRuntimeGeometry::BuildBallRadial(s.sourceP,pathFrame,target,radius,words.angleDeg,
                words.directions,orbitFeedMmMin,s.request.additionalUs!=0U||s.request.orbitInspectionRounds!=0U,s.request.geometry):
            NCG76SphereRuntimeGeometry::BuildSphericalScan(s.sourceP,pathFrame,target,radius,
                words.layerStepMm*pathFrame.nativeScale,words.angleDeg,orbitFeedMmMin,s.request.geometry);
        if(!built||!BallTargetMatches(words,s.request.geometry))
            return reject("BALL_SCAN_GEOMETRY",AlarmManager::EDM_ADMIT_P50_GEOMETRY);
        s.request.ballTopDown=NCG76BallScanPolicy::TopDown(words.authored);
        s.prepared.authoredXYZMask=words.targetMask;
        s.prepared.requestedB=words.requestedB;
        s.prepared.explicitB=words.explicitB;
        s.prepared.inheritedB=words.inheritedB;
        s.prepared.inheritedBSource=words.inheritedBSource;
    }else{
        PrintSphereMemoryStage("NC_SOURCE_PREPARE_BEGIN",pc);
        const auto prepared=NCG76SphereArchitecture::Prepare(source->parsedBlock,s.frame,start,NCG76Sphere::Limits{},
            CaptureG76SphereModalBSameThread(),s.prepared,s.workspace,physicalZManual,s.processMotionCeiling);
        PrintSphereMemoryStage("NC_SOURCE_PREPARE_END",pc);
        if(prepared!=NCG76SphereArchitecture::Status::Ok){
            int code=AlarmManager::EDM_ADMIT_P50_GEOMETRY;
            if(prepared==NCG76SphereArchitecture::Status::SourceRejected){
                const auto frameStatus=NCG76SphereCoordinates::BuildFrame(s.frame,start,s.workspace.source.frame,physicalZManual);
                code=frameStatus==NCG76SphereCoordinates::Status::Ok?AlarmManager::EDM_ADMIT_P50_SOURCE:ProcessFrameAlarm(frameStatus);
            }else if(prepared==NCG76SphereArchitecture::Status::NativeRejected)code=AlarmManager::EDM_ADMIT_P50_NATIVE;
            return reject("P50_PREPARE",code);
        }
        PrintSphereMemoryStage("NC_SOURCE_VALIDATE_BEGIN",pc);
        const bool preparationValid=NCG76SphereArchitecture::Valid(s.prepared)&&NCG76SphereRetreat::ValidMode(s.prepared.requestedB);
        PrintSphereMemoryStage("NC_SOURCE_VALIDATE_END",pc);
        if(!preparationValid)
            return reject("P50_GEOMETRY",AlarmManager::EDM_ADMIT_P50_GEOMETRY);
        PrintSphereMemoryStage("NC_RUNTIME_GEOMETRY_BEGIN",pc);
        const bool canonicalGeometry=NCG76SphereRuntimeGeometry::Build(s.prepared.native,s.request.geometry);
        const bool geometry=canonicalGeometry&&NCG76SphereRuntimeGeometry::ApplyQuadrants(s.request.geometry,
            s.workspace.source.words.quadrantMask,s.request.geometry);
        if(canonicalGeometry&&!geometry)PrintParent(s.sourceG,s.sourceP,
            "event=QUADRANT_GEOMETRY_REJECT session=%llu P=50 mask=%u radiusProgramMm=%.9f reason=CLIPPED_FEATURE_PRECISION_OR_NATIVE_ENVELOPE precisionRelaxed=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.workspace.source.words.quadrantMask,
            s.workspace.source.words.radiusMm);
        PrintSphereMemoryStage("NC_RUNTIME_GEOMETRY_END",pc);
        if(!canonicalGeometry)return reject("P50_GEOMETRY",AlarmManager::EDM_ADMIT_P50_GEOMETRY);
        if(!geometry)return reject("P50_QUADRANT_GEOMETRY",AlarmManager::EDM_ADMIT_CONTOUR_MASK);
        if(!G76QuadrantSourceMatchesGeometry(s.workspace.source.words.authored,s.request.geometry))
            return reject("P50_QUADRANT_SOURCE",AlarmManager::EDM_ADMIT_CONTOUR_MATCH);
        if(!SameDouble(orbitFeedMmMin,s.prepared.native.descriptor.input.feedMmMin))
            return reject("P50_FEED",AlarmManager::EDM_ADMIT_FEED_CHANGED);
    }
    // Build the independent nominal station once on NC. Every P50 now
    // requires the frozen SIM process binding below. Nonzero B routes also
    // require this checkpoint; no cursor grants motion or discharge authority.
    if(timedContour)
        NCG76SphereRuntimeGeometry::SelectJoinedBottomContour(s.request.geometry,s.prepared.requestedB);
    if(!processPath&&!timedContour)PrintSphereMemoryStage("NC_PATH_BUILD_BEGIN",pc);
    (void)NCG76SpherePath::Build(s.request.geometry,s.path);
    if(!processPath&&!timedContour)PrintSphereMemoryStage("NC_PATH_BUILD_END",pc);
    s.request.retreatMode=s.prepared.requestedB;
    s.request.physicalZManual=physicalZManual;
    if(physicalZManual&&(!s.gapBinding.physicalInput||!s.gapBinding.config.physicalZManual||
       !NCG76PhysicalGapAdmission::MatchesSource(s.sourceG,s.sourceP,s.request.geometry,s.request.retreatMode)))
        return reject("PHYSICAL_GAP_BINDING_GEOMETRY_OR_RETREAT",AlarmManager::EDM_ADMIT_RETREAT_BIND);
    // A confirmed typed error is different from unavailable/unconfirmed
    // optional fields. It rejects B0 too, before frame freeze or submission.
    if(s.gapBinding.approachReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereApproachRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        return reject("TYPED_APPROACH_FIELD_INVALID",AlarmManager::EDM_ADMIT_APPROACH_FIELD);
    }
    if(s.gapBinding.initialSlowReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereInitialSlowRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        return reject("TYPED_INITIAL_SLOW_FIELD_INVALID",AlarmManager::EDM_ADMIT_SLOW_FIELD);
    }
    if(s.gapBinding.deepFlushReason==NCG76SphereGapBinding::DeepFlushReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereDeepFlushRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        return reject("TYPED_DEEP_FLUSH_FIELD_INVALID",AlarmManager::EDM_ADMIT_DEEP_FIELD);
    }
    if((processPath||timedContour||ballScan)&&(!s.path.valid||!s.gapBinding.ready||!s.gapBinding.config.enabled||
        !s.gapBinding.config.signedMotionEnabled))
        return reject("PROCESS_PATH_REQUIRES_FROZEN_GAP_RECIPE",ProcessBindingAlarm(s.gapBinding.reason));
    // B2 needs a canonical same-parent station. B3/B4 also retain this
    // original checkpoint for HOLD and diagnostics throughout their routes.
    if(s.request.retreatMode!=0U&&(!s.path.valid||!s.gapBinding.ready||
        !s.gapBinding.config.enabled||
        !s.gapBinding.config.signedMotionEnabled)){
        PrintParent(s.sourceG,s.sourceP,"event=B_MODE_BINDING_REJECT B=%u reason=%s error=%s field=%u approachReason=%s approachError=%s approachField=%u discharge=0\n",
            s.request.retreatMode,NCG76SphereGapBinding::ReasonName(s.gapBinding.reason),
            EDM58::BindingErrorName(s.gapBinding.error),s.gapBinding.failedFieldId,
            NCG76SphereGapBinding::ApproachReasonName(s.gapBinding.approachReason),
            EDM58::BindingErrorName(s.gapBinding.approachError),s.gapBinding.approachFailedFieldId);
        return reject("B_MODE_REQUIRES_SIM_FLUSH_BINDING",AlarmManager::EDM_ADMIT_FLUSH_BIND);
    }
    if(s.finishRequiredCount&&(!s.gapBinding.config.flushMotionEnabled||
        !s.gapBinding.config.signedMotionEnabled||s.request.geometry.travelMm<=0.0))
        return reject("FINISH_REQUIRES_NONZERO_GAP_FLUSH_PATH",AlarmManager::EDM_ADMIT_FINISH_FLUSH);
    s.request.parameterFeeds=processPath;
    s.request.recipeFlushHeightLimitScaled=s.gapBinding.config.recipeFlushHeightLimitScaled;
    s.request.nominalFeedCapMmMin=(processPath||physicalZManual)&&block.has('F')?s.feed.feedMMMin:0.0;
    s.request.feedMmMin=processPath?s.processMotionCeiling:orbitFeedMmMin;
    s.request.returnFeedMmMin=s.request.feedMmMin;
    s.request.velocityCapMmS=(std::numeric_limits<double>::max)();
    s.request.accelerationMmS2=s.request.decelerationMmS2=(std::numeric_limits<double>::max)();
    s.request.settleSamples=200U;
    const bool independentEdm=s.gapBinding.config.enabled&&s.gapBinding.config.signedMotionEnabled;
    EDM384Axes::Budget installedAxisBudget{};
    installedAxisBudget.mask=EDM384Axes::ExistingMask(s.frame.axisIdentity)&~spindleMask;
    for(unsigned i=0U;i<8U;++i){
        const auto& axis=m_motion.GetAxisContext(static_cast<int>(i));
        s.request.travelMin[i]=-(std::numeric_limits<double>::max)();
        s.request.travelMax[i]=(std::numeric_limits<double>::max)();
        if(spindleMask&(1U<<i)){
            const auto& geometry=s.request.geometry;
            // A rotary RPM axis has no positional command in this parent. A
            // fixed-angle eccentric transform still depends on C and conflicts.
            if(!EDM384Axes::IsRotary(s.frame.axisIdentity,i)||
               (s.sourceG==1&&block.has(s.frame.axisIdentity.address[i]))||
               (geometry.frame.fixedEccentric&&i==3U)||
               geometry.boundsMinMCS[i]!=geometry.startMCS[i]||
               geometry.boundsMaxMCS[i]!=geometry.startMCS[i]||
               geometry.endMCS[i]!=geometry.startMCS[i])
                return reject("SPINDLE_POSITION_CONFLICT",AlarmManager::EDM_ADMIT_SPINDLE_AXIS_CONFLICT,static_cast<int>(i));
            continue;
        }
        if(i<6U&&axis.isExist){
            const double ppu=axis.resolution_PPR/axis.finalLead;
            const double velocity=axis.maxVel_PPS/ppu;
            if(axis.axisIndex!=static_cast<int>(i)||static_cast<unsigned>(axis.axisType)!=s.frame.axisIdentity.axisType[i]||
                (i<3U&&axis.axisType!=AxisType::LINEAR))
                return reject("NATIVE_AXIS_IDENTITY",AlarmManager::EDM_ADMIT_AXIS_IDENTITY,static_cast<int>(i));
            if(!std::isfinite(ppu)||ppu<=0.0)
                return reject("NATIVE_AXIS_PPU",AlarmManager::EDM_ADMIT_AXIS_PPU,static_cast<int>(i));
            if(!std::isfinite(velocity)||velocity<=0.0)
                return reject("NATIVE_AXIS_SPEED",AlarmManager::EDM_ADMIT_AXIS_SPEED,static_cast<int>(i));
            installedAxisBudget.velocity[i]=velocity;
            if(!independentEdm){
                // AIR retains its original rapid/stop timing policy. An EDM
                // process instead admits a MAX_Speed-only native envelope.
                if(!std::isfinite(axis.G00_acc_time)||axis.G00_acc_time<0.0||
                   !std::isfinite(axis.G00_dec_time)||axis.G00_dec_time<0.0||
                   !std::isfinite(axis.Stop_dec_time)||axis.Stop_dec_time<0.0)
                    return reject("NATIVE_AXIS_PROFILE",AlarmManager::EDM_ADMIT_AXIS_RAMP_TIMES,static_cast<int>(i));
                const double accTime=axis.G00_acc_time<0.001?0.2:axis.G00_acc_time;
                const double decTime=(std::max)(axis.G00_dec_time<0.001?0.2:axis.G00_dec_time,
                    axis.Stop_dec_time<0.001?0.2:axis.Stop_dec_time);
                const double accel=velocity/accTime,decel=velocity/decTime;
                if(!std::isfinite(accel)||accel<=0.0||!std::isfinite(decel)||decel<=0.0)
                    return reject("NATIVE_AXIS_PROFILE_RANGE",AlarmManager::EDM_ADMIT_AXIS_RAMP_RANGE,static_cast<int>(i));
                installedAxisBudget.acceleration[i]=accel;
                installedAxisBudget.deceleration[i]=decel;
            }
        }
        if(!axis.isExist)continue;
        const bool enabled[3]={axis.travelLimit1Enable&&CoordSys.IsProgrammableTravelLimitEnabled(),axis.travelLimit2Enable,axis.travelLimit3Enable};
        const double low[3]={axis.travelLimit1Negative_unit,axis.travelLimit2Negative_unit,axis.travelLimit3Negative_unit};
        const double high[3]={axis.travelLimit1Positive_unit,axis.travelLimit2Positive_unit,axis.travelLimit3Positive_unit};
        for(unsigned n=0U;n<3U;++n)if(enabled[n]){
            if(!std::isfinite(low[n])||!std::isfinite(high[n])||low[n]>high[n])
                return reject("TRAVEL_CONFIG",AlarmManager::EDM_ADMIT_AXIS_TRAVEL_RANGE,static_cast<int>(i));
            s.request.travelMask|=1U<<i;s.request.travelMin[i]=(std::max)(s.request.travelMin[i],low[n]);
            s.request.travelMax[i]=(std::min)(s.request.travelMax[i],high[n]);
        }
        if(s.request.travelMin[i]>s.request.travelMax[i]||
            s.request.geometry.boundsMinMCS[i]<s.request.travelMin[i]||
            s.request.geometry.boundsMaxMCS[i]>s.request.travelMax[i]||
            !CoordSys.IsTargetWithinSoftwareTravelLimit(axis,start[i]))
            return reject("WHOLE_CYCLE_TRAVEL_ENVELOPE",AlarmManager::PROGRAMMED_OVER_TRAVEL,static_cast<int>(i));
    }
    if(independentEdm){
        const auto nativeVelocity=installedAxisBudget.velocity;
        if(!EDM385::BuildIndependentBudget(nativeVelocity,installedAxisBudget.mask,installedAxisBudget))
            return reject("INDEPENDENT_EDM_NATIVE_BUDGET",AlarmManager::EDM_ADMIT_INSTALL_BUDGET);
    }
    EDM384Axes::Limits parentLimits{};
    bool limitsReady=false;
    if(s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&s.request.geometry.travelMm>0.0)
        limitsReady=ProcessNativeLineLimits384(s.request.geometry,installedAxisBudget,s.request.retreatMode,parentLimits);
    else{
        // Curved/G76 geometry continues to use its established conservative
        // XYZ metric; auxiliary coordinates remain fixed in those parents.
        parentLimits.velocity=parentLimits.acceleration=parentLimits.deceleration=(std::numeric_limits<double>::max)();
        limitsReady=EDM384Axes::Valid(installedAxisBudget);
        for(unsigned i=0U;i<3U;++i){
            parentLimits.velocity=(std::min)(parentLimits.velocity,installedAxisBudget.velocity[i]);
            parentLimits.acceleration=(std::min)(parentLimits.acceleration,installedAxisBudget.acceleration[i]);
            parentLimits.deceleration=(std::min)(parentLimits.deceleration,installedAxisBudget.deceleration[i]);
        }
    }
    if(!limitsReady)return reject("ACTIVE_NATIVE_AXIS_BUDGET",AlarmManager::EDM_ADMIT_PATH_BUDGET);
    s.request.velocityCapMmS=parentLimits.velocity;
    s.request.accelerationMmS2=parentLimits.acceleration;
    s.request.decelerationMmS2=parentLimits.deceleration;
    if(s.gapBinding.config.enabled){
        s.gapBinding.config.flushAxisLimitsEnabled=true;
        s.gapBinding.config.flushAxisMask=installedAxisBudget.mask;
        s.gapBinding.config.flushAxisVelocityMmS=installedAxisBudget.velocity;
        s.gapBinding.config.flushAxisAccelerationMmS2=installedAxisBudget.acceleration;
        s.gapBinding.config.flushAxisDecelerationMmS2=installedAxisBudget.deceleration;
    }
    if(!m_g76SphereNextSession||m_g76SphereNextSession==(std::numeric_limits<std::uint64_t>::max)())
        return reject("SESSION_EXHAUSTED",AlarmManager::EDM_ADMIT_SESSION_EXHAUSTED);
    s.session=m_g76SphereNextSession++;s.request.session=s.session;
    if(!processPath&&!timedContour)PrintSphereMemoryStage("NC_REQUEST_VALIDATE_BEGIN",pc);
    const bool requestValid=NCG76SphereCycle::ValidateRequest(s.request);
    if(!processPath&&!timedContour)PrintSphereMemoryStage("NC_REQUEST_VALIDATE_END",pc);
    if(!requestValid)return reject("CYCLE_REQUEST",AlarmManager::EDM_ADMIT_CYCLE_REQUEST);
    // E6 is already a physical millimetre distance. The frozen native cut
    // axis supplies its direction; never scale or rotate the height again.
    NCG76SphereCycle::FlushConfig flush{};
    if(!NCG76SphereGapProcess::BuildFlushConfig(s.gapBinding.config,s.request.feedMmMin,flush))
        return reject("FLUSH_CONFIG",AlarmManager::EDM_ADMIT_FLUSH_PROFILE);
    if(s.finishRequiredCount&&!flush.enabled)return reject("FINISH_FLUSH_DISABLED",AlarmManager::EDM_ADMIT_FINISH_FLUSH);
    if(!NCG76SphereCycle::ValidateFlushConfig(s.request,flush))
        return reject("FLUSH_TRAVEL_ENVELOPE",AlarmManager::PROGRAMMED_OVER_TRAVEL);
    if(flush.enabled)for(unsigned a=0U;a<6U;++a){
        if(!s.frame.axisIdentity.exists[a]||(spindleMask&(1U<<a)))continue;
        double minimum=0.0,maximum=0.0;
        if(!MotionG76SphereFlush::AxisEnvelope(s.request.geometry,flush,a,minimum,maximum,s.request.retreatMode)||
            !CoordSys.IsTargetWithinSoftwareTravelLimit(m_motion.GetAxisContext(static_cast<int>(a)),minimum)||
            !CoordSys.IsTargetWithinSoftwareTravelLimit(m_motion.GetAxisContext(static_cast<int>(a)),maximum))
            return reject("FLUSH_SOFTWARE_TRAVEL",AlarmManager::PROGRAMMED_OVER_TRAVEL,static_cast<int>(a));
    }
    if(!CoordSys.FreezeTranslationRun())return reject("FRAME_FREEZE",AlarmManager::EDM_ADMIT_FREEZE_DENIED);
    CoordSys.CopyTranslationSnapshot(s.scopeTranslation);
    if(!SameNCTranslationSnapshot(s.frame,s.scopeTranslation))return reject("FROZEN_FRAME",AlarmManager::EDM_ADMIT_FREEZE_MISMATCH);
    if(!m_motion.MatchesNCTranslation(s.frame)&&!m_motion.PublishNCTranslation(s.frame))
        return reject("FRAME_PUBLICATION",AlarmManager::EDM_ADMIT_FRAME_PUBLISH);
    for(unsigned i=0U;i<8U;++i){
        const auto& a=m_motion.GetAxisContext(static_cast<int>(i));auto& c=m_fixedTranslationTravel[i];
        c.minimum[0]=a.travelLimit1Negative_unit;c.minimum[1]=a.travelLimit2Negative_unit;c.minimum[2]=a.travelLimit3Negative_unit;
        c.maximum[0]=a.travelLimit1Positive_unit;c.maximum[1]=a.travelLimit2Positive_unit;c.maximum[2]=a.travelLimit3Positive_unit;
        c.enabled[0]=a.travelLimit1Enable;c.enabled[1]=a.travelLimit2Enable;c.enabled[2]=a.travelLimit3Enable;
        c.homed=a.isHomed;c.positionalRotary=a.isExist&&a.axisType==AxisType::ROTARY;
        c.shortestPath=a.useShortestPath;c.rotaryModulo=a.rotaryModulo;c.maximumVelocity=a.maxVel_PPS;
        c.accelerationTime=a.G00_acc_time;c.decelerationTime=a.G00_dec_time;c.stopDecelerationTime=a.Stop_dec_time;
    }
    m_fixedTranslationTravelGeneration=s.frame.generation;
    if(s.frame.rotationMode==68)m_motion.SetCoordinateTransform(false,0.0,0.0,0.0,0.0,0.0,0.0);
    s.staged=true;return true;
}

bool NCManager::IsG76OrbitFeedCurrentSameThread() const noexcept
{
    const auto& s=*m_g76Sphere;
    const bool physical=s.request.physicalZManual;
    // Completed M00/M30 checkpoints verify the parent's frozen configuration.
    // Its live process permission is only a requirement before completion.
    if(s.sourceG!=76||s.request.parameterFeeds||s.gapBinding.config.physicalZManual!=physical||
       s.request.geometry.frame.physicalZManual!=physical||
       (!s.completed&&!s.gapBinding.ready)||!s.gapBinding.config.orbitFeedsEnabled||
       !SameDouble(s.request.geometry.feedMmMin,s.request.feedMmMin))return false;
    const bool authored=s.pathSource.has('F');
    if(authored){
        if(!s.feed.programmed||!IsCncFeedValueCurrentSameThread(s.feed,physical)||
           !SameDouble(s.feed.feedMMMin,s.pathSource.val('F')))return false;
    }else if(s.feed.valid||s.feed.programmed||s.feed.feedMMMin!=0.0)return false;
    const double nominalCap=physical&&authored?s.feed.feedMMMin:0.0;
    if(!SameDouble(s.request.nominalFeedCapMmMin,nominalCap))return false;
    if(!physical&&authored)return SameDouble(s.feed.feedMMMin,s.request.feedMmMin);

    double ceiling=0.0;
    return NCG76SphereGapProcess::ResolveOrbitMachiningCeiling(s.gapBinding.config,s.sourceP,ceiling)&&
        SameDouble(ceiling,s.processMotionCeiling)&&SameDouble(ceiling,s.request.feedMmMin);
}

bool NCManager::IsG76SphereScopeCurrentSameThread(int* alarm,int* failedAxis)
{
    auto& s=*m_g76Sphere;
    const bool independentEdm=s.gapBinding.config.enabled&&s.gapBinding.config.signedMotionEnabled;
    if(alarm)*alarm=AlarmManager::NONE;
    if(failedAxis)*failedAxis=-1;
    const auto reject=[&](const char* gate,int code,int axis=-1){
        if(alarm)*alarm=code;
        if(failedAxis)*failedAxis=axis;
        PrintParent(s.sourceG,s.sourceP,"event=SCOPE_REJECT session=%llu line=%d gate=%s axis=%d expectedEpoch=%llu actualEpoch=%llu discharge=0\n",
            static_cast<unsigned long long>(s.session),s.line,gate,axis,
            static_cast<unsigned long long>(s.epoch),static_cast<unsigned long long>(m_motion.GetCurrentExecutionEpoch()));
        return false;
    };
    const bool physicalG76=s.sourceG==76&&s.request.physicalZManual;
    if(!IsEDM171AirGrantCurrentSameThread(NCFinishPolicy::IsProcessCode(s.sourceG),
       physicalG76?s.pc:-1,physicalG76?s.dispatch:0ULL))return reject("AIR_GRANT",AlarmManager::EDM_ADMIT_SCOPE_GRANT);
    if(s.run!=m_pathCoreLiveBookkeeping.currentRunToken||s.cache!=GetBaseProgramCache().GetGeneration())return reject("RUN_SOURCE",AlarmManager::EDM_ADMIT_SCOPE_RUN);
    if(s.sourceG==76&&!G76QuadrantSourceMatchesGeometry(s.pathSource,s.request.geometry))return reject("QUADRANT_SOURCE",AlarmManager::EDM_ADMIT_SCOPE_QUADRANT);
    if(!s.owner.Matches(m_programMotionLease)||!m_motion.IsMotionOwnerLeaseCurrent(s.owner))return reject("OWNER",AlarmManager::EDM_ADMIT_SCOPE_OWNER);
    if(m_motion.GetCurrentExecutionEpoch()!=s.epoch)return reject("EPOCH",AlarmManager::EDM_ADMIT_SCOPE_EPOCH);
    // HOLD and START retain the exact spindle lease while its target speed changes.
    // After terminal commit M-stop may legitimately return those axes to positioning.
    if(!s.completed&&s.request.concurrentSpindleMask&&
       m_motion.GetRotarySpindleConcurrentAxisMask(s.epoch,s.owner)!=s.request.concurrentSpindleMask)
        return reject("CONCURRENT_SPINDLE_SCOPE",AlarmManager::EDM_ADMIT_SPINDLE_SCOPE);
    TraceG76SphereStartupSameThread(G76SphereStartupCoordinateCurrentBegin,"COORD_CURRENT_BEGIN");
    const bool coordinateCurrent=CoordSys.IsTranslationRunFrozen()&&CoordSys.IsTranslationRunCurrent();
    TraceG76SphereStartupSameThread(G76SphereStartupCoordinateCurrentEnd,"COORD_CURRENT_END");
    if(!coordinateCurrent)return reject("COORDINATE_SCOPE",AlarmManager::EDM_ADMIT_SCOPE_COORD);
    TraceG76SphereStartupSameThread(G76SphereStartupFrameCompareBegin,"FRAME_COMPARE_BEGIN");
    CoordSys.CopyTranslationSnapshot(s.scopeTranslation);
    const bool frameCurrent=SameNCTranslationSnapshot(s.frame,s.scopeTranslation)&&m_motion.MatchesNCTranslation(s.frame);
    TraceG76SphereStartupSameThread(G76SphereStartupFrameCompareEnd,"FRAME_COMPARE_END");
    if(!frameCurrent)return reject("FRAME",AlarmManager::EDM_ADMIT_SCOPE_FRAME);
    TraceG76SphereStartupSameThread(G76SphereStartupNativeConfigBegin,"NATIVE_CONFIG_BEGIN");
    const bool nativeCurrent=IsPathCoreLiveNativeConfigCurrentSameThread(independentEdm);
    TraceG76SphereStartupSameThread(G76SphereStartupNativeConfigEnd,"NATIVE_CONFIG_END");
    if(!nativeCurrent)return reject("NATIVE_CONFIG",AlarmManager::EDM_ADMIT_NATIVE_STALE);
    TraceG76SphereStartupSameThread(G76SphereStartupTravelConfigBegin,"TRAVEL_CONFIG_BEGIN");
    const bool travelCurrent=IsFixedTranslationTravelCurrentSameThread(independentEdm);
    TraceG76SphereStartupSameThread(G76SphereStartupTravelConfigEnd,"TRAVEL_CONFIG_END");
    if(!travelCurrent)return reject("TRAVEL_CONFIG",AlarmManager::EDM_ADMIT_SCOPE_TRAVEL);
    if(m_motion.GetMotionFeedbackOverflowCount()||m_motion.GetMotionFeedbackProducerNoticeOverflowCount()||
        m_motionFeedbackSequenceGapCount)return reject("FEEDBACK_TRANSPORT",AlarmManager::EDM_ADMIT_SCOPE_FEEDBACK);
    if(!Healthy(m_blockLifecycleLedger))return reject("LEDGER_INTEGRITY",AlarmManager::EDM_ADMIT_SCOPE_LEDGER);
    // MAX_Speed remains frozen for every parent. Rapid/stop times are not
    // part of an independent EDM process's acceleration envelope.
    for(unsigned i=0U;i<8U;++i){const auto& a=m_motion.GetAxisContext(static_cast<int>(i));
        const auto& c=m_fixedTranslationTravel[i];if(a.isExist&&
            (!SameDouble(c.maximumVelocity,a.maxVel_PPS)||(!independentEdm&&
             (!SameDouble(c.accelerationTime,a.G00_acc_time)||!SameDouble(c.decelerationTime,a.G00_dec_time)||
              !SameDouble(c.stopDecelerationTime,a.Stop_dec_time)))))return reject("AXIS_PROFILE",AlarmManager::EDM_ADMIT_SCOPE_AXIS_PROFILE,static_cast<int>(i));
    }
    return true;
}

bool NCManager::IsG76SphereLiveRecipeCurrentSameThread() const noexcept
{
    auto& s=*m_g76Sphere;
    if(!s.liveRecipeBinding.ready||!s.liveTuningAcceptedGeneration||
       s.liveTuningAcceptedGeneration!=m_edmProcessTuningGeneration||
       !NCG76SphereGapBinding::SameProcessProfile(s.liveTuningSourceProfile,m_edmProcessProfile))return false;
    m_recipe.CopySnapshot(s.liveRecipeObservedSnapshot);
    return NCG76SphereGapBinding::SameActiveRecipe(s.liveRecipeSnapshot,s.liveRecipeObservedSnapshot)&&
        NCG76SphereGapBinding::IsCurrent(s.liveRecipeBinding,m_recipe,m_edmProcessProfile,
            m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly)&&
        (s.sourceG!=76||NCOrbitCompletionBinding::IsCurrent(s.liveOrbitBinding,m_recipe,s.request.orbitInspectionRounds));
}

bool NCManager::IsG76SphereLiveProcessCurrentSameThread(std::uint64_t e5Generation,
    std::uint64_t e5WorkTimeUs) const noexcept
{
    const auto& s=*m_g76Sphere;
    return s.liveRecipeSnapshot.summary.generation==e5Generation&&
        s.liveRecipeBinding.config.workTimeUs==e5WorkTimeUs&&IsG76SphereLiveRecipeCurrentSameThread();
}

bool NCManager::IsPhysicalLiveRecipeCarryScopeCurrentSameThread() const noexcept
{
    return m_physicalLiveRecipeRun&&m_physicalLiveRecipeCatalog==m_recipe.GetCatalog()&&
        m_physicalLiveRecipeRun==m_pathCoreLiveBookkeeping.currentRunToken&&
        m_physicalLiveRecipeCache==GetBaseProgramCache().GetGeneration()&&
        m_physicalLiveRecipeEpoch==m_motion.GetCurrentExecutionEpoch()&&
        m_physicalLiveRecipeOwner.Matches(m_programMotionLease)&&
        m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease)&&IsEDM171AirGrantCurrentSameThread(true)&&
        !m_recipeRecoveryDisplayOnly;
}
bool NCManager::IsPhysicalLiveRecipeSelectionCurrentSameThread() const noexcept
{
    if(m_recipe.Current().eCode==EDM382::Current().requiredECode)return true;
    if(!IsPhysicalLiveRecipeCarryScopeCurrentSameThread())return false;
    m_recipe.CopySnapshot(m_physicalLiveRecipeScratch);
    return NCG76SphereGapBinding::SameActiveRecipe(m_physicalLiveRecipeSnapshot,m_physicalLiveRecipeScratch);
}
void NCManager::RememberPhysicalLiveRecipeSameThread() noexcept
{
    if(!EDM382::Current().enabled||!EDM382::Valid(EDM382::Current())||
       !IsEDM171AirGrantCurrentSameThread(true))return;
    m_recipe.CopySnapshot(m_physicalLiveRecipeSnapshot);m_physicalLiveRecipeCatalog=m_recipe.GetCatalog();
    m_physicalLiveRecipeRun=m_pathCoreLiveBookkeeping.currentRunToken;
    m_physicalLiveRecipeCache=GetBaseProgramCache().GetGeneration();
    m_physicalLiveRecipeEpoch=m_motion.GetCurrentExecutionEpoch();m_physicalLiveRecipeOwner=m_programMotionLease;
}

bool NCManager::PrepareG76SphereLiveRecipeSameThread(const EDMRecipe::Controller& recipe,
    const EDM20::ProcessProfile& profile,std::uint64_t tuningGeneration,
    NCG76SphereGapBinding::Binding& binding,NCOrbitCompletionBinding::Binding& orbit,
    NCG76SphereGapProcess::Config& output)
{
    auto& s=*m_g76Sphere;output=NCG76SphereGapProcess::Config{};
    if(!s.gapBinding.ready||s.gapShadowRevoked||s.liveRecipeSequence==(std::numeric_limits<std::uint64_t>::max)()||
       !((NCFinishPolicy::IsProcessCode(s.sourceG))||s.sourceG==76)||!profile.machineProfileId||
       !m_edmProcessReady||m_recipeRecoveryDisplayOnly)return false;
    binding=NCG76SphereGapBinding::Capture(recipe,profile,tuningGeneration,true,
        s.gapBinding.parameterFeeds,s.gapBinding.orbitFeeds,s.gapBinding.physicalInput);
    if(!binding.ready)return false;
    orbit=NCOrbitCompletionBinding::Capture(recipe,s.request.orbitInspectionRounds);
    if(!orbit.ready)return false;
    output=binding.config;
    output.flushAxisLimitsEnabled=s.gapBinding.config.flushAxisLimitsEnabled;
    output.flushAxisMask=s.gapBinding.config.flushAxisMask;
    output.flushAxisVelocityMmS=s.gapBinding.config.flushAxisVelocityMmS;
    output.flushAxisAccelerationMmS2=s.gapBinding.config.flushAxisAccelerationMmS2;
    output.flushAxisDecelerationMmS2=s.gapBinding.config.flushAxisDecelerationMmS2;
    if(s.finishRequiredCount&&!output.flushMotionEnabled)return false;
    double ceiling=0.0;
    if(output.parameterFeeds&&(!NCG76SphereGapProcess::ResolveParameterMotionCeiling(output,ceiling)||
       ceiling>s.request.feedMmMin))return false;
    if(output.recipeFlushHeightLimitScaled!=s.request.recipeFlushHeightLimitScaled||
       !NCG76SphereGapProcess::Valid(output)||
       !NCG76SphereGapProcess::EquivalentForLiveRecipe(s.gapBinding.config,output)||
       !EDMGapServo::Evaluate(output.curve,0.0,output.referenceV,output.machiningOverridePercent).valid||
       !EDMGapServo::Evaluate(output.curve,300.0,output.referenceV,output.machiningOverridePercent).valid)return false;
    NCG76SphereCycle::FlushConfig flush{};
    if(!NCG76SphereGapProcess::BuildFlushConfig(output,s.request.feedMmMin,flush))return false;
    s.liveRecipeValidationRequest=s.request;
    // Periodic E5 enable is independent of the source-authored GAP B mode.
    // Validate the original B route, including a disabled periodic flush.
    return NCG76SphereCycle::ValidateFlushConfig(s.liveRecipeValidationRequest,flush);
}

void NCManager::AcceptG76SphereLiveRecipeSameThread(const NCG76SphereGapBinding::Binding& binding,
    const NCOrbitCompletionBinding::Binding& orbit,const EDM20::ProcessProfile& profile,
    std::uint64_t tuningGeneration,const NCG76SphereGapProcess::Config& config) noexcept
{
    auto& s=*m_g76Sphere;s.liveRecipeBinding=binding;s.liveOrbitBinding=orbit;
    s.liveRecipeConfig=config;s.liveTuningSourceProfile=profile;s.liveTuningAcceptedGeneration=tuningGeneration;
    m_recipe.CopySnapshot(s.liveRecipeSnapshot);++s.liveRecipeSequence;
    s.e5LiveAcceptedGeneration=s.liveRecipeSnapshot.summary.generation;s.e5LiveWorkTimeUs=config.workTimeUs;
    RememberPhysicalLiveRecipeSameThread();
    char message[384]{};
    const int length=std::snprintf(message,sizeof(message),"[EDM386-RECIPE-LIVE] event=QUEUED session=%llu sequence=%llu COND=%u E=%u recipeGeneration=%llu tuningGeneration=%llu workTimeUs=%llu E6mm=%.9f deepHeightMm=%.9f apply=%s discharge=0\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.liveRecipeSequence),
        s.liveRecipeSnapshot.summary.tableId,s.liveRecipeSnapshot.summary.eCode,
        static_cast<unsigned long long>(config.recipeGeneration),static_cast<unsigned long long>(tuningGeneration),
        static_cast<unsigned long long>(config.workTimeUs),config.jumpHeightMm,config.deepFlushHeightMm,s.active?"SCOPED_RT_RECIPE":"NEXT_PARENT");
    if(length>0&&static_cast<std::size_t>(length)<sizeof(message))RtPrintf("%s",message);
}

bool NCManager::PrepareG76SphereLiveTuningSameThread(const EDM20::ProcessProfile& candidate,
    std::uint64_t generation,NCG76SphereGapProcess::Config& output)
{
    auto& s=*m_g76Sphere;
    return s.active&&s.submitted&&s.bound&&!s.feedback.terminal&&
        generation==m_edmProcessTuningGeneration+1ULL&&IsG76SphereScopeCurrentSameThread()&&
        IsG76SphereLiveRecipeCurrentSameThread()&&
        PrepareG76SphereLiveRecipeSameThread(m_recipe,candidate,generation,
            s.liveRecipePreparedBinding,s.liveOrbitPreparedBinding,output);
}

bool NCManager::UpdateG76SphereCompletionViewSameThread(const MotionG76SphereFeedback& feedback) const noexcept
{
    auto& s=*m_g76Sphere;const auto sequence=feedback.liveOrbitRecipeSequence;
    if(feedback.session!=s.session||!SameIdentity(feedback.identity,s.identity)||!feedback.owner.Matches(s.owner)||
       feedback.liveRecipeSequence>s.liveRecipePublishedSequence||
       feedback.liveRecipeSequence<s.liveRecipeObservedSequence||
       feedback.liveFlushRecipeSequence>feedback.liveRecipeSequence||
       feedback.liveFlushRecipeSequence<s.liveFlushObservedSequence||
       sequence>feedback.liveRecipeSequence||sequence>s.liveRecipePublishedSequence||sequence<s.liveOrbitObservedSequence||
       !NCG76OrbitCompletion::ValidConfig(s.request.orbitInspectionRounds,
           feedback.cycle.orbitTargetPercentScaled,feedback.cycle.orbitRetryLimit))return false;
    if(!sequence&&(feedback.cycle.orbitTargetPercentScaled!=s.request.orbitThresholdScaled||
       feedback.cycle.orbitRetryLimit!=s.request.orbitRetryLimit))return false;
    s.completionViewRequest.orbitThresholdScaled=feedback.cycle.orbitTargetPercentScaled;
    s.completionViewRequest.orbitRetryLimit=feedback.cycle.orbitRetryLimit;
    s.liveOrbitObservedSequence=sequence;return true;
}

WaitConditionFunc NCManager::StartG76SphereSameThread(const NCBlock& block)
{
    if(!m_g76Sphere->staged&&!PrepareG76SphereTranslationSameThread(block))return nullptr;
    TraceG76SphereStartupSameThread(40U,"START_ENTER");
    auto& s=*m_g76Sphere;
    const bool processPath=s.sourceG!=76;
    const bool timedContour=s.sourceG==76&&NCG76TimedP11Source::SupportedMode(static_cast<double>(s.sourceP));
    const bool ballScan=s.sourceG==76&&NCG76Mode::IsBallScanLiteral(s.sourceP);
    const bool ballSpiral=ballScan&&NCG76Mode::IsBallSpiralLiteral(s.sourceP);
    const auto currentModal=CaptureG76SphereModalBSameThread();
    const auto& inherited=s.prepared.inheritedBSource;
    const bool processModalCurrent=(!processPath&&!timedContour&&!NCG76Mode::IsBallScanLiteral(s.sourceP))||s.prepared.explicitB||
        (s.prepared.inheritedB?(NCG76SphereSource::ValidModalB(currentModal)&&
            currentModal.value==inherited.value&&currentModal.commit==inherited.commit&&
            NCG76SphereSource::SameModalBScope(currentModal.committed,inherited.committed)):
            !currentModal.valid);
    const auto* finishSource=GetBaseProgramCache().TryGetLine(s.pc);std::uint32_t finishCount=0U;
    const bool finishCurrent=processPath?(finishSource&&
        NCFinishPolicy::Decode(finishSource->parsedBlock,block,finishCount)&&finishCount==s.finishRequiredCount):
        s.finishRequiredCount==0U;
    NCMachiningTime::Config currentTime{};
    const bool timeCurrent=finishSource&&NCMachiningTimePolicy::Decode(finishSource->parsedBlock,block,currentTime,s.request.physicalZManual)&&
        NCMachiningTime::SameConfig(currentTime,s.machiningTime)&&
        MotionG76SphereMachiningTime::Matches(currentTime,s.request);
    std::uint32_t currentRounds=0U;
    const bool completionCurrent=processPath?(s.request.orbitInspectionRounds==0U&&s.request.orbitThresholdScaled==0U&&s.request.orbitRetryLimit==0U):
        (finishSource&&NCOrbitCompletionPolicy::Decode(finishSource->parsedBlock,block,currentRounds,s.request.physicalZManual)&&
         currentRounds==s.request.orbitInspectionRounds&&SameLiteral(s.orbitCompletionSource,block)&&
         NCOrbitCompletionBinding::IsCurrent(s.orbitCompletionBinding,m_recipe,currentRounds)&&
         s.request.orbitThresholdScaled==(currentRounds?static_cast<std::uint32_t>(s.orbitCompletionBinding.value):0U)&&
         s.request.orbitRetryLimit==(currentRounds?s.orbitCompletionBinding.retryLimit:0U));
    const bool processFeedCurrent=!processPath||(s.request.parameterFeeds&&
        SameDouble(s.request.feedMmMin,s.processMotionCeiling)&&
        SameDouble(s.request.geometry.feedMmMin,s.processMotionCeiling)&&
        (s.pathSource.has('F')?(s.feed.valid&&s.feed.programmed&&IsCncFeedValueCurrentSameThread(s.feed,s.request.physicalZManual)&&
            SameDouble(s.request.nominalFeedCapMmMin,s.feed.feedMMMin)):
            (!s.feed.valid&&!s.feed.programmed&&s.feed.feedMMMin==0.0&&s.request.nominalFeedCapMmMin==0.0)));
    NCG76TimedP11Source::Words currentContour{};
    const bool contourCurrent=!timedContour||(finishSource&&NCG76TimedP11Source::IsOptIn(block,s.request.physicalZManual)&&
        NCG76TimedP11Source::Decode(finishSource->parsedBlock,block,currentModal,currentContour,s.request.physicalZManual)==
            NCG76TimedP11Source::Status::Ok&&SameLiteral(s.pathSource,block)&&
        SameNCTranslationSnapshot(s.frame,s.request.geometry.frame.translation)&&
        TimedP11SourceMatchesGeometry(currentContour,currentTime,s.request.geometry,s.request.feedMmMin,
            m_edmProcessProfile.vectorAxialLayerStepMm)&&
        s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour);
    NCG76SphereSource::Words currentBall{};
    const bool ballCurrent=!ballScan||(finishSource&&
        NCG76SphereSource::Decode(finishSource->parsedBlock,currentModal,currentBall,s.request.physicalZManual)==
            NCG76SphereSource::Status::Ok&&SameLiteral(currentBall.authored,block)&&
        SameNCTranslationSnapshot(s.frame,s.request.geometry.frame.translation)&&
        BallTargetMatches(currentBall,s.request.geometry)&&currentBall.requestedB==s.request.retreatMode&&
        NCG76BallScanPolicy::TopDown(currentBall.authored)==s.request.ballTopDown);
    const bool quadrantsCurrent=processPath||G76QuadrantSourceMatchesGeometry(block,s.request.geometry);
    int submitAlarm=AlarmManager::NONE;
    if(s.pc!=GetActiveDispatchPC())submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_PC;
    else if(s.dispatch!=m_currentExecutingBlockDispatchId)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_DISPATCH;
    else if(!processPath&&!SameLiteral(s.pathSource,block))submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_SOURCE;
    else if(!processPath&&!IsG76OrbitFeedCurrentSameThread())submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_ORBIT_FEED;
    else if(!processModalCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_MODAL;
    else if(s.sourceG==33&&(!SameNCTranslationSnapshot(s.frame,s.request.geometry.frame.translation)||
            !NCG33Helix::Matches(block,s.request.geometry)))submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_SOURCE;
    else if(!processFeedCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_FEED;
    else if(!contourCurrent||!ballCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_CONTOUR;
    else if(!quadrantsCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SCOPE_QUADRANT;
    else if(!finishCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_FINISH;
    else if(!timeCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_TIME;
    else if(!completionCurrent)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_COMPLETION;
    else if(s.sourceG!=block.gCode||s.sourceP!=(processPath?0U:static_cast<unsigned>(block.val('P'))))submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_SOURCE;
    else if(s.request.retreatMode!=s.prepared.requestedB)submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_B;
    else if(processPath&&!SameLiteral(s.pathSource,block))submitAlarm=AlarmManager::EDM_ADMIT_SUBMIT_SOURCE;
    if(submitAlarm!=AlarmManager::NONE){RejectG76SphereSameThread("SUBMIT_SCOPE",submitAlarm);return nullptr;}
    if(processPath?!ValidateEDMProcessPathBlockSameThread(block,s.pc,s.line):!ValidateG76SphereBlockSameThread(block,s.pc,s.line))
        return nullptr; // The source owner already raised its exact alarm.
    if(s.request.physicalZManual&&(!EDM382::Current().enabled||
       !EDM382::Valid(EDM382::Current())||!IsPhysicalLiveRecipeSelectionCurrentSameThread()||
       !NCG76PhysicalGapAdmission::Authored(block)||!s.gapBinding.physicalInput||
       !NCG76PhysicalGapAdmission::MatchesSource(s.sourceG,s.sourceP,s.request.geometry,s.request.retreatMode)||
       !s.gapBinding.config.physicalZManual)){
        RejectG76SphereSameThread("PHYSICAL_GAP_SOURCE_CHANGED",AlarmManager::EDM_ADMIT_PHYSICAL_DECL);return nullptr;
    }
    TraceG76SphereStartupSameThread(41U,"SOURCE_CHECK_DONE");
    int scopeAlarm=AlarmManager::NONE,scopeAxis=-1;
    const bool scopeCurrent=IsG76SphereScopeCurrentSameThread(&scopeAlarm,&scopeAxis);
    TraceG76SphereStartupSameThread(42U,"SCOPE_CHECK_DONE");
    if(!scopeCurrent){
        RejectG76SphereSameThread("SUBMIT_SCOPE",scopeAlarm,s.line,scopeAxis);return nullptr;
    }
    m_g76PowerInhibited=true;ForceEDMPLCOutputsOffSameThread("P50_AIR_PARENT");
    TraceG76SphereStartupSameThread(43U,"POWER_OFF_DONE");
    if(s.gapBinding.approachReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereApproachRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_APPROACH_FIELD_INVALID",AlarmManager::EDM_ADMIT_APPROACH_FIELD);return nullptr;
    }
    if(s.gapBinding.initialSlowReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereInitialSlowRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_INITIAL_SLOW_FIELD_INVALID",AlarmManager::EDM_ADMIT_SLOW_FIELD);return nullptr;
    }
    if(s.gapBinding.deepFlushReason==NCG76SphereGapBinding::DeepFlushReason::InvalidField){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereDeepFlushRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_DEEP_FLUSH_FIELD_INVALID",AlarmManager::EDM_ADMIT_DEEP_FIELD);return nullptr;
    }
    // NC-only recapture also detects a typed error introduced after Prepare.
    // Never infer its state from the old ready bit or old approach reason.
    const auto currentApproach=NCG76SphereGapBinding::Capture(m_recipe,m_edmProcessProfile,
        m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly,processPath,!processPath,s.gapBinding.physicalInput);
    TraceG76SphereStartupSameThread(44U,"RECIPE_CAPTURE_DONE");
    if(currentApproach.approachReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding=currentApproach;s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereApproachRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_APPROACH_FIELD_INVALID",AlarmManager::EDM_ADMIT_APPROACH_FIELD);return nullptr;
    }
    if(currentApproach.initialSlowReason==NCG76SphereGapBinding::ApproachReason::InvalidField){
        s.gapBinding=currentApproach;s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereInitialSlowRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_INITIAL_SLOW_FIELD_INVALID",AlarmManager::EDM_ADMIT_SLOW_FIELD);return nullptr;
    }
    if(currentApproach.deepFlushReason==NCG76SphereGapBinding::DeepFlushReason::InvalidField){
        s.gapBinding=currentApproach;s.gapBinding.config=NCG76SphereGapProcess::Config{};
        PrintSphereDeepFlushRejection(s.gapBinding,s.request.retreatMode,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("TYPED_DEEP_FLUSH_FIELD_INVALID",AlarmManager::EDM_ADMIT_DEEP_FIELD);return nullptr;
    }
    if(s.gapBinding.ready&&!NCG76SphereGapBinding::IsCurrent(s.gapBinding,m_recipe,
        m_edmProcessProfile,m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly)){
        s.gapBinding.config=NCG76SphereGapProcess::Config{};s.gapBinding.ready=false;
        s.gapBinding.reason=NCG76SphereGapBinding::Reason::CaptureChanged;
        s.gapBinding.error=EDM58::BindingError::CaptureChanged;s.gapShadowRevoked=true;
    }
    TraceG76SphereStartupSameThread(45U,"RECIPE_CURRENT_DONE");
    if(!processPath&&(!s.gapBinding.ready||!s.gapBinding.config.orbitFeedsEnabled||
       !currentApproach.ready||!currentApproach.config.orbitFeedsEnabled)){
        RejectG76SphereSameThread("G76_ORBIT_RECIPE_CHANGED",AlarmManager::EDM_ADMIT_RECIPE_CHANGED);return nullptr;
    }
    if(processPath&&(!s.gapBinding.ready||!s.gapBinding.config.enabled||!s.gapBinding.config.signedMotionEnabled)){
        RejectG76SphereSameThread("PROCESS_PATH_GAP_RECIPE_CHANGED",AlarmManager::EDM_ADMIT_RECIPE_CHANGED);return nullptr;
    }
    if(processPath){
        double currentCeiling=0.0;
        if(!NCG76SphereGapProcess::ResolveParameterMotionCeiling(s.gapBinding.config,currentCeiling)||
            !SameDouble(currentCeiling,s.processMotionCeiling)){
            RejectG76SphereSameThread("PROCESS_PARAMETER_CEILING_CHANGED",AlarmManager::EDM_ADMIT_FEED_CHANGED);return nullptr;
        }
    }
    if(s.request.retreatMode!=0U&&(!s.gapBinding.ready||!s.gapBinding.config.enabled||
        !s.gapBinding.config.signedMotionEnabled)){
        RejectG76SphereSameThread("B_MODE_SIM_FLUSH_BINDING_CHANGED",AlarmManager::EDM_ADMIT_FLUSH_BIND);return nullptr;
    }
    MotionG76SphereAdmission admission{};
    TraceG76SphereStartupSameThread(46U,"BEFORE_MOTION_ADMISSION");
    const auto& holdConfig=GetHoldRecoveryConfigSameThread();
    const bool admitted=m_motion.TryG76SphereMove(s.request,s.frame,s.epoch,s.owner,s.pc,s.identity,
        &admission,&s.gapBinding.config,&holdConfig,GetHoldRetreatSegmentsSameThread(),s.finishRequiredCount,
        m_edmDispatchRetry.dispatch==s.dispatch?m_edmDispatchRetry.startTick:0ULL,s.line);
    TraceG76SphereStartupSameThread(47U,"AFTER_MOTION_ADMISSION");
    if(!admitted){
        if(admission.gate==MotionG76SphereAdmissionGate::DrainProof&&
           DeferUnpublishedEDMDispatchSameThread(AlarmManager::PATH_MOTION_NOT_ADMITTED))return nullptr;
        PrintParent(s.sourceG,s.sourceP,"event=ADMISSION_REJECT session=%llu line=%d gate=%s axis=%d discharge=0\n",
            static_cast<unsigned long long>(s.session),s.line,MotionG76SphereAdmissionGateName(admission.gate),admission.axis);
        RejectG76SphereSameThread("MOTION_ADMISSION",ProcessMotionAdmissionAlarm(admission.gate),s.line,admission.axis);return nullptr;
    }
    s.active=s.submitted=true;s.staged=false;
    s.liveTuningSourceProfile=m_edmProcessProfile;
    s.liveTuningAcceptedGeneration=m_edmProcessTuningGeneration;
    s.liveTuningPublishedGeneration=m_edmProcessTuningGeneration;
    s.liveRecipeBinding=s.gapBinding;s.liveOrbitBinding=s.orbitCompletionBinding;
    s.liveRecipeConfig=s.gapBinding.config;m_recipe.CopySnapshot(s.liveRecipeSnapshot);
    s.completionViewRequest=s.request;s.liveRecipeValidationRequest=s.request;
    if(s.gapBinding.config.enabled&&s.gapBinding.config.signedMotionEnabled)
        PrintParent(s.sourceG,s.sourceP,"event=EDM_ACCEL_POLICY session=%llu nativeEnvelope=MAX_SPEED_ONLY rapidRampCoupled=0 stopRampCoupled=0 zeroModeCap=NO_EXTRA_CEILING explicitModeCaps=EDM_ONLY flushRamp=OWN_PROFILE discharge=0\n",
            static_cast<unsigned long long>(s.session));
    if(s.gapBinding.config.flushAxisLimitsEnabled)for(unsigned axis=0U;axis<6U;++axis){
        if(!(s.gapBinding.config.flushAxisMask&(1U<<axis)))continue;
        PrintParent(s.sourceG,s.sourceP,"event=AXIS_NATIVE_LIMITS session=%llu axis=%c type=%u unit=%s rawVelocity=%.9f rawAcc=%.9f rawDec=%.9f commonCurve=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),"XYZCUV"[axis],s.frame.axisIdentity.axisType[axis],
            s.frame.axisIdentity.nativeUnit[axis]==1U?"mm":"deg",s.gapBinding.config.flushAxisVelocityMmS[axis],
            s.gapBinding.config.flushAxisAccelerationMmS2[axis],s.gapBinding.config.flushAxisDecelerationMmS2[axis]);
        const auto& limits=s.gapBinding.config.flushProfile.axisModeLimits;
        PrintParent(s.sourceG,s.sourceP,"event=AXIS_MODE_ACCEL_LIMITS version=385 session=%llu axis=%c unit=%s/s2 machiningAcc=%.9f machiningDec=%.9f flushAcc=%.9f flushDec=%.9f zero=INHERIT sharedCurve=1 finalPidGuard=1 quantizationPpsLessThan=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),"XYZCUV"[axis],s.frame.axisIdentity.nativeUnit[axis]==1U?"mm":"deg",
            limits.machiningAcceleration[axis],limits.machiningDeceleration[axis],limits.flushAcceleration[axis],limits.flushDeceleration[axis]);
    }
    const char* orbitFeedSource=s.pathSource.has('F')?"CURRENT_BLOCK_CAP":"MACHINING_PARAMETERS";
    const double orbitFcapMmMin=s.request.physicalZManual?s.request.nominalFeedCapMmMin:s.request.feedMmMin;
    if(ballSpiral){
        const auto& curve=s.request.geometry.sphericalSpiral;
        PrintParent(76,s.sourceP,"event=SPHERICAL_SPIRAL_CONFIG session=%llu radiusMm=%.9f maxPitchMm=%.9f angleDeg=%.9f growthMm=%.9f fullPathMm=%.9f B=%u L=%u discharge=0\n",
            static_cast<unsigned long long>(s.session),curve.radiusMm,curve.maxPitchMm,curve.polarAngleDeg,
            NCG76P51::GrowthLength(curve),NCG76P51::Length(curve),s.request.retreatMode,
            static_cast<unsigned>(s.request.orbitInspectionRounds));
    }
    const auto& orbitGeometry=s.request.geometry;
    const bool zeroDepth=timedContour&&NCG76OrbitContour::IsZeroDepthExpansion(orbitGeometry);
    const unsigned nominalLegs=timedContour?NCG76OrbitContour::NominalLegCountFor(orbitGeometry):0U;
    unsigned curveSpans=0U,firstCurveLayer=0U;
    double curveLength=0.0;
    const bool polygonGrowth=timedContour&&NCG76OrbitContour::HasGrowingPolygon(orbitGeometry);
    if(timedContour&&(polygonGrowth||s.sourceP==1U||s.sourceP==11U||s.sourceP==21U)){
        for(unsigned layer=0U;layer<nominalLegs;++layer){
            if(!NCG76OrbitContour::IsGrowthCurveLeg(orbitGeometry,layer))continue;
            if(curveSpans==0U)firstCurveLayer=layer;
            ++curveSpans;
            curveLength+=NCG76OrbitContour::GrowthCurveLength(orbitGeometry,layer);
        }
    }
    const bool p21Spiral=s.sourceP==21U&&curveSpans!=0U;
    const char* growthInterpolation=curveSpans==0U?nullptr:polygonGrowth?"QUADRATIC_SIDES":
        s.sourceP==1U?"P01_CIRCULAR_HELIX":s.sourceP==11U?"P11_CONICAL_SPIRAL":"P21_PLANAR_SPIRAL";
    if(p21Spiral)
        PrintParent(s.sourceG,s.sourceP,"event=P21_GROWTH_CONFIG session=%llu interpolation=SPIRAL depthMode=%s layer=%u growthMm=%.9f nominalLegs=%u spans=%u discharge=0\n",
            static_cast<unsigned long long>(s.session),zeroDepth?"ZERO":"AFTER_DEPTH",
            firstCurveLayer,curveLength,nominalLegs,curveSpans);
    if(s.sourceG==76&&s.request.retreatMode==2U){
        if(timedContour){
            const char* interpolation=growthInterpolation?growthInterpolation:
                NCG76OrbitContour::IsRadial(orbitGeometry)?"RADIAL_SPOKES":
                NCG76Mode::HasFixedStraightSides(s.sourceP)?"STRAIGHT_SIDES":"SAMPLED_CONTOUR";
            PrintParent(s.sourceG,s.sourceP,"event=B2_INTERPOLATION session=%llu P=%u mask=%u path=%s nominalLegs=%u curveSpans=%u curveMm=%.9f discharge=0\n",
                static_cast<unsigned long long>(s.session),s.sourceP,static_cast<unsigned>(orbitGeometry.quadrantMask),
                interpolation,nominalLegs,curveSpans,curveLength);
        }else if(s.sourceP==50U){
            PrintParent(76,50U,"event=B2_INTERPOLATION session=%llu mask=%u path=LAYERED_CIRCLES layers=%u discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned>(orbitGeometry.quadrantMask),
                orbitGeometry.circleLayerCount);
        }else if(ballSpiral){
            PrintParent(76,s.sourceP,"event=B2_INTERPOLATION session=%llu path=%s curveMm=%.9f discharge=0\n",
                static_cast<unsigned long long>(s.session),s.sourceP==53U?"CONVEX_SPHERICAL_SPIRAL":"SPHERICAL_SPIRAL",
                NCG76P51::Length(orbitGeometry.sphericalSpiral));
        }else if(ballScan){
            PrintParent(76,s.sourceP,"event=B2_INTERPOLATION session=%llu path=%s directionCount=%u angleDeg=%.9f discharge=0\n",
                static_cast<unsigned long long>(s.session),s.sourceP==52U?"SPHERICAL_MERIDIANS":"SPHERICAL_STRAIGHT_VECTORS",
                NCG76OrbitContour::RadialDirectionCount(orbitGeometry),orbitGeometry.orbit.source.shapeAngleDeg);
        }
    }
    const char* orbitPlane=zeroDepth?"EXPANSION_AXIS_NORMAL":
        timedContour&&!s.request.geometry.orbit.source.targetAxis?"PROGRAM_XY":"TARGET_NORMAL";
    if(!processPath)PrintParent(s.sourceG,s.sourceP,"event=FEED_POLICY session=%llu Fmode=%s nominalFcapMmMin=%.9f motionCeilingMmMin=%.9f modalFRead=0 flushIndependent=1 discharge=0\n",
        static_cast<unsigned long long>(s.session),orbitFeedSource,s.pathSource.has('F')?s.feed.feedMMMin:0.0,s.request.feedMmMin);
    if(!processPath)PrintParent(s.sourceG,s.sourceP,"event=QUADRANT_CONFIG session=%llu P=%u authoredJ=%u explicitJ=%u mask=%u scope=THIS_BLOCK origin=CURRENT_CENTER plane=%s shapeRotation=%s disjoint=VIA_CENTER nominalAndFinish=%s flushAndHold=SELECTION_PRESERVED source=%s discharge=0\n",
        static_cast<unsigned long long>(s.session),s.sourceP,
        s.pathSource.has('J')?static_cast<unsigned>(s.pathSource.val('J')):0U,
        s.pathSource.has('J')?1U:0U,static_cast<unsigned>(s.request.geometry.quadrantMask),
        orbitPlane,
        s.sourceP==50U?"NOT_APPLICABLE_K_IS_LAYER_STEP":ballSpiral?"NOT_APPLICABLE_K_IS_SURFACE_PITCH":
            ballScan?"NOT_APPLICABLE_Q_IS_DIRECTION_COUNT":"K_ONLY",
        s.request.geometry.quadrantMask==NCG76QuadrantPolicy::FullMask?"FULL":"SELECTED",
        s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    if(s.request.physicalZManual)RtPrintf("[EDM384] event=BEGIN session=%llu E=%u source=PHYSICAL_AD axisMask=%u motion=COORDINATED_NATIVE B=%u parameterFeeds=%s Fmode=%s E5=%.6f E6=%.6f E7=%.6f E8=%.6f E9=%.6f maxFeedMmMin=%.6f maxRetreatMmMin=%.6f flushAccSeconds=%.6f flushDecSeconds=%.6f generatorControl=EXTERNAL softwareS92=0 softwareS93=0 externalPowerOff=UNCONFIRMED\n",
        static_cast<unsigned long long>(s.session),m_recipe.Current().eCode,
        (EDM384Axes::ExistingMask(s.frame.axisIdentity)&~s.request.concurrentSpindleMask),s.request.retreatMode,
        s.sourceG==76?"G76_E_ROW":"NORMAL",s.sourceG==76?orbitFeedSource:"SOURCE_BLOCK_OPTIONAL",
        static_cast<double>(s.gapBinding.config.workTimeUs)/1000000.0,s.gapBinding.config.jumpHeightMm,
        s.gapBinding.config.jumpSpeedPercent,s.gapBinding.config.machiningOverridePercent,s.gapBinding.config.referenceV,
        s.gapBinding.config.curve.maxFeedMmPerMin,s.gapBinding.config.curve.maxRetreatMmPerMin,
        s.gapBinding.config.flushProfile.accelerationTimeSeconds,s.gapBinding.config.flushProfile.decelerationTimeSeconds);
    if(processPath)PrintParent(s.sourceG,s.sourceP,"event=FINISH_CONFIG session=%llu required=%u scope=THIS_PARENT rework=RESIDUAL_GAP_PATH periodicE5=INDEPENDENT forcedHeight=NORMAL_E6 discharge=0\n",
        static_cast<unsigned long long>(s.session),s.finishRequiredCount);
    if(processPath){
        const auto& geometry=s.request.geometry;
        const bool arc=s.sourceG==2||s.sourceG==3;
        const unsigned requested=s.prepared.explicitB?static_cast<unsigned>(s.pathSource.val('B')):
            s.prepared.inheritedB?s.prepared.inheritedBSource.value:0U;
        const char* geometryName=s.sourceG==33?"COORDINATED_HELIX":s.sourceG==1?"ANALYTIC_LINE":
            NCG76SphereRuntimeGeometry::ArcAxialTravelMm(geometry)!=0.0?"ANALYTIC_XYZ_HELIX":"ANALYTIC_ARC";
        PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d g=%d geometry=%s Fmode=%s nominalFcapMmMin=%.9f motionCeilingMmMin=%.9f B=%u inheritedB=%u parents=1 layers=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.sourceG,geometryName,
            s.pathSource.has('F')?"CURRENT_BLOCK_CAP":"PARAMETER_ONLY",s.request.nominalFeedCapMmMin,
            s.processMotionCeiling,s.request.retreatMode,s.prepared.inheritedB?1U:0U);
        if(s.sourceG==33){
            unsigned axis=0U;
            const auto& g=s.request.geometry;
            if(NCG33Helix::RotaryAxis(s.pathSource,g.frame.translation.axisIdentity,axis)==NCG33Helix::Error::None){
                PrintParent(33,"event=HELIX_CONFIG session=%llu axis=%c slot=%u leadMmPerRev=%.9g linearMm=%.9g startDeg=%.9g endDeg=%.9g turns=%.9g B=%u\n",
                    static_cast<unsigned long long>(s.session),g.frame.translation.axisIdentity.address[axis],axis+1U,
                    s.pathSource.val('K'),g.travelMm,g.startMCS[axis],g.endMCS[axis],
                    (g.endMCS[axis]-g.startMCS[axis])/360.0,s.request.retreatMode);
            }
        }
        if(arc)PrintParent(s.sourceG,s.sourceP,
            "event=ARC_GEOMETRY session=%llu plane=G%d sweepRad=%.9f radiusMm=%.9f axialMm=%.9f pathMm=%.9f full=%u\n",
            static_cast<unsigned long long>(s.session),s.frame.rotationPlane,geometry.arcSweepRad,geometry.radiusMm,
            NCG76SphereRuntimeGeometry::ArcAxialTravelMm(geometry),geometry.travelMm,
            geometry.arcSweepRad==NCG76SphereRuntimeGeometry::TwoPi?1U:0U);
        PrintParent(s.sourceG,s.sourceP,"event=B_RESOLUTION session=%llu g=%d authoredB=%d requestedB=%u effectiveB=%u forced=%u policy=%s origin=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceG,s.prepared.explicitB?static_cast<int>(requested):-1,
            requested,s.request.retreatMode,s.sourceG!=1&&requested!=2U?1U:0U,
            s.sourceG==33?"HELIX_ALWAYS_B2":s.sourceG==1?"SOURCE_MODAL":"ARC_ALWAYS_B2",s.prepared.explicitB?"EXPLICIT":
                s.prepared.inheritedB?"COMMITTED":"DEFAULT_B0");
        PrintParent(s.sourceG,s.sourceP,"event=FEED_POLICY session=%llu source=PARAMETERS optionalF=%u nominalFcapMmMin=%.9f modalFRead=0 flushIndependent=1 internalCeilingMmMin=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pathSource.has('F')?1U:0U,
            s.request.nominalFeedCapMmMin,s.processMotionCeiling);
        PrintParent(s.sourceG,s.sourceP,"event=PROCESS_PATH session=%llu valid=%u pathMm=%.9f nominalScope=THIS_PARENT signedGapHistory=RELEASED_ONE_B2 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.path.valid?1U:0U,s.path.totalLengthMm);
        // Observe the admitted native geometry on NC, after the immutable
        // frame has been checked. Never apply a second coordinate transform.
        PrintParent(s.sourceG,s.sourceP,"event=FRAME_MAPPING session=%llu distance=%d plane=%d rotation=%d angleDeg=%.9f wcs=%d Hmode=%d H=%d work=%d discharge=0\n",
            static_cast<unsigned long long>(s.session),s.frame.distanceMode,s.frame.rotationPlane,
            s.frame.rotationMode,s.frame.rotationAngleDeg,s.frame.wcsCode,s.frame.toolLengthMode,
            s.frame.toolHCode,s.frame.workMode);
        PrintParent(s.sourceG,s.sourceP,"event=NATIVE_PATH session=%llu startX=%.9f startY=%.9f startZ=%.9f endX=%.9f endY=%.9f endZ=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.request.geometry.startMCS[0],
            s.request.geometry.startMCS[1],s.request.geometry.startMCS[2],s.request.geometry.endMCS[0],
            s.request.geometry.endMCS[1],s.request.geometry.endMCS[2]);
        PrintParent(s.sourceG,s.sourceP,"event=PROGRAM_SOURCE session=%llu startX=%.9f startY=%.9f startZ=%.9f Xword=%.9f Yword=%.9f Zword=%.9f axisMask=%u centerU=%.9f centerV=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.request.geometry.frame.programStart[0],
            s.request.geometry.frame.programStart[1],s.request.geometry.frame.programStart[2],
            s.pathSource.val('X'),s.pathSource.val('Y'),s.pathSource.val('Z'),
            (s.pathSource.has('X')?1U:0U)|(s.pathSource.has('Y')?2U:0U)|(s.pathSource.has('Z')?4U:0U),
            s.frame.rotationCenterMM[0],s.frame.rotationCenterMM[1]);
        PrintParent(s.sourceG,s.sourceP,"event=FRAME_OFFSETS session=%llu extX=%.9f extY=%.9f extZ=%.9f wcsX=%.9f wcsY=%.9f wcsZ=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.frame.extOffsetMM[0],s.frame.extOffsetMM[1],
            s.frame.extOffsetMM[2],s.frame.wcsOffsetMM[0],s.frame.wcsOffsetMM[1],s.frame.wcsOffsetMM[2]);
        PrintParent(s.sourceG,s.sourceP,"event=TOOL_OFFSETS session=%llu Hmode=%d H=%d rawX=%.9f rawY=%.9f rawZ=%.9f effectiveX=%.9f effectiveY=%.9f effectiveZ=%.9f eccentricFrozen=%u discharge=0\n",
            static_cast<unsigned long long>(s.session),s.frame.toolLengthMode,s.frame.toolHCode,
            s.frame.toolOffsetMM[0],s.frame.toolOffsetMM[1],s.frame.toolOffsetMM[2],
            s.request.geometry.frame.fixedEccentric?s.request.geometry.frame.signedEccentricOffset[0]:NCTranslationToolOffsetMM(s.frame,0U),
            s.request.geometry.frame.fixedEccentric?s.request.geometry.frame.signedEccentricOffset[1]:NCTranslationToolOffsetMM(s.frame,1U),
            s.request.geometry.frame.fixedEccentric?s.request.geometry.frame.signedEccentricOffset[2]:NCTranslationToolOffsetMM(s.frame,2U),
            s.request.geometry.frame.fixedEccentric?1U:0U);
        PrintParent(s.sourceG,s.sourceP,"event=WORK_OFFSETS session=%llu mode=%d W=%d X=%.9f Y=%.9f Z=%.9f yawDeg=%.9f pitchDeg=%.9f rollDeg=%.9f centerU=%.9f centerV=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.frame.workMode,s.frame.workWCode,
            s.frame.workOffset[0],s.frame.workOffset[1],s.frame.workOffset[2],
            s.frame.workOffset[3],s.frame.workOffset[4],s.frame.workOffset[5],
            s.frame.workRotationCenterMM[0],s.frame.workRotationCenterMM[1]);
        PrintParent(s.sourceG,s.sourceP,"event=SCALE_FRAME session=%llu mode=%d factor=%.9f centerX=%.9f centerY=%.9f centerZ=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.frame.scalingMode,s.frame.scalingFactor,
            s.frame.scalingCenterMM[0],s.frame.scalingCenterMM[1],s.frame.scalingCenterMM[2]);
        PrintParent(s.sourceG,s.sourceP,"event=MIRROR_FRAME session=%llu mask=%u centerX=%.9f centerY=%.9f centerZ=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned>(s.frame.mirrorMask),
            s.frame.mirrorCenterMM[0],s.frame.mirrorCenterMM[1],s.frame.mirrorCenterMM[2]);
    }else if(timedContour){
        if(zeroDepth){
            const auto& g=s.request.geometry;
            const auto& direction=g.orbit.source.end;
            const bool explicitDirection=s.pathSource.has('X')||s.pathSource.has('Y')||s.pathSource.has('Z');
            PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=%u Q=%u B=%u inheritedB=%u geometry=%s nativeR=%.9f K=%.9f quadrantMask=%u nominalLegs=%u path=ZERO_DEPTH_EXPANSION plane=%s discharge=0\n",
                static_cast<unsigned long long>(s.session),s.pc,s.sourceP,g.orbit.source.polygonSides,
                s.request.retreatMode,s.prepared.inheritedB?1U:0U,
                NCG76OrbitContour::IsRadial(g)?"RADIAL":"ORBIT_CONTOUR",g.radiusMm,g.orbit.source.shapeAngleDeg,
                static_cast<unsigned>(g.quadrantMask),NCG76OrbitContour::NominalLegCountFor(g),orbitPlane);
            PrintParent(s.sourceG,s.sourceP,"event=EXPANSION_DIRECTION session=%llu source=%s programX=%.17g programY=%.17g programZ=%.17g axisX=%.9f axisY=%.9f axisZ=%.9f centerX=%.9f centerY=%.9f centerZ=%.9f depthMm=0 discharge=0\n",
                static_cast<unsigned long long>(s.session),explicitDirection?"XYZ":"DEFAULT_NEGATIVE_Z",
                direction[0],direction[1],direction[2],g.axis[0],g.axis[1],g.axis[2],
                g.startMCS[0],g.startMCS[1],g.startMCS[2]);
        }else if(NCG76OrbitContour::IsRadial(s.request.geometry)){
            const auto& g=s.request.geometry;
            PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=%u Q=%u B=%u inheritedB=%u geometry=RADIAL nativeR=%.9f K=%.9f quadrantMask=%u directions=%u layerStepProgramMm=%.9f nominalLegs=%u terminalCenter=1 completion=OUTWARD_SPOKES\n",
                static_cast<unsigned long long>(s.session),s.pc,s.sourceP,g.orbit.source.polygonSides,
                s.request.retreatMode,s.prepared.inheritedB?1U:0U,g.radiusMm,g.orbit.source.shapeAngleDeg,
                static_cast<unsigned>(g.quadrantMask),NCG76OrbitContour::RadialDirectionCount(g),g.layerStepMm,
                NCG76OrbitContour::NominalLegCountFor(g));
        }else if(s.request.geometry.quadrantMask!=NCG76QuadrantPolicy::FullMask)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=%u Q=%u geometry=ORBIT_CONTOUR nativeR=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=SELECTED_QUADRANTS shape=%s plane=%s additional=TERMINAL_SELECTED_CONTOUR completion=SOURCE_L directionalClipping=1 disjoint=VIA_CENTER discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.sourceP,s.request.geometry.orbit.source.polygonSides,
            s.request.geometry.radiusMm,orbitFcapMmMin,s.request.retreatMode,s.prepared.inheritedB?1U:0U,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),NCG76Mode::ShapeName(s.sourceP),
            orbitPlane);
        else if(NCG76OrbitContour::IsAngleTaperContour(s.request.geometry))PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=%u Q=%u geometry=ORBIT_CONTOUR nativeR=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=CENTER_LEAD_THEN_ANGLE_GROW shape=%s plane=%s additional=TERMINAL_FULL_CONTOUR completion=SOURCE_L discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.sourceP,s.request.geometry.orbit.source.polygonSides,
            s.request.geometry.radiusMm,orbitFcapMmMin,s.request.retreatMode,s.prepared.inheritedB?1U:0U,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),NCG76Mode::ShapeName(s.sourceP),
            orbitPlane);
        else if(NCG76Mode::IsFixedRadius(s.sourceP))PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=%u Q=%u geometry=ORBIT_CONTOUR nativeR=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=FIXED_RADIUS_ADVANCE shape=%s plane=TARGET_NORMAL additional=TERMINAL_FULL_CONTOUR completion=SOURCE_L directionalClipping=0 depthReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.sourceP,s.request.geometry.orbit.source.polygonSides,
            s.request.geometry.radiusMm,orbitFcapMmMin,s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs,
            NCG76Mode::ShapeName(s.sourceP));
        else if(s.sourceP==26U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=26 Q=%u geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=APPROACH_THEN_FIXED_PLANE_GROW additional=TERMINAL_POLYGON sideLegs=%u corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.orbit.source.polygonSides,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs,s.request.geometry.orbit.source.polygonSides);
        else if(s.sourceP==23U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=23 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=APPROACH_THEN_FIXED_PLANE_GROW additional=TERMINAL_DIAMOND sideLegs=4 corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs);
        else if(s.sourceP==22U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=22 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=APPROACH_THEN_FIXED_PLANE_GROW additional=TERMINAL_SQUARE sideLegs=4 corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs);
        else if(s.sourceP==21U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=21 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u path=APPROACH_THEN_FIXED_PLANE_GROW additional=TERMINAL_ANALYTIC_CIRCLE plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry));
        else if(s.sourceP==16U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=16 Q=%u geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u additional=TERMINAL_POLYGON sideLegs=%u corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.orbit.source.polygonSides,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs,s.request.geometry.orbit.source.polygonSides);
        else if(s.sourceP==13U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=13 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u additional=TERMINAL_DIAMOND sideLegs=4 corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs);
        else if(s.sourceP==12U)PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=12 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u additional=TERMINAL_SQUARE sideLegs=4 corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs);
        else
        PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d P=11 geometry=ORBIT_CONTOUR nativeR=%.9f contourAngleDeg=%.9f F=%.9f B=%u inheritedB=%u nominalLegs=%u additional=TERMINAL_ANALYTIC_CIRCLE plane=%s depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.radiusMm,
            s.pathSource.has('K')?s.pathSource.val('K'):0.0,orbitFcapMmMin,
            s.request.retreatMode,s.prepared.inheritedB?1U:0U,nominalLegs,orbitPlane);
        PrintParent(s.sourceG,s.sourceP,"event=PROCESS_PATH session=%llu valid=%u pathMm=%.9f kind=ORBIT_CONTOUR gap=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.path.valid?1U:0U,s.path.totalLengthMm);
    }else if(ballScan){
        PrintParent(76,s.sourceP,"event=BEGIN session=%llu pc=%d B=%u inheritedB=%u target=%s path=%s topDownFinish=%u pathMm=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.retreatMode,s.prepared.inheritedB?1U:0U,
            s.sourceP==54U?"HUB":"POLE",ballSpiral?"AXIAL_LEAD_SPIRAL_RIM_REVERSE":"AXIAL_LEAD_RADIAL_RETURN",
            s.request.ballTopDown?1U:0U,s.path.totalLengthMm);
    }else{
        PrintParent(s.sourceG,s.sourceP,"event=BEGIN session=%llu pc=%d layers=%u R=%.9f K=%.9f F=%.9f B=%u inheritedB=%u radiusLaw=R_MINUS_DEPTH contour=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pc,s.request.geometry.circleLayerCount,
            s.request.geometry.radiusMm,s.request.geometry.layerStepMm,orbitFcapMmMin,s.request.retreatMode,s.prepared.inheritedB?1U:0U,
            s.request.geometry.quadrantMask==NCG76QuadrantPolicy::FullMask?"ANALYTIC_CIRCLE":"SELECTED_ANALYTIC_SECTORS");
        PrintParent(s.sourceG,s.sourceP,"event=PROCESS_PATH session=%llu valid=%u pathMm=%.9f nativeR=%.9f nativeK=%.9f gap=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.path.valid?1U:0U,s.path.totalLengthMm,
            s.request.geometry.radiusMm,s.request.geometry.layerStepMm);
    }
    const unsigned routeMode=NCG76SphereCycle::EffectiveFlushRouteMode(s.request);
    const bool ballCenterFlush=ballScan&&s.request.retreatMode>=3U;
    const bool layeredFlush=NCG76SphereRetreat::LayeredSphereWash(s.request.geometry,s.request.retreatMode);
    const bool centerRouteAvailable=s.sourceG==76&&
        ((s.request.retreatMode==2U&&NCG76CenterB2Route::SupportsBallArm(s.request.geometry))||
         (s.sourceP==50U&&(s.request.retreatMode==2U||layeredFlush)));
    const bool radialRoute=NCG76OrbitContour::IsRadial(s.request.geometry)&&(routeMode==3U||routeMode==4U);
    const bool retainedFlush=s.request.physicalZManual&&s.request.retreatMode==2U;
    const char* route=ballCenterFlush?(s.request.retreatMode==3U?"BALL_POLE_HUB_THEN_AXIS":"BALL_DISTANCE_FROM_CUT"):
        centerRouteAvailable?"VERIFIED_CENTER_OR_ORIGINAL_PATH":
        retainedFlush?(radialRoute?"CURRENT_SPOKE_AXIS_THEN_HISTORY":"VISITED_PATH_THEN_HISTORY"):
        radialRoute?"RADIAL_HUB_THEN_AXIS":routeMode==2U?(zeroDepth?"VISITED_PLANAR_PATH":"SAME_PARENT_PATH"):routeMode==3U?
        (processPath?"CENTERLINE_AXIS_COALESCED":"CENTER_THEN_AXIS"):routeMode==4U?
        (processPath?"CENTERLINE_DIAGONAL_COALESCED":"DIAGONAL_CENTER_THEN_AXIS"):routeMode==1U?
        "MACHINE_POSITIVE_Z":(processPath||timedContour)?"OPPOSITE_STOPPED_TANGENT":"OPPOSITE_NATIVE_CUT_AXIS";
    if(s.sourceG==76&&s.request.physicalZManual){
        const auto& geometry=s.request.geometry;
        if(routeMode>=3U||ballCenterFlush||centerRouteAvailable){
            auto axis=geometry.axis;
            if(!timedContour||NCG76OrbitContour::CenterFlushAxis(geometry,axis))
                PrintParent(s.sourceG,s.sourceP,"event=FLUSH_AXIS session=%llu B=%u routeB=%u plane=%s liftUnitX=%.9f liftUnitY=%.9f liftUnitZ=%.9f frame=MCS discharge=0\n",
                    static_cast<unsigned long long>(s.session),s.request.retreatMode,routeMode,orbitPlane,
                    -axis[0],-axis[1],-axis[2]);
        }
    }
    if(timedContour&&!NCG76OrbitContour::IsRadial(s.request.geometry)&&
       NCG76SphereRuntimeGeometry::SupportsJoinedBottomContour(s.request.geometry,s.request.retreatMode)&&
       NCG76OrbitContour::FinishEnabled(s.request.geometry)){
        const bool direct=NCG76SphereRuntimeGeometry::HasJoinedBottomContour(s.request.geometry);
        PrintParent(s.sourceG,s.sourceP,"event=B%u_BOTTOM_JOIN session=%llu P=%u mask=%u route=%s approachLegs=%u retreat=%s pathMm=%.9f\n",
            static_cast<unsigned>(s.request.retreatMode),static_cast<unsigned long long>(s.session),s.sourceP,
            static_cast<unsigned>(s.request.geometry.quadrantMask),direct?"DIRECT_AT_PERIMETER":"VIA_DEFINED_ENTRY",
            NCG76SphereRetreat::ContourApproachCount(s.request.geometry),
            routeMode==2U?"CURRENT_LAP_THEN_APPROACH":route,s.path.totalLengthMm);
    }
    if(s.sourceG==76&&NCG76Mode::IsTaper(s.sourceP)){
        const auto& geometry=s.request.geometry;
        NCG76SphereCoordinates::Point8 coneStart=geometry.startMCS;
        const bool coneStartValid=!NCG76OrbitContour::HasTaperLead(geometry)||
            NCG76OrbitContour::EndpointAt(geometry,1U,coneStart);
        PrintParent(s.sourceG,s.sourceP,"event=TAPER_CONFIG session=%llu mode=%u angleDeg=%.9f angleReference=%s radiusProgramMm=%.9f nativeR=%.9f axialDepthMm=%.9f centerLeadDepthMm=%.9f coneGrowDepthMm=%.9f nominalLegs=%u growthInterpolation=%s coneStartValid=%u coneStartX=%.9f coneStartY=%.9f coneStartZ=%.9f explicitMode=%u explicitAngle=%u source=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned>(geometry.orbit.taperMode),
            NCG76OrbitContour::TaperAngleDeg(geometry),geometry.orbit.taperMode?"ORBIT_PLANE":"R_AND_DEPTH",
            geometry.orbit.source.radiusMm,geometry.radiusMm,NCG76OrbitContour::TaperAxialDepth(geometry),NCG76OrbitContour::TaperLeadDepth(geometry),
            NCG76OrbitContour::TaperGrowDepth(geometry),NCG76OrbitContour::NominalLegCountFor(geometry),
            polygonGrowth?"QUADRATIC":curveSpans!=0U?"SPIRAL":"SEGMENTED",
            coneStartValid?1U:0U,coneStart[0],coneStart[1],coneStart[2],
            s.pathSource.has('I')?1U:0U,s.pathSource.has('A')?1U:0U,
            s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    }
    TraceG76SphereStartupSameThread(48U,"SOURCE_LOGS_DONE");
    const auto& binding=s.gapBinding;const auto& config=binding.config;
    if(NCMachiningTime::Enabled(s.machiningTime))
        PrintParent(s.sourceG,s.sourceP,"event=TIME_CONFIG session=%llu totalLimitUs=%llu additionalUs=%llu scope=THIS_PARENT H=VALID_PROCESS_TIME HOLD=PAUSED timeLimit=NORMAL_COMPLETION G76=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.request.totalLimitUs),
            static_cast<unsigned long long>(s.request.additionalUs),
            ballSpiral||s.sourceP==52U?"VISITED_CURVE_TO_POLE":"CURRENT_CENTER");
    if(s.sourceG==76)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_COMPLETION_CONFIG build=EDM355 session=%llu lSource=%s requiredPasses=%u enabled=%u targetPercent=%.6f field=%u source=%s order=NOMINAL_H_INSPECTION pass=CONSECUTIVE_FULL_SWEEPS retryLimit=%u retries=ADDITIONAL_FAILED_SWEEPS zero=UNLIMITED discharge=0\n",
            static_cast<unsigned long long>(s.session),s.pathSource.has('L')?"EXPLICIT":"DEFAULT",
            static_cast<unsigned>(s.request.orbitInspectionRounds),s.request.orbitInspectionRounds?1U:0U,
            s.request.orbitThresholdScaled/1000000.0,s.orbitCompletionBinding.field,
            s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION",static_cast<unsigned>(s.request.orbitRetryLimit));
    if(config.orbitFeedsEnabled&&NCG76OrbitContour::IsRadial(s.request.geometry))
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f geometry=RADIAL source=%s\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin,
            s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&NCG76Mode::IsFixedRadius(s.sourceP))
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f entry=ORBIT fixedRadiusAdvance=ORBIT terminalContour=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==26U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f depth=CUTTING grow=ORBIT entry=ORBIT polygonSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==23U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f depth=CUTTING grow=ORBIT entry=ORBIT diamondSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==22U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f depth=CUTTING grow=ORBIT entry=ORBIT squareSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==21U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f depth=CUTTING grow=ORBIT entry=ORBIT circle=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&NCG76OrbitContour::IsAngleTaperContour(s.request.geometry))
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f centerLead=CUTTING taperGrow=ORBIT terminalContour=ORBIT return=RETURN multiplier=ONCE source=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin,
            s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==16U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f grow=ORBIT entry=ORBIT polygonSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==13U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f grow=ORBIT entry=ORBIT diamondSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled&&s.sourceG==76&&s.sourceP==12U)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f grow=ORBIT entry=ORBIT squareSides=ORBIT return=RETURN multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    else if(config.orbitFeedsEnabled)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_FEED_CONFIG session=%llu cuttingScale=%.9f machiningPct=%.6f orbitScale=%.9f orbitPct=%.6f FcapMmMin=%.6f depth=CUTTING entry=ORBIT circle=ORBIT multiplier=ONCE source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),config.curve.cuttingScaleMmPerVoltMin,
            config.machiningOverridePercent,config.orbitScaleMmPerVoltMin,config.orbitOverridePercent,orbitFcapMmMin);
    PrintParent(s.sourceG,s.sourceP,"event=GAP_BINDING session=%llu enabled=%u reason=%s error=%s field=%u recipe=%llu tuning=%llu E5us=%llu E6mm=%.6f E7pct=%.3f E8pct=%.3f E9V=%.3f source=%s AD=%u maxMissedPdoCycles=%u motionApplied=0 discharge=0\n",
        static_cast<unsigned long long>(s.session),binding.ready?1U:0U,NCG76SphereGapBinding::ReasonName(binding.reason),
        EDM58::BindingErrorName(binding.error),binding.failedFieldId,static_cast<unsigned long long>(config.recipeGeneration),
        static_cast<unsigned long long>(config.tuningGeneration),static_cast<unsigned long long>(config.workTimeUs),
        config.jumpHeightMm,config.jumpSpeedPercent,config.machiningOverridePercent,config.referenceV,
        s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION",
        s.request.physicalZManual?static_cast<unsigned>(m_edmGapChannel.GetProfile().adIndex):0U,
        static_cast<unsigned>(config.maxMissedPdoCycles));
    PrintParent(s.sourceG,s.sourceP,"event=GAP_GAIN_CONFIG session=%llu bindingReady=%u enabled=%u gainSource=%s table=%u E=%u PositiveGain1=%.6f PositiveGain2=%.6f PositiveGain3=%.6f NegativeGain1=%.6f NegativeGain2=%.6f NegativeGain3=%.6f fileUnchanged=1 discharge=0\n",
        static_cast<unsigned long long>(s.session),binding.ready?1U:0U,binding.specialGain.enabled?1U:0U,
        binding.ready?(binding.specialGain.enabled?"E_ROW":"PROCESS_FILE"):"UNAVAILABLE",binding.specialGain.selection.tableId,
        static_cast<unsigned>(binding.specialGain.selection.eCode),config.curve.positiveGain[0],config.curve.positiveGain[1],
        config.curve.positiveGain[2],config.curve.negativeGain[0],config.curve.negativeGain[1],config.curve.negativeGain[2]);
    PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu enabled=%u domain=%s historyCapacity=%u nominalParentOnly=1 work=%s E5=NOMINAL_FORWARD_ONLY source=%s AD=%u discharge=0\n",
        s.request.physicalZManual?"PHYSICAL_MOTION_CONFIG":"SIM_MOTION_CONFIG",
        static_cast<unsigned long long>(s.session),binding.ready&&config.signedMotionEnabled?1U:0U,
        processPath?"SOURCE_AND_RELEASED_PREDECESSOR_B2":"PREVIOUS_COMPLETED_LEG",1U,
        processPath?"SOURCE_FORWARD":ballSpiral?"AXIAL_LEAD_SPIRAL_RIM":
            growthInterpolation?growthInterpolation:zeroDepth?"ZERO_DEPTH_EXPANSION":
            NCG76OrbitContour::IsRadial(s.request.geometry)?"RADIAL_SPOKES":
            s.request.geometry.quadrantMask!=NCG76QuadrantPolicy::FullMask?"SELECTED_QUADRANT_PATH":
            NCG76OrbitContour::IsAngleTaperContour(s.request.geometry)?"ANGLE_TAPER_CENTER_LEAD_AND_GROW":
            timedContour?(NCG76Mode::HasFixedStraightSides(s.sourceP)?"FIXED_RADIUS_STRAIGHT_SIDES":
                s.sourceP==26U?"P26_26_EXACT_STOP_LEGS":s.sourceP==23U?"P23_26_EXACT_STOP_LEGS":
                s.sourceP==22U?"P22_26_EXACT_STOP_LEGS":s.sourceP==21U?"P21_26_EXACT_STOP_LEGS":
                s.sourceP==16U?"P16_25_EXACT_STOP_LEGS":s.sourceP==13U?"P13_25_EXACT_STOP_LEGS":
                s.sourceP==12U?"P12_25_EXACT_STOP_LEGS":"P11_25_EXACT_STOP_LEGS"):"INITIAL_DEPTH_CIRCLE_ENTRY_ORBIT",
        s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION",
        s.request.physicalZManual?static_cast<unsigned>(m_edmGapChannel.GetProfile().adIndex):0U);
    TraceG76SphereStartupSameThread(49U,"RECIPE_LOGS_DONE");
    NCG76SphereCycle::FlushConfig flush{};
    const bool flushReady=NCG76SphereGapProcess::BuildFlushConfig(config,s.request.feedMmMin,flush)&&flush.enabled;
    PrintParent(s.sourceG,s.sourceP,"event=FLUSH_CONFIG session=%llu enabled=%u B=%u routeB=%u route=%s quadrantB0Policy=%s heightMm=%.6f feedMmMin=%.6f zeroSamples=%u historyShort=%s previousParentLimit=%u source=%s discharge=0\n",
        static_cast<unsigned long long>(s.session),flushReady?1U:0U,s.request.retreatMode,routeMode,route,
        ballCenterFlush||layeredFlush||routeMode==s.request.retreatMode?"NOT_APPLICABLE":radialRoute?"RADIAL_HUB_THEN_AXIS":"CENTER_AXIS_TO_PRESERVE_SELECTION",
        flushReady?flush.heightMm:0.0,flushReady?flush.feedMmMin:0.0,s.request.settleSamples,
        ballCenterFlush||layeredFlush?"CLAMP_TO_VISITED_SAME_BLOCK":retainedFlush?"CLAMP_TO_AVAILABLE":
            routeMode==2U?(zeroDepth?"CLAMP_TO_VISITED":"DEFER"):"NOT_APPLICABLE",
        retainedFlush?NCHoldPolicy::MaximumPreviousParents:0U,s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    TraceG76SphereStartupSameThread(50U,"FLUSH_LOG_DONE");
    if(s.request.physicalZManual)PrintParent(s.sourceG,s.sourceP,"event=SHORT_RETREAT_BOUNDARY_CONFIG session=%llu enabled=%u timeoutMs=%u scope=QUALIFIED_SHORT_AT_EXHAUSTED_RETREAT HOLD=RESET_COUNTER source=PHYSICAL_AD discharge=0\n",
        static_cast<unsigned long long>(s.session),config.shortRetreatBoundaryTimeoutMs?1U:0U,
        config.shortRetreatBoundaryTimeoutMs);
    // Cooked native feeds are frozen once with this parent. A disabled E11/E13
    // approach is explicit metadata; it never rewrites a stored raw recipe.
    PrintParent(s.sourceG,s.sourceP,"event=FLUSH_SPEED_CONFIG session=%llu independent=%u Pump1=%.6f Pump2=%.6f Pump3=%.6f Pump4=%.6f Pump5=%.6f approachEnabled=%u reason=%s field=%u E11pct=%.3f E13mm=%.6f nativeBase=%.6g final=%.6f unit=mm/min source=SOFTWARE_SIMULATION discharge=0\n",
        static_cast<unsigned long long>(s.session),flushReady&&flush.independentFeedsEnabled?1U:0U,
        flush.centerRetreatFeedMmMin,flush.axisRetreatFeedMmMin,flush.centerReturnFeedMmMin,
        flush.axisReturnFeedMmMin,flush.pathRetreatFeedMmMin,flushReady&&flush.finalApproachEnabled?1U:0U,
        NCG76SphereGapBinding::ApproachReasonName(binding.approachReason),binding.approachFailedFieldId,
        binding.resolvedE11Percent,config.finalApproachDistanceMm,config.flushProfile.finalApproachMmPerMin,
        flush.finalApproachFeedMmMin);
    TraceG76SphereStartupSameThread(51U,"SPEED_LOG_DONE");
    // E11 has its own confirmed unit even when E13 has not enabled an
    // approach. This is diagnostic resolution only, never a motion target.
    double resolvedApproachCap=0.0;
    if(binding.e11UnitSource!=NCG76SphereGapBinding::E11UnitSource::Unavailable&&
        config.enabled&&std::isfinite(binding.resolvedE11Percent)&&binding.resolvedE11Percent>=10.0&&
        binding.resolvedE11Percent<=100.0){
        const double scaled=config.flushProfile.finalApproachMmPerMin*
            ((binding.resolvedE11Percent/100.0)*(config.jumpSpeedPercent/100.0));
        if(std::isfinite(scaled)&&scaled>0.0)resolvedApproachCap=(std::min)(s.request.feedMmMin,scaled);
    }
    PrintParent(s.sourceG,s.sourceP,"event=E11_PERCENT_CONFIG session=%llu E11pct=%.6g unit=%% source=%s basis=NATIVE_PUMP_STG_AND_E7 nativeBase=%.6g E7pct=%.6g resolvedCapMmMin=%.6g approachEnabled=%u distanceZeroSentinel=%u discharge=0\n",
        static_cast<unsigned long long>(s.session),binding.resolvedE11Percent,
        NCG76SphereGapBinding::E11UnitSourceName(binding.e11UnitSource),config.flushProfile.finalApproachMmPerMin,
        config.jumpSpeedPercent,resolvedApproachCap,flushReady&&flush.finalApproachEnabled?1U:0U,
        binding.distanceZeroSentinel?1U:0U);
    TraceG76SphereStartupSameThread(52U,"E11_LOG_DONE");
    PrintParent(s.sourceG,s.sourceP,"event=APPROACH_CONFIG session=%llu status=%s reason=%s error=%s field=%u E11field=%u E13field=%u rawE11=%lld rawE13=%lld rawOnlyWhenDisabled=1 discharge=0\n",
        static_cast<unsigned long long>(s.session),flushReady&&flush.finalApproachEnabled?"APPROACH_ENABLED":"APPROACH_DISABLED",
        NCG76SphereGapBinding::ApproachReasonName(binding.approachReason),EDM58::BindingErrorName(binding.approachError),
        binding.approachFailedFieldId,binding.approachFields[0],binding.approachFields[1],
        static_cast<long long>(binding.approachValues[0]),static_cast<long long>(binding.approachValues[1]));
    PrintParent(s.sourceG,s.sourceP,"event=INITIAL_SLOW_CONFIG session=%llu enabled=%u reason=%s error=%s field=%u E19field=%u E20field=%u rawE19=%lld rawE20=%lld activeE19pct=%.6g activeE20mm=%.6g nativeBase=%.6g capMmMin=%.6g unit=mm/min discharge=0\n",
        static_cast<unsigned long long>(s.session),flushReady&&flush.initialSlowEnabled?1U:0U,
        NCG76SphereGapBinding::ApproachReasonName(binding.initialSlowReason),EDM58::BindingErrorName(binding.initialSlowError),
        binding.initialSlowFailedFieldId,binding.initialSlowFields[0],binding.initialSlowFields[1],
        static_cast<long long>(binding.initialSlowValues[0]),static_cast<long long>(binding.initialSlowValues[1]),
        config.initialSlowPercent,config.initialSlowDistanceMm,config.flushProfile.initialSlowMmPerMin,
        flush.initialSlowFeedMmMin);
    PrintParent(s.sourceG,s.sourceP,"event=DEEP_FLUSH_CONFIG session=%llu enabled=%u reason=%s error=%s field=%u E21field=%u E22field=%u rawE21=%lld rawE22=%lld activePeriod=%u activeFactor=%.6g baseHeightMm=%.12f deepHeightMm=%.12f scope=%s count=SUCCESS_ONLY discharge=0\n",
        static_cast<unsigned long long>(s.session),flushReady&&flush.deepFlushEnabled?1U:0U,
        NCG76SphereGapBinding::DeepFlushReasonName(binding.deepFlushReason),EDM58::BindingErrorName(binding.deepFlushError),
        binding.deepFlushFailedFieldId,binding.deepFlushFields[0],binding.deepFlushFields[1],
        static_cast<long long>(binding.deepFlushValues[0]),static_cast<long long>(binding.deepFlushValues[1]),
        config.deepFlushCycleInterval,config.deepFlushHeightMultiplier,config.jumpHeightMm,config.deepFlushHeightMm,
        processPath?"CONSECUTIVE_PROCESS_CHAIN":"SAME_PARENT");
    TraceG76SphereStartupSameThread(53U,"START_LOGS_DONE");
    return WaitForG76SphereCallback;
}

// EDM308 FIX1: a named callback makes the expected target independently
// comparable before NC invokes a saved function pointer. It does not alter
// the parent poll, completion proof, HOLD, or RT execution state machine.
bool NCManager::WaitForG76SphereCallback(NCManager* nc)
{
    if(nc==nullptr)return false;
    nc->TraceG76SphereStartupSameThread(G76SphereStartupCallbackEnter,"CALLBACK_ENTER");
    const bool ready=nc->PollG76SphereSameThread();
    nc->TraceG76SphereStartupSameThread(G76SphereStartupCallbackLeave,"CALLBACK_LEAVE");
    return ready;
}

bool NCManager::ValidateG76SphereWaitCallbackSameThread(WaitConditionFunc callback)
{
    const auto& s=*m_g76Sphere;
    if(!s.active||!s.bound||!s.submitted)return true;
    if(callback==WaitForG76SphereCallback)return true;
    // Compare representations only; never call or dereference the suspect
    // address. The existing rejection path revokes this parent and requests
    // the same controlled emergency stop used by other integrity failures.
    std::uint64_t actual=0ULL,expected=0ULL;
    const WaitConditionFunc target=WaitForG76SphereCallback;
    static_assert(sizeof(callback)<=sizeof(actual),"Callback diagnostic requires a bounded x64 pointer.");
    std::memcpy(&actual,&callback,sizeof(callback));std::memcpy(&expected,&target,sizeof(target));
    PrintParent(s.sourceG,s.sourceP,"event=WAIT_CALLBACK_REJECT session=%llu pc=%d callback=0x%llx expected=0x%llx invoked=0 discharge=0\n",
        static_cast<unsigned long long>(s.session),s.pc,static_cast<unsigned long long>(actual),
        static_cast<unsigned long long>(expected));
    // Clear the saved pointer before rejection retires active state. A later
    // ordinary wait boundary must never inherit this invalid address.
    m_waitCallback=nullptr;
    RejectG76SphereSameThread("WAIT_CALLBACK_CORRUPT",AlarmManager::NC_WAIT_CALLBACK);
    return false;
}

bool NCManager::ReadNCReturnProbeSameThread(const NCReturnProbe& probe,std::uintptr_t& actual) noexcept
{
    actual=0U;
    if(!probe.active||!probe.available||probe.slot==nullptr)return false;
    // Read exactly the representation of one saved pointer. Volatile byte
    // loads prevent reusing the entry sample and avoid pointer-type aliasing.
    // No preceding/following stack word is inspected, and nothing is written
    // through the slot pointer. Only the owning live frame supplies this slot.
    const volatile unsigned char* source=static_cast<const volatile unsigned char*>(probe.slot);
    unsigned char* target=reinterpret_cast<unsigned char*>(&actual);
    for(std::size_t i=0U;i<sizeof(actual);++i)target[i]=source[i];
    return true;
}

void NCManager::TraceG76SphereReturnProbeSameThread(NCReturnProbe& probe,const char* frame,unsigned stage,bool finish)
{
    const auto& s=*m_g76Sphere;
    const bool early=stage>=32U&&stage<64U&&m_g76Confirmation.confirmed&&m_state==NCState::RUN;
    if(probe.active&&stage<64U&&frame!=nullptr&&((s.active&&s.submitted&&s.bound)||early)){
        std::uintptr_t actual=0U;
        const bool read=ReadNCReturnProbeSameThread(probe,actual);
        const bool mismatch=read&&actual!=probe.expected;
        const std::uint64_t context=s.session?s.session:m_g76SphereNextSession;
        const bool first=probe.loggedSession!=context;
        if(first||(mismatch&&probe.mismatchLoggedSession!=context)){
            StartupStackPattern pattern{};
            if(mismatch)ReadStartupStackPattern(probe.slot,s.frame,pattern);
            probe.loggedSession=context;
            if(mismatch)probe.mismatchLoggedSession=context;
            PrintParent(s.sourceG,s.sourceP,"event=RETURN_PROBE session=%llu pc=%d frame=%.16s stage=%u available=%u status=%s slot=0x%llx expected=0x%llx actual=0x%llx readBytes=%u action=OBSERVE_ONLY discharge=0\n",
                static_cast<unsigned long long>(s.session),s.pc,frame,stage,read?1U:0U,
                !read?"UNAVAILABLE":mismatch?"MISMATCH":"MATCH",
                static_cast<unsigned long long>(reinterpret_cast<std::uintptr_t>(probe.slot)),
                static_cast<unsigned long long>(probe.expected),static_cast<unsigned long long>(actual),
                read?static_cast<unsigned>(sizeof(actual)):0U);
            if(mismatch)PrintParent(s.sourceG,s.sourceP,"event=RETURN_PATTERN session=%llu frame=%.16s stage=%u readable=%u bytes=%u matched=%u exactSnapshot=%u q0=0x%llx q1=0x%llx q2=0x%llx q3=0x%llx expectedRun=%llu action=OBSERVE_ONLY discharge=0\n",
                static_cast<unsigned long long>(s.session),frame,stage,pattern.readable?1U:0U,
                pattern.readable?static_cast<unsigned>(sizeof(s.frame)):0U,pattern.matchedBytes,
                pattern.readable&&pattern.matchedBytes==sizeof(s.frame)?1U:0U,
                static_cast<unsigned long long>(pattern.words[0]),static_cast<unsigned long long>(pattern.words[1]),
                static_cast<unsigned long long>(pattern.words[2]),static_cast<unsigned long long>(pattern.words[3]),
                static_cast<unsigned long long>(s.frame.runToken));
        }
    }
    if(finish){
        // The RAII owner calls this before its function frame disappears.
        // Expired addresses cannot be sampled by a later startup stage.
        probe.active=false;probe.available=false;probe.slot=nullptr;probe.expected=0U;
    }
}

void NCManager::TraceG76SphereStartupSameThread(unsigned stage,const char* name)
{
    auto& s=*m_g76Sphere;
    const bool early=stage>=32U&&stage<64U&&m_g76Confirmation.confirmed&&m_state==NCState::RUN;
    if(stage>=64U||name==nullptr||(!(s.active&&s.submitted&&s.bound)&&!early))return;
    const std::uint64_t bit=1ULL<<stage;
    if((s.startupTraceMask&bit)!=0ULL)return;
    s.startupTraceMask|=bit;
    TraceG76SphereReturnProbeSameThread(m_ncDispatchScratch->engineReturnProbe,"ENGINE",stage);
    TraceG76SphereReturnProbeSameThread(m_ncDispatchScratch->taskReturnProbe,"TASK",stage);
    // The fine-grained Start checks only sample the owning live slots.
    // Healthy checks emit no additional formatted log. A first mismatch is
    // reported by RETURN_PROBE/RETURN_PATTERN with this exact stage number.
    if(stage>=40U&&stage<=53U)return;
    const WaitConditionFunc callback=m_waitCallback,target=WaitForG76SphereCallback;
    std::uint64_t actual=0ULL,expected=0ULL;
    static_assert(sizeof(callback)<=sizeof(actual),"Callback diagnostic requires a bounded x64 pointer.");
    std::memcpy(&actual,&callback,sizeof(callback));std::memcpy(&expected,&target,sizeof(target));
    // This helper is reached only by NC. At most 64 stage records per parent,
    // plus at most two return-probe records for each of the two NC frames.
    // No RT printing, allocation, stack query, or timing-guard modification.
    PrintParent(s.sourceG,s.sourceP,"event=STARTUP_STAGE session=%llu pc=%d stage=%u name=%.32s callback=0x%llx expected=0x%llx match=%u sizeNC=%llu sizeSnapshot=%llu sizeFeedback=%llu discharge=0\n",
        static_cast<unsigned long long>(s.session),s.pc,stage,name,
        static_cast<unsigned long long>(actual),static_cast<unsigned long long>(expected),callback==target?1U:0U,
        static_cast<unsigned long long>(sizeof(NCManager)),static_cast<unsigned long long>(sizeof(NCTranslationSnapshot)),
        static_cast<unsigned long long>(sizeof(MotionG76SphereFeedback)));
}

void NCManager::CommitG76SphereCaptureSameThread(NCBlockDispatchId dispatch,const MotionProgramBlockCapture& capture,
    const NCProgramCommitSnapshot& commit,bool committed,bool ledgerFound,const NCBlockLifecycleSnapshot& ledger,int pc,int line)
{
    auto& s=*m_g76Sphere;if(!s.active||s.dispatch!=dispatch)return;
    const bool capturesF=s.pathSource.has('F');
    const bool feedCurrent=s.sourceG==76?IsG76OrbitFeedCurrentSameThread():
        (capturesF?IsCncFeedValueCurrentSameThread(s.feed,s.request.physicalZManual):
            !s.feed.valid&&!s.feed.programmed&&s.feed.feedMMMin==0.0&&s.request.nominalFeedCapMmMin==0.0);
    bool valid=committed&&commit.IsValid()&&ledgerFound&&!s.bound&&pc==s.pc&&line==s.line&&
        commit.scope==NCProgramScope::MEMORY&&commit.frameId==NC_PROGRAM_FRAME_ID_INVALID&&
        commit.sourcePC==pc&&commit.cacheGeneration==s.cache&&ledger.dispatchId==dispatch&&
        ledger.programCommitted&&!ledger.ncDispatchFailed&&!ledger.motionCaptureOverflow&&ledger.sourceLineNumber==line&&
        SameSource(commit,ledger.programTarget)&&SameSource(commit,ledger.programCommit)&&commit.sequence==ledger.programCommit.sequence&&
        capture.count==1U&&!capture.overflow&&ledger.motionSegmentCount==1U&&feedCurrent&&
        IsG76SphereScopeCurrentSameThread()&&s.identity.source==MotionCommandSource::NC_MEMORY&&
        s.identity.sourceBlockId==static_cast<MotionSourceBlockId>(pc)&&s.identity.epoch==s.epoch;
    if(valid){const auto& sub=capture.submissions[0U];const auto& seg=ledger.motionSegments[0U];
        valid=sub.producerAccepted&&sub.immediateRejectReason==MotionRejectReason::NONE&&
            sub.commandPathMode==MotionCommandPathMode::EXACT_STOP&&sub.translationGeneration==s.frame.generation&&
            seg.producerAccepted&&seg.immediateRejectReason==MotionRejectReason::NONE&&
            SameIdentity(sub.identity,s.identity)&&SameIdentity(seg.identity,s.identity);
    }
    if(!valid){
        RejectG76SphereSameThread("FORMAL_PARENT_RECORD",AlarmManager::NC_PARENT_RECORD);return;
    }
    if(!m_motion.BindG76SphereParent(s.session,s.identity,s.owner,dispatch,commit.sequence)){
        RejectG76SphereSameThread("FORMAL_PARENT_BINDING",AlarmManager::NC_PARENT_BIND);return;
    }
    s.commit=commit.sequence;s.bound=true;
    if(capturesF)CommitCncModalFeedSameThread(s.feed,dispatch,s.commit,pc,line);
    // P50 is not a retained legacy history segment. Reusing pre-P50 B2 or
    // return history would bridge across an unrepresented three-dimensional path.
    m_edm171Air->history.Clear();ClearPathCoreReplayHistorySameThread();InvalidatePathCoreReturnCursorSameThread();
    const bool circularPath=s.sourceG==2||s.sourceG==3;
    const bool authoredB=s.pathSource.has('B');
    if(!circularPath||authoredB){
        m_g76Modal.lease=s.owner;m_g76Modal.run=s.run;m_g76Modal.cache=s.cache;m_g76Modal.commit=s.commit;
        // Circles run B2 locally. Only an authored B may change the modal B
        // seen by the following G01. An omitted B preserves its provenance.
        m_g76Modal.mode=circularPath?static_cast<unsigned>(s.pathSource.val('B')):s.prepared.requestedB;
        m_g76Modal.valid=true;
    }
    if(circularPath)PrintParent(s.sourceG,s.sourceP,
        "event=ARC_B_MODE session=%llu blockB=%u effectiveB=%u modalB=%u modalValid=%u modalCommit=%llu\n",
        static_cast<unsigned long long>(s.session),authoredB?1U:0U,s.prepared.requestedB,m_g76Modal.mode,
        m_g76Modal.valid?1U:0U,static_cast<unsigned long long>(m_g76Modal.commit));
    PrintParent(s.sourceG,s.sourceP,"event=BOUND session=%llu dispatch=%llu commit=%llu children=1 discharge=0\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.dispatch),static_cast<unsigned long long>(s.commit));
}

void NCManager::PrintG76OrbitSweepsSameThread()
{
    auto& s=*m_g76Sphere;
    if(!s.request.orbitInspectionRounds)return;
    NCG76OrbitCompletion::SweepDiagnostic sweep{};
    for(unsigned i=0U;i<MotionG76OrbitSweepJournal::Capacity;++i){
        if(!m_motion.ReadG76OrbitSweep(s.session,s.identity,s.owner,s.orbitReportedSweep,sweep))break;
        const char axis=sweep.firstLoss.axis<8U?
            s.request.geometry.frame.translation.axisIdentity.address[sweep.firstLoss.axis]:'\0';
        NCG76OrbitSweepLog::Write(sweep,s.orbitReportedSweep,[&](const char* format,auto... args){
            PrintParent(s.sourceG,s.sourceP,format,args...);
        },axis);
        s.orbitReportedSweep=sweep.sequence;
    }
}

void NCManager::DrainMachiningExecutionFacts() noexcept
{
    m_motion.DrainNCExecutionFacts([this](const MotionNCExecutionFact& fact){
        const auto block=FindExecutionRecordBlock(fact.dispatch);
        if(!block)return;
        const auto at=NCExecutionRecordWire::AtMonoUs(fact.observedUs);
        if(fact.incomplete)m_executionRecords.MarkBlockIncomplete(block,at);
        if(m_recordFactsLastDispatch!=fact.dispatch||m_recordFactsLastSession!=fact.session){
            m_recordFactsLastDispatch=fact.dispatch;
            m_recordFactsLastSession=fact.session;
            m_recordFactsTerminalDispatch=0;
            m_recordFactsE=fact.firstE;
            if(fact.firstE>0)
                m_executionRecords.ChangeE(block,fact.firstE,NCExecutionRecordWire::AtMonoUs(fact.startedUs));
        }
        if(m_recordFactsE!=fact.currentE&&fact.currentE>0){
            m_recordFactsE=fact.currentE;
            m_executionRecords.ChangeE(block,fact.currentE,NCExecutionRecordWire::AtMonoUs(fact.eSinceUs));
        }
        m_executionRecords.SetFlushCounts(block,fact.periodic,fact.forced,at);
        if(fact.terminal)m_recordFactsTerminalDispatch=fact.dispatch;
    });
}

void NCManager::ServiceG76SphereSameThread()
{
    auto& s=*m_g76Sphere;if(!s.active)return;
    TraceG76SphereStartupSameThread(G76SphereStartupServiceEnter,"SERVICE_ENTER");
    s.process=NCG76SphereProcess::Envelope{};
    s.gapShadow=NCG76SphereGapProcess::Feedback{};
    m_g76PowerInhibited=true;ForceEDMPLCOutputsOffSameThread("P50_ACTIVE");
    if(m_state!=NCState::RUN&&m_state!=NCState::HOLD){CancelG76SphereSameThread("STATE");return;}
    MotionG76SphereFeedback observed{};
    TraceG76SphereStartupSameThread(G76SphereStartupFeedbackReadBegin,"FEEDBACK_READ_BEGIN");
    const bool matching=m_motion.ReadG76SphereFeedback(observed)&&observed.session==s.session&&
        SameIdentity(observed.identity,s.identity)&&observed.owner.Matches(s.owner);
    TraceG76SphereStartupSameThread(G76SphereStartupFeedbackReadEnd,"FEEDBACK_READ_END");
    // The producer publishes a completed sweep before its terminal motion
    // feedback. Read the journal after the feedback snapshot to include it.
    PrintG76OrbitSweepsSameThread();
    m_motion.DrainG76HoldMotionTrace([&](const MotionG76HoldMotionTrace::Record& record){
        if(record.session==s.session&&SameIdentity(record.identity,s.identity)&&record.owner.Matches(s.owner))
            PrintHoldMotionTrace(record,s.sourceG,s.sourceP);
    });
    if(matching&&s.request.physicalZManual){
        MotionG76B2ArcTracking::Summary arc{};
        if(m_motion.ReadG76B2ArcTracking(s.session,s.identity,s.owner,s.b2ArcPublication,arc)){
            const char* scope=arc.flush?"FLUSH":"HOLD";
            const char* sequence=arc.flush?"leg":"hold";
            const char* direction=arc.flush?(arc.returning?"RETURN":"RETREAT"):(arc.returning?"START":"HOLD");
            PrintParent(s.sourceG,s.sourceP,"event=B2_%s_ARC_TRACK session=%llu %s=%llu direction=%s samples=%llu normalMaxMm=%.9g radialAtPeakMm=%.9g planeAtPeakMm=%.9g actualTick=%llu commandTick=%llu followMaxMm=%.9g followTick=%llu source=PDO\n",
                scope,static_cast<unsigned long long>(arc.session),sequence,static_cast<unsigned long long>(arc.sequence),direction,
                static_cast<unsigned long long>(arc.samples),std::sqrt(arc.normalSquared),arc.radialMm,arc.planeMm,
                static_cast<unsigned long long>(arc.normalTick),static_cast<unsigned long long>(arc.commandTick),std::sqrt(arc.followingSquared),
                static_cast<unsigned long long>(arc.followingTick));
            PrintParent(s.sourceG,s.sourceP,"event=B2_%s_ARC_POINT session=%llu %s=%llu direction=%s actualTick=%llu parentOrdinal=%u radiusMm=%.9g centerXYZ=(%.9g,%.9g,%.9g) cmdXYZ=(%.9g,%.9g,%.9g) actXYZ=(%.9g,%.9g,%.9g)\n",
                scope,static_cast<unsigned long long>(arc.session),sequence,static_cast<unsigned long long>(arc.sequence),direction,
                static_cast<unsigned long long>(arc.normalTick),arc.parentOrdinal,arc.radiusMm,arc.center[0],arc.center[1],arc.center[2],
                arc.command[0],arc.command[1],arc.command[2],arc.actual[0],arc.actual[1],arc.actual[2]);
        }
    }
    const unsigned taperModeB=s.request.retreatMode;
    if(matching&&s.request.physicalZManual&&(taperModeB==3U||taperModeB==4U)&&observed.holdSequence){
        for(unsigned slot=0U;slot<MotionG76B3LineTracking::Count;++slot){
            MotionG76B3LineTracking::Summary line{};
            if(!m_motion.ReadG76B3HoldLine(slot,s.session,s.identity,s.owner,s.b3LinePublications[slot],line))continue;
            using Leg=MotionG76B3LineTracking::Leg;
            const char* direction=line.leg==Leg::StartAxis||line.leg==Leg::StartCone?"START":"HOLD";
            const bool cone=line.leg==Leg::StartCone||line.leg==Leg::HoldCone;
            PrintParent(s.sourceG,s.sourceP,"event=B%u_HOLD_LINE_TRACK session=%llu hold=%llu direction=%s leg=%s endAxis=%s samples=%llu settlingSamples=%llu actPastEndMm=%.9g cmdPastEndMm=%.9g actPast3DMm=%.9g lineErrorMaxMm=%.9g followMaxMm=%.9g source=PDO\n",
                taperModeB,static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(line.hold),direction,cone?"CONE":"AXIS",cone?"XY":"Z",
                static_cast<unsigned long long>(line.samples),static_cast<unsigned long long>(line.settleSamples),
                line.endAxisPeak,line.cmdEndAxisPeak,line.end3DPeak,std::sqrt(line.lineErrorSquared),std::sqrt(line.followingSquared));
            PrintParent(s.sourceG,s.sourceP,"event=B%u_HOLD_LINE_POINT session=%llu hold=%llu direction=%s leg=%s actualTick=%llu commandTick=%llu endXYZ=(%.9g,%.9g,%.9g) cmdXYZ=(%.9g,%.9g,%.9g) actXYZ=(%.9g,%.9g,%.9g)\n",
                taperModeB,static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(line.hold),direction,cone?"CONE":"AXIS",
                static_cast<unsigned long long>(line.actualTick),static_cast<unsigned long long>(line.actualTick-1U),
                line.end[0],line.end[1],line.end[2],line.command[0],line.command[1],line.command[2],line.actual[0],line.actual[1],line.actual[2]);
        }
    }
    if(matching){
        const bool shortTimeout=MotionG76SphereShortRetreat::StoppedQualified(observed,s.request);
        if(shortTimeout||((s.feedback.shortRetreatBoundaryWaiting!=observed.shortRetreatBoundaryWaiting)&&
           s.shortRetreatDiagnosticEvents<64U)){
            if(!shortTimeout)++s.shortRetreatDiagnosticEvents;
            PrintShortRetreatBoundary(shortTimeout?"TIMEOUT":observed.shortRetreatBoundaryWaiting?"WAIT":"CLEAR",
                observed,s.feedback,s.sourceG,s.sourceP);
        }
        if(shortTimeout){
            s.feedback=observed;
            RejectG76SphereSameThread("SHORT_RETREAT_BOUNDARY_TIMEOUT",AlarmManager::EDM_SHORT_RETREAT_BOUNDARY_TIMEOUT,s.line,-1,&observed);return;
        }
    }
    if(matching&&observed.terminal&&FailedSphereFeedback(observed)&&
       EDMRuntimeAlarm::IsRuntimeDetail(observed.runtimeAlarmCode)){
        s.feedback=observed;
        PrintSphereRuntimeFailure(observed,s.request,s.line,s.sourceG,s.sourceP);
        RejectG76SphereSameThread("RUNTIME_FAULT",observed.runtimeAlarmCode,s.line,observed.runtimeAlarmAxis,&observed);return;
    }
    if(matching&&observed.started&&!UpdateG76SphereCompletionViewSameThread(observed)){
        RejectG76SphereSameThread("LIVE_ORBIT_RECEIPT",AlarmManager::NC_ORBIT_RECEIPT);return;
    }
    // Preserve the original RT failure before a resulting alarm/epoch change
    // invalidates the NC scope. All original scope checks still run below.
    if(matching&&FailedSphereFeedback(observed))PrintSphereRuntimeFailure(observed,s.request,s.line,s.sourceG,s.sourceP);
    if(matching&&MotionG76SphereMachiningTime::TimeLimitStoppedQualified(observed,s.completionViewRequest)){
        s.feedback=observed;
        RecordDHTerminal(s,NCG76DHBatchDiagnostic::Result::TimeLimit);
        PrintParent(s.sourceG,s.sourceP,"event=TIME_LIMIT session=%llu tick=%llu totalElapsedUs=%llu totalLimitUs=%llu endpointCommitted=0 alarm=4040 discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(observed.cycle.tick),
            static_cast<unsigned long long>(observed.cycle.totalElapsedUs),static_cast<unsigned long long>(observed.cycle.totalLimitUs));
        RejectG76SphereSameThread("MACHINING_TIME_LIMIT",AlarmManager::EDM_MACHINING_TIME_LIMIT,s.line,-1,&observed);return;
    }
    TraceG76SphereStartupSameThread(G76SphereStartupScopeCheckBegin,"SCOPE_CHECK_BEGIN");
    int scopeAlarm=AlarmManager::NC_LIVE_SCOPE,scopeAxis=-1;
    const bool scopeCurrent=IsG76SphereScopeCurrentSameThread(&scopeAlarm,&scopeAxis);
    TraceG76SphereStartupSameThread(G76SphereStartupScopeCheckEnd,"SCOPE_CHECK_END");
    if(!scopeCurrent){
        RejectG76SphereSameThread("LIVE_SOURCE_FRAME_OR_TRANSPORT",scopeAlarm,s.line,scopeAxis);return;
    }
    TraceG76SphereStartupSameThread(G76SphereStartupRecipeCheckBegin,"RECIPE_CHECK_BEGIN");
    const bool liveRecipeScope=s.submitted&&s.bound&&s.liveRecipeBinding.ready;
    const bool recipeCurrent=liveRecipeScope?IsG76SphereLiveRecipeCurrentSameThread():
        NCG76SphereGapBinding::IsCurrent(s.gapBinding,m_recipe,m_edmProcessProfile,
            m_edmProcessTuningGeneration,m_edmProcessReady&&!m_recipeRecoveryDisplayOnly);
    const bool recipeChanged=s.gapBinding.ready&&!s.gapShadowRevoked&&!recipeCurrent;
    TraceG76SphereStartupSameThread(G76SphereStartupRecipeCheckEnd,"RECIPE_CHECK_END");
    if(recipeChanged){
        s.gapShadowRevoked=true;s.gapBinding.ready=false;
        (void)m_motion.RevokeG76SphereProcessShadow(s.session,s.identity,s.owner);
        PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu reason=UNAUTHENTICATED_RECIPE_OR_TUNING_CHANGE rearm=NEXT_PARENT motionApplied=0 discharge=0\n",
            s.request.physicalZManual?"PHYSICAL_GAP_WITHDRAWN":"SIM_GAP_WITHDRAWN",static_cast<unsigned long long>(s.session));
    }
    // Every accepted recipe/tuning edit shares one monotonically scoped page.
    // Work-time, curve and flush settings cannot overtake each other through
    // independent channels. Publication may retry without withdrawing control.
    if(liveRecipeScope&&!s.gapShadowRevoked&&recipeCurrent&&s.liveRecipeSequence>s.liveRecipePublishedSequence&&
       m_motion.UpdateG76SphereLiveRecipe(s.session,s.identity,s.owner,s.liveRecipeSequence,
           s.gapBinding.config.recipeGeneration,s.gapBinding.config.tuningGeneration,s.liveRecipeConfig,
           s.request.orbitInspectionRounds?static_cast<std::uint32_t>(s.liveOrbitBinding.value):0U,
           s.request.orbitInspectionRounds?s.liveOrbitBinding.retryLimit:0U)){
        s.liveRecipePublishedSequence=s.liveRecipeSequence;
        PrintParent(s.sourceG,s.sourceP,"event=LIVE_RECIPE_PUBLISHED session=%llu sequence=%llu COND=%u E=%u recipeGeneration=%llu tuningGeneration=%llu discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.liveRecipePublishedSequence),
            s.liveRecipeSnapshot.summary.tableId,s.liveRecipeSnapshot.summary.eCode,
            static_cast<unsigned long long>(s.liveRecipeConfig.recipeGeneration),
            static_cast<unsigned long long>(s.liveRecipeConfig.tuningGeneration));
    }
    if(!matching){
        TraceG76SphereStartupSameThread(G76SphereStartupServiceDone,"SERVICE_DONE");return;
    }
    if(liveRecipeScope&&!s.gapShadowRevoked&&
       (s.liveRecipeObservedSequence!=observed.liveRecipeSequence||s.liveFlushObservedSequence!=observed.liveFlushRecipeSequence)){
        s.liveRecipeObservedSequence=observed.liveRecipeSequence;s.liveFlushObservedSequence=observed.liveFlushRecipeSequence;
        PrintParent(s.sourceG,s.sourceP,"event=LIVE_RECIPE_OBSERVED session=%llu requested=%llu applied=%llu flush=%llu orbit=%llu workTimeUs=%llu referenceV=%.6f overridePercent=%.6f evidence=RT_FEEDBACK discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.liveRecipeSequence),
            static_cast<unsigned long long>(observed.liveRecipeSequence),static_cast<unsigned long long>(observed.liveFlushRecipeSequence),
            static_cast<unsigned long long>(observed.liveOrbitRecipeSequence),static_cast<unsigned long long>(observed.processShadow.workTimeUs),
            s.liveRecipeConfig.referenceV,s.liveRecipeConfig.machiningOverridePercent);
    }
    if(liveRecipeScope&&!s.gapShadowRevoked&&
       (s.liveTuningCurveObserved!=observed.liveCurveTuningGeneration||
        s.liveTuningFlushObserved!=observed.liveFlushTuningGeneration)){
        s.liveTuningCurveObserved=observed.liveCurveTuningGeneration;
        s.liveTuningFlushObserved=observed.liveFlushTuningGeneration;
        PrintParent(s.sourceG,s.sourceP,"event=PROCESS_LIVE_OBSERVED session=%llu accepted=%llu curveGeneration=%llu flushGeneration=%llu evidence=RT_FEEDBACK discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.liveTuningAcceptedGeneration),
            static_cast<unsigned long long>(observed.liveCurveTuningGeneration),
            static_cast<unsigned long long>(observed.liveFlushTuningGeneration));
    }
    if(liveRecipeScope&&!s.gapShadowRevoked&&s.e5LivePublishedSequence&&observed.processShadow.enabled&&
       observed.processShadow.session==s.session&&observed.processShadow.workTimeUs==s.e5LiveWorkTimeUs&&
       s.e5LiveObservedWorkTimeUs!=observed.processShadow.workTimeUs){
        s.e5LiveObservedWorkTimeUs=observed.processShadow.workTimeUs;
        PrintParent(s.sourceG,s.sourceP,"event=E5_LIVE_TIME_OBSERVED session=%llu workTimeUs=%llu intervalUs=%llu pendingFlush=%u evidence=RT_FEEDBACK_VALUE discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(observed.processShadow.workTimeUs),
            static_cast<unsigned long long>(observed.processShadow.intervalWorkUs),observed.processShadow.pending?1U:0U);
    }
    const auto& previousCycle=s.feedback.cycle;
    const auto& nextCycle=observed.cycle;
    if(observed.started&&nextCycle.session==s.session&&nextCycle.flushHistoryWaitSeen&&!previousCycle.flushHistoryWaitSeen)
        PrintParent(s.sourceG,s.sourceP,"event=FLUSH_HISTORY_WAIT session=%llu observedTick=%llu routeB=2 reason=NO_PROVEN_RETREAT_STATION policy=DEFER_REQUEST source=PHYSICAL_AD discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(nextCycle.tick));
    const bool holdRouteChanged=nextCycle.holdActive&&
        (!previousCycle.holdActive||previousCycle.holdSequence!=nextCycle.holdSequence||
         previousCycle.phase!=nextCycle.phase||previousCycle.holdRecoveryPhase!=nextCycle.holdRecoveryPhase||
         previousCycle.holdRoute!=nextCycle.holdRoute||previousCycle.holdRecoveryPaused!=nextCycle.holdRecoveryPaused);
    const bool flushLegChanged=s.feedback.cycle.flushLegSequence!=observed.cycle.flushLegSequence;
    const bool approachChanged=s.feedback.cycle.flushApproachActive!=observed.cycle.flushApproachActive;
    const bool initialSlowChanged=s.feedback.cycle.flushInitialSlowActive!=observed.cycle.flushInitialSlowActive;
    const bool feedSelectionChanged=s.feedback.processShadow.selectedFeedRole!=observed.processShadow.selectedFeedRole;
    const bool probeChanged=s.feedback.processShadow.probePhase!=observed.processShadow.probePhase||
        s.feedback.processShadow.valid!=observed.processShadow.valid;
    s.feedback=observed;
    if(observed.started&&observed.cycle.session==s.session&&observed.cycle.retreatMode!=s.request.retreatMode){
        RejectG76SphereSameThread("RETREAT_MODE_FEEDBACK",AlarmManager::NC_RETREAT_MODE);return;
    }
    if(observed.started&&observed.cycle.session==s.session){
        if(observed.cycle.finishRequiredCount!=s.finishRequiredCount){
            RejectG76SphereSameThread("FINISH_REQUIRED_COUNT",AlarmManager::NC_FINISH_REQUIRED);return;
        }
        if(observed.cycle.finishVerifiedCount>s.finishRequiredCount){
            RejectG76SphereSameThread("FINISH_VERIFIED_COUNT",AlarmManager::NC_FINISH_EXCESS);return;
        }
        if(observed.cycle.finishForcedCompletedCount>observed.cycle.finishAttemptCount){
            RejectG76SphereSameThread("FINISH_FLUSH_COUNT",AlarmManager::NC_FINISH_FLUSH_COUNT);return;
        }
    }
    if(FailedSphereFeedback(observed)){
        RejectG76SphereSameThread("RUNTIME_FAULT",AlarmManager::RT_TERMINATED);return;
    }
    if(observed.started&&observed.cycle.session==s.session){
        const auto& f=observed.cycle;
        if(f.orbitRequiredPasses!=s.request.orbitInspectionRounds||f.orbitTargetPercentScaled!=s.completionViewRequest.orbitThresholdScaled||
           f.orbitQualifiedPasses>f.orbitRequiredPasses||f.orbitAttemptCount<f.orbitQualifiedPasses||
           f.orbitPercentScaled>NCOrbitCompletionPolicy::MaximumPercentScaled||f.orbitCompletionState>7U||
           f.orbitRetryLimit!=s.completionViewRequest.orbitRetryLimit||
           (f.orbitCompletionState==7U&&!MotionG76SphereMachiningTime::RetryExhaustionQualified(f,s.completionViewRequest))||
           (f.orbitCompletionState==6U&&!MotionG76SphereMachiningTime::TimeLimitReachedQualified(f,s.completionViewRequest))||
           f.orbitCompletionActive!=(f.orbitCompletionState==2U||f.orbitCompletionState==3U)||
           (observed.completed&&!OrbitTerminalQualified(f,s.completionViewRequest))){
            RejectG76SphereSameThread("ORBIT_COMPLETION_FEEDBACK_SCOPE",AlarmManager::NC_ORBIT_FEEDBACK);return;
        }
        if(s.request.orbitInspectionRounds&&(!s.orbitLogInitialized||s.orbitLoggedState!=f.orbitCompletionState||
           s.orbitLoggedAttempt!=f.orbitAttemptCount||s.orbitLoggedQualified!=f.orbitQualifiedPasses||
           s.orbitLoggedPercent/1000000U!=f.orbitPercentScaled/1000000U)){
            s.orbitLogInitialized=true;s.orbitLoggedState=f.orbitCompletionState;s.orbitLoggedAttempt=f.orbitAttemptCount;
            s.orbitLoggedQualified=f.orbitQualifiedPasses;s.orbitLoggedPercent=f.orbitPercentScaled;
            if(s.orbitDiagnosticEvents++<256U)PrintParent(s.sourceG,s.sourceP,"event=ORBIT_COMPLETION_STATE build=EDM355 session=%llu tick=%llu state=%u active=%u available=%u percent=%.6f targetPercent=%.6f qualifiedPasses=%u requiredPasses=%u attempts=%llu source=%s discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.tick),
                static_cast<unsigned>(f.orbitCompletionState),f.orbitCompletionActive?1U:0U,f.orbitPercentAvailable?1U:0U,
                f.orbitPercentScaled/1000000.0,f.orbitTargetPercentScaled/1000000.0,f.orbitQualifiedPasses,f.orbitRequiredPasses,
                static_cast<unsigned long long>(f.orbitAttemptCount),s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
        }
    }

    if(observed.started&&observed.cycle.session==s.session&&NCMachiningTime::Enabled(s.machiningTime)){
        const auto& f=observed.cycle;const auto second=f.totalElapsedUs/1000000ULL;
        if(!s.timeLogInitialized||s.timeLoggedPhase!=f.timePhase||s.timeLoggedTotalState!=f.totalTimerState||
           s.timeLoggedAdditionalState!=f.additionalTimerState||s.timeLoggedSecond!=second){
            s.timeLogInitialized=true;s.timeLoggedPhase=f.timePhase;s.timeLoggedTotalState=f.totalTimerState;
            s.timeLoggedAdditionalState=f.additionalTimerState;s.timeLoggedSecond=second;
            if(s.timeDiagnosticEvents++<192U)PrintParent(s.sourceG,s.sourceP,"event=TIME_STATE session=%llu tick=%llu phase=%u totalState=%u totalElapsedUs=%llu totalRemainingUs=%llu additionalState=%u additionalElapsedUs=%llu additionalRemainingUs=%llu totalPause=%u additionalPause=%u discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.tick),static_cast<unsigned>(f.timePhase),static_cast<unsigned>(f.totalTimerState),
                static_cast<unsigned long long>(f.totalElapsedUs),static_cast<unsigned long long>(f.totalLimitUs-f.totalElapsedUs),
                static_cast<unsigned>(f.additionalTimerState),static_cast<unsigned long long>(f.additionalElapsedUs),static_cast<unsigned long long>(f.additionalUs-f.additionalElapsedUs),
                static_cast<unsigned>(f.totalPauseReason),static_cast<unsigned>(f.additionalPauseReason));
        }
    }
    if(s.finishRequiredCount&&observed.started&&observed.cycle.session==s.session){
        const auto& f=observed.cycle;
        if(!s.finishLogInitialized||s.finishLoggedPhase!=f.finishPhase||s.finishLoggedVerified!=f.finishVerifiedCount||
           s.finishLoggedAttempt!=f.finishAttemptCount||s.finishLoggedCompleted!=f.finishForcedCompletedCount||
           s.finishLoggedRework!=f.finishReworkCount){
            s.finishLogInitialized=true;s.finishLoggedPhase=f.finishPhase;s.finishLoggedVerified=f.finishVerifiedCount;
            s.finishLoggedAttempt=f.finishAttemptCount;s.finishLoggedCompleted=f.finishForcedCompletedCount;
            s.finishLoggedRework=f.finishReworkCount;
            PrintParent(s.sourceG,s.sourceP,"event=FINISH_VERIFY session=%llu tick=%llu required=%u verified=%u phase=%u active=%u attempts=%llu forcedCompleted=%llu reworks=%llu origin=%u E5=SUSPENDED_DURING_FINISH discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.tick),s.finishRequiredCount,
                f.finishVerifiedCount,static_cast<unsigned>(f.finishPhase),f.finishActive?1U:0U,
                static_cast<unsigned long long>(f.finishAttemptCount),static_cast<unsigned long long>(f.finishForcedCompletedCount),
                static_cast<unsigned long long>(f.finishReworkCount),static_cast<unsigned>(f.flushOrigin));
        }
    }
    if(s.sourceG!=76&&observed.started&&observed.cycle.session==s.session&&!s.processSeedLogged){
        s.processSeedLogged=true;
        PrintParent(s.sourceG,s.sourceP,"event=CHAIN_SEED session=%llu initialIntervalWorkUs=%llu completedFlushOffset=%llu previousParentReady=%u previousSession=%llu previousPC=%d historyCapacity=1 E5=NOMINAL_FORWARD_ONLY ordinal=SUCCESS_ONLY discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(observed.initialIntervalWorkUs),
            static_cast<unsigned long long>(observed.completedFlushOffset),
            observed.cycle.previousParentHistoryReady?1U:0U,
            static_cast<unsigned long long>(observed.previousParentSession),observed.previousParentPC);
        if(s.request.physicalZManual)PrintParent(s.sourceG,s.sourceP,"event=INPUT_POLICY session=%llu source=PHYSICAL_AD feeds=NORMAL_PARAMETER_E_ROW generatorControl=EXTERNAL hardwarePowerOff=UNCONFIRMED softwareDischarge=0\n",
            static_cast<unsigned long long>(s.session));
        else PrintParent(s.sourceG,s.sourceP,"event=SIM_TEST_POLICY session=%llu mode=%s probe=%s targetMaxMm=%.6f source=SOFTWARE_SIMULATION motionAuthority=UNCHANGED discharge=0\n",
            static_cast<unsigned long long>(s.session),
            NCG76SphereGapProcess::SimulationModeName(observed.processShadow.simulationMode),
            NCG76SphereGapProcess::ProbePhaseName(observed.processShadow.probePhase),
            NCG76SphereGapProcess::PreviousParentProbeRetreatMm);
    }
    if(observed.started&&observed.cycle.session==s.session)
        (void)NCG76SphereProcess::Observe(s.path,observed.cycle,s.process,observed.returnGapMachiningActive);
    const auto& cycle=observed.cycle;
    const auto& probe=observed.processShadow;
    const auto routeMode=NCG76SphereCycle::EffectiveFlushRouteMode(s.request);
    const bool ballCenterFlush=s.sourceG==76&&NCG76Mode::IsBallScanLiteral(s.sourceP)&&s.request.retreatMode>=3U;
    const double requestedStroke=static_cast<double>(cycle.flushRequestedHeightMm);
    const bool historyLimited=s.sourceG!=76&&routeMode==2U&&cycle.flushCheckpointSaved&&
        cycle.flushSelectedHeightMm>0.0&&
        requestedStroke-cycle.flushSelectedHeightMm>(std::max)(1.0e-8,requestedStroke*1.0e-6);
    const char* strokePolicy=cycle.flushCenterRoute?(s.request.retreatMode==4U?"E6_ALONG_VERIFIED_PATH":"E6_FROM_VERIFIED_CENTER"):
        ballCenterFlush?(s.request.retreatMode==3U?"E6_ALONG_VISITED_AXIS":"E6_ALONG_VISITED_PATH"):
        historyLimited?"RETAINED_HISTORY_INSUFFICIENT":
        s.request.physicalZManual&&s.request.retreatMode==2U?"CLAMP_TO_VISITED_PATH":
        observed.returnGapMachiningActive?"BOUNDED_EXISTING_RETURN_STROKE":s.request.physicalZManual?"LIMIT_AT_STOPPED_ANCHOR":
        routeMode==2U&&NCG76OrbitContour::IsZeroDepthExpansion(s.request.geometry)?"VISITED_PLANAR_PATH":"RECIPE_SELECTION";
    if(s.sourceG!=76&&observed.started&&cycle.session==s.session&&
       probe.enabled&&probe.session==s.session&&probe.tick==cycle.tick&&
       probe.simulationMode==NCG76SphereGapProcess::SimulationMode::PreviousParentProbe&&
       probeChanged){
        PrintParent(s.sourceG,s.sourceP,"event=SIM_PROBE session=%llu phase=%s tick=%llu ready=%u entered=%llu returned=%llu previousProgressMm=%.9f previousLengthMm=%.9f commandX=%.9f commandY=%.9f commandZ=%.9f actualX=%.9f actualY=%.9f actualZ=%.9f source=SOFTWARE_SIMULATION discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76SphereGapProcess::ProbePhaseName(probe.probePhase),
            static_cast<unsigned long long>(cycle.tick),cycle.previousParentHistoryReady?1U:0U,
            static_cast<unsigned long long>(cycle.historyBoundarySequence),
            static_cast<unsigned long long>(cycle.historyReturnSequence),
            cycle.previousParentProgressMm,cycle.previousParentLengthMm,
            observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
            observed.actualMCS[0],observed.actualMCS[1],observed.actualMCS[2]);
    }
    if(observed.started&&cycle.session==s.session){
        const auto printEvent=[&](const char* event,std::uint64_t sequence){
            if(s.flushDiagnosticEvents++<192U)
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu request=%llu tick=%llu phase=%s completed=%llu checkpoint=%u B=%u routeB=%u leg=%llu selectionRequest=%llu selectionCurrent=%u ordinal=%llu requestedHeightMm=%.7g heightMm=%.12f previousParents=%u deep=%u auxWork=%u historyWork=%u strokePolicy=%s source=%s discharge=0\n",
                    event,static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(sequence),
                    static_cast<unsigned long long>(cycle.tick),PhaseName(cycle.phase,&cycle),
                    static_cast<unsigned long long>(cycle.flushCount),cycle.flushCheckpointSaved?1U:0U,s.request.retreatMode,
                    routeMode,
                    static_cast<unsigned long long>(cycle.flushLegSequence),
                    static_cast<unsigned long long>(cycle.flushRequestSequence),sequence==cycle.flushRequestSequence?1U:0U,
                    static_cast<unsigned long long>(cycle.flushOrdinal),static_cast<double>(cycle.flushRequestedHeightMm),
                    cycle.flushSelectedHeightMm,static_cast<unsigned>(cycle.flushPreviousParentsUsed),cycle.flushDeepActive?1U:0U,
                    observed.returnGapMachiningActive?1U:0U,cycle.gapHistoryActive?1U:0U,
                    strokePolicy,
                    s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
        };
        if(cycle.flushRequestSequence>s.flushAcceptedLogged){
            s.flushAcceptedLogged=cycle.flushRequestSequence;printEvent("FLUSH_START",cycle.flushRequestSequence);
        }
        if(cycle.flushCompletedSequence>s.flushCompletedLogged){
            s.flushCompletedLogged=cycle.flushCompletedSequence;printEvent("FLUSH_COMPLETE",cycle.flushCompletedSequence);
        }
        if(cycle.flushAbandonedSequence>s.flushAbandonedLogged){
            s.flushAbandonedLogged=cycle.flushAbandonedSequence;printEvent("FLUSH_ABORT_HOLD",cycle.flushAbandonedSequence);
        }
    }
    // Sticky RT counts survive a slow NC reader. Values below are the current
    // coherent observation, deliberately not presented as the trigger sample.
    if(observed.started&&cycle.session==s.session&&
       (observed.returnGapCaptureCount>s.returnGapCaptureLogged||
        observed.returnGapHandoffCount>s.returnGapHandoffLogged)){
        const bool captured=observed.returnGapCaptureCount>s.returnGapCaptureLogged;
        const bool rejoined=observed.returnGapHandoffCount>s.returnGapHandoffLogged;
        const bool voltageValid=probe.enabled&&probe.valid&&probe.session==s.session&&probe.tick==cycle.tick;
        s.returnGapCaptureLogged=observed.returnGapCaptureCount;
        s.returnGapHandoffLogged=observed.returnGapHandoffCount;
        if(s.returnGapDiagnosticEvents++<192U)
            PrintParent(s.sourceG,s.sourceP,"event=RETURN_GAP_OBSERVED session=%llu observedTick=%llu captures=%u handoffs=%u newCapture=%u newHandoff=%u active=%u pendingSend=%u flush=%u phase=%s commandX=%.5f commandY=%.5f commandZ=%.5f commandC=%.5f commandU=%.5f commandV=%.5f voltageValid=%u observedVoltageV=%.6f observedReferenceV=%.6f sample=OBSERVATION_NOT_TRIGGER source=%s discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(cycle.tick),
                observed.returnGapCaptureCount,observed.returnGapHandoffCount,captured?1U:0U,rejoined?1U:0U,
                observed.returnGapControlActive?1U:0U,observed.returnGapHandoffPending?1U:0U,
                cycle.flushActive?1U:0U,PhaseName(cycle.phase,&cycle),observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
                observed.commandMCS[3],observed.commandMCS[4],observed.commandMCS[5],voltageValid?1U:0U,
                probe.voltageV,probe.referenceV,s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    }
    const bool phaseChanged=!s.diagnosticInitialized||s.lastPhase!=observed.cycle.phase||s.lastLayer!=observed.cycle.layerIndex||flushLegChanged||approachChanged||initialSlowChanged;
    if(s.gapBinding.ready&&!s.gapShadowRevoked&&observed.started){
        const auto& shadow=observed.processShadow;
        const bool coherent=shadow.enabled&&shadow.session==s.session&&shadow.tick==observed.cycle.tick&&
            shadow.recipeGeneration==s.gapBinding.config.recipeGeneration&&
            shadow.tuningGeneration==s.gapBinding.config.tuningGeneration;
        const bool valid=coherent&&shadow.valid;
        const bool gapApplied=valid&&s.gapBinding.config.signedMotionEnabled&&
            cycle.session==s.session&&cycle.gapMotionEnabled&&cycle.gapApplied;
        if(valid)s.gapShadow=shadow;
        // E5 diagnostics are formatted only here on the NC thread. Event
        // counters survive a slower reader without adding a servo-tick queue.
        if(coherent){
            const auto& e5=s.gapBinding.config.e5WorkTimer;const auto& timer=shadow.e5Timer;
            if(!s.e5ConfigLogged){
                s.e5ConfigLogged=true;
                const double shortFloor=s.gapBinding.config.curve.shortMachiningEnabled?
                    (std::max)(s.gapBinding.config.curve.shortIdleV,s.gapBinding.config.curve.shortMachiningV):
                    s.gapBinding.config.curve.shortIdleV;
                PrintParent(s.sourceG,s.sourceP,"event=E5_TIMER_CONFIG session=%llu mode=%u lowV=%.3f highV=%.3f filterMs=%u confirmMs=%u abnormalPauseMs=%u shortFloorV=%.3f E9referenceV=%.3f E5us=%llu credit=%s abnormalPauseActive=0 hold=RESET_ROUND estimator=GAP_VOLTAGE_ONLY discharge=0\n",
                    static_cast<unsigned long long>(s.session),e5.mode,e5.gapLowVoltageV,e5.gapHighVoltageV,
                    e5.gapFilterTimeMs,e5.startConfirmTimeMs,e5.abnormalGapPauseTimeMs,shortFloor,
                    s.gapBinding.config.referenceV,static_cast<unsigned long long>(shadow.workTimeUs),
                    e5.mode==1U?"ELAPSED_AFTER_FIRST_DISCHARGE":"EXISTING_FORWARD_CONDITIONS");
            }
            const auto event=[&](const char* name,std::uint64_t count,std::uint64_t& logged){
                if(count<=logged)return;
                const auto delta=count-logged;logged=count;
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu tick=%llu mode=%u seq=%llu newEvents=%llu state=%s rawV=%.3f filteredV=%.3f intervalUs=%llu coreEligible=%u e5Eligible=%u gate=%u latched=%u shortBlocked=%u pending=%u source=%s discharge=0\n",
                    name,static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(shadow.tick),e5.mode,
                    static_cast<unsigned long long>(count),static_cast<unsigned long long>(delta),EDM386E5::StateName(timer.state),
                    shadow.voltageV,timer.filteredVoltageV,static_cast<unsigned long long>(shadow.intervalWorkUs),
                    shadow.eligible?1U:0U,shadow.e5Eligible?1U:0U,timer.allow?1U:0U,timer.latched?1U:0U,
                    shadow.e5ShortBlocked?1U:0U,shadow.pending?1U:0U,s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
            };
            if(e5.mode==0U){
                // Debug mode reports the NC reader's observed legacy work
                // eligibility edges, not a new RT eligibility prerequisite.
                const bool reset=shadow.completedFlushes!=s.e5LegacyCompleteLogged||
                    shadow.abortedFlushes!=s.e5LegacyAbortLogged;
                if(!s.e5LegacyInitialized||reset){
                    s.e5LegacyInitialized=true;s.e5LegacyStarted=s.e5LegacyEligible=false;
                    s.e5LegacyCompleteLogged=shadow.completedFlushes;s.e5LegacyAbortLogged=shadow.abortedFlushes;
                    if(s.e5WaitLogged!=(std::numeric_limits<std::uint64_t>::max)())
                        event("E5_WAIT_START",s.e5WaitLogged+1ULL,s.e5WaitLogged);
                }
                if(!s.e5LegacyStarted&&(shadow.eligible||shadow.intervalWorkUs!=0ULL)){
                    s.e5LegacyStarted=true;
                    if(s.e5StartLogged!=(std::numeric_limits<std::uint64_t>::max)())
                        event("E5_START",s.e5StartLogged+1ULL,s.e5StartLogged);
                }else if(s.e5LegacyStarted&&!shadow.pending&&s.e5LegacyEligible!=shadow.eligible){
                    auto& count=shadow.eligible?s.e5ResumeLogged:s.e5PauseLogged;
                    if(count!=(std::numeric_limits<std::uint64_t>::max)())
                        event(shadow.eligible?"E5_RESUME":"E5_PAUSE",count+1ULL,count);
                }
                s.e5LegacyEligible=shadow.eligible;
            }else{
                event("E5_WAIT_START",timer.waitEvents,s.e5WaitLogged);
                event("E5_START",timer.startEvents,s.e5StartLogged);
                event("E5_PAUSE",timer.pauseEvents,s.e5PauseLogged);
                event("E5_RESUME",timer.resumeEvents,s.e5ResumeLogged);
            }
            event("E5_TIME_DUE",shadow.e5DueEvents,s.e5DueLogged);
        }
        if(valid&&s.gapBinding.config.orbitFeedsEnabled&&feedSelectionChanged&&s.orbitFeedDiagnosticEvents++<96U)
            PrintParent(s.sourceG,s.sourceP,"event=FEED_SELECTION session=%llu tick=%llu nextGapRole=%s scale=%.9f overridePct=%.6f nextSignedTargetMmMin=%.6f phase=%s layer=%u history=%u flush=%u hold=%u discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(shadow.tick),
                NCG76SphereGapProcess::FeedRoleName(shadow.selectedFeedRole),shadow.selectedScaleMmPerVoltMin,
                shadow.selectedOverridePercent,shadow.signedGapSpeedMmMin,PhaseName(cycle.phase,&cycle),cycle.layerIndex,
                cycle.gapHistoryActive?1U:0U,cycle.flushActive?1U:0U,cycle.holdActive?1U:0U);
        const int direction=valid?(shadow.signedGapSpeedMmMin>0.0?1:shadow.signedGapSpeedMmMin<0.0?-1:0):0;
        if(coherent&&(!s.gapDiagnosticInitialized||phaseChanged||s.gapLastDirection!=direction||
            s.gapLastValid!=valid||s.gapLastSuspended!=shadow.suspended)){
            s.gapDiagnosticInitialized=true;s.gapLastDirection=direction;s.gapLastValid=valid;
            s.gapLastSuspended=shadow.suspended;
            if(s.gapDiagnosticEvents++<64U)
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu tick=%llu valid=%u phase=%s layer=%u voltageV=%.3f signedTargetMmMin=%.6f eligible=%u suspended=%u %sWorkUs=%llu pending=%u reason=%s source=%s motionApplied=%u actualSignedMmMin=%.6f discharge=0\n",
                    s.request.physicalZManual?"PHYSICAL_GAP":"SIM_GAP",static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(shadow.tick),valid?1U:0U,
                    PhaseName(cycle.phase,&cycle),observed.cycle.layerIndex,valid?shadow.voltageV:0.0,
                    valid?shadow.signedGapSpeedMmMin:0.0,valid&&shadow.eligible?1U:0U,shadow.suspended?1U:0U,
                    s.request.physicalZManual?"eligible":"simulated",static_cast<unsigned long long>(valid?shadow.simulatedWorkUs:0ULL),valid&&shadow.pending?1U:0U,
                    NCG76SphereGapProcess::ReasonName(shadow.reason),s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION",gapApplied?1U:0U,
                    gapApplied?cycle.signedSpeedMmS*60.0:0.0);
        }
        if(valid&&shadow.pending&&shadow.requestSequence>s.gapRequestLogged){
            s.gapRequestLogged=shadow.requestSequence;
            s.pendingFlushDiagnosticTick=0ULL;
            PrintParent(s.sourceG,s.sourceP,"event=FLUSH_REQUEST session=%llu request=%llu tick=%llu workUs=%llu phase=%s layer=%u candidateX=%.9f candidateY=%.9f candidateZ=%.9f time=%s candidateOnly=1 stoppedProof=0 motionApplied=0 discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(shadow.requestSequence),
                static_cast<unsigned long long>(shadow.requestTick),static_cast<unsigned long long>(shadow.simulatedWorkUs),
                PhaseName(shadow.nominalPhase),shadow.layerIndex,shadow.candidateMCS[0],shadow.candidateMCS[1],shadow.candidateMCS[2],
                s.request.physicalZManual?"PHYSICAL_GAP_ELIGIBLE":"SIMULATED_WORK");
        }
        // A long pending request needs a live snapshot even after the
        // detailed phase log reaches its per-parent limit.
        constexpr std::uint64_t pendingLogIntervalTicks=8000ULL;
        const auto pendingSince=s.pendingFlushDiagnosticTick?s.pendingFlushDiagnosticTick:shadow.requestTick;
        if(s.sourceG==76&&s.request.physicalZManual&&valid&&shadow.pending&&!cycle.holdActive&&
           !observed.terminal&&pendingSince&&shadow.tick>=pendingSince&&
           shadow.tick-pendingSince>=pendingLogIntervalTicks){
            s.pendingFlushDiagnosticTick=shadow.tick;
            const bool actualValid=observed.inputSequence==cycle.tick&&(observed.inputValidAxisMask&4U)!=0U;
            PrintParent(s.sourceG,s.sourceP,"event=FLUSH_PENDING_STATUS session=%llu request=%llu tick=%llu requestedAt=%llu B=%u phase=%s accepted=%llu completed=%llu active=%u returnAck=%u transportPaused=%u progressMm=%.9f lengthMm=%.9f commandZ=%.9f actualZ=%.9f actualValid=%u GAP=%.3f discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(shadow.requestSequence),
                static_cast<unsigned long long>(shadow.tick),static_cast<unsigned long long>(shadow.requestTick),
                cycle.retreatMode,PhaseName(cycle.phase,&cycle),
                static_cast<unsigned long long>(cycle.flushRequestSequence),
                static_cast<unsigned long long>(cycle.flushCompletedSequence),cycle.flushActive?1U:0U,
                observed.returnGapHandoffPending?1U:0U,observed.transportPaused?1U:0U,
                cycle.phaseProgressMm,cycle.phaseLengthMm,observed.commandMCS[2],
                actualValid?observed.actualMCS[2]:0.0,actualValid?1U:0U,shadow.voltageV);
        }
    }
    // RT can consume a START on the same callback that a held position
    // leaves its arrival window. That callback requalifies the fixed start;
    // it must neither resume automatically nor leave NC waiting forever for
    // a resume intent which RT has already consumed. The published control
    // high-water proves consumption; a merely pending queue is insufficient.
    if(s.resumePending&&m_state==NCState::HOLD&&observed.started&&!observed.terminal&&
        observed.session==s.session&&SameIdentity(observed.identity,s.identity)&&observed.owner.Matches(s.owner)&&
        !observed.runtimeFault&&cycle.fault==NCG76SphereCycle::Fault::None&&
        cycle.session==s.session&&observed.holdSequence==s.holdSequence&&cycle.holdSequence==s.holdSequence&&
        cycle.holdActive&&observed.startSequence>=s.startSequence&&cycle.resumeSequence<s.startSequence&&
        (cycle.phase==NCG76SphereCycle::Phase::HoldSettle||cycle.phase==NCG76SphereCycle::Phase::RecoverySettle||
         NCG76SphereCycle::IsHeldPhase(cycle.phase))){
        s.resumePending=false;
        PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu start=%llu reason=POSITION_REQUALIFICATION freshStartRequired=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.startSequence));
    }
    if(s.resumePending&&m_state==NCState::HOLD&&observed.started&&!observed.terminal&&
        observed.session==s.session&&cycle.session==s.session&&
        SameIdentity(observed.identity,s.identity)&&observed.owner.Matches(s.owner)&&
        !observed.runtimeFault&&cycle.fault==NCG76SphereCycle::Fault::None&&
        observed.holdSequence==s.holdSequence&&cycle.holdSequence==s.holdSequence&&
        cycle.holdRecoveryEnabled&&cycle.holdRecoveryPaused&&cycle.held&&cycle.holdActive&&
        observed.startSequence>=s.startSequence){
        // A fresh START may already own a multi-leg return when a new HOLD
        // or inspection protection pauses it. Retire that admitted START at
        // the proved stopped boundary, without discarding its saved route.
        s.resumePending=false;
        PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu start=%llu reason=RECOVERY_PAUSED freshStartRequired=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.startSequence));
    }
    if(s.resumePending&&observed.session==s.session&&cycle.session==s.session&&
        SameIdentity(observed.identity,s.identity)&&observed.owner.Matches(s.owner)&&
        !observed.runtimeFault&&cycle.fault==NCG76SphereCycle::Fault::None&&
        observed.cycle.resumeSequence==s.startSequence&&!observed.cycle.holdActive&&
        !observed.cycle.held&&!NCG76SphereCycle::IsHeldPhase(observed.cycle.phase)){
        if(s.request.concurrentSpindleMask){
            if(!CommitConcurrentEDMResumeSameThread())return;
        }else m_state=NCState::RUN;
        s.resumePending=false;
        PrintParent(s.sourceG,s.sourceP,"event=RESUMED session=%llu hold=%llu start=%llu tick=%llu nominalProgressMm=%.9f commandX=%.9f commandY=%.9f commandZ=%.9f actualX=%.9f actualY=%.9f actualZ=%.9f discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.holdSequence),
            static_cast<unsigned long long>(s.startSequence),static_cast<unsigned long long>(cycle.tick),
            cycle.nominalProgressMm,observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
            observed.actualMCS[0],observed.actualMCS[1],observed.actualMCS[2]);
    }
    // Report the route selected by RT even when the routine STATE log budget
    // is exhausted. A HOLD request alone supplies no stopped point or route.
    if(holdRouteChanged&&observed.started&&cycle.session==s.session){
        const bool pointsValid=cycle.holdRecoveryEnabled&&cycle.holdRecoveryPhase>=3U&&cycle.holdRecoveryPhase<=8U;
        PrintParent(s.sourceG,s.sourceP,"event=HOLD_ROUTE session=%llu hold=%llu B=%u motionRoute=%s phase=%s stage=%u paused=%u pointsValid=%u anchorX=%.9f anchorY=%.9f anchorZ=%.9f processX=%.9f processY=%.9f processZ=%.9f declared=%u effective=%u available=%u jog=%u trace=%u E5=RESET_ROUND discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(cycle.holdSequence),
            cycle.retreatMode,HoldRouteName(cycle,s.request.physicalZManual),PhaseName(cycle.phase,&cycle),
            static_cast<unsigned>(cycle.holdRecoveryPhase),cycle.holdRecoveryPaused?1U:0U,pointsValid?1U:0U,
            observed.holdRetreatAnchorMCS[0],observed.holdRetreatAnchorMCS[1],observed.holdRetreatAnchorMCS[2],
            observed.holdProcessPointMCS[0],observed.holdProcessPointMCS[1],observed.holdProcessPointMCS[2],
            cycle.holdDeclaredCount,cycle.holdEffectiveCount,cycle.holdAvailableCount,
            cycle.inspectionJogActive?1U:0U,cycle.inspectionTraceCount);
    }
    if(phaseChanged){
        s.diagnosticInitialized=true;s.lastPhase=observed.cycle.phase;s.lastLayer=observed.cycle.layerIndex;
        // EDM311: distinguish an accepted HOLD request from the RT's proved
        // stopped state. This observes feedback only and grants no resume.
        if(cycle.held&&NCG76SphereCycle::IsHeldPhase(cycle.phase))
            PrintParent(s.sourceG,s.sourceP,"event=HELD session=%llu hold=%llu B=%u path=%s tick=%llu nominalProgressMm=%.9f commandX=%.9f commandY=%.9f commandZ=%.9f actualX=%.9f actualY=%.9f actualZ=%.9f freshStartRequired=1 discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(cycle.holdSequence),
                cycle.retreatMode,HoldRouteName(cycle,s.request.physicalZManual),static_cast<unsigned long long>(cycle.tick),cycle.nominalProgressMm,
                observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
                observed.actualMCS[0],observed.actualMCS[1],observed.actualMCS[2]);
        if(s.diagnosticEvents++<512U||observed.terminal||observed.cycle.held){
            PrintParent(s.sourceG,s.sourceP,"event=STATE session=%llu tick=%llu phase=%s layer=%u finishedLayers=%u progress=%.9f held=%u heldRequal=%llu xyzTol=%.9f rotaryTol=%.9f flushActive=%u request=%llu flushes=%llu discharge=0\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(observed.cycle.tick),
                PhaseName(cycle.phase,&cycle),observed.cycle.layerIndex,observed.cycle.completedLayers,
                observed.cycle.nominalProgressMm,observed.cycle.held?1U:0U,
                static_cast<unsigned long long>(cycle.heldRequalificationSequence),observed.positionToleranceMm,observed.rotaryToleranceDeg,cycle.flushActive?1U:0U,
                static_cast<unsigned long long>(cycle.flushRequestSequence),static_cast<unsigned long long>(cycle.flushCount));
            if(cycle.gapHistoryActive||cycle.historyBoundarySequence||cycle.historyReturnSequence)
                PrintParent(s.sourceG,s.sourceP,"event=HISTORY_STATE session=%llu tick=%llu phase=%s active=%u boundary=%llu returned=%llu nominal=%s layer=%u X=%.9f Y=%.9f Z=%.9f scope=%s depth=1 previousProgressMm=%.9f previousLengthMm=%.9f E5=%s discharge=0\n",
                    static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(cycle.tick),
                    PhaseName(cycle.phase,&cycle),cycle.gapHistoryActive?1U:0U,
                    static_cast<unsigned long long>(cycle.historyBoundarySequence),
                    static_cast<unsigned long long>(cycle.historyReturnSequence),PhaseName(cycle.nominalPhase),
                    cycle.layerIndex,observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
                    cycle.previousParentHistoryReady?"PREVIOUS_PARENT":"SAME_PARENT",
                    cycle.previousParentProgressMm,cycle.previousParentLengthMm,
                    s.gapBinding.config.e5WorkTimer.mode==1U?"ELAPSED_AFTER_FIRST_DISCHARGE":"SUSPENDED_WHILE_ACTIVE");
            // Nominal station stays at its saved machining checkpoint during
            // return/resume; it is deliberately not the excursion's position.
            const auto& p=s.process;
            PrintParent(s.sourceG,s.sourceP,"event=PROCESS_CURSOR session=%llu valid=%u phase=%s role=%u stage=%u layer=%u piece=%u radiusMm=%.9f depthMm=%.9f stationMm=%.9f saved=%u atNominal=%u nominalValid=%u gap=0 discharge=0\n",
                static_cast<unsigned long long>(s.session),p.valid?1U:0U,PhaseName(cycle.phase,&cycle),
                static_cast<unsigned>(p.role),static_cast<unsigned>(p.nominal.cursor.span.stage),
                p.nominal.cursor.span.layerIndex,static_cast<unsigned>(p.nominal.cursor.span.pieceIndex),
                p.layerRadiusMm,p.layerDepthMm,p.nominal.cursor.stationMm,
                p.checkpointSaved?1U:0U,p.atNominalPath?1U:0U,p.valid&&p.nominal.valid?1U:0U);
            if(cycle.phase==NCG76SphereCycle::Phase::ReturnGapMachining&&s.returnGapDiagnosticEvents++<192U)
                PrintParent(s.sourceG,s.sourceP,"event=RETURN_GAP_WORK_CURSOR session=%llu tick=%llu localProgressMm=%.9f localLengthMm=%.9f canonicalProgressMm=%.9f canonicalLengthMm=%.9f canonicalCursorValid=%u atNominal=0 commandX=%.9f commandY=%.9f commandZ=%.9f gapApplied=%u lastSelectedStrokeMm=%.9f E5=%s discharge=0\n",
                    static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(cycle.tick),
                    cycle.phaseProgressMm,cycle.phaseLengthMm,cycle.nominalProgressMm,cycle.nominalLengthMm,
                    p.valid&&p.nominal.valid?1U:0U,observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
                    cycle.gapApplied?1U:0U,cycle.flushSelectedHeightMm,
                    cycle.flushActive?"WAIT_RETURN_SEND_ACK":"FRESH_DISCHARGE_ROUND");
            if(cycle.flushActive&&(!cycle.holdRecoveryEnabled||!cycle.holdActive)){
                const bool finishFlush=cycle.flushOrigin==2U;
                const auto diagnosticSequence=finishFlush?cycle.finishAttemptCount:cycle.flushRequestSequence;
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu request=%llu B=%u routeB=%u phase=%s leg=%llu stationMm=%.9f anchorStationMm=%.9f checkpoint=%u requestedHeightMm=%.7g heightMm=%.12f previousParents=%u auxWork=%u strokePolicy=%s E5=SUSPENDED discharge=0\n",
                    finishFlush?"FINISH_FLUSH_ROUTE":"FLUSH_ROUTE",static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(diagnosticSequence),
                    s.request.retreatMode,routeMode,
                    PhaseName(cycle.phase,&cycle),static_cast<unsigned long long>(cycle.flushLegSequence),
                    cycle.flushPathStationMm,cycle.flushAnchorStationMm,cycle.flushCheckpointSaved?1U:0U,
                    static_cast<double>(cycle.flushRequestedHeightMm),cycle.flushSelectedHeightMm,
                    static_cast<unsigned>(cycle.flushPreviousParentsUsed),observed.returnGapMachiningActive?1U:0U,
                    strokePolicy);
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu request=%llu B=%u phase=%s leg=%llu stageSpeedMmMin=%.6f selectedMmMin=%.6f targetMmMin=%.6f remainingMm=%.9f approachActive=%u initialSlowActive=%u E5=SUSPENDED discharge=0\n",
                    finishFlush?"FINISH_FLUSH_SPEED":"FLUSH_SPEED",static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(diagnosticSequence),
                    s.request.retreatMode,PhaseName(cycle.phase,&cycle),static_cast<unsigned long long>(cycle.flushLegSequence),
                    cycle.speedMmS*60.0,cycle.flushSelectedFeedMmMin,cycle.flushTargetFeedMmMin,
                    cycle.flushRemainingMm,cycle.flushApproachActive?1U:0U,cycle.flushInitialSlowActive?1U:0U);
                PrintParent(s.sourceG,s.sourceP,"event=%s session=%llu request=%llu phase=%s X=%.9f Y=%.9f Z=%.9f nominalX=%.9f nominalY=%.9f nominalZ=%.9f checkpoint=%u nominalValid=%u discharge=0\n",
                    finishFlush?"FINISH_FLUSH_POSITION":"FLUSH_POSITION",static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(diagnosticSequence),
                    PhaseName(cycle.phase,&cycle),observed.commandMCS[0],observed.commandMCS[1],observed.commandMCS[2],
                    p.nominal.position[0],p.nominal.position[1],p.nominal.position[2],cycle.flushCheckpointSaved?1U:0U,
                    p.valid&&p.nominal.valid?1U:0U);
            }
        }
    }
    TraceG76SphereStartupSameThread(G76SphereStartupServiceDone,"SERVICE_DONE");
}

bool NCManager::PollG76SphereSameThread()
{
    auto& s=*m_g76Sphere;if(!s.active)return s.completed;
    ServiceG76SphereSameThread();if(!s.active)return false;
    if(!s.bound||m_state!=NCState::RUN||s.resumePending||!s.feedback.terminal)return false;
    const bool timed=MotionG76SphereMachiningTime::TimedCompletionQualified(s.feedback.cycle,s.completionViewRequest);
    if(!s.feedback.completed||s.feedback.cycle.phase!=NCG76SphereCycle::Phase::Complete||
        (!timed&&s.feedback.cycle.completedLayers!=s.request.geometry.circleLayerCount)||
        !MotionG76SphereMachiningTime::CompletedEndpointQualified(s.feedback,s.completionViewRequest)){
        RejectG76SphereSameThread("TERMINAL_STATE",AlarmManager::NC_TERMINAL);return false;
    }
    auto& ledger=m_edm171Air->ledger;
    if(!m_blockLifecycleLedger.TryGetSnapshot(s.dispatch,ledger)||!ledger.programCommitted||
        ledger.programCommit.sequence!=s.commit||ledger.motionSegmentCount!=1U||ledger.terminalFailure||
        ledger.motionFailedCount||!SameIdentity(ledger.motionSegments[0U].identity,s.identity)){
        RejectG76SphereSameThread("TERMINAL_LEDGER",AlarmManager::NC_TERMINAL_LEDGER);return false;
    }
    const auto& segment=ledger.motionSegments[0U];
    if(!segment.completed||!segment.terminal||!ledger.terminalSuccess||ledger.motionCompletedCount!=1U||
        ledger.motionTerminalCount!=1U||m_motion.HasPendingSafetyOrRecoveryRequests())return false;
    if(!OrbitTerminalQualified(s.feedback.cycle,s.completionViewRequest)||
        !FinishTerminalQualified(s.feedback.cycle,s.finishRequiredCount)||
       !MotionG76SphereMachiningTime::TerminalQualified(s.feedback.cycle,s.completionViewRequest)){
        RejectG76SphereSameThread("FINISH_TERMINAL_NOT_QUALIFIED",AlarmManager::NC_FINISH_TERMINAL);return false;
    }
    if(!s.endpointCommitted){
        if(!m_motion.CommitG76SphereCompletedEndpoint(s.session,s.identity,s.owner,s.endpoint))return false;
        for(unsigned a=0U;a<8U;++a)if(!(s.request.concurrentSpindleMask&(1U<<a))&&!SameDouble(s.endpoint[a],s.feedback.endpointMCS[a])){
            RejectG76SphereSameThread("TERMINAL_ENDPOINT",AlarmManager::NC_ENDPOINT,s.line,static_cast<int>(a));return false;
        }
        // An independently rotating axis retains its own handback reference.
        for(unsigned a=0U;a<8U;++a)
            if(!(s.request.concurrentSpindleMask&(1U<<a)))CoordSys.commandedMCS[a]=s.endpoint[a];
        s.endpointCommitted=true;
    }
    if(!m_motion.ReleaseG76SphereBarrier(s.session,s.identity,s.owner))return false;
    s.active=false;s.completed=true;s.submitted=false;UpdateSystemVariables();
    const bool exhausted=MotionG76SphereMachiningTime::RetryExhaustionQualified(s.feedback.cycle,s.completionViewRequest);
    s.macroTerminalStatus=exhausted?3U:timed?2U:1U;
    PublishCompletedMacroReceiptSameThread();
    CompleteExecutionRecordParentSameThread(s.dispatch, s.feedback.cycle.flushCount,
        s.feedback.cycle.finishForcedCompletedCount, exhausted);
    RecordDHTerminal(s,exhausted?NCG76DHBatchDiagnostic::Result::RetryExhausted:
        timed?NCG76DHBatchDiagnostic::Result::TimedComplete:NCG76DHBatchDiagnostic::Result::Complete);
    if(exhausted)PrintParent(s.sourceG,s.sourceP,"event=ORBIT_COMPLETION_EXHAUSTED session=%llu retryLimit=%u failedAttempts=%llu attempts=%llu percent=%.6f targetPercent=%.6f requiredPasses=%u qualifiedPasses=%u processResult=UNQUALIFIED endpointCommitted=1 continueNext=1 alarm=0 discharge=0\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned>(s.completionViewRequest.orbitRetryLimit),
        static_cast<unsigned long long>(s.feedback.cycle.orbitEvaluation.failedAttempts),
        static_cast<unsigned long long>(s.feedback.cycle.orbitAttemptCount),
        s.feedback.cycle.orbitPercentScaled/1000000.0,s.completionViewRequest.orbitThresholdScaled/1000000.0,
        static_cast<unsigned>(s.request.orbitInspectionRounds),s.feedback.cycle.orbitQualifiedPasses);
    if(timed){
        const bool orbit=s.sourceG==76;
        const bool lFulfilled=orbit?s.feedback.cycle.orbitQualifiedPasses==s.request.orbitInspectionRounds:
            s.feedback.cycle.finishVerifiedCount==s.finishRequiredCount;
        const bool atCenter=orbit&&!s.feedback.returnGapMachiningActive&&
            (!NCG76Mode::IsBallScanLiteral(s.sourceP)||s.endpoint==s.request.geometry.endMCS);
        PrintParent(s.sourceG,s.sourceP,"event=D_COMPLETE session=%llu totalElapsedUs=%llu totalLimitUs=%llu X=%.9f Y=%.9f Z=%.9f returnedCenter=%u returnGapEndpoint=%u endpointCommitted=1 Hfulfilled=%u Lfulfilled=%u alarm=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.feedback.cycle.totalElapsedUs),
            static_cast<unsigned long long>(s.request.totalLimitUs),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            atCenter?1U:0U,s.feedback.returnGapMachiningActive?1U:0U,
            s.feedback.cycle.additionalElapsedUs==s.request.additionalUs?1U:0U,lFulfilled?1U:0U);
    }
    if(!timed&&!exhausted&&s.request.orbitInspectionRounds)
        PrintParent(s.sourceG,s.sourceP,"event=ORBIT_COMPLETION_COMPLETE build=EDM355 session=%llu requiredPasses=%u qualifiedPasses=%u attempts=%llu percent=%.6f targetPercent=%.6f endpointCommitted=1 source=%s discharge=0\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned>(s.request.orbitInspectionRounds),
            s.feedback.cycle.orbitQualifiedPasses,static_cast<unsigned long long>(s.feedback.cycle.orbitAttemptCount),
            s.feedback.cycle.orbitPercentScaled/1000000.0,s.completionViewRequest.orbitThresholdScaled/1000000.0,
            s.request.physicalZManual?"PHYSICAL_AD":"SOFTWARE_SIMULATION");
    if(exhausted){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 processResult=UNQUALIFIED retryExhausted=1 returnedCenter=1 alarm=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,s.endpoint[0],s.endpoint[1],s.endpoint[2]);
    }else if(s.sourceG!=76){
        if(!timed&&s.finishRequiredCount)PrintParent(s.sourceG,s.sourceP,"event=FINISH_COMPLETE session=%llu required=%u verified=%u attempts=%llu forcedCompleted=%llu reworks=%llu endpointCommitted=1 countScope=THIS_PARENT discharge=0\n",
            static_cast<unsigned long long>(s.session),s.finishRequiredCount,s.feedback.cycle.finishVerifiedCount,
            static_cast<unsigned long long>(s.feedback.cycle.finishAttemptCount),
            static_cast<unsigned long long>(s.feedback.cycle.finishForcedCompletedCount),
            static_cast<unsigned long long>(s.feedback.cycle.finishReworkCount));
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu g=%d X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu completedFlushOffset=%llu historyEntered=%llu historyReturned=%llu simProbe=%s countScope=THIS_PARENT discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceG,s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount),
            static_cast<unsigned long long>(s.feedback.completedFlushOffset),
            static_cast<unsigned long long>(s.feedback.cycle.historyBoundarySequence),
            static_cast<unsigned long long>(s.feedback.cycle.historyReturnSequence),
            NCG76SphereGapProcess::ProbePhaseName(s.feedback.processShadow.probePhase));
    }else if(NCG76OrbitContour::IsZeroDepthExpansion(s.request.geometry)){
        const auto& g=s.request.geometry;
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u Q=%u path=ZERO_DEPTH_EXPANSION quadrantMask=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,g.orbit.source.polygonSides,
            static_cast<unsigned>(g.quadrantMask),NCG76OrbitContour::NominalLegCountFor(g),
            s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(NCG76OrbitContour::IsRadial(s.request.geometry)){
        const auto& g=s.request.geometry;
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u Q=%u geometry=RADIAL directions=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu\n",
            static_cast<unsigned long long>(s.session),s.sourceP,g.orbit.source.polygonSides,
            NCG76OrbitContour::RadialDirectionCount(g),NCG76OrbitContour::NominalLegCountFor(g),
            s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.request.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        s.request.geometry.quadrantMask!=NCG76QuadrantPolicy::FullMask){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u Q=%u quadrantMask=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_SELECTED_CONTOUR completion=SOURCE_L directionalClipping=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,s.request.geometry.orbit.source.polygonSides,
            static_cast<unsigned>(s.request.geometry.quadrantMask),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),
            s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(NCG76OrbitContour::IsAngleTaperContour(s.request.geometry)){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u Q=%u nominalLegs=%u taperMode=1 taperAngleDeg=%.9f X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_FULL_CONTOUR completion=SOURCE_L discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,s.request.geometry.orbit.source.polygonSides,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),NCG76OrbitContour::TaperAngleDeg(s.request.geometry),
            s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(NCG76Mode::IsFixedRadius(s.sourceP)){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=%u Q=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_FULL_CONTOUR completion=SOURCE_L depthReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.sourceP,s.request.geometry.orbit.source.polygonSides,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==26U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=26 Q=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_POLYGON sideLegs=%u corner=EXACT_STOP plane=TARGET_NORMAL depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.request.geometry.orbit.source.polygonSides,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount),
            s.request.geometry.orbit.source.polygonSides);
    }else if(s.sourceP==23U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=23 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_DIAMOND sideLegs=4 corner=EXACT_STOP depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==22U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=22 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_SQUARE sideLegs=4 corner=EXACT_STOP depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==21U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=21 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_ANALYTIC_CIRCLE depthGrowReplay=0 discharge=0\n",
            static_cast<unsigned long long>(s.session),
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],
            s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==16U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=16 Q=%u nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_POLYGON sideLegs=%u corner=EXACT_STOP discharge=0\n",
            static_cast<unsigned long long>(s.session),s.request.geometry.orbit.source.polygonSides,
            NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],static_cast<unsigned long long>(s.feedback.cycle.flushCount),
            s.request.geometry.orbit.source.polygonSides);
    }else if(s.sourceP==13U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=13 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_DIAMOND sideLegs=4 corner=EXACT_STOP discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==12U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=12 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_SQUARE sideLegs=4 corner=EXACT_STOP discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else if(s.sourceP==11U){
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu P=11 nominalLegs=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu additional=TERMINAL_ANALYTIC_CIRCLE discharge=0\n",
            static_cast<unsigned long long>(s.session),NCG76OrbitContour::NominalLegCountFor(s.request.geometry),
            s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }else{
        PrintParent(s.sourceG,s.sourceP,"event=COMPLETE session=%llu layers=%u X=%.9f Y=%.9f Z=%.9f endpointCommitted=1 flushes=%llu discharge=0\n",
            static_cast<unsigned long long>(s.session),s.request.geometry.circleLayerCount,s.endpoint[0],s.endpoint[1],s.endpoint[2],
            static_cast<unsigned long long>(s.feedback.cycle.flushCount));
    }
    return true;
}

bool NCManager::TryHoldG76SphereSameThread()
{
    auto& s=*m_g76Sphere;if(!s.active)return false;
    // The spindle broker fences an interrupted joint START before entering
    // here. A simultaneous RT return receipt belongs to that retired START.
    if(s.request.concurrentSpindleMask&&m_rotarySpindle.active&&
       m_rotarySpindle.broker.CurrentState()==NCSpindleDispatch::State::Hold)
        s.resumePending=false;
    ServiceG76SphereSameThread();if(!s.active)return true;
    if(s.feedback.terminal&&s.feedback.completed){
        // The RT parent is already physically stopped, but its NC completion
        // may still be waiting for ledger feedback. Retain that boundary;
        // never turn a valid late HOLD into an invalid running intent.
        m_state=NCState::HOLD;s.resumePending=false;
        PrintParent(s.sourceG,s.sourceP,"event=HOLD_AT_COMPLETED_PARENT session=%llu discharge=0\n",
            static_cast<unsigned long long>(s.session));return true;
    }
    m_g76PowerInhibited=true;ForceEDMPLCOutputsOffSameThread("P50_HOLD");
    if(!s.bound){RejectG76SphereSameThread("HOLD_UNBOUND",AlarmManager::NC_HOLD_UNBOUND);return true;}
    if(!IsG76SphereScopeCurrentSameThread()){
        RejectG76SphereSameThread("HOLD_SCOPE",AlarmManager::NC_HOLD_SCOPE);return true;
    }
    if(s.holdSequence==(std::numeric_limits<std::uint64_t>::max)()){
        RejectG76SphereSameThread("HOLD_SEQUENCE",AlarmManager::NC_HOLD_SEQ);return true;
    }
    if(!m_motion.RequestG76SphereHold(s.session,s.identity,s.owner,++s.holdSequence,m_startDiagnosticRequests)){
        // Completion can win between the first feedback read and intent
        // admission. Re-read the same exact scope before classifying rejection.
        ServiceG76SphereSameThread();if(!s.active)return true;
        if(s.feedback.terminal&&s.feedback.completed){m_state=NCState::HOLD;s.resumePending=false;return true;}
        RejectG76SphereSameThread("HOLD_INTENT",AlarmManager::NC_HOLD_REJECTED);return true;
    }
    s.resumePending=false;m_state=NCState::HOLD;
    PrintParent(s.sourceG,s.sourceP,"event=HOLD_REQUEST session=%llu hold=%llu B=%u evidence=NC_REQUEST freshStartRequired=1 discharge=0\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.holdSequence),s.request.retreatMode);
    return true;
}

bool NCManager::IsConcurrentEDMParentHeldSameThread()
{
    const auto& s=*m_g76Sphere;
    const auto& f=s.feedback;
    if(!s.active||!s.bound||!s.request.physicalZManual||!s.request.concurrentSpindleMask||
       !m_rotarySpindle.concurrentEDM||m_state!=NCState::HOLD||s.resumePending||
       !IsG76SphereScopeCurrentSameThread()||!IsRotarySpindleScopeCurrentSameThread()||
       s.request.concurrentSpindleMask!=m_motion.GetRotarySpindleConcurrentAxisMask(s.epoch,s.owner)||
       f.session!=s.session||!SameIdentity(f.identity,s.identity)||!f.owner.Matches(s.owner)||
       f.runtimeFault||f.transportPaused||f.cycle.fault!=NCG76SphereCycle::Fault::None)return false;
    if(f.terminal)return f.completed;
    return f.started&&s.holdSequence&&f.holdSequence==s.holdSequence&&f.cycle.holdSequence==s.holdSequence&&
        f.cycle.session==s.session&&f.cycle.held&&f.cycle.holdActive&&NCG76SphereCycle::IsHeldPhase(f.cycle.phase)&&
        (!f.cycle.holdRecoveryEnabled||f.holdRecoveryResumeReady);
}

bool NCManager::CommitConcurrentEDMResumeSameThread()
{
    auto& spindle=m_rotarySpindle;
    const auto& s=*m_g76Sphere;
    if(!spindle.concurrentEDM||!spindle.edmResumeIssued||!spindle.edmResumeStart||
       spindle.edmResumeSession!=s.session||spindle.edmResumeHold!=s.holdSequence||
       (!(s.feedback.terminal&&s.feedback.completed)&&
            (!s.resumePending||s.startSequence!=spindle.edmResumeStart||s.feedback.cycle.resumeSequence!=spindle.edmResumeStart))||
       !s.request.concurrentSpindleMask||
       s.request.concurrentSpindleMask!=m_motion.GetRotarySpindleConcurrentAxisMask(s.epoch,s.owner)||
       !IsRotarySpindleXYZResumeReadySameThread()||!IsG76SphereScopeCurrentSameThread()){
        RejectRotarySpindleSameThread("EDM_RESUME_SCOPE",s.line,AlarmManager::PATH_EXECUTION_NOT_READY);
        m_motion.RequestEmergencyStopAllAxes();
        return false;
    }
    auto& alarms=AlarmManager::GetInstance();
    AlarmManager::MotionAdmissionReservation admission{};
    const auto reservation=alarms.TryBeginMotionAdmission(alarms.GetUpdateCount(),alarms.GetMotionSafetyIntentState(),admission,true);
    if(reservation==AlarmManager::MotionAdmissionResult::BUSY)return false;
    if(reservation==AlarmManager::MotionAdmissionResult::ACQUIRED){
        NCState expected=NCState::HOLD;
        const bool committed=spindle.broker.CommitResume(spindle.authority)==NCSpindleDispatch::Status::Ok&&
            m_state.compare_exchange_strong(expected,NCState::RUN,std::memory_order_acq_rel,std::memory_order_acquire);
        const bool ended=alarms.EndMotionAdmission(admission);
        if(committed&&ended&&!alarms.HasAlarm()&&IsRotarySpindleScopeCurrentSameThread()){
            spindle.resumeReadyPending=spindle.edmResumeIssued=false;
            spindle.edmResumeSession=spindle.edmResumeStart=spindle.edmResumeHold=0ULL;
            m_pauseAfterBlock=false;
            return true;
        }
    }
    RejectRotarySpindleSameThread("EDM_RESUME_COMMIT",s.line,AlarmManager::PATH_EXECUTION_NOT_READY);
    m_motion.RequestEmergencyStopAllAxes();
    return false;
}

bool NCManager::TryResumeG76SphereSameThread(std::uint64_t startSequence)
{
    auto& s=*m_g76Sphere;if(!s.active)return false;
    if(!startSequence)startSequence=m_startDiagnosticRequests;
    ServiceG76SphereSameThread();if(!s.active)return true;
    if(m_state==NCState::HOLD&&s.feedback.terminal&&s.feedback.completed){
        if(s.request.concurrentSpindleMask)(void)CommitConcurrentEDMResumeSameThread();
        else m_state=NCState::RUN;
        return true; // Poll still proves ledger/endpoint/barrier.
    }
    if(m_state==NCState::HOLD&&s.feedback.transportPaused){
        PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu reason=PDO_REQUALIFICATION freshStartRequired=1 discharge=0\n",
            static_cast<unsigned long long>(s.session));return true;
    }
    if(m_state==NCState::HOLD&&s.feedback.cycle.holdRecoveryEnabled&&s.feedback.cycle.held&&
        !s.feedback.holdRecoveryResumeReady){
        PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu reason=INSPECTION_RECOVERY_NOT_READY freshStartRequired=1 discharge=0\n",
            static_cast<unsigned long long>(s.session));return true;
    }
    if(m_state!=NCState::HOLD||s.resumePending||!s.feedback.started||
        s.feedback.holdSequence!=s.holdSequence||s.feedback.cycle.holdSequence!=s.holdSequence||
        !s.feedback.cycle.held||
        !NCG76SphereCycle::IsHeldPhase(s.feedback.cycle.phase)){
        PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu reason=%s freshStartRequired=1 discharge=0\n",
            static_cast<unsigned long long>(s.session),s.feedback.cycle.holdRecoveryEnabled?
            "WAIT_HOLD_RECOVERY_READY":"WAIT_HELD_PROOF");return true;
    }
    if(!s.bound){
        RejectG76SphereSameThread("RESUME_UNBOUND",AlarmManager::NC_START_UNBOUND);return true;
    }
    const auto heldRequalification=s.feedback.cycle.heldRequalificationSequence;
    const auto pauseCount=s.feedback.transportPauseCount;
    if(!m_motion.RequestG76SphereResume(s.session,s.identity,s.owner,s.holdSequence,startSequence)){
        // Held feedback may enter and even finish position requalification
        // between Service and intent admission. Its monotone RT counter proves
        // that boundary even if the next NC read already observes Held again.
        // An unexplained rejection with the same counter remains a fault.
        ServiceG76SphereSameThread();if(!s.active)return true;
        const auto& report=s.feedback;const auto& cycle=report.cycle;
        if(m_state==NCState::HOLD&&report.started&&!report.terminal&&report.session==s.session&&cycle.session==s.session&&
            SameIdentity(report.identity,s.identity)&&report.owner.Matches(s.owner)&&
            !report.runtimeFault&&cycle.fault==NCG76SphereCycle::Fault::None&&
            report.holdSequence==s.holdSequence&&cycle.holdSequence==s.holdSequence&&cycle.holdActive&&
            cycle.heldRequalificationSequence>heldRequalification&&
            (cycle.phase==NCG76SphereCycle::Phase::HoldSettle||cycle.phase==NCG76SphereCycle::Phase::RecoverySettle||
             NCG76SphereCycle::IsHeldPhase(cycle.phase))&&IsG76SphereScopeCurrentSameThread()){
            PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu reason=POSITION_REQUALIFICATION freshStartRequired=1 discharge=0\n",
                static_cast<unsigned long long>(s.session));return true;
        }
        const bool transportChanged=report.transportPaused||report.transportPauseCount>pauseCount;
        if((cycle.holdRecoveryEnabled||transportChanged)&&m_state==NCState::HOLD&&report.started&&!report.terminal&&
            !report.runtimeFault&&cycle.fault==NCG76SphereCycle::Fault::None&&
            report.session==s.session&&cycle.session==s.session&&
            SameIdentity(report.identity,s.identity)&&report.owner.Matches(s.owner)&&
            report.holdSequence==s.holdSequence&&cycle.holdSequence==s.holdSequence&&
            cycle.holdActive&&(NCG76SphereCycle::IsHeldPhase(cycle.phase)||
                cycle.phase==NCG76SphereCycle::Phase::RecoverySettle)&&IsG76SphereScopeCurrentSameThread()){
            // A protection/lease/queue qualification can change after the NC
            // read. Denied inspection recovery remains stopped and consumes
            // this START; it neither grants motion nor queues a later resume.
            PrintParent(s.sourceG,s.sourceP,"event=START_CONSUMED session=%llu reason=%s freshStartRequired=1 discharge=0\n",
                static_cast<unsigned long long>(s.session),transportChanged?"PDO_REQUALIFICATION":"RECOVERY_INTENT_NOT_ADMITTED");return true;
        }
        RejectG76SphereSameThread("RESUME_INTENT",AlarmManager::NC_START_REJECTED);return true;
    }
    s.startSequence=startSequence;s.resumePending=true;
    // Remain NC HOLD through return-to-center/anchor. The RT-owned excursion
    // neither uses generic FeedHold override nor releases the source callback.
    return true;
}

void NCManager::CancelG76SphereSameThread(const char* reason)
{
    auto& s=*m_g76Sphere;if(!s.active&&!s.staged)return;
    const bool reset=reason&&std::strcmp(reason,"RESET")==0;
    MotionG76SphereFeedback observed{};
    const bool matching = s.submitted && m_motion.ReadG76SphereFeedback(observed) && observed.session == s.session &&
        SameIdentity(observed.identity, s.identity) && observed.owner.Matches(s.owner);
    const bool reportFailure = matching && FailedSphereFeedback(observed);
    DrainMachiningExecutionFacts();
    const auto occurrence = FindExecutionRecordBlock(s.dispatch);
    if (occurrence && s.submitted && !HasTerminalMachiningExecutionFact(s.dispatch)) {
        if (matching)
            m_executionRecords.SetFlushCounts(occurrence, observed.cycle.flushCount, observed.cycle.finishForcedCompletedCount);
        m_executionRecords.MarkBlockIncomplete(occurrence);
    }
    PrintG76OrbitSweepsSameThread();
    const bool submitted=s.submitted;s.active=s.staged=s.resumePending=false;s.completed=false;
    s.process=NCG76SphereProcess::Envelope{};
    s.gapShadow=NCG76SphereGapProcess::Feedback{};
    // EDM311 FIX1: a 250 us RT callback may interrupt this NC cancellation
    // before Reset() establishes the whole-PDO hold and exact reset scope.
    // Keep its immutable SIM source valid through that handoff; withdrawing
    // it here makes a still-authorized signed-motion parent fail source proof.
    // StepG76SphereRuntime withdraws it when the exact Reset output hold owns
    // the callback. Other cancellation retains immediate containment.
    if(submitted&&!reset)(void)m_motion.RevokeG76SphereProcessShadow(s.session,s.identity,s.owner);
    s.gapShadowRevoked=true;s.gapBinding.ready=false;
    m_g76PowerInhibited=true;ForceEDMPLCOutputsOffSameThread("P50_CANCEL");
    // RESET retains exact sidecar identity for the existing ticketed zero-hold
    // batch. All other cancellation is containment, never an automatic return.
    const bool deadlineAlreadyStopped=reportFailure&&
        observed.translationGeneration==s.request.geometry.frame.translation.generation&&
        (MotionG76SphereMachiningTime::TimeLimitStoppedQualified(observed,s.completionViewRequest)||
         MotionG76SphereShortRetreat::StoppedQualified(observed,s.request));
    if(submitted&&!reset&&!deadlineAlreadyStopped)m_motion.RequestEmergencyStopAllAxes();
    if(reportFailure){
        if(MotionG76SphereShortRetreat::StoppedQualified(observed,s.request))
            PrintShortRetreatBoundary("TIMEOUT",observed,s.feedback,s.sourceG,s.sourceP);
        PrintSphereRuntimeFailure(observed,s.request,s.line,s.sourceG,s.sourceP);
    }
    PrintParent(s.sourceG,s.sourceP,"event=CANCEL session=%llu reason=%s observerWithdraw=%s automaticReturn=0 discharge=0\n",
        static_cast<unsigned long long>(s.session),reason?reason:"UNSPECIFIED",
        reset?"EXACT_RESET_OUTPUT_HOLD":"NC_CONTAINMENT");
}


// Called only after the original program-end gate has finalized successfully.
void NCManager::FinalizeG76OrbitCompletionSummarySameThread() noexcept
{
    if(!m_g76Sphere)return;
    const auto end=m_programEndBoundary.GetSnapshot();
    const auto& batch=m_g76Sphere->dhBatch;const auto& scope=batch.scope;
    if(!end.IsValid()||end.phase!=NCProgramEndPhase::FINALIZED||end.failClosed||
       !NCG76DHBatchDiagnostic::Valid(scope)||scope.run!=end.run.runId||
       scope.cache!=end.run.cacheGeneration||scope.epoch!=end.requestExecutionEpoch||
       scope.owner!=static_cast<std::uint32_t>(end.requestOwner)||scope.ownerGeneration!=end.requestOwnerGeneration)return;
    PrintOrbitRunSummary(batch,"PROGRAM_END");
}
