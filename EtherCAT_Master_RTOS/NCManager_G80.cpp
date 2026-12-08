#include "NCManager.h"
#include "NCG80Results.h"
#include "NCG80Direct.h"
#include "NCG80GrooveCall.h"
#include "NCG80MeasureCall.h"
#include "NCArcPlane.h"
#include "G80GrooveGeometry.h"
#include "G80AlarmDetail.h"
#include "MotionCore_G80.h"
#include "NCGCodeSemantics.h"
#include "GlobalConfig.h"
#include "AlarmManager.h"
#include "G213Config.h"
#include "G213Cycle.h"
#include "NCPLCMap.h"
#include "PLCManager.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <windows.h> // RTX rtapi.h requires the Windows SDK PVOID/ULONG/etc. first.
#include <rtapi.h>

namespace {
constexpr std::uint32_t NCAdmission=100U,NCFrame=101U,NCRuntime=102U,NCCancelled=103U,NCQuality=104U;
double ConfiguredGrooveBallDiameter() noexcept
{
    try {
        std::ifstream file(GlobalConfig::GetInstance().ParameterDir+"ProbeBallDiameterMm.txt",std::ios::binary);
        char diameterText[97]{};
        if(!file||!file.get(diameterText,sizeof(diameterText))||
            file.gcount()>=static_cast<std::streamsize>(sizeof(diameterText)-1))return 0.0;
        const bool utf8Bom=static_cast<unsigned char>(diameterText[0])==0xEFU&&
            static_cast<unsigned char>(diameterText[1])==0xBBU&&static_cast<unsigned char>(diameterText[2])==0xBFU;
        std::istringstream input(utf8Bom?diameterText+3:diameterText);
        input.imbue(std::locale::classic());
        double value=0.0;
        if(!(input>>value)||!std::isfinite(value)||!(value>0.0))return 0.0;
        input>>std::ws;
        return input.eof()?value:0.0;
    }catch(...){return 0.0;}
}
bool FinitePoint(const G80::Point6& point) noexcept {
    for(double value:point)if(!std::isfinite(value))return false;
    return true;
}
bool Literal(const std::string& s,double& out) noexcept {
    if(s.empty())return false;
    errno=0;char* end=nullptr;const double value=std::strtod(s.c_str(),&end);
    if(errno||end==s.c_str()||*end||!std::isfinite(value))return false;
    out=value;return true;
}
// Lookahead resolves no macro expression and commits no modal/PC state.
bool LiteralG80(const NCProgramCacheLine& source,NCBlock& block) noexcept {
    const auto& p=source.parsedBlock;
    if(p.error!=NCParseError::NONE||p.isEmpty||p.isBlockSkip||p.dependsOnMacroState||
       p.controlType!=NCParsedControlType::NONE||p.duplicateAddressMask||p.gCount!=1||p.mCount)return false;
    double g=0.0;if(!Literal(p.gExpressions[0],g)||g!=80.0)return false;
    block=NCBlock{};block.isEmpty=false;block.hasG=true;block.gCount=1;block.gCode=80;block.gCodes[0]=80;
    for(char c='A';c<='Z';++c)if(p.has(c)){
        double value=0.0;if(!Literal(p.expression(c),value))return false;
        block.hasParam[c-'A']=true;block.param[c-'A']=value;
    }
    NCG80::Program decoded{};NCG80::Error error{};
    return NCG80::Decode(block,p.duplicateAddressMask,decoded,error);
}
// The compound rapid is an explicit, literal XYZCUV endpoint row. It must
// never grant a native-frame exception to P/Q, macros or an unrelated G00.
bool LiteralRapid(const NCParsedBlock& p,NCBlock& block) noexcept {
    if(p.error!=NCParseError::NONE||p.isEmpty||p.isBlockSkip||p.dependsOnMacroState||
       p.controlType!=NCParsedControlType::NONE||p.duplicateAddressMask||p.gCount!=1||p.mCount)return false;
    double g=0.0;if(!Literal(p.gExpressions[0],g)||g!=0.0)return false;
    block=NCBlock{};block.isEmpty=false;block.hasG=true;block.gCount=1;block.gCode=0;block.gCodes[0]=0;
    bool axis=false;
    for(char c='A';c<='Z';++c)if(p.has(c)){
        const bool nativeAxis=c=='X'||c=='Y'||c=='Z'||c=='C'||c=='U'||c=='V';
        if(!nativeAxis&&c!='F'&&c!='N'&&c!='G')return false;
        double value=0.0;if(!Literal(p.expression(c),value))return false;
        if(c=='F'&&(value<=0.0||value>100.0))return false;
        block.hasParam[c-'A']=true;block.param[c-'A']=value;axis=axis||nativeAxis;
    }
    return axis;
}
// All output below runs on the supervisory NC thread, never on the 250 us RT path.
constexpr std::uint32_t G80DiagnosticEventLimit=512U;
// RtPrintf has no floating-point conversions in RTSS and limits both the
// message length and parameter count. Format through the existing NC-thread
// CRT first; the RTSS console only receives one bounded %s argument.
// Reject an oversized record as a whole so partial numbers never look valid.
#if defined(_MSC_VER)
__declspec(noinline)
#elif defined(__GNUC__) || defined(__clang__)
__attribute__((noinline, format(printf, 1, 2)))
#endif
void PrintG80DiagnosticLine(const char* format, ...) noexcept {
    if(format==nullptr){
        RtPrintf("%s","[G80] build=EDM279 event=LOG_FORMAT_FAILURE reason=NULL_FORMAT dataValid=0\n");
        return;
    }
    char line[481]{};
    va_list args;va_start(args,format);
    const int length=std::vsnprintf(line,sizeof(line),format,args);
    va_end(args);
    if(length<0){
        RtPrintf("%s","[G80] build=EDM279 event=LOG_FORMAT_FAILURE reason=CRT_FAILURE dataValid=0\n");
        return;
    }
    if(static_cast<std::size_t>(length)>=sizeof(line)){
        RtPrintf("%s","[G80] build=EDM279 event=LOG_FORMAT_FAILURE reason=LINE_TOO_LONG dataValid=0\n");
        return;
    }
    RtPrintf("%s",line);
}
const char* G80PhaseName(G80::Phase phase) noexcept {
    switch(phase){
    case G80::Phase::Idle:return "IDLE";
    case G80::Phase::InitialRelease:return "INITIAL_RELEASE";
    case G80::Phase::Approach:return "APPROACH";
    case G80::Phase::FastSeek:return "FAST_SEEK";
    case G80::Phase::SlowSeek:return "SLOW_SEEK";
    case G80::Phase::ContactBrake:return "CONTACT_BRAKE";
    case G80::Phase::ContactSettle:return "CONTACT_SETTLE";
    case G80::Phase::Retreat:return "RETREAT";
    case G80::Phase::ReleaseSettle:return "RELEASE_SETTLE";
    case G80::Phase::FaultBrake:return "FAULT_BRAKE";
    case G80::Phase::Complete:return "COMPLETE";
    case G80::Phase::Fault:return "FAULT";
    default:return "UNKNOWN";
    }
}
void G80PointDiagnostic(std::uint64_t session,const char* view,const char* frameRole,
    const NCTranslationSnapshot& frame,int sysFirst,const G80::Point6& point) noexcept {
    PrintG80DiagnosticLine("[G80] build=EDM279 event=COORD session=%llu view=%s frame=%s generation=%llu revision=%llu sysFirst=%d XYZunit=mm CUVunit=deg X=%.9f Y=%.9f Z=%.9f C=%.9f U=%.9f V=%.9f\n",
        static_cast<unsigned long long>(session),view,frameRole,
        static_cast<unsigned long long>(frame.generation),static_cast<unsigned long long>(frame.revision),sysFirst,
        point[0],point[1],point[2],point[3],point[4],point[5]);
}
int AlarmForRuntime(std::uint32_t fault) noexcept {
    if(fault>=4000U&&fault<=static_cast<std::uint32_t>((std::numeric_limits<int>::max)()))
        return static_cast<int>(fault);
    if(fault==1U)return AlarmManager::G80_SIGNAL_INVALID;
    if(fault==2U)return AlarmManager::G80_FRAME_CHANGED;
    if(fault==4U)return AlarmManager::G80_SETTLE_TIMEOUT;
    return AlarmManager::G80_RUNTIME_FAULT;
}
}

bool NCManager::ValidateG80BlockSameThread(const NCBlock& block,int pc,int line,bool report)
{
    const auto* authored=GetBaseProgramCache().TryGetLine(pc);
    NCG80::Program decoded{};NCG80::Error error{};
    int alarm=0;
    if(!authored || (line && authored->sourceLineNumber!=line)) alarm=AlarmManager::G80_SOURCE_LINE;
    else if(authored->parsedBlock.error!=NCParseError::NONE) alarm=AlarmManager::G80_PARSE_SOURCE;
    else if(authored->parsedBlock.controlType!=NCParsedControlType::NONE) alarm=AlarmManager::G80_CONTROL_FLOW;
    else if(!m_macroStack.empty() || m_isG66Active) alarm=AlarmManager::G80_MACRO_SCOPE;
    else if(!NCG80::Decode(block,authored->parsedBlock.duplicateAddressMask,decoded,error))
        alarm=G80AlarmDetail::Syntax(error);
    else if(m_g80.active && !IsG80CompoundContinuationSameThread(block,pc,authored->sourceLineNumber))
        alarm=AlarmManager::G80_DUPLICATE_CYCLE;
    if(!alarm)return true;
    if(report){
        // Diagnostic failure publication is the only admission-side mutation.
        if(!m_g80.active){
            m_g80=G80NCSession{};m_g80.program=decoded;m_g80.ncFault=NCAdmission;
            m_g80.hmiMeasurementCode=HmiMeasureCodeForBlockSameThread(block,pc);
            if(m_g80.hmiMeasurementCode){
                m_g80.cache=GetBaseProgramCache().GetGeneration();
                m_g80.run=m_pathCoreLiveBookkeeping.currentRunToken;
            }
            m_g80.alarmCode=alarm;PublishG80SameThread();
        }
        PrintG80DiagnosticLine("[G80] build=EDM279 event=REJECT pc=%d line=%d syntax=%u alarm=%d motion=0 coordinateWrite=0\n",pc,line,static_cast<unsigned>(error),alarm);
        AlarmManager::GetInstance().Trigger(alarm,line);
        m_state=NCState::ALARM;
    }
    return false;
}

bool NCManager::StageG80SameThread(const NCBlock& block,int pc,int line,
    const G80::Point6* approachEnd,double rapidOverride,const NCG80::Program* grooveProgram,
    const G80Groove::Options* grooveOptions,const G80Measure::Options* measureOptions,
    const G213::Options* sparkOptions)
{
    if(!grooveProgram&&!ValidateG80BlockSameThread(block,pc,line))return false;
    if(m_g80.active)return IsG80CompoundContinuationSameThread(block,pc,line);
    const auto reject=[this,line](const char* reason,int alarm,int axisIndex=-1) noexcept {
        m_g80.active=m_g80.staged=false;m_g80.success=false;m_g80.ncFault=NCAdmission;m_g80.alarmCode=alarm;
        PublishG80SameThread();
        PrintG80DiagnosticLine("[G80] build=EDM279 event=ADMISSION_REJECT line=%d reason=%s alarm=%d axis=%d motion=0 coordinateWrite=0\n",line,reason,alarm,axisIndex);
        AlarmManager::GetInstance().Trigger(alarm,line,axisIndex);m_state=NCState::ALARM;return false;
    };
    G80NCSession candidate{};NCG80::Error syntax{};
    if(grooveProgram){
        if(!(grooveOptions&&grooveOptions->enabled)&&!(measureOptions&&G80Measure::Enabled(measureOptions->kind))&&
           !(sparkOptions&&sparkOptions->enabled))
            return reject("MEASURE_OPTIONS",AlarmManager::G80_GROOVE_CALL);
        candidate.program=*grooveProgram;
        if(grooveOptions)candidate.request.groove=*grooveOptions;
        if(measureOptions)candidate.request.measure=*measureOptions;
        if(sparkOptions)candidate.request.spark=*sparkOptions;
        if(NCG80Direct::IsCode(block.gCode)){
            if(!m_macroStack.empty()||m_isG66Active||pc!=GetActiveDispatchPC())
                return reject("DIRECT_MEASUREMENT_SOURCE",AlarmManager::G80_GROOVE_CALL);
            candidate.directGCode=block.gCode;
            candidate.cache=GetBaseProgramCache().GetGeneration();
        }else{
            if(m_macroStack.empty()||!m_macroStack.back().program)
                return reject("GROOVE_SCOPE",AlarmManager::G80_GROOVE_CALL);
            candidate.grooveFrameId=m_macroStack.back().frameId;
            candidate.cache=m_macroStack.back().program->GetGeneration();
            if(!IsG80GrooveFrameCurrentSameThread(candidate.grooveFrameId,candidate.cache,pc))
                return reject("GROOVE_SOURCE",AlarmManager::G80_GROOVE_CALL);
        }
    }else if(!NCG80::Decode(block,GetBaseProgramCache().TryGetLine(pc)->parsedBlock.duplicateAddressMask,
        candidate.program,syntax))return reject("SYNTAX",G80AlarmDetail::Syntax(syntax));
    // Retire the previous report immediately; a later admission failure cannot
    // expose an older successful measurement as the new request's result.
    // Keep the read-only diagnostic attributed to its originating execution,
    // including admission failures before an RT measurement session exists.
    candidate.run=m_pathCoreLiveBookkeeping.currentRunToken;
    if(!approachEnd) candidate.hmiMeasurementCode=HmiMeasureCodeForBlockSameThread(block,pc);
    if(candidate.hmiMeasurementCode && !grooveProgram)
        candidate.cache=GetBaseProgramCache().GetGeneration();
    m_g80=candidate;
    if(m_mode==NCOperationMode::MDI && m_hmiMeasureAdmission.Owns(GetBaseProgramCache().GetGeneration())){
        const auto& approval=m_hmiMeasureAdmission.request;
        const auto targetW=candidate.hmiMeasurementCode==207?candidate.request.measure.destination:0U;
        // Recheck after queued START and legacy coordinate commands. From
        // here, the native probe lifecycle freezes the validated frame.
        if(!m_hmiMeasureAdmission.Consume(candidate.run) ||
           !HmiMeasure::MatchesModal(approval,CoordSys.GetCoordinateRevisionSameThread(),
               static_cast<std::uint32_t>(CoordSys.GetCurrentWCSGCode()),
               static_cast<std::uint32_t>(CoordSys.activePlane),CoordSys.isInchMode) ||
           approval.gCode!=static_cast<std::uint32_t>(candidate.hmiMeasurementCode) ||
           approval.action!=static_cast<std::uint32_t>(candidate.program.a) ||
           approval.targetW!=targetW || candidate.program.simulation)
            return reject("HMI_MEASURE_CONFIRMATION_CHANGED",AlarmManager::G80_FRAME_CHANGED);
        if(approval.measurementPlane){
            NCArcPlaneAxes selected{};
            if(!TryGetNCArcPlaneAxes(static_cast<int>(approval.measurementPlane),selected))
                return reject("HMI_MEASURE_PLANE",AlarmManager::G80_DIRECTION_FRAME);
            const auto& groove=candidate.request.groove;
            if(groove.enabled && (groove.axis>=3U || !(selected.mask&(1U<<groove.axis))))
                return reject("HMI_GROOVE_AXIS_PLANE",AlarmManager::G80_GROOVE_CALL);
            // Preserve the bound coordinate frame. Only the probe geometry
            // and readback adopt the explicitly chosen plane.
            candidate.hmiMeasurementPlane=static_cast<std::uint8_t>(approval.measurementPlane);
        }
    }
    std::string configError;
    try {
        const char* file=candidate.program.simulation?"EdgeFindSimulationConfig.txt":"EdgeFindConfig.txt";
        G80::ConfigFailure failure{};
        const auto loaded=G80::LoadConfig(GlobalConfig::GetInstance().ParameterDir+file,
            candidate.request.config,configError,failure);
        if (loaded == G80::ConfigLoadStatus::MissingDisabled) return reject("CONFIG_MISSING",AlarmManager::G80_CONFIG_MISSING);
        if (loaded != G80::ConfigLoadStatus::Loaded) {
            PrintG80DiagnosticLine("[G80] event=CONFIG_REJECT file=%s detail=%.160s\n",file,configError.c_str());
            return reject("CONFIG_INVALID",G80AlarmDetail::Config(failure));
        }
        if (!candidate.request.config.enabled) return reject("CONFIG_DISABLED",AlarmManager::G80_CONFIG_DISABLED);
        if (candidate.request.spark.enabled) {
            if (m_mode!=NCOperationMode::MDI || !g_PLC || m_motion.IsRotarySpindleSessionClaimed() ||
                GlobalConfig::GetInstance().systemMode!=SystemMode::EDM_SINKER_MODE)
                return reject("G213_MDI_SINKER_SCOPE",AlarmManager::G_Code_Invalid_parameter);
            auto& spark=candidate.request.spark;
            if (candidate.program.simulation) G213::SimulationProfile(spark);
            else if (!G213::LoadPhysicalProfile(GlobalConfig::GetInstance().ParameterDir+"DischargeEdgeFindConfig.ini",spark))
                return reject("G213_PHYSICAL_PROFILE_DISABLED_OR_INVALID",AlarmManager::G80_CONFIG_DISABLED);
            spark.seekSpeed*=candidate.program.feedPercent/100.0;
            if (!G213::ValidOptions(spark)) return reject("G213_PROFILE_INVALID",AlarmManager::G80_CONFIG_EXCEPTION);
        }
    }catch(...){return reject("CONFIG_READ",AlarmManager::G80_CONFIG_EXCEPTION);}
    if((m_mode!=NCOperationMode::MEMORY&&m_mode!=NCOperationMode::MDI)||m_state!=NCState::RUN||
       Close_System_Com_flag||Homing.IsActive()||IsFeedHoldActive()||
       AlarmManager::GetInstance().HasAlarm()||m_motion.HasPendingSafetyOrRecoveryRequests()||
       m_pathFeed.pending||m_pathArc.pending||m_pathReplay.pending||m_pathHold.armed||m_pathHold.bound||
       m_cncFeed.active||m_cncFeed.selected||m_cncFeed.count||m_gapDryRun.active||m_gapPath.active||m_gapWindow.active||
       m_g76Orbit->active||m_edm94.latched||CoordSys.toolRadiusMode!=40||CoordSys.IsManualFrameEnabled())
        return reject("RUNTIME_OR_G40_SCOPE",AlarmManager::G_Code_Invalid_parameter);
    candidate.run=m_pathCoreLiveBookkeeping.currentRunToken;
    if(!grooveProgram)candidate.cache=GetBaseProgramCache().GetGeneration();
    candidate.owner=m_motion.GetMotionOwnerLease();candidate.epoch=m_motion.GetCurrentExecutionEpoch();
    const MotionOwner expected=m_mode==NCOperationMode::MDI?MotionOwner::MDI:MotionOwner::AUTO;
    if(!candidate.run||!candidate.cache||!candidate.owner.IsValid()||candidate.owner.owner!=expected||
       !candidate.owner.Matches(m_programMotionLease)||!candidate.epoch||
       !m_motion.IsGroupNCDrained()||!m_motion.HasExactExecutionDrainAcknowledgement(candidate.epoch,candidate.owner))
        return reject("EXACT_DRAIN_OR_OWNER",AlarmManager::PATH_EXECUTION_NOT_READY);
    // MDI receives its own immutable run descriptor at the first G80. This
    // does not reinterpret its axis words through the ordinary endpoint path.
    if(!CoordSys.IsTranslationRunBound()&&
       (m_mode!=NCOperationMode::MDI||!CoordSys.BeginTranslationRun(candidate.run,this)))
        return reject("FRAME_BIND",AlarmManager::G80_FRAME_BIND);
    candidate.frame=CoordSys.GetTranslationSnapshot();
    if(!IsNCTranslationSnapshotValid(candidate.frame)||!CoordSys.IsTranslationRunCurrent())
        return reject("FRAME",AlarmManager::G80_FRAME_CHANGED);
    if (candidate.request.spark.enabled) {
        const auto& frame=candidate.frame;
        if (frame.rotationMode!=69 || frame.workMode!=169 || frame.toolLengthMode!=49 ||
            frame.scalingMode!=50 || frame.mirrorMask || frame.polarMode!=15 || frame.axisIdentity.eccentricEnabled)
            return reject("G213_NATIVE_FRAME",AlarmManager::G80_DIRECTION_FRAME);
        for (unsigned i=0U;i<3U;++i)
            if (frame.axisIdentity.exists[i] && frame.axisIdentity.axisType[i]==0U &&
                frame.axisIdentity.address[i]=="XYZ"[i]) candidate.machineMask|=1U<<i;
        if (!(candidate.machineMask & (1U<<candidate.request.spark.axis)))
            return reject("G213_AXIS_ABSENT",AlarmManager::G80_PARTICIPATING_AXIS_ABSENT);
        candidate.request.spark.axisMask=candidate.machineMask;
    }
    for(unsigned i=0;i<6U;++i){
        candidate.request.startMCS[i]=CoordSys.commandedMCS[i];
        if(!std::isfinite(candidate.request.startMCS[i]))return reject("COMMAND_POSITION",AlarmManager::G80_COMMAND_POSITION,i);
    }
    auto& measure=candidate.request.measure;
    const bool measuring=G80Measure::Enabled(measure.kind);
    G80::CoordinateError geometry{};
    const G80::Point6& directionStart=approachEnd?*approachEnd:candidate.request.startMCS;
    if(!measuring&&!G80::ResolveDirection(candidate.frame,directionStart,candidate.program.direction,
        candidate.program.p==1U,candidate.request.direction,geometry))
        return reject("DIRECTION_FRAME",AlarmManager::G80_DIRECTION_FRAME);
    if(measuring){
        using G80Measure::Kind;
        using G80Measure::ElectrodeMode;
        const bool workpieceCheck = measure.kind == Kind::TwoHole || measure.kind == Kind::Height;
        const bool remeasure = measure.kind == Kind::ElectrodeRemeasure;
        const bool calibrating = measure.kind == Kind::Reference || measure.kind == Kind::Electrode || remeasure;
        if(m_motion.IsRotarySpindleSessionClaimed())
            return reject("MEASURE_SPINDLE_RUNNING",AlarmManager::PATH_EXECUTION_NOT_READY);
        if(candidate.program.simulation&&(candidate.request.config.simulationScenario!=0U||
           (measure.kind>=Kind::Angle&&measure.action==G80::SetOriginValue)))
            return reject("MEASURE_SIMULATION_WRITE_OR_SCENE",AlarmManager::G80_MEASURE_SIMULATION);
        measure.plane=candidate.hmiMeasurementPlane
            ? candidate.hmiMeasurementPlane : static_cast<unsigned>(CoordSys.activePlane);
        NCArcPlaneAxes plane{};
        if(!TryGetNCArcPlaneAxes(static_cast<int>(measure.plane),plane))
            return reject("MEASURE_PLANE",AlarmManager::G80_DIRECTION_FRAME);
        if(measure.kind==Kind::Boss&&(measure.axis>=3U||(plane.mask&(1U<<measure.axis))==0U))
            return reject("MEASURE_AXIS_PLANE",AlarmManager::G80_GROOVE_CALL);
        const auto& axes=candidate.frame.axisIdentity;
        for(unsigned i=0U;i<3U;++i)
            if(axes.exists[i]&&axes.axisType[i]==0U&&axes.address[i]=="XYZ"[i])measure.axisMask|=1U<<i;
        if(measure.kind<=Kind::Angle && (measure.axisMask&plane.mask)!=plane.mask)
            return reject("MEASURE_PLANE_AXES",AlarmManager::G80_PARTICIPATING_AXIS_ABSENT);
        if(workpieceCheck && ((measure.axisMask&7U)!=7U || measure.plane!=17U || candidate.frame.toolLengthMode!=49))
            return reject("MEASURE_XY_MACHINE_CLEARANCE_FRAME",AlarmManager::G80_MEASURE_DATUM);
        if(calibrating&&((measure.axisMask&7U)!=7U||candidate.frame.toolLengthMode!=49||
           candidate.frame.rotationMode!=69||candidate.frame.workMode!=169||candidate.frame.polarMode==16||
           candidate.frame.scalingMode==51||candidate.frame.mirrorMask!=0U))
            return reject("MEASURE_NATIVE_CALIBRATION_FRAME",AlarmManager::G80_MEASURE_DATUM);
        if(measure.tool.toolMode==G80Groove::Ball&&!(measure.tool.ballDiameter>0.0)){
            measure.tool.ballDiameter=ConfiguredGrooveBallDiameter();
            if(!(measure.tool.ballDiameter>0.0))return reject("MEASURE_BALL_DIAMETER",AlarmManager::G80_GROOVE_BALL);
        }
        const bool needsC=measure.kind==Kind::Electrode&&
            (measure.electrodeMode==ElectrodeMode::Eccentric||measure.electrodeMode==ElectrodeMode::Orientation);
        const bool hasC=G80Groove::HasElectrodeC(axes);
        if(needsC&&!hasC)return reject("MEASURE_ELECTRODE_C_ABSENT",AlarmManager::G80_PARTICIPATING_AXIS_ABSENT,3);
        if((measure.tool.sameSide||needsC)&&hasC){
            if(axes.eccentricEnabled&&candidate.frame.toolLengthMode!=49)
                return reject("MEASURE_C_WITH_ACTIVE_ECCENTRIC_H",AlarmManager::G80_GROOVE_CLEARANCE);
            measure.axisMask|=1U<<3U;
        }
        if(measure.kind<=Kind::Corner){
            const double first=measure.desiredWork[0],second=measure.desiredWork[1];
            measure.desiredWork={};
            if(measure.kind==Kind::Boss)measure.desiredWork[measure.axis]=first;
            else{measure.desiredWork[plane.u]=first;measure.desiredWork[plane.v]=second;}
            candidate.program.authoredMask=measure.kind==Kind::Boss?1U<<measure.axis:plane.mask;
            candidate.program.presentMask=candidate.program.authoredMask;
        }
        if(measure.kind==Kind::Electrode || remeasure){
            if(candidate.program.simulation){
                measure.datum=candidate.request.startMCS;
                measure.datum[2]-=measure.nominalU;
                measure.datumValid=true;
            }else if(!CoordSys.ReadG80ReferenceDatum(candidate.frame,measure.datum,measure.nominalU))
                return reject("MEASURE_G954_REFERENCE",AlarmManager::G80_MEASURE_DATUM);
            else measure.datumValid=true;
        }
        if (remeasure) {
            if (!candidate.program.simulation && !CoordSys.ReadG80ElectrodeZBaseline(measure.destination, measure.electrodeBaselineZ))
                return reject("MEASURE_H_Z_BASELINE", AlarmManager::G80_MEASURE_DATUM);
            measure.electrodeBaselineValid = true;
        }
        candidate.machineMask=measure.axisMask;
        PrintG80DiagnosticLine("[MEASURE] event=PLAN command=%c%u plane=%u source=%s A=%d axisMask=%u Crequested=%u\n",
            candidate.directGCode?'G':'O',candidate.directGCode?static_cast<unsigned>(candidate.directGCode):G80Measure::Number(measure.kind),
            measure.plane,candidate.program.simulation?"SIM":"PHYSICAL",measure.action,
            measure.axisMask,measure.tool.sameSide?1U:0U);
    }
    auto& groove=candidate.request.groove;
    if(groove.enabled){
        if(m_motion.IsRotarySpindleSessionClaimed())
            return reject("GROOVE_SPINDLE_RUNNING",AlarmManager::PATH_EXECUTION_NOT_READY);
        if(groove.toolMode==G80Groove::Ball&&!(groove.ballDiameter>0.0)){
            groove.ballDiameter=ConfiguredGrooveBallDiameter();
            if(!(groove.ballDiameter>0.0))return reject("GROOVE_BALL_DIAMETER",AlarmManager::G80_GROOVE_BALL);
        }
        if(candidate.program.simulation&&candidate.request.config.simulationScenario!=0U)
            return reject("GROOVE_SIMULATION_SCENARIO",AlarmManager::G80_GROOVE_CALL);
        const auto& id=candidate.frame.axisIdentity;
        const auto& d=candidate.request.direction;
        groove.sameSide=groove.sameSide&&G80Groove::HasElectrodeC(id)&&G80Groove::IsLateralDirection(d);
        if(d[3]!=0.0||d[4]!=0.0||d[5]!=0.0)return reject("GROOVE_LINEAR_DIRECTION",AlarmManager::G80_DIRECTION_FRAME);
        if(groove.sameSide&&id.eccentricEnabled&&candidate.frame.toolLengthMode!=49)
            return reject("GROOVE_C_WITH_ACTIVE_ECCENTRIC_H",AlarmManager::G80_GROOVE_CLEARANCE);
        PrintG80DiagnosticLine("[GROOVE] event=PLAN Crequested=%u Cindex=%u axis=%u followWork=%u R=%.9f D=%.9f H=%.9f A=%d\n",
            grooveOptions->sameSide?1U:0U,groove.sameSide?1U:0U,groove.axis,groove.mechanical?0U:1U,
            groove.nominalWidth,groove.depth,groove.indexClearance,candidate.program.a);
    }
    for(unsigned i=0;i<6U;++i)if(candidate.request.direction[i]!=0.0)candidate.machineMask|=1U<<i;
    if(groove.enabled){
        if(groove.depth>0.0||(groove.sameSide&&groove.indexClearance>0.0))candidate.machineMask|=1U<<2U;
        if(groove.sameSide)candidate.machineMask|=1U<<3U;
    }
    for(unsigned i=0;i<6U;++i){
        const auto& axis=m_motion.GetAxisContext(static_cast<int>(i));
        candidate.request.travelMin[i]=-(std::numeric_limits<double>::max)();
        candidate.request.travelMax[i]=(std::numeric_limits<double>::max)();
        if(!axis.isExist){
            if((candidate.machineMask&(1U<<i))||
               (approachEnd&&(*approachEnd)[i]!=candidate.request.startMCS[i]))
                return reject("PARTICIPATING_AXIS_ABSENT",AlarmManager::G80_PARTICIPATING_AXIS_ABSENT,i);
            candidate.request.velocityCapsNative[i]=candidate.request.accelerationCapsNative[i]=
                candidate.request.decelerationCapsNative[i]=1.0;
            continue;
        }
        const double ppu=axis.resolution_PPR/axis.finalLead;
        const double velocity=axis.maxVel_PPS/ppu;
        if(axis.axisIndex!=static_cast<int>(i)||!std::isfinite(ppu)||ppu<=0.0||
           !std::isfinite(velocity)||velocity<=0.0)
            return reject("AXIS_CAPS",AlarmManager::G80_AXIS_CAPS,i);
        candidate.request.velocityCapsNative[i]=velocity;
        if(groove.enabled||measuring||candidate.request.spark.enabled){
            const double configSpeed=i<3U?candidate.request.config.fastSpeedMmMin:candidate.request.config.fastSpeedDegMin;
            candidate.request.rapidVelocityNative[i]=(std::min)(velocity,configSpeed/60.0);
        }
        // The G80 parameter file owns this parent's ramps. The installed native
        // velocity limit remains authoritative; ordinary G00 ramp settings do not.
        if(!G80::BuildNativeRampCaps(candidate.request.config,velocity,
            candidate.request.accelerationCapsNative[i],candidate.request.decelerationCapsNative[i]))
            return reject("G80_RAMP_CAPS",AlarmManager::G80_RAMP_CAPS,i);
        const bool enabled[3]={axis.travelLimit1Enable&&CoordSys.IsProgrammableTravelLimitEnabled(),axis.travelLimit2Enable,axis.travelLimit3Enable};
        const double low[3]={axis.travelLimit1Negative_unit,axis.travelLimit2Negative_unit,axis.travelLimit3Negative_unit};
        const double high[3]={axis.travelLimit1Positive_unit,axis.travelLimit2Positive_unit,axis.travelLimit3Positive_unit};
        for(unsigned n=0;n<3U;++n)if(enabled[n]){
            if(!std::isfinite(low[n])||!std::isfinite(high[n])||low[n]>high[n])return reject("TRAVEL_CONFIG",AlarmManager::G80_TRAVEL_CONFIG,i);
            candidate.request.travelMask|=1U<<i;
            candidate.request.travelMin[i]=(std::max)(candidate.request.travelMin[i],low[n]);
            candidate.request.travelMax[i]=(std::min)(candidate.request.travelMax[i],high[n]);
        }
        if(candidate.request.travelMin[i]>candidate.request.travelMax[i]||
           !CoordSys.IsTargetWithinSoftwareTravelLimit(axis,candidate.request.startMCS[i]))
            return reject("START_TRAVEL",AlarmManager::PROGRAMMED_OVER_TRAVEL,i);
    }
    candidate.request.slowPercent=candidate.program.feedPercent;
    candidate.request.inputSource=candidate.program.simulation?1U:0U;
    candidate.request.fastFirst=candidate.program.j==1U;candidate.request.finalRetreat=candidate.program.k==1U;
    if(approachEnd){
        if(!std::isfinite(rapidOverride)||rapidOverride<=0.0||rapidOverride>1.0)
            return reject("RAPID_PERCENT",AlarmManager::G80_RAPID_OVERRIDE);
        candidate.request.hasApproach=true;candidate.request.approachEndMCS=*approachEnd;
        for(unsigned i=0;i<6U;++i)candidate.request.rapidVelocityNative[i]=candidate.request.velocityCapsNative[i]*rapidOverride;
    }
    if(m_g80NextSession==0ULL||m_g80NextSession==(std::numeric_limits<std::uint64_t>::max)())
        return reject("SESSION_EXHAUSTED",AlarmManager::G80_SESSION_EXHAUSTED);
    // The complete authored row and frozen config/direction are now valid.
    if(!CoordSys.FreezeTranslationRun()||!SameNCTranslationSnapshot(candidate.frame,CoordSys.GetTranslationSnapshot()))
        return reject("FRAME_FREEZE",AlarmManager::G80_FRAME_FREEZE);
    if(!m_motion.MatchesNCTranslation(candidate.frame)&&!m_motion.PublishNCTranslation(candidate.frame))
        return reject("FRAME_PUBLISH",AlarmManager::G80_FRAME_PUBLISH);
    for(unsigned i=0;i<8U;++i){
        const auto& axis=m_motion.GetAxisContext(static_cast<int>(i));auto& captured=m_fixedTranslationTravel[i];
        captured.minimum[0]=axis.travelLimit1Negative_unit;captured.minimum[1]=axis.travelLimit2Negative_unit;captured.minimum[2]=axis.travelLimit3Negative_unit;
        captured.maximum[0]=axis.travelLimit1Positive_unit;captured.maximum[1]=axis.travelLimit2Positive_unit;captured.maximum[2]=axis.travelLimit3Positive_unit;
        captured.enabled[0]=axis.travelLimit1Enable;captured.enabled[1]=axis.travelLimit2Enable;captured.enabled[2]=axis.travelLimit3Enable;
        captured.homed=axis.isHomed;captured.positionalRotary=axis.isExist&&axis.axisType==AxisType::ROTARY;
        captured.shortestPath=axis.useShortestPath;captured.rotaryModulo=axis.rotaryModulo;captured.maximumVelocity=axis.maxVel_PPS;
        captured.accelerationTime=axis.G00_acc_time;captured.decelerationTime=axis.G00_dec_time;captured.stopDecelerationTime=axis.Stop_dec_time;
    }
    m_fixedTranslationTravelGeneration=candidate.frame.generation;
    candidate.session=m_g80NextSession++;candidate.request.session=candidate.session;
    candidate.measurementFrame=candidate.frame;
    candidate.sourcePC=pc;candidate.sourceLine=line;candidate.request.sourceLine=line;candidate.staged=true;
    candidate.feedback.session=candidate.session;candidate.feedback.targetCount=candidate.request.config.slowTouches;
    m_g80=candidate;PublishG80SameThread();
    PrintG80DiagnosticLine("[G80] build=EDM279 event=PROFILE session=%llu source=%s accelerationSeconds=%.9f decelerationSeconds=%.9f scope=G80_PARENT frozen=1 G00RampShared=0\n",
        static_cast<unsigned long long>(candidate.session),candidate.program.simulation?"SIM":"PHYSICAL",
        candidate.request.config.accelerationSeconds,candidate.request.config.decelerationSeconds);
    return true;
}

WaitConditionFunc NCManager::StartG80GrooveSameThread(const NCBlock& block)
{
    if(IsPositioningDryRunActive())return nullptr;
    const int pc=GetActiveDispatchPC();
    NCG80::Program program{};
    G80Groove::Options options{};
    G80Measure::Options measure{};
    G213::Options spark{};
    const NCProgramCacheLine* source=nullptr;
    bool decoded=false;
    if(NCG80Direct::IsCode(block.gCode)){
        source=GetBaseProgramCache().TryGetLine(pc);
        decoded=source&&CheckGrooveRowSameThread(block,pc,source->sourceLineNumber)&&
            (block.gCode==213 ? NCG80Direct::DecodeSpark(block,program,spark) :
                NCG80Direct::Decode(block,program,options,measure));
    }else if(!m_macroStack.empty()&&m_macroStack.back().program){
        const auto& macro=m_macroStack.back();
        source=macro.program->TryGetLine(pc);
        const bool groove=macro.grooveCall.val('P')==5000.0;
        decoded=source&&IsG80GrooveFrameCurrentSameThread(macro.frameId,macro.program->GetGeneration(),pc)&&
            (groove?NCG80Groove::DecodeCall(macro.grooveCall,program,options):
                NCG80Measure::DecodeCall(macro.grooveCall,program,measure));
    }
    if(!decoded){
        if(!AlarmManager::GetInstance().HasAlarm())
            AlarmManager::GetInstance().Trigger(AlarmManager::G80_GROOVE_CALL,source?source->sourceLineNumber:0);
        m_state=NCState::ALARM;
        return nullptr;
    }
    if(!StageG80SameThread(block,pc,source->sourceLineNumber,nullptr,1.0,&program,
        options.enabled?&options:nullptr,G80Measure::Enabled(measure.kind)?&measure:nullptr,
        spark.enabled?&spark:nullptr))return nullptr;
    return StartG80SameThread(block);
}

bool NCManager::PrepareG80TranslationSameThread(const NCBlock& block)
{
    const int pc=GetActiveDispatchPC();const auto* source=GetBaseProgramCache().TryGetLine(pc);
    if(IsG80CompoundContinuationSameThread(block,pc,source?source->sourceLineNumber:0))return true;
    return StageG80SameThread(block,pc,source?source->sourceLineNumber:0);
}

WaitConditionFunc NCManager::StartG80SameThread(const NCBlock& block)
{
    if (IsPositioningDryRunActive()) return nullptr;
    if(m_g80.active&&IsG80CompoundContinuationSameThread(block,GetActiveDispatchPC(),m_g80.sourceLine)){
        m_g80.claimed=true;return &NCManager::WaitG80Callback;
    }
    if(!m_g80.staged&&!PrepareG80TranslationSameThread(block))return nullptr;
    auto& s=m_g80;
    if(!m_motion.TryG80Move(s.request,s.frame,s.epoch,s.owner,s.sourcePC,s.identity)){
        s.ncFault=NCRuntime;s.success=false;s.staged=false;s.alarmCode=AlarmManager::G80_SUBMISSION;PublishG80SameThread();
        AlarmManager::GetInstance().Trigger(s.alarmCode,s.sourceLine);m_state=NCState::ALARM;return nullptr;
    }
    s.submitted=s.active=s.claimed=true;s.staged=false;
    PublishG80SameThread();return &NCManager::WaitG80Callback;
}

bool NCManager::IsG80CompoundContinuationSameThread(const NCBlock& block,int pc,int line) const noexcept
{
    const auto& s=m_g80;
    if(!s.active||!s.compound||s.claimed||m_mode!=NCOperationMode::MEMORY||m_isSingleBlockEnabled||
       pc!=s.sourcePC||(line&&line!=s.sourceLine)||GetBaseProgramCache().GetGeneration()!=s.cache||
       m_pathCoreLiveBookkeeping.currentRunToken!=s.run||!m_macroStack.empty()||m_isG66Active||
       !s.owner.Matches(m_motion.GetMotionOwnerLease())||m_motion.GetCurrentExecutionEpoch()!=s.epoch||
       !SameNCTranslationSnapshot(s.frame,CoordSys.GetTranslationSnapshot()))return false;
    const auto* source=GetBaseProgramCache().TryGetLine(pc);NCG80::Program p{};NCG80::Error error{};
    if(!source||!NCG80::Decode(block,source->parsedBlock.duplicateAddressMask,p,error))return false;
    return p.direction==s.program.direction&&p.presentMask==s.program.presentMask&&p.p==s.program.p&&
        p.j==s.program.j&&p.k==s.program.k&&p.a==s.program.a&&p.l==s.program.l&&p.feedPercent==s.program.feedPercent&&
        p.simulation==s.program.simulation;
}

bool NCManager::IsG80ApproachCandidateSameThread(const NCParsedBlock& rapid,int pc) const noexcept
{
    if (IsPositioningDryRunActive()) return false;
    if(m_mode!=NCOperationMode::MEMORY||m_isSingleBlockEnabled||!m_macroStack.empty()||m_isG66Active)return false;
    NCBlock endpoint{};if(!LiteralRapid(rapid,endpoint))return false;
    const auto* next=GetBaseProgramCache().TryGetLine(pc+1);NCBlock edge{};
    return next&&LiteralG80(*next,edge);
}

bool NCManager::IsG80ApproachMotionSameThread(const NCBlock& rapid) const noexcept
{
    const int pc=GetActiveDispatchPC();const auto* current=GetBaseProgramCache().TryGetLine(pc);
    NCBlock literal{};
    if(!current||!IsG80ApproachCandidateSameThread(current->parsedBlock,pc)||
       !LiteralRapid(current->parsedBlock,literal)||rapid.isEmpty||rapid.isGoto||rapid.isBlockSkip||
       !rapid.hasG||rapid.gCount!=1||rapid.gCode!=0||rapid.gCodes[0]!=0||rapid.mCount)return false;
    for(char c='A';c<='Z';++c)
        if(rapid.has(c)!=literal.has(c)||(rapid.has(c)&&rapid.val(c)!=literal.val(c)))return false;
    // This exception belongs only to the same installed native G80 axes.
    const auto frame=CoordSys.GetTranslationSnapshot();
    if(!IsNCTranslationSnapshotValid(frame)||frame.cutterMode!=40||CoordSys.IsManualFrameEnabled()||
       (frame.axisIdentity.eccentricEnabled&&frame.toolLengthMode!=49))return false;
    for(unsigned i=0;i<8U;++i)if(frame.axisIdentity.exists[i]){
        if(i>=6U||frame.axisIdentity.address[i]!="XYZCUV"[i]||m_axisNames[i]!="XYZCUV"[i]||
           frame.axisIdentity.nativeUnit[i]!=(i<3U?1U:2U))return false;
    }
    return true;
}

bool NCManager::TryStartG80ApproachSameThread(const NCBlock& rapid,const double* target,
    const bool* programmed,double overrideRatio,bool& handled)
{
    handled=false;
    if(!target||!programmed||m_g80.active||!IsG80ApproachMotionSameThread(rapid))return false;
    // FIX1: a selected pair owns this rapid. Failure may not fall through to
    // the legacy G00 lane after its frame was admitted for the G80 parent.
    handled=true;
    const auto reject=[this](const char* reason,int alarm) noexcept {
        PrintG80DiagnosticLine("[G80] build=EDM279 event=APPROACH_REJECT reason=%s beforeSubmit=1\n",reason);
        AlarmManager::GetInstance().Trigger(alarm);ChangeState(NCState::ALARM);return false;
    };
    if(!CoordSys.IsTranslationRunFrozen()||m_motion.GetQueueSize()!=0U||!m_motion.IsGroupNCDrained()||
       !m_motion.HasExactExecutionDrainAcknowledgement(m_motion.GetCurrentExecutionEpoch(),m_programMotionLease))
        return reject("FRAME_OR_EXACT_DRAIN",AlarmManager::PATH_EXECUTION_NOT_READY);
    const int pc=GetActiveDispatchPC();
    const auto* next=GetBaseProgramCache().TryGetLine(pc+1);NCBlock edge{};
    if(!next||!LiteralG80(*next,edge))return reject("SOURCE_CHANGED",AlarmManager::G_Code_Invalid_parameter);
    for(unsigned i=6U;i<8U;++i)if(programmed[i])return reject("AXIS_SCOPE",AlarmManager::G_Code_Invalid_parameter);
    G80::Point6 endpoint{};
    for(unsigned i=0;i<6U;++i)endpoint[i]=programmed[i]?target[i]:CoordSys.commandedMCS[i];
    if(!StageG80SameThread(edge,pc+1,next->sourceLineNumber,&endpoint,overrideRatio)){
        handled=true;return false;
    }
    auto& s=m_g80;s.compound=true;s.approachPC=pc;s.claimed=false;
    if(!m_motion.TryG80Move(s.request,s.frame,s.epoch,s.owner,pc,s.identity)){
        s.ncFault=NCRuntime;s.staged=false;s.alarmCode=AlarmManager::G80_PAIR_SUBMISSION;PublishG80SameThread();handled=true;
        AlarmManager::GetInstance().Trigger(s.alarmCode,next->sourceLineNumber);
        m_state=NCState::ALARM;return false;
    }
    // This is the queued nominal tail. Actual completion replaces it with the
    // measured stop/retreat endpoint before the next ordinary motion may run.
    for(unsigned i=0;i<6U;++i)CoordSys.commandedMCS[i]=endpoint[i];
    s.active=s.submitted=true;s.staged=false;handled=true;PublishG80SameThread();
    PrintG80DiagnosticLine("[G80] build=EDM279 event=APPROACH_ACCEPT session=%llu rapidPC=%d edgePC=%d mode=%d source=%s oneParent=1\n",
        static_cast<unsigned long long>(s.session),pc,s.sourcePC,s.frame.distanceMode,
        s.program.simulation?"SIM":"PHYSICAL");
    return true;
}

void NCManager::PublishG80SameThread() noexcept
{
    // Every publication is a whole image. Sequence stays exactly representable
    // in a macro double; wrapping reuses 1 only after invalidating the end marker.
    constexpr std::uint64_t lastExact=9007199254740991ULL;
    m_g80Publication=m_g80Publication>=lastExact?1ULL:m_g80Publication+1ULL;
    auto& s=m_g80;
    NCG80::Extension extension{};
    extension.source=s.reportSource;extension.simScenario=s.simScenario;
    extension.held=s.feedback.held;extension.inputSequence=s.inputSequence;
    extension.simProjectedDistance=s.simProjectedDistance;extension.simPlaneDistance=s.simPlaneDistance;
    const auto& frame=s.measurementFrame;
    extension.frameGeneration=frame.generation;extension.frameRevision=frame.revision;
    extension.wcsCode=frame.wcsCode;extension.rotationMode=frame.rotationMode;
    extension.workMode=frame.workMode;extension.toolLengthMode=frame.toolLengthMode;
    extension.hCode=frame.toolHCode;extension.rotationAngle=frame.rotationAngleDeg;
    // Statistics are computed only after all slow contacts. A failed spread
    // check may still retain valid statistics; merely slowCount>0 cannot.
    if(s.feedback.statisticsValid){
        G80::CoordinateError error{};G80::CoordinateViews actual{},commanded{};
        if(FinitePoint(s.feedback.meanMCS))extension.coordinateValidMask|=NCG80::ActualMeanMachine;
        if(G80::BuildCoordinateViews(frame,s.feedback.meanMCS,actual,error)){
            s.meanWCS=actual.work;
            extension.coordinateValidMask|=NCG80::ActualMeanWork|NCG80::RotationRemoved|NCG80::ToolRemoved|NCG80::BothRemoved;
            extension.rotationRemovedMCS=actual.frameRotationRemovedMachine;
            extension.toolRemovedMCS=actual.toolOffsetRemovedMachine;
            extension.bothRemovedMCS=actual.frameRotationAndToolOffsetRemovedMachine;
        }
        extension.meanCommandedMCS=s.feedback.meanCommandedMCS;
        if(FinitePoint(s.feedback.meanCommandedMCS))extension.coordinateValidMask|=NCG80::CommandedMeanMachine;
        if(G80::BuildCoordinateViews(frame,s.feedback.meanCommandedMCS,commanded,error)){
            extension.meanCommandedWCS=commanded.work;extension.coordinateValidMask|=NCG80::CommandedMeanWork;
        }
    }
    const auto image=NCG80::BuildResults(s.program,s.feedback,s.meanWCS,s.machineMask,
        static_cast<unsigned>(s.feedback.phase),s.feedback.fault!=G80::Fault::None?
            static_cast<unsigned>(s.feedback.fault):s.ncFault,
        s.success,s.voltage,m_g80Publication,s.session,s.runtimeFault,s.alarmCode,s.active,extension);
    NCG80::Results complete=image;NCG80::SetMachineDirection(complete,s.request.direction);
    const bool outOfTolerance = s.alarmCode == AlarmManager::G80_MEASURE_TOLERANCE;
    NCG80::SetMeasurementResults(complete,s.request.measure,s.measureResult,s.success,s.originCommitted,outOfTolerance);
    if (s.success || outOfTolerance)
        NCG80::SetQualityResults(complete,G80Measure::CheckQuality(s.request.groove,s.feedback.grooveWidthMm,
            s.request.measure,s.measureResult));
    if(s.directGCode)complete[716U-NCG80::ResultFirst]=static_cast<double>(s.directGCode);
    if (s.request.spark.enabled) {
        complete[756U-NCG80::ResultFirst]=static_cast<unsigned>(s.sparkStatus.stage);
        complete[757U-NCG80::ResultFirst]=s.request.spark.axis+1U;
        complete[758U-NCG80::ResultFirst]=s.active&&s.sparkStatus.stable?1.0:0.0;
        complete[759U-NCG80::ResultFirst]=s.active&&s.sparkStatus.canSetOrigin?1.0:0.0;
        complete[856U-NCG80::ResultFirst]=s.sparkStatus.filteredV;
        complete[857U-NCG80::ResultFirst]=s.active&&!s.originCommitted?s.sparkOriginMask:0.0;
        complete[796U-NCG80::ResultFirst]=s.originCommitted?1.0:0.0;
    }
    NCG80::PublishImage(complete,[this](int index,double value) noexcept {MacroSys.SetSysVar(index,value);});
    SyncG80ActiveToPLCSameThread();
}

bool NCManager::IsG80SessionSourceCurrentSameThread() const noexcept
{
    const auto& s=m_g80;
    if(s.grooveFrameId!=NC_PROGRAM_FRAME_ID_INVALID)
        return IsG80GrooveFrameCurrentSameThread(s.grooveFrameId,s.cache,s.sourcePC);
    return GetBaseProgramCache().GetGeneration()==s.cache&&
        (s.directGCode==0||(m_macroStack.empty()&&!m_isG66Active&&GetActiveDispatchPC()==s.sourcePC));
}

bool NCManager::GetG213ManualScope(std::uint64_t& session,unsigned& lockedAxis,bool& manualReady,
    bool& simulation) const noexcept
{
    const auto& s=m_g80;
    if (!s.active || !s.request.spark.enabled) return false;
    session=s.session;
    lockedAxis=s.request.spark.axis;
    simulation=s.program.simulation;
    manualReady=s.sparkStatus.stable && !s.sparkFinishRequested && m_state==NCState::RUN &&
        !IsFeedHoldActive() && !AlarmManager::GetInstance().HasAlarm();
    return true;
}

bool NCManager::SubmitG213ManualIntent(std::uint64_t session,const G80::Point6& jog,const G80::Point6& mpg,
    bool manualValid,bool neutral) noexcept
{
    auto& s=m_g80;
    if (!s.active || session!=s.session || !s.request.spark.enabled || !g_PLC ||
        m_mode!=NCOperationMode::MDI || m_state!=NCState::RUN || IsFeedHoldActive() ||
        AlarmManager::GetInstance().HasAlarm() || m_motion.HasPendingSafetyOrRecoveryRequests()) return false;
    MotionG80Feedback observed{};
    if (!m_motion.ReadG80Feedback(observed) || !observed.sparkEnabled || !observed.started || observed.terminal ||
        observed.session!=session || !observed.identity.Matches(s.identity) || !observed.cycle.tick ||
        s.sparkIntentSequence==(std::numeric_limits<std::uint64_t>::max)()) return false;

    G213::Intent intent{};
    intent.session=session;
    intent.tick=observed.cycle.tick;
    intent.sequence=s.sparkIntentSequence+1ULL;
    if (s.program.simulation) {
        intent.permit=g_PLC->Get_C(NCPLC::C::SERVO_READY);
        intent.powerOff=true;
    } else {
        if (!g_PLC->ReadG213HardwareFeedback(intent.permit,intent.powerOn,intent.powerOff)) intent.permit=false;
    }
    const bool finish=g_PLC->Get_C(NCPLC::C::SPARK_EDGE_FINISH);
    if (!finish) s.sparkFinishReleased=true;
    if (finish && s.sparkFinishReleased) s.sparkFinishRequested=true;
    intent.finish=s.sparkFinishRequested;
    intent.manualValid=manualValid && !intent.finish && intent.permit;
    intent.manualNeutral=neutral && !intent.finish;
    if (intent.manualValid) {
        intent.jog=jog;
        intent.mpg=mpg;
        const unsigned axis=s.request.spark.axis;
        intent.jog[axis]=intent.mpg[axis]=0.0;
    }
    s.sparkManualNeutral=neutral && intent.permit && !intent.finish;
    if (!m_motion.SubmitG213Intent(intent)) {
        s.sparkManualNeutral=false;
        return false;
    }
    s.sparkIntentSequence=intent.sequence;
    return true;
}

bool NCManager::StageG213OriginSameThread(int axis,double desiredWCS,bool save,bool& handled) noexcept
{
    auto& s=m_g80;
    handled=s.active && s.request.spark.enabled;
    if (!handled) return false;
    if (axis<0 || axis>=3 || !std::isfinite(desiredWCS) ||
        !(s.request.spark.axisMask&(1U<<static_cast<unsigned>(axis))) || s.sparkFinishRequested ||
        !s.sparkManualNeutral || m_state!=NCState::RUN || !IsG80ActiveSameThread()) return false;

    MotionG80Feedback observed{};
    if (!m_motion.ReadG213StableFeedback(s.session,observed) || !observed.identity.Matches(s.identity)) return false;
    auto captured=s.sparkOriginPose;
    auto values=s.sparkOriginValue;
    const auto mask=s.sparkOriginMask|(1U<<static_cast<unsigned>(axis));
    captured[axis]=observed.spark.stableMCS[axis];
    values[axis]=desiredWCS;
    NCTranslationSnapshot candidate{};
    G80::Point6 before{},desired{};
    if (!CoordSys.PrepareG80OriginTransition(captured,mask,G80::SetOriginValue,values,candidate,before,desired) ||
        !CoordSys.SetG213OriginPreview(s.frame,candidate)) return false;
    s.sparkOriginPose=captured;
    s.sparkOriginValue=values;
    s.sparkOriginMask=mask;
    s.originCandidate=candidate;
    s.originPrepared=true;
    s.sparkSaveRequested=s.sparkSaveRequested || save;
    PrintG80DiagnosticLine("[G213] event=ORIGIN_STAGED session=%llu tick=%llu axis=%d mcs=%.9f desired=%.9f\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(observed.spark.tick),axis,
        captured[axis],desiredWCS);
    return true;
}

bool NCManager::StageG213OriginSaveSameThread(bool& handled) noexcept
{
    auto& s=m_g80;
    handled=s.active && s.request.spark.enabled;
    if (!handled || s.program.simulation || !s.sparkOriginMask || !s.originPrepared || s.sparkFinishRequested ||
        m_state!=NCState::RUN || !IsG80ActiveSameThread()) return false;
    s.sparkSaveRequested=true;
    PrintG80DiagnosticLine("[G213] event=ORIGIN_SAVE_PENDING session=%llu mask=%u\n",
        static_cast<unsigned long long>(s.session),s.sparkOriginMask);
    return true;
}

bool NCManager::IsG80ActiveSameThread() const noexcept
{
    const auto& s=m_g80;const auto state=m_state.load(std::memory_order_acquire);
    if(!s.active||!s.submitted||!s.session||s.success||s.ncFault||s.runtimeFault||
       s.feedback.fault!=G80::Fault::None||(state!=NCState::RUN&&state!=NCState::HOLD)||
       Close_System_Com_flag||AlarmManager::GetInstance().HasAlarm())return false;
    const auto expected=s.owner.owner==MotionOwner::MDI?NCOperationMode::MDI:NCOperationMode::MEMORY;
    return m_mode==expected&&(s.owner.owner==MotionOwner::AUTO||s.owner.owner==MotionOwner::MDI)&&
        s.owner.IsValid()&&m_motion.IsMotionOwnerLeaseCurrent(s.owner)&&
        m_motion.GetCurrentExecutionEpoch()==s.epoch&&
        IsG80SessionSourceCurrentSameThread()&&m_pathCoreLiveBookkeeping.currentRunToken==s.run&&
        SameNCTranslationSnapshot(s.frame,CoordSys.GetTranslationSnapshot());
}

void NCManager::CancelG80SameThread(const char* reason) noexcept
{
    if(!m_g80.active&&!m_g80.staged)return;
    auto& s=m_g80;
    if (s.request.spark.enabled) {
        CoordSys.ClearG213OriginPreview();
        ForceEDMPLCOutputsOffSameThread("G213_CANCEL");
    }
    // Copy the reason into fixed session storage: callers may supply transient text.
    const char* text=reason&&*reason?reason:"UNSPECIFIED";
    unsigned n=0U;
    for(;n+1U<sizeof(s.cancelReason)&&text[n];++n){
        const unsigned char c=static_cast<unsigned char>(text[n]);
        s.cancelReason[n]=(c>=33U&&c<=126U)?static_cast<char>(c):'_';
    }
    s.cancelReason[n]='\0';
    const auto previousTick=s.feedback.tick;const auto previousPhase=s.feedback.phase;
    const auto previousSlow=s.feedback.slowCount;const bool previousHeld=s.feedback.held;
    m_g80.active=m_g80.staged=false;m_g80.success=false;
    if(!m_g80.ncFault)m_g80.ncFault=NCCancelled;
    m_g80.feedback.phase=G80::Phase::Fault;
    if(m_g80.feedback.fault==G80::Fault::None)m_g80.feedback.fault=G80::Fault::Cancelled;
    PublishG80SameThread(); // Reset's existing safety transaction stops RT.
    // Cancellation and its S206 OFF publication precede all diagnostic formatting.
    PrintG80DiagnosticLine("[G80] build=EDM279 event=CANCEL session=%llu reason=%s tick=%llu phaseBefore=%s slowCount=%u heldBefore=%u nc=%u S206Requested=0\n",
        static_cast<unsigned long long>(s.session),s.cancelReason,static_cast<unsigned long long>(previousTick),
        G80PhaseName(previousPhase),previousSlow,previousHeld?1U:0U,
        static_cast<unsigned>(m_state.load(std::memory_order_acquire)));
}

void NCManager::ServiceG80SameThread()
{
    auto& s=m_g80;if(!s.active)return;
    const auto state=m_state.load(std::memory_order_acquire);
    if(state!=NCState::RUN&&state!=NCState::HOLD){CancelG80SameThread("STATE");return;}
    if(m_mode!=(s.owner.owner==MotionOwner::MDI?NCOperationMode::MDI:NCOperationMode::MEMORY)||
       !IsG80SessionSourceCurrentSameThread()||m_pathCoreLiveBookkeeping.currentRunToken!=s.run||
       !m_motion.IsMotionOwnerLeaseCurrent(s.owner)||m_motion.GetCurrentExecutionEpoch()!=s.epoch||
       !SameNCTranslationSnapshot(s.frame,CoordSys.GetTranslationSnapshot())){
        s.ncFault=NCFrame;s.success=false;s.alarmCode=AlarmManager::G80_FRAME_CHANGED;
        MotionG80Feedback terminal{};
        int axisIndex=-1;
        if(m_motion.ReadG80Feedback(terminal)&&terminal.terminal&&terminal.session==s.session&&
            terminal.identity.Matches(s.identity)&&terminal.alarmCode) {
            s.alarmCode=terminal.alarmCode;axisIndex=terminal.alarmAxis;
        }
        PublishG80SameThread();
        if(!terminal.ReportedAlarmFor(s.session,s.identity,s.owner,s.alarmCode))
            AlarmManager::GetInstance().Trigger(s.alarmCode,s.sourceLine,axisIndex);
        m_state=NCState::ALARM;CancelG80SameThread("FRAME");return;
    }
    MotionG80Feedback observed{};
    if(m_motion.ReadG80Feedback(observed)&&observed.session==s.session&&observed.identity.Matches(s.identity)){
        const bool changed=observed.cycle.tick!=s.feedback.tick||observed.terminal;
        s.feedback=observed.cycle;s.voltage=observed.voltageV;s.runtimeFault=observed.runtimeFault;
        if (s.request.spark.enabled && observed.sparkEnabled) {
            if (s.sparkStatus.stage!=observed.spark.stage || s.sparkStatus.stable!=observed.spark.stable)
                PrintG80DiagnosticLine("[G213] event=STAGE session=%llu stage=%u stable=%u powerRequest=%u rawV=%.6f filteredV=%.6f\n",
                    static_cast<unsigned long long>(s.session),static_cast<unsigned>(observed.spark.stage),
                    observed.spark.stable?1U:0U,observed.spark.requestPower?1U:0U,observed.voltageV,observed.spark.filteredV);
            s.sparkStatus=observed.spark;
        }
        if(observed.terminal&&observed.completed)s.measureResult=observed.measurement;
        s.reportSource=observed.source;s.simScenario=observed.simScenario;
        s.inputSequence=observed.inputSequence;s.simProjectedDistance=observed.simProjectedDistance;
        s.simPlaneDistance=observed.simPlaneDistance;
        G80::CoordinateError error{};G80::Point6 mean{};
        if(s.feedback.statisticsValid&&G80::MachineToWork(s.measurementFrame,s.feedback.meanMCS,mean,error))s.meanWCS=mean;
        if(observed.runtimeFault||s.feedback.fault!=G80::Fault::None){
            if (s.request.spark.enabled) {
                CoordSys.ClearG213OriginPreview();
                ForceEDMPLCOutputsOffSameThread("G213_RUNTIME_FAULT");
            }
            s.ncFault=s.feedback.fault==G80::Fault::None?NCRuntime:0U;s.success=false;
            if(observed.alarmCode) s.alarmCode=observed.alarmCode;
            else if(s.feedback.fault!=G80::Fault::None) s.alarmCode=G80AlarmDetail::Cycle(s.feedback);
            else s.alarmCode=AlarmForRuntime(observed.runtimeFault);
            s.active=false;PublishG80SameThread();
            if(!observed.ReportedAlarmFor(s.session,s.identity,s.owner,s.alarmCode))
                AlarmManager::GetInstance().Trigger(s.alarmCode,s.sourceLine,observed.alarmAxis);
            m_state=NCState::ALARM;
            // Active was cleared and the alarm/S206 publication completed first.
            // This terminal branch executes once for the admitted NC session.
            PrintG80DiagnosticLine("[G80] build=EDM279 event=FAULT session=%llu tick=%llu phase=%s cycleFault=%u runtimeFault=%u alarmCode=%u source=%u inputSequence=%llu slowCount=%u originCommitted=%u faultSite=RUNTIME actualPoseValid=UNPROVED\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.feedback.tick),
                G80PhaseName(s.feedback.phase),static_cast<unsigned>(s.feedback.fault),s.runtimeFault,s.alarmCode,
                s.reportSource,static_cast<unsigned long long>(s.inputSequence),s.feedback.slowCount,s.originCommitted?1U:0U);
            LogG80FeedbackSameThread(observed);return;
        }
        if(changed&&(observed.terminal||s.feedback.tick-s.lastPublishedTick>=40ULL)){
            s.lastPublishedTick=s.feedback.tick;PublishG80SameThread();
        }
        LogG80FeedbackSameThread(observed);
    }
}

bool NCManager::PollG80SameThread()
{
    auto& s=m_g80;
    if(!s.active)return true;
    if(IsFeedHoldActive()||m_state!=NCState::RUN)return false;
    ServiceG80SameThread();if(!s.active)return true;
    MotionG80Feedback observed{};
    if(!m_motion.ReadG80Feedback(observed)||observed.session!=s.session||
       !observed.identity.Matches(s.identity)||!observed.terminal)return false;
    const auto fail=[this,&s](int alarm) noexcept {
        if (s.request.spark.enabled) {
            CoordSys.ClearG213OriginPreview();
            ForceEDMPLCOutputsOffSameThread("G213_COMPLETION_FAULT");
        }
        s.success=false;s.active=false;s.ncFault=NCFrame;s.alarmCode=alarm;PublishG80SameThread();
        AlarmManager::GetInstance().Trigger(alarm,s.sourceLine);m_state=NCState::ALARM;
        m_motion.RequestEmergencyStopAllAxes();
        PrintG80DiagnosticLine("[G80] build=EDM279 event=FAULT session=%llu tick=%llu phase=%s cycleFault=%u runtimeFault=%u alarmCode=%u source=%u inputSequence=%llu slowCount=%u originCommitted=%u faultSite=COMPLETION actualPoseValid=UNPROVED\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(s.feedback.tick),
            G80PhaseName(s.feedback.phase),static_cast<unsigned>(s.feedback.fault),s.runtimeFault,s.alarmCode,
            s.reportSource,static_cast<unsigned long long>(s.inputSequence),s.feedback.slowCount,s.originCommitted?1U:0U);
        return true;
    };
    if(observed.source!=(s.program.simulation?2U:1U))return fail(AlarmManager::G80_INPUT_SOURCE_CHANGED);
    if(!observed.completed || s.feedback.phase!=G80::Phase::Complete)return fail(AlarmManager::G80_TERMINAL_INCOMPLETE);
    if(s.feedback.fault!=G80::Fault::None)return fail(observed.alarmCode ? observed.alarmCode : G80AlarmDetail::Cycle(s.feedback));
    const bool spark=s.request.spark.enabled;
    if (spark && (!observed.sparkEnabled || observed.spark.stage!=G213::Stage::Complete || observed.spark.requestPower))
        return fail(AlarmManager::G80_TERMINAL_INCOMPLETE);
    if(!spark&&!s.feedback.statisticsValid)return fail(AlarmManager::G80_STATISTICS);
    if(s.request.groove.enabled&&!s.feedback.grooveMeasured)return fail(AlarmManager::G80_STATISTICS);
    const auto& measure=s.request.measure;
    const bool measuring=G80Measure::Enabled(measure.kind);
    using G80Measure::Kind;
    const bool tableWrite=measure.action==G80::SetOriginValue &&
        (measure.kind==Kind::Angle || measure.kind==Kind::Reference || measure.kind==Kind::Electrode || measure.kind==Kind::TwoHole);
    if(measuring&&(!s.measureResult.valid||s.measureResult.kind!=measure.kind||
       (measure.kind<=G80Measure::Kind::Corner&&s.measureResult.mask!=s.program.authoredMask)))
        return fail(AlarmManager::G80_STATISTICS);
    if(!spark&&s.feedback.slowCount!=s.request.config.slowTouches)return fail(AlarmManager::G80_TOUCH_COUNT);
    if(!std::isfinite(s.feedback.linearMeanError))return fail(AlarmManager::G80_LINEAR_ERROR_INVALID);
    if(!std::isfinite(s.feedback.rotaryMeanError))return fail(AlarmManager::G80_ROTARY_ERROR_INVALID);
    if(s.feedback.linearMeanError>s.request.config.maxMeanErrorMm)return fail(AlarmManager::G80_LINEAR_REPEAT);
    if(s.feedback.rotaryMeanError>s.request.config.maxMeanErrorDeg)return fail(AlarmManager::G80_ROTARY_REPEAT);
    if(!s.endpointCommitted){
        if(!m_motion.CommitG80CompletedEndpoint(s.session,s.identity,s.owner,s.endpoint))return false;
        for(unsigned i=0;i<6U;++i)CoordSys.commandedMCS[i]=s.endpoint[i];
        s.endpointCommitted=true;
    }
    const auto quality = G80Measure::CheckQuality(s.request.groove,s.feedback.grooveWidthMm,measure,s.measureResult);
    if (quality.status == G80Measure::QualityStatus::Invalid) return fail(AlarmManager::G80_STATISTICS);
    if (quality.status == G80Measure::QualityStatus::Outside) {
        if (!m_motion.ReleaseG80Barrier(s.session,s.identity,s.owner)) return false;
        s.success=false;s.active=false;s.claimed=true;s.ncFault=NCQuality;s.alarmCode=AlarmManager::G80_MEASURE_TOLERANCE;
        PublishG80SameThread();
        AlarmManager::GetInstance().Trigger(s.alarmCode,s.sourceLine);m_state=NCState::ALARM;
        PrintG80DiagnosticLine("[MEASURE] event=TOLERANCE_FAIL session=%llu G=%d error1=%.9f error2=%.9f limit=%.9f coordinateWrite=0\n",
            static_cast<unsigned long long>(s.session),s.directGCode,quality.differenceU,quality.differenceV,quality.limit);
        return true;
    }
    const bool commitSparkOrigin=spark && !s.program.simulation && s.sparkOriginMask;
    if((G80::ChangesWorkOrigin(s.program.a)||commitSparkOrigin)&&!s.originCommitted){
        if(!m_motion.HasExactExecutionDrainAcknowledgement(s.epoch,s.owner))return false;
        if(!s.originPrepared){
            if (spark) return fail(AlarmManager::G80_ORIGIN_PREPARE);
            G80::Point6 desired{};
            const bool prepared=tableWrite?
                CoordSys.PrepareG80MeasurementTableEdit(s.frame,measure,s.measureResult,s.measureEdit,s.originCandidate):
                measuring?CoordSys.PrepareG80OriginTransition(s.measureResult.centerMCS,s.program.authoredMask,
                    s.program.a,measure.desiredWork,s.originCandidate,s.meanWCS,desired):
                CoordSys.PrepareG80OriginTransition(s.feedback.meanMCS,s.program.authoredMask,s.program.a,
                    s.program.l,s.originCandidate,s.meanWCS,desired);
            if(!prepared)return fail(tableWrite?AlarmManager::G80_MEASURE_DATUM:AlarmManager::G80_ORIGIN_PREPARE);
            s.originPrepared=true;
        }
        const auto commit=m_motion.TryCommitG80OriginTranslation(s.frame,s.originCandidate,s.epoch,s.owner,s.session,
            tableWrite?&s.measureEdit:nullptr);
        if(commit==MotionNCTranslationTransitionResult::DEFERRED)return false;
        if(commit!=MotionNCTranslationTransitionResult::ACCEPTED)return fail(AlarmManager::G80_ORIGIN_COMMIT);
        // Motion committed both the descriptor and CoordinateManager row under
        // one lifecycle reservation. Calling the coordinate setter twice would
        // invalidate the completed generation and is deliberately forbidden.
        m_fixedTranslationTravelGeneration=s.originCandidate.generation;
        m_motion.SetNextCommandTranslation(s.originCandidate);
        ClearPathCoreReplayHistorySameThread();InvalidatePathCoreReturnCursorSameThread();
        s.frame=s.originCandidate;s.originCommitted=true;
        if (commitSparkOrigin) {
            CoordSys.ClearG213OriginPreview();
            if (s.sparkSaveRequested) {
                bool saved=false;
                try {saved=CoordSys.SaveWCSTable();} catch (...) {}
                if (!saved) return fail(AlarmManager::G80_MEASURE_SAVE);
            }
        }
        if(tableWrite){
            bool saved=false;
            try{saved=CoordSys.SaveG80MeasurementTableEdit(s.measureEdit);}catch(...){saved=false;}
            if(!saved){
                PrintG80DiagnosticLine("[MEASURE] event=SAVE_FAILED command=%c%u row=%d RAMcommit=1\n",
                    s.directGCode?'G':'O',s.directGCode?static_cast<unsigned>(s.directGCode):G80Measure::Number(measure.kind),
                    s.measureEdit.rowCode);
                return fail(AlarmManager::G80_MEASURE_SAVE);
            }
            s.hmiWorkAngleSaved=s.hmiMeasurementCode==207;
        }
    }
    if(!m_motion.ReleaseG80Barrier(s.session,s.identity,s.owner))return false;
    if (spark) {
        CoordSys.ClearG213OriginPreview();
        ForceEDMPLCOutputsOffSameThread("G213_COMPLETE");
    }
    s.success=true;s.active=false;s.claimed=true;PublishG80SameThread();UpdateSystemVariables();
    LogG80CompletedCoordinatesSameThread();
    if(s.request.groove.enabled)PrintG80DiagnosticLine("[GROOVE] event=COMPLETE command=%s session=%llu axis=%u widthMm=%.9f Cindexed=%u returnCenter=1 A=%d coordinateWrite=%u\n",
        s.directGCode?"G200":"O5000",static_cast<unsigned long long>(s.session),s.request.groove.axis,s.feedback.grooveWidthMm,
        s.feedback.grooveIndexed?1U:0U,s.program.a,s.originCommitted?1U:0U);
    if(measuring)PrintG80DiagnosticLine("[MEASURE] event=COMPLETE command=%c%u session=%llu hits=%u mask=%u size1=%.9f size2=%.9f angle=%.9f residual=%.9f Cindexed=%u virtual=%u write=%u\n",
        s.directGCode?'G':'O',s.directGCode?static_cast<unsigned>(s.directGCode):G80Measure::Number(measure.kind),
        static_cast<unsigned long long>(s.session),s.measureResult.touchCount,
        s.measureResult.mask,s.measureResult.sizeU,s.measureResult.sizeV,s.measureResult.angleDeg,s.measureResult.errorMm,
        s.measureResult.indexed?1U:0U,s.measureResult.virtualCenter?1U:0U,s.originCommitted?1U:0U);
    if (measure.kind==Kind::TwoHole) PrintG80DiagnosticLine("[MEASURE] event=TWO_HOLE firstXY=(%.9f,%.9f) secondXY=(%.9f,%.9f) span=%.9f correction=%.9f\n",
        s.measureResult.centerMCS[0],s.measureResult.centerMCS[1],s.measureResult.auxiliaryMCS[0],s.measureResult.auxiliaryMCS[1],
        s.measureResult.span,G80Measure::TwoHoleCorrection(measure,s.measureResult));
    if (measure.kind==Kind::Height) PrintG80DiagnosticLine("[MEASURE] event=Z_SAMPLES count=%u Z=(%.9f,%.9f,%.9f,%.9f) step=%.9f range=%.9f\n",
        s.measureResult.heightCount,s.measureResult.heights[0],s.measureResult.heights[1],s.measureResult.heights[2],
        s.measureResult.heights[3],s.measureResult.sizeU,s.measureResult.sizeV);
    if (measure.kind==Kind::ElectrodeRemeasure) PrintG80DiagnosticLine("[MEASURE] event=ELECTRODE_RECHECK H=%u baselineZ=%.9f measuredZ=%.9f deltaZ=%.9f\n",
        measure.destination,s.measureResult.sizeU,s.measureResult.sizeV,s.measureResult.electrodeDeltaZ);
    PrintG80DiagnosticLine("[G80] build=EDM279 event=COMPLETE session=%llu slowCount=%u origin=%d retreat=%u coordinateWrite=%u\n",
        static_cast<unsigned long long>(s.session),s.feedback.slowCount,s.program.a,s.program.k,s.originCommitted?1U:0U);
    return true;
}


void NCManager::LogG80FeedbackSameThread(const MotionG80Feedback& observed) noexcept
{
    auto& s=m_g80;const auto& f=observed.cycle;
    if(!s.junctionLogged&&f.approachJunctionValid){
        s.junctionLogged=true;
        // Both vectors are frozen at the RT G00->seek transition. These are
        // commanded native velocities, never a claim about actual-axis waveforms.
        PrintG80DiagnosticLine("[G80] build=EDM279 event=JUNCTION session=%llu tick=%llu kind=COMMAND_VELOCITY XYZunit=mm/s CUVunit=deg/s exit=(%.9f,%.9f,%.9f,%.9f,%.9f,%.9f) entry=(%.9f,%.9f,%.9f,%.9f,%.9f,%.9f) axisOrder=XYZCUV\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.approachJunctionTick),
            f.approachExitVelocityNative[0],f.approachExitVelocityNative[1],f.approachExitVelocityNative[2],
            f.approachExitVelocityNative[3],f.approachExitVelocityNative[4],f.approachExitVelocityNative[5],
            f.seekEntryVelocityNative[0],f.seekEntryVelocityNative[1],f.seekEntryVelocityNative[2],
            f.seekEntryVelocityNative[3],f.seekEntryVelocityNative[4],f.seekEntryVelocityNative[5]);
    }
    const bool changed=!s.diagnosticInitialized||f.phase!=s.lastDiagnosticPhase||
        f.slowCount!=s.lastDiagnosticSlowCount||f.held!=s.lastDiagnosticHeld;
    if(!changed)return;
    const bool first=!s.diagnosticInitialized;
    const auto previousPhase=s.lastDiagnosticPhase;const auto previousSlow=s.lastDiagnosticSlowCount;
    const bool previousHeld=s.lastDiagnosticHeld;
    s.diagnosticInitialized=true;s.lastDiagnosticPhase=f.phase;
    s.lastDiagnosticSlowCount=f.slowCount;s.lastDiagnosticHeld=f.held;
    if(s.diagnosticEvents>=G80DiagnosticEventLimit){
        if(s.diagnosticEvents==G80DiagnosticEventLimit){
            ++s.diagnosticEvents;
            PrintG80DiagnosticLine("[G80] build=EDM279 event=EVENT_LIMIT session=%llu limit=%u terminalDiagnosticsRetained=1\n",
                static_cast<unsigned long long>(s.session),G80DiagnosticEventLimit);
        }
        return;
    }
    ++s.diagnosticEvents;
    PrintG80DiagnosticLine("[G80] build=EDM279 event=STATE session=%llu eventIndex=%u tick=%llu first=%u phase=%s previousPhase=%s slowCount=%u previousSlowCount=%u targetCount=%u held=%u previousHeld=%u contact=%u nc=%u source=%u inputSequence=%llu\n",
        static_cast<unsigned long long>(s.session),s.diagnosticEvents,static_cast<unsigned long long>(f.tick),first?1U:0U,
        G80PhaseName(f.phase),G80PhaseName(previousPhase),f.slowCount,previousSlow,f.targetCount,
        f.held?1U:0U,previousHeld?1U:0U,f.contact?1U:0U,static_cast<unsigned>(m_state.load(std::memory_order_acquire)),
        observed.source,static_cast<unsigned long long>(observed.inputSequence));
    // Separate the three vectors to stay below the console's line limit.
    const G80::Point6* samples[]={&observed.commandMCS,&observed.actualMCS,&observed.velocityNative};
    const char* parts[]={"COMMAND_POSITION","ACTUAL_POSITION","COMMAND_VELOCITY"};
    for(unsigned part=0U;part<3U;++part){
        // A source/PDO failure resets the input image before containment. Its
        // default zeros are unavailable data, never a measured machine origin.
        if(part==1U&&(!observed.started||observed.runtimeFault||f.fault!=G80::Fault::None)){
            PrintG80DiagnosticLine("[G80] build=EDM279 event=STATE_SAMPLE session=%llu tick=%llu part=ACTUAL_POSITION validity=UNAVAILABLE reason=FAULT_OR_UNSTARTED_SNAPSHOT\n",
                static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.tick));
            continue;
        }
        const auto& point=*samples[part];
        PrintG80DiagnosticLine("[G80] build=EDM279 event=STATE_SAMPLE session=%llu tick=%llu part=%s XYZunit=%s CUVunit=%s X=%.9f Y=%.9f Z=%.9f C=%.9f U=%.9f V=%.9f\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(f.tick),parts[part],
            part==2U?"mm/s":"mm",part==2U?"deg/s":"deg",
            point[0],point[1],point[2],point[3],point[4],point[5]);
    }
}

void NCManager::LogG80CompletedCoordinatesSameThread() const noexcept
{
    const auto& s=m_g80;const auto& before=s.measurementFrame;
    // Public $ results retain the immutable measurement frame, including after A.
    // Recompute only diagnostic locals so A-after WCS never overwrites $830..835.
    PrintG80DiagnosticLine("[G80] build=EDM279 event=COORD_FRAME session=%llu frame=MEASUREMENT_PRE_A generation=%llu revision=%llu WCS=%d rotationMode=%d workMode=%d Hmode=%d Hcode=%d rotationDeg=%.9f A=%d coordinateWrite=%u resultsUseMeasurementFrame=1 meanWCS=transformOfMeanMCS\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned long long>(before.generation),
        static_cast<unsigned long long>(before.revision),before.wcsCode,before.rotationMode,before.workMode,
        before.toolLengthMode,before.toolHCode,before.rotationAngleDeg,s.program.a,s.originCommitted?1U:0U);
    G80::CoordinateError error{};G80::CoordinateViews actual{},commanded{};
    G80PointDiagnostic(s.session,"meanActualMCS","MEASUREMENT_PRE_A",before,820,s.feedback.meanMCS);
    G80PointDiagnostic(s.session,"meanCommandedMCS","MEASUREMENT_PRE_A",before,720,s.feedback.meanCommandedMCS);
    if(G80::BuildCoordinateViews(before,s.feedback.meanMCS,actual,error)){
        G80PointDiagnostic(s.session,"meanWCS","MEASUREMENT_PRE_A",before,830,actual.work);
        G80PointDiagnostic(s.session,"rotationRemovedComparisonMCS","MEASUREMENT_PRE_A",before,740,actual.frameRotationRemovedMachine);
        G80PointDiagnostic(s.session,"HRemovedComparisonMCS","MEASUREMENT_PRE_A",before,750,actual.toolOffsetRemovedMachine);
        G80PointDiagnostic(s.session,"rotationAndHRemovedComparisonMCS","MEASUREMENT_PRE_A",before,760,actual.frameRotationAndToolOffsetRemovedMachine);
    }else PrintG80DiagnosticLine("[G80] build=EDM279 event=COORD_VIEW_INVALID session=%llu point=MEAN_ACTUAL error=%u\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned>(error));
    if(G80::BuildCoordinateViews(before,s.feedback.meanCommandedMCS,commanded,error))
        G80PointDiagnostic(s.session,"meanCommandedWCS","MEASUREMENT_PRE_A",before,730,commanded.work);
    else PrintG80DiagnosticLine("[G80] build=EDM279 event=COORD_VIEW_INVALID session=%llu point=MEAN_COMMAND error=%u\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned>(error));
    // Current HMI position is the completed (possibly retreated) endpoint,
    // distinct from either contact mean. Both endpoint views use FINAL_FRAME.
    G80PointDiagnostic(s.session,"completedCommandEndpointMCS","FINAL_FRAME",s.frame,0,s.endpoint);
    G80::Point6 endpointWork{};
    if(G80::MachineToWork(s.frame,s.endpoint,endpointWork,error))
        G80PointDiagnostic(s.session,"completedCommandEndpointWCS","FINAL_FRAME",s.frame,0,endpointWork);
    else PrintG80DiagnosticLine("[G80] build=EDM279 event=DIAG_INVALID session=%llu point=COMMAND_ENDPOINT_WCS reason=FRAME_TRANSFORM error=%u\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned>(error));
    MotionG80Feedback terminal{};
    if(!m_motion.ReadG80Feedback(terminal)||!terminal.terminal||terminal.session!=s.session||
       !terminal.identity.Matches(s.identity)){
        PrintG80DiagnosticLine("[G80] build=EDM279 event=DIAG_INVALID session=%llu point=TERMINAL_ACTUAL reason=NO_MATCHING_TERMINAL_FEEDBACK\n",
            static_cast<unsigned long long>(s.session));
    }else if(!FinitePoint(terminal.actualMCS)){
        PrintG80DiagnosticLine("[G80] build=EDM279 event=DIAG_INVALID session=%llu point=TERMINAL_ACTUAL reason=NONFINITE_ACTUAL\n",
            static_cast<unsigned long long>(s.session));
    }else{
        G80PointDiagnostic(s.session,"terminalActualMCS","FINAL_FRAME",s.frame,0,terminal.actualMCS);
        G80::Point6 actualWork{};
        if(G80::MachineToWork(s.frame,terminal.actualMCS,actualWork,error))
            G80PointDiagnostic(s.session,"terminalActualWCS","FINAL_FRAME",s.frame,0,actualWork);
        else PrintG80DiagnosticLine("[G80] build=EDM279 event=DIAG_INVALID session=%llu point=TERMINAL_ACTUAL_WCS reason=FRAME_TRANSFORM error=%u\n",
            static_cast<unsigned long long>(s.session),static_cast<unsigned>(error));
    }
    G80::Point6 after{};
    if(G80::MachineToWork(s.frame,s.feedback.meanMCS,after,error))
        G80PointDiagnostic(s.session,"meanWCSAfterA","FINAL_FRAME",s.frame,0,after);
    else PrintG80DiagnosticLine("[G80] build=EDM279 event=COORD_VIEW_INVALID session=%llu point=MEAN_AFTER_A error=%u\n",
        static_cast<unsigned long long>(s.session),static_cast<unsigned>(error));
}
