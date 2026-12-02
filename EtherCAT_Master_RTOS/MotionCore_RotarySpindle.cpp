#include "MotionCore.h"
#include "AlarmManager.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace
{
bool SpindleSafetyPacket(const NCSpindleDispatch::Packet& p) noexcept
{
    return p.signedRpm==0.0&&(p.kind==NCSpindleDispatch::Kind::AlarmStop||
        p.kind==NCSpindleDispatch::Kind::ResetStop||p.kind==NCSpindleDispatch::Kind::AuthorityLostStop);
}
int SpindleCode(unsigned i,double rpm) noexcept
{
    const int codes[3][3]={{3,4,5},{13,14,15},{16,17,18}};
    return codes[i][rpm>0.0?0U:rpm<0.0?1U:2U];
}
void SpindleDiagnosticCount(std::uint32_t& value) noexcept
{if(value!=(std::numeric_limits<std::uint32_t>::max)())++value;}
bool SpindlePacketShape(const NCSpindleDispatch::Packet& p) noexcept
{
    if(!p.authority.Valid()||!p.sequence||p.spindle>=3U||p.axisSlot>=8U||!std::isfinite(p.signedRpm))return false;
    if(p.kind==NCSpindleDispatch::Kind::Command){
        const auto code=NCSpindleCodes::Decode(p.mCode);
        return code.valid&&code.spindle==p.spindle&&p.row.Valid()&&p.commitSequence&&
            !p.lifecycleSequence&&!p.startSequence&&p.mCode==SpindleCode(p.spindle,p.signedRpm);
    }
    if(!p.lifecycleSequence||p.commitSequence||p.mCode!=-1||p.row.dispatchId)return false;
    if(p.kind==NCSpindleDispatch::Kind::Resume)return p.startSequence!=0ULL;
    return p.signedRpm==0.0&&!p.startSequence&&
        (p.kind==NCSpindleDispatch::Kind::HoldStop||p.kind==NCSpindleDispatch::Kind::EndStop||SpindleSafetyPacket(p));
}
bool SpindleXYZBooleanEncodingValid(const MotionCommand& command) noexcept
{
    // This public sharing predicate can see an untrusted transport image.
    // Validate every bool it or the fixed-source helpers may read first.
    const auto* bytes=reinterpret_cast<const unsigned char*>(&command);
    const std::size_t offsets[]={
        offsetof(MotionCommand,pathCorePlanarCircle),offsetof(MotionCommand,pathCoreFullCircle),
        offsetof(MotionCommand,pathCoreRetainedTraversal),offsetof(MotionCommand,pathCoreRetainedReverse),
        offsetof(MotionCommand,replayTerminalAlreadyPublished),offsetof(MotionCommand,cncFeedLookahead),
        offsetof(MotionCommand,cncCornerBlend),offsetof(MotionCommand,pathCoreFeedExactStop),
        offsetof(MotionCommand,pathCoreRotaryFeedExactStop),offsetof(MotionCommand,pathCoreZCFeedExactStop),
        offsetof(MotionCommand,pathCoreXYZCFeedExactStop),offsetof(MotionCommand,pathCoreXYZCUVFeedExactStop),
        offsetof(MotionCommand,mem_enableTransform),offsetof(MotionCommand,pathCoreEccentricCFeedExactStop),
        offsetof(MotionCommand,edm149ZOnlyCommissioning),offsetof(MotionCommand,edm150XYZOnlyCommissioning),
        offsetof(MotionCommand,edm154SparseCommissioning),offsetof(MotionCommand,edm173G76Gap),
        offsetof(MotionCommand,sourceIsAbsoluteMode),offsetof(MotionCommand,sourceG68Active),
        offsetof(MotionCommand,g80EdgeFind),offsetof(MotionCommand,g76SphereAir),
        offsetof(MotionCommand,sourceG168Active),offsetof(MotionCommand,sourceG51Active),
        offsetof(MotionCommand,sourceG16Active),offsetof(MotionCommand,sourceG162Active)};
    for(const auto offset:offsets)if(bytes[offset]>1U)return false;
    return true;
}
}

bool MotionCore::IsRotarySpindleSessionClaimed() const noexcept
{return m_rotarySpindleClaim.load(std::memory_order_acquire)!=0ULL;}

std::uint32_t MotionCore::GetRotarySpindleConcurrentAxisMask(MotionExecutionEpoch epoch,
    const MotionOwnerLease& owner) const noexcept
{
    const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);
    if(!claim||!epoch||owner.owner!=MotionOwner::AUTO||!owner.IsValid())return 0U;
    RotarySpindleFrozen frozen{};
    if(!m_rotarySpindleBegin.Read(frozen).Ready()||!frozen.allowXYZFeed||
        frozen.authority.scope.runToken!=claim||frozen.authority.scope.epoch!=epoch||
        frozen.authority.scope.ownerGeneration!=owner.generation||!frozen.axisMask||
        (frozen.axisMask&~0x38U)!=0U||!IsRotarySpindleAuthorityCurrent(frozen)||
        !IsRotarySpindleConfigurationCurrent(frozen)||
        m_rotarySpindleClaim.load(std::memory_order_acquire)!=claim)return 0U;
    return frozen.axisMask;
}

bool MotionCore::IsRotarySpindleXYZFeedCommandAllowed(const MotionCommand& command,
    const RotarySpindleFrozen& frozen) const noexcept
{
    // Marker bytes are validated before typed flag reads. This is a narrow
    // sharing gate; the ordinary command geometry/frame gates still run too.
    if(!SpindleXYZBooleanEncodingValid(command)||!IsMotionEDMCommissioningMarkerEncodingValid(command)||!frozen.allowXYZFeed||
        !frozen.axisMask||(frozen.axisMask&~0x38U)!=0U||
        m_rotarySpindleClaim.load(std::memory_order_acquire)!=frozen.authority.scope.runToken||
        !IsRotarySpindleAuthorityCurrent(frozen)||!IsRotarySpindleConfigurationCurrent(frozen)||
        !command.execution.IsAssigned()||command.execution.source!=MotionCommandSource::NC_MEMORY||
        command.execution.epoch!=frozen.authority.scope.epoch||
        command.ownerLease.owner!=MotionOwner::AUTO||
        command.ownerLease.generation!=frozen.authority.scope.ownerGeneration||
        command.mode!=InterpolationMode::LINEAR||command.positioningOperation!=0U||
        !command.pathCoreFeedExactStop||command.commandPathMode!=MotionCommandPathMode::EXACT_STOP||
        !IsNCNativeXYZLinearMapping(command.axisCount,command.axisIndices)||
        command.pathCoreRotaryFeedExactStop||command.pathCoreZCFeedExactStop||
        command.pathCoreXYZCFeedExactStop||command.pathCoreXYZCUVFeedExactStop||
        command.pathCoreEccentricCFeedExactStop||command.pathCorePlanarCircle||command.pathCoreFullCircle||
        command.pathCoreRetainedTraversal||command.pathCoreRetainedReverse||command.replayTerminalAlreadyPublished||
        command.cncFeedLookahead||command.cncCornerBlend||command.mem_enableTransform||
        command.g80EdgeFind||command.g76SphereAir||command.edm173G76Gap||
        command.edm149ZOnlyCommissioning||command.edm150XYZOnlyCommissioning||command.edm154SparseCommissioning||
        command.sourceG162Active||command.sourceG16Active||command.sourceToolRadiusMode!=40||
        IsNCTranslationSnapshotEmpty(command.sourceTranslation)||
        !IsMotionFixedTranslationSourceAllowed(command)||
        !MatchesNCTranslation(command.sourceTranslation)||!IsNCTranslationAxisIdentityCurrent(command.sourceTranslation))return false;
    for(int slot=0;slot<command.axisCount;++slot){
        const auto axis=static_cast<unsigned>(command.axisIndices[slot]);
        if(axis>=3U||!m_pContexts||axis>=m_pContexts->size()||
           !(*m_pContexts)[axis].isExist||(*m_pContexts)[axis].axisType!=AxisType::LINEAR||
           (frozen.axisMask&(1U<<axis)))return false;
    }
    return true;
}

bool MotionCore::IsRotarySpindleXYZFeedCommandAllowed(const MotionCommand& command) const noexcept
{
    const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);
    if(!claim)return false;
    RotarySpindleFrozen frozen{};
    return m_rotarySpindleBegin.Read(frozen).Ready()&&frozen.authority.scope.runToken==claim&&
        IsRotarySpindleXYZFeedCommandAllowed(command,frozen);
}

bool MotionCore::IsRotarySpindleConcurrentCommandAllowed(const MotionCommand& cmd) const noexcept
{
    if(!IsMotionEDMCommissioningMarkerEncodingValid(cmd))return false;
    if(!cmd.g76SphereAir)return !cmd.edmSpindleAxisMask&&IsRotarySpindleXYZFeedCommandAllowed(cmd);
    const auto mask=static_cast<std::uint32_t>(cmd.edmSpindleAxisMask);
    if(!mask||(mask&~0x38U)||!cmd.execution.IsAssigned()||cmd.execution.source!=MotionCommandSource::NC_MEMORY||
       cmd.ownerLease.owner!=MotionOwner::AUTO||cmd.axisCount<3||cmd.axisCount>6||
       cmd.mode!=InterpolationMode::LINEAR||cmd.commandPathMode!=MotionCommandPathMode::EXACT_STOP)return false;
    EDMSpindlePermit p{};
    if(!m_edmSpindlePermit.Read(p).Ready()||!p.run||!p.session||p.spindleMask!=mask||
       p.identity.epoch!=cmd.execution.epoch||p.identity.segmentId!=cmd.execution.segmentId||
       p.identity.sourceBlockId!=cmd.execution.sourceBlockId||p.identity.source!=cmd.execution.source||
       !p.owner.Matches(cmd.ownerLease)||m_g76SphereClaim.load(std::memory_order_acquire)!=p.session||
       m_g76SpherePhysicalClaim.load(std::memory_order_acquire)!=p.session||
       m_rotarySpindleClaim.load(std::memory_order_acquire)!=p.run||
       GetRotarySpindleConcurrentAxisMask(cmd.execution.epoch,cmd.ownerLease)!=mask)return false;
    std::uint32_t positions=0U;
    for(int i=0;i<cmd.axisCount;++i){
        const int axis=cmd.axisIndices[i];if(axis<0||axis>5||(positions&(1U<<axis)))return false;
        positions|=1U<<axis;
    }
    return (positions&7U)==7U&&positions==p.positionMask&&!(positions&mask)&&
        (positions|mask)==EDM384Axes::ExistingMask(cmd.sourceTranslation.axisIdentity);
}

bool MotionCore::IsRotarySpindleConcurrentGroupAllowed() const noexcept
{
    const auto& r=m_rotarySpindle;
    if(!m_Group.isActive||!r.loaded||r.fault||
       !IsRotarySpindleConcurrentCommandAllowed(m_Group.currentCmd)||
       (m_Group.currentCmd.g76SphereAir&&(!m_g76SphereRunning||!IsG76SpindleScopeCurrent(m_g76SphereFrozen)))||
       m_Group.mode!=InterpolationMode::LINEAR||m_Group.pathMode!=PathMode::EXACT_STOP||
       m_Group.enableHistory||m_Group.enableTransform||m_Group.jumpManager.state!=JumpState::IDLE||
       m_Group.axisCount!=m_Group.currentCmd.axisCount)return false;
    for(int slot=0;slot<m_Group.axisCount;++slot)
        if(m_Group.axisIndices[slot]!=m_Group.currentCmd.axisIndices[slot])return false;
    return true;
}

bool MotionCore::IsRotarySpindleXYZQueueAllowed() const noexcept
{
    const auto queued=GetQueueSize();
    if(!queued)return !GetCommandIngressSize()&&!GetCommandReplaySize();
    const auto& r=m_rotarySpindle;
    // NC submits one exact-stop row at a time. Never grant replay, lookahead,
    // or an uninspected tail permission merely because its head is XYZ.
    if(!r.loaded||r.fault||!r.frozen.allowXYZFeed||queued!=1U||
        GetCommandIngressSize()!=1U||GetCommandReplaySize())return false;
    MotionCommand next{};
    return m_Group.cmdQueue.ConsumerTryPeek(next)&&IsRotarySpindleConcurrentCommandAllowed(next);
}

bool MotionCore::IsRotarySpindleAuthorityCurrent(const RotarySpindleFrozen& f) const noexcept
{
    const MotionOwnerLease owner{MotionOwner::AUTO,static_cast<MotionOwnerGeneration>(f.authority.scope.ownerGeneration)};
    return f.authority.Valid()&&f.authority.scope.epoch<=UINT32_MAX&&f.authority.scope.ownerGeneration<=UINT32_MAX&&
        GetCurrentExecutionEpoch()==f.authority.scope.epoch&&IsMotionOwnerLeaseCurrent(owner)&&
        !HasPendingExecutionEpochChange()&&!HasPendingSafetyOrRecoveryRequests()&&
        !HasUnacknowledgedSafetyMotionRequest()&&!AlarmManager::GetInstance().HasAlarm();
}

bool MotionCore::IsRotarySpindleConfigurationCurrent(const RotarySpindleFrozen& f) const noexcept
{
    if(!m_pContexts||!m_pDrives||m_pContexts->size()!=m_pDrives->size()||m_pContexts->size()>8U||
        m_pDrives->size()!=f.slots)return false;
    for(unsigned slot=0;slot<f.slots;++slot){
        const auto& drive=(*m_pDrives)[slot];
        if(!drive.pInput||!drive.pOutput||reinterpret_cast<std::uintptr_t>(drive.pInput)!=f.inputMapping[slot]||
            reinterpret_cast<std::uintptr_t>(drive.pOutput)!=f.outputMapping[slot])return false;
        for(unsigned other=0;other<slot;++other)if(f.inputMapping[slot]==f.inputMapping[other]||
            f.outputMapping[slot]==f.outputMapping[other])return false;
    }
    for(unsigned i=0U;i<3U;++i){
        const auto& c=f.config[i];if(!c.enabled)continue;
        if(c.axisSlot>=m_pContexts->size())return false;
        const auto& a=(*m_pContexts)[c.axisSlot];const auto& b=f.binding[i];
        const unsigned travel=(a.travelLimit1Enable?1U:0U)|(a.travelLimit2Enable?2U:0U)|(a.travelLimit3Enable?4U:0U);
        if(a.axisIndex!=static_cast<int>(c.axisSlot)||!a.isExist||a.isVirtualAxis||
            (a.axisType!=AxisType::ROTARY&&a.axisType!=AxisType::ROTARY_CONTINUOUS)||
            static_cast<std::uint32_t>(a.axisType)!=b.axisType||a.fbMode!=FeedbackSource::MOTOR_ENCODER||
            a.enablePitch||a.enableBacklash||a.currentCompOffset_unit!=0.0||
            a.resolution_PPR!=b.resolution||a.finalLead!=b.lead||a.maxVel_PPS!=b.maxVelocity||
            a.machineCoordinateOffsetPulse!=b.machineOffset||
            static_cast<unsigned>((a.isReverse?1U:0U)|(a.Axis_Reverse?2U:0U))!=b.reverseFlags||
            reinterpret_cast<std::uintptr_t>((*m_pDrives)[c.axisSlot].pOutput)!=b.output||
            !b.output||travel!=b.travelMask)return false;
        const double low[3]={a.travelLimit1Negative_unit,a.travelLimit2Negative_unit,a.travelLimit3Negative_unit};
        const double high[3]={a.travelLimit1Positive_unit,a.travelLimit2Positive_unit,a.travelLimit3Positive_unit};
        for(unsigned k=0;k<3;++k)if((travel&(1U<<k))&&(low[k]!=b.travelLow[k]||high[k]!=b.travelHigh[k]))return false;
    }
    return true;
}

bool MotionCore::BeginRotarySpindleSession(const NCSpindleDispatch::Authority& authority,
    const NCSpindleDispatch::Config& config,bool allowXYZFeed) noexcept
{
    if(!authority.Valid()||authority.scope.runToken<=m_rotarySpindleProducerRun||IsRotarySpindleSessionClaimed()||
        m_g76SphereBarrier.load(std::memory_order_acquire)||
        authority.scope.epoch>UINT32_MAX||authority.scope.ownerGeneration>UINT32_MAX||
        !m_pContexts||!m_pDrives||m_pContexts->size()!=m_pDrives->size()||m_pContexts->size()>8U)return false;
    RotarySpindleFrozen f{};f.authority=authority;f.config=config;f.slots=static_cast<std::uint32_t>(m_pDrives->size());
    f.allowXYZFeed=allowXYZFeed;
    for(unsigned slot=0;slot<f.slots;++slot){
        f.inputMapping[slot]=reinterpret_cast<std::uintptr_t>((*m_pDrives)[slot].pInput);
        f.outputMapping[slot]=reinterpret_cast<std::uintptr_t>((*m_pDrives)[slot].pOutput);
    }
    if(!IsRotarySpindleAuthorityCurrent(f))return false;
    if(GetQueueSize()||GetCommandIngressSize()||GetCommandReplaySize()||m_axisCommandChannel.command_size())return false;
    for(unsigned i=0U;i<3U;++i){
        const auto& c=config[i];if(!NCRotarySpindle::ValidConfig(c,i))return false;if(!c.enabled)continue;
        if(c.axisSlot>=m_pContexts->size()||(f.axisMask&(1U<<c.axisSlot))||
            (allowXYZFeed&&(c.axisSlot<3U||c.axisSlot>5U)))return false;
        const auto& a=(*m_pContexts)[c.axisSlot];auto& b=f.binding[i];
        if(!std::isfinite(a.finalLead)||a.finalLead<=0.0||!std::isfinite(a.resolution_PPR)||a.resolution_PPR<=0.0||
            !std::isfinite(a.maxVel_PPS)||a.maxVel_PPS<=0.0||!std::isfinite(a.machineCoordinateOffsetPulse)||
            a.isFirstCycle||!a.startupLagMonitorArmed||!a.isServoOn||a.targetMode!=9||a.isFault||a.isLagAlarm||a.resetRequest||
            a.homeRuntime.active||a.state!=MotionState::MotionState_IDLE||a.hardLimitPositive||a.hardLimitNegative)return false;
        const double ramp=c.maximumRpm/(std::min)(c.accelerationRpmPerSecond,
            (std::min)(c.decelerationRpmPerSecond,c.stopDecelerationRpmPerSecond));
        if(!std::isfinite(ramp)||ramp>7200.0||c.pulsesPerOutputRevolution!=360.0*(a.resolution_PPR/a.finalLead)||
            c.maximumRpm/60.0*c.pulsesPerOutputRevolution>a.maxVel_PPS)return false;
        b.resolution=a.resolution_PPR;b.lead=a.finalLead;b.maxVelocity=a.maxVel_PPS;
        b.machineOffset=a.machineCoordinateOffsetPulse;b.axisType=static_cast<std::uint32_t>(a.axisType);
        b.reverseFlags=static_cast<std::uint8_t>((a.isReverse?1U:0U)|(a.Axis_Reverse?2U:0U));
        b.output=reinterpret_cast<std::uintptr_t>((*m_pDrives)[c.axisSlot].pOutput);
        b.travelMask=(a.travelLimit1Enable?1U:0U)|(a.travelLimit2Enable?2U:0U)|(a.travelLimit3Enable?4U:0U);
        b.travelLow={{a.travelLimit1Negative_unit,a.travelLimit2Negative_unit,a.travelLimit3Negative_unit}};
        b.travelHigh={{a.travelLimit1Positive_unit,a.travelLimit2Positive_unit,a.travelLimit3Positive_unit}};
        b.lowPulse=-(std::numeric_limits<double>::max)();b.highPulse=(std::numeric_limits<double>::max)();
        for(unsigned k=0;k<3;++k)if(b.travelMask&(1U<<k)){
            const double lo=b.travelLow[k]*(a.resolution_PPR/a.finalLead),hi=b.travelHigh[k]*(a.resolution_PPR/a.finalLead);
            if(!std::isfinite(lo)||!std::isfinite(hi)||lo>=hi)return false;
            b.lowPulse=(std::max)(b.lowPulse,lo);b.highPulse=(std::min)(b.highPulse,hi);
        }
        if(b.lowPulse>=b.highPulse)return false;
        f.axisMask|=1U<<c.axisSlot;
    }
    if(!f.axisMask||!IsRotarySpindleConfigurationCurrent(f))return false;
    for(const auto& a:*m_pContexts)if(a.isExist&&(a.homeRuntime.active||a.state!=MotionState::MotionState_IDLE))return false;
    // This is inert staging. NIC/lifecycle reservation contention must not
    // turn a healthy first M into an alarm. RT owns actual acceptance after
    // its fresh 200-sample zero barrier and repeats all authority/source gates.
    if(!IsRotarySpindleAuthorityCurrent(f)||!IsRotarySpindleConfigurationCurrent(f))return false;
    if(!m_rotarySpindleBegin.Publish(f))return false;
    m_rotarySpindleRelease.store(0ULL,std::memory_order_release);
    m_rotarySpindleAxisClaim.store(f.axisMask,std::memory_order_release);
    m_rotarySpindleClaim.store(authority.scope.runToken,std::memory_order_release);
    m_rotarySpindleProducerRun=authority.scope.runToken;
    return true;
}

bool MotionCore::SubmitRotarySpindlePacket(const NCSpindleDispatch::Packet& packet) noexcept
{
    if(!SpindlePacketShape(packet)||m_rotarySpindleClaim.load(std::memory_order_acquire)!=packet.authority.scope.runToken)return false;
    RotarySpindleFrozen frozen{};
    if(!m_rotarySpindleBegin.Read(frozen).Ready()||!frozen.authority.Same(packet.authority)||
        !frozen.config[packet.spindle].enabled||packet.axisSlot!=frozen.config[packet.spindle].axisSlot||
        std::fabs(packet.signedRpm)>frozen.config[packet.spindle].maximumRpm)return false;
    const auto i=packet.spindle;
    if(packet.sequence==m_rotarySpindleProducerSequence[i]){
        NCSpindleDispatch::Packet prior{};
        return m_rotarySpindleRequest[i].Read(prior).Ready()&&prior.Same(packet);
    }
    if(packet.sequence<m_rotarySpindleProducerSequence[i]||
        (!SpindleSafetyPacket(packet)&&!IsRotarySpindleAuthorityCurrent(frozen)))return false;
    if(!m_rotarySpindleRequest[i].Publish(packet))return false;
    m_rotarySpindleProducerSequence[i]=packet.sequence;return true;
}

bool MotionCore::ReadRotarySpindleFeedback(MotionRotarySpindleFeedback& out) const noexcept
{return m_rotarySpindleFeedback.Read(out).Ready();}

bool MotionCore::ReleaseRotarySpindleSession(const NCSpindleDispatch::Authority& authority) noexcept
{
    MotionRotarySpindleFeedback feedback{};
    if(!ReadRotarySpindleFeedback(feedback)||!feedback.authority.Same(authority)||!feedback.allStopped||!feedback.handbackReady)return false;
    if(feedback.active){m_rotarySpindleRelease.store(authority.scope.runToken,std::memory_order_release);return false;}
    if(IsRotarySpindleSessionClaimed()||!m_pContexts||m_pContexts->size()>8U)return false;
    for(unsigned i=0;i<m_pContexts->size();++i)if(feedback.axisMask&(1U<<i)){
        auto& axis=(*m_pContexts)[i];const double pulse=feedback.handbackPulse[i];
        if(!std::isfinite(pulse)||axis.logicalCmdPos.Load()!=pulse)return false;
    }
    for(unsigned i=0;i<m_pContexts->size();++i)if(feedback.axisMask&(1U<<i)){
        const double pulse=feedback.handbackPulse[i];m_g00ProducerQueueTailPulse[i]=pulse;
        (*m_pContexts)[i].lastQueuedPulse.Store(pulse);m_g00ProducerQueueTailValidMask|=1U<<i;
    }
    m_g00ProducerQueueTailEpoch=GetCurrentExecutionEpoch();m_g00ProducerQueueTailOwnerLease=GetMotionOwnerLease();return true;
}

void MotionCore::ContainRotarySpindleRuntime(MotionRotarySpindle::Fault fault,bool requestSafety) noexcept
{
    auto& r=m_rotarySpindle;if(!IsRotarySpindleSessionClaimed())return;
    const bool first=!r.fault;r.fault=true;
    if(!r.faultCode)r.faultCode=static_cast<std::uint32_t>(fault);
    r.hardwarePps.fill(0);r.commandRpm.fill(0.0);
    if(first){
        // Preserve the last completed physical observation before containment
        // resets proof or NC replaces the authored request with a safety stop.
        // observationTick identifies an earlier sample for faults before input
        // processing; this is evidence, never an extra control decision.
        auto& diagnostic=r.feedback.firstFault;
        diagnostic.progress=r.feedback.progress;diagnostic.tick=r.tick;diagnostic.beginTick=r.beginTick;
        diagnostic.code=r.faultCode;diagnostic.initialized=r.initialized;diagnostic.valid=true;
        r.handback=false;r.zeroSamples.fill(0U);r.feedback.receipt={};
        if(r.initialized){NCRotarySpindle::Input cancel{};cancel.scope=r.frozen.authority.scope;
            cancel.lifecycle=NCRotarySpindle::Lifecycle::Alarm;(void)r.controller.Step(cancel);}
    }
    if(first&&requestSafety){RequestEmergencyStopAllAxes();AlarmManager::GetInstance().Trigger(AlarmManager::PATH_EXECUTION_NOT_READY);}
}

void MotionCore::ObserveRotarySpindleRuntimeInput() noexcept
{
    const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);auto& r=m_rotarySpindle;
    if(!claim)return;
    if(!r.loaded||r.frozen.authority.scope.runToken!=claim){
        RotarySpindleFrozen frozen{};if(!m_rotarySpindleBegin.Read(frozen).Ready()||frozen.authority.scope.runToken!=claim)return;
        // Preserve the numerical controller's run/sequence high-water marks.
        const auto controller=r.controller;const auto publication=r.publication;r=RotarySpindleRuntime{};
        r.controller=controller;r.publication=publication;r.frozen=frozen;r.loaded=true;r.beginTick=m_ncSettleRuntimeCycleTick;
    }
    const auto previousTick=r.tick;r.tick=m_ncSettleRuntimeCycleTick;
    const bool fresh=m_ncSettleRuntimeObserved&&m_ncSettleRuntimeCycleValid&&m_ncSettleRuntimeCycleContiguous&&r.tick&&
        (!previousTick||r.tick==previousTick+1ULL);
    const bool configuration=IsRotarySpindleConfigurationCurrent(r.frozen);
    const bool authority=IsRotarySpindleAuthorityCurrent(r.frozen);
    const bool quarantined=r.initialized&&!r.fault&&m_g76Dropout.active&&G76DropoutOutputScopeCurrent()&&
        r.frozen.authority.scope.runToken==m_g76SphereFrozen.spindleRun&&r.frozen.axisMask==m_g76SphereFrozen.request.concurrentSpindleMask;
    const bool park=quarantined&&!G76DropoutSpindleRampActive();
    if(park&&!r.transportStopped){
        r.transportStopped=true;r.commandRpm.fill(0.0);r.hardwarePps.fill(0);r.zeroSamples.fill(0U);
        r.qualifiedSequence.fill(0ULL);r.deadlineSequence.fill(0ULL);r.deadlineTick.fill(0ULL);
        r.handback=false;r.feedback.handbackReady=false;r.feedback.allStopped=false;
        for(unsigned i=0;i<3U;++i){r.sent[i]={};r.speedWindow[i].Reset();r.feedback.receipt[i]={};}
    }
    if(!fresh&&!park)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
    if(!configuration)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Configuration,true);
    if(!authority)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Authority,
        GetMotionOwnerLease().owner!=MotionOwner::SAFETY&&!HasPendingSafetyOrRecoveryRequests());
    const bool xyzGroup=IsRotarySpindleConcurrentGroupAllowed();
    bool allSource=fresh&&configuration,allStopMotion=true;
    NCRotarySpindle::Input input{};input.scope=r.frozen.authority.scope;input.tick=r.tick;input.physicalSequence=r.tick;
    input.lifecycle=NCRotarySpindle::Lifecycle::Run;input.pdoValid=fresh;input.configurationCurrent=configuration;
    input.memoryProgram=input.programCommitted=true;
    for(unsigned i=0;i<3U;++i){
        const auto& c=r.frozen.config[i];if(!c.enabled)continue;
        std::int32_t diagnosticRawDelta=0;bool diagnosticRawDeltaValid=false;double rawRpm=0.0;
        const bool seedAfterMiss=park&&m_ncSettleRuntimeCycleValid&&!m_ncSettleRuntimeCycleContiguous;
        bool valid=configuration&&((fresh&&ReadMotionServoInputCompatibilitySnapshotBySlot(static_cast<int>(c.axisSlot),r.input[i]))||
            (seedAfterMiss&&ReadG76DropoutCurrentServoInput(static_cast<int>(c.axisSlot),r.input[i])));
        if(park&&m_ncSettleRuntimeCycleValid&&(!valid||(r.input[i].StatusWord&0x006fU)!=0x0027U||
            r.input[i].ModesOfOperationDisplay!=9))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
        if(valid){
            const auto& a=(*m_pContexts)[c.axisSlot];const auto& p=r.input[i];
            valid=!a.isFirstCycle&&(p.StatusWord&0x006FU)==0x0027U&&p.ModesOfOperationDisplay==9&&
                a.startupLagMonitorArmed&&a.isServoOn&&a.targetMode==9;
            const auto raw=static_cast<std::uint32_t>(p.ActualPosition);double rpm=0.0;
            const bool delta=r.rawSeen[i]&&r.rawTick[i]+1ULL==r.tick&&fresh&&
                MotionRotarySpindleProof::DecodeRpm(raw,r.previousRaw[i],c.pulsesPerOutputRevolution,a.isReverse,a.Axis_Reverse,rpm);
            diagnosticRawDeltaValid=delta;
            if(delta)diagnosticRawDelta=MotionRotarySpindleProof::RawDelta(raw,r.previousRaw[i]);
            bool unwrap=false;
            if(!r.rawTick[i]){
                r.rawUnwrapped[i]=a.unwrappedActPos+static_cast<double>(MotionRotarySpindleProof::RawDelta(raw,static_cast<std::uint32_t>(a.lastRawActPos)));
                unwrap=std::isfinite(r.rawUnwrapped[i]);
            }else if(r.tick>r.rawTick[i]){
                // The safety loop may skip UpdateMotion while our physical
                // source hook continues. Keep its own unwrapped encoder, and
                // reject gaps large enough to make a 32-bit turn ambiguous.
                const double maximumGapPulse=a.maxVel_PPS*NCRotarySpindle::CycleSeconds*static_cast<double>(r.tick-r.rawTick[i]);
                unwrap=std::isfinite(maximumGapPulse)&&maximumGapPulse<2147483648.0&&raw-r.previousRaw[i]!=0x80000000U;
                if(unwrap)r.rawUnwrapped[i]+=static_cast<double>(MotionRotarySpindleProof::RawDelta(raw,r.previousRaw[i]));
            }
            if(park&&(!unwrap||!valid||!std::isfinite(r.rawUnwrapped[i])))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
            if(unwrap){r.previousRaw[i]=raw;r.rawTick[i]=r.tick;}
            r.rawSeen[i]=unwrap;rawRpm=rpm;
            r.actualPulse[i]=r.rawUnwrapped[i]*(a.isReverse!=a.Axis_Reverse?-1.0:1.0)-a.machineCoordinateOffsetPulse;
            valid=valid&&delta&&unwrap&&std::isfinite(r.actualPulse[i]);
            if(a.isFault||a.isLagAlarm||a.resetRequest||a.homeRuntime.active||a.hardLimitPositive||a.hardLimitNegative||
                a.state!=MotionState::MotionState_IDLE)
                ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,
                    GetMotionOwnerLease().owner!=MotionOwner::SAFETY&&!HasPendingSafetyOrRecoveryRequests());
        }else r.rawSeen[i]=false;
        const bool physicalSourceValid=valid;
        auto& speed=r.speedWindow[i];
        const auto reverseFlags=r.frozen.binding[i].reverseFlags;
        const bool speedReady=speed.Observe(r.tick,diagnosticRawDelta,valid,
            c.pulsesPerOutputRevolution,reverseFlags==1U||reverseFlags==2U);
        r.actualRpm[i]=speed.Rpm();
        const bool rawAboveMaximum=valid&&std::fabs(rawRpm)-c.maximumRpm>c.readyToleranceRpm;
        // Even during safety recovery, an instantaneous overspeed sample
        // cannot contribute to a stop receipt or reference handback.
        const bool stopMotion=speedReady&&!rawAboveMaximum&&speed.MotionRpm()<=c.stoppedToleranceRpm;
        allStopMotion=allStopMotion&&stopMotion;
        // Preserve the original instantaneous overspeed rejection while the
        // signed finite-window estimate is used for normal speed readiness.
        const bool rawOverspeed=rawAboveMaximum&&r.initialized&&!r.fault&&r.controller.Current().axis[i].ownsAxis;
        valid=valid&&speedReady;
        r.sourceValid[i]=valid;allSource=allSource&&valid;
        const auto& sent=r.sent[i];const auto currentOwner=GetMotionOwnerLease();
        const auto currentTicket=UnpackMotionOwnerSafetyRequestTicket(m_motionOwnerState.load(std::memory_order_acquire));
        const bool sameSendScope=sent.safetyZero?
            (currentOwner.owner==MotionOwner::SAFETY&&currentOwner.Matches(sent.owner)&&
                GetCurrentExecutionEpoch()==sent.epoch&&currentTicket==sent.safetyTicket):authority;
        const bool prior=valid&&sent.exact&&sent.tick+1ULL==r.tick&&sameSendScope;
        const bool zero=prior&&!rawOverspeed&&sent.commandRpm==0.0&&stopMotion;
        const auto previousZeroSamples=r.zeroSamples[i];
        // Begin does not count its own sample in the numerical controller.
        // Keep this barrier aligned, including first-row M3 without an M5.
        r.zeroSamples[i]=zero&&(r.initialized||r.fault)?
            (std::min)(r.zeroSamples[i]+1U,NCRotarySpindle::RequiredSamples):0U;
        auto& progress=r.feedback.progress[i];progress.observationTick=r.tick;
        progress.rawDelta=diagnosticRawDelta;progress.rawDeltaValid=diagnosticRawDeltaValid;
        progress.actualRpm=rawRpm;progress.priorCommandRpm=sent.commandRpm;
        progress.filteredRpm=r.actualRpm[i];progress.stopMotionRpm=speed.MotionRpm();
        progress.speedSamples=speed.Samples();progress.speedReady=speedReady;
        if(diagnosticRawDeltaValid){
            const auto wide=static_cast<std::int64_t>(diagnosticRawDelta);
            const auto magnitude=static_cast<std::uint64_t>(wide<0?-wide:wide);
            progress.maximumAbsRawDelta=(std::max)(progress.maximumAbsRawDelta,magnitude);
        }
        if(physicalSourceValid)progress.maximumAbsActualRpm=(std::max)(progress.maximumAbsActualRpm,std::fabs(rawRpm));
        progress.stoppedToleranceRpm=c.stoppedToleranceRpm;progress.sourceValid=physicalSourceValid;
        progress.exactPriorSend=prior;progress.zeroSent=prior&&sent.commandRpm==0.0;
        progress.finalSendTick=sent.tick;progress.finalSendRequestSequence=sent.request;
        progress.zeroSamples=r.zeroSamples[i];
        progress.maximumZeroSamples=(std::max)(progress.maximumZeroSamples,progress.zeroSamples);
        progress.packetApplied=r.havePacket[i];progress.appliedSequence=r.havePacket[i]?r.packet[i].sequence:0ULL;
        std::uint32_t reason=0U;
        if(!physicalSourceValid)reason|=MotionRotarySpindle::InvalidSource;
        if(!sent.exact)reason|=MotionRotarySpindle::NoExactSend;
        if(sent.tick+1ULL!=r.tick)reason|=MotionRotarySpindle::NonAdjacentSend;
        if(!sameSendScope)reason|=MotionRotarySpindle::SendScopeChanged;
        if(sent.commandRpm!=0.0)reason|=MotionRotarySpindle::NonzeroPriorCommand;
        if(speedReady&&speed.MotionRpm()>c.stoppedToleranceRpm)reason|=MotionRotarySpindle::AboveStopTolerance;
        if(!speedReady)reason|=MotionRotarySpindle::SpeedWindowIncomplete;
        if(rawAboveMaximum)reason|=MotionRotarySpindle::InstantaneousOverspeed;
        if(!r.havePacket[i])reason|=MotionRotarySpindle::NoAppliedPacket;
        if(r.havePacket[i]&&sent.request!=r.packet[i].sequence)reason|=MotionRotarySpindle::SendRequestMismatch;
        if(!configuration)reason|=MotionRotarySpindle::ConfigurationChanged;
        if(!diagnosticRawDeltaValid)reason|=MotionRotarySpindle::RawDeltaUnavailable;
        progress.currentReasonMask=reason;
        if(previousZeroSamples&&!zero){SpindleDiagnosticCount(progress.zeroResetCount);progress.lastResetReasonMask=reason;}
        if(!physicalSourceValid)SpindleDiagnosticCount(progress.invalidSourceSamples);
        if(!sent.exact||sent.tick+1ULL!=r.tick||!sameSendScope)SpindleDiagnosticCount(progress.missingSendSamples);
        if(reason&MotionRotarySpindle::AboveStopTolerance)SpindleDiagnosticCount(progress.overStopSamples);
        if(reason&MotionRotarySpindle::SendRequestMismatch)SpindleDiagnosticCount(progress.requestMismatchSamples);
        if(rawOverspeed)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Feedback,true);
        input.axis[i].actualRpm=r.actualRpm[i];input.axis[i].sourceValid=valid;
        input.axis[i].positioningActive=(m_Group.isActive&&!xyzGroup)||(*m_pContexts)[c.axisSlot].homeRuntime.active;
        input.axis[i].finalZeroSent=zero;input.axis[i].zeroSendTick=sent.tick;input.axis[i].zeroSendRequestSequence=sent.request;
        if(r.havePacket[i]){
            auto& receipt=r.feedback.receipt[i];
            // Do not recreate proof on the sample that just triggered an
            // instantaneous overspeed, even if its window average is low.
            if(r.window[i].Observe(r.tick,r.tick,r.actualRpm[i],sent.commandRpm,prior&&!rawAboveMaximum,sent.tick,sent.request,
                configuration,authority,c.stoppedToleranceRpm,c.readyToleranceRpm,stopMotion)&&r.window[i].Populate(receipt)){
                receipt.publicationSequence=++r.publication;receipt.accepted=true;receipt.authorityCurrent=authority;
                receipt.ready=r.packet[i].signedRpm!=0.0&&!r.fault;receipt.stopped=r.packet[i].signedRpm==0.0;
                r.qualifiedSequence[i]=r.packet[i].sequence;
                if(!authority&&SpindleSafetyPacket(r.packet[i])&&sent.safetyZero){
                    receipt.containment.causalLifecycleSequence=r.packet[i].lifecycleSequence;
                    receipt.containment.safetyEpoch=sent.epoch;receipt.containment.safetyOwnerGeneration=sent.owner.generation;
                    receipt.containment.safetyStopTicket=sent.safetyTicket;receipt.containment.finalSafetyZeroValidated=true;
                }
            }else receipt=NCSpindleDispatch::Receipt{};
        }
        progress.qualifiedSequence=r.qualifiedSequence[i];
    }
    // A first encoder sample establishes a delta baseline only. It cannot
    // authorize motion, invalidate HOME or contribute a physical stop sample.
    if(!r.initialized&&allSource&&allStopMotion&&authority&&!r.fault){
        r.initialized=r.controller.Begin(input.scope,r.frozen.config,input);
    }else if(r.initialized&&!r.fault&&!allSource&&!park){
        ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
    }
    if(!r.initialized&&!r.fault&&r.tick-r.beginTick>20000ULL)
        ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Timeout,true);
    if((m_Group.isActive&&!xyzGroup)||!IsRotarySpindleXYZQueueAllowed())
        ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Positioning,true);
    if(!r.fault&&m_pContexts)for(const auto& axis:*m_pContexts)if(axis.isExist){
        bool xyzMember=false;
        if(xyzGroup&&axis.axisIndex>=0&&axis.axisIndex<6)
            for(int slot=0;slot<m_Group.axisCount;++slot)
                xyzMember=xyzMember||m_Group.axisIndices[slot]==axis.axisIndex;
        const bool admittedState=xyzMember&&(axis.state==MotionState::MotionState_INTERPOLATING||
            axis.state==MotionState::MotionState_STOPPING);
        if(axis.homeRuntime.active||axis.isFault||axis.isLagAlarm||
            (axis.state!=MotionState::MotionState_IDLE&&!admittedState))
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Positioning,true);
    }
    if(park&&!r.fault){
        r.feedback.active=true;PublishRotarySpindleRuntime();return;
    }
    if(r.transportStopped&&!r.fault){
        if(!quarantined||!G76DropoutSpindleRampActive()||
           !r.controller.RebaseTransportStop(input,r.zeroSamples)){
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
        }else r.transportStopped=false;
    }
    std::array<NCRotarySpindle::Request,3> requests{};std::array<bool,3> present{};
    std::array<NCSpindleDispatch::Packet,3> incoming{};
    for(unsigned i=0;i<3U;++i){
        const auto& c=r.frozen.config[i];if(!c.enabled)continue;
        NCSpindleDispatch::Packet packet{};if(!m_rotarySpindleRequest[i].Read(packet).Ready())continue;
        if(!packet.authority.Same(r.frozen.authority))continue; // Retired run's mailbox image.
        if(packet.sequence!=r.deadlineSequence[i]){
            const double ramp=c.maximumRpm/(std::min)(c.accelerationRpmPerSecond,
                (std::min)(c.decelerationRpmPerSecond,c.stopDecelerationRpmPerSecond));
            const auto ticks=static_cast<std::uint64_t>(std::ceil((2.0*ramp+5.0)/NCRotarySpindle::CycleSeconds));
            r.deadlineSequence[i]=packet.sequence;r.deadlineTick[i]=r.tick+ticks;
        }
        r.feedback.progress[i].requestedSequence=packet.sequence;
        r.feedback.progress[i].deadlineTick=r.deadlineTick[i];
        if(!r.fault&&r.qualifiedSequence[i]!=packet.sequence&&r.tick>r.deadlineTick[i])
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Timeout,true);
        if(r.havePacket[i]&&packet.sequence==r.packet[i].sequence){
            if(!packet.Same(r.packet[i]))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Mailbox,true);
            continue;
        }
        if(!SpindlePacketShape(packet)||packet.spindle!=i||packet.axisSlot!=c.axisSlot||
            (r.havePacket[i]&&packet.sequence<r.packet[i].sequence)||std::fabs(packet.signedRpm)>c.maximumRpm){
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Admission,true);continue;
        }
        if(!r.fault&&r.havePacket[i]&&packet.kind==NCSpindleDispatch::Kind::Command&&
            (r.packet[i].kind==NCSpindleDispatch::Kind::HoldStop||r.packet[i].kind==NCSpindleDispatch::Kind::EndStop||
                SpindleSafetyPacket(r.packet[i]))){
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Admission,true);continue;
        }
        if(r.fault){
            if(!SpindleSafetyPacket(packet))continue;
            r.packet[i]=packet;r.havePacket[i]=true;r.window[i].Reset(packet,r.tick);r.feedback.receipt[i]={};
            continue;
        }
        if(!r.initialized||!allSource)continue;
        if(packet.kind==NCSpindleDispatch::Kind::Resume){
            if(packet.startSequence<=r.startFloor)continue;
            bool stopped=true,completeBatch=true;
            for(unsigned other=0;other<3U;++other)if(r.frozen.config[other].enabled){
                stopped=stopped&&r.havePacket[other]&&r.packet[other].kind==NCSpindleDispatch::Kind::HoldStop&&
                    r.packet[other].lifecycleSequence==packet.lifecycleSequence&&
                    r.zeroSamples[other]>=NCRotarySpindle::RequiredSamples&&r.commandRpm[other]==0.0;
                NCSpindleDispatch::Packet peer{};
                completeBatch=completeBatch&&m_rotarySpindleRequest[other].Read(peer).Ready()&&
                    peer.authority.Same(packet.authority)&&peer.kind==NCSpindleDispatch::Kind::Resume&&
                    peer.startSequence==packet.startSequence&&peer.lifecycleSequence==packet.lifecycleSequence;
            }
            // A START before physical hold completion is consumed, not saved
            // for a delayed automatic restart. A split mailbox publication
            // merely waits for the complete same-event batch on the next tick.
            if(!stopped){r.startFloor=packet.startSequence;continue;}
            if(!completeBatch)continue;
        }
        const auto& old=r.controller.Current().axis[i];
        if(packet.signedRpm!=0.0&&old.phase==NCRotarySpindle::Phase::Stopped&&r.zeroSamples[i]<NCRotarySpindle::RequiredSamples)continue;
        requests[i].scope=input.scope;requests[i].sequence=packet.sequence;
        requests[i].mCode=SpindleCode(i,packet.signedRpm);requests[i].hasSpeed=packet.signedRpm!=0.0;
        requests[i].rpm=std::fabs(packet.signedRpm);present[i]=true;incoming[i]=packet;
    }
    bool hasResume=false,completeResume=true;std::uint64_t resumeStart=0ULL;
    for(unsigned i=0;i<3U;++i)if(present[i]&&incoming[i].kind==NCSpindleDispatch::Kind::Resume){hasResume=true;resumeStart=incoming[i].startSequence;}
    if(hasResume)for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled)
        completeResume=completeResume&&present[i]&&incoming[i].kind==NCSpindleDispatch::Kind::Resume&&incoming[i].startSequence==resumeStart;
    if(hasResume&&!completeResume)for(unsigned i=0;i<3U;++i)if(present[i]&&incoming[i].kind==NCSpindleDispatch::Kind::Resume)present[i]=false;
    if(r.initialized&&!r.fault&&r.controller.Current().tick!=r.tick){
        const auto& state=r.controller.StepBatch(input,requests,present);
        if(state.fault!=NCRotarySpindle::Code::None)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Admission,true);
        for(unsigned i=0;i<3U;++i){
            const auto& c=r.frozen.config[i];if(!c.enabled)continue;const auto& out=state.axis[i];
            if(present[i]){
                if(out.requestSequence!=requests[i].sequence){ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Admission,true);continue;}
                r.packet[i]=incoming[i];r.havePacket[i]=true;r.window[i].Reset(incoming[i],r.tick);r.feedback.receipt[i]={};r.handback=false;
                if(incoming[i].kind==NCSpindleDispatch::Kind::Resume)r.startFloor=incoming[i].startSequence;
            }
            if(out.invalidateHome)(*m_pContexts)[c.axisSlot].isHomed=false;
            r.commandRpm[i]=out.commandRpm;
            const double hardware=out.pulsesPerSecond*((r.frozen.binding[i].reverseFlags==1U||r.frozen.binding[i].reverseFlags==2U)?-1.0:1.0);
            const double cap=c.maximumRpm/60.0*c.pulsesPerOutputRevolution;
            if(!std::isfinite(hardware)||std::fabs(hardware)>cap||std::fabs(hardware)>r.frozen.binding[i].maxVelocity||std::fabs(hardware)>INT32_MAX)
                ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Output,true);
            else r.hardwarePps[i]=static_cast<std::int32_t>(hardware);
        }
    }
    if(r.fault){r.commandRpm.fill(0.0);r.hardwarePps.fill(0);}
    bool allStopped=allSource;
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled)
        allStopped=allStopped&&r.commandRpm[i]==0.0&&r.zeroSamples[i]>=NCRotarySpindle::RequiredSamples;
    if(allStopped&&!r.handback)r.handback=HandbackRotarySpindleAxes(!authority);
    if(!allStopped)r.handback=false;
    r.feedback.allStopped=allStopped;r.feedback.handbackReady=r.handback;
    if(r.handback&&!m_Group.isActive&&!GetQueueSize()&&!GetCommandIngressSize()&&!GetCommandReplaySize()&&
        m_rotarySpindleRelease.load(std::memory_order_acquire)==claim&&
        (r.fault||r.controller.RetireStopped(r.frozen.authority.scope))){
        // A HOLD/NC scan may outlive the first stopped window. Rebind the
        // complete raw reference to this final fresh sample before releasing
        // the claim; never hand ordinary PID an older stopped position.
        if(HandbackRotarySpindleAxes(!authority)){
            r.feedback.active=false;m_rotarySpindleClaim.store(0ULL,std::memory_order_release);
        }else{
            r.feedback.active=true;r.handback=false;r.feedback.handbackReady=false;
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Handback,true);
        }
    }else r.feedback.active=true;
    PublishRotarySpindleRuntime();
}

bool MotionCore::HandbackRotarySpindleAxes(bool safety) noexcept
{
    auto& r=m_rotarySpindle;if(!m_pContexts||m_pContexts->size()>8U||!IsRotarySpindleConfigurationCurrent(r.frozen))return false;
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled){
        if(!r.sourceValid[i]||!std::isfinite(r.actualPulse[i])||r.zeroSamples[i]<NCRotarySpindle::RequiredSamples)return false;
    }
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled){
        auto& a=(*m_pContexts)[r.frozen.config[i].axisSlot];const double pulse=r.actualPulse[i];
        a.lastRawActPos=r.previousRaw[i];a.unwrappedActPos=r.rawUnwrapped[i];a.currentActPos=pulse;a.lastActPos=pulse;
        a.currentActVel=r.actualRpm[i]/60.0*r.frozen.config[i].pulsesPerOutputRevolution;
        a.currentCmdPos=pulse;a.logicalCmdPos.Store(pulse);a.planningPos=pulse;a.finalTargetPos=pulse;a.startCmdPos=pulse;
        a.currentCmdVel=a.logicalCmdVel=a.targetVelocity=a.targetEndVel=a.cruiseVel_PPS=a.programmedVel_PPS=0.0;
        a.bufferSum=0.0;a.bufferIndex=0;std::fill(a.velBuffer.begin(),a.velBuffer.end(),0.0);
        a.pid.integralAcc=a.pid.prevError=a.Pid_IDLE.integralAcc=a.Pid_IDLE.prevError=a.Pid_G00.integralAcc=a.Pid_G00.prevError=0.0;
        if(!safety&&!a.isFault&&!a.isLagAlarm&&a.state!=MotionState::MotionState_ESTOP&&a.state!=MotionState::MotionState_ERROR)
            a.state=MotionState::MotionState_IDLE;
        a.inPosition=!safety;
    }
    for(unsigned slot=0;slot<m_pContexts->size();++slot){
        const auto& a=(*m_pContexts)[slot];const double pulse=a.logicalCmdPos.Load();
        r.feedback.handbackPulse[slot]=pulse;
        r.feedback.handbackMcsUnit[slot]=a.isExist&&a.resolution_PPR>0.0?pulse*a.finalLead/a.resolution_PPR:0.0;
    }
    return true;
}

bool MotionCore::ApplyRotarySpindleAxis(AxisContext& axis,const MotionServoInputSnapshot& input,
    std::int32_t& hardwarePps) noexcept
{
    hardwarePps=0;const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);auto& r=m_rotarySpindle;
    if(!claim)return false;
    // NC may publish a claim after this pass captured its physical inputs.
    // Until the next source callback adopts it, only the claimed CSV axes
    // are zero-only. Disjoint XYZ must retain their ordinary PID path.
    // This is neither an accepted start nor a source failure.
    if(!r.loaded||r.frozen.authority.scope.runToken!=claim)
        return axis.axisIndex>=0&&axis.axisIndex<8&&
            (m_rotarySpindleAxisClaim.load(std::memory_order_acquire)&(1U<<static_cast<unsigned>(axis.axisIndex)))!=0U;
    unsigned i=0;for(;i<3U;++i)if(r.frozen.config[i].enabled&&r.frozen.config[i].axisSlot==static_cast<unsigned>(axis.axisIndex))break;
    if(i==3U)return false;
    const bool firstDeltaPending=!r.initialized&&r.rawSeen[i]&&m_ncSettleRuntimeCycleValid&&m_ncSettleRuntimeCycleContiguous;
    if(r.tick!=m_ncSettleRuntimeCycleTick||(!r.sourceValid[i]&&!firstDeltaPending&&!(r.transportStopped&&G76DropoutOutputScopeCurrent()))||input.ActualPosition!=r.input[i].ActualPosition||
        input.StatusWord!=r.input[i].StatusWord||input.ModesOfOperationDisplay!=r.input[i].ModesOfOperationDisplay||
        !IsRotarySpindleConfigurationCurrent(r.frozen))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
    if(!IsRotarySpindleAuthorityCurrent(r.frozen))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Authority,
        GetMotionOwnerLease().owner!=MotionOwner::SAFETY&&!HasPendingSafetyOrRecoveryRequests());
    if(axis.isFault||axis.isLagAlarm||axis.resetRequest||axis.homeRuntime.active||axis.hardLimitPositive||axis.hardLimitNegative||
        axis.state!=MotionState::MotionState_IDLE||
        (input.StatusWord&0x006FU)!=0x0027U||input.ModesOfOperationDisplay!=9)
        ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Source,true);
    const auto& b=r.frozen.binding[i];
    // Installed finite envelopes remain binding after HOME is invalidated.
    // Continuous rotation does not silently disable machine travel limits.
    if((r.commandRpm[i]>0.0&&axis.currentActPos>=b.highPulse)||
        (r.commandRpm[i]<0.0&&axis.currentActPos<=b.lowPulse))
        ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Configuration,true);
    if(!r.fault)hardwarePps=r.hardwarePps[i];
    axis.currentActVel=r.actualRpm[i]/60.0*r.frozen.config[i].pulsesPerOutputRevolution;
    if(!r.handback){
        // Spindle rotation has no positional target. Keep the raw, unwrapped
        // reference coherent; the ordinary position controller is bypassed.
        axis.currentCmdPos=axis.currentActPos;axis.logicalCmdPos.Store(axis.currentActPos);
        axis.planningPos=axis.finalTargetPos=axis.currentActPos;
    }
    axis.currentCmdVel=axis.logicalCmdVel=r.fault?0.0:r.commandRpm[i]/60.0*r.frozen.config[i].pulsesPerOutputRevolution;
    axis.targetVelocity=axis.currentCmdVel;axis.targetEndVel=0.0;
    axis.pid.integralAcc=axis.pid.prevError=0.0;
    if(!r.fault){axis.state=MotionState::MotionState_IDLE;axis.inPosition=r.feedback.allStopped;}
    return true;
}

void MotionCore::BeginRotarySpindleSend(ServoOutputFrameReservation& reservation) noexcept
{
    auto& r=m_rotarySpindle;const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);
    if(!claim)return;
    if(!r.loaded||r.frozen.authority.scope.runToken!=claim){
        reservation.rotarySpindleRun=claim;reservation.rotarySpindleTick=m_ncSettleRuntimeCycleTick;return;
    }
    reservation.rotarySpindleRun=claim;reservation.rotarySpindleTick=r.tick;
    for(unsigned i=0;i<3U;++i){
        reservation.rotarySpindleRequest[i]=r.havePacket[i]?r.packet[i].sequence:0ULL;
        reservation.rotarySpindleRpm[i]=r.commandRpm[i];reservation.rotarySpindleHardwarePps[i]=r.hardwarePps[i];
    }
}

bool MotionCore::ValidateRotarySpindleSend(const ServoOutputFrameReservation& reservation) noexcept
{
    const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);auto& r=m_rotarySpindle;
    if(!claim)return reservation.rotarySpindleRun==0ULL;
    // The caller scrubs/re-copies this pending source pass. Do not fault a
    // normal NC publication race or manufacture an RT acceptance receipt.
    if(!r.loaded||r.frozen.authority.scope.runToken!=claim)return false;
    bool valid=r.loaded&&reservation.rotarySpindleRun==claim&&r.frozen.authority.scope.runToken==claim&&
        reservation.rotarySpindleTick==r.tick&&r.tick==m_ncSettleRuntimeCycleTick&&reservation.handoff.sourceTick==r.tick&&
        IsRotarySpindleConfigurationCurrent(r.frozen);
    const bool xyzGroup=valid&&!r.fault&&IsRotarySpindleConcurrentGroupAllowed();
    if(valid&&!r.fault)for(const auto& axis:*m_pContexts)if(axis.isExist){
        bool xyzMember=false;
        if(xyzGroup&&axis.axisIndex>=0&&axis.axisIndex<6)
            for(int slot=0;slot<m_Group.axisCount;++slot)
                xyzMember=xyzMember||m_Group.axisIndices[slot]==axis.axisIndex;
        const bool admittedState=xyzMember&&(axis.state==MotionState::MotionState_INTERPOLATING||
            axis.state==MotionState::MotionState_STOPPING);
        if(axis.homeRuntime.active||axis.isFault||axis.isLagAlarm||
            (axis.state!=MotionState::MotionState_IDLE&&!admittedState))valid=false;
    }
    for(unsigned i=0;valid&&i<3U;++i)if(r.frozen.config[i].enabled){
        valid=reservation.rotarySpindleRequest[i]==(r.havePacket[i]?r.packet[i].sequence:0ULL)&&
            reservation.rotarySpindleHardwarePps[i]==r.hardwarePps[i]&&reservation.rotarySpindleRpm[i]==r.commandRpm[i];
        if(reservation.rotarySpindleHardwarePps[i]!=0)valid=valid&&!r.fault&&r.sourceValid[i]&&IsRotarySpindleAuthorityCurrent(r.frozen);
    }
    if(!valid)ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Output,true);
    return valid;
}

bool MotionCore::SealRotarySpindleSerializedImage(ServoOutputFrameReservation& reservation,
    const std::uint8_t* ioMapBase,std::size_t ioMapSize,const std::uint8_t* payload,std::size_t payloadSize) noexcept
{
    reservation.rotarySpindleSerializedExact=false;
    const auto claim=m_rotarySpindleClaim.load(std::memory_order_acquire);auto& r=m_rotarySpindle;
    if(claim&&(!r.loaded||r.frozen.authority.scope.runToken!=claim)){
        if(!ioMapBase||!payload||payloadSize!=ioMapSize||!m_pDrives||m_pDrives->size()>8U)return false;
        const auto claimed=m_rotarySpindleAxisClaim.load(std::memory_order_acquire);
        if(!claimed||(claimed&~((1U<<m_pDrives->size())-1U))!=0U)return false;
        const auto base=reinterpret_cast<std::uintptr_t>(ioMapBase);
        for(unsigned slot=0;slot<m_pDrives->size();++slot){
            if((claimed&(1U<<slot))==0U)continue;
            const auto& drive=(*m_pDrives)[slot];
            const auto address=reinterpret_cast<std::uintptr_t>(drive.pOutput);
            if(!drive.pOutput||address<base||address-base>ioMapSize)return false;
            const auto offset=static_cast<std::size_t>(address-base);
            if(offset>ioMapSize||sizeof(ServoOutput)>ioMapSize-offset)return false;
            std::int32_t wire=0;std::memcpy(&wire,payload+offset+offsetof(ServoOutput,TargetVelocity),sizeof(wire));
            if(wire!=0)return false;
        }
        // Claimed CSV slots are zero; no spindle receipt is sealed. A retired
        // claim may be replaced while the payload is inspected.
        return m_rotarySpindleClaim.load(std::memory_order_acquire)==claim&&
            m_rotarySpindleAxisClaim.load(std::memory_order_acquire)==claimed;
    }
    if(!reservation.rotarySpindleRun)return !IsRotarySpindleSessionClaimed();
    if(!ValidateRotarySpindleSend(reservation)||!ioMapBase||!payload||payloadSize!=ioMapSize)return false;
    const auto base=reinterpret_cast<std::uintptr_t>(ioMapBase);
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled){
        const auto slot=r.frozen.config[i].axisSlot;const auto* output=(*m_pDrives)[slot].pOutput;
        const auto address=reinterpret_cast<std::uintptr_t>(output);
        if(!output||address<base||address-base>ioMapSize)return false;
        const auto offset=static_cast<std::size_t>(address-base);
        if(offset>ioMapSize||sizeof(ServoOutput)>ioMapSize-offset)return false;
        std::int32_t wire=0;std::memcpy(&wire,payload+offset+offsetof(ServoOutput,TargetVelocity),sizeof(wire));
        const double cap=r.frozen.config[i].maximumRpm/60.0*r.frozen.config[i].pulsesPerOutputRevolution;
        if(wire!=reservation.handoff.copiedVelocity[slot]||
            std::fabs(static_cast<double>(wire))>cap||std::fabs(static_cast<double>(wire))>r.frozen.binding[i].maxVelocity||
            (wire!=0&&(wire!=reservation.rotarySpindleHardwarePps[i]||!reservation.acquired||reservation.handoff.scrubbed||
                !reservation.handoff.finalChecked||reservation.handoff.proposedVelocity[slot]!=wire||
                reservation.handoff.epoch!=r.frozen.authority.scope.epoch||
                reservation.handoff.owner!=static_cast<std::uint32_t>(MotionOwner::AUTO)||
                reservation.handoff.ownerGeneration!=r.frozen.authority.scope.ownerGeneration||
                (reservation.handoff.sourceInputMask&(1U<<slot))==0U||
                !IsRotarySpindleAuthorityCurrent(r.frozen)||!r.sourceValid[i]))){
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Output,true);return false;
        }
    }
    reservation.rotarySpindleSerializedExact=true;return true;
}

void MotionCore::ObserveRotarySpindleSend(const ServoOutputFrameReservation& reservation) noexcept
{
    auto& r=m_rotarySpindle;
    if(!r.loaded||reservation.rotarySpindleRun!=r.frozen.authority.scope.runToken||
        reservation.rotarySpindleTick!=r.tick)return;
    const auto lease=GetMotionOwnerLease();const auto epoch=GetCurrentExecutionEpoch();
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled){
        auto& sent=r.sent[i];sent=RotarySpindleSent{};const auto slot=r.frozen.config[i].axisSlot;
        auto sample=reservation.handoff;
        // An alarm may skip the normal per-axis loop. Source evidence still
        // comes from this callback's independently captured real PDO input.
        if(r.sourceValid[i]&&sample.sourceTick==r.tick){sample.sourceInputMask|=1U<<slot;
            sample.sourceStatusWord[slot]=r.input[i].StatusWord;sample.sourceMode[slot]=r.input[i].ModesOfOperationDisplay;}
        const MotionOwnerLease original{MotionOwner::AUTO,static_cast<MotionOwnerGeneration>(r.frozen.authority.scope.ownerGeneration)};
        const bool normal=MotionRotarySpindleProof::ExactSend(sample,
            static_cast<MotionExecutionEpoch>(r.frozen.authority.scope.epoch),original,slot,r.tick,reservation.rotarySpindleHardwarePps[i]);
        const bool safety=r.fault&&MotionRotarySpindleProof::ExactSafetyZeroSend(sample,epoch,lease,slot,r.tick);
        sent.exact=reservation.rotarySpindleSerializedExact&&r.sourceValid[i]&&(normal||safety);
        sent.safetyZero=sent.exact&&safety;sent.tick=r.tick;sent.request=reservation.rotarySpindleRequest[i];
        sent.commandRpm=safety?0.0:reservation.rotarySpindleRpm[i];sent.epoch=epoch;sent.owner=lease;
        sent.safetyTicket=UnpackMotionOwnerSafetyRequestTicket(m_motionOwnerState.load(std::memory_order_acquire));
        if(sent.exact)r.outputMissTicks[i]=0U;
        else if(r.outputMissTicks[i]<32U)++r.outputMissTicks[i];
        // Existing NC commit/output reservations may legitimately scrub one
        // image to zero. It earns no readiness/stop sample, but is not a new
        // mechanical fault. A failed NIC call or sustained unavailable output
        // still enters the existing global safety path.
        const bool temporaryZero=reservation.rotarySpindleSerializedExact&&sample.sequence&&sample.frameGeneration&&
            sample.finalChecked&&sample.attempted&&sample.apiAccepted&&sample.sourceTick==r.tick&&
            sample.epoch==r.frozen.authority.scope.epoch&&sample.owner==static_cast<std::uint32_t>(MotionOwner::AUTO)&&
            sample.ownerGeneration==r.frozen.authority.scope.ownerGeneration&&sample.copiedVelocity[slot]==0&&
            r.sourceValid[i]&&IsRotarySpindleAuthorityCurrent(r.frozen);
        // A quarantined zero may have no current receive sample. It earns no
        // receipt. The independent position/encoder recovery deadline still applies.
        const bool quarantineZero=r.transportStopped&&G76DropoutOutputScopeCurrent()&&
            reservation.rotarySpindleSerializedExact&&sample.attempted&&sample.apiAccepted&&
            sample.sourceTick==r.tick&&reservation.rotarySpindleHardwarePps[i]==0&&
            sample.copiedVelocity[slot]==0;
        if(!sent.exact&&r.initialized&&!r.fault&&!quarantineZero&&(!temporaryZero||r.outputMissTicks[i]>=32U))
            ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Output,true);
    }
}

void MotionCore::PublishRotarySpindleRuntime() noexcept
{
    auto& r=m_rotarySpindle;r.feedback.authority=r.frozen.authority;r.feedback.tick=r.tick;r.feedback.axisMask=r.frozen.axisMask;
    r.feedback.initialized=r.initialized;r.feedback.fault=r.fault;r.feedback.faultCode=r.faultCode;
    r.feedback.commandRpm=r.commandRpm;r.feedback.actualRpm=r.actualRpm;
    // State follows the current physical stop barrier, including containment.
    // A new nonzero command is visible immediately even when the prior zero
    // count is still complete; losing feedback cannot manufacture an OFF.
    r.feedback.rotationActiveMask=0U;
    r.feedback.positionValidMask=r.feedback.homedMask=0U;
    r.feedback.requestedRpm.fill(0.0);r.feedback.actualMcsDegrees.fill(0.0);
    r.feedback.phase.fill(NCRotarySpindle::Phase::Stopped);
    for(unsigned i=0;i<3U;++i)if(r.frozen.config[i].enabled){
        const auto& config=r.frozen.config[i];const auto& binding=r.frozen.binding[i];
        r.feedback.requestedRpm[i]=r.havePacket[i]?r.packet[i].signedRpm:0.0;
        r.feedback.phase[i]=r.fault?NCRotarySpindle::Phase::Fault:r.controller.Current().axis[i].phase;
        const double degrees=r.actualPulse[i]*(binding.lead/binding.resolution);
        if(r.feedback.progress[i].sourceValid&&r.rawTick[i]==r.tick&&std::isfinite(degrees)){
            r.feedback.actualMcsDegrees[i]=degrees;r.feedback.positionValidMask|=1U<<i;
            if(m_pContexts&&config.axisSlot<m_pContexts->size()&&(*m_pContexts)[config.axisSlot].isHomed)
                r.feedback.homedMask|=1U<<i;
        }
        const bool stopped=r.sourceValid[i]&&r.commandRpm[i]==0.0&&
            r.zeroSamples[i]>=NCRotarySpindle::RequiredSamples;
        if(!stopped)r.feedback.rotationActiveMask|=1U<<i;
        auto& progress=r.feedback.progress[i];progress.packetApplied=r.havePacket[i];
        progress.appliedSequence=r.havePacket[i]?r.packet[i].sequence:0ULL;
        progress.qualifiedSequence=r.qualifiedSequence[i];
    }
    if(!m_rotarySpindleFeedback.Publish(r.feedback))ContainRotarySpindleRuntime(MotionRotarySpindle::Fault::Feedback,true);
}
