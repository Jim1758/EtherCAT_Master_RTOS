#pragma once
// Included by NCG76SphereCycle after its bounded analytic engine is defined.
// Return work never changes admitted geometry or invents a nominal cursor.
namespace NCG76SphereCycle
{
inline bool Cycle::DetailReturnGapPhase() const noexcept
{ return Detail::IsFlushReturnPhase(feedback_.phase); }
inline bool Cycle::ReturnGapEligible() const noexcept
{
    return gap_.enabled&&DetailReturnGapPhase()&&feedback_.flushActive&&feedback_.flushCheckpointSaved&&
        (feedback_.flushOrigin==static_cast<std::uint8_t>(FlushOrigin::Periodic)||finish_.forcedFlush)&&
        leg_.length>0.0&&savedLeg_.length>0.0;
}
inline bool Cycle::ProjectReturnLeg(const Leg& target,double& position,double& speed,double& acceleration) const noexcept
{
    if(!Detail::Positive(target.length)||target.circle!=leg_.circle||target.growth!=leg_.growth)return false;
    const double metricBudget=8.0*(std::max)(LegCoordinateError(),request_.geometry.arithmeticErrorBoundMm);
    Point8 mapped{};Native6 ratio{};
    if(target.growth){
        // On the same immutable curve, arc fraction identifies both strokes,
        // including a reversed wash. A Cartesian crossing cannot authorize it.
        if(target.growthLayer!=leg_.growthLayer)return false;
        const double station=GrowthFractionAt(leg_,leg_.position);
        const double interval=target.growthTo-target.growthFrom;
        if(interval==0.0||!std::isfinite(station)||
           station<(std::min)(target.growthFrom,target.growthTo)||
           station>(std::max)(target.growthFrom,target.growthTo))return false;
        if(target.growthFrom==leg_.growthFrom&&target.growthTo==leg_.growthTo&&target.length==leg_.length)
            position=leg_.position;
        else if(station==target.growthTo)position=target.length;
        else position=((station-target.growthFrom)/interval)*target.length;
        Point3 tangent{},curvature{};
        if(!EvaluateGrowthLeg(ActiveLegGeometry(),target,position,mapped,tangent,curvature))return false;
        for(unsigned a=0U;a<3U;++a)ratio[a]=tangent[a];
        const double sign=(interval>0.0)==(leg_.growthTo>leg_.growthFrom)?1.0:-1.0;
        speed=sign*leg_.speed;
        acceleration=sign*leg_.accelerationNow;
    }else if(target.circle){
        if(target.circleLayer!=leg_.circleLayer||target.center!=leg_.center)return false;
        const double sweep=target.circleEndAngle-target.circleStartAngle;
        const double liveSweep=leg_.circleEndAngle-leg_.circleStartAngle;
        if(sweep==0.0||liveSweep==0.0||!std::isfinite(sweep)||!std::isfinite(liveSweep))return false;
        const double angle=leg_.position==leg_.length?leg_.circleEndAngle:
            leg_.circleStartAngle+liveSweep*(leg_.position/leg_.length);
        position=(angle-target.circleStartAngle)*(target.length/sweep);
        if(!std::isfinite(position)||position<0.0||position>target.length)return false;
        Point3 tangent{},curvature{};
        if(!NCG76SphereRuntimeGeometry::CircleAt(ActiveLegGeometry(),target.circleLayer,angle,mapped,tangent,curvature))return false;
        const double direction=sweep<0.0?-1.0:1.0;
        for(unsigned a=0U;a<3U;++a)ratio[a]=direction*tangent[a];
        speed=leg_.speed*(sweep*liveSweep<0.0?-1.0:1.0);
        acceleration=leg_.accelerationNow*(sweep*liveSweep<0.0?-1.0:1.0);
    }else{
        if(!NativeRatio(target,ratio))return false;
        const auto& identity=request_.geometry.frame.translation.axisIdentity;
        unsigned pivot=8U;double largest=0.0;
        for(unsigned a=0U;a<6U;++a)if(identity.exists[a]&&identity.nativeUnit[a]==1U&&std::fabs(ratio[a])>largest)
        {pivot=a;largest=std::fabs(ratio[a]);}
        if(pivot>=6U||ratio[pivot]==0.0)return false;
        // On the same issued ball-return line its scalar state is exact.
        // Dividing a rounded axis component can turn an exactly capped GAP
        // feed into a one-ULP overrun. Keep the native checks below as well.
        const bool sameIssuedLine=(BallHubWash()||IssuedCenterB2Wash()||LayeredSphereWash())&&
            target.start==leg_.start&&target.end==leg_.end&&target.length==leg_.length;
        if(sameIssuedLine){
            position=leg_.position;speed=leg_.speed;acceleration=leg_.accelerationNow;
        }else{
            position=(output_.commandMCS[pivot]-target.start[pivot])/ratio[pivot];
            speed=output_.velocityNative[pivot]/ratio[pivot];
            acceleration=output_.accelerationNative[pivot]/ratio[pivot];
        }
        if(!std::isfinite(position)||position<0.0||position>target.length)return false;
        mapped=target.start;
        if(position==target.length)mapped=target.end;
        else for(unsigned a=0U;a<6U;++a)if(ratio[a]!=0.0)mapped[a]=target.start[a]+position*ratio[a];
    }
    if(!std::isfinite(speed)||!std::isfinite(acceleration))return false;
    for(unsigned a=0U;a<8U;++a){
        const double derivative=a<6U?ratio[a]:0.0;
        const double nativeError=a<6U?NCG76SphereRuntimeGeometry::NativeAxisErrorBound(request_.geometry,a):0.0;
        const double budget=std::fabs(derivative)*metricBudget+nativeError;
        if(!std::isfinite(budget)||std::fabs(mapped[a]-output_.commandMCS[a])>budget)return false;
        // A crossing point is not a continuous path join if its native
        // velocity points in a different direction (B1/center/diagonal).
        const double expected=derivative*speed;
        const double vBudget=128.0*std::numeric_limits<double>::epsilon()*
            (std::max)(1.0,(std::max)(std::fabs(expected),std::fabs(output_.velocityNative[a])));
        if(std::fabs(expected-output_.velocityNative[a])>vBudget)return false;
    }
    return true;
}
inline bool Cycle::ReturnHandoffReady(const Leg& target,double position,double speed,double acceleration,const Input& input) const noexcept
{
    const double ramp=(std::min)(target.acceleration,target.deceleration);
    const double cap=(std::min)(target.speedLimit,std::fabs(input.signedGapSpeedMmMin)/60.0);
    if(!Detail::Positive(ramp)||!Detail::Positive(target.speedLimit)||!std::isfinite(cap)||
       std::fabs(speed)>cap||std::fabs(acceleration)>ramp)return false;
    const double room=speed<0.0?position:target.length-position;
    const double stop=0.5*std::fabs(speed)*(std::fabs(speed)/ramp);
    const double tolerance=8.0*(std::max)(LegCoordinateError(),request_.geometry.arithmeticErrorBoundMm);
    return std::isfinite(stop)&&stop<=room+tolerance;
}
inline bool Cycle::AdvanceReturnGap(const Input& input,double dt,bool& finished) noexcept
{
    const bool trackArc=IsPhysicalB2FlushArc();
    const auto advancePositioning=[&]() noexcept {
        return trackArc?AdvanceB2FlushArc(input,dt,leg_.speedLimit*60.0,finished,false):
            AdvanceLeg(dt,false,finished);
    };
    if(!input.gapReturnMonitoring){
        if(returnGapLatched_)return false;
        return advancePositioning();
    }
    if(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin)||
       !std::isfinite(input.gapVoltageV)||input.gapVoltageV<0.0||
       !std::isfinite(input.gapReferenceV)||input.gapReferenceV<0.0||
       !std::isfinite(input.gapReturnCaptureV)||input.gapReturnCaptureV<input.gapReferenceV)return false;
    double remaining=BorrowedFlushGeometry()?BorrowedReturnRemaining():leg_.length-leg_.position;
    if((BallHubWash()||LayeredSphereWash()||(CenterB2Wash()&&!BorrowedFlushGeometry()))&&feedback_.phase==Phase::FlushPathReturn){
        double station=0.0;
        if(!B2ReturnStation(leg_.position,station))return false;
        remaining=feedback_.flushAnchorStationMm-station;
    }
    if(!std::isfinite(remaining)||remaining<0.0)return false;
    const bool approach=flush_.finalApproachEnabled&&flush_.finalApproachDistanceMm>0.0&&
        remaining<=flush_.finalApproachDistanceMm;
    const bool contact=input.gapVoltageV<=input.gapReturnCaptureV;
    if(feedback_.gapHistoryActive&&contact)historyReturnContact_=true;
    if(!returnGapLatched_&&(approach||contact)){
        if(returnGapCaptureCount_==(std::numeric_limits<std::uint32_t>::max)())return false;
        returnGapLatched_=true;++returnGapCaptureCount_;
    }
    if(!returnGapLatched_)return advancePositioning();
    double demand=(std::max)(-savedLeg_.speedLimit*60.0,
        (std::min)(savedLeg_.speedLimit*60.0,input.signedGapSpeedMmMin));
    if(approach&&demand>0.0)demand=(std::min)(demand,flush_.finalApproachFeedMmMin);
    const bool advanced=trackArc?AdvanceB2FlushArc(input,dt,demand,finished,true):
        AdvanceGap(dt,demand,finished,true);
    if(!advanced)return false;
    return finished||TryReturnGapHandoff(input);
}
inline bool Cycle::TryReturnGapHandoff(const Input& input) noexcept
{
    if(!ReturnGapEligible()||!returnGapLatched_||returnGapAwaitingSend_||
       (finish_.forcedFlush&&(!machiningTime_.totalExpired||input.gapVoltageV>input.gapReturnCaptureV)))return true;
    // Signed GAP owns velocity as soon as contact or final approach latches.
    // On an older parent it may brake, hold, reverse and recover, but that
    // parent can never acknowledge the live block's saved cutting cursor.
    if(BorrowedFlushGeometry()||(PreviousFlushPlanned()&&returnGapWork_.washing))return true;
    // Native arc and helix washes must reach the exact captured station
    // before reopening the nominal leg. Signed GAP still owns the approach.
    if(Detail::IsHelix(request_.geometry)||(IsPhysicalB2FlushArc()&&
       request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc))return true;
    if(PreviousFlushPlanned()&&(leg_.speed<0.0||input.signedGapSpeedMmMin<=0.0))return true;
    if(EffectiveFlushRouteMode()==2U&&feedback_.phase==Phase::FlushPathReturn){
        if(feedback_.gapHistoryActive&&(!historyReturnContact_||!SameParentHistoryFlushAvailable(savedLeg_)))
            return true;
        // Keep the admitted whole-parent station interval at every contour
        // handoff. After a normal (non-history) wash this return can also be
        // on an earlier, short segment when the next E5 becomes due.
        if(feedback_.gapHistoryActive||returnGapWork_.b2WashActive||BallHubWash()||CenterB2Wash()||LayeredSphereWash()||
           IsPhysicalB2FlushArc()||
           (request_.physicalZManual&&(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour||
               request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)))
            return BeginReturnGapMachining(input);
    }
    if(feedback_.gapHistoryActive){
        // The approach ramp alone can latch GAP at open-circuit voltage.
        // Remember actual recontact while the current leg brakes into a
        // geometrically admissible handoff, even if the voltage recovers.
        if(!historyReturnContact_||!SameParentHistoryFlushAvailable(savedLeg_))return true;
        if(!returnGapWork_.active){
            const bool axial=feedback_.phase==Phase::FlushReturn&&leg_.start==flushTop_&&leg_.end==flushWaypoint_;
            const bool radial=feedback_.phase==Phase::FlushFromCenter&&leg_.start==flushWaypoint_&&leg_.end==savedAnchor_;
            if((!axial&&!radial)||leg_.circle||leg_.growth)return true;
        }
        return BeginReturnGapMachining(input);
    }
    double position=0.0,speed=0.0,acceleration=0.0;
    if(ProjectReturnLeg(savedLeg_,position,speed,acceleration)&&position<savedLeg_.position&&
       ReturnHandoffReady(savedLeg_,position,speed,acceleration,input)){
        leg_=savedLeg_;leg_.position=position;leg_.speed=speed;leg_.accelerationNow=acceleration;
        leg_.approachProfile=false;leg_.approachStart=leg_.approachSpeed=0.0;
        feedback_.phase=feedback_.nominalPhase=savedPhase_;feedback_.flushCheckpointSaved=false;
        returnGapWork_=ReturnGapWorkState{};
        returnGapLatched_=false;returnGapAwaitingSend_=true;returnGapHandoffTick_=input.tick;
        return true;
    }
    return BeginReturnGapMachining(input);
}
inline bool Cycle::BeginReturnGapMachining(const Input& input) noexcept
{
    // Keep one canonical checkpoint for this entire auxiliary session. The
    // active return path is already inside the originally admitted envelope.
    // A center wash can receive GAP on its intermediate axial return,
    // while the saved work checkpoint belongs to the next radial leg.
    // This axial return is the complete, previously visited top->corner.
    const bool enteringAxial=returnGapWork_.centerStage==CenterWashStage::ReturnAxis&&
        returnGapWork_.returnPhase==Phase::FlushFromCenter;
    if(enteringAxial&&(feedback_.phase!=Phase::FlushReturn||
       leg_.start!=returnGapWork_.centerWashTop||leg_.end!=flushWaypoint_))return false;
    const bool enteringB2=(feedback_.gapHistoryActive||request_.physicalZManual||BallHubWash()||CenterB2Wash()||LayeredSphereWash())&&
        EffectiveFlushRouteMode()==2U&&feedback_.phase==Phase::FlushPathReturn&&
        (!returnGapWork_.active||returnGapWork_.b2WashActive);
    const bool replacePath=!returnGapWork_.active||enteringAxial||enteringB2;
    Leg path=replacePath?leg_:returnGapWork_.pathLeg;
    if(enteringAxial&&path.start!=flushTop_){
        // A live/deep height can end on this centerline below the old top.
        // The full retained line is still needed for signed GAP and later
        // washes. Keep the current point only after projection onto that line.
        path.start=flushTop_;
        if(!EDM384Axes::LinearDistance(request_.geometry.frame.translation.axisIdentity,path.start,path.end,path.length)||
           !Detail::Positive(path.length))return false;
        Native6 ratio{};if(!NativeRatio(path,ratio))return false;
        for(unsigned a=0U;a<3U;++a)path.direction[a]=ratio[a];
    }
    if(replacePath){
        path.flushAxisLimits=false;path.speedLimit=(std::min)(path.speedLimit,(std::min)(savedLeg_.speedLimit,request_.velocityCapMmS));
        const double circleBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        const bool curved=path.circle||path.growth;
        path.acceleration=curved?circleBudget:request_.accelerationMmS2;
        path.deceleration=curved?circleBudget:request_.decelerationMmS2;
        if(!LimitNativeLine(path))return false;
    }
    double position=0.0,speed=0.0,acceleration=0.0;
    if(!ProjectReturnLeg(path,position,speed,acceleration)||!ReturnHandoffReady(path,position,speed,acceleration,input))return true;
    if(enteringB2){
        if(returnGapWork_.b2WashActive)RestoreB2ReturnEnvelope();
        else {
            returnGapWork_.b2RootAnchor=feedback_.flushAnchorStationMm;
            returnGapWork_.b2RootFloor=flushPathTarget_;
        }
    }
    if(replacePath){
        returnGapWork_.active=true;returnGapWork_.pathLeg=path;returnGapWork_.returnPhase=feedback_.phase;
    }
    returnGapWork_.centerStage=CenterWashStage::None;
    path.position=position;path.speed=speed;path.accelerationNow=acceleration;
    path.approachProfile=false;path.approachStart=path.approachSpeed=0.0;
    leg_=path;feedback_.phase=Phase::ReturnGapMachining;feedback_.flushCheckpointSaved=false;
    returnGapWork_.washing=false;returnGapWork_.returning=false;
    returnGapLatched_=false;returnGapAwaitingSend_=true;returnGapHandoffTick_=input.tick;
    return true;
}
inline bool Cycle::TryReturnGapNominalJoin(const Input& input) noexcept
{
    if(!returnGapWork_.active||feedback_.gapHistoryActive||feedback_.phase!=Phase::ReturnGapMachining||
       feedback_.flushActive||returnGapAwaitingSend_)return true;
    // The accepted GAP handoff can start E5 on this auxiliary interval.
    // Let the circular interval finish at its captured station before
    // replacing its feedback-paced cursor with a nominal cursor.
    if(IsPhysicalB2FlushArc())return true;
    if(returnGapWork_.b2RootAnchor>0.0&&flushPathLegEnd_!=returnGapWork_.b2RootAnchor)return true;
    double position=0.0,speed=0.0,acceleration=0.0;
    if(!ProjectReturnLeg(savedLeg_,position,speed,acceleration)||position>=savedLeg_.position||
       !ReturnHandoffReady(savedLeg_,position,speed,acceleration,input))return true;
    // A matching XYZ position/tangent can recur at another turn or side.
    // The B2 return walker also supplies its absolute same-parent interval.
    if(returnGapWork_.b2RootAnchor>0.0&&CenterB2Wash()){
        // A shortened spiral rim can share XYZ with a different nominal
        // station. Restore its exact saved cursor only after reaching it.
        if(centerB2Route_.spiral&&centerB2Route_.reverseRing)return true;
        NCG76SphereRetreat::Span span{},local{};
        if(!NCG76CenterB2Route::SpanAt(request_.geometry,centerB2Route_,flushPathLegStart_,false,span,local)||
           span.stage!=RecoveryNominalStage(savedPhase_)||span.layer!=feedback_.layerIndex||
           (savedPhase_==Phase::Orbit&&span.pieceIndex!=savedLeg_.boundaryPiece))return true;
    }else if(returnGapWork_.b2RootAnchor>0.0&&BallHubWash()){
        NCG76BallFlushRoute::Route route{};bool axial=false,outward=false;
        if(!NCG76BallFlushRoute::Bind(request_.geometry,RecoveryNominalStage(savedPhase_),feedback_.layerIndex,
               route,axial,outward)||route.outwardLayer!=ballFlushRoute_.outwardLayer||
           axial!=(flushPathLegStart_<route.lead))return true;
    }else if(returnGapWork_.b2RootAnchor>0.0){
        NCG76SphereRetreat::Span nominal{};
        const auto piece=savedPhase_==Phase::Orbit?savedLeg_.boundaryPiece:NCG76SphereRetreat::NoPiece;
        if(!NCG76SphereRetreat::GetSpan(request_.geometry,RecoveryNominalStage(savedPhase_),
                feedback_.layerIndex,nominal,piece)||
           flushPathLegStart_<nominal.start||flushPathLegEnd_>nominal.end)return true;
    }
    // The wash was already acknowledged on this auxiliary path. Rejoining
    // the real nominal geometry neither counts another wash nor restarts E5.
    leg_=savedLeg_;leg_.position=position;leg_.speed=speed;leg_.accelerationNow=acceleration;
    leg_.approachProfile=false;leg_.approachStart=leg_.approachSpeed=0.0;
    feedback_.phase=feedback_.nominalPhase=savedPhase_;feedback_.flushCheckpointSaved=false;
    returnGapWork_=ReturnGapWorkState{};return true;
}
inline Fault Cycle::AcknowledgeReturnGapHandoff(const Input& input) noexcept
{
    if(!returnGapAwaitingSend_)return Fault::None;
    const bool work=feedback_.phase==Phase::InitialDepth||feedback_.phase==Phase::ReturnGapMachining||
        (feedback_.phase==savedPhase_&&!feedback_.flushCheckpointSaved);
    if(!work||feedback_.holdActive||input.hold||primitivePaused_||recovery_.active)return Fault::None;
    if(input.acceptedSendTick<returnGapHandoffTick_||input.acceptedSendTick!=input.tick-1ULL)return Fault::None;
    const bool timedFinish=machiningTime_.totalExpired&&finish_.forcedFlush&&
        feedback_.flushOrigin==static_cast<std::uint8_t>(FlushOrigin::Finish);
    if(!feedback_.flushActive||feedback_.flushCheckpointSaved||(!timedFinish&&
       (finish_.forcedFlush||feedback_.flushOrigin!=static_cast<std::uint8_t>(FlushOrigin::Periodic))))
        return Fault::ReturnHandoffState;
    if((!timedFinish&&feedback_.flushCount==(std::numeric_limits<unsigned>::max)())||
       returnGapHandoffCount_==(std::numeric_limits<std::uint32_t>::max)())return Fault::ReturnHandoffCount;
    if(timedFinish){
        // D cancelled L verification. A physically accepted GAP takeover can
        // drain the wash, but cannot certify its original finishing endpoint.
        finish_.forcedFlush=finish_.returnedPending=false;
    }else{
        feedback_.flushCompletedSequence=feedback_.flushRequestSequence;++feedback_.flushCount;
    }
    feedback_.flushActive=false;feedback_.flushOrigin=static_cast<std::uint8_t>(FlushOrigin::None);
    returnGapAwaitingSend_=historyReturnContact_=false;returnGapHandoffTick_=0ULL;++returnGapHandoffCount_;
    // A D deadline may have waited for this issued wash to hand off. Its
    // stop must begin at the real accepted work point, without another E5.
    if(machiningTime_.totalExpired)BeginTimeLimitStop(input);
    return Fault::None;
}
inline bool Cycle::StartReturnGapWashLeg(bool returning) noexcept
{
    const auto& path=returnGapWork_.pathLeg;
    const double from=returning?returnGapWork_.retreatPosition:returnGapWork_.workLeg.position;
    const double to=returning?returnGapWork_.workLeg.position:returnGapWork_.retreatPosition;
    if(!returnGapWork_.active||!returnGapWork_.washing||from<0.0||to<0.0||
       from>path.length||to>path.length||from==to)return false;
    const Phase phase=returning?Phase::FlushReturn:Phase::FlushLift;
    const Phase role=returning?returnGapWork_.returnPhase:
        returnGapWork_.returnPhase==Phase::FlushFromCenter?Phase::FlushToCenter:
        returnGapWork_.returnPhase==Phase::FlushPathReturn?Phase::FlushPathRetreat:Phase::FlushLift;
    const double feed=FlushFeed(role);
    Point8 endpoint=path.start;
    if(to==path.length)endpoint=path.end;
    else if(path.growth){
        Point3 tangent{},curvature{};
        if(!EvaluateGrowthLeg(ActiveLegGeometry(),path,to,endpoint,tangent,curvature))return false;
    }else if(path.circle){
        Point3 tangent{},curvature{};
        const double angle=path.circleStartAngle+(path.circleEndAngle-path.circleStartAngle)*(to/path.length);
        if(!NCG76SphereRuntimeGeometry::CircleAt(ActiveLegGeometry(),path.circleLayer,angle,endpoint,tangent,curvature))return false;
    }else{
        Native6 ratio{};if(!NativeRatio(path,ratio))return false;
        for(unsigned a=0U;a<6U;++a)if(ratio[a]!=0.0)endpoint[a]=path.start[a]+to*ratio[a];
    }
    if(returning)endpoint=returnGapWork_.workAnchor;
    if(!InsideTravel(endpoint))return false;
    if(path.growth){
        return StartFlushGrowth(ActiveLegGeometry(),path.growthLayer,GrowthFractionAt(path,from),
            GrowthFractionAt(path,to),endpoint,phase,feed);
    }
    if(!path.circle){
        Leg next{};if(!InitializeLine(endpoint,next))return false;
        Native6 ratio{};if(!NativeRatio(next,ratio))return false;
        const double speed=(std::min)(feed/60.0,request_.velocityCapMmS);
        const double a=FlushAcceleration(speed,false,&ratio),d=FlushDeceleration(speed,false,&ratio);
        if(!StartLine(endpoint,phase,feed,a,d)||!ConfigureFlushProfile(phase))return false;
    }else{
        Leg next{};next.circle=true;next.flushAxisLimits=true;next.circleLayer=path.circleLayer;
        next.start=output_.commandMCS;next.end=endpoint;next.center=path.center;
        const double sweep=path.circleEndAngle-path.circleStartAngle;
        next.circleStartAngle=path.circleStartAngle+sweep*(from/path.length);
        next.circleEndAngle=path.circleStartAngle+sweep*(to/path.length);
        next.length=std::fabs(to-from);
        next.speedLimit=(std::min)(feed/60.0,request_.velocityCapMmS);
        next.acceleration=FlushAcceleration(next.speedLimit,true);
        next.deceleration=FlushDeceleration(next.speedLimit,true);
        if(!LimitNativeLine(next)||!StartProfile(next))return false;
        leg_=next;feedback_.phase=phase;
        output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);
        if(!ConfigureFlushProfile(phase))return false;
        RefreshOutput();
    }
    if(feedback_.flushLegSequence==(std::numeric_limits<std::uint64_t>::max)())return false;
    ++feedback_.flushLegSequence;return true;
}
inline bool Cycle::CenterReturnWashEnabled() const noexcept
{
    const unsigned mode=EffectiveFlushRouteMode();
    return IsPhysicalOrbit(request_)&&request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        (mode==3U||mode==4U)&&returnGapWork_.active;
}
inline bool Cycle::B2ReturnStation(double position,double& station) const noexcept
{
    if(!Detail::Positive(leg_.length)||!std::isfinite(position)||position<0.0||position>leg_.length||
       !std::isfinite(flushPathLegStart_)||!std::isfinite(flushPathLegEnd_)||
       flushPathLegStart_<0.0||flushPathLegEnd_<=flushPathLegStart_)return false;
    station=position==leg_.length?flushPathLegEnd_:
        flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*(position/leg_.length);
    return std::isfinite(station)&&station>=flushPathLegStart_&&station<=flushPathLegEnd_;
}
inline bool Cycle::B2ReturnWashAvailable() const noexcept
{
    double seconds=0.0,stop=0.0,station=0.0;
    if(!BrakeEndpoint(seconds,stop)||!B2ReturnStation((std::min)(leg_.position,stop),station))return false;
    bool deep=false;std::uint64_t ordinal=0ULL;
    const double height=NextFlushHeight(deep,ordinal);
    if(CenterB2Wash()){
        PreviousFlushState plan{};double floor=0.0;
        return CenterB2Plan(centerB2Route_,station,height,plan,floor)>0.0;
    }
    if(BallHubWash()){
        double floor=0.0,applied=0.0;
        return BallWashPlanAt(ballFlushRoute_,station,height,floor,applied);
    }
    PreviousFlushState plan{};
    return PlanPreviousFlush(height,station,plan)>0.0;
}
inline bool Cycle::CaptureB2ReturnWash() noexcept
{
    using namespace NCG76SphereRetreat;
    auto& work=returnGapWork_;
    double station=0.0;
    const double requested=feedback_.flushSelectedHeightMm;
    if(!B2ReturnStation(leg_.position,station)||!Detail::Positive(requested)||station>work.b2RootAnchor)return false;
    double height=0.0,floor=0.0;
    Point8 mapped=request_.geometry.startMCS;
    if(CenterB2Wash()){
        height=CenterB2Plan(centerB2Route_,station,requested,previousFlush_,floor);
        if(!Detail::Positive(height)||!NCG76CenterB2Route::PointAt(request_.geometry,centerB2Route_,station,mapped))return false;
    }else if(BallHubWash()){
        if(!BallWashPlanAt(ballFlushRoute_,station,requested,floor,height)||
           !NCG76BallFlushRoute::PointAt(request_.geometry,ballFlushRoute_,station,mapped))return false;
    }else{
        height=PlanPreviousFlush(requested,station,previousFlush_);
        const double local=previousFlush_.localDistance;
        floor=station-local;
        if((station>0.0&&!(floor<station))||std::fabs((station-floor)-local)>
           (std::min)(request_.geometry.arithmeticErrorBoundMm,height/64.0))return false;
        // Check the actual stopped branch before borrowing any previous block.
        Span span{};Point8 center{};
        if(station>0.0&&(!Locate(request_.geometry,station,true,span)||
           !Evaluate(request_.geometry,span,Fraction(span,station),mapped,center)))return false;
    }
    const double budget=(std::min)(request_.geometry.arithmeticErrorBoundMm,height/64.0);
    if(!Detail::Positive(budget))return false;
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line){
        double projection=0.0;
        if(!Detail::MixedLineProjection(request_.geometry,mapped,output_.commandMCS,budget,projection))return false;
    }else{
        if(!NCG76OrbitContour::Detail::SameFixed(mapped,output_.commandMCS))return false;
        Point3 delta{};
        for(unsigned a=0U;a<3U;++a)delta[a]=mapped[a]-output_.commandMCS[a];
        if(!std::isfinite(Detail::Norm(delta))||Detail::Norm(delta)>budget)return false;
    }
    work.workLeg=leg_;work.workAnchor=output_.commandMCS;
    work.b2WorkSpanStart=flushPathLegStart_;work.b2WorkSpanEnd=flushPathLegEnd_;
    work.b2WashActive=true;work.returning=false;
    work.b2RootFloor=(std::min)(work.b2RootFloor,floor);
    feedback_.flushSelectedHeightMm=height;
    feedback_.flushPreviousParentsUsed=static_cast<std::uint8_t>(previousFlush_.used);
    feedback_.flushAnchorStationMm=feedback_.flushPathStationMm=station;
    flushPathTarget_=floor;flushRouteIndex_=0U;feedback_.flushCheckpointSaved=true;
    return station==0.0?StartPreviousFlush():StartFlushPathLeg(true);
}
inline void Cycle::RestoreB2ReturnEnvelope() noexcept
{
    feedback_.flushAnchorStationMm=returnGapWork_.b2RootAnchor;
    flushPathTarget_=returnGapWork_.b2RootFloor;
    flushRouteIndex_=1U;returnGapWork_.b2WashActive=false;
}
inline bool Cycle::CenterReturnWashRouteValid() const noexcept
{
    const auto& work=returnGapWork_;
    const auto& path=work.pathLeg;
    const bool axis=work.returnPhase==Phase::FlushReturn&&
        path.start==flushTop_&&path.end==flushWaypoint_;
    const bool radial=work.returnPhase==Phase::FlushFromCenter&&
        path.start==flushWaypoint_&&path.end==savedAnchor_;
    return CenterReturnWashEnabled()&&(axis||radial)&&!path.circle&&!path.growth&&
        leg_.start==path.start&&leg_.end==path.end&&!leg_.circle&&!leg_.growth&&
        NCG76OrbitContour::Detail::SameFixed(flushTop_,output_.commandMCS)&&
        NCG76OrbitContour::Detail::SameFixed(flushWaypoint_,output_.commandMCS)&&
        InsideTravel(flushTop_)&&InsideTravel(flushWaypoint_)&&InsideTravel(output_.commandMCS);
}
inline bool Cycle::StartCenterWashLeg(CenterWashStage stage) noexcept
{
    auto& work=returnGapWork_;
    const Point8* end=nullptr;
    Phase phase=Phase::Idle;
    switch(stage){
    case CenterWashStage::ToCenter:end=&flushWaypoint_;phase=Phase::FlushToCenter;break;
    case CenterWashStage::ToRadialTop:end=&work.centerWashTop;phase=Phase::FlushToCenter;break;
    case CenterWashStage::Lift:end=&work.centerWashTop;phase=Phase::FlushLift;break;
    case CenterWashStage::ReturnAxis:
        end=work.returnPhase==Phase::FlushFromCenter?&flushWaypoint_:&work.workAnchor;
        phase=Phase::FlushReturn;break;
    case CenterWashStage::ReturnToWork:end=&work.workAnchor;phase=Phase::FlushFromCenter;break;
    default:return false;
    }
    work.centerStage=stage;
    work.returning=stage==CenterWashStage::ReturnAxis||stage==CenterWashStage::ReturnToWork;
    return *end!=output_.commandMCS&&InsideTravel(*end)&&StartFlushLine(*end,phase);
}
inline bool Cycle::ContinueCenterWash() noexcept
{
    // Called only after the physical stop/zero dwell for the previous leg.
    const auto stage=returnGapWork_.centerStage;
    const auto& point=output_.commandMCS;
    if(point!=leg_.end)return false;
    if(stage==CenterWashStage::ToCenter){
        if(point!=flushWaypoint_)return false;
        if(point!=returnGapWork_.centerWashTop)return StartCenterWashLeg(CenterWashStage::Lift);
        if(PreviousFlushPlanned()&&!previousFlush_.rejoined)return StartPreviousFlush();
        return StartCenterWashLeg(CenterWashStage::ReturnToWork);
    }
    if(stage==CenterWashStage::ToRadialTop)
        return point==returnGapWork_.centerWashTop&&StartCenterWashLeg(CenterWashStage::ReturnToWork);
    if(stage==CenterWashStage::Lift){
        if(point!=returnGapWork_.centerWashTop)return false;
        if(PreviousFlushPlanned()&&!previousFlush_.rejoined)return StartPreviousFlush();
        if(point==returnGapWork_.workAnchor){returnGapWork_.centerStage=CenterWashStage::None;return true;}
        return StartCenterWashLeg(CenterWashStage::ReturnAxis);
    }
    if(stage==CenterWashStage::ReturnAxis){
        if(returnGapWork_.returnPhase==Phase::FlushFromCenter&&point!=flushWaypoint_)return false;
        if(point!=returnGapWork_.workAnchor)return StartCenterWashLeg(CenterWashStage::ReturnToWork);
    }else if(stage!=CenterWashStage::ReturnToWork)return false;
    if(point!=returnGapWork_.workAnchor)return false;
    returnGapWork_.centerStage=CenterWashStage::None;
    return true;
}
inline void Cycle::CaptureReturnGapWash(const Input& input) noexcept
{
    const double tolerance=8.0*(std::max)(LegCoordinateError(),request_.geometry.arithmeticErrorBoundMm);
    if(!returnGapWork_.active||!returnGapWork_.washing||leg_.speed!=0.0)
    {Fail(Fault::Numeric);return;}
    if(returnGapWork_.b2RootAnchor>0.0&&returnGapWork_.returnPhase==Phase::FlushPathReturn){
        if(!CaptureB2ReturnWash()&&!output_.faulted)Fail(Fault::Numeric);
        return;
    }
    const bool centerWash=CenterReturnWashEnabled();
    double axialHeight=0.0;
    Point3 axis{};
    if(centerWash){
        if(!CenterReturnWashRouteValid()){Fail(Fault::Numeric);return;}
        const auto& path=returnGapWork_.pathLeg;
        double p=0.0,v=0.0,a=0.0;
        if(output_.commandMCS!=path.start&&output_.commandMCS!=path.end&&
           (!ProjectReturnLeg(path,p,v,a)||v!=0.0)){Fail(Fault::Numeric);return;}
        if(request_.retreatMode==2U&&NCG76SphereRetreat::UsesRadialClearance(request_.geometry)){
            auto& work=returnGapWork_;
            work.workLeg=leg_;work.workAnchor=output_.commandMCS;
            const bool onSpoke=work.returnPhase==Phase::FlushFromCenter;
            const Point8& hub=onSpoke?flushWaypoint_:work.workAnchor;
            if(!PlanRadialB2(work.workAnchor,hub,work.centerWashTop)){Fail(Fault::FlushPathEndpoint);return;}
            feedback_.flushCheckpointSaved=true;
            if(work.workAnchor!=hub){if(!StartCenterWashLeg(CenterWashStage::ToCenter))Fail(Fault::Numeric);return;}
            if(hub!=work.centerWashTop){if(!StartCenterWashLeg(CenterWashStage::Lift))Fail(Fault::Numeric);return;}
            if(PreviousFlushPlanned()){
                work.centerStage=CenterWashStage::Lift;
                (void)StartPreviousFlush();return;
            }
            // The last fractional pulse vanished during braking. Preserve the due E5.
            flushHighWater_=work.previousFlushHighWater;feedback_.flushRequestSequence=flushHighWater_;
            feedback_.flushActive=feedback_.flushCheckpointSaved=false;
            feedback_.flushOrigin=static_cast<std::uint8_t>(FlushOrigin::None);
            feedback_.phase=Phase::ReturnGapMachining;work.washing=false;RefreshOutput();return;
        }
        previousFlush_=PreviousFlushState{};
        Point3 offset{};
        if(!NCG76OrbitContour::CenterFlushAxis(request_.geometry,axis)){Fail(Fault::Numeric);return;}
        for(unsigned i=0U;i<3U;++i)offset[i]=output_.commandMCS[i]-flushTop_[i];
        axialHeight=NCG76SphereRuntimeGeometry::Detail::Dot(offset,axis);
        if(!std::isfinite(axialHeight)||axialHeight<-tolerance){Fail(Fault::Numeric);return;}
    }
    if((centerWash?axialHeight:leg_.position)<=tolerance){
        // Rounding at the old top can remove the final resolvable stroke
        // while braking. No wash was issued: retain the same due request,
        // and let legal GAP progress make room before accepting it again.
        flushHighWater_=returnGapWork_.previousFlushHighWater;
        feedback_.flushRequestSequence=flushHighWater_;
        feedback_.flushActive=feedback_.flushCheckpointSaved=false;
        feedback_.flushOrigin=static_cast<std::uint8_t>(FlushOrigin::None);
        feedback_.phase=Phase::ReturnGapMachining;returnGapWork_.washing=false;
        RefreshOutput();return;
    }
    returnGapWork_.workLeg=leg_;returnGapWork_.workAnchor=output_.commandMCS;
    if(centerWash){
        // On the radial return the local prefix alone may have no axial
        // clearance at all. Retrace the actual corner before the old top.
        const auto& anchor=returnGapWork_.workAnchor;
        const bool corner=returnGapWork_.returnPhase==Phase::FlushFromCenter&&anchor!=flushWaypoint_;
        CenterWashStage first=corner?CenterWashStage::ToCenter:CenterWashStage::Lift;
        auto& top=returnGapWork_.centerWashTop;
        top=flushTop_;
        const double requested=feedback_.flushSelectedHeightMm;
        if(!Detail::Positive(requested)){Fail(Fault::Numeric);return;}
        if(NCG76OrbitContour::IsRadial(request_.geometry)&&corner){
            // A radial E5 height is measured from the hub. The reverse spoke
            // itself may rise more than E6; it still completes before the lift.
            Point3 hubToTop{};
            for(unsigned a=0U;a<3U;++a)hubToTop[a]=flushWaypoint_[a]-flushTop_[a];
            const double available=NCG76SphereRuntimeGeometry::Detail::Dot(hubToTop,axis);
            if(!Detail::Positive(available)){Fail(Fault::Numeric);return;}
            axialHeight=(std::min)(available,requested);
            if(requested<available-tolerance)for(unsigned a=0U;a<3U;++a)
                top[a]=flushWaypoint_[a]-axis[a]*requested;
            if(!InsideTravel(top)){Fail(Fault::TravelLimit);return;}
        }else if(requested<axialHeight-tolerance){
            // Locate the requested axial lift on one of the two known lines.
            // Do not interpolate across the intervening corner.
            Point3 offset{};
            for(unsigned a=0U;a<3U;++a)offset[a]=anchor[a]-flushWaypoint_[a];
            const double cornerLift=corner?NCG76SphereRuntimeGeometry::Detail::Dot(offset,axis):0.0;
            if(!std::isfinite(cornerLift)||cornerLift<-tolerance||cornerLift>axialHeight+tolerance)
            {Fail(Fault::Numeric);return;}
            const Point8* from=&anchor;
            const Point8* to=&flushTop_;
            double amount=requested,span=axialHeight;
            if(corner&&requested<=cornerLift){
                to=&flushWaypoint_;span=cornerLift;first=CenterWashStage::ToRadialTop;
            }else if(corner){
                from=&flushWaypoint_;span-=cornerLift;amount-=cornerLift;
            }
            if(!Detail::Positive(span)||!Detail::Positive(amount)||amount>span)
            {Fail(Fault::Numeric);return;}
            const double fraction=amount/span;
            top=*to;
            if(fraction!=1.0)for(unsigned a=0U;a<3U;++a)top[a]=(*from)[a]+fraction*((*to)[a]-(*from)[a]);
            for(unsigned a=0U;a<3U;++a)offset[a]=anchor[a]-top[a];
            axialHeight=NCG76SphereRuntimeGeometry::Detail::Dot(offset,axis);
            if(!InsideTravel(top)||!Detail::Positive(axialHeight)||std::fabs(axialHeight-requested)>tolerance)
            {Fail(Fault::Numeric);return;}
        }
        feedback_.flushSelectedHeightMm=axialHeight;
        feedback_.flushCheckpointSaved=true;
        if(!StartCenterWashLeg(first))Fail(Fault::Numeric);
        return;
    }
    // A local wash is the already-admitted return prefix, bounded by its old
    // top. E6 can shorten this prefix but cannot extend the frozen envelope.
    returnGapWork_.retreatPosition=(std::max)(0.0,leg_.position-feedback_.flushSelectedHeightMm);
    feedback_.flushSelectedHeightMm=leg_.position-returnGapWork_.retreatPosition;
    returnGapWork_.returning=false;feedback_.flushCheckpointSaved=true;
    if(!StartReturnGapWashLeg(false))Fail(Fault::Numeric);
    (void)input;
}
inline void Cycle::ContinueReturnGapMachining(const Input& input) noexcept
{
    if(!returnGapWork_.active||leg_.speed!=0.0){Fail(Fault::Numeric);return;}
    if(returnGapWork_.washing){
        if(returnGapWork_.b2WashActive){
            const double station=flushPathLegEnd_;
            feedback_.flushPathStationMm=station;
            if(!returnGapWork_.returning&&station==flushPathTarget_){
                if(PreviousFlushPlanned()&&!previousFlush_.rejoined){(void)StartPreviousFlush();return;}
                returnGapWork_.returning=true;flushRouteIndex_=1U;
            }
            if(!returnGapWork_.returning||station<feedback_.flushAnchorStationMm){
                (void)StartFlushPathLeg(!returnGapWork_.returning);return;
            }
            if(station!=feedback_.flushAnchorStationMm){Fail(Fault::Numeric);return;}
            RestoreB2ReturnEnvelope();
            flushPathLegStart_=returnGapWork_.b2WorkSpanStart;
            flushPathLegEnd_=returnGapWork_.b2WorkSpanEnd;
        }else if(returnGapWork_.centerStage!=CenterWashStage::None){
            if(!ContinueCenterWash()){Fail(Fault::Numeric);return;}
            if(returnGapWork_.centerStage!=CenterWashStage::None)return;
        }else if(!returnGapWork_.returning){
            returnGapWork_.returning=true;
            if(!StartReturnGapWashLeg(true))Fail(Fault::Numeric);
            return;
        }
        if(output_.commandMCS!=returnGapWork_.workAnchor){Fail(Fault::Numeric);return;}
        leg_=returnGapWork_.pathLeg;leg_.position=returnGapWork_.workLeg.position;
        leg_.speed=leg_.accelerationNow=0.0;leg_.approachProfile=false;
        feedback_.phase=Phase::ReturnGapMachining;feedback_.flushCheckpointSaved=false;
        returnGapWork_.washing=returnGapWork_.returning=false;
        returnGapLatched_=false;returnGapAwaitingSend_=true;returnGapHandoffTick_=input.tick;
        RefreshOutput();return;
    }
    const bool b2=returnGapWork_.b2RootAnchor>0.0&&returnGapWork_.returnPhase==Phase::FlushPathReturn;
    if(output_.commandMCS==savedAnchor_&&(!b2||flushPathLegEnd_==returnGapWork_.b2RootAnchor)){
        const bool history=feedback_.gapHistoryActive;
        if(history&&!SameParentHistoryFlushAvailable(savedLeg_)){Fail(Fault::Numeric);return;}
        leg_=savedLeg_;leg_.speed=leg_.accelerationNow=0.0;
        if(!StartProfile(leg_)){Fail(Fault::Numeric);return;}
        if(history)feedback_.phase=Phase::GapHistory;
        else feedback_.phase=feedback_.nominalPhase=savedPhase_;
        feedback_.flushCheckpointSaved=false;
        returnGapWork_=ReturnGapWorkState{};
        if(history&&machiningTime_.totalExpired)BeginTimeLimitStop(input);
        else RefreshOutput();
        return;
    }
    // At a real route corner the existing fresh-zero dwell precedes the
    // next legal return leg. Never replace a retained arc with a chord.
    if(returnGapWork_.returnPhase==Phase::FlushPathReturn){
        feedback_.flushPathStationMm=flushPathLegEnd_;
        if(feedback_.flushPathStationMm>=feedback_.flushAnchorStationMm||!StartFlushPathLeg(false))
        {Fail(Fault::Numeric);return;}
    }else if(returnGapWork_.returnPhase==Phase::FlushReturn&&EffectiveFlushRouteMode()>=3U){
        if(!StartFlushLine(savedAnchor_,Phase::FlushFromCenter)){Fail(Fault::Numeric);return;}
    }else {Fail(Fault::Numeric);return;}
    const Phase returnPhase=feedback_.phase;
    Leg next=leg_;next.flushAxisLimits=false;
    // This continuation is machining on a new return leg. Preserve its own
    // pump and geometry limits while applying the original block's F again.
    if(IsPhysicalOrbit(request_)&&request_.nominalFeedCapMmMin>0.0)
        next.speedLimit=(std::min)(next.speedLimit,request_.nominalFeedCapMmMin/60.0);
    const double circleBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
    const bool curved=next.circle||next.growth;
    next.acceleration=curved?circleBudget:request_.accelerationMmS2;
    next.deceleration=curved?circleBudget:request_.decelerationMmS2;
    if(!LimitNativeLine(next)){Fail(Fault::Numeric);return;}
    next.speed=next.accelerationNow=0.0;next.approachProfile=false;
    returnGapWork_.pathLeg=next;returnGapWork_.returnPhase=returnPhase;
    leg_=next;feedback_.phase=Phase::ReturnGapMachining;feedback_.flushCheckpointSaved=false;
    RefreshOutput();
}
inline bool Cycle::CanReturnGapPrevious() const noexcept
{
    if(feedback_.holdActive||(feedback_.gapHistoryActive&&returnGapAwaitingSend_)||
       leg_.position!=0.0||leg_.speed!=0.0||
       (feedback_.phase!=Phase::ReturnGapMachining&&!ReturnGapControlActive()))return false;
    if(BorrowedFlushGeometry())return CanReverseBorrowedReturn();
    if(CanReenterBorrowedReturn())return true;
    const Phase role=returnGapWork_.active?returnGapWork_.returnPhase:feedback_.phase;
    if(returnGapWork_.active&&returnGapWork_.washing)return false;
    if(role==Phase::FlushPathReturn)return flushPathLegStart_>flushPathTarget_;
    return role==Phase::FlushFromCenter&&EffectiveFlushRouteMode()>=3U&&
        output_.commandMCS==flushWaypoint_&&flushWaypoint_!=flushTop_;
}
inline void Cycle::ContinueReturnGapPrevious(const Input& input) noexcept
{
    if(leg_.speed!=0.0){Fail(Fault::Numeric);return;}
    if(BorrowedFlushGeometry()){
        if(!ReverseBorrowedReturn())Fail(Fault::Numeric);
        return;
    }
    if(CanReenterBorrowedReturn()){
        if(!ReenterBorrowedReturn())Fail(Fault::Numeric);
        return;
    }
    if(EffectiveFlushRouteMode()==2U){
        feedback_.flushPathStationMm=flushPathLegStart_;
        if(!StartFlushPathLeg(true)){Fail(Fault::Numeric);return;}
        std::swap(flushPathLegStart_,flushPathLegEnd_);
        feedback_.flushPathStationMm=flushPathLegEnd_;flushRouteIndex_=1U;
    }else{
        if(!StartFlushLine(flushTop_,Phase::FlushLift)){Fail(Fault::Numeric);return;}
        flushRouteIndex_=2U;
    }
    Leg next=leg_;std::swap(next.start,next.end);
    if(next.circle)std::swap(next.circleStartAngle,next.circleEndAngle);
    if(next.growth)std::swap(next.growthFrom,next.growthTo);
    next.position=next.length;next.speed=next.accelerationNow=0.0;next.approachProfile=false;
    const Phase role=EffectiveFlushRouteMode()==2U?Phase::FlushPathReturn:Phase::FlushReturn;
    // Reversing an outward construction must not accidentally inherit its
    // different E-code feed/ramp as the permanent return ceiling.
    next.speedLimit=(std::min)(FlushFeed(role)/60.0,request_.velocityCapMmS);
    Native6 native{};
    const bool curved=next.circle||next.growth;
    if(!curved&&!NativeRatio(next,native)){Fail(Fault::Numeric);return;}
    next.acceleration=FlushAcceleration(next.speedLimit,curved,curved?nullptr:&native);
    next.deceleration=FlushDeceleration(next.speedLimit,curved,curved?nullptr:&native);
    if(returnGapWork_.active){
        next.flushAxisLimits=false;next.speedLimit=(std::min)(next.speedLimit,savedLeg_.speedLimit);
        const double circleBudget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        next.acceleration=curved?circleBudget:request_.accelerationMmS2;
        next.deceleration=curved?circleBudget:request_.decelerationMmS2;
        if(!LimitNativeLine(next)){Fail(Fault::Numeric);return;}
        returnGapWork_.pathLeg=next;returnGapWork_.returnPhase=role;
        feedback_.phase=Phase::ReturnGapMachining;
    }else {
        if(!LimitNativeLine(next)){Fail(Fault::Numeric);return;}
        feedback_.phase=role;returnGapLatched_=true;
    }
    leg_=next;RefreshOutput();(void)input;
}
} // namespace NCG76SphereCycle
