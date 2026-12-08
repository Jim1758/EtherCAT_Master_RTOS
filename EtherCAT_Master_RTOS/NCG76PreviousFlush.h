#pragma once
// Included after Cycle. An E5 B2 excursion borrows only the immutable, joined
// history already admitted for this RT parent. The scalar stations below are
// local to the identified NC block, including where two blocks cross in XYZ.
namespace NCG76SphereCycle
{
inline bool Cycle::PreviousFlushTotal(const NCG76SphereRuntimeGeometry::Geometry& g,double& total) const noexcept
{
    if(NCG76SphereRetreat::UsesRadialClearance(g))
        return EDM384Axes::LinearDistance(g.frame.translation.axisIdentity,g.startMCS,g.endMCS,total);
    return RecoveryTotal(g,total);
}
inline bool Cycle::PreviousFlushPoint(const NCG76SphereRuntimeGeometry::Geometry& g,
    double station,Point8& point) const noexcept
{
    double total=0.0;
    if(!PreviousFlushTotal(g,total)||!std::isfinite(station)||station<0.0||station>total)return false;
    if(station==0.0){point=g.startMCS;return true;}
    if(station==total){point=g.endMCS;return true;}
    if(NCG76SphereRetreat::UsesRadialClearance(g)){
        point=NCG76OrbitContour::Radial::Center(g,station/total);
        return Detail::Finite(point);
    }
    NCG76SphereRetreat::Span span{};Point8 center{};
    return NCG76SphereRetreat::Locate(g,station,true,span)&&
        NCG76SphereRetreat::Evaluate(g,span,NCG76SphereRetreat::Fraction(span,station),point,center);
}
inline double Cycle::PlanPreviousFlush(double requested,double local,PreviousFlushState& plan,bool allowLocalPartial) const noexcept
{
    plan=PreviousFlushState{};
    if(!Detail::Positive(requested)||!std::isfinite(local)||local<0.0)return 0.0;
    const bool physical=request_.physicalZManual&&request_.retreatMode==2U;
    const bool partial=allowLocalPartial||physical||LayeredSphereWash()||NCG76OrbitContour::IsBallRadial(request_.geometry)||request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||
        (!feedback_.gapHistoryActive&&NCG76OrbitContour::IsZeroDepthExpansion(request_.geometry));
    plan.localDistance=RetainedFlushHeight(request_.geometry,local,requested,partial);
    if(plan.localDistance==requested||!physical||finish_.forcedFlush)return plan.localDistance;
    // The first historical point must be reached using the full local prefix.
    // A sub-resolution nonzero local span cannot be bridged through a chord.
    if(local>0.0&&plan.localDistance==0.0)return 0.0;
    double available=plan.localDistance;
    for(unsigned i=recovery_.historyCount;i>0U&&available<requested;--i){
        const auto& g=recovery_.history[i-1U];
        double total=0.0;
        if(!PreviousFlushTotal(g,total)||!std::isfinite(total)||total<0.0)break;
        if(total==0.0){
            if(g.startMCS!=g.endMCS)break;
            continue;
        }
        const double remaining=requested-available;
        const double take=RetainedFlushHeight(g,total,remaining,true);
        if(take<=0.0)break;
        const double floor=total-take;
        const double actual=total-floor;
        if(!(floor>=0.0&&floor<total)||std::fabs(actual-take)>
            (std::min)(g.arithmeticErrorBoundMm,take/64.0))break;
        available+=actual;++plan.used;plan.planned=true;plan.firstOrdinal=i-1U;plan.floor=floor;
        if(take==remaining)break;
    }
    return available;
}
inline bool Cycle::PlanRadialB2(const Point8& anchor,const Point8& hub,Point8& top) noexcept
{
    const auto& g=request_.geometry;
    double depth=0.0;
    if(!EDM384Axes::LinearDistance(g.frame.translation.axisIdentity,g.startMCS,hub,depth)||
        !std::isfinite(depth)||depth<0.0)return false;
    // The spoke is clearance travel. E6 starts at the stopped ray's own hub.
    const double actual=PlanPreviousFlush(feedback_.flushSelectedHeightMm,depth,previousFlush_);
    const double local=previousFlush_.localDistance;
    previousFlush_.spokeDistance=NCG76OrbitContour::Detail::Distance(anchor,hub);
    if(local==depth)top=g.startMCS;
    else{
        top=hub;
        if(depth>0.0&&local>0.0)for(unsigned axis=0;axis<3U;++axis)
            top[axis]+=(g.startMCS[axis]-hub[axis])*(local/depth);
    }
    if(!InsideTravel(top))return false;
    feedback_.flushSelectedHeightMm=actual;
    feedback_.flushPreviousParentsUsed=previousFlush_.planned?
        static_cast<std::uint8_t>(previousFlush_.used):0U;
    return true;
}
inline bool Cycle::CaptureRadialB2() noexcept
{
    flushWaypoint_=savedCenter_;
    if(!PlanRadialB2(savedAnchor_,savedCenter_,flushTop_))return false;
    if(savedAnchor_!=flushWaypoint_)return StartFlushLine(flushWaypoint_,Phase::FlushToCenter);
    flushRouteIndex_=1U;
    if(flushWaypoint_!=flushTop_)return StartFlushLine(flushTop_,Phase::FlushLift);
    return previousFlush_.planned&&StartPreviousFlush();
}
inline bool Cycle::StartPreviousFlush() noexcept
{
    auto& p=previousFlush_;
    if(!p.planned||!recovery_.historyCount||output_.commandMCS!=request_.geometry.startMCS)
    {Fail(Fault::FlushPathEndpoint);return false;}
    p.active=true;p.returning=false;p.rejoined=false;p.ordinal=recovery_.historyCount-1U;
    p.outwardDistance=p.localDistance+p.spokeDistance;
    if(!PreviousFlushTotal(recovery_.history[p.ordinal],p.station)){Fail(Fault::FlushPathLocate);return false;}
    return DrivePreviousFlush(false);
}
inline bool Cycle::DrivePreviousFlush(bool returning) noexcept
{
    auto& p=previousFlush_;
    for(unsigned hops=0;hops<=recovery_.historyCount;++hops){
        const auto* parent=BorrowedFlushGeometry();
        double total=0.0;
        if(!parent||!PreviousFlushTotal(*parent,total)){Fail(Fault::FlushPathLocate);return false;}
        const auto& g=*parent;
        const double limit=returning?total:p.ordinal==p.firstOrdinal?p.floor:0.0;
        if(p.station!=limit){
            const Phase role=returning?Phase::FlushPathReturn:Phase::FlushPathRetreat;
            p.start=p.station;
            if(NCG76SphereRetreat::UsesRadialClearance(g)){
                p.end=limit;Point8 endpoint{};
                if(!PreviousFlushPoint(g,limit,endpoint)){Fail(Fault::FlushPathEndpoint);return false;}
                return StartFlushLine(endpoint,role);
            }
            NCG76SphereRetreat::Span span{};
            if(!NCG76SphereRetreat::Locate(g,p.station,!returning,span)){Fail(Fault::FlushPathLocate);return false;}
            p.end=returning?(std::min)(span.end,limit):(std::max)(span.start,limit);
            return StartFlushSpan(g,span,p.station,p.end,role);
        }
        if(returning){
            if(output_.commandMCS!=g.endMCS){Fail(Fault::FlushPathEndpoint);return false;}
            if(++p.ordinal==recovery_.historyCount){p.active=false;p.rejoined=true;return false;}
            p.station=0.0;
        }else{
            if(p.ordinal<=p.firstOrdinal||output_.commandMCS!=g.startMCS){Fail(Fault::FlushPathEndpoint);return false;}
            --p.ordinal;
            if(!PreviousFlushTotal(recovery_.history[p.ordinal],p.station)){Fail(Fault::FlushPathLocate);return false;}
        }
    }
    Fail(Fault::FlushPathLocate);return false;
}
inline double Cycle::BorrowedReturnRemaining() const noexcept
{
    if(!BorrowedFlushGeometry()||!previousFlush_.returning||leg_.length<=0.0)return -1.0;
    return (std::max)(0.0,previousFlush_.outwardDistance-
        (previousFlush_.end-previousFlush_.start)*(leg_.position/leg_.length));
}
inline bool Cycle::CanReverseBorrowedReturn() const noexcept
{
    const auto& p=previousFlush_;
    return BorrowedFlushGeometry()&&p.returning&&p.start<p.end&&
        (p.ordinal>p.firstOrdinal||p.start>p.floor);
}
inline bool Cycle::ReverseBorrowedReturn() noexcept
{
    auto& p=previousFlush_;
    if(!CanReverseBorrowedReturn())return false;
    p.station=p.start;
    return OrientPreviousFlushReturn();
}
inline bool Cycle::OrientPreviousFlushReturn() noexcept
{
    auto& p=previousFlush_;
    // Construct the immediately preceding visited span, maintain its outward
    // endpoint as the current command, then orient scalar GAP motion forward.
    const Point8 anchor=output_.commandMCS;
    if(!DrivePreviousFlush(false)||leg_.start!=anchor)return false;
    std::swap(p.start,p.end);
    p.outwardDistance+=p.end-p.start;
    std::swap(leg_.start,leg_.end);
    if(leg_.circle)std::swap(leg_.circleStartAngle,leg_.circleEndAngle);
    if(leg_.growth)std::swap(leg_.growthFrom,leg_.growthTo);
    for(double& axis:leg_.direction)axis=-axis;
    leg_.position=leg_.length;leg_.speed=leg_.accelerationNow=0.0;
    leg_.approachProfile=false;
    const auto phase=Phase::FlushPathReturn;
    leg_.speedLimit=(std::min)(FlushFeed(phase)/60.0,request_.velocityCapMmS);
    const Native6 xyz{{1.0,1.0,1.0,0.0,0.0,0.0}};
    leg_.acceleration=FlushAcceleration(leg_.speedLimit,leg_.circle,leg_.growth?&xyz:nullptr);
    leg_.deceleration=FlushDeceleration(leg_.speedLimit,leg_.circle,leg_.growth?&xyz:nullptr);
    if(leg_.circle){
        const auto& geometry=ActiveLegGeometry();
        const double budget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
        const double speed=Detail::IsHelix(geometry)?Detail::ArcCurvatureSpeed(geometry,geometry.radiusMm,budget):
            std::sqrt(budget*(leg_.length/std::fabs(leg_.circleEndAngle-leg_.circleStartAngle)));
        leg_.speedLimit=(std::min)(leg_.speedLimit,speed);
    }
    if(!LimitNativeLine(leg_))return false;
    feedback_.phase=phase;returnGapLatched_=true;RefreshOutput();return true;
}
inline bool Cycle::CanReenterBorrowedReturn() const noexcept
{
    if(!previousFlush_.rejoined||!feedback_.flushActive||!feedback_.flushCheckpointSaved||
       (returnGapWork_.active&&!returnGapWork_.washing)||leg_.position!=0.0||leg_.speed!=0.0||
       leg_.start!=request_.geometry.startMCS||output_.commandMCS!=leg_.start)return false;
    const bool settling=feedback_.phase==Phase::FlushSettle&&settleAction_==SettleAction::ReturnGapPrevious;
    if(EffectiveFlushRouteMode()==2U)
        return (settling||feedback_.phase==Phase::FlushPathReturn)&&flushRouteIndex_==1U&&flushPathLegStart_==0.0;
    const auto phase=feedback_.phase;
    if(returnGapWork_.washing){
        return ((settling||phase==Phase::FlushReturn)&&returnGapWork_.centerStage==CenterWashStage::ReturnAxis)||
            ((settling||phase==Phase::FlushFromCenter)&&returnGapWork_.centerStage==CenterWashStage::ReturnToWork&&
                flushWaypoint_==request_.geometry.startMCS);
    }
    return ((settling||phase==Phase::FlushReturn)&&flushRouteIndex_==2U)||
        ((settling||phase==Phase::FlushFromCenter)&&flushRouteIndex_==3U&&flushTop_==flushWaypoint_);
}
inline bool Cycle::ReenterBorrowedReturn() noexcept
{
    if(!CanReenterBorrowedReturn())return false;
    auto& p=previousFlush_;
    p.active=true;p.rejoined=false;p.returning=true;p.ordinal=recovery_.historyCount-1U;
    p.outwardDistance=p.localDistance+p.spokeDistance;
    if(!PreviousFlushTotal(recovery_.history[p.ordinal],p.station))return false;
    return OrientPreviousFlushReturn();
}
}
