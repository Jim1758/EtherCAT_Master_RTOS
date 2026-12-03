#pragma once
#include "MotionCommandRing.h"
#include "MotionExecutionContract.h"
#include <array>
#include <cmath>
#include <cstdint>

// Diagnostic only. The RT owner copies events into a bounded queue; the NC
// owner formats them. No diagnostic data feeds motion or its interlocks.
class MotionG76HoldMotionTrace
{
public:
    using XYZ=std::array<double,3U>;
    enum class Phase:std::uint8_t { Move, Brake, Settle };
    enum class Event:std::uint8_t { Leg, Pace, Settle, End };
    enum class Limit:std::uint8_t { None, Tracking, TrackingZero, TrackingStopped, Approach, ActualSlow };
    struct Sample {
        std::uint64_t tick=0,nowUs=0,hold=0;
        XYZ start{},end{},actualVelocityMmMin{};
        double lengthMm=0,positionMm=0,toleranceMm=0,speedLimitMmS=0,commandMmS=0;
        double trackingConfiguredMm=0,trackingWindowMm=0;
        double followingErrorMm=0,trackingLimitMmS=0,approachLimitMmS=-1,targetMmS=0;
        bool circle=false,growth=false,polygonGrowth=false,meridian=false,returning=false,paceValid=false,atEnd=false;
        Phase phase=Phase::Move;
    };
    struct Record {
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
        std::uint64_t session=0,legTick=0,tick=0,hold=0,droppedBefore=0;
        std::uint64_t settleUs=0,zeroTargetTicks=0,stoppedTicks=0,stopCount=0;
        Sample sample{};
        double maxFollowingErrorMm=0;
        Event event=Event::Leg;
        Limit limit=Limit::None;
    };

    void Observe(std::uint64_t session,const MotionExecutionIdentity& identity,
                 const MotionOwnerLease& owner,const Sample& sample) noexcept
    {
        if(!session||!sample.hold||!sample.tick||!sample.nowUs)return;
        const bool same=leg_.legTick&&leg_.session==session&&
            leg_.sample.start==sample.start&&leg_.sample.end==sample.end&&
            leg_.sample.circle==sample.circle&&leg_.sample.growth==sample.growth&&
            leg_.sample.polygonGrowth==sample.polygonGrowth&&leg_.sample.meridian==sample.meridian&&
            leg_.sample.returning==sample.returning;
        if(sample.phase==Phase::Move&&(!same||settleSinceUs_)){
            Finish(sample.tick,sample.nowUs);
            leg_=Record{};
            leg_.session=session;leg_.legTick=sample.tick;leg_.identity=identity;leg_.owner=owner;
            leg_.sample=sample;
            lastPaceUs_=0;actualSlowSinceUs_=0;paceRows_=0;lastLimit_=Limit::None;stopped_=false;
            Emit(Event::Leg,sample);
        }
        if(!leg_.legTick||leg_.session!=session)return;
        lastTick_=sample.tick;lastUs_=sample.nowUs;lastHold_=sample.hold;
        if(sample.phase==Phase::Settle&&!settleSinceUs_){
            settleSinceUs_=sample.nowUs;
            settledAtEnd_=sample.atEnd;
            Emit(Event::Settle,sample);
        }
        if(sample.phase==Phase::Move)ObservePace(sample);
    }

    void Finish(std::uint64_t tick=0,std::uint64_t nowUs=0) noexcept
    {
        if(!leg_.legTick)return;
        const auto endUs=nowUs?nowUs:lastUs_;
        leg_.settleUs=settleSinceUs_&&endUs>=settleSinceUs_?endUs-settleSinceUs_:0;
        leg_.sample.atEnd=settledAtEnd_;
        leg_.sample.tick=tick?tick:lastTick_;
        leg_.sample.hold=lastHold_;
        Emit(Event::End,leg_.sample);
        leg_.legTick=0;
        settleSinceUs_=0;settledAtEnd_=false;
    }

    template<class Consumer> void Drain(Consumer&& consume) noexcept
    {
        Record record{};
        for(unsigned i=0;i<4U&&events_.ConsumerTryPop(record);++i)consume(record);
    }

private:
    void ObservePace(const Sample& s) noexcept
    {
        if(s.followingErrorMm>leg_.maxFollowingErrorMm)leg_.maxFollowingErrorMm=s.followingErrorMm;
        const bool interior=s.lengthMm-s.positionMm>s.toleranceMm;
        const bool tracking=s.paceValid&&interior&&s.trackingLimitMmS<=s.targetMmS&&s.targetMmS<s.speedLimitMmS;
        const bool trackingZero=tracking&&s.targetMmS==0.0;
        const bool stopped=trackingZero&&s.commandMmS==0.0;
        const bool firstStop=stopped&&!leg_.stopCount;
        if(trackingZero)++leg_.zeroTargetTicks;
        if(stopped){++leg_.stoppedTicks;if(!stopped_)++leg_.stopCount;}
        stopped_=stopped;

        const double actualSpeedUpper=std::fabs(s.actualVelocityMmMin[0])+std::fabs(s.actualVelocityMmMin[1])+
            std::fabs(s.actualVelocityMmMin[2]);
        // Only classify sustained slow feedback while the interpolation is
        // still issuing a nontrivial speed in the interior of the leg.
        const bool actualSlow=interior&&s.commandMmS>=0.5/60.0&&actualSpeedUpper<0.2*60.0*s.commandMmS;
        if(!actualSlow)actualSlowSinceUs_=0;
        else if(!actualSlowSinceUs_)actualSlowSinceUs_=s.nowUs;

        Limit limit=Limit::None;
        if(stopped)limit=Limit::TrackingStopped;
        else if(trackingZero)limit=Limit::TrackingZero;
        else if(actualSlowSinceUs_&&s.nowUs-actualSlowSinceUs_>=5000U)limit=Limit::ActualSlow;
        else if(s.paceValid&&s.targetMmS<0.5*s.speedLimitMmS){
            if(tracking)limit=Limit::Tracking;
            else if(s.approachLimitMmS==s.targetMmS)limit=Limit::Approach;
        }
        // A first actual interior stop is important even during the rate
        // window. The per-leg counters also cover unprinted transitions.
        if(firstStop||(paceRows_<10U&&limit!=lastLimit_&&s.nowUs-lastPaceUs_>=20000U)){
            lastPaceUs_=s.nowUs;lastLimit_=limit;++paceRows_;
            Emit(Event::Pace,s,limit);
        }
    }

    void Emit(Event event,const Sample& sample,Limit limit=Limit::None) noexcept
    {
        Record record=leg_;
        record.tick=sample.tick;record.hold=sample.hold;record.sample=sample;
        record.event=event;record.limit=limit;record.droppedBefore=dropped_;
        if(!events_.ProducerTryPush(record))++dropped_;
    }

    FixedCapacitySpscRing<Record,64U> events_{};
    Record leg_{};
    std::uint64_t settleSinceUs_=0,lastTick_=0,lastUs_=0,lastHold_=0,lastPaceUs_=0,actualSlowSinceUs_=0,dropped_=0;
    unsigned paceRows_=0;
    Limit lastLimit_=Limit::None;
    bool settledAtEnd_=false,stopped_=false;
};
