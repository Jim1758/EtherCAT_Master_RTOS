#pragma once
#include "EDMExecutionFeedbackChannel.h"
#include "MotionExecutionContract.h"
#include <array>
#include <cmath>
#include <cstdint>

// Per-leg evidence for the two straight portions of a proved B3 taper HOLD
// and its START return. The RT writer publishes on leaving a leg. Independent
// slots preserve both portions while a slower NC reader is between polls.
class MotionG76B3LineTracking
{
public:
    using XYZ=std::array<double,3U>;
    using Axes=std::array<double,8U>;
    enum class Leg:unsigned {HoldCone,HoldAxis,StartAxis,StartCone,Count};
    static constexpr unsigned Count=static_cast<unsigned>(Leg::Count);
    struct Summary {
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
        std::uint64_t session=0,hold=0,samples=0,settleSamples=0,actualTick=0;
        XYZ end{},command{},actual{};
        double end3DPeak=0,endAxisPeak=0,cmdEndAxisPeak=0,lineErrorSquared=0,followingSquared=0;
        Leg leg=Leg::HoldCone;
    };

    void Observe(std::uint64_t session,const MotionExecutionIdentity& identity,const MotionOwnerLease& owner,
                 std::uint64_t hold,bool returning,bool settling,std::uint64_t tick,std::uint64_t commandTick,
                 const Axes& start,const Axes& end,const Axes& actual,const Axes& command) noexcept
    {
        if(!session||!hold||!identity.IsAssigned()||!owner.IsValid()||!commandTick||
           tick<=commandTick||tick-commandTick!=1U)return;
        const bool axial=start[0]==end[0]&&start[1]==end[1];
        const Leg role=returning?(axial?Leg::StartAxis:Leg::StartCone):(axial?Leg::HoldAxis:Leg::HoldCone);
        auto& s=current_;
        if(!s.samples||s.session!=session||s.hold!=hold||s.leg!=role||!Matches(s,identity,owner)){
            Flush();
            XYZ direction{{end[0]-start[0],end[1]-start[1],end[2]-start[2]}};
            const double xy=std::hypot(direction[0],direction[1]);
            const double length=std::hypot(xy,direction[2]);
            if(!(length>0.0)||!std::isfinite(length)||(!axial&&!(xy>0.0)))return;
            for(unsigned a=0;a<3U;++a)tangent_[a]=direction[a]/length;
            // A late Z can cancel XY overshoot in a 3D projection. For a
            // cone measure past the target separately in the XY feed direction.
            endAxis_=axial?tangent_:XYZ{{direction[0]/xy,direction[1]/xy,0.0}};
            s=Summary{};s.session=session;s.hold=hold;s.leg=role;s.identity=identity;s.owner=owner;
            for(unsigned a=0;a<3U;++a)s.end[a]=end[a];
        }
        double along=0.0,past=0.0,cmdPast=0.0,follow2=0.0,normal2=0.0;
        for(unsigned a=0;a<3U;++a){
            const double d=actual[a]-s.end[a],error=actual[a]-command[a];
            along+=d*tangent_[a];past+=d*endAxis_[a];cmdPast+=(command[a]-s.end[a])*endAxis_[a];
            follow2+=error*error;
        }
        for(unsigned a=0;a<3U;++a){
            const double normal=(actual[a]-s.end[a])-along*tangent_[a];normal2+=normal*normal;
        }
        if(!std::isfinite(along)||!std::isfinite(past)||!std::isfinite(cmdPast)||
           !std::isfinite(follow2)||!std::isfinite(normal2))return;
        if(!s.samples||past>s.endAxisPeak){
            s.endAxisPeak=past;s.actualTick=tick;
            for(unsigned a=0;a<3U;++a){s.command[a]=command[a];s.actual[a]=actual[a];}
        }
        if(!s.samples||along>s.end3DPeak)s.end3DPeak=along;
        if(!s.samples||cmdPast>s.cmdEndAxisPeak)s.cmdEndAxisPeak=cmdPast;
        if(normal2>s.lineErrorSquared)s.lineErrorSquared=normal2;
        if(follow2>s.followingSquared)s.followingSquared=follow2;
        ++s.samples;if(settling)++s.settleSamples;pending_=true;
    }

    void Flush() noexcept
    {
        if(pending_){(void)completed_[static_cast<unsigned>(current_.leg)].Publish(current_);pending_=false;}
    }
    bool Read(unsigned slot,std::uint64_t session,const MotionExecutionIdentity& identity,const MotionOwnerLease& owner,
              std::uint64_t& publication,Summary& out) const noexcept
    {
        if(slot>=Count)return false;
        const auto& channel=completed_[slot];
        const auto latest=channel.Current();
        if(!latest.Ready()||latest.publication<=publication)return false;
        const auto seen=channel.Read(out);
        if(!seen.Ready()||out.session!=session||!Matches(out,identity,owner))return false;
        publication=seen.publication;return true;
    }
private:
    static bool Matches(const Summary& s,const MotionExecutionIdentity& identity,const MotionOwnerLease& owner) noexcept
    {
        return s.identity.Matches(identity)&&s.identity.sourceBlockId==identity.sourceBlockId&&
            s.identity.source==identity.source&&s.owner.Matches(owner);
    }
    Summary current_{};
    XYZ tangent_{},endAxis_{};
    std::array<EDM53::Channel<Summary,256U>,Count> completed_{};
    bool pending_=false;
};
