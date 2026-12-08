#pragma once
#include "EDMExecutionFeedbackChannel.h"
#include "MotionExecutionContract.h"
#include <array>
#include <cmath>
#include <cstdint>

// One RT writer, one latest NC summary. The radial/transverse error excludes
// along-path lag. XYZ following error includes it. No control input.
class MotionG76B2ArcTracking
{
public:
    using XYZ=std::array<double,3U>;
    using Axes=std::array<double,8U>;
    struct Summary {
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
        std::uint64_t session=0,sequence=0,samples=0,normalTick=0,commandTick=0,followingTick=0;
        double normalSquared=0,followingSquared=0,radialMm=0,planeMm=0,radiusMm=0;
        XYZ command{},actual{},center{};
        unsigned parentOrdinal=0;
        bool returning=false,flush=false;
    };
    void Observe(std::uint64_t session,const MotionExecutionIdentity& identity,const MotionOwnerLease& owner,
                 std::uint64_t sequence,bool returning,unsigned ordinal,std::uint64_t tick,std::uint64_t commandTick,
                 const XYZ& u,const XYZ& v,const XYZ& center,double radius,const Axes& actual,const Axes& command,
                 double pitchPerRadian=0.0,bool flush=false) noexcept
    {
        if(!session||!sequence||!identity.IsAssigned()||!owner.IsValid()||!commandTick||tick<=commandTick||tick-commandTick!=1U||!(radius>0.0)||!std::isfinite(radius))return;
        double x=0.0,y=0.0,z=0.0,follow2=0.0;
        double commandX=0.0,commandY=0.0,commandZ=0.0;
        XYZ planeNormal{};
        for(unsigned a=0;a<3U;++a){
            const double d=actual[a]-center[a],error=actual[a]-command[a];
            x+=d*u[a];y+=d*v[a];
            const unsigned b=(a+1U)%3U,c=(a+2U)%3U;
            planeNormal[a]=u[b]*v[c]-u[c]*v[b];
            z+=d*planeNormal[a];
            if(pitchPerRadian!=0.0){
                const double fromCenter=command[a]-center[a];
                commandX+=fromCenter*u[a];commandY+=fromCenter*v[a];commandZ+=fromCenter*planeNormal[a];
            }
            follow2+=error*error;
        }
        XYZ sampleCenter=center;
        if(pitchPerRadian!=0.0){
            // Project to the local turn around the preceding command. A lag
            // along the helix contributes its matching angular/axial change.
            const double angleLag=std::atan2(commandX*y-commandY*x,commandX*x+commandY*y);
            const double actualPlane=commandZ+pitchPerRadian*angleLag;
            z=(z-actualPlane)*radius/std::hypot(radius,pitchPerRadian);
            for(unsigned a=0U;a<3U;++a)sampleCenter[a]+=planeNormal[a]*actualPlane;
        }
        const double radial=std::sqrt(x*x+y*y)-radius;
        const double normal2=radial*radial+z*z;
        if(!std::isfinite(normal2)||!std::isfinite(follow2))return;
        auto& s=current_;
        if(s.session!=session||s.sequence!=sequence||s.returning!=returning||s.flush!=flush||!s.identity.Matches(identity)||
           s.identity.source!=identity.source||s.identity.sourceBlockId!=identity.sourceBlockId||!s.owner.Matches(owner)){
            Flush();
            s=Summary{};s.session=session;s.identity=identity;s.owner=owner;s.sequence=sequence;s.returning=returning;s.flush=flush;
        }
        if(!s.samples||normal2>s.normalSquared){
            s.normalSquared=normal2;s.radialMm=radial;s.planeMm=z;s.normalTick=tick;s.commandTick=commandTick;
            s.radiusMm=radius;s.center=sampleCenter;s.parentOrdinal=ordinal;
            for(unsigned a=0;a<3U;++a){s.command[a]=command[a];s.actual[a]=actual[a];}
        }
        if(!s.samples||follow2>s.followingSquared){s.followingSquared=follow2;s.followingTick=tick;}
        ++s.samples;pending_=true;
    }
    // Publish only at the end of a span of valid arc observations. Peaks
    // accumulate for this session, HOLD or flush-leg sequence, and direction.
    void Flush() noexcept
    {
        if(pending_){(void)completed_.Publish(current_);pending_=false;}
    }
    bool Read(std::uint64_t session,const MotionExecutionIdentity& identity,const MotionOwnerLease& owner,
              std::uint64_t& publication,Summary& out) const noexcept
    {
        const auto latest=completed_.Current();
        if(!latest.Ready()||latest.publication<=publication)return false;
        const auto seen=completed_.Read(out);
        if(!seen.Ready()||out.session!=session||!owner.Matches(out.owner)||!identity.Matches(out.identity)||
           identity.source!=out.identity.source||identity.sourceBlockId!=out.identity.sourceBlockId)return false;
        publication=seen.publication;return true;
    }
private:
    Summary current_{};
    EDM53::Channel<Summary,256U> completed_{};
    bool pending_=false;
};
