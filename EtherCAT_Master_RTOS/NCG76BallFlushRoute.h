#pragma once
#include "NCG76SphereRetreat.h"

// Local arclength follows the original entry to the programmed hub, then
// exactly one identified outward stroke. Inward and finish observations map
// back onto that same stroke. Ray identity is essential at a common pole.
namespace NCG76BallFlushRoute {
namespace Ret=NCG76SphereRetreat;
namespace Orbit=NCG76OrbitContour;
using Geometry=Ret::Geometry;
using Point8=Ret::Point8;
using Span=Ret::Span;
using Stage=Ret::Stage;
struct Route {
    double lead=0.0,arm=0.0;
    unsigned outwardLayer=0U;
    bool spiral=false;
};
inline bool Supported(const Geometry& g) noexcept
{return g.valid&&(NCG76SphereRuntimeGeometry::SphericalSpiralMode(g)!=0U||Orbit::IsBallRadial(g));}
inline bool Valid(const Route& r) noexcept
{
    return std::isfinite(r.lead)&&r.lead>0.0&&std::isfinite(r.arm)&&r.arm>=0.0&&
        std::isfinite(r.lead+r.arm)&&(r.arm==0.0||r.lead+r.arm>r.lead);
}
inline bool Bind(const Geometry& g,Stage stage,unsigned layer,Route& out,bool& axial,bool& outward) noexcept
{
    out=Route{};axial=false;outward=false;
    if(!Supported(g))return false;
    Route r{};
    r.spiral=g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral;
    r.lead=r.spiral?g.travelMm:g.arcNormal[0];
    if(r.spiral){
        if(layer!=0U||(stage!=Stage::InitialDepth&&stage!=Stage::Orbit&&stage!=Stage::ReturnCenter))return false;
        axial=stage==Stage::InitialDepth;outward=stage!=Stage::ReturnCenter;
        if(!axial)r.arm=NCG76P51::Length(g.sphericalSpiral);
    }else{
        const bool finish=stage==Stage::ContourFinish;
        if((stage!=Stage::ContourNominal&&!finish)||(finish&&!Orbit::FinishEnabled(g)))return false;
        axial=!finish&&layer==0U;
        if(axial)outward=true;
        else{
            unsigned ray=0U;
            if(!Orbit::BallRadial::Stroke(g,finish,layer,ray,outward))return false;
            r.outwardLayer=1U+2U*ray;
            r.arm=g.arcSweepRad;
        }
    }
    if(!Valid(r)||(!axial&&!(r.arm>0.0)))return false;
    out=r;return true;
}
inline bool SpanAt(const Geometry& g,const Route& r,double station,bool reverse,Span& nominal,Span& local) noexcept
{
    nominal=Span{};local=Span{};
    if(!Supported(g)||!Valid(r)||!std::isfinite(station)||station<0.0||station>r.lead+r.arm||
       r.spiral!=(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)||
       r.lead!=(r.spiral?g.travelMm:g.arcNormal[0]))return false;
    const bool axial=r.arm==0.0||station<r.lead||(station==r.lead&&reverse);
    const Stage which=r.spiral?(axial?Stage::InitialDepth:Stage::Orbit):Stage::ContourNominal;
    if(!axial&&!r.spiral&&(r.outwardLayer==0U||r.outwardLayer%2U==0U))return false;
    if(!Ret::GetSpan(g,which,axial?0U:r.outwardLayer,nominal)||
       nominal.length!=(axial?r.lead:r.arm))return false;
    local=nominal;local.start=axial?0.0:r.lead;local.end=axial?r.lead:r.lead+r.arm;
    return true;
}
inline bool PointAt(const Geometry& g,const Route& r,double station,Point8& point) noexcept
{
    Span nominal{},local{};Point8 center{};
    return SpanAt(g,r,station,true,nominal,local)&&
        Ret::Evaluate(g,nominal,Ret::Fraction(local,station),point,center);
}
// Use native span endpoints exactly. An interior point closer to the upper
// endpoint than one absolute-station ULP must not acquire unvisited distance.
inline bool MapStation(double lo,double hi,double distanceFromLo,double distanceFromHi,double length,double& station) noexcept
{
    if(distanceFromLo==0.0){station=lo;return true;}
    if(distanceFromHi==0.0){station=hi;return true;}
    const double width=hi-lo;
    station=distanceFromLo<=distanceFromHi?std::fma(distanceFromLo/length,width,lo):
        std::fma(-distanceFromHi/length,width,hi);
    if(station==hi)station=std::nextafter(hi,lo);
    return std::isfinite(station)&&station>=lo&&station<hi;
}
inline bool Cursor(const Route& r,bool axial,bool outward,double progress,double length,double& station) noexcept
{
    station=0.0;
    if(!Valid(r)||!std::isfinite(progress)||!std::isfinite(length)||!(length>0.0)||
       progress<0.0||progress>length||(!axial&&!(r.arm>0.0))||(axial&&!outward))return false;
    const double remaining=length-progress;
    return MapStation(axial?0.0:r.lead,axial?r.lead:r.lead+r.arm,
        outward?progress:remaining,outward?remaining:progress,length,station);
}
inline bool NominalStation(const Geometry& g,const Route& r,double station,double& mapped) noexcept
{
    Span nominal{},local{};
    if(!SpanAt(g,r,station,true,nominal,local))return false;
    if(nominal.start==local.start&&nominal.end==local.end){mapped=station;return true;}
    return MapStation(nominal.start,nominal.end,station-local.start,local.end-station,
        local.end-local.start,mapped);
}
// B3 reaches the hub first, then E6 measures travel along the witnessed
// axial lead. B4 measures E6 over the same continuous route from the anchor.
inline bool Plan(const Route& r,unsigned mode,double station,double requested,double& floor,double& applied) noexcept
{
    floor=0.0;applied=0.0;
    if(!Valid(r)||(mode!=3U&&mode!=4U)||!std::isfinite(station)||!(station>0.0)||
       station>r.lead+r.arm||!std::isfinite(requested)||!(requested>0.0))return false;
    const double origin=mode==3U?(std::min)(station,r.lead):station;
    applied=(std::min)(requested,origin);
    floor=origin-applied;
    return floor>=0.0&&floor<origin&&floor<station&&applied>0.0;
}
}
