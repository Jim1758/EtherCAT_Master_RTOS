#pragma once
#include "NCG76BallFlushRoute.h"

// A retained P50 layer uses its own spoke and a visited section of its ring.
// A ball scan uses its current spiral or meridian all the way to the pole.
// Local stations increase from the initial entry toward the captured point.
namespace NCG76CenterB2Route {
namespace G=NCG76SphereRuntimeGeometry;
namespace Ret=NCG76SphereRetreat;
namespace Orbit=NCG76OrbitContour;
using Geometry=Ret::Geometry;
using Point8=Ret::Point8;
using Span=Ret::Span;
using Stage=Ret::Stage;
struct Route {
    double lead=0.0,spoke=0.0,arc=0.0,depth=0.0;
    unsigned layer=0U,outwardLayer=0U;
    bool sphere=false,returnSpoke=false,reverseRing=false,spiral=false;
};
inline bool SupportsBallArm(const Geometry& g) noexcept
{return G::SphericalSpiralMode(g)!=0U||Orbit::IsBallMeridian(g);}
inline bool Valid(const Route& r) noexcept
{
    const double seam=r.lead+r.spoke,total=seam+r.arc;
    if(!std::isfinite(r.depth)||r.depth<=0.0||r.lead<=0.0||r.lead>r.depth||!std::isfinite(total))return false;
    if(r.spiral)return r.lead==r.depth&&r.spoke>0.0&&seam>r.lead&&
        (r.reverseRing?(r.arc>0.0&&total>seam):r.arc==0.0);
    if(!r.sphere)return r.spoke>0.0&&seam>r.lead&&r.arc==0.0&&r.lead==r.depth&&r.outwardLayer%2U==1U;
    if(r.spoke==0.0)return r.arc==0.0&&!r.returnSpoke&&!r.reverseRing;
    return r.spoke>0.0&&seam>r.lead&&
        (r.arc==0.0?!r.reverseRing:r.arc>0.0&&total>seam&&!r.returnSpoke);
}
inline bool LayerShaftStation(const Geometry& g,unsigned layer,double& station) noexcept
{
    G::Layer here{};
    if(!G::LayerAt(g,layer,here))return false;
    station=g.travelMm-(g.radiusMm-here.depthMm);
    if(station<=g.arithmeticErrorBoundMm||station>g.travelMm)return false;
    Span shaft{};Point8 projection{},center{};
    return Ret::GetSpan(g,Stage::InitialDepth,0U,shaft)&&
        Ret::Evaluate(g,shaft,station/g.travelMm,projection,center)&&
        Orbit::Detail::SameFixed(projection,here.center)&&
        Orbit::Detail::Distance(projection,here.center)<=g.arithmeticErrorBoundMm;
}
inline bool Describe(const Geometry& g,Stage stage,unsigned layer,unsigned piece,Route& r,bool& outward) noexcept
{
    r=Route{};outward=false;
    if(!g.valid||piece!=Ret::NoPiece)return false;
    if(g.kind==G::Kind::Sphere){
        if(g.radiusLaw!=G::RadiusLaw::Linear||layer>=g.circleLayerCount)return false;
        r.sphere=true;r.layer=layer;r.depth=g.travelMm;
        if(stage==Stage::InitialRetreat||stage==Stage::AdvanceCenter){
            // Both endpoints are on the shaft already machined by InitialDepth.
            double here=0.0,next=0.0;
            if(!LayerShaftStation(g,layer,here)||
               (stage==Stage::AdvanceCenter&&!LayerShaftStation(g,layer+1U,next)))return false;
            r.lead=r.depth;
            return Valid(r);
        }
        const bool full=g.quadrantMask==15U;
        if(stage!=Stage::CircleEntry&&stage!=Stage::ReturnCenter&&(stage!=Stage::Orbit||!full))return false;
        G::Layer here{};
        if(!G::LayerAt(g,layer,here)||!LayerShaftStation(g,layer,r.lead))return false;
        r.spoke=here.radiusMm;r.arc=full?here.arcLengthMm:0.0;
        outward=stage!=Stage::ReturnCenter;
        r.returnSpoke=!full&&!outward;
        return Valid(r);
    }
    if(G::SphericalSpiralMode(g)!=0U){
        // The initial axial plunge already has an unambiguous B2 station.
        if(layer!=0U||(stage!=Stage::Orbit&&stage!=Stage::ReturnCenter))return false;
        r.spiral=true;r.lead=r.depth=g.travelMm;r.spoke=NCG76P51::Length(g.sphericalSpiral);
        outward=stage==Stage::Orbit;
        return Valid(r);
    }
    const bool finish=stage==Stage::ContourFinish;
    if(!Orbit::IsBallMeridian(g)||(!finish&&stage!=Stage::ContourNominal)||
       (finish&&!Orbit::FinishEnabled(g)))return false;
    unsigned ray=0U;
    if(!Orbit::BallRadial::Stroke(g,finish,layer,ray,outward))return false;
    r.layer=layer;r.outwardLayer=1U+2U*ray;
    r.lead=r.depth=g.arcNormal[0];r.spoke=g.arcSweepRad;
    return Valid(r);
}
inline bool Eligible(const Geometry& g,Stage stage,unsigned layer,unsigned piece) noexcept
{
    Route r{};bool outward=false;
    return Describe(g,stage,layer,piece,r,outward);
}
inline bool Bind(const Geometry& g,Stage stage,unsigned layer,unsigned piece,double progress,double length,
    Route& out,double& station,bool completedLayerPreviously=false) noexcept
{
    out=Route{};station=0.0;
    Route r{};bool outward=false;
    if(!Describe(g,stage,layer,piece,r,outward)||!std::isfinite(length)||!(length>0.0)||
       !std::isfinite(progress)||progress<0.0||progress>length)return false;
    const double remaining=length-progress;
    if(r.spiral){
        if(length!=r.spoke)return false;
        const double growth=g.sphericalSpiral.growthLengthMm;
        const double material=outward?progress:remaining;
        const double toClosure=outward?remaining:progress;
        // A full rim has the same endpoint as the growth seam. Its other
        // side is available after an actual closure or a previous full pass.
        if((!outward||completedLayerPreviously||toClosure==0.0)&&toClosure<material-growth){
            r.spoke=growth;r.arc=length-growth;r.reverseRing=true;
            const double seam=r.lead+growth;
            if(!Valid(r)||!NCG76BallFlushRoute::MapStation(seam,seam+r.arc,toClosure,
                material-growth,r.arc,station))return false;
            out=r;return true;
        }
    }
    // A restricted ring can exit on a different spoke than its entry. During
    // the first return, only the outer part already traversed has clearance.
    if(r.returnSpoke&&remaining>0.0&&!completedLayerPreviously)return false;
    if(r.sphere&&r.spoke==0.0){
        double here=0.0,lo=0.0,hi=r.depth;
        if(!LayerShaftStation(g,layer,here))return false;
        if(stage==Stage::InitialRetreat)lo=here;
        else if(stage==Stage::AdvanceCenter){
            lo=here;
            if(!LayerShaftStation(g,layer+1U,hi))return false;
        }else return false;
        if(!(hi>lo)||!NCG76BallFlushRoute::MapStation(lo,hi,
            stage==Stage::AdvanceCenter?progress:remaining,stage==Stage::AdvanceCenter?remaining:progress,
            length,station))return false;
        out=r;return true;
    }
    const bool circle=r.sphere&&stage==Stage::Orbit;
    const double seam=r.lead+r.spoke,begin=circle?seam:r.lead,end=circle?seam+r.arc:seam;
    if(circle&&progress==length){
        Point8 start{},finish{};G::Point3 tangent{},curvature{};
        if(!G::CircleAt(g,layer,0.0,start,tangent,curvature)||
           !G::CircleAt(g,layer,G::TwoPi,finish,tangent,curvature)||
           std::memcmp(start.data(),finish.data(),sizeof(double)*start.size())!=0)return false;
        station=seam;
    }else{
        // Only a prior completed ring proves the forward arc on a later pass.
        r.reverseRing=circle&&completedLayerPreviously&&remaining<progress;
        if(r.reverseRing)outward=false;
        if(!NCG76BallFlushRoute::MapStation(begin,end,outward?progress:remaining,
            outward?remaining:progress,length,station))return false;
    }
    out=r;return true;
}
inline bool SpanAt(const Geometry& g,const Route& r,double station,bool reverse,Span& nominal,Span& local) noexcept
{
    nominal=Span{};local=Span{};
    const double seam=r.lead+r.spoke,total=seam+r.arc;
    if(!Valid(r)||!g.valid||!std::isfinite(station)||station<0.0||station>total)return false;
    if(r.spiral){
        if(G::SphericalSpiralMode(g)==0U||r.depth!=g.travelMm)return false;
        const double length=NCG76P51::Length(g.sphericalSpiral),growth=g.sphericalSpiral.growthLengthMm;
        if(r.reverseRing?(r.spoke!=growth||r.arc!=length-growth):r.spoke!=length)return false;
    }else if(r.sphere?(g.kind!=G::Kind::Sphere||g.radiusLaw!=G::RadiusLaw::Linear||r.depth!=g.travelMm||
           r.layer>=g.circleLayerCount||(r.arc>0.0&&g.quadrantMask!=15U)):
                 (!Orbit::IsBallMeridian(g)||r.depth!=g.arcNormal[0]||r.spoke!=g.arcSweepRad))return false;
    const bool axial=r.spoke==0.0||station<r.lead||(station==r.lead&&reverse);
    const bool circle=r.arc>0.0&&(station>seam||(station==seam&&!reverse));
    const Stage spoke=r.returnSpoke?Stage::ReturnCenter:Stage::CircleEntry;
    const Stage stage=r.spiral?(axial?Stage::InitialDepth:Stage::Orbit):
        r.sphere?(axial?Stage::InitialDepth:circle?Stage::Orbit:spoke):Stage::ContourNominal;
    const unsigned layer=axial?0U:r.sphere?r.layer:r.outwardLayer;
    const double expected=axial?r.depth:circle?r.arc:r.spoke;
    const double nominalLength=r.spiral&&!axial?NCG76P51::Length(g.sphericalSpiral):expected;
    if(!Ret::GetSpan(g,stage,layer,nominal)||nominal.length!=nominalLength)return false;
    local=nominal;
    local.start=axial?0.0:circle?seam:r.lead;
    local.end=axial?r.lead:circle?total:seam;
    local.length=axial?r.lead:expected;
    return true;
}
// P50's axial span is the prefix [0,lead] of the original [0,depth] shaft.
inline double NominalFraction(const Route& r,const Span& nominal,const Span& local,double station) noexcept
{
    if(r.sphere&&nominal.stage==Stage::InitialDepth)return station/r.depth;
    const double fraction=Ret::Fraction(local,station);
    if(r.spiral&&r.reverseRing&&nominal.stage==Stage::Orbit){
        // For a shortened rim, its local start is the closed endpoint of
        // the original curve. The separately settled growth stroke starts
        // at the same physical point, at the original open seam.
        if(local.start==r.lead)return (fraction*r.spoke)/nominal.length;
        return 1.0-(fraction*r.arc)/nominal.length;
    }
    const bool reversed=(nominal.stage==Stage::Orbit&&r.reverseRing)||
        (nominal.stage==Stage::ReturnCenter&&r.returnSpoke);
    return reversed?1.0-fraction:fraction;
}
inline bool PointAt(const Geometry& g,const Route& r,double station,Point8& point) noexcept
{
    Span nominal{},local{};Point8 center{};
    // At the hub select the actual start point of the authored outward spoke.
    if(!SpanAt(g,r,station,station!=r.lead,nominal,local))return false;
    if(r.spiral&&r.reverseRing&&station==r.lead+r.spoke){
        G::Point3 tangent{},curvature{};
        return G::SphericalSpiralAt(g,g.sphericalSpiral.growthLengthMm,point,tangent,curvature);
    }
    return Ret::Evaluate(g,nominal,NominalFraction(r,nominal,local,station),point,center);
}
inline bool NominalStation(const Geometry& g,const Route& r,double station,double& mapped) noexcept
{
    Span nominal{},local{};
    if(!SpanAt(g,r,station,true,nominal,local))return false;
    if(local.start==0.0){mapped=station;return true;}
    const double fraction=NominalFraction(r,nominal,local,station);
    return NCG76BallFlushRoute::MapStation(nominal.start,nominal.end,fraction,1.0-fraction,1.0,mapped);
}
inline bool Plan(const Route& r,double station,double requested,double& floor,double& applied) noexcept
{
    floor=0.0;applied=0.0;
    if(!Valid(r)||!std::isfinite(station)||station<=0.0||station>(r.lead+r.spoke)+r.arc||
       !std::isfinite(requested)||requested<=0.0)return false;
    const double origin=(std::min)(station,r.lead);
    applied=(std::min)(origin,requested);floor=origin-applied;
    return floor>=0.0&&floor<origin;
}
}
