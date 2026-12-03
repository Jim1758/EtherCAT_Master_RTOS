#pragma once
#include "NCG76SphereRuntimeGeometry.h"
#include <algorithm>
#include <limits>

// EDM301: bounded geometry for one already-admitted P50 parent. This view
// borrows immutable Geometry; it never builds a layer array or grants motion.
namespace NCG76SphereRetreat
{
using Geometry=NCG76SphereRuntimeGeometry::Geometry;
using Point8=NCG76SphereRuntimeGeometry::Point8;
using Point3=NCG76SphereRuntimeGeometry::Point3;
enum class Stage : std::uint8_t
{InitialDepth,InitialRetreat,CircleEntry,Orbit,ReturnCenter,AdvanceCenter,ContourNominal,ContourFinish};
constexpr unsigned NoPiece=(std::numeric_limits<unsigned>::max)();
struct Span { double start=0.0,end=0.0,length=0.0;Stage stage=Stage::InitialDepth;unsigned layer=0U,pieceIndex=NoPiece; };
// An interior stopped point can round to the span's end when local arc
// distance is mapped to a global station. Upper-bound its remaining distance
// before selecting a representable station on the already visited prefix.
inline bool ConservativeEndStation(const Span& span,double length,double residual,bool allowSecondFloor,
    double& floor,double& residualUpper) noexcept
{
    const double infinity=std::numeric_limits<double>::infinity();
    const double widthUpper=std::nextafter(span.end-span.start,infinity);
    const double ratioUpper=std::nextafter(residual/length,infinity);
    residualUpper=std::nextafter(ratioUpper*widthUpper,infinity);
    if(!(widthUpper>0.0&&ratioUpper>0.0&&residualUpper>0.0)||!std::isfinite(residualUpper))return false;
    floor=std::nextafter(span.end,span.start);
    if(allowSecondFloor&&residualUpper>span.end-floor)floor=std::nextafter(floor,span.start);
    return floor>span.start&&floor<span.end&&residualUpper<=span.end-floor;
}
inline bool ValidMode(unsigned mode) noexcept {return mode==0U||mode==2U||mode==3U||mode==4U;}
inline bool ValidMode(const Geometry& geometry,unsigned mode) noexcept
{
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||NCG76OrbitContour::IsBallRadial(geometry))
        return NCG76Mode::BallRetreatAllowed(mode);
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)
        return NCG76Mode::ContourRetreatAllowed(mode,geometry.frame.physicalZManual);
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere)return ValidMode(mode);
    // A straight G01 has no radial orbit offset: its B3/B4 center is the
    // stopped machining anchor, so the zero center legs coalesce into B0's
    // same native coupled line. G76 center geometry remains unchanged.
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line)return mode<=4U;
    return geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc&&(mode==0U||mode==1U||mode==2U);
}
// A meridian lies on the sphere. The chord to its pole is outside the issued
// curve, so it uses retained path replay even though it has radial work roles.
inline bool UsesRadialClearance(const Geometry& g) noexcept
{ return NCG76OrbitContour::IsRadial(g)&&!NCG76OrbitContour::IsBallMeridian(g); }
// Route radial washes through the current hub before the axial lift. The
// authored B is kept for GAP response, HOLD and modal provenance.
// Restricted B0 also uses the center/normal-axis route to stay in its sector.
inline bool BallHubWash(const Geometry& g,unsigned mode) noexcept
{
    return (mode==3U||mode==4U)&&(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||
        NCG76OrbitContour::IsBallRadial(g));
}
// P50 B3/B4 use the retained path walker. Their authored E6 rules,
// machining gains and HOLD configuration remain distinct from B2.
inline bool LayeredSphereWash(const Geometry& g,unsigned mode) noexcept
{return g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&(mode==3U||mode==4U);}
inline unsigned RouteMode(const Geometry& geometry,unsigned requested) noexcept
{
    if(BallHubWash(geometry,requested)||LayeredSphereWash(geometry,requested))return 2U;
    if((requested==0U||requested==2U)&&UsesRadialClearance(geometry))return 3U;
    return requested==0U&&NCG76SphereRuntimeGeometry::QuadrantRestricted(geometry)?3U:requested;
}
inline unsigned ContourApproachCount(const Geometry& g) noexcept
{
    const unsigned count=NCG76OrbitContour::NominalLegCountFor(g);
    return count&&NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)?count-1U:count;
}
inline double ContourApproachLength(const Geometry& g) noexcept
{
    return NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)?g.arcCenterMCS[1]:NCG76OrbitContour::NominalLength(g);
}
// Repeated terminal laps borrow this immutable station region, like P50 rings.
inline bool ContourTotal(const Geometry& g,double& total) noexcept
{
    total=0.0;
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||!g.valid||
       g.version!=NCG76SphereRuntimeGeometry::Version)return false;
    const double base=ContourApproachLength(g);
    const bool joined=NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g);
    if(!std::isfinite(base)||base<=0.0)return false;
    total=base;
    if(NCG76OrbitContour::IsBallRadial(g)&&NCG76OrbitContour::FinishEnabled(g)){
        total=base+NCG76OrbitContour::FinishLength(g);
        return std::isfinite(total)&&total>base;
    }
    if(NCG76OrbitContour::FinishEnabled(g)&&NCG76OrbitContour::IsStraightSideContour(g)){
        const double radial=NCG76OrbitContour::FinishEntryLength(g);
        const double entry=joined?base:base+radial,perimeter=entry+NCG76OrbitContour::FinishLength(g);
        total=perimeter+NCG76OrbitContour::FinishReturnLength(g);
        if(!std::isfinite(radial)||radial<=0.0||!std::isfinite(entry)||!std::isfinite(perimeter)||
           !std::isfinite(total)||(!joined&&entry<=base)||perimeter<=entry||total<=perimeter)return false;
    }else if(NCG76OrbitContour::FinishEnabled(g)){
        const double entry=joined?base:base+g.radiusMm,orbit=entry+NCG76SphereRuntimeGeometry::TwoPi*g.radiusMm;
        total=orbit+g.radiusMm;
        if(!std::isfinite(entry)||!std::isfinite(orbit)||!std::isfinite(total)||
           (!joined&&entry<=base)||orbit<=entry||total<=orbit)return false;
    }
    return std::isfinite(total)&&total>0.0;
}
inline bool ContourSpan(const Geometry& g,Stage stage,unsigned index,Span& out) noexcept
{
    out=Span{};out.stage=stage;out.layer=index;
    double total=0.0;if(!ContourTotal(g,total))return false;
    const double base=ContourApproachLength(g);
    const bool joined=NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g);
    const bool radialMode=NCG76OrbitContour::IsRadial(g);
    if(stage==Stage::ContourNominal){
        Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
        if(index>=ContourApproachCount(g)||!NCG76OrbitContour::NominalLegAt(g,index,begin,end,center,length,prefix))return false;
        out.start=prefix;
        if(radialMode)out.end=NCG76OrbitContour::RadialNominalStation(g,index+1U);
        else if(NCG76OrbitContour::HasGrowingPolygon(g))out.end=NCG76OrbitContour::GrowingPolygonStation(g,index+1U);
        else if(NCG76OrbitContour::HasPiecewiseCircle(g))out.end=g.orbit.coarsePrefix[index+1U];
        else out.end=index+1U==ContourApproachCount(g)?base:prefix+length;
        out.length=length;
    }else if(NCG76OrbitContour::IsStraightSideContour(g)){
        if(!NCG76OrbitContour::FinishEnabled(g))return false;
        const double radial=NCG76OrbitContour::FinishEntryLength(g),entry=joined?base:base+radial;
        const double perimeter=entry+NCG76OrbitContour::FinishLength(g);
        if(stage==Stage::ContourFinish){
            Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
            if(!NCG76OrbitContour::FinishLegAt(g,index,begin,end,center,length,prefix))return false;
            out.start=entry+prefix;out.end=index+1U==NCG76OrbitContour::FinishLegCount(g)?perimeter:entry+(prefix+length);
            if(radialMode)
                out.end=entry+NCG76OrbitContour::RadialFinishStation(g,index+1U);
            else if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)&&index+1U<NCG76OrbitContour::FinishLegCount(g)){
                NCG76SphereRuntimeGeometry::BoundaryPiece next{};
                if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,0U,index+1U,next))return false;
                out.end=entry+next.prefix;
            }
            out.length=length;
        }else if(index!=0U)return false;
        else if(stage==Stage::CircleEntry){out.start=base;out.end=entry;out.length=radial;}
        else if(stage==Stage::ReturnCenter){out.start=perimeter;out.end=total;out.length=NCG76OrbitContour::FinishReturnLength(g);}
        else return false;
    }else{
        if(index!=0U||!NCG76OrbitContour::FinishEnabled(g))return false;
        const double entry=joined?base:base+g.radiusMm,orbit=entry+NCG76SphereRuntimeGeometry::TwoPi*g.radiusMm;
        if(stage==Stage::CircleEntry){out.start=base;out.end=entry;out.length=g.radiusMm;}
        else if(stage==Stage::Orbit){out.start=entry;out.end=orbit;out.length=NCG76SphereRuntimeGeometry::TwoPi*g.radiusMm;}
        else if(stage==Stage::ReturnCenter){out.start=orbit;out.end=total;out.length=g.radiusMm;}
        else return false;
    }
    return std::isfinite(out.start)&&std::isfinite(out.end)&&std::isfinite(out.length)&&
        out.start>=0.0&&out.end>out.start&&out.length>0.0&&out.end<=total;
}
inline bool ContourLocate(const Geometry& g,double station,bool reverse,Span& out) noexcept
{
    double total=0.0;
    if(!ContourTotal(g,total)||!std::isfinite(station)||station<0.0||station>total)return false;
    const double probe=reverse&&station>0.0?std::nextafter(station,-std::numeric_limits<double>::infinity()):station;
    if(probe<ContourApproachLength(g)){
        if(NCG76OrbitContour::Detail::AnalyticSpiral(g)){
            const auto& cache=g.orbit.coarsePrefix;
            const unsigned growth=NCG76OrbitContour::Detail::SpiralIndex(g);
            const unsigned index=probe<cache[1]?0U:probe<cache[2]?growth:growth+1U;
            return ContourSpan(g,Stage::ContourNominal,index,out)&&
                probe>=out.start&&probe<out.end&&station>=out.start&&station<=out.end;
        }
        const bool radial=NCG76OrbitContour::IsRadial(g);
        if(radial||NCG76OrbitContour::HasPiecewiseCircle(g)){
            // The analytic arcs and radial legs have exact vertex stations.
            // Both directions use the same half-open station intervals.
            unsigned lower=0U,upper=ContourApproachCount(g);
            if(!upper)return false;
            while(upper-lower>1U){
                const unsigned middle=lower+(upper-lower)/2U;
                const double vertex=radial?NCG76OrbitContour::RadialNominalStation(g,middle):
                    g.orbit.coarsePrefix[middle];
                if(probe<vertex)upper=middle;
                else lower=middle;
            }
            return ContourSpan(g,Stage::ContourNominal,lower,out)&&
                probe>=out.start&&probe<out.end&&station>=out.start&&station<=out.end;
        }
        // Seven prefixes cover groups of four legs; at most three binary
        // decisions and four candidate legs, with no array materialization.
        unsigned low=0U,high=7U,iterations=0U;
        while(low+1U<high){
            if(++iterations>3U)return false;
            const unsigned middle=low+(high-low)/2U;
            if(probe<g.orbit.coarsePrefix[middle])high=middle;else low=middle;
        }
        const unsigned stride=NCG76OrbitContour::NominalCoarseStride(g);
        const unsigned limit=(std::min)(ContourApproachCount(g),low*stride+stride);
        for(unsigned index=low*stride;index<limit;++index){
            Span span{};if(!ContourSpan(g,Stage::ContourNominal,index,span))return false;
            if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
        }
        return false;
    }
    if(NCG76OrbitContour::IsStraightSideContour(g)){
        Span span{};
        if(!NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)&&!NCG76OrbitContour::IsBallRadial(g)){
            if(!ContourSpan(g,Stage::CircleEntry,0U,span))return false;
            if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
        }
        for(unsigned side=0U;side<NCG76OrbitContour::FinishLegCount(g);++side){
            if(!ContourSpan(g,Stage::ContourFinish,side,span))return false;
            if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
        }
        if(NCG76OrbitContour::IsBallRadial(g)||!ContourSpan(g,Stage::ReturnCenter,0U,span))return false;
        if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
        return false;
    }
    for(Stage stage:{Stage::CircleEntry,Stage::Orbit,Stage::ReturnCenter}){
        if(stage==Stage::CircleEntry&&NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g))continue;
        Span span{};if(!ContourSpan(g,stage,0U,span))return false;
        if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
    }
    return false;
}
inline long double LayerStart(const Geometry& g,unsigned count) noexcept
{
    const long double n=count,r=g.radiusMm,k=g.layerStepMm;
    const long double sum=count?n*(r+(r-static_cast<long double>(count-1U)*k))*0.5L:0.0L;
    const long double advance=count==g.circleLayerCount?r:n*k;
    const double unit=NCG76SphereRuntimeGeometry::QuadrantRestricted(g)?
        NCG76SphereRuntimeGeometry::QuadrantUnitPathLength(g):NCG76SphereRuntimeGeometry::TwoPi;
    return static_cast<long double>(g.travelMm)+r+
        (2.0L+static_cast<long double>(unit))*sum+advance;
}
// P51 uses the same analytic curve in both directions. The rim closure and
// the end of growth occupy the same XYZ, so the station, never XYZ, selects
// the branch. The forward scan includes the complete rim revolution.
inline bool SphericalSpiralSpan(const Geometry& g,Stage stage,unsigned layer,Span& out) noexcept
{
    out=Span{};
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||layer!=0U||
       !g.valid||g.version!=NCG76SphereRuntimeGeometry::Version)return false;
    const double length=NCG76P51::Length(g.sphericalSpiral);
    const double rimEnd=g.travelMm+length,terminal=rimEnd+length;
    if(!std::isfinite(terminal)||g.travelMm<=0.0||!(rimEnd>g.travelMm&&terminal>rimEnd))return false;
    out.stage=stage;
    if(stage==Stage::InitialDepth){out.end=out.length=g.travelMm;return true;}
    if(stage==Stage::Orbit){out.start=g.travelMm;out.end=rimEnd;}
    else if(stage==Stage::ReturnCenter){out.start=rimEnd;out.end=terminal;}
    else return false;
    out.length=length;
    return true;
}
inline unsigned CurveLayer(const Geometry& g,Stage stage,unsigned layer) noexcept
{
    return stage==Stage::ContourFinish&&NCG76OrbitContour::IsBallMeridian(g)?layer+1U:layer;
}
inline bool IsContourCurve(const Geometry& g,Stage stage,unsigned layer) noexcept
{
    return (stage==Stage::ContourNominal||(stage==Stage::ContourFinish&&NCG76OrbitContour::IsBallMeridian(g)))&&
        NCG76OrbitContour::IsGrowthCurveLeg(g,CurveLayer(g,stage,layer));
}
inline bool ContinuousCurveRange(const Geometry& g,const Span& span,double from,double to,
    double& curveFrom,double& curveTo) noexcept
{
    curveFrom=from;curveTo=to;
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        if(span.stage==Stage::ReturnCenter){curveFrom=1.0-from;curveTo=1.0-to;return true;}
        return span.stage==Stage::Orbit;
    }
    return IsContourCurve(g,span.stage,span.layer);
}
inline bool SphericalSpiralSample(const Geometry& g,const Span& span,double fraction,
    Point8& point,Point8& center,Point3& tangent) noexcept
{
    Span canonical{};
    if(!std::isfinite(fraction)||fraction<0.0||fraction>1.0||span.pieceIndex!=NoPiece||
       !SphericalSpiralSpan(g,span.stage,span.layer,canonical)||canonical.start!=span.start||
       canonical.end!=span.end||canonical.length!=span.length)return false;
    if(span.stage==Stage::InitialDepth){
        point=fraction==1.0?g.endMCS:g.startMCS;
        if(fraction>0.0&&fraction<1.0)for(unsigned a=0U;a<3U;++a)
            point[a]+=fraction*(g.endMCS[a]-g.startMCS[a]);
        tangent=g.axis;center=point;
        return NCG76SphereRuntimeGeometry::Detail::Finite(point);
    }
    const bool reverse=span.stage==Stage::ReturnCenter;
    const double station=span.length*(reverse?1.0-fraction:fraction);
    Point3 curvature{};
    if(!NCG76SphereRuntimeGeometry::SphericalSpiralAt(g,station,point,tangent,curvature))return false;
    if(reverse)for(double& value:tangent)value=-value;
    // The displayed center is the projection onto the programmed axis at
    // this latitude. Only the evaluated surface point is used for replay.
    double axial=0.0;
    for(unsigned a=0U;a<3U;++a)axial+=(point[a]-g.endMCS[a])*g.axis[a];
    center=g.endMCS;
    for(unsigned a=0U;a<3U;++a)center[a]+=axial*g.axis[a];
    return NCG76SphereRuntimeGeometry::Detail::Finite(center);
}
inline bool GetSpan(const Geometry& g,Stage stage,unsigned layer,Span& out,unsigned pieceIndex=NoPiece) noexcept
{
    out=Span{};out.stage=stage;out.layer=layer;out.pieceIndex=pieceIndex;
    if(pieceIndex!=NoPiece&&(!NCG76SphereRuntimeGeometry::QuadrantRestricted(g)||
       g.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere||stage!=Stage::Orbit))return false;
    if(!g.valid)return false;
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)return SphericalSpiralSpan(g,stage,layer,out);
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)return ContourSpan(g,stage,layer,out);
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){
        if((g.kind!=NCG76SphereRuntimeGeometry::Kind::Line&&g.kind!=NCG76SphereRuntimeGeometry::Kind::Arc)||
            g.version!=NCG76SphereRuntimeGeometry::Version||g.circleLayerCount!=0U||
            stage!=Stage::InitialDepth||layer!=0U||!std::isfinite(g.travelMm)||g.travelMm<0.0||
            (g.travelMm==0.0&&g.kind!=NCG76SphereRuntimeGeometry::Kind::Line))return false;
        out.end=out.length=g.travelMm;return true;
    }
    if(!g.circleLayerCount||g.circleLayerCount>NCG76Sphere::MaximumLayers)return false;
    long double begin=0.0L,end=0.0L;
    if(stage==Stage::InitialDepth||stage==Stage::InitialRetreat){
        if(layer)return false;
        begin=stage==Stage::InitialDepth?0.0L:static_cast<long double>(g.travelMm);
        out.length=stage==Stage::InitialDepth?g.travelMm:g.radiusMm;end=begin+out.length;
    }else{
        if(layer>=g.circleLayerCount||stage<Stage::CircleEntry||stage>Stage::AdvanceCenter)return false;
        NCG76SphereRuntimeGeometry::Layer here{},next{};
        if(!NCG76SphereRuntimeGeometry::LayerAt(g,layer,here)||!NCG76SphereRuntimeGeometry::LayerAt(g,layer+1U,next))return false;
        const long double base=LayerStart(g,layer),r=here.radiusMm,arc=here.arcLengthMm;
        if(stage==Stage::CircleEntry){begin=base;end=base+r;out.length=here.radiusMm;}
        else if(stage==Stage::Orbit){
            begin=base+r;end=begin+arc;out.length=here.arcLengthMm;
            if(pieceIndex!=NoPiece){
                NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
                if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,layer,pieceIndex,piece))return false;
                begin+=piece.prefix;end=base+r+arc;out.length=piece.length;
                if(pieceIndex+1U<NCG76SphereRuntimeGeometry::QuadrantPieceCount(g)){
                    NCG76SphereRuntimeGeometry::BoundaryPiece nextPiece{};
                    if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,layer,pieceIndex+1U,nextPiece))return false;
                    end=base+r+nextPiece.prefix;
                }
            }
        }
        else if(stage==Stage::ReturnCenter){begin=base+r+arc;end=begin+r;out.length=here.radiusMm;}
        else{begin=base+r+arc+r;end=LayerStart(g,layer+1U);out.length=next.depthMm-here.depthMm;}
    }
    out.start=static_cast<double>(begin);out.end=static_cast<double>(end);
    return std::isfinite(out.start)&&std::isfinite(out.end)&&std::isfinite(out.length)&&
        out.start>=0.0&&out.end>out.start&&out.length>0.0;
}
inline bool Station(const Geometry& g,Stage stage,unsigned layer,double fraction,double& station,unsigned pieceIndex=NoPiece) noexcept
{
    station=0.0;Span span{};
    if(!GetSpan(g,stage,layer,span,pieceIndex)||!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    station=fraction==0.0?span.start:fraction==1.0?span.end:span.start+(span.end-span.start)*fraction;
    return std::isfinite(station)&&station>=span.start&&station<=span.end&&
        (fraction==0.0||station>span.start)&&(fraction==1.0||station<span.end);
}
inline bool MaximumFlushStation(const Geometry& g,double& station) noexcept
{
    Span span{};
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        if(!GetSpan(g,Stage::Orbit,0U,span))return false;
        station=span.end;return true;
    }
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour){
        if(NCG76OrbitContour::IsRadial(g))
            return ContourTotal(g,station);
        if(NCG76OrbitContour::FinishEnabled(g)&&NCG76OrbitContour::IsStraightSideContour(g)){
            const unsigned count=NCG76OrbitContour::FinishLegCount(g);
            if(!count||!GetSpan(g,Stage::ContourFinish,count-1U,span))return false;
            station=span.end;return true;
        }
        if(!GetSpan(g,NCG76OrbitContour::FinishEnabled(g)?Stage::Orbit:Stage::ContourNominal,
            NCG76OrbitContour::FinishEnabled(g)?0U:NCG76OrbitContour::NominalLegCountFor(g)-2U,span))return false;
        station=span.end;return true;
    }
    const bool single=g.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere;
    if(!GetSpan(g,single?Stage::InitialDepth:Stage::Orbit,single?0U:g.circleLayerCount-1U,span))return false;
    station=span.end;return true;
}
inline bool Locate(const Geometry& g,double station,bool reverse,Span& out) noexcept
{
    if(!std::isfinite(station)||station<0.0)return false;
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        Span last{};if(!SphericalSpiralSpan(g,Stage::ReturnCenter,0U,last)||
            station>last.end||(!reverse&&station==last.end))return false;
        const bool depth=reverse?station<=g.travelMm:station<g.travelMm;
        const bool scan=reverse?station<=last.start:station<last.start;
        return SphericalSpiralSpan(g,depth?Stage::InitialDepth:scan?Stage::Orbit:Stage::ReturnCenter,0U,out);
    }
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)return ContourLocate(g,station,reverse,out);
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){
        if(g.travelMm==0.0||station>g.travelMm||(!reverse&&station==g.travelMm))return false;
        return GetSpan(g,Stage::InitialDepth,0U,out);
    }
    const double probe=reverse&&station>0.0?std::nextafter(station,-std::numeric_limits<double>::infinity()):station;
    if(probe<g.travelMm)return GetSpan(g,Stage::InitialDepth,0U,out);
    if(probe<static_cast<double>(static_cast<long double>(g.travelMm)+g.radiusMm))
        return GetSpan(g,Stage::InitialRetreat,0U,out);
    unsigned low=0U,high=g.circleLayerCount,iterations=0U;
    if(!high||high>NCG76Sphere::MaximumLayers)return false;
    while(low+1U<high){
        if(++iterations>13U)return false;
        const unsigned middle=low+(high-low)/2U;
        if(probe<static_cast<double>(LayerStart(g,middle)))high=middle;else low=middle;
    }
    for(Stage stage:{Stage::CircleEntry,Stage::Orbit,Stage::ReturnCenter,Stage::AdvanceCenter}){
        Span span{};if(!GetSpan(g,stage,low,span))return false;
        if(probe>=span.start&&probe<span.end){
            if(stage==Stage::Orbit&&NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
                const unsigned count=NCG76SphereRuntimeGeometry::QuadrantPieceCount(g);
                for(unsigned piece=0U;piece<count;++piece){
                    if(!GetSpan(g,stage,low,span,piece))return false;
                    if(probe>=span.start&&probe<span.end){out=span;return station>=span.start&&station<=span.end;}
                }
                return false;
            }
            out=span;return station>=span.start&&station<=span.end;
        }
    }
    return false;
}
inline double Fraction(const Span& span,double station) noexcept
{return station==span.start?0.0:station==span.end?1.0:(station-span.start)/(span.end-span.start);}
// Arc parameters belong to one stop-delimited retained span. A restricted
// tour's through-center lines never acquire circular interpolation authority.
inline bool ArcParameters(const Geometry& g,const Span& span,double& angleStart,double& angleEnd,
    double& radius,unsigned& layerIndex) noexcept
{
    angleStart=0.0;angleEnd=NCG76SphereRuntimeGeometry::TwoPi;radius=g.radiusMm;layerIndex=span.layer;
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)return false;
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::Arc){angleEnd=g.arcSweepRad;return true;}
    if(NCG76OrbitContour::IsRadial(g))return false;
    if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
        unsigned piece=NoPiece;
        if(g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&span.stage==Stage::Orbit)piece=span.pieceIndex;
        else if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&span.stage==Stage::ContourFinish){piece=span.layer;layerIndex=0U;}
        if(piece==NoPiece)return false;
        NCG76SphereRuntimeGeometry::BoundaryPiece boundary{};
        if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,layerIndex,piece,boundary)||!boundary.circle)return false;
        NCG76SphereRuntimeGeometry::Layer layer{};
        if(!NCG76SphereRuntimeGeometry::LayerAt(g,layerIndex,layer))return false;
        angleStart=boundary.circleStartAngle;angleEnd=boundary.circleEndAngle;radius=layer.radiusMm;return true;
    }
    if(span.stage!=Stage::Orbit)return false;
    NCG76SphereRuntimeGeometry::Layer layer{};
    if(!NCG76SphereRuntimeGeometry::LayerAt(g,span.layer,layer))return false;
    radius=layer.radiusMm;return true;
}
inline bool EvaluateBoundaryPiece(const Geometry& g,unsigned layer,unsigned pieceIndex,double fraction,
    Point8& point,Point8& center) noexcept
{
    NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
    if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,layer,pieceIndex,piece))return false;
    center=piece.center;
    if(fraction==0.0){point=piece.start;return true;}
    if(fraction==1.0){point=piece.end;return true;}
    if(piece.circle){
        Point3 tangent{},curvature{};
        return NCG76SphereRuntimeGeometry::CircleAt(g,layer,piece.circleStartAngle+
            (piece.circleEndAngle-piece.circleStartAngle)*fraction,point,tangent,curvature);
    }
    point=piece.start;
    for(unsigned a=0U;a<3U;++a)point[a]=piece.start[a]+(piece.end[a]-piece.start[a])*fraction;
    return NCG76SphereRuntimeGeometry::Detail::Finite(point);
}
inline bool Evaluate(const Geometry& g,const Span& span,double fraction,Point8& point,Point8& center) noexcept
{
    if(!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    Point8 begin{},end{};Point3 tangent{},curvature{};
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral)
        return SphericalSpiralSample(g,span,fraction,point,center,tangent);
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour){
        Span expected{};
        if(!ContourSpan(g,span.stage,span.layer,expected)||span.start!=expected.start||
           span.end!=expected.end||span.length!=expected.length)return false;
        if(IsContourCurve(g,span.stage,span.layer))
            return NCG76OrbitContour::GrowthCurveAt(g,CurveLayer(g,span.stage,span.layer),fraction,point,center,tangent,curvature);
        if(span.stage==Stage::ContourNominal){
            double length=0.0,prefix=0.0;
            if(!NCG76OrbitContour::NominalLegAt(g,span.layer,begin,end,center,length,prefix)||
               !NCG76OrbitContour::NominalCenterAt(g,span.layer,fraction,center))return false;
        }else if(NCG76OrbitContour::IsStraightSideContour(g)){
            center=g.endMCS;
            if(span.stage==Stage::ContourFinish&&!NCG76OrbitContour::IsRadial(g)&&NCG76SphereRuntimeGeometry::QuadrantRestricted(g))
                return EvaluateBoundaryPiece(g,0U,span.layer,fraction,point,center);
            if(span.stage==Stage::ContourFinish){
                double length=0.0,prefix=0.0;
                if(!NCG76OrbitContour::FinishLegAt(g,span.layer,begin,end,center,length,prefix))return false;
            }else{
                Point8 vertex{};
                const unsigned vertexIndex=span.stage==Stage::ReturnCenter?NCG76OrbitContour::FinishLegCount(g):0U;
                if(!NCG76OrbitContour::FinishVertexAt(g,vertexIndex,vertex))return false;
                if(span.stage==Stage::CircleEntry){begin=g.endMCS;end=vertex;}
                else if(span.stage==Stage::ReturnCenter){begin=vertex;end=g.endMCS;}
                else return false;
            }
        }else{
            NCG76SphereRuntimeGeometry::Layer layer{};Point8 circle{};
            if(!NCG76SphereRuntimeGeometry::LayerAt(g,0U,layer)||
               !NCG76SphereRuntimeGeometry::CircleAt(g,0U,0.0,circle,tangent,curvature))return false;
            center=layer.center;
            if(span.stage==Stage::Orbit)return NCG76SphereRuntimeGeometry::CircleAt(g,0U,
                fraction==1.0?NCG76SphereRuntimeGeometry::TwoPi:fraction*NCG76SphereRuntimeGeometry::TwoPi,
                point,tangent,curvature);
            if(span.stage==Stage::CircleEntry){begin=layer.center;end=circle;}
            else if(span.stage==Stage::ReturnCenter){begin=circle;end=layer.center;}
            else return false;
        }
        point=fraction==0.0?begin:fraction==1.0?end:begin;
        if(fraction>0.0&&fraction<1.0)for(unsigned a=0U;a<3U;++a)point[a]=begin[a]+(end[a]-begin[a])*fraction;
        return NCG76SphereRuntimeGeometry::Detail::Finite(point)&&NCG76SphereRuntimeGeometry::Detail::Finite(center);
    }
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere){
        Span expected{};
        if(!GetSpan(g,span.stage,span.layer,expected)||span.start!=expected.start||
            span.end!=expected.end||span.length!=expected.length||
            !NCG76SphereRuntimeGeometry::NominalAt(g,fraction,point,tangent,curvature))return false;
        if(g.kind==NCG76SphereRuntimeGeometry::Kind::Arc){
            // Retained subarcs share the original machining arc's center.
            // Keep the fixed native axes identical to the nominal leg.
            center=g.startMCS;
            for(unsigned a=0U;a<3U;++a)center[a]=g.arcCenterMCS[a];
        }else center=point;
        return true;
    }
    Span expected{};
    if(!GetSpan(g,span.stage,span.layer,expected,span.pieceIndex)||span.start!=expected.start||
       span.end!=expected.end||span.length!=expected.length)return false;
    if(span.stage==Stage::InitialDepth){begin=g.startMCS;end=g.endMCS;}
    else{
        NCG76SphereRuntimeGeometry::Layer layer{},next{};
        Point8 circle{};
        if(!NCG76SphereRuntimeGeometry::LayerAt(g,span.layer,layer)||
            !NCG76SphereRuntimeGeometry::CircleAt(g,span.layer,0.0,circle,tangent,curvature))return false;
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
            if(span.stage==Stage::Orbit){
                if(span.pieceIndex==NoPiece)return false;
                return EvaluateBoundaryPiece(g,span.layer,span.pieceIndex,fraction,point,center);
            }
            if(span.stage==Stage::CircleEntry||span.stage==Stage::ReturnCenter){
                const unsigned index=span.stage==Stage::CircleEntry?0U:
                    NCG76SphereRuntimeGeometry::QuadrantPieceCount(g)-1U;
                NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
                if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,span.layer,index,piece))return false;
                circle=span.stage==Stage::CircleEntry?piece.start:piece.end;
            }
        }
        if(span.stage==Stage::Orbit){
            if(!NCG76SphereRuntimeGeometry::CircleAt(g,span.layer,
                fraction*NCG76SphereRuntimeGeometry::TwoPi,point,tangent,curvature))return false;
            center=layer.center;return true;
        }
        if(span.stage==Stage::InitialRetreat){begin=g.endMCS;end=layer.center;}
        else if(span.stage==Stage::CircleEntry){begin=layer.center;end=circle;}
        else if(span.stage==Stage::ReturnCenter){begin=circle;end=layer.center;}
        else if(span.stage==Stage::AdvanceCenter){
            if(!NCG76SphereRuntimeGeometry::LayerAt(g,span.layer+1U,next))return false;
            begin=layer.center;end=next.center;
        }else return false;
        if(span.stage==Stage::CircleEntry||span.stage==Stage::ReturnCenter)center=layer.center;
    }
    point=fraction==0.0?begin:fraction==1.0?end:begin;
    if(fraction>0.0&&fraction<1.0)for(unsigned a=0U;a<3U;++a)point[a]=begin[a]+(end[a]-begin[a])*fraction;
    if(span.stage!=Stage::CircleEntry&&span.stage!=Stage::ReturnCenter)center=point;
    for(double x:point)if(!std::isfinite(x))return false;
    return true;
}
// A stopped radial vector names its authored hub by both branch and travel stage.
inline bool RadialClearanceHub(const Geometry& g,Stage stage,unsigned index,double fraction,
    const Point8& anchor,Point8& hub) noexcept
{
    if(!UsesRadialClearance(g)||!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    Point8 begin{},end{},center{},expected{};
    unsigned spoke=0U; bool outward=false,stroke=false;
    double length=0.0,prefix=0.0;
    if(stage==Stage::ContourNominal){
        if(!NCG76OrbitContour::NominalLegAt(g,index,begin,end,center,length,prefix))return false;
        stroke=NCG76OrbitContour::RadialNominalStroke(g,index,spoke,outward);
    }else if(stage==Stage::ContourFinish){
        if(!NCG76OrbitContour::FinishLegAt(g,index,begin,end,center,length,prefix)||
           !NCG76OrbitContour::RadialFinishStroke(g,index,spoke,outward))return false;
        stroke=true;
    }else if(stage==Stage::ReturnCenter||stage==Stage::CircleEntry){
        if(index!=0U)return false;
        const unsigned seam=stage==Stage::ReturnCenter?NCG76OrbitContour::FinishLegCount(g):0U;
        Point8 point{};
        if(!NCG76OrbitContour::FinishVertexAt(g,seam,point))return false;
        begin=stage==Stage::ReturnCenter?point:g.endMCS;
        end=stage==Stage::ReturnCenter?g.endMCS:point;
        // Taper's closing hub->target is axial. Fixed/expansion close on the last ray.
        stroke=!NCG76Mode::IsTaper(NCG76OrbitContour::ModeP(g));
    }else return false;
    expected=fraction==1.0?end:begin;
    if(fraction!=0.0&&fraction!=1.0)for(unsigned a=0U;a<3U;++a)
        expected[a]=begin[a]+(end[a]-begin[a])*fraction;
    if(!NCG76OrbitContour::Detail::SameFixed(anchor,expected)||
       NCG76OrbitContour::Detail::Distance(anchor,expected)>g.arithmeticErrorBoundMm||
       !NCG76SphereRuntimeGeometry::Detail::Finite(anchor))return false;
    if(!stroke){hub=anchor;return true;}
    if(stage==Stage::CircleEntry||stage==Stage::ReturnCenter){hub=g.endMCS;return true;}
    return NCG76OrbitContour::RadialHub(g,stage==Stage::ContourFinish,index,hub);
}
inline bool AxisEnvelope(const Geometry& g,unsigned mode,double height,unsigned axis,double& minimum,double& maximum) noexcept
{
    if(axis>=8U||!ValidMode(g,mode)||!std::isfinite(height)||height<0.0)return false;
    minimum=g.boundsMinMCS[axis];maximum=g.boundsMaxMCS[axis];
    // Every P52 meridian and the P54 hub and axial lead are inside the nominal
    // box. An issued B2 clips at its visited prefix; any older block has its own envelope.
    if(BallHubWash(g,mode)||(mode==2U&&NCG76OrbitContour::IsBallRadial(g)))
        return std::isfinite(minimum)&&std::isfinite(maximum)&&minimum<=maximum;
    mode=RouteMode(g,mode); // Admit the same clearance route that the cycle will execute.
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::Line&&g.travelMm==0.0)
        return std::isfinite(minimum)&&std::isfinite(maximum)&&minimum<=maximum;
    // A G01 B0 excursion follows the same native/mm ratio in every
    // participating axis. Rotary degrees are scaled by that ratio, not by an
    // XYZ tangent or an invented millimetre angular distance.
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::Line&&(mode==0U||mode==3U||mode==4U)&&height>0.0&&axis<6U){
        const double ratio=(g.endMCS[axis]-g.startMCS[axis])/g.travelMm;
        const double offset=-ratio*height;
        if(!std::isfinite(ratio)||!std::isfinite(offset))return false;
        if(offset!=0.0){
            minimum=std::nextafter((std::min)(minimum,minimum+offset),-std::numeric_limits<double>::infinity());
            maximum=std::nextafter((std::max)(maximum,maximum+offset),std::numeric_limits<double>::infinity());
        }
        return std::isfinite(minimum)&&std::isfinite(maximum)&&minimum<=maximum;
    }
    // B0 freezes the current forward tangent at its stopped arc checkpoint.
    // Either tangent sign may occur over an arc, so admit the full physical
    // excursion independently of the particular sample that triggers E5.
    if(mode==0U&&g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&height>0.0&&axis<3U){
        minimum=std::nextafter(minimum-height,-std::numeric_limits<double>::infinity());
        maximum=std::nextafter(maximum+height,std::numeric_limits<double>::infinity());
    }else if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&(mode==3U||mode==4U)&&height>0.0){
        Point3 machiningAxis{};
        if(!NCG76OrbitContour::CenterFlushAxis(g,machiningAxis)||(mode==4U&&!NCG76OrbitContour::IsRadial(g)&&height<g.radiusMm))return false;
        if(axis<3U){
            // Each center lies on start->end. A B4 corner lies between that
            // center and its E6 top. Straight outbound/return segments stay
            // inside the union of these endpoint bounds and the nominal box.
            const double offset=-machiningAxis[axis]*height;
            const double low=(std::min)(g.startMCS[axis],g.endMCS[axis])+offset-g.coordinateErrorBoundMm;
            const double high=(std::max)(g.startMCS[axis],g.endMCS[axis])+offset+g.coordinateErrorBoundMm;
            if(!std::isfinite(low)||!std::isfinite(high))return false;
            minimum=(std::min)(minimum,std::nextafter(low,-std::numeric_limits<double>::infinity()));
            maximum=(std::max)(maximum,std::nextafter(high,std::numeric_limits<double>::infinity()));
        }
    }else if(mode==1U){
        if(axis==2U&&height>0.0)
            maximum=std::nextafter(maximum+height,std::numeric_limits<double>::infinity());
    }else if(mode==0U&&g.kind==NCG76SphereRuntimeGeometry::Kind::Arc&&height>0.0&&axis<3U){
        minimum=std::nextafter(minimum-height,-std::numeric_limits<double>::infinity());
        maximum=std::nextafter(maximum+height,std::numeric_limits<double>::infinity());
    }else if(mode!=2U&&height>0.0&&axis<3U){
        const double offset=-g.axis[axis]*height;
        minimum=std::nextafter((std::min)(minimum,minimum+offset),-std::numeric_limits<double>::infinity());
        maximum=std::nextafter((std::max)(maximum,maximum+offset),std::numeric_limits<double>::infinity());
    }
    return std::isfinite(minimum)&&std::isfinite(maximum)&&minimum<=maximum;
}
}
