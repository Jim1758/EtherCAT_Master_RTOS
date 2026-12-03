#pragma once
#include "G80Coordinates.h"
#include "G80GrooveOptions.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace G80Groove
{
using Point6=G80::Point6;

struct Result
{
    Point6 centerMCS{},centerWCS{};
    double widthMm=0.0;
};

inline bool IsLateralDirection(const Point6& direction) noexcept
{
    return std::fabs(direction[2])<=32.0*std::numeric_limits<double>::epsilon()*
        std::hypot(direction[0],direction[1]);
}

inline bool HasElectrodeC(const NCAxisIdentitySnapshot& identity) noexcept
{
    return identity.exists[3]&&identity.address[3]=='C'&&identity.nativeUnit[3]==2U&&
        (identity.electrodeAxisPlusOne==0U||identity.electrodeAxisPlusOne==4U);
}

// Positive authored direction, normalized in machine XYZ millimetres. The
// physical electrode dimensions do not scale with the programmed coordinates.
inline bool Direction(const NCTranslationSnapshot& frame,const Point6& anchorMCS,
    unsigned axis,bool mechanical,Point6& unitMCS,double& mmPerWorkUnit) noexcept
{
    if(axis>=3U)return false;
    Point6 authored{},native{};
    authored[axis]=1.0;
    G80::CoordinateError error{};
    if(!G80::ResolveDirection(frame,anchorMCS,authored,mechanical,native,error))return false;
    const double scale=std::hypot(std::hypot(native[0],native[1]),native[2]);
    if(!std::isfinite(scale)||scale<=0.0)return false;
    for(unsigned a=0U;a<3U;++a)native[a]/=scale;
    unitMCS=native;
    mmPerWorkUnit=scale;
    return true;
}

namespace GeometryDetail
{
constexpr double Pi=3.141592653589793238462643383279502884;
inline bool Positive(double v) noexcept { return std::isfinite(v)&&v>0.0; }
inline bool Unit(const Point6& n) noexcept
{
    return n[3]==0.0&&n[4]==0.0&&n[5]==0.0&&
        std::fabs(std::hypot(std::hypot(n[0],n[1]),n[2])-1.0)<=32.0*std::numeric_limits<double>::epsilon();
}
inline void Angle(double deg,double& sine,double& cosine) noexcept
{
    const double d=std::remainder(deg,360.0);
    if(d==0.0){sine=0.0;cosine=1.0;}
    else if(std::fabs(d)==180.0){sine=0.0;cosine=-1.0;}
    else if(std::fabs(d)==90.0){sine=d>0.0?1.0:-1.0;cosine=0.0;}
    else{sine=std::sin(d*(Pi/180.0));cosine=std::cos(d*(Pi/180.0));}
}
// Maxima of the projected rectangle repeat every half turn. Check an angular
// interval directly; start/end are unwrapped physical C angles.
inline bool IncludesPeak(double start,double span,double peak) noexcept
{
    double distance=std::fmod(peak-std::remainder(start,180.0),180.0);
    if(distance<0.0)distance+=180.0;
    const double angleRoundoff=32.0*180.0*std::numeric_limits<double>::epsilon();
    return distance<=span+angleRoundoff||180.0-distance<=angleRoundoff;
}
}

// Support from the calibrated centre of a sphere, cylinder or box to one
// plane. C=0 aligns box X/Y with native X/Y; the spindle rotates about native Z.
inline bool Reach(const Options& tool,const Point6& unitMCS,double cDeg,double& reachMm) noexcept
{
    using namespace GeometryDetail;
    if(!std::isfinite(cDeg)||!Unit(unitMCS))return false;
    double value=0.0;
    if(tool.toolMode==Ball){
        if(!Positive(tool.ballDiameter))return false;
        value=.5*tool.ballDiameter;
    }else if(tool.toolMode==RoundElectrode){
        if(!Positive(tool.sizeX)||!Positive(tool.sizeZ))return false;
        value=(.5*tool.sizeX)*std::hypot(unitMCS[0],unitMCS[1])+(.5*tool.sizeZ)*std::fabs(unitMCS[2]);
    }else if(tool.toolMode==RectangularElectrode){
        if(!Positive(tool.sizeX)||!Positive(tool.sizeY)||!Positive(tool.sizeZ))return false;
        double sine=0.0,cosine=0.0;
        Angle(cDeg,sine,cosine);
        const double x=unitMCS[0]*cosine+unitMCS[1]*sine;
        const double y=unitMCS[1]*cosine-unitMCS[0]*sine;
        value=(.5*tool.sizeX)*std::fabs(x)+(.5*tool.sizeY)*std::fabs(y)+(.5*tool.sizeZ)*std::fabs(unitMCS[2]);
    }else return false;
    if(!Positive(value))return false;
    reachMm=value;
    return true;
}

inline bool Sweep(const Options& tool,const Point6& unitMCS,double cStartDeg,
    double cEndDeg,double& maxReachMm) noexcept
{
    using namespace GeometryDetail;
    double from=0.0,to=0.0;
    if(!Reach(tool,unitMCS,cStartDeg,from)||!Reach(tool,unitMCS,cEndDeg,to))return false;
    double value=(std::max)(from,to);
    if(tool.toolMode==RectangularElectrode&&cStartDeg!=cEndDeg){
        const double horizontal=std::hypot(unitMCS[0],unitMCS[1]);
        const double start=(std::min)(cStartDeg,cEndDeg),span=std::fabs(cEndDeg-cStartDeg);
        const double azimuth=std::atan2(unitMCS[1],unitMCS[0])*(180.0/Pi);
        const double corner=std::atan2(tool.sizeY,tool.sizeX)*(180.0/Pi);
        if(span>=180.0||IncludesPeak(start,span,azimuth+corner)||IncludesPeak(start,span,azimuth-corner)){
            const double peak=horizontal*std::hypot(.5*tool.sizeX,.5*tool.sizeY)+(.5*tool.sizeZ)*std::fabs(unitMCS[2]);
            value=(std::max)(value,peak);
        }
    }
    // Bounds round outward. The factor covers the trigonometry and the
    // dot products under cancellation for slender, rotated electrodes.
    const double size=tool.toolMode==Ball?tool.ballDiameter:tool.toolMode==RoundElectrode?
        (std::max)(tool.sizeX,tool.sizeZ):(std::max)({tool.sizeX,tool.sizeY,tool.sizeZ});
    value=std::nextafter(value+size*(16.0*std::numeric_limits<double>::epsilon()),
        (std::numeric_limits<double>::infinity)());
    if(!Positive(value))return false;
    maxReachMm=value;
    return true;
}

// The two labelled points are mean actual contact coordinates, ordered by
// wall, independent of probe sequence. The target retains the transverse
// coordinates and physical C/U/V of anchorMCS. Reaches are native mm.
inline bool Solve(const NCTranslationSnapshot& frame,const Point6& anchorMCS,unsigned axis,bool mechanical,
    const Point6& negativeTouchMCS,const Point6& positiveTouchMCS,double negativeReachMm,double positiveReachMm,
    Result& output) noexcept
{
    using namespace GeometryDetail;
    if(!Positive(negativeReachMm)||!Positive(positiveReachMm))return false;
    Point6 unit{},negative{},positive{},anchor{};
    double scale=0.0;
    G80::CoordinateError error{};
    if(!Direction(frame,anchorMCS,axis,mechanical,unit,scale))return false;
    if(mechanical){
        // P1 probes and defines the groove along a native machine axis.
        for(double v:negativeTouchMCS)if(!std::isfinite(v))return false;
        for(double v:positiveTouchMCS)if(!std::isfinite(v))return false;
        negative=negativeTouchMCS;positive=positiveTouchMCS;anchor=anchorMCS;
    }else{
        // The inverse evaluates eccentric signed H at each *actual* rotary
        // position, so contact coordinates at different C share a work datum.
        if(!G80::MachineToWork(frame,negativeTouchMCS,negative,error)||
           !G80::MachineToWork(frame,positiveTouchMCS,positive,error)||
           !G80::MachineToWork(frame,anchorMCS,anchor,error))return false;
    }
    const double separation=(positive[axis]-negative[axis])*scale;
    if(!Positive(separation))return false;
    const double midpoint=((negative[axis]-anchor[axis])*scale+.5*separation)+.5*(positiveReachMm-negativeReachMm);
    Result result{};
    result.widthMm=(separation+negativeReachMm)+positiveReachMm;
    if(!Positive(result.widthMm)||!std::isfinite(midpoint))return false;
    result.centerMCS=anchorMCS;
    for(unsigned a=0U;a<3U;++a)if(unit[a]!=0.0)result.centerMCS[a]=std::fma(unit[a],midpoint,anchorMCS[a]);
    if(!G80::MachineToWork(frame,result.centerMCS,result.centerWCS,error))return false;
    output=result;
    return true;
}
}
