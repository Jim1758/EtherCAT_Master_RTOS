#pragma once
#include "NCG76OrbitPlan.h"
#include "NCG76SphereCoordinates.h"
#include "NCG76TaperPolicy.h"
#include <array>
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

// Compact P01..P07/P11..P17/P21..P27 provenance and native evaluation cache. This occupies the
// existing 280-byte sphere descriptor slot; it does not enlarge the 4096-byte
// Motion request bank. RuntimeGeometry provides the complete inline API.
namespace NCG76SphereRuntimeGeometry { struct Geometry; }
namespace NCG76OrbitContour
{
using Point3=NCG76SphereCoordinates::Point3;
using Point8=NCG76SphereCoordinates::Point8;
using Geometry=NCG76SphereRuntimeGeometry::Geometry;
constexpr unsigned Version=1U,NominalLegCount=25U,CoarseStride=4U;
enum class TaperDepthStatus { Ok, Invalid, InsufficientDepth };
inline bool UsesTargetAxis(unsigned modeP,bool physical,const Point3& start,const Point3& end) noexcept
{
    return NCG76Mode::IsTargetAxisMode(modeP)||
        (modeP==11U&&physical&&(start[0]!=end[0]||start[1]!=end[1]));
}
// Program-space depth is measured perpendicular to the selected orbit plane.
inline TaperDepthStatus EvaluateTaperDepth(unsigned modeP,const Point3& start,const Point3& end,
    double radius,unsigned taperMode,double angle,double& axialDepth,double& growDepth,
    double& leadFraction,bool physical=false) noexcept
{
    axialDepth=growDepth=leadFraction=0.0;
    if(!NCG76Mode::IsTaper(modeP)||!NCG76TaperPolicy::ValidOptions(taperMode,angle)||
       !std::isfinite(radius)||radius<=0.0||(!NCG76Mode::IsVector(modeP)&&radius>NCG76::MaximumRadiusMm))return TaperDepthStatus::Invalid;
    Point3 delta{};
    for(unsigned a=0U;a<3U;++a){delta[a]=end[a]-start[a];if(!std::isfinite(delta[a]))return TaperDepthStatus::Invalid;}
    axialDepth=UsesTargetAxis(modeP,physical,start,end)?
        std::hypot(std::hypot(delta[0],delta[1]),delta[2]):std::fabs(delta[2]);
    if(!std::isfinite(axialDepth))return TaperDepthStatus::Invalid;
    if(taperMode==0U){growDepth=axialDepth;return TaperDepthStatus::Ok;}
    constexpr double pi=3.141592653589793238462643383279502884;
    growDepth=angle==45.0?radius:radius*std::tan(angle*(pi/180.0));
    if(!std::isfinite(growDepth)||growDepth<=0.0)return TaperDepthStatus::Invalid;
    const double rounding=64.0*std::numeric_limits<double>::epsilon()*
        (std::max)(1.0,(std::max)(axialDepth,growDepth));
    if(axialDepth==0.0||growDepth-axialDepth>rounding)return TaperDepthStatus::InsufficientDepth;
    if(std::fabs(growDepth-axialDepth)<=rounding){growDepth=axialDepth;return TaperDepthStatus::Ok;}
    leadFraction=(axialDepth-growDepth)/axialDepth;
    return std::isfinite(leadFraction)&&leadFraction>0.0&&leadFraction<1.0 ? TaperDepthStatus::Ok : TaperDepthStatus::Invalid;
}
inline bool ResolveTaperDepth(unsigned modeP,const Point3& start,const Point3& end,
    double radius,unsigned taperMode,double angle,double& axialDepth,double& growDepth,
    double& leadFraction,bool physical=false) noexcept
{
    return EvaluateTaperDepth(modeP,start,end,radius,taperMode,angle,
        axialDepth,growDepth,leadFraction,physical)==TaperDepthStatus::Ok;
}
inline bool ResolveTaperDepth(unsigned modeP,const Point8& start,const Point3& end,
    double radius,unsigned taperMode,double angle,double& axialDepth,double& growDepth,
    double& leadFraction,bool physical=false) noexcept
{
    return ResolveTaperDepth(modeP,Point3{{start[0],start[1],start[2]}},end,radius,
        taperMode,angle,axialDepth,growDepth,leadFraction,physical);
}
struct Descriptor
{
    NCG76::PlanInput source{}; // With zeroDepth, source.end is the authored direction vector.
    Point3 centerStartMCS{},centerEndMCS{},unitU{},unitV{};
    std::array<double,7U> coarsePrefix{};
    double nominalLengthMm=0.0,arithmeticErrorMm=0.0;
    std::uint32_t version=0U;
    bool finishEnabled=false,valid=false;
    // Zero retains the released P11 descriptor bytes. P12/P13/P14/P15 use one byte
    // of the old tail padding without enlarging the fixed Motion bank.
    std::uint8_t contourMode=0U;
    std::uint8_t taperMode=0U;
};
static_assert(sizeof(Descriptor)<=sizeof(NCG76Sphere::Descriptor),"P11 metadata must not grow the motion bank");
static_assert(std::is_trivially_copyable<Descriptor>::value,"P11 descriptor is immutable value metadata");
inline bool SameDescriptor(const Descriptor& a,const Descriptor& b) noexcept
{
    return a.version==b.version&&a.finishEnabled==b.finishEnabled&&a.valid==b.valid&&a.contourMode==b.contourMode&&
        a.taperMode==b.taperMode&&
        NCG76::Detail::SameInput(a.source,b.source)&&
        std::memcmp(a.centerStartMCS.data(),b.centerStartMCS.data(),sizeof(a.centerStartMCS))==0&&
        std::memcmp(a.centerEndMCS.data(),b.centerEndMCS.data(),sizeof(a.centerEndMCS))==0&&
        std::memcmp(a.unitU.data(),b.unitU.data(),sizeof(a.unitU))==0&&
        std::memcmp(a.unitV.data(),b.unitV.data(),sizeof(a.unitV))==0&&
        std::memcmp(a.coarsePrefix.data(),b.coarsePrefix.data(),sizeof(a.coarsePrefix))==0&&
        std::memcmp(&a.nominalLengthMm,&b.nominalLengthMm,sizeof(double))==0&&
        std::memcmp(&a.arithmeticErrorMm,&b.arithmeticErrorMm,sizeof(double))==0;
}
inline bool BuildTimedContour(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&,unsigned polygonSides=0U,
    unsigned taperMode=0U,double taperAngleDeg=0.0,double radialLayerStepMm=0.05,bool zeroDepth=false) noexcept;
inline bool BuildTimedFixedRadius(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&,unsigned polygonSides=0U) noexcept;
inline bool BuildTimedTaper(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&,
    unsigned polygonSides,unsigned taperMode,double taperAngleDeg) noexcept;
inline bool BuildTimedP11(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP12(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP13(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP14(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP15(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP16(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry&) noexcept;
inline bool BuildTimedP17(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry&) noexcept;
inline bool BuildTimedP21(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP22(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP23(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP24(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP25(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry&) noexcept;
inline bool BuildTimedP26(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry&) noexcept;
inline bool BuildTimedP27(const NCG76SphereCoordinates::FrozenFrame&,const Point3&,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry&) noexcept;
inline bool IsBallRadial(const Geometry&) noexcept;
inline bool IsBallMeridian(const Geometry&) noexcept;
inline bool IsRadial(const Geometry&) noexcept;
inline bool DeriveRadial(Geometry&,double axialLength,unsigned mask,const char** reason) noexcept;
inline unsigned RadialDirectionCount(const Geometry&) noexcept;
inline double RadialNominalStation(const Geometry&,unsigned vertex) noexcept;
inline double RadialFinishStation(const Geometry&,unsigned vertex) noexcept;
inline unsigned ModeP(const Geometry&) noexcept;
// Native contour leg count includes the programmed approaches and radial strokes.
inline unsigned NominalLegCountFor(const Geometry&) noexcept;
inline unsigned NominalCoarseStride(const Geometry&) noexcept;
inline bool IsExpansionContour(const Geometry&) noexcept;
inline bool IsZeroDepthExpansion(const Geometry&) noexcept;
inline bool IsFixedRadiusContour(const Geometry&) noexcept;
inline bool IsAngleTaperContour(const Geometry&) noexcept;
inline bool HasTaperLead(const Geometry&) noexcept;
inline bool IsCenterApproachLeg(const Geometry&,unsigned index) noexcept;
inline double TaperLeadFraction(const Geometry&) noexcept;
inline double TaperAngleDeg(const Geometry&) noexcept;
inline double TaperAxialDepth(const Geometry&) noexcept;
inline double TaperGrowDepth(const Geometry&) noexcept;
inline double TaperLeadDepth(const Geometry&) noexcept;
inline bool IsCircleContour(const Geometry&) noexcept;
inline bool IsFourSideContour(const Geometry&) noexcept;
inline bool IsStraightSideContour(const Geometry&) noexcept;
inline bool EndpointAt(const Geometry&,unsigned vertex,Point8&) noexcept;
inline bool CenterFlushAxis(const Geometry&,Point3& machiningAxisNative) noexcept;
inline bool NominalCenterAt(const Geometry&,unsigned index,double fraction,Point8&) noexcept;
inline bool NominalLegAt(const Geometry&,unsigned index,Point8& begin,Point8& end,
    Point8& center,double& length,double& prefix) noexcept;
inline double NominalLength(const Geometry&) noexcept;
inline bool FinishEnabled(const Geometry&) noexcept;
// Outer polygons finish one leg per side. Radial families finish two legs per
// selected ray through the machining hub. Both finish at their original seam
// so the same endpoint proof and terminal center return can be used.
inline unsigned FinishLegCount(const Geometry&) noexcept;
inline bool FinishVertexAt(const Geometry&,unsigned vertex,Point8&) noexcept;
inline bool FinishLegAt(const Geometry&,unsigned side,Point8& begin,Point8& end,
    Point8& center,double& length,double& prefix) noexcept;
inline double FinishEntryLength(const Geometry&) noexcept;
inline double FinishReturnLength(const Geometry&) noexcept;
inline double FinishLength(const Geometry&) noexcept;
}
