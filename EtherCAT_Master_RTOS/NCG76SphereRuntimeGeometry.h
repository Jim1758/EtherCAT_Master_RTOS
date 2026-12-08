#pragma once

#include "NCG76SphereCoordinates.h"
#include "NCG76OrbitContourGeometry.h"
#include "NCG76QuadrantGeometry.h"
#include "NCG76P51Curve.h"
#include "NCG76QuadraticPath.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>

// EDM286 analytic geometry only. Build/Valid run at admission, never per tick.
// LayerAt/CircleAt consume the caller's already validated immutable Geometry;
// their work is bounded O(1), with no frame transforms, allocation, publication,
// controller ownership or discharge authority. The original full frame and
// descriptor remain attached for producer/consumer/hold identity comparisons.
// Sphere/arc C/U/V remain fixed. A native arc can include an axial advance,
// sharing its one metric station with the plane rotation. Coordinated lines retain one metric progress
// across optional linear/rotary C/U/V; absent slots retain their binary64 values.
// Pitch/backlash remain exclusively with the existing final send correction.
namespace NCG76SphereRuntimeGeometry
{
using Point3=NCG76Sphere::Point3;
using Point8=NCG76SphereCoordinates::Point8;
using RadiusLaw=NCG76Sphere::RadiusLaw;
enum class Kind : std::uint8_t { Sphere, Line, Arc, OrbitContour, SphericalSpiral };
constexpr unsigned Version=1U;
constexpr double Pi=NCG76Sphere::Pi,TwoPi=2.0*Pi;
constexpr double MaximumArithmeticErrorMm=1.e-9;
constexpr double OrthonormalTolerance=1.e-12;
struct Geometry
{
    NCG76SphereCoordinates::FrozenFrame frame{};
    union { NCG76Sphere::Descriptor descriptor{}; NCG76OrbitContour::Descriptor orbit; NCG76P51::Curve sphericalSpiral; };
    Point8 startMCS{},endMCS{},boundsMinMCS{},boundsMaxMCS{};
    Point3 axis{},u{},v{},maxCircleTangentAbs{},maxCircleCurvatureAbs{};
    // Kind::Arc uses the otherwise vacant layer step slot for signed axial travel.
    double radiusMm=0.0,layerStepMm=0.0,travelMm=0.0,feedMmMin=0.0;
    double minimumCircleRadiusMm=0.0,maximumCircleArcLengthMm=0.0;
    double arithmeticErrorBoundMm=0.0,coordinateErrorBoundMm=0.0;
    unsigned circleLayerCount=0U,version=0U;
    RadiusLaw radiusLaw=RadiusLaw::Linear;
    // EDM307: explicit primitive source, never a fabricated P50 descriptor.
    Point3 arcCenterMCS{},arcNormal{};
    double arcSweepRad=0.0;
    int arcDirection=0;
    Kind kind=Kind::Sphere;
    bool valid=false;
    std::uint8_t quadrantMask=15U; // Occupies existing tail padding; J is block-local.
};
inline double ArcAxialTravelMm(const Geometry& g) noexcept
{return g.kind==Kind::Arc?g.layerStepMm:0.0;}
struct Layer
{
    Point8 center{};
    double depthMm=0.0,radiusMm=0.0,arcLengthMm=0.0;
    unsigned index=0U;
    bool terminal=false;
};
struct BoundaryPiece
{
    Point8 start{},end{},center{};
    double length=0.0,prefix=0.0,circleStartAngle=0.0,circleEndAngle=0.0;
    bool circle=false;
};
inline bool QuadrantRestricted(const Geometry& g) noexcept
{return g.quadrantMask>0U&&g.quadrantMask<15U&&!NCG76OrbitContour::IsRadial(g)&&(g.kind==Kind::Sphere||g.kind==Kind::OrbitContour);}
inline unsigned QuadrantPieceCount(const Geometry&) noexcept;
inline double QuadrantUnitPathLength(const Geometry&) noexcept;
inline double QuadrantPathLength(const Geometry&,unsigned layer) noexcept;
inline bool QuadrantPieceAt(const Geometry&,unsigned layer,unsigned index,BoundaryPiece&) noexcept;
inline bool ApplyQuadrants(const Geometry&,unsigned mask,Geometry&,const char** failureReason=nullptr) noexcept;
// OrbitContour uses arcCenterMCS[0] for a clipped polygon perimeter and
// [1] for the proved nominal-to-finish join station (including radial paths).
// Both travel with a released parent and are checked by exact reconstruction.
inline bool HasJoinedBottomContour(const Geometry& g) noexcept
{return g.kind==Kind::OrbitContour&&g.arcCenterMCS[1]>0.0;}
inline bool SupportsJoinedBottomContour(const Geometry& g,unsigned retreatMode) noexcept
{
    return g.kind==Kind::OrbitContour&&NCG76Mode::IsRecognized(NCG76OrbitContour::ModeP(g))&&
           NCG76Mode::ContourRetreatAllowed(retreatMode,g.frame.physicalZManual);
}
namespace Detail { inline void SetProvenBottomJoin(Geometry&,bool requested) noexcept; }
inline void SelectJoinedBottomContour(Geometry& g,unsigned retreatMode) noexcept
{Detail::SetProvenBottomJoin(g,SupportsJoinedBottomContour(g,retreatMode));}
namespace Detail
{
inline bool Bits(double a,double b) noexcept {return std::memcmp(&a,&b,sizeof(double))==0;}
template<std::size_t N> inline bool Same(const std::array<double,N>& a,const std::array<double,N>& b) noexcept
{return std::memcmp(a.data(),b.data(),N*sizeof(double))==0;}
template<std::size_t N> inline bool Finite(const std::array<double,N>& p) noexcept
{for(double x:p)if(!std::isfinite(x))return false;return true;}
inline double Norm(const Point3& p) noexcept {return std::hypot(std::hypot(p[0],p[1]),p[2]);}
inline double Dot(const Point3& a,const Point3& b) noexcept {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline bool Overlap(const void* a,std::size_t an,const void* b,std::size_t bn) noexcept
{
    const auto x=reinterpret_cast<std::uintptr_t>(a),y=reinterpret_cast<std::uintptr_t>(b);
    return x<y+bn&&y<x+an;
}
inline bool Positive(double x) noexcept {return std::isfinite(x)&&x>0.0;}
inline bool Basis(const Geometry& g) noexcept
{
    return Finite(g.axis)&&Finite(g.u)&&Finite(g.v)&&
        std::fabs(Norm(g.axis)-1.0)<=OrthonormalTolerance&&
        std::fabs(Norm(g.u)-1.0)<=OrthonormalTolerance&&std::fabs(Norm(g.v)-1.0)<=OrthonormalTolerance&&
        std::fabs(Dot(g.axis,g.u))<=OrthonormalTolerance&&std::fabs(Dot(g.axis,g.v))<=OrthonormalTolerance&&
        std::fabs(Dot(g.u,g.v))<=OrthonormalTolerance;
    // Deliberately no cross(u,v)==axis requirement: mirrors and the signed
    // machining direction may reverse the retained contour handedness.
}
inline bool Offset(const Point8& base,const Point3& delta,double errorBound,Point8& output) noexcept
{
    output=base;Point3 error{};
    for(unsigned a=0;a<3;++a){output[a]=base[a]+delta[a];error[a]=(output[a]-base[a])-delta[a];}
    return Finite(output)&&Finite(delta)&&Finite(error)&&Norm(error)<=errorBound;
}
inline double RadiusAt(const Geometry& g,double depth) noexcept
{
    if(depth==0.0)return g.radiusMm;
    if(depth==g.radiusMm)return 0.0;
    return g.radiusLaw==RadiusLaw::Linear?g.radiusMm-depth:
        g.radiusMm*std::sqrt((g.radiusMm-depth)/g.radiusMm)*std::sqrt(1.0+depth/g.radiusMm);
}
inline bool RawLayer(const Geometry& g,unsigned index,Layer& out) noexcept
{
    out=Layer{};
    if(index>g.circleLayerCount)return false;
    out.index=index;out.terminal=index==g.circleLayerCount;
    if(out.terminal){out.center=g.endMCS;out.depthMm=g.radiusMm;return true;}
    out.depthMm=static_cast<double>(index)*g.layerStepMm;
    if(!std::isfinite(out.depthMm)||out.depthMm<0.0||out.depthMm>=g.radiusMm)return false;
    out.radiusMm=RadiusAt(g,out.depthMm);out.arcLengthMm=(QuadrantRestricted(g)?QuadrantUnitPathLength(g):TwoPi)*out.radiusMm;
    if(!Positive(out.radiusMm)||!Positive(out.arcLengthMm))return false;
    Point3 delta{};const double retreat=out.depthMm-g.radiusMm;
    for(unsigned a=0;a<3;++a)delta[a]=g.axis[a]*retreat;
    return Offset(g.endMCS,delta,g.arithmeticErrorBoundMm,out.center);
}
inline bool ScalarShape(const Geometry& g) noexcept
{
    if(!Positive(g.radiusMm)||!Positive(g.layerStepMm)||!Positive(g.travelMm)||!Positive(g.feedMmMin)||
        !g.circleLayerCount||g.circleLayerCount>NCG76Sphere::MaximumLayers||
        (g.radiusLaw!=RadiusLaw::Linear&&g.radiusLaw!=RadiusLaw::TrueSphere)||!Basis(g)||
        !Finite(g.startMCS)||!Finite(g.endMCS))return false;
    for(unsigned a=3;a<8;++a)if(!Bits(g.startMCS[a],g.endMCS[a]))return false;
    Point3 delta{},expected{},error{};
    for(unsigned a=0;a<3;++a){delta[a]=g.endMCS[a]-g.startMCS[a];expected[a]=g.axis[a]*g.travelMm;error[a]=delta[a]-expected[a];}
    const double difference=Norm(error);
    if(!Finite(delta)||!Finite(expected)||!std::isfinite(difference)||!Positive(Norm(delta))||
        difference>MaximumArithmeticErrorMm||difference>g.travelMm/64.0)return false;
    // Keep the exact admitted layer count; never silently truncate or add a
    // tiny ring after converting R/K into native millimetres.
    double ratio=g.radiusMm/g.layerStepMm;
    if(!Positive(ratio))return false;
    const double nearest=std::floor(ratio+.5);
    if(nearest>=1.0&&std::fabs(ratio-nearest)<=8.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,ratio))ratio=nearest;
    return std::ceil(ratio)==static_cast<double>(g.circleLayerCount);
}
inline bool Derive(const NCG76SphereCoordinates::NativePlan& source,Geometry& output) noexcept
{
    Geometry g{};g.frame=source.frame;g.descriptor=source.descriptor;
    g.startMCS=source.frame.startMCS;g.endMCS=source.endMCS;g.axis=source.axis;g.u=source.u;g.v=source.v;
    g.radiusMm=source.radiusMm;g.layerStepMm=source.layerStepMm;g.travelMm=source.travelMm;
    g.feedMmMin=source.descriptor.input.feedMmMin;g.circleLayerCount=source.descriptor.circleLayerCount;
    g.radiusLaw=source.descriptor.input.radiusLaw;
    if(!ScalarShape(g))return false;
    // One physical-mm arithmetic budget, independent of how large the frame
    // offsets or origins are. It is separate from the admitted source bound.
    double envelope=0.0;
    for(unsigned a=0;a<3;++a){const double extent=std::fabs(g.endMCS[a])+2.0*g.radiusMm;
        if(!std::isfinite(extent))return false;
        envelope=(std::max)(envelope,(std::max)(std::fabs(g.startMCS[a]),extent));}
    g.arithmeticErrorBoundMm=std::nextafter(envelope*(64.0*std::numeric_limits<double>::epsilon()),
        std::numeric_limits<double>::infinity());
    if(!Positive(g.arithmeticErrorBoundMm)||g.arithmeticErrorBoundMm>MaximumArithmeticErrorMm)return false;
    Layer first{},last{};
    if(!RawLayer(g,0,first)||!RawLayer(g,g.circleLayerCount-1U,last))return false;
    g.minimumCircleRadiusMm=last.radiusMm;g.maximumCircleArcLengthMm=TwoPi*g.radiusMm;
    const double lastGap=g.radiusMm-last.depthMm;
    const double feature=(std::min)(g.travelMm,(std::min)(g.radiusMm,(std::min)(g.layerStepMm,lastGap)));
    if(!Positive(feature)||g.arithmeticErrorBoundMm>feature/64.0||
        g.arithmeticErrorBoundMm>g.minimumCircleRadiusMm/64.0||!Positive(1.0/g.minimumCircleRadiusMm)||
        !Positive(g.maximumCircleArcLengthMm))return false;
    // Analytic circles have no 24-chord sagitta term. Carry coordinate
    // rounding only, and expand the whole path envelope outwards.
    g.coordinateErrorBoundMm=source.coordinateErrorBoundMm+g.arithmeticErrorBoundMm;
    if(!Positive(g.coordinateErrorBoundMm))return false;
    g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
    for(unsigned a=0;a<3;++a){
        const double amplitude=std::hypot(g.u[a],g.v[a]);
        g.maxCircleTangentAbs[a]=amplitude==0.0?0.0:std::nextafter(amplitude*(1.0+16.0*std::numeric_limits<double>::epsilon()),
            std::numeric_limits<double>::infinity());
        g.maxCircleCurvatureAbs[a]=amplitude==0.0?0.0:std::nextafter(g.maxCircleTangentAbs[a]/g.minimumCircleRadiusMm,
            std::numeric_limits<double>::infinity());
        const double excursion=g.radiusMm*g.maxCircleTangentAbs[a];
        // The center segment and maximum orbit amplitude contain every ring,
        // initial depth/retreat and straight HOLD/resume leg. These are path
        // bounds, not a claim about machine following error or stop overrun.
        const double lower=(std::min)(g.startMCS[a],(std::min)(first.center[a],g.endMCS[a])-excursion);
        const double upper=(std::max)(g.startMCS[a],(std::max)(first.center[a],g.endMCS[a])+excursion);
        g.boundsMinMCS[a]=std::nextafter(lower-g.coordinateErrorBoundMm,-std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[a]=std::nextafter(upper+g.coordinateErrorBoundMm,std::numeric_limits<double>::infinity());
        if(!std::isfinite(g.maxCircleTangentAbs[a])||!std::isfinite(g.maxCircleCurvatureAbs[a])||
            !std::isfinite(g.boundsMinMCS[a])||!std::isfinite(g.boundsMaxMCS[a]))return false;
    }
    g.version=Version;g.valid=true;output=g;return true;
}
}
inline bool SameGeometry(const Geometry& a,const Geometry& b) noexcept
{
    return a.kind==b.kind&&a.valid==b.valid&&a.quadrantMask==b.quadrantMask&&a.version==b.version&&a.circleLayerCount==b.circleLayerCount&&a.radiusLaw==b.radiusLaw&&
        Detail::Same(a.arcCenterMCS,b.arcCenterMCS)&&Detail::Same(a.arcNormal,b.arcNormal)&&
        Detail::Bits(a.arcSweepRad,b.arcSweepRad)&&a.arcDirection==b.arcDirection&&
        NCG76SphereCoordinates::SameFrame(a.frame,b.frame)&&
        (a.kind==Kind::OrbitContour?NCG76OrbitContour::SameDescriptor(a.orbit,b.orbit):
            a.kind==Kind::SphericalSpiral?NCG76P51::Same(a.sphericalSpiral,b.sphericalSpiral):
            NCG76Sphere::SameDescriptor(a.descriptor,b.descriptor))&&
        Detail::Same(a.startMCS,b.startMCS)&&Detail::Same(a.endMCS,b.endMCS)&&
        Detail::Same(a.boundsMinMCS,b.boundsMinMCS)&&Detail::Same(a.boundsMaxMCS,b.boundsMaxMCS)&&
        Detail::Same(a.axis,b.axis)&&Detail::Same(a.u,b.u)&&Detail::Same(a.v,b.v)&&
        Detail::Same(a.maxCircleTangentAbs,b.maxCircleTangentAbs)&&Detail::Same(a.maxCircleCurvatureAbs,b.maxCircleCurvatureAbs)&&
        Detail::Bits(a.radiusMm,b.radiusMm)&&Detail::Bits(a.layerStepMm,b.layerStepMm)&&
        Detail::Bits(a.travelMm,b.travelMm)&&Detail::Bits(a.feedMmMin,b.feedMmMin)&&
        Detail::Bits(a.minimumCircleRadiusMm,b.minimumCircleRadiusMm)&&Detail::Bits(a.maximumCircleArcLengthMm,b.maximumCircleArcLengthMm)&&
        Detail::Bits(a.arithmeticErrorBoundMm,b.arithmeticErrorBoundMm)&&Detail::Bits(a.coordinateErrorBoundMm,b.coordinateErrorBoundMm);
}
inline bool Build(const NCG76SphereCoordinates::NativePlan& input,Geometry& output) noexcept
{
    const NCG76SphereCoordinates::NativePlan source=input;output=Geometry{};
    return NCG76SphereCoordinates::Valid(source)&&Detail::Derive(source,output);
}
// Native G01/G02/G03 primitives share the cycle and condition configuration,
// while retaining their own canonical source and a single nominal station.
namespace Detail
{
inline Point3 Cross(const Point3& a,const Point3& b) noexcept
{return Point3{{a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}};}
inline bool PrimitiveSource(const NCG76SphereCoordinates::FrozenFrame& frame,
    const Point8& target,double feed,Geometry& g,bool coordinatedLine=false) noexcept
{
    if(!NCG76SphereCoordinates::ValidFrame(frame)||!Finite(target)||!Positive(feed)||feed>100000.0)return false;
    const auto& identity=frame.translation.axisIdentity;
    for(unsigned a=3U;a<8U;++a)
        if((!coordinatedLine||a>=6U||!identity.exists[a])&&!Bits(frame.startMCS[a],target[a]))return false;
    if(coordinatedLine&&frame.fixedEccentric&&!Bits(frame.startMCS[3],target[3]))return false;
    g.frame=frame;g.startMCS=frame.startMCS;g.endMCS=target;g.feedMmMin=feed;
    return true;
}
inline bool PrimitiveBudget(Geometry& g,double feature,double envelope) noexcept
{
    g.arithmeticErrorBoundMm=std::nextafter(envelope*(64.0*std::numeric_limits<double>::epsilon()),
        std::numeric_limits<double>::infinity());
    if(!Positive(g.arithmeticErrorBoundMm)||g.arithmeticErrorBoundMm>MaximumArithmeticErrorMm||
       !Positive(feature)||g.arithmeticErrorBoundMm>feature/64.0)return false;
    g.coordinateErrorBoundMm=g.arithmeticErrorBoundMm;
    return true;
}
inline bool ArcMappingEnvelope(const NCG76SphereCoordinates::FrozenFrame& frame,
    double radius,double& envelope,double axialTravel=0.0) noexcept
{
    // G90 endpoints pass through affine points, whereas IJK passes through
    // vectors. Small native endpoints therefore do not bound cancellation at
    // the point map's scale/mirror/rotation centres and fixed offsets. Trace
    // absolute operand magnitudes through those same active stages. The L1
    // envelope covers XYZ and the forward/inverse dependency paths remain
    // inside PrimitiveBudget's existing 64-epsilon arithmetic allowance.
    // G91 uses start + a vector; its local native envelope already applies.
    if(frame.translation.distanceMode!=90)return true;
    const auto& s=frame.translation;
    const double span=2.0*radius+std::fabs(axialTravel)+MaximumArithmeticErrorMm+
        NCG76SphereCoordinates::MaximumMappingErrorMm;
    // An admitted endpoint is within a native diameter, plus the two existing
    // admission fences, of the accepted start. These fences bound the input
    // domain only; they are not added to the resulting arithmetic tolerance.
    Point3 magnitude{};
    for(unsigned a=0U;a<3U;++a){
        magnitude[a]=std::fabs(frame.programStart[a])+
            span/(frame.fixedEccentric?1.0:frame.nativeScale);
        if(frame.fixedEccentric){
            magnitude[a]+=std::fabs(s.extOffsetMM[a])+std::fabs(s.wcsOffsetMM[a])+
                std::fabs(frame.signedEccentricOffset[a]);
        }else{
            if(s.scalingMode==51&&s.scalingFactor!=1.0)
                magnitude[a]=std::fabs(s.scalingCenterMM[a])+
                    (magnitude[a]+std::fabs(s.scalingCenterMM[a]))*s.scalingFactor;
            if((s.mirrorMask&(1U<<a))!=0U)
                magnitude[a]+=2.0*std::fabs(s.mirrorCenterMM[a]);
        }
    }
    if(!frame.fixedEccentric){
        NCArcPlaneAxes plane{};if(!TryGetNCArcPlaneAxes(s.rotationPlane,plane))return false;
        double cosine=1.0,sine=0.0;
        NCTranslationRotationCoefficients(s,cosine,sine);
        if(cosine!=1.0||sine!=0.0){
            const double u=magnitude[plane.u]+std::fabs(s.rotationCenterMM[0]);
            const double v=magnitude[plane.v]+std::fabs(s.rotationCenterMM[1]);
            magnitude[plane.u]=std::fabs(cosine)*u+std::fabs(sine)*v+std::fabs(s.rotationCenterMM[0]);
            magnitude[plane.v]=std::fabs(sine)*u+std::fabs(cosine)*v+std::fabs(s.rotationCenterMM[1]);
        }
        for(unsigned a=0U;a<3U;++a)
            magnitude[a]+=std::fabs(s.extOffsetMM[a])+std::fabs(s.wcsOffsetMM[a])+
                std::fabs(NCTranslationToolOffsetMM(s,a))+(s.workMode==168?std::fabs(s.workOffset[a]):0.0);
        double angle=0.0;if(!TryGetNCTranslationWorkPlaneAngle(s,angle))return false;
        NCTranslationPlanarCoefficients(angle,cosine,sine);
        if(cosine!=1.0||sine!=0.0){
            const double u=magnitude[plane.u]+std::fabs(s.workRotationCenterMM[0]);
            const double v=magnitude[plane.v]+std::fabs(s.workRotationCenterMM[1]);
            magnitude[plane.u]=std::fabs(cosine)*u+std::fabs(sine)*v+std::fabs(s.workRotationCenterMM[0]);
            magnitude[plane.v]=std::fabs(sine)*u+std::fabs(cosine)*v+std::fabs(s.workRotationCenterMM[1]);
        }
    }
    const double mapped=magnitude[0]+magnitude[1]+magnitude[2];
    if(!Finite(magnitude)||!std::isfinite(mapped))return false;
    envelope=(std::max)(envelope,mapped);return true;
}
inline double NativeLineError(const Geometry& g,unsigned axis) noexcept
{
    if(axis>=6U)return 0.0;
    if(g.frame.translation.axisIdentity.nativeUnit[axis]==1U)return g.coordinateErrorBoundMm;
    const double scale=(std::max)(std::fabs(g.startMCS[axis]),std::fabs(g.endMCS[axis]));
    return std::nextafter(scale*(64.0*std::numeric_limits<double>::epsilon()),
        std::numeric_limits<double>::infinity());
}
inline bool DeriveLine(const NCG76SphereCoordinates::FrozenFrame& frame,
    const Point8& target,double feed,Geometry& out) noexcept
{
    Geometry g{};g.kind=Kind::Line;
    if(!PrimitiveSource(frame,target,feed,g,true))return false;
    const auto& identity=frame.translation.axisIdentity;
    Point8 delta{};double envelope=0.0;bool moving=false;
    for(unsigned a=0U;a<6U;++a){
        delta[a]=target[a]-frame.startMCS[a];moving=moving||delta[a]!=0.0;
        if(identity.exists[a]&&identity.nativeUnit[a]==1U)
            envelope=(std::max)(envelope,(std::max)(std::fabs(target[a]),std::fabs(frame.startMCS[a])));
    }
    if(!Finite(delta)||!EDM384Axes::LinearDistance(identity,frame.startMCS,target,g.travelMm))return false;
    if(g.travelMm==0.0){
        // A stationary endpoint remains legal; a rotary-only GAP move has no
        // configured millimetre feed metric and cannot borrow degrees as mm.
        if(moving)return false;
        if(!PrimitiveBudget(g,1.0,(std::max)(1.0,envelope)))return false;
        g.endMCS=g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
        g.version=Version;g.valid=true;out=g;return true;
    }
    if(!Positive(g.travelMm)||g.travelMm>10000.0||!PrimitiveBudget(g,g.travelMm,envelope))return false;
    for(unsigned a=0U;a<6U;++a){
        const double ratio=delta[a]/g.travelMm;
        if(!std::isfinite(ratio)||(delta[a]!=0.0&&ratio==0.0))return false;
        if(a<3U){g.axis[a]=ratio;g.maxCircleTangentAbs[a]=std::fabs(ratio);}
    }
    g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
    for(unsigned a=0U;a<6U;++a)if(identity.exists[a]){
        const double error=NativeLineError(g,a);
        if(!std::isfinite(error)||error<0.0)return false;
        // Stationary axes retain their exact admitted position; moving native
        // rotary bounds use degrees, never the millimetre arithmetic fence.
        if(delta[a]==0.0)continue;
        g.boundsMinMCS[a]=std::nextafter((std::min)(g.startMCS[a],g.endMCS[a])-error,
            -std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[a]=std::nextafter((std::max)(g.startMCS[a],g.endMCS[a])+error,
            std::numeric_limits<double>::infinity());
        if(!std::isfinite(g.boundsMinMCS[a])||!std::isfinite(g.boundsMaxMCS[a]))return false;
    }
    g.version=Version;g.valid=true;out=g;return true;
}
inline bool DeriveArc(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& target,
    const Point3& center,const Point3& normal,int direction,double feed,bool fullCircle,Geometry& out) noexcept
{
    Geometry g{};g.kind=Kind::Arc;
    if(!PrimitiveSource(frame,target,feed,g)||!Finite(center)||!Finite(normal)||(direction!=1&&direction!=-1))return false;
    const double normalLength=Norm(normal);
    if(!Positive(normalLength)||std::fabs(normalLength-1.0)>OrthonormalTolerance)return false;
    Point3 radial{},endRadial{},unitNormal{};double envelope=0.0;
    for(unsigned a=0U;a<3U;++a){radial[a]=g.startMCS[a]-center[a];endRadial[a]=g.endMCS[a]-center[a];unitNormal[a]=normal[a]/normalLength;}
    NCArcPlaneAxes plane{};
    if(!TryGetNCArcPlaneAxes(frame.translation.rotationPlane,plane))return false;
    const bool nativePlane=unitNormal[plane.u]==0.0&&unitNormal[plane.v]==0.0&&
        std::fabs(unitNormal[plane.normal])==1.0;
    if(nativePlane&&g.startMCS[plane.normal]!=g.endMCS[plane.normal]){
        // Native G17/G18/G19 maps mix only u/v. The normal stays a single
        // signed machine axis, including a mirror in or normal to the plane.
        if(center[plane.normal]!=g.startMCS[plane.normal])return false;
        g.layerStepMm=(g.endMCS[plane.normal]-g.startMCS[plane.normal])*unitNormal[plane.normal];
        endRadial[plane.normal]=radial[plane.normal];
        envelope=std::fabs(g.endMCS[plane.normal]);
    }
    g.radiusMm=Norm(radial);
    if(!Finite(radial)||!Finite(endRadial)||!Positive(g.radiusMm)||g.radiusMm>10000.0||!Positive(1.0/g.radiusMm))return false;
    for(unsigned a=0U;a<3U;++a){g.u[a]=radial[a]/g.radiusMm;
        envelope=(std::max)(envelope,(std::max)(std::fabs(g.startMCS[a]),std::fabs(center[a])+g.radiusMm));}
    const double axialTravel=ArcAxialTravelMm(g);
    const bool helical=axialTravel!=0.0;
    if((!fullCircle||helical)&&!ArcMappingEnvelope(frame,g.radiusMm,envelope,axialTravel))return false;
    if(!PrimitiveBudget(g,g.radiusMm,envelope))return false;
    if(std::fabs(Dot(radial,unitNormal))>g.arithmeticErrorBoundMm||
       std::fabs(Dot(endRadial,unitNormal))>g.arithmeticErrorBoundMm||
       std::fabs(Norm(endRadial)-g.radiusMm)>g.arithmeticErrorBoundMm)return false;
    g.v=Cross(unitNormal,g.u);for(double& x:g.v)x*=static_cast<double>(direction);
    if(std::fabs(Norm(g.v)-1.0)>OrthonormalTolerance||std::fabs(Dot(g.u,g.v))>OrthonormalTolerance)return false;
    bool same=true;
    for(unsigned a=0U;a<3U;++a)if(!helical||a!=plane.normal)
        same=same&&Bits(g.startMCS[a],g.endMCS[a]);
    if(fullCircle!=same)return false;
    double angle=fullCircle?TwoPi:std::atan2(Dot(endRadial,g.v),Dot(endRadial,g.u));
    if(!fullCircle&&angle<=0.0)angle+=TwoPi;
    if(!Positive(angle)||angle>TwoPi||(!fullCircle&&angle==TwoPi))return false;
    g.arcSweepRad=angle;g.arcCenterMCS=center;g.arcNormal=normal;g.arcDirection=direction;g.axis=g.v;
    const double planarLength=g.radiusMm*angle;
    g.travelMm=helical?std::hypot(planarLength,axialTravel):planarLength;
    g.minimumCircleRadiusMm=g.radiusMm;g.maximumCircleArcLengthMm=g.travelMm;
    if(!Positive(g.travelMm)||g.travelMm>10000.0||g.arithmeticErrorBoundMm>g.travelMm/64.0)return false;
    const double planarRatio=helical?planarLength/g.travelMm:1.0;
    const double axialRatio=helical?axialTravel/g.travelMm:0.0;
    if(helical&&(!Positive(planarRatio)||axialRatio==0.0||
        g.arithmeticErrorBoundMm>std::fabs(axialTravel)/64.0))return false;
    if(helical)for(unsigned a=0U;a<3U;++a)g.axis[a]=g.v[a]*planarRatio+unitNormal[a]*axialRatio;
    g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
    for(unsigned a=0U;a<3U;++a){
        const double amplitude=std::hypot(g.u[a],g.v[a]);
        const double tangent=helical?amplitude*planarRatio+std::fabs(unitNormal[a]*axialRatio):amplitude;
        g.maxCircleTangentAbs[a]=tangent==0.0?0.0:std::nextafter(tangent*(1.0+16.0*std::numeric_limits<double>::epsilon()),
            std::numeric_limits<double>::infinity());
        const double curvature=helical?amplitude*planarRatio*planarRatio/g.radiusMm:g.maxCircleTangentAbs[a]/g.radiusMm;
        g.maxCircleCurvatureAbs[a]=curvature==0.0?0.0:std::nextafter(curvature*(helical?1.0+16.0*std::numeric_limits<double>::epsilon():1.0),
            std::numeric_limits<double>::infinity());
        double low=(std::min)(g.startMCS[a],g.endMCS[a]),high=(std::max)(g.startMCS[a],g.endMCS[a]);
        // The helical native normal is monotonic; its extrema are the two
        // exact endpoints. The other axes retain the analytic arc extrema.
        double extreme=std::atan2(g.v[a],g.u[a]);if(extreme<0.0)extreme+=TwoPi;
        for(unsigned k=0U;k<2U&&(!helical||a!=plane.normal);++k){double q=extreme+static_cast<double>(k)*Pi;if(q>TwoPi)q-=TwoPi;
            if(q<=angle){const double value=center[a]+g.radiusMm*(g.u[a]*std::cos(q)+g.v[a]*std::sin(q));
                low=(std::min)(low,value);high=(std::max)(high,value);}}
        g.boundsMinMCS[a]=std::nextafter(low-g.coordinateErrorBoundMm,-std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[a]=std::nextafter(high+g.coordinateErrorBoundMm,std::numeric_limits<double>::infinity());
        if(!std::isfinite(g.maxCircleCurvatureAbs[a])||!std::isfinite(g.boundsMinMCS[a])||!std::isfinite(g.boundsMaxMCS[a]))return false;
    }
    g.version=Version;g.valid=true;out=g;return true;
}
}
inline bool BuildLine(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& target,
    double feed,Geometry& output) noexcept
{
    const auto frozenFrame=frame;const Point8 frozenTarget=target;output=Geometry{};
    return Detail::DeriveLine(frozenFrame,frozenTarget,feed,output);
}
// The producer resolves native rotary G90 topology using installed policy
// before this call. A single metric station then coordinates all native axes.
inline bool BuildNativeCoordinatedLine(const NCG76SphereCoordinates::FrozenFrame& frame,
    const Point8& nativeEndpoint,double feedMmMin,Geometry& output) noexcept
{
    const auto frozenFrame=frame;const Point8 frozenTarget=nativeEndpoint;output=Geometry{};
    return Detail::DeriveLine(frozenFrame,frozenTarget,feedMmMin,output);
}
inline bool BuildCoordinatedLine(const NCG76SphereCoordinates::FrozenFrame& frame,
    const Point8& authoredTarget,unsigned authoredMask,double feedMmMin,Geometry& output) noexcept
{
    const auto frozenFrame=frame;const Point8 frozenAuthored=authoredTarget;output=Geometry{};
    Point8 native{};
    return NCG76SphereCoordinates::MapCoordinatedPoint(frozenFrame,frozenAuthored,authoredMask,native)==
        NCG76SphereCoordinates::Status::Ok&&Detail::DeriveLine(frozenFrame,native,feedMmMin,output);
}
inline bool LinearDistance(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& start,
    const Point8& end,double& output) noexcept
{return EDM384Axes::LinearDistance(frame.translation.axisIdentity,start,end,output);}
inline bool LineNativeRatio(const Geometry& geometry,Point8& output) noexcept
{
    output=Point8{};
    if(!geometry.valid||geometry.kind!=Kind::Line||!Detail::Positive(geometry.travelMm))return false;
    for(unsigned axis=0U;axis<6U;++axis){
        const double delta=geometry.endMCS[axis]-geometry.startMCS[axis];
        output[axis]=delta/geometry.travelMm;
        if(!std::isfinite(output[axis])||(delta!=0.0&&output[axis]==0.0))return false;
    }
    return true;
}
inline double NativeAxisErrorBound(const Geometry& geometry,unsigned axis) noexcept
{return geometry.kind==Kind::Line?Detail::NativeLineError(geometry,axis):geometry.coordinateErrorBoundMm;}
inline bool BuildArc(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& target,
    const Point3& center,const Point3& normal,int direction,double feed,bool fullCircle,Geometry& output) noexcept
{
    const auto frozenFrame=frame;const Point8 frozenTarget=target;const Point3 frozenCenter=center,frozenNormal=normal;output=Geometry{};
    return Detail::DeriveArc(frozenFrame,frozenTarget,frozenCenter,frozenNormal,direction,feed,fullCircle,output);
}
// Pole and sphere basis are already resolved in native machine millimetres.
// Projecting a mapped program basis vector also keeps the original handedness
// through mirror and coordinate rotation.
inline unsigned SphericalSpiralMode(const Geometry& g) noexcept
{
    if(g.kind!=Kind::SphericalSpiral)return 0U;
    return g.arcDirection==0?51U:g.arcDirection==53?53U:0U;
}
inline Point3 SphericalSurfaceAxis(const Geometry& g) noexcept
{
    Point3 axis=g.axis;
    if(SphericalSpiralMode(g)==53U)for(double& component:axis)component=-component;
    return axis;
}
namespace Detail {
inline bool BuildBallBasis(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& pole,Geometry& g) noexcept
{
    Point3 travel{};
    for(unsigned i=0U;i<3U;++i)travel[i]=pole[i]-g.startMCS[i];
    g.travelMm=Norm(travel);
    if(!Positive(g.travelMm)||g.travelMm>10000.0)return false;
    for(unsigned i=0U;i<3U;++i)g.axis[i]=travel[i]/g.travelMm;
    std::array<Point3,3U> basis{};
    unsigned reference=0U;
    for(unsigned i=0U;i<3U;++i){
        Point3 cardinal{};cardinal[i]=1.0;
        if(NCG76SphereCoordinates::MapVector(frame,cardinal,basis[i])!=NCG76SphereCoordinates::Status::Ok)return false;
        for(auto& value:basis[i])value/=frame.nativeScale;
        if(std::fabs(Dot(g.axis,basis[i]))<std::fabs(Dot(g.axis,basis[reference])))reference=i;
    }
    const double axial=Dot(g.axis,basis[reference]);
    for(unsigned i=0U;i<3U;++i)g.u[i]=basis[reference][i]-axial*g.axis[i];
    const double normal=Norm(g.u);
    if(!Positive(normal))return false;
    for(auto& value:g.u)value/=normal;
    g.v=Cross(g.axis,g.u);
    const double handedness=Dot(Cross(basis[0],basis[1]),basis[2]);
    if(handedness<0.0)for(auto& value:g.v)value=-value;
    return true;
}
}
inline bool BuildBallRadial(unsigned mode,const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& hub,
    double radiusMm,double angleDeg,unsigned directions,double feedMmMin,bool finish,Geometry& result) noexcept;
inline bool BuildSphericalScan(unsigned mode,const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& pole,
    double radiusMm,double maxPitchMm,double angleDeg,double feedMmMin,Geometry& result) noexcept
{
    Geometry g{};
    if((mode!=51U&&mode!=53U)||!Detail::PrimitiveSource(frame,pole,feedMmMin,g)||frame.fixedEccentric||
       !std::isfinite(radiusMm)||radiusMm<=0.0||radiusMm>1000.0||
       !std::isfinite(maxPitchMm)||maxPitchMm<=0.0||maxPitchMm>1000.0)return false;
    if(!Detail::BuildBallBasis(frame,pole,g))return false;
    g.kind=Kind::SphericalSpiral;
    g.arcDirection=mode==53U?53:0;
    NCG76P51::Curve curve{};
    if(!Detail::Basis(g)||!NCG76P51::Build(radiusMm,angleDeg,maxPitchMm,curve)||
       !NCG76P51::Bounds(curve,pole,SphericalSurfaceAxis(g),g.u,g.v,g.boundsMinMCS,g.boundsMaxMCS))return false;
    double envelope=0.0;
    for(unsigned i=0U;i<3U;++i){
        g.boundsMinMCS[i]=(std::min)(g.boundsMinMCS[i],g.startMCS[i]);
        g.boundsMaxMCS[i]=(std::max)(g.boundsMaxMCS[i],g.startMCS[i]);
        envelope=(std::max)(envelope,(std::max)(std::fabs(g.boundsMinMCS[i]),std::fabs(g.boundsMaxMCS[i])));
    }
    const double smallestFeature=(std::min)({g.travelMm,radiusMm,maxPitchMm,curve.rimRadiusMm});
    if(!Detail::ArcMappingEnvelope(frame,(std::max)(radiusMm,g.travelMm),envelope)||
       !Detail::PrimitiveBudget(g,smallestFeature,envelope))return false;
    for(unsigned i=0U;i<3U;++i){
        g.boundsMinMCS[i]=std::nextafter(g.boundsMinMCS[i]-g.coordinateErrorBoundMm,-std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[i]=std::nextafter(g.boundsMaxMCS[i]+g.coordinateErrorBoundMm,std::numeric_limits<double>::infinity());
    }
    ::new(static_cast<void*>(&g.sphericalSpiral)) NCG76P51::Curve(curve);
    g.radiusMm=radiusMm;
    g.layerStepMm=maxPitchMm;
    g.maximumCircleArcLengthMm=NCG76P51::Length(curve);
    g.circleLayerCount=1U;
    g.maxCircleTangentAbs.fill(1.0);
    // The active P51 leg applies its curvature limit. Do not slow the axial lead.
    g.version=Version;
    g.valid=true;
    result=g;
    return true;
}
inline bool BuildSphericalSpiral(const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& pole,
    double radiusMm,double maxPitchMm,double angleDeg,double feedMmMin,Geometry& result) noexcept
{return BuildSphericalScan(51U,frame,pole,radiusMm,maxPitchMm,angleDeg,feedMmMin,result);}
inline bool SphericalSpiralAt(const Geometry& g,double station,Point8& point,Point3& tangent,Point3& curvature) noexcept
{
    return g.valid&&SphericalSpiralMode(g)!=0U&&
        NCG76P51::At(g.sphericalSpiral,g.endMCS,SphericalSurfaceAxis(g),g.u,g.v,station,point,tangent,curvature);
}
// Full admission check. Never call this from the periodic interpolation path.
inline bool Valid(const Geometry& g) noexcept
{
    const auto matchesTopology=[&g](Geometry& rebuilt) noexcept {
        if(HasJoinedBottomContour(g))Detail::SetProvenBottomJoin(rebuilt,true);
        return SameGeometry(g,rebuilt);
    };
    if(NCG76OrbitContour::IsBallRadial(g)){
        Geometry expected{};
        return g.valid&&g.version==Version&&BuildBallRadial(g.orbit.contourMode,g.frame,g.endMCS,
            g.radiusMm,g.orbit.source.shapeAngleDeg,g.orbit.source.polygonSides,g.feedMmMin,g.orbit.finishEnabled,expected)&&
            SameGeometry(g,expected);
    }
    if(NCG76OrbitContour::IsRadial(g)){
        if(!g.valid||g.version!=Version||!NCG76QuadrantGeometry::ValidMask(g.quadrantMask))return false;
        const auto& src=g.orbit.source;
        Geometry base{};
        if(!NCG76OrbitContour::BuildTimedContour(g.orbit.contourMode,g.frame,src.end,src.radiusMm,
            src.shapeAngleDeg,src.feedMmMin,g.orbit.finishEnabled,base,src.polygonSides,
            g.orbit.taperMode,g.orbit.taperMode?src.TaperAngleDeg():0.0,g.layerStepMm,src.zeroDepth))return false;
        if(g.quadrantMask!=15U&&!NCG76OrbitContour::DeriveRadial(base,base.arcNormal[0],g.quadrantMask,nullptr))return false;
        return matchesTopology(base);
    }
    if(!NCG76QuadrantGeometry::ValidMask(g.quadrantMask)||
       (g.quadrantMask!=15U&&!QuadrantRestricted(g)))return false;
    if(QuadrantRestricted(g)){
        Geometry base{},expected{};
        if(g.kind==Kind::Sphere){
            NCG76SphereCoordinates::NativePlan native{};
            if(NCG76SphereCoordinates::BuildNative(g.frame,g.descriptor,native)!=NCG76SphereCoordinates::Status::Ok||
               !Build(native,base))return false;
        }else if(g.kind==Kind::OrbitContour){
            const auto& source=g.orbit.source;const unsigned mode=g.orbit.contourMode?g.orbit.contourMode:11U;
            if(!NCG76OrbitContour::BuildTimedContour(mode,g.frame,source.end,source.radiusMm,source.shapeAngleDeg,
                source.feedMmMin,g.orbit.finishEnabled,base,source.polygonSides,g.orbit.taperMode,
                g.orbit.taperMode?source.TaperAngleDeg():0.0,0.05,source.zeroDepth))return false;
        }else return false;
        return ApplyQuadrants(base,g.quadrantMask,expected)&&matchesTopology(expected);
    }

    if(!g.valid||g.version!=Version)return false;
    if(g.kind==Kind::SphericalSpiral){
        Geometry expected{};
        return BuildSphericalScan(SphericalSpiralMode(g),g.frame,g.endMCS,g.radiusMm,g.layerStepMm,
            g.sphericalSpiral.polarAngleDeg,g.feedMmMin,expected)&&SameGeometry(g,expected);
    }
    if(g.kind==Kind::OrbitContour){
        Geometry expected{};
        if(g.orbit.source.zeroDepth){
            const auto& source=g.orbit.source;
            return NCG76OrbitContour::BuildTimedContour(g.orbit.contourMode,g.frame,source.end,source.radiusMm,
                source.shapeAngleDeg,source.feedMmMin,g.orbit.finishEnabled,expected,source.polygonSides,
                g.orbit.taperMode,source.TaperAngleDeg(),0.05,true)&&matchesTopology(expected);
        }
        if(NCG76Mode::IsTaper(NCG76OrbitContour::ModeP(g)))
            return NCG76OrbitContour::BuildTimedTaper(NCG76OrbitContour::ModeP(g),g.frame,
                g.orbit.source.end,g.orbit.source.radiusMm,g.orbit.source.shapeAngleDeg,
                g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected,g.orbit.source.polygonSides,
                g.orbit.taperMode,g.orbit.taperMode?g.orbit.source.TaperAngleDeg():0.0)&&matchesTopology(expected);
        if(NCG76Mode::IsFixedRadius(NCG76OrbitContour::ModeP(g)))
            return NCG76OrbitContour::BuildTimedFixedRadius(NCG76OrbitContour::ModeP(g),g.frame,
                g.orbit.source.end,g.orbit.source.radiusMm,g.orbit.source.shapeAngleDeg,
                g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected,g.orbit.source.polygonSides)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==27U)
            return NCG76OrbitContour::BuildTimedP27(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,
                g.orbit.source.polygonSides,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==26U)
            return NCG76OrbitContour::BuildTimedP26(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,
                g.orbit.source.polygonSides,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==25U)
            return NCG76OrbitContour::BuildTimedP25(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==24U)
            return NCG76OrbitContour::BuildTimedP24(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==23U)
            return NCG76OrbitContour::BuildTimedP23(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==22U)
            return NCG76OrbitContour::BuildTimedP22(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected)&&matchesTopology(expected);
        if(NCG76OrbitContour::ModeP(g)==21U)
            return NCG76OrbitContour::BuildTimedP21(g.frame,g.orbit.source.end,g.orbit.source.radiusMm,
                g.orbit.source.shapeAngleDeg,g.orbit.source.feedMmMin,g.orbit.finishEnabled,expected)&&matchesTopology(expected);
        return false;
    }
    if(g.kind!=Kind::Sphere){
        Geometry expected{};
        if(g.kind==Kind::Line)return Detail::DeriveLine(g.frame,g.endMCS,g.feedMmMin,expected)&&SameGeometry(g,expected);
        if(g.kind!=Kind::Arc)return false;
        const bool full=g.arcSweepRad==TwoPi;
        return Detail::DeriveArc(g.frame,g.endMCS,g.arcCenterMCS,g.arcNormal,g.arcDirection,g.feedMmMin,full,expected)&&SameGeometry(g,expected);
    }
    NCG76SphereCoordinates::NativePlan source{};Geometry expected{};
    return NCG76SphereCoordinates::BuildNative(g.frame,g.descriptor,source)==NCG76SphereCoordinates::Status::Ok&&
        Detail::Derive(source,expected)&&SameGeometry(g,expected);
}
inline bool LayerAt(const Geometry& g,unsigned index,Layer& output) noexcept
{
    if(Detail::Overlap(&g,sizeof(g),&output,sizeof(output)))return false;
    output=Layer{};
    if(!g.valid||g.version!=Version||index>g.circleLayerCount)return false;
    if(g.kind==Kind::Line||g.kind==Kind::Arc){if(index!=0U)return false;output.center=g.endMCS;output.terminal=true;return true;}
    if(g.kind==Kind::OrbitContour){
        if(index!=0U||!NCG76OrbitContour::IsCircleContour(g))return false;
        output.center=g.endMCS;output.radiusMm=g.radiusMm;output.arcLengthMm=(QuadrantRestricted(g)?QuadrantUnitPathLength(g):TwoPi)*g.radiusMm;
        return NCG76OrbitContour::FinishEnabled(g);
    }
    if(g.kind!=Kind::Sphere)return false;
    Layer layer{};if(!Detail::RawLayer(g,index,layer))return false;
    output=layer;return true;
}
inline bool ArcAt(const Geometry& g,double angleRad,Point8& position,Point3& tangent,Point3& curvature) noexcept
{
    if(Detail::Overlap(&g,sizeof(g),&position,sizeof(position))||Detail::Overlap(&g,sizeof(g),&tangent,sizeof(tangent))||
       Detail::Overlap(&g,sizeof(g),&curvature,sizeof(curvature))||Detail::Overlap(&position,sizeof(position),&tangent,sizeof(tangent))||
       Detail::Overlap(&position,sizeof(position),&curvature,sizeof(curvature))||Detail::Overlap(&tangent,sizeof(tangent),&curvature,sizeof(curvature)))return false;
    position=Point8{};tangent=Point3{};curvature=Point3{};
    if(!g.valid||g.version!=Version||g.kind!=Kind::Arc||!std::isfinite(angleRad)||angleRad<0.0||angleRad>g.arcSweepRad)return false;
    double sine=0.0,cosine=1.0;
    if(angleRad==Pi*.5){sine=1.0;cosine=0.0;}
    else if(angleRad==Pi){sine=0.0;cosine=-1.0;}
    else if(angleRad==Pi*1.5){sine=-1.0;cosine=0.0;}
    else if(angleRad!=0.0&&angleRad!=TwoPi){sine=std::sin(angleRad);cosine=std::cos(angleRad);}
    position=g.startMCS;
    const double axialTravel=ArcAxialTravelMm(g);
    const bool helical=axialTravel!=0.0;
    const double planarRatio=helical?g.radiusMm*g.arcSweepRad/g.travelMm:1.0;
    const double axialRatio=helical?axialTravel/g.travelMm:0.0;
    const double axialAdvance=helical?axialTravel*(angleRad/g.arcSweepRad):0.0;
    for(unsigned a=0U;a<3U;++a){const double radial=g.u[a]*cosine+g.v[a]*sine;
        position[a]=g.arcCenterMCS[a]+g.radiusMm*radial;
        tangent[a]=-g.u[a]*sine+g.v[a]*cosine;curvature[a]=-radial/g.radiusMm;
        if(helical){
            position[a]+=g.arcNormal[a]*axialAdvance;
            tangent[a]=tangent[a]*planarRatio+g.arcNormal[a]*axialRatio;
            curvature[a]*=planarRatio*planarRatio;
        }
    }
    if(angleRad==0.0)position=g.startMCS;else if(angleRad==g.arcSweepRad)position=g.endMCS;
    if(!Detail::Finite(position)||!Detail::Finite(tangent)||!Detail::Finite(curvature))return false;
    for(unsigned a=0U;a<3U;++a)if(position[a]<g.boundsMinMCS[a]||position[a]>g.boundsMaxMCS[a])return false;
    return true;
}
inline bool NominalAt(const Geometry& g,double fraction,Point8& position,Point3& tangent,Point3& curvature) noexcept
{
    if(Detail::Overlap(&g,sizeof(g),&position,sizeof(position))||Detail::Overlap(&g,sizeof(g),&tangent,sizeof(tangent))||
       Detail::Overlap(&g,sizeof(g),&curvature,sizeof(curvature))||Detail::Overlap(&position,sizeof(position),&tangent,sizeof(tangent))||
       Detail::Overlap(&position,sizeof(position),&curvature,sizeof(curvature))||Detail::Overlap(&tangent,sizeof(tangent),&curvature,sizeof(curvature)))return false;
    position=Point8{};tangent=Point3{};curvature=Point3{};
    if(!g.valid||g.version!=Version||!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    if(g.kind==Kind::Arc)return ArcAt(g,fraction==1.0?g.arcSweepRad:fraction*g.arcSweepRad,position,tangent,curvature);
    if(g.kind!=Kind::Line||(g.travelMm==0.0&&fraction!=0.0))return false;
    position=fraction==1.0?g.endMCS:g.startMCS;tangent=g.axis;curvature=Point3{};
    // Fixed and absent native axes retain their exact admitted spelling,
    // including signed zero; interpolating a zero delta can change its bits.
    if(fraction>0.0&&fraction<1.0)for(unsigned a=0U;a<6U;++a){
        const double delta=g.endMCS[a]-g.startMCS[a];
        if(delta!=0.0)position[a]=g.startMCS[a]+delta*fraction;
    }
    return Detail::Finite(position)&&Detail::Finite(tangent);
}
// Native analytic circle; tangent is dP/ds (unitless), curvature is dT/ds
// (1/mm). Thus velocity=tangent*speed and acceleration=tangent*scalarAccel
// +curvature*speed^2. Reflected u/v preserve the original contour direction.
inline bool CircleAt(const Geometry& g,unsigned layerIndex,double angleRad,Point8& position,
    Point3& tangent,Point3& curvature) noexcept
{
    if(Detail::Overlap(&g,sizeof(g),&position,sizeof(position))||Detail::Overlap(&g,sizeof(g),&tangent,sizeof(tangent))||
        Detail::Overlap(&g,sizeof(g),&curvature,sizeof(curvature))||
        Detail::Overlap(&position,sizeof(position),&tangent,sizeof(tangent))||
        Detail::Overlap(&position,sizeof(position),&curvature,sizeof(curvature))||
        Detail::Overlap(&tangent,sizeof(tangent),&curvature,sizeof(curvature)))return false;
    position=Point8{};tangent=Point3{};curvature=Point3{};
    if(!g.valid||g.version!=Version||!std::isfinite(angleRad)||angleRad<0.0)return false;
    if(angleRad>TwoPi){
        if(!QuadrantRestricted(g)||angleRad>2.0*TwoPi)return false;
        angleRad-=TwoPi;
    }
    if(g.kind==Kind::Arc)return layerIndex==0U&&ArcAt(g,angleRad,position,tangent,curvature);
    if(g.kind!=Kind::Sphere&&g.kind!=Kind::OrbitContour)return false;
    Layer layer{};if(!LayerAt(g,layerIndex,layer)||layer.terminal)return false;
    double sine=0.0,cosine=1.0;
    if(angleRad==Pi*.5){sine=1.0;cosine=0.0;}
    else if(angleRad==Pi){sine=0.0;cosine=-1.0;}
    else if(angleRad==Pi*1.5){sine=-1.0;cosine=0.0;}
    else if(angleRad!=0.0&&angleRad!=TwoPi){sine=std::sin(angleRad);cosine=std::cos(angleRad);}
    Point3 radial{},delta{},t{},k{};
    for(unsigned a=0;a<3;++a){radial[a]=g.u[a]*cosine+g.v[a]*sine;delta[a]=layer.radiusMm*radial[a];
        t[a]=-g.u[a]*sine+g.v[a]*cosine;k[a]=-radial[a]/layer.radiusMm;}
    Point8 point{};
    if(!Detail::Finite(t)||!Detail::Finite(k)||!Detail::Offset(layer.center,delta,g.arithmeticErrorBoundMm,point))return false;
    for(unsigned a=0;a<3;++a)if(point[a]<g.boundsMinMCS[a]||point[a]>g.boundsMaxMCS[a])return false;
    position=point;tangent=t;curvature=k;return true;
}
namespace Detail
{
inline bool QuadrantSummary(const Geometry& g,NCG76QuadrantGeometry::Summary& out) noexcept
{
    if(!QuadrantRestricted(g))return false;
    const unsigned mode=g.kind==Kind::Sphere?11U:(g.orbit.contourMode?g.orbit.contourMode:11U);
    return NCG76QuadrantGeometry::Describe(mode,g.kind==Kind::Sphere?0U:g.orbit.source.polygonSides,
        g.kind==Kind::Sphere?0.0:g.orbit.source.shapeAngleDeg,g.quadrantMask,out);
}
}
// Arc-only slots are idle for Sphere/OrbitContour. Restricted geometry uses
// them as value caches: arcDirection low byte=pieces, next byte=samples;
// arcSweepRad=unit tour length, arcCenterMCS[0]=unit perimeter length.
// This preserves all fixed banks; SameGeometry/Valid seal the cache too.
inline unsigned QuadrantPieceCount(const Geometry& g) noexcept
{return QuadrantRestricted(g)?static_cast<unsigned>(g.arcDirection)&255U:0U;}
inline double QuadrantUnitPathLength(const Geometry& g) noexcept
{return QuadrantRestricted(g)?g.arcSweepRad:0.0;}
inline double QuadrantPathLength(const Geometry& g,unsigned layerIndex) noexcept
{
    if(!QuadrantRestricted(g)||!g.valid)return 0.0;
    if(g.kind==Kind::OrbitContour)return layerIndex==0U?QuadrantUnitPathLength(g)*g.radiusMm:0.0;
    Layer layer{};return Detail::RawLayer(g,layerIndex,layer)&&!layer.terminal?
        QuadrantUnitPathLength(g)*layer.radiusMm:0.0;
}
inline bool QuadrantPieceAt(const Geometry& g,unsigned layerIndex,unsigned index,BoundaryPiece& output) noexcept
{
    if(Detail::Overlap(&g,sizeof(g),&output,sizeof(output)))return false;
    output=BoundaryPiece{};
    if(!QuadrantRestricted(g)||!g.valid||g.version!=Version)return false;
    double radius=g.radiusMm;Point8 center=g.endMCS;
    if(g.kind==Kind::Sphere){Layer layer{};if(!Detail::RawLayer(g,layerIndex,layer)||layer.terminal)return false;
        radius=layer.radiusMm;center=layer.center;
    }else if(layerIndex!=0U)return false;
    const unsigned mode=g.kind==Kind::Sphere?11U:(g.orbit.contourMode?g.orbit.contourMode:11U);
    NCG76QuadrantGeometry::Piece p{};
    if(index>=QuadrantPieceCount(g)||!NCG76QuadrantGeometry::PieceAtKnown(mode,
        g.kind==Kind::Sphere?0U:g.orbit.source.polygonSides,
        g.kind==Kind::Sphere?0.0:g.orbit.source.shapeAngleDeg,g.quadrantMask,index,g.arcCenterMCS[0],p))return false;
    Point3 begin{},end{};
    for(unsigned a=0U;a<3U;++a){begin[a]=radius*(g.u[a]*p.begin.x+g.v[a]*p.begin.y);
        end[a]=radius*(g.u[a]*p.end.x+g.v[a]*p.end.y);}
    if(!Detail::Offset(center,begin,g.arithmeticErrorBoundMm,output.start)||
       !Detail::Offset(center,end,g.arithmeticErrorBoundMm,output.end))return false;
    output.center=center;output.length=p.length*radius;output.prefix=p.prefix*radius;
    output.circle=p.circle;output.circleStartAngle=p.startAngle;output.circleEndAngle=p.endAngle;
    return Detail::Positive(output.length)&&std::isfinite(output.prefix)&&output.prefix>=0.0;
}
static_assert(std::is_trivially_copyable<Geometry>::value,"P50 analytic geometry is immutable value data");
}

namespace NCG76OrbitContour
{
#include "NCG76BallRadialGeometry.inl"
#include "NCG76RadialGeometry.inl"
namespace Detail
{
inline unsigned RawMode(const Geometry& g) noexcept
{if(IsBallRadial(g))return g.orbit.contourMode;
return (g.orbit.contourMode>=1U&&g.orbit.contourMode<=7U)?g.orbit.contourMode:g.orbit.contourMode==0U?11U:g.orbit.contourMode==12U?12U:g.orbit.contourMode==13U?13U:g.orbit.contourMode==14U?14U:g.orbit.contourMode==15U?15U:g.orbit.contourMode==16U?16U:g.orbit.contourMode==17U?17U:g.orbit.contourMode==21U?21U:g.orbit.contourMode==22U?22U:g.orbit.contourMode==23U?23U:g.orbit.contourMode==24U?24U:g.orbit.contourMode==25U?25U:g.orbit.contourMode==26U?26U:g.orbit.contourMode==27U?27U:0U;}
inline bool Ready(const Geometry& g) noexcept
{
    if(IsBallRadial(g))return g.valid&&g.version==NCG76SphereRuntimeGeometry::Version&&
        g.orbit.valid&&g.orbit.version==Version&&g.quadrantMask==15U&&
        g.orbit.source.polygonSides>=4U&&g.orbit.source.polygonSides<=12U&&
        g.orbit.source.polygonSides==g.arcNormal[2]&&g.radiusMm>0.0&&g.orbit.nominalLengthMm>0.0;
    return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&g.valid&&
        g.version==NCG76SphereRuntimeGeometry::Version&&g.orbit.valid&&g.orbit.version==Version&&
        NCG76SphereRuntimeGeometry::Detail::Positive(g.radiusMm)&&
        NCG76SphereRuntimeGeometry::Detail::Positive(g.orbit.nominalLengthMm)&&
        RawMode(g)!=0U&&NCG76QuadrantGeometry::ValidMask(g.quadrantMask)&&
        (!g.orbit.source.zeroDepth||(NCG76Mode::IsHoleExpansion(RawMode(g))&&g.startMCS==g.endMCS))&&
        g.orbit.source.targetAxis==UsesTargetAxis(RawMode(g),g.frame.physicalZManual,
            g.orbit.source.start,g.orbit.source.end)&&
        (g.orbit.taperMode==0U||(g.orbit.taperMode==1U&&NCG76Mode::IsTaper(RawMode(g))&&
            (g.frame.physicalZManual||IsRadial(g))&&NCG76TaperPolicy::ValidOptions(1U,g.orbit.source.TaperAngleDeg())&&
            std::isfinite(g.orbit.source.TaperLeadFraction())&&g.orbit.source.TaperLeadFraction()>=0.0&&
            g.orbit.source.TaperLeadFraction()<1.0))&&
        (NCG76Mode::IsPolygon(RawMode(g))?NCG76Mode::ValidPolygonSides(g.orbit.source.polygonSides):g.orbit.source.polygonSides==0U);
}
// A constant-R polygon and its center advance linearly between authored
// corners. The original 24 samples remain independent admission witnesses.
inline unsigned FixedSideCount(const Geometry& g) noexcept
{
    return g.quadrantMask==15U&&NCG76Mode::HasFixedStraightSides(g.orbit.contourMode)?
        (g.orbit.contourMode==6U?g.orbit.source.polygonSides:4U):0U;
}
inline unsigned FixedSideWitness(unsigned sides,unsigned vertex) noexcept
{
    if(!sides||vertex==0U)return vertex;
    return vertex==sides+2U?26U:1U+NCG76Mode::PolygonCornerSample(sides,vertex-1U);
}
inline bool SameFixed(const Point8& a,const Point8& b) noexcept
{for(unsigned i=3U;i<8U;++i)if(std::memcmp(&a[i],&b[i],sizeof(double))!=0)return false;return true;}
inline bool HasExpansionApproach(const Geometry& g) noexcept
{return NCG76Mode::IsHoleExpansion(RawMode(g))&&!g.orbit.source.zeroDepth;}
inline unsigned FullNominalCount(const Geometry& g) noexcept
{
    const bool hasExtraLeg=HasExpansionApproach(g)||NCG76Mode::IsFixedRadius(RawMode(g))||
        (g.orbit.taperMode==1U&&g.orbit.source.TaperLeadFraction()>0.0);
    return hasExtraLeg?26U:NominalLegCount;
}
// The unrestricted P11 taper and P21 hole expansion each have a single
// growing spiral. Their 24 authored samples remain admission witnesses.
// Leads, rim and return are separate stop-delimited features.
// In an unrestricted orbit descriptor arcDirection is otherwise unused.
constexpr int ContinuousSpiralDirection=-1;
inline bool AnalyticSpiral(const Geometry& g) noexcept
{
    return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        g.quadrantMask==15U&&g.arcDirection==ContinuousSpiralDirection;
}
inline unsigned SpiralIndex(const Geometry& g) noexcept
{
    if(g.orbit.contourMode==1U)return 1U; // Radial entry to the fixed-radius helix.
    if(g.orbit.contourMode==21U)return g.orbit.source.zeroDepth?0U:1U;
    return g.orbit.source.TaperLeadFraction()>0.0?1U:0U;
}
inline double SpiralLeadFraction(const Geometry& g) noexcept
{
    // P21 grows wholly in the target plane, including its I1 form whose
    // target center equals the start and whose XYZ words specify the normal.
    return g.orbit.contourMode==21U?1.0:g.orbit.source.TaperLeadFraction();
}
inline unsigned SpiralWitnessVertex(const Geometry& g,unsigned vertex) noexcept
{
    const unsigned grow=SpiralIndex(g);
    return vertex<=grow?vertex:vertex+NCG76::GrowSegments-1U;
}
// Integral of sqrt(A^2 + (2*pi*R*t)^2) from zero to t. A is the
// root-sum-square of axial growth and radial growth over one revolution.
inline double SpiralDistance(double t,double a,double ratio) noexcept
{
    const double x=t*ratio;
    const double x2=x*x;
    if(x<0.001)return t*a*(1.0+x2*(1.0/6.0-x2/40.0));
    const double root=std::sqrt(1.0+x2);
    return 0.5*t*a*(root+std::log(x+root)/x);
}
#include "NCG76CircularQuadrants.inl"
inline unsigned RestrictedNominalCount(const Geometry& g) noexcept
{
    if(!NCG76SphereRuntimeGeometry::QuadrantRestricted(g))return 0U;
    const unsigned samples=(static_cast<unsigned>(g.arcDirection)>>8U)&255U;
    if(!samples||samples>NCG76QuadrantGeometry::MaximumSamples)return 0U;
    const bool approach=HasExpansionApproach(g)||
        (g.orbit.taperMode==1U&&g.orbit.source.TaperLeadFraction()>0.0);
    return samples+1U+(approach||NCG76Mode::IsFixedRadius(RawMode(g))?1U:0U);
}
inline bool RestrictedVertex(const Geometry& g,unsigned vertex,Point8& output,Point8* centerOutput=nullptr) noexcept
{
    const unsigned mode=RawMode(g),count=RestrictedNominalCount(g);
    if(!count||vertex>count)return false;
    const bool expansion=NCG76Mode::IsHoleExpansion(mode),fixed=NCG76Mode::IsFixedRadius(mode);
    const double lead=g.orbit.taperMode==1U?g.orbit.source.TaperLeadFraction():0.0;
    const bool approach=HasExpansionApproach(g)||lead>0.0;
    Point8 center=g.startMCS;
    if(vertex==0U){output=g.startMCS;if(centerOutput)*centerOutput=center;return true;}
    if(vertex==count){output=g.endMCS;if(centerOutput)*centerOutput=g.endMCS;return true;}
    NCG76QuadrantGeometry::Point local{};double progress=0.0;
    if(approach&&vertex==1U){
        const double t=expansion?1.0:lead;
        center=g.startMCS;
        for(unsigned a=0U;a<3U;++a)center[a]=t==1.0?g.orbit.centerEndMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
        output=center;if(centerOutput)*centerOutput=center;return true;
    }
    const unsigned sample=vertex-(approach||fixed?1U:0U);
    if(!NCG76QuadrantGeometry::SampleAtKnown(mode,g.orbit.source.polygonSides,g.orbit.source.shapeAngleDeg,
        g.quadrantMask,sample,g.arcCenterMCS[0],(static_cast<unsigned>(g.arcDirection)>>8U)&255U,local,progress))return false;
    const double t=expansion?1.0:lead+(1.0-lead)*progress;
    for(unsigned a=0U;a<3U;++a)center[a]=t==0.0?g.orbit.centerStartMCS[a]:t==1.0?g.orbit.centerEndMCS[a]:
        g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
    output=center;const double radius=g.radiusMm*(fixed?1.0:progress);
    for(unsigned a=0U;a<3U;++a)output[a]+=radius*(g.orbit.unitU[a]*local.x+g.orbit.unitV[a]*local.y);
    if(centerOutput)*centerOutput=center;
    return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
}
inline bool NativeVertex(const Geometry& g,unsigned vertex,Point8& output) noexcept
{
    if(IsRadial(g))return Radial::Vertex(g,vertex,output);
    if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g))return RestrictedVertex(g,vertex,output);

    const bool expansion=NCG76Mode::IsHoleExpansion(RawMode(g));
    const bool expansionApproach=HasExpansionApproach(g);
    const bool fixedRadius=NCG76Mode::IsFixedRadius(RawMode(g));
    const bool angleTaper=g.orbit.taperMode==1U;
    const bool taperLead=angleTaper&&g.orbit.source.TaperLeadFraction()>0.0;
    const unsigned count=FullNominalCount(g);
    if(vertex>count)return false;
    if(vertex==0U){output=g.startMCS;return true;}
    if(vertex==count||(expansionApproach&&vertex==1U)){output=g.endMCS;return true;}
    if(angleTaper){
        const unsigned k=vertex-(taperLead?1U:0U);
        const double t=static_cast<double>(k)/24.0;
        const double centerFraction=g.orbit.source.TaperLeadFraction()+
            (1.0-g.orbit.source.TaperLeadFraction())*t;
        double x=0.0,y=0.0;
        if(!NCG76Mode::UnitBoundary(RawMode(g),k,x,y,g.orbit.source.polygonSides))return false;
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a){
            const double center=k==24U?g.orbit.centerEndMCS[a]:
                g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*centerFraction;
            output[a]=center+(g.radiusMm*t)*(g.orbit.unitU[a]*x+g.orbit.unitV[a]*y);
        }
        return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
    }
    if(fixedRadius){
        // Vertex 1 is the initial radial entry. The following 24 chords
        // advance the center with constant R, then vertex 26 returns to center.
        const unsigned k=vertex-1U;double x=0.0,y=0.0;
        if(!NCG76Mode::UnitBoundary(RawMode(g),k,x,y,g.orbit.source.polygonSides))return false;
        const double t=static_cast<double>(k)/24.0;
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a){
            const double center=k==0U?g.orbit.centerStartMCS[a]:k==24U?g.orbit.centerEndMCS[a]:
                g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
            output[a]=center+g.radiusMm*(g.orbit.unitU[a]*x+g.orbit.unitV[a]*y);
        }
        return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
    }
    if(expansion){
        const unsigned k=vertex-(expansionApproach?1U:0U);double x=0.0,y=0.0;
        if(!NCG76Mode::UnitBoundary(RawMode(g),k,x,y,g.orbit.source.polygonSides))return false;
        const double t=static_cast<double>(k)/24.0;
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a)
            output[a]=g.orbit.centerEndMCS[a]+(g.radiusMm*t)*(g.orbit.unitU[a]*x+g.orbit.unitV[a]*y);
        return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
    }
    double x=0.0,y=0.0;
    if(!NCG76Mode::UnitBoundary(RawMode(g),vertex,x,y,g.orbit.source.polygonSides))return false;
    const double t=static_cast<double>(vertex)/24.0;
    output=g.startMCS;
    for(unsigned a=0U;a<3U;++a){
        const double center=vertex==24U?g.orbit.centerEndMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
        output[a]=center+(g.radiusMm*t)*(g.orbit.unitU[a]*x+g.orbit.unitV[a]*y);
    }
    return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
}
inline bool PathVertex(const Geometry& g,unsigned vertex,Point8& output) noexcept
{return NativeVertex(g,FixedSideWitness(FixedSideCount(g),vertex),output);}
inline double Distance(const Point8& a,const Point8& b) noexcept
{return std::hypot(std::hypot(b[0]-a[0],b[1]-a[1]),b[2]-a[2]);}
inline bool NativeFinishVertex(const Geometry& g,unsigned vertex,Point8& output) noexcept
{
    if(IsRadial(g))return Radial::FinishVertex(g,vertex,output);
    const unsigned mode=RawMode(g);
    const unsigned count=NCG76Mode::IsPolygon(mode)?g.orbit.source.polygonSides:4U;
    const bool straight=NCG76Mode::IsRecognized(mode)&&NCG76Mode::CanonicalContourMode(mode)!=11U;
    if(!straight||(NCG76Mode::IsPolygon(mode)&&!NCG76Mode::ValidPolygonSides(count))||vertex>count)return false;
    // Do not independently spell the seam; it is the exact released final
    // grow endpoint, including coordinate cancellation and signed zero bits.
    if(vertex==0U||vertex==count)return NativeVertex(g,FullNominalCount(g)-1U,output);
    double x=0.0,y=0.0;
    if(NCG76Mode::IsPolygon(mode)){if(!NCG76Mode::PolygonVertex(count,vertex,x,y))return false;}
    else if(!NCG76Mode::UnitBoundary(mode,vertex*6U,x,y))return false;
    output=g.startMCS;
    for(unsigned a=0U;a<3U;++a)
        output[a]=g.orbit.centerEndMCS[a]+g.radiusMm*(g.orbit.unitU[a]*x+g.orbit.unitV[a]*y);
    return NCG76SphereRuntimeGeometry::Detail::Finite(output)&&SameFixed(output,g.startMCS);
}
inline bool Within(const Geometry& g,const Point8& p) noexcept
{
    if(!NCG76SphereRuntimeGeometry::Detail::Finite(p)||!SameFixed(p,g.startMCS))return false;
    for(unsigned a=0U;a<3U;++a)if(p[a]<g.boundsMinMCS[a]||p[a]>g.boundsMaxMCS[a])return false;
    return true;
}
}

#include "NCG76GrowingPolygonGeometry.inl"
inline unsigned ModeP(const Geometry& g) noexcept
{return Detail::Ready(g)?Detail::RawMode(g):0U;}
inline unsigned NominalCoarseStride(const Geometry& g) noexcept
{if(HasGrowingPolygon(g))return GrowingPolygon::Stride(g);
return IsRadial(g)?(Radial::Count(g)+6U)/7U:NCG76SphereRuntimeGeometry::QuadrantRestricted(g)?(Detail::RestrictedNominalCount(g)+6U)/7U:CoarseStride;}
inline unsigned NominalLegCountFor(const Geometry& g) noexcept
{if(HasGrowingPolygon(g))return Detail::Ready(g)?GrowingPolygon::Count(g):0U;
if(IsRadial(g))return Detail::Ready(g)?Radial::Count(g):0U;
if(Detail::CircularQuadrants::Enabled(g))return Detail::Ready(g)?Detail::CircularQuadrants::Count(g):0U;
if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g))return Detail::Ready(g)?Detail::RestrictedNominalCount(g):0U;
if(!Detail::Ready(g))return 0U;
const unsigned sides=Detail::FixedSideCount(g);
return sides?sides+2U:Detail::AnalyticSpiral(g)?Detail::SpiralIndex(g)+2U:Detail::FullNominalCount(g);}
inline bool IsExpansionContour(const Geometry& g) noexcept
{const unsigned mode=ModeP(g);return mode==21U||mode==22U||mode==23U||mode==24U||mode==25U||mode==26U||mode==27U;}
inline bool IsZeroDepthExpansion(const Geometry& g) noexcept
{return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&g.orbit.source.zeroDepth&&NCG76Mode::IsHoleExpansion(g.orbit.contourMode);}
inline bool IsFixedRadiusContour(const Geometry& g) noexcept
{return NCG76Mode::IsFixedRadius(ModeP(g));}
inline bool IsAngleTaperContour(const Geometry& g) noexcept
{return NCG76Mode::IsTaper(ModeP(g))&&g.orbit.taperMode==1U;}
inline bool HasTaperLead(const Geometry& g) noexcept
{return IsAngleTaperContour(g)&&g.orbit.source.TaperLeadFraction()>0.0;}
inline bool IsCenterApproachLeg(const Geometry& g,unsigned index) noexcept
{
    if(IsZeroDepthExpansion(g))return false;
    if(IsRadial(g)){
        const unsigned n=RadialDirectionCount(g);
        if(index>=Radial::Count(g)||!n)return false;
        if(Radial::Taper(g))return (Radial::Lead(g)>0.0&&index==0U)||index==Radial::Count(g)-1U;
        return index%(2U*n+1U)==0U;
    }
    return index==0U&&(IsExpansionContour(g)||HasTaperLead(g));
}
inline double TaperLeadFraction(const Geometry& g) noexcept
{return IsAngleTaperContour(g)?g.orbit.source.TaperLeadFraction():0.0;}
inline double TaperAngleDeg(const Geometry& g) noexcept
{return IsAngleTaperContour(g)?g.orbit.source.TaperAngleDeg():0.0;}
inline double TaperAxialDepth(const Geometry& g) noexcept
{
    if(!NCG76Mode::IsTaper(ModeP(g)))return 0.0;
    const auto& s=g.orbit.source;
    const double depth=s.targetAxis?
        std::hypot(std::hypot(s.end[0]-s.start[0],s.end[1]-s.start[1]),s.end[2]-s.start[2]):
        std::fabs(s.end[2]-s.start[2]);
    return depth*g.frame.nativeScale;
}
inline double TaperGrowDepth(const Geometry& g) noexcept
{return TaperAxialDepth(g)*(1.0-TaperLeadFraction(g));}
inline double TaperLeadDepth(const Geometry& g) noexcept
{return TaperAxialDepth(g)*TaperLeadFraction(g);}
inline bool IsCircleContour(const Geometry& g) noexcept
{const unsigned mode=ModeP(g);return mode!=0U&&NCG76Mode::CanonicalContourMode(mode)==11U;}
inline bool IsFourSideContour(const Geometry& g) noexcept
{const unsigned mode=ModeP(g);return mode!=0U&&(NCG76Mode::CanonicalContourMode(mode)==12U||NCG76Mode::CanonicalContourMode(mode)==13U);}
inline bool IsStraightSideContour(const Geometry& g) noexcept
{return IsBallRadial(g)||(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)&&ModeP(g)!=0U)||IsFourSideContour(g)||NCG76Mode::IsPolygon(ModeP(g));}
inline bool EndpointAt(const Geometry& g,unsigned vertex,Point8& output) noexcept
{
    if(NCG76SphereRuntimeGeometry::Detail::Overlap(&g,sizeof(g),&output,sizeof(output)))return false;
    output=Point8{};
    if(!Detail::Ready(g)||vertex>NominalLegCountFor(g))return false;
    if(HasGrowingPolygon(g)){
        Point8 center{};
        return GrowingPolygon::Vertex(g,vertex,output,center)&&Detail::Within(g,output);
    }
    if(Detail::CircularQuadrants::Enabled(g)){
        Point8 center{};
        return Detail::CircularQuadrants::Vertex(g,vertex,output,center)&&Detail::Within(g,output);
    }
    const unsigned witness=Detail::AnalyticSpiral(g)?Detail::SpiralWitnessVertex(g,vertex):vertex;
    return Detail::PathVertex(g,witness,output)&&Detail::Within(g,output);
}
inline bool IsSpiralLeg(const Geometry& g,unsigned layer) noexcept
{
    return Detail::CircularQuadrants::Enabled(g)?Detail::CircularQuadrants::CurveLayer(g,layer):
        Detail::AnalyticSpiral(g)&&layer==Detail::SpiralIndex(g);
}
inline double SpiralLength(const Geometry& g) noexcept {return g.orbit.coarsePrefix[4];}
inline double SpiralCurvatureBound(const Geometry& g) noexcept
{
    if(g.orbit.contourMode==1U){
        const double omega=NCG76SphereRuntimeGeometry::TwoPi/SpiralLength(g);
        return (1.0+16.0*NCG76SphereRuntimeGeometry::OrthonormalTolerance)*g.radiusMm*omega*omega;
    }
    // |K| <= |p''(t)|/|p'(t)|^2. With u=2*pi*t and k=R/A the
    // dimensionless maximum of sqrt(4+u^2)/(1+k^2*u^2) occurs at zero
    // or at sqrt(1/k^2-8), clamped to one revolution.
    const double a=g.orbit.coarsePrefix[5],k=g.radiusMm/a;
    const double w=NCG76SphereRuntimeGeometry::TwoPi;
    const double u2=(std::min)(w*w,(std::max)(0.0,1.0/(k*k)-8.0));
    return (1.0+16.0*NCG76SphereRuntimeGeometry::OrthonormalTolerance)*
        (w*k/a)*std::sqrt(4.0+u2)/(1.0+k*k*u2);
}
inline bool SpiralAt(const Geometry& g,double fraction,Point8& point,Point8& center,
    Point3& tangent,Point3& curvature) noexcept
{
    namespace Runtime=NCG76SphereRuntimeGeometry;
    if(!Detail::AnalyticSpiral(g)||!g.valid||!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    const auto& cache=g.orbit.coarsePrefix;
    const double length=cache[4],a=cache[5],ratio=cache[6];
    if(!Runtime::Detail::Positive(length)||!Runtime::Detail::Positive(a)||!Runtime::Detail::Positive(ratio))return false;
    const bool fixed=g.orbit.contourMode==1U;
    double t=fraction;
    if(!fixed&&t>0.0&&t<1.0){
        // The monotone convex integral has derivative >= A and ratio <= 2*pi.
        // Newton from the arc fraction reaches binary64 accuracy in <= 7 updates.
        const double target=length*fraction;
        for(unsigned i=0U;i<8U;++i){
            const double residual=Detail::SpiralDistance(t,a,ratio)-target;
            if(std::fabs(residual)<=8.0*std::numeric_limits<double>::epsilon()*target)break;
            const double x=t*ratio;
            t=(std::max)(0.0,(std::min)(1.0,t-residual/(a*std::sqrt(1.0+x*x))));
        }
    }
    const double w=Runtime::TwoPi;
    const double cosine=t==0.0||t==1.0?1.0:std::cos(w*t);
    const double sine=t==0.0||t==1.0?0.0:std::sin(w*t);
    const double lead=Detail::SpiralLeadFraction(g);
    const double z=lead+(1.0-lead)*t;
    center=g.startMCS;point=g.startMCS;
    Point3 first{},second{};
    for(unsigned axis=0U;axis<3U;++axis){
        const double delta=g.orbit.centerEndMCS[axis]-g.orbit.centerStartMCS[axis];
        const double radial=g.u[axis]*cosine+g.v[axis]*sine;
        const double angular=g.v[axis]*cosine-g.u[axis]*sine;
        center[axis]=(lead==1.0||t==1.0)?g.orbit.centerEndMCS[axis]:g.orbit.centerStartMCS[axis]+delta*z;
        const double radius=fixed?g.radiusMm:g.radiusMm*t;
        point[axis]=center[axis]+radius*radial;
        first[axis]=delta*(1.0-lead)+(fixed?g.radiusMm*w*angular:g.radiusMm*(radial+t*w*angular));
        second[axis]=fixed?-g.radiusMm*w*w*radial:g.radiusMm*w*(2.0*angular-t*w*radial);
    }
    // Preserve immutable endpoint bits at lead/rim joins, including signed zero.
    if(fraction==0.0||fraction==1.0){
        const unsigned vertex=Detail::SpiralIndex(g)+(fraction==1.0?1U:0U);
        if(!EndpointAt(g,vertex,point))return false;
    }
    const double speed=Runtime::Detail::Norm(first);
    if(!Runtime::Detail::Positive(speed))return false;
    for(unsigned axis=0U;axis<3U;++axis)tangent[axis]=first[axis]/speed;
    const double tangential=Runtime::Detail::Dot(tangent,second);
    for(unsigned axis=0U;axis<3U;++axis)curvature[axis]=(second[axis]-tangent[axis]*tangential)/(speed*speed);
    return Detail::Within(g,point)&&Detail::Within(g,center)&&
        Runtime::Detail::Finite(curvature)&&Runtime::Detail::Finite(tangent);
}
inline bool HasPiecewiseCircle(const Geometry& g) noexcept {return Detail::CircularQuadrants::Enabled(g);}
inline double SpiralLength(const Geometry& g,unsigned layer) noexcept
{
    if(!IsSpiralLeg(g,layer))return 0.0;
    return HasPiecewiseCircle(g)?g.orbit.coarsePrefix[layer+1U]-g.orbit.coarsePrefix[layer]:SpiralLength(g);
}
inline double SpiralCurvatureBound(const Geometry& g,unsigned layer) noexcept
{
    if(!IsSpiralLeg(g,layer))return 0.0;
    return HasPiecewiseCircle(g)?Detail::CircularQuadrants::CurvatureLimit(g):SpiralCurvatureBound(g);
}
inline bool SpiralAt(const Geometry& g,unsigned layer,double fraction,Point8& point,
    Point8& center,Point3& tangent,Point3& curvature) noexcept
{
    if(!IsSpiralLeg(g,layer))return false;
    if(HasPiecewiseCircle(g))return Detail::CircularQuadrants::At(g,layer,fraction,point,center,tangent,curvature)&&
        Detail::Within(g,point)&&Detail::Within(g,center);
    return SpiralAt(g,fraction,point,center,tangent,curvature);
}
inline bool IsGrowthCurveLeg(const Geometry& g,unsigned layer) noexcept
{if(IsBallMeridian(g))return layer>=1U&&layer<=2U*g.orbit.source.polygonSides;
return HasGrowingPolygon(g)?GrowingPolygon::CurveLeg(g,layer):IsSpiralLeg(g,layer);}
inline double GrowthCurveLength(const Geometry& g,unsigned layer) noexcept
{
    if(IsBallMeridian(g))return IsGrowthCurveLeg(g,layer)?g.arcSweepRad:0.0;
    if(!HasGrowingPolygon(g))return SpiralLength(g,layer);
    PolygonGrowthCurve curve{};
    return BuildPolygonGrowthCurve(g,layer,curve)?curve.length:0.0;
}
inline double GrowthCurveCurvatureBound(const Geometry& g,unsigned layer) noexcept
{
    if(IsBallMeridian(g))return IsGrowthCurveLeg(g,layer)?(1.0+16.0*NCG76SphereRuntimeGeometry::OrthonormalTolerance)/g.radiusMm:0.0;
    if(!HasGrowingPolygon(g))return SpiralCurvatureBound(g,layer);
    PolygonGrowthCurve curve{};
    return BuildPolygonGrowthCurve(g,layer,curve)?curve.curvatureBound:0.0;
}
inline bool GrowthCurveAt(const Geometry& g,unsigned layer,double fraction,Point8& point,
    Point8& center,Point3& tangent,Point3& curvature) noexcept
{
    if(IsBallMeridian(g))return BallStrokeAt(g,false,layer,fraction,point,center,tangent,curvature)&&Detail::Within(g,point);
    if(!HasGrowingPolygon(g))return SpiralAt(g,layer,fraction,point,center,tangent,curvature);
    PolygonGrowthCurve curve{};
    return BuildPolygonGrowthCurve(g,layer,curve)&&
        EvaluatePolygonGrowthCurve(curve,fraction,point,center,tangent,curvature)&&
        Detail::Within(g,point)&&Detail::Within(g,center);
}
// The negative of the signed cutting axis is the physical B3/B4 lift.
// Vertical P11 uses the exact mapped program axis to avoid lateral roundoff.
inline bool CenterFlushAxis(const Geometry& g,Point3& machiningAxisNative) noexcept
{
    namespace Runtime=NCG76SphereRuntimeGeometry;
    if(Runtime::Detail::Overlap(&g,sizeof(g),&machiningAxisNative,sizeof(machiningAxisNative)))return false;
    machiningAxisNative=Point3{};
    if(!Detail::Ready(g)||(!g.frame.physicalZManual&&!IsRadial(g))||
       g.frame.translation.rotationPlane!=17)return false;
    Point3 axis=g.axis;
    if(!g.orbit.source.targetAxis){
        // The frozen frame was already validated with this geometry. Use the
        // same vector transform as MapVector without copying that frame in RT.
        const auto& source=g.orbit.source;
        const double direction=source.end[2]>source.start[2]?1.0:-1.0;
        if(!Runtime::Detail::Positive(g.frame.nativeScale)||
           !NCG76SphereCoordinates::Detail::RawVector(g.frame,Point3{{0.0,0.0,direction}},axis))return false;
        for(double& component:axis)component/=g.frame.nativeScale;
    }
    if(!Runtime::Detail::Finite(axis)||!Runtime::Detail::Finite(g.u)||!Runtime::Detail::Finite(g.v)||
       std::fabs(Runtime::Detail::Norm(axis)-1.0)>Runtime::OrthonormalTolerance)return false;
    // Compare the worst possible axial error at full radius with the native
    // coordinate precision; a roundoff-sized center subtraction is admissible.
    const double axialError=g.radiusMm*std::hypot(Runtime::Detail::Dot(axis,g.u),Runtime::Detail::Dot(axis,g.v));
    if(!std::isfinite(axialError)||!Runtime::Detail::Positive(g.arithmeticErrorBoundMm)||
       axialError>g.arithmeticErrorBoundMm+g.radiusMm*Runtime::OrthonormalTolerance)return false;
    machiningAxisNative=axis;return true;
}
inline bool NominalCenterAt(const Geometry& g,unsigned index,double fraction,Point8& output) noexcept
{
    if(NCG76SphereRuntimeGeometry::Detail::Overlap(&g,sizeof(g),&output,sizeof(output)))return false;
    output=Point8{};
    if(!Detail::Ready(g)||index>=NominalLegCountFor(g)||!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    if(HasGrowingPolygon(g)){
        if(GrowingPolygon::CurveLeg(g,index)){
            Point8 point{};Point3 tangent{},curvature{};
            return GrowthCurveAt(g,index,fraction,point,output,tangent,curvature);
        }
        Point8 point{},a{},b{};
        if(!GrowingPolygon::Vertex(g,index,point,a)||!GrowingPolygon::Vertex(g,index+1U,point,b))return false;
        output=fraction==1.0?b:a;
        if(fraction>0.0&&fraction<1.0)for(unsigned axis=0;axis<3U;++axis)output[axis]=a[axis]+(b[axis]-a[axis])*fraction;
        return Detail::Within(g,output);
    }
    if(HasPiecewiseCircle(g)){
        if(IsSpiralLeg(g,index)){
            Point8 point{};Point3 tangent{},curvature{};
            return SpiralAt(g,index,fraction,point,output,tangent,curvature);
        }
        Point8 point{},a{},b{};
        if(!Detail::CircularQuadrants::Vertex(g,index,point,a)||!Detail::CircularQuadrants::Vertex(g,index+1U,point,b))return false;
        output=fraction==1.0?b:a;
        if(fraction>0.0&&fraction<1.0)for(unsigned axis=0;axis<3U;++axis)output[axis]=a[axis]+(b[axis]-a[axis])*fraction;
        return Detail::Within(g,output);
    }
    if(Detail::AnalyticSpiral(g)){
        if(IsSpiralLeg(g,index)){
            Point8 point{};Point3 tangent{},curvature{};
            return SpiralAt(g,fraction,point,output,tangent,curvature);
        }
        if(index>Detail::SpiralIndex(g)){output=g.endMCS;return true;}
        if(g.orbit.contourMode==1U){output=g.startMCS;return true;}
        Point8 apex{};
        if(!EndpointAt(g,1U,apex))return false;
        output=fraction==1.0?apex:g.startMCS;
        if(fraction>0.0&&fraction<1.0)for(unsigned axis=0U;axis<3U;++axis)
            output[axis]=g.startMCS[axis]+(apex[axis]-g.startMCS[axis])*fraction;
        return Detail::Within(g,output);
    }
    if(IsZeroDepthExpansion(g)){output=g.startMCS;return Detail::Within(g,output);}
    if(IsRadial(g)){
        if(RadialHub(g,false,index,output))return Detail::Within(g,output);
        Point8 a{},b{};
        if(!Radial::Vertex(g,index,a)||!Radial::Vertex(g,index+1U,b))return false;
        output=fraction==1.0?b:a;
        if(fraction>0.0&&fraction<1.0)
            for(unsigned axis=0;axis<3;++axis)output[axis]+=fraction*(b[axis]-a[axis]);
        return Detail::Within(g,output);
    }
    if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
        Point8 a{},b{},unused{};
        if(!Detail::RestrictedVertex(g,index,unused,&a)||!Detail::RestrictedVertex(g,index+1U,unused,&b))return false;
        output=fraction==0.0?a:fraction==1.0?b:a;
        if(fraction>0.0&&fraction<1.0)for(unsigned axis=0U;axis<3U;++axis)
            output[axis]=a[axis]+(b[axis]-a[axis])*fraction;
        return Detail::Within(g,output);
    }
    if(IsAngleTaperContour(g)){
        const bool lead=HasTaperLead(g);
        if(index==NominalLegCountFor(g)-1U){output=g.endMCS;return true;}
        const double growFraction=(static_cast<double>(index)-(lead?1.0:0.0)+fraction)/24.0;
        const double centerFraction=lead&&index==0U?g.orbit.source.TaperLeadFraction()*fraction:
            g.orbit.source.TaperLeadFraction()+(1.0-g.orbit.source.TaperLeadFraction())*growFraction;
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a)output[a]=centerFraction==1.0?g.orbit.centerEndMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*centerFraction;
        return Detail::Within(g,output);
    }
    if(IsFixedRadiusContour(g)){
        if(index==0U){output=g.startMCS;return true;}
        const unsigned sides=Detail::FixedSideCount(g);
        if(index==(sides?sides+1U:25U)){output=g.endMCS;return true;}
        const unsigned from=Detail::FixedSideWitness(sides,index)-1U;
        const unsigned to=Detail::FixedSideWitness(sides,index+1U)-1U;
        const double t=(static_cast<double>(from)+(to-from)*fraction)/24.0;
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a)output[a]=t==0.0?g.orbit.centerStartMCS[a]:t==1.0?g.orbit.centerEndMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
        return Detail::Within(g,output);
    }
    if(Detail::RawMode(g)==21U||Detail::RawMode(g)==22U||Detail::RawMode(g)==23U||Detail::RawMode(g)==24U||Detail::RawMode(g)==25U||Detail::RawMode(g)==26U||Detail::RawMode(g)==27U){
        if(index!=0U||fraction==1.0){output=g.endMCS;return true;}
        if(fraction==0.0){output=g.startMCS;return true;}
        output=g.startMCS;
        for(unsigned a=0U;a<3U;++a)output[a]=g.orbit.centerStartMCS[a]+
            (g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*fraction;
        return Detail::Within(g,output);
    }
    if(index==24U){output=g.endMCS;return true;}
    const double t=(static_cast<double>(index)+fraction)/24.0;
    output=g.startMCS;
    for(unsigned a=0U;a<3U;++a)output[a]=t==1.0?g.orbit.centerEndMCS[a]:
        g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*t;
    return Detail::Within(g,output);
}
inline bool NominalLegAt(const Geometry& g,unsigned index,Point8& begin,Point8& end,
    Point8& center,double& length,double& prefix) noexcept
{
    using NCG76SphereRuntimeGeometry::Detail::Overlap;
    const void* pointers[]={&begin,&end,&center,&length,&prefix};
    const std::size_t sizes[]={sizeof(begin),sizeof(end),sizeof(center),sizeof(length),sizeof(prefix)};
    for(unsigned a=0U;a<5U;++a){
        if(Overlap(&g,sizeof(g),pointers[a],sizes[a]))return false;
        for(unsigned b=0U;b<a;++b)if(Overlap(pointers[a],sizes[a],pointers[b],sizes[b]))return false;
    }
    begin=end=center=Point8{};length=prefix=0.0;
    if(!Detail::Ready(g)||index>=NominalLegCountFor(g))return false;
    if(HasGrowingPolygon(g)){
        if(!GrowingPolygon::Vertex(g,index,begin,center)||!GrowingPolygon::Vertex(g,index+1U,end,center))return false;
        prefix=GrowingPolygonStation(g,index);
        length=GrowingPolygon::SpanLength(g,index);
        return NCG76SphereRuntimeGeometry::Detail::Positive(length)&&Detail::Within(g,begin)&&Detail::Within(g,end)&&Detail::Within(g,center);
    }
    if(HasPiecewiseCircle(g)){
        if(!Detail::CircularQuadrants::Vertex(g,index,begin,center)||!Detail::CircularQuadrants::Vertex(g,index+1U,end,center))return false;
        prefix=g.orbit.coarsePrefix[index];
        length=g.orbit.coarsePrefix[index+1U]-prefix;
        return NCG76SphereRuntimeGeometry::Detail::Positive(length)&&Detail::Within(g,begin)&&Detail::Within(g,end);
    }
    if(IsRadial(g)){
        if(!Radial::Vertex(g,index,begin)||!Radial::Vertex(g,index+1U,end))return false;
        prefix=RadialNominalStation(g,index);
        length=IsBallRadial(g)?(index==0U?g.arcNormal[0]:g.arcSweepRad):RadialNominalStation(g,index+1U)-prefix;
        return length>0.0&&std::isfinite(length)&&Detail::Within(g,begin)&&Detail::Within(g,end)&&
            NominalCenterAt(g,index,1.0,center);
    }
    if(Detail::AnalyticSpiral(g)){
        if(!EndpointAt(g,index,begin)||!EndpointAt(g,index+1U,end))return false;
        const auto& cache=g.orbit.coarsePrefix;
        const unsigned growth=Detail::SpiralIndex(g);
        prefix=index<growth?0.0:index==growth?cache[1]:cache[2];
        length=index==growth?SpiralLength(g):Detail::Distance(begin,end);
        center=index<growth?(g.orbit.contourMode==1U?g.startMCS:end):g.endMCS;
        return NCG76SphereRuntimeGeometry::Detail::Positive(length)&&std::isfinite(prefix);
    }
    const unsigned stride=NominalCoarseStride(g),block=index/stride;
    prefix=g.orbit.coarsePrefix[block];
    if(!std::isfinite(prefix)||prefix<0.0)return false;
    Point8 previous{},next{};
    if(!Detail::PathVertex(g,block*stride,previous))return false;
    for(unsigned i=block*stride;i<=index;++i){
        if(!Detail::PathVertex(g,i+1U,next))return false;
        const double span=Detail::Distance(previous,next);
        if(!std::isfinite(span)||span<=0.0)return false;
        if(i==index){begin=previous;end=next;length=span;break;}
        prefix+=span;previous=next;
    }
    return NominalCenterAt(g,index,1.0,center)&&Detail::Within(g,begin)&&Detail::Within(g,end)&&
        std::isfinite(prefix)&&prefix>=0.0&&prefix<g.orbit.nominalLengthMm&&
        std::isfinite(prefix+length)&&prefix+length<=std::nextafter(g.orbit.nominalLengthMm,
            std::numeric_limits<double>::infinity());
}
inline double NominalLength(const Geometry& g) noexcept
{return Detail::Ready(g)?g.orbit.nominalLengthMm:0.0;}
inline bool FinishEnabled(const Geometry& g) noexcept
{return Detail::Ready(g)&&g.orbit.finishEnabled;}
inline unsigned FinishLegCount(const Geometry& g) noexcept
{if(IsRadial(g))return FinishEnabled(g)?2U*RadialDirectionCount(g):0U;
if(FinishEnabled(g)&&NCG76SphereRuntimeGeometry::QuadrantRestricted(g))return NCG76SphereRuntimeGeometry::QuadrantPieceCount(g);
return !FinishEnabled(g)?0U:NCG76Mode::IsPolygon(ModeP(g))?g.orbit.source.polygonSides:IsFourSideContour(g)?4U:0U;}
inline bool FinishVertexAt(const Geometry& g,unsigned vertex,Point8& output) noexcept
{
    if(NCG76SphereRuntimeGeometry::Detail::Overlap(&g,sizeof(g),&output,sizeof(output)))return false;
    output=Point8{};
    if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
        const unsigned count=FinishLegCount(g);if(!count||vertex>count)return false;
        NCG76SphereRuntimeGeometry::BoundaryPiece piece{};
        if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,0U,vertex==count?count-1U:vertex,piece))return false;
        output=vertex==count?piece.end:piece.start;return Detail::Within(g,output);
    }
    return FinishLegCount(g)!=0U&&Detail::NativeFinishVertex(g,vertex,output)&&Detail::Within(g,output);
}
inline bool FinishLegAt(const Geometry& g,unsigned side,Point8& begin,Point8& end,
    Point8& center,double& length,double& prefix) noexcept
{
    using NCG76SphereRuntimeGeometry::Detail::Overlap;
    const void* pointers[]={&begin,&end,&center,&length,&prefix};
    const std::size_t sizes[]={sizeof(begin),sizeof(end),sizeof(center),sizeof(length),sizeof(prefix)};
    for(unsigned a=0U;a<5U;++a){
        if(Overlap(&g,sizeof(g),pointers[a],sizes[a]))return false;
        for(unsigned b=0U;b<a;++b)if(Overlap(pointers[a],sizes[a],pointers[b],sizes[b]))return false;
    }
    begin=end=center=Point8{};length=prefix=0.0;
    const unsigned count=FinishLegCount(g);
    if(!count||side>=count)return false;
    if(IsRadial(g)){
        prefix=RadialFinishStation(g,side);length=IsBallRadial(g)?g.arcSweepRad:RadialFinishStation(g,side+1U)-prefix;
        return length>0.0&&Radial::FinishVertex(g,side,begin)&&Radial::FinishVertex(g,side+1U,end)&&
            RadialHub(g,true,side,center)&&Detail::Within(g,begin)&&Detail::Within(g,end);
    }
    if(NCG76SphereRuntimeGeometry::QuadrantRestricted(g)){
        NCG76SphereRuntimeGeometry::BoundaryPiece p{};
        if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(g,0U,side,p))return false;
        begin=p.start;end=p.end;center=p.center;length=p.length;prefix=p.prefix;
        return Detail::Within(g,begin)&&Detail::Within(g,end);
    }
    Point8 previous{},next{};
    if(!Detail::NativeFinishVertex(g,0U,previous)||!Detail::Within(g,previous))return false;
    for(unsigned i=0U;i<=side;++i){
        if(!Detail::NativeFinishVertex(g,i+1U,next)||!Detail::Within(g,next))return false;
        const double span=Detail::Distance(previous,next);
        if(!std::isfinite(span)||span<=0.0)return false;
        if(i==side){begin=previous;end=next;length=span;center=g.endMCS;return true;}
        if(!std::isfinite(prefix+span)||prefix+span<=prefix)return false;
        prefix+=span;previous=next;
    }
    return false;
}
inline double FinishEntryLength(const Geometry& g) noexcept
{
    if(IsBallRadial(g))return 0.0;
    Point8 vertex{};
    if(!FinishVertexAt(g,0U,vertex))return 0.0;
    const double length=Detail::Distance(g.endMCS,vertex);
    return std::isfinite(length)&&length>0.0?length:0.0;
}
inline double FinishReturnLength(const Geometry& g) noexcept
{
    if(IsBallRadial(g))return 0.0;
    if(!NCG76SphereRuntimeGeometry::QuadrantRestricted(g))return FinishEntryLength(g);
    Point8 last{};const unsigned count=FinishLegCount(g);
    if(!count||!FinishVertexAt(g,count,last))return 0.0;
    const double length=Detail::Distance(last,g.endMCS);
    return std::isfinite(length)&&length>0.0?length:0.0;
}
inline double FinishLength(const Geometry& g) noexcept
{
    if(IsRadial(g))return RadialFinishStation(g,FinishLegCount(g));
    // Coverage, retained stations and the final piece share one canonical
    // rounded total. Summing separately rounded piece endpoints can differ
    // by an ulp and put an exact 100% endpoint outside its admitted interval.
    if(FinishEnabled(g)&&NCG76SphereRuntimeGeometry::QuadrantRestricted(g))
        return NCG76SphereRuntimeGeometry::QuadrantPathLength(g,0U);
    Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
    const unsigned count=FinishLegCount(g);
    if(!count||!FinishLegAt(g,count-1U,begin,end,center,length,prefix))return 0.0;
    const double total=prefix+length;
    return std::isfinite(total)&&total>prefix?total:0.0;
}

// The physical parent checks its transformed work and flush envelopes against
// the machine's travel limits. A longer axial move does not change the transverse
// chord error. The original demo still has its own 2 mm center-travel limit.
inline bool UsesLegacyCenterTravelLimit(unsigned modeP,bool physicalZManual) noexcept
{
    return !physicalZManual||!NCG76Mode::IsRecognized(modeP);
}

// Fixed-radius polygons and radial strokes consist of straight segments.
// Radius limits for chord-approximated contours and the old AIR input are
// validated independently of the physical transformed travel envelope.
inline bool UsesLegacyRadiusLimit(unsigned modeP,bool physicalZManual) noexcept
{
    return !physicalZManual||(!NCG76Mode::IsVector(modeP)&&
        (!NCG76Mode::IsFixedRadius(modeP)||NCG76Mode::CanonicalContourMode(modeP)==11U));
}

#include "NCG76RadialDerivation.inl"

inline bool BuildTimedContourDiagnosed(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame& inputFrame,const Point3& programTarget,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output,unsigned polygonSides,
    unsigned taperMode,double taperAngleDeg,const char** failureReason,double radialLayerStepMm=0.05,
    bool zeroDepth=false) noexcept
{
    if(failureReason)*failureReason=nullptr;
    const auto reject=[failureReason](const char* reason) noexcept {
        if(failureReason)*failureReason=reason;
        return false;
    };
    const auto frame=inputFrame;const Point3 authored=programTarget;
    const Point3 target=zeroDepth?Point3{{frame.programStart[0],frame.programStart[1],frame.programStart[2]}}:authored;
    const bool expansion=NCG76Mode::IsHoleExpansion(modeP),fixedRadius=NCG76Mode::IsFixedRadius(modeP);
    const bool circle=NCG76Mode::CanonicalContourMode(modeP)==11U;
    const double maximumFeedMmMin=frame.physicalZManual?NCG76Sphere::MaximumNativeFeedMmMin:NCG76::MaximumFeedMmMin;
    output=Geometry{};
    if(!NCG76Mode::IsRecognized(modeP))return reject("CONTOUR_MODE");
    if(zeroDepth&&!expansion)return reject("ZERO_DEPTH_MODE");
    if(!NCG76TaperPolicy::ValidOptions(taperMode,taperAngleDeg)||
        (taperMode!=0U&&(!NCG76Mode::IsTaper(modeP)||(!frame.physicalZManual&&!NCG76Mode::IsVector(modeP)))))return reject("TAPER_OPTIONS");
    if(NCG76Mode::IsPolygon(modeP)?!NCG76Mode::ValidPolygonSides(polygonSides):polygonSides!=0U)
        return reject("POLYGON_SIDES");
    if(!NCG76SphereCoordinates::ValidFrame(frame))return reject("INVALID_FRAME");
    if(frame.translation.rotationPlane!=17)return reject("CONTOUR_PLANE");
    if(!NCG76::ValidShapeAngle(shapeAngleDeg))return reject("CONTOUR_ANGLE");
    const bool limitRadius=UsesLegacyRadiusLimit(modeP,frame.physicalZManual);
    if(!std::isfinite(radiusMm)||radiusMm<=0.0||(limitRadius&&radiusMm>NCG76::MaximumRadiusMm))return reject("PROGRAM_RADIUS");
    if(!NCG76SphereRuntimeGeometry::Detail::Finite(target))return reject("NONFINITE_TARGET");
    NCG76::PlanInput source{};
    for(unsigned a=0U;a<3U;++a){source.start[a]=frame.programStart[a];source.end[a]=authored[a];}
    source.radiusMm=radiusMm;source.feedMmMin=feedMmMin;source.shapeAngleDeg=shapeAngleDeg;
    source.targetAxis=UsesTargetAxis(modeP,frame.physicalZManual,source.start,source.end);
    source.zeroDepth=zeroDepth;
    source.polygonSides=polygonSides;
    Point3 sourceDelta{};double sourceEnvelope=0.0;
    auto positionalSource=source;
    positionalSource.end=target;
    const bool limitCenterTravel=UsesLegacyCenterTravelLimit(modeP,frame.physicalZManual);
    if(!NCG76::Detail::ValidInput(positionalSource,sourceDelta,sourceEnvelope,false,maximumFeedMmMin,
        limitCenterTravel,limitRadius,zeroDepth)){
        if(failureReason){
            if(!std::isfinite(feedMmMin)||feedMmMin<=0.0||feedMmMin>maximumFeedMmMin)return reject("PROGRAM_FEED");
            // ValidInput accumulates the XYZ distance with hypot in axis order.
            const double travel=std::hypot(std::hypot(sourceDelta[0],sourceDelta[1]),sourceDelta[2]);
            if(limitCenterTravel&&std::isfinite(travel)&&travel>NCG76::MaximumCenterTravelMm)return reject("PROGRAM_CENTER_TRAVEL_LIMIT");
        }
        return reject("PROGRAM_SOURCE_INPUT");
    }
    if(taperMode!=0U){
        double axialDepth=0.0,growDepth=0.0,leadFraction=0.0;
        if(!ResolveTaperDepth(modeP,source.start,source.end,radiusMm,taperMode,taperAngleDeg,
            axialDepth,growDepth,leadFraction,frame.physicalZManual))return reject("TAPER_DEPTH");
        source.TaperLeadFraction()=leadFraction;source.TaperAngleDeg()=taperAngleDeg;
    }
    NCG76::Detail::OrbitBasis basis{};
    if(!NCG76::Detail::BuildOrbitBasis(source,zeroDepth?authored:sourceDelta,basis))
        return reject(zeroDepth?"ZERO_DEPTH_DIRECTION":"ORBIT_BASIS");
    Geometry g{};g.kind=NCG76SphereRuntimeGeometry::Kind::OrbitContour;
    ::new(static_cast<void*>(&g.orbit)) Descriptor{};
    g.orbit.contourMode=modeP==11U?0U:static_cast<std::uint8_t>(modeP);
    g.frame=frame;g.startMCS=frame.startMCS;
    if(zeroDepth)g.endMCS=g.startMCS;
    else{
        if(NCG76SphereCoordinates::MapPoint(frame,target,g.endMCS)!=NCG76SphereCoordinates::Status::Ok)return reject("TARGET_MAPPING");
        // G17's allowed affine frame keeps program Z separable. Preserve a
        // deliberately stationary accepted Z exactly instead of rounding its
        // inverse/forward spelling through fixed offsets a second time.
        if(sourceDelta[2]==0.0)g.endMCS[2]=g.startMCS[2];
    }
    g.orbit.source=source;g.orbit.finishEnabled=finish;g.orbit.version=Version;
    g.orbit.taperMode=static_cast<std::uint8_t>(taperMode);
    const auto rotatedU=NCG76::Detail::OrbitOffset(Point3{{1.0,0.0,0.0}},shapeAngleDeg,basis);
    const auto rotatedV=NCG76::Detail::OrbitOffset(Point3{{0.0,1.0,0.0}},shapeAngleDeg,basis);
    if(NCG76SphereCoordinates::MapVector(frame,rotatedU,g.u)!=NCG76SphereCoordinates::Status::Ok||
       NCG76SphereCoordinates::MapVector(frame,rotatedV,g.v)!=NCG76SphereCoordinates::Status::Ok)return reject("BASIS_MAPPING");
    g.radiusMm=radiusMm*frame.nativeScale;g.feedMmMin=feedMmMin;
    if(!std::isfinite(g.radiusMm)||g.radiusMm<=0.0||(limitRadius&&g.radiusMm>NCG76::MaximumRadiusMm))return reject("NATIVE_RADIUS");
    Point3 centerDelta{};
    for(unsigned a=0U;a<3U;++a){
        g.u[a]/=frame.nativeScale;g.v[a]/=frame.nativeScale;
        g.orbit.unitU[a]=g.u[a];g.orbit.unitV[a]=g.v[a];
        g.orbit.centerStartMCS[a]=g.startMCS[a];g.orbit.centerEndMCS[a]=g.endMCS[a];
        centerDelta[a]=g.endMCS[a]-g.startMCS[a];
    }
    const double centerTravel=NCG76SphereRuntimeGeometry::Detail::Norm(centerDelta);
    const double uu=NCG76SphereRuntimeGeometry::Detail::Norm(g.u),vv=NCG76SphereRuntimeGeometry::Detail::Norm(g.v);
    if(!std::isfinite(centerTravel))return reject("NONFINITE_NATIVE_CENTER_TRAVEL");
    if(limitCenterTravel&&centerTravel>NCG76::MaximumCenterTravelMm)return reject("NATIVE_CENTER_TRAVEL_LIMIT");
    if(std::fabs(uu-1.0)>NCG76SphereRuntimeGeometry::OrthonormalTolerance||
        std::fabs(vv-1.0)>NCG76SphereRuntimeGeometry::OrthonormalTolerance||
        std::fabs(NCG76SphereRuntimeGeometry::Detail::Dot(g.u,g.v))>NCG76SphereRuntimeGeometry::OrthonormalTolerance)return reject("NATIVE_BASIS");
    if(zeroDepth){
        Point3 programAxis{};
        if(!NCG76::Detail::UnitDirection(authored,programAxis)||
           NCG76SphereCoordinates::MapVector(frame,programAxis,g.axis)!=NCG76SphereCoordinates::Status::Ok)
            return reject("ZERO_DEPTH_DIRECTION");
        for(double& component:g.axis)component/=frame.nativeScale;
        if(!NCG76SphereRuntimeGeometry::Detail::Basis(g))return reject("ZERO_DEPTH_BASIS");
    }else if(centerTravel>0.0)for(unsigned a=0U;a<3U;++a)g.axis[a]=centerDelta[a]/centerTravel;
    else g.axis=NCG76SphereRuntimeGeometry::Detail::Cross(g.u,g.v);
    double envelope=0.0;
    for(unsigned a=0U;a<3U;++a){
        const double amplitude=std::hypot(g.u[a],g.v[a]);
        envelope=(std::max)(envelope,(std::max)(std::fabs(g.startMCS[a]),std::fabs(g.endMCS[a]))+g.radiusMm*amplitude);
        g.maxCircleTangentAbs[a]=!circle||amplitude==0.0?0.0:std::nextafter(amplitude*(1.0+16.0*std::numeric_limits<double>::epsilon()),
            std::numeric_limits<double>::infinity());
        g.maxCircleCurvatureAbs[a]=!circle||amplitude==0.0?0.0:g.maxCircleTangentAbs[a]/g.radiusMm;
    }
    g.arithmeticErrorBoundMm=std::nextafter(envelope*(64.0*std::numeric_limits<double>::epsilon()),
        std::numeric_limits<double>::infinity());
    if(!std::isfinite(g.arithmeticErrorBoundMm)||g.arithmeticErrorBoundMm<=0.0||
        g.arithmeticErrorBoundMm>NCG76SphereRuntimeGeometry::MaximumArithmeticErrorMm)return reject("COORDINATE_PRECISION");
    g.orbit.arithmeticErrorMm=g.arithmeticErrorBoundMm;
    g.coordinateErrorBoundMm=std::nextafter(NCG76SphereCoordinates::MaximumMappingErrorMm+g.arithmeticErrorBoundMm,
        std::numeric_limits<double>::infinity());
    g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
    for(unsigned a=0U;a<3U;++a){
        const double excursion=g.radiusMm*std::hypot(g.u[a],g.v[a]);
        g.boundsMinMCS[a]=std::nextafter((std::min)(g.startMCS[a],g.endMCS[a])-excursion-g.coordinateErrorBoundMm,
            -std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[a]=std::nextafter((std::max)(g.startMCS[a],g.endMCS[a])+excursion+g.coordinateErrorBoundMm,
            std::numeric_limits<double>::infinity());
        if(!std::isfinite(g.boundsMinMCS[a])||!std::isfinite(g.boundsMaxMCS[a])||
            !std::isfinite(g.maxCircleCurvatureAbs[a]))return reject("NONFINITE_CONTOUR_BOUNDS");
    }
    if(NCG76Mode::IsVector(modeP)){
        g.layerStepMm=fixedRadius?radialLayerStepMm:0.0;
        if(!DeriveRadial(g,centerTravel,15U,failureReason))return false;
        output=g;return true;
    }
    // Compare every procedural chord endpoint with the existing contour program
    // sample and frozen point mapping. No 6168-byte NativePlan is materialized
    // on the nested RT admission stack. Per-tick evaluation uses native data.
    Point8 previous=g.startMCS,current{},mapped{};double total=0.0,minimum=g.radiusMm;
    const bool taperLead=taperMode==1U&&source.TaperLeadFraction()>0.0;
    const unsigned nominalCount=Detail::FullNominalCount(g);
    for(unsigned i=0U;i<nominalCount;++i){
        if(i%CoarseStride==0U)g.orbit.coarsePrefix[i/CoarseStride]=total;
        if(!Detail::NativeVertex(g,i+1U,current))return reject("CONTOUR_VERTEX");
        if(!Detail::Within(g,current))return reject("CONTOUR_VERTEX_BOUNDS");
        Point3 program=target;
        if(taperMode==1U&&i<nominalCount-1U){
            const unsigned k=i+1U-(taperLead?1U:0U);
            const double t=static_cast<double>(k)/24.0;
            const double centerFraction=source.TaperLeadFraction()+(1.0-source.TaperLeadFraction())*t;
            double x=0.0,y=0.0;
            if(!NCG76Mode::UnitBoundary(modeP,k,x,y,polygonSides))return reject("CONTOUR_BOUNDARY");
            const auto orbit=NCG76::Detail::OrbitOffset(Point3{{radiusMm*t*x,radiusMm*t*y,0.0}},shapeAngleDeg,basis);
            for(unsigned a=0U;a<3U;++a)
                program[a]=(k==24U?target[a]:source.start[a]+sourceDelta[a]*centerFraction)+orbit[a];
        }else if(fixedRadius&&i<25U){
            const unsigned k=i;const double t=static_cast<double>(k)/24.0;double x=0.0,y=0.0;
            if(!NCG76Mode::UnitBoundary(modeP,k,x,y,polygonSides))return reject("CONTOUR_BOUNDARY");
            const auto orbit=NCG76::Detail::OrbitOffset(Point3{{radiusMm*x,radiusMm*y,0.0}},shapeAngleDeg,basis);
            for(unsigned a=0U;a<3U;++a){
                const double center=k==0U?source.start[a]:k==24U?target[a]:source.start[a]+sourceDelta[a]*t;
                program[a]=center+orbit[a];
            }
        }else if(expansion&&(zeroDepth||i>0U)&&i+1U<nominalCount){
            const unsigned k=i+(zeroDepth?1U:0U);
            const double t=static_cast<double>(k)/24.0;double x=0.0,y=0.0;
            if(!NCG76Mode::UnitBoundary(modeP,k,x,y,polygonSides))return reject("CONTOUR_BOUNDARY");
            const auto orbit=NCG76::Detail::OrbitOffset(Point3{{radiusMm*t*x,radiusMm*t*y,0.0}},shapeAngleDeg,basis);
            for(unsigned a=0U;a<3U;++a)program[a]=target[a]+orbit[a];
        }else if(!expansion&&!fixedRadius&&i<24U){
            const unsigned k=i+1U;const double t=static_cast<double>(k)/24.0;double x=0.0,y=0.0;
            if(!NCG76Mode::UnitBoundary(modeP,k,x,y,polygonSides))return reject("CONTOUR_BOUNDARY");
            const auto orbit=NCG76::Detail::OrbitOffset(Point3{{radiusMm*t*x,radiusMm*t*y,0.0}},shapeAngleDeg,basis);
            for(unsigned a=0U;a<3U;++a)program[a]=(k==24U?target[a]:source.start[a]+sourceDelta[a]*t)+orbit[a];
        }
        if(NCG76SphereCoordinates::MapPoint(frame,program,mapped)!=NCG76SphereCoordinates::Status::Ok)return reject("VERTEX_MAPPING");
        if(!NCG76SphereCoordinates::Detail::WithinError(Point3{{current[0],current[1],current[2]}},
            Point3{{mapped[0],mapped[1],mapped[2]}}))return reject("VERTEX_MAPPING_ERROR");
        if(!Detail::SameFixed(current,g.startMCS))return reject("FIXED_AXIS_MISMATCH");
        const double length=Detail::Distance(previous,current);
        if(!std::isfinite(length)||length<=0.0)return reject("DEGENERATE_CONTOUR_LEG");
        if(!std::isfinite(total+length)||total+length<=total)return reject("CONTOUR_LENGTH_PRECISION");
        minimum=(std::min)(minimum,length);total+=length;previous=current;
    }
    if(g.coordinateErrorBoundMm>minimum/64.0)return reject("MINIMUM_FEATURE_PRECISION");
    // The P11 metric requires axial growth normal to the orbit plane. P21
    // grows at a fixed center and uses only the U/V basis verified above.
    if(modeP==21U||((modeP==1U||modeP==11U)&&NCG76SphereRuntimeGeometry::Detail::Basis(g))){
        g.arcDirection=Detail::ContinuousSpiralDirection;
        // Reuse the descriptor's seven coarse-search slots for the three
        // analytic spans and arc integral constants; no RT bank growth.
        Point8 apex{},rim{};
        const unsigned grow=Detail::SpiralIndex(g);
        if(!Detail::NativeVertex(g,grow,apex)||!Detail::NativeVertex(g,grow+NCG76::GrowSegments,rim))
            return reject("SPIRAL_BASIS");
        const double leadLength=Detail::Distance(g.startMCS,apex);
        const double axialGrowth=centerTravel*(1.0-Detail::SpiralLeadFraction(g));
        const double circumference=NCG76SphereRuntimeGeometry::TwoPi*g.radiusMm;
        const double a=modeP==1U?std::hypot(circumference,axialGrowth):std::hypot(g.radiusMm,axialGrowth);
        const double ratio=circumference/a;
        const double length=modeP==1U?a:Detail::SpiralDistance(1.0,a,ratio);
        const double rimStation=leadLength+length;
        total=rimStation+Detail::Distance(rim,g.endMCS);
        if(!std::isfinite(total)||!(rimStation>leadLength)||!(total>rimStation))return reject("SPIRAL_LENGTH");
        g.orbit.coarsePrefix={{0.0,leadLength,rimStation,total,length,a,ratio}};
    }
    const unsigned fixedSides=Detail::FixedSideCount(g);
    if(fixedSides){
        total=0.0;previous=g.startMCS;
        const unsigned count=fixedSides+2U;
        for(unsigned index=0U;index<count;++index){
            if(index%CoarseStride==0U)g.orbit.coarsePrefix[index/CoarseStride]=total;
            if(!Detail::PathVertex(g,index+1U,current))return reject("POLYGON_CORNER");
            const double length=Detail::Distance(previous,current);
            if(!(length>0.0)||!std::isfinite(total+length)||total+length<=total)
                return reject("POLYGON_SIDE_LENGTH");
            total+=length;previous=current;
        }
        for(unsigned slot=(count+CoarseStride-1U)/CoarseStride;slot<g.orbit.coarsePrefix.size();++slot)
            g.orbit.coarsePrefix[slot]=total;
    }
    if(HasGrowingPolygon(g)){
        if(!GrowingPolygon::Derive(g,minimum))return reject("GROWING_POLYGON_SIDE");
        total=g.orbit.nominalLengthMm;
    }
    g.travelMm=g.orbit.nominalLengthMm=total;g.orbit.valid=true;
    g.minimumCircleRadiusMm=circle?g.radiusMm:0.0;
    g.maximumCircleArcLengthMm=circle?NCG76SphereRuntimeGeometry::TwoPi*g.radiusMm:0.0;
    g.version=NCG76SphereRuntimeGeometry::Version;g.valid=true;
    if(circle&&(!std::isfinite(g.maximumCircleArcLengthMm)||g.maximumCircleArcLengthMm<=0.0))return reject("CIRCLE_ARC_LENGTH");
    if(!circle&&finish){
        const double entry=FinishEntryLength(g),perimeter=FinishLength(g);
        if(!(entry>0.0)||!(perimeter>0.0)||g.coordinateErrorBoundMm>entry/64.0)return reject("FINISH_ENTRY_OR_PERIMETER");
        for(unsigned side=0U;side<FinishLegCount(g);++side){
            Point8 begin{},end{},center{};double length=0.0,prefix=0.0;
            if(!FinishLegAt(g,side,begin,end,center,length,prefix)||g.coordinateErrorBoundMm>length/64.0)return reject("FINISH_LEG_PRECISION");
        }
    }
    output=g;return true;
}
inline bool BuildTimedContour(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output,unsigned polygonSides,
    unsigned taperMode,double taperAngleDeg,double radialLayerStepMm,bool zeroDepth) noexcept
{
    return BuildTimedContourDiagnosed(modeP,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,
        polygonSides,taperMode,taperAngleDeg,nullptr,radialLayerStepMm,zeroDepth);
}
inline bool BuildTimedTaperDiagnosed(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output,
    unsigned polygonSides,unsigned taperMode,double taperAngleDeg,const char** failureReason) noexcept
{
    if(!NCG76Mode::IsTaper(modeP)){
        output=Geometry{};
        if(failureReason)*failureReason="TAPER_MODE";
        return false;
    }
    return BuildTimedContourDiagnosed(modeP,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,
        polygonSides,taperMode,taperAngleDeg,failureReason);
}
inline bool BuildTimedTaper(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output,
    unsigned polygonSides,unsigned taperMode,double taperAngleDeg) noexcept
{
    return BuildTimedTaperDiagnosed(modeP,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,
        polygonSides,taperMode,taperAngleDeg,nullptr);
}
inline bool BuildTimedFixedRadius(unsigned modeP,const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output,unsigned polygonSides) noexcept
{
    if(!NCG76Mode::IsFixedRadius(modeP)){output=Geometry{};return false;}
    return BuildTimedContour(modeP,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,polygonSides);
}
inline bool BuildTimedP11(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(11U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP12(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(12U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP13(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(13U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP14(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(14U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP15(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(15U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP16(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry& output) noexcept
{return BuildTimedContour(16U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,polygonSides);}
inline bool BuildTimedP17(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry& output) noexcept
{return BuildTimedContour(17U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,polygonSides);}
inline bool BuildTimedP21(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(21U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}
inline bool BuildTimedP22(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(22U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}

inline bool BuildTimedP23(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(23U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}

inline bool BuildTimedP24(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(24U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}

inline bool BuildTimedP25(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,Geometry& output) noexcept
{return BuildTimedContour(25U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output);}

inline bool BuildTimedP26(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry& output) noexcept
{return BuildTimedContour(26U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,polygonSides);}

inline bool BuildTimedP27(const NCG76SphereCoordinates::FrozenFrame& frame,const Point3& target,
    double radiusMm,double shapeAngleDeg,double feedMmMin,bool finish,unsigned polygonSides,Geometry& output) noexcept
{return BuildTimedContour(27U,frame,target,radiusMm,shapeAngleDeg,feedMmMin,finish,output,polygonSides);}

}


namespace NCG76SphereRuntimeGeometry
{
inline bool BuildBallRadial(unsigned mode,const NCG76SphereCoordinates::FrozenFrame& frame,const Point8& hub,
    double radiusMm,double angleDeg,unsigned directions,double feedMmMin,bool finish,Geometry& result) noexcept
{
    Geometry g{};
    if((mode!=52U&&mode!=54U)||!Detail::Positive(angleDeg)||angleDeg>180.0||
       !Detail::Positive(radiusMm)||radiusMm>1000.0||directions<4U||directions>12U||
       !Detail::PrimitiveSource(frame,hub,feedMmMin,g)||frame.fixedEccentric||
       !Detail::BuildBallBasis(frame,hub,g)||!Detail::Basis(g))return false;
    g.kind=Kind::OrbitContour;
    ::new(static_cast<void*>(&g.orbit)) NCG76OrbitContour::Descriptor{};
    g.radiusMm=radiusMm;g.orbit.contourMode=static_cast<std::uint8_t>(mode);
    g.orbit.finishEnabled=finish;g.orbit.source.radiusMm=radiusMm;g.orbit.source.feedMmMin=feedMmMin;
    g.orbit.source.polygonSides=directions;g.orbit.source.shapeAngleDeg=angleDeg;g.orbit.source.targetAxis=true;
    for(unsigned i=0U;i<3U;++i){
        g.orbit.centerStartMCS[i]=g.startMCS[i];g.orbit.centerEndMCS[i]=hub[i];
        g.orbit.source.start[i]=g.startMCS[i];g.orbit.source.end[i]=hub[i];
    }
    g.orbit.unitU=g.u;g.orbit.unitV=g.v;
    g.arcNormal={{g.travelMm,1.0,static_cast<double>(directions)}};
    g.arcDirection=(1U<<directions)-1U;
    g.arcCenterMCS[0]=angleDeg*(Pi/180.0);
    g.arcSweepRad=mode==52U?radiusMm*g.arcCenterMCS[0]:radiusMm;
    double feature=0.0;
    if(!NCG76OrbitContour::BallRadial::Bounds(g,feature))return false;
    double envelope=0.0;
    for(unsigned i=0U;i<3U;++i)
        envelope=(std::max)({envelope,std::fabs(g.boundsMinMCS[i]),std::fabs(g.boundsMaxMCS[i])});
    if(!Detail::ArcMappingEnvelope(frame,(std::max)(radiusMm,g.travelMm),envelope)||
       !Detail::PrimitiveBudget(g,feature,envelope))return false;
    for(unsigned i=0U;i<3U;++i){
        g.boundsMinMCS[i]=std::nextafter(g.boundsMinMCS[i]-g.coordinateErrorBoundMm,-std::numeric_limits<double>::infinity());
        g.boundsMaxMCS[i]=std::nextafter(g.boundsMaxMCS[i]+g.coordinateErrorBoundMm,std::numeric_limits<double>::infinity());
    }
    const double total=g.travelMm+(2U*directions)*g.arcSweepRad;
    if(!Detail::Positive(total)||!(total>g.travelMm))return false;
    g.travelMm=g.orbit.nominalLengthMm=total;g.orbit.arithmeticErrorMm=g.arithmeticErrorBoundMm;
    g.version=Version;g.orbit.version=NCG76OrbitContour::Version;g.valid=g.orbit.valid=true;
    result=g;return true;
}
inline void Detail::SetProvenBottomJoin(Geometry& g,bool requested) noexcept
{
    if(g.kind!=Kind::OrbitContour)return;
    g.arcCenterMCS[1]=0.0;
    if(!requested||!NCG76OrbitContour::FinishEnabled(g))return;
    const unsigned count=NCG76OrbitContour::NominalLegCountFor(g);
    if(count<2U)return;
    Point8 rim{},centerEnd{},center{};
    double radialLength=0.0,station=0.0;
    if(!NCG76OrbitContour::NominalLegAt(g,count-1U,rim,centerEnd,center,radialLength,station)||
       centerEnd!=g.endMCS||rim==centerEnd||!Detail::Positive(station))return;
    Point8 entry{},exit{};
    if(NCG76OrbitContour::IsStraightSideContour(g)){
        const unsigned pieces=NCG76OrbitContour::FinishLegCount(g);
        if(!pieces||!NCG76OrbitContour::FinishVertexAt(g,0U,entry)||
           !NCG76OrbitContour::FinishVertexAt(g,pieces,exit))return;
    }else{
        Point3 tangent{},curvature{};
        if(!CircleAt(g,0U,0.0,entry,tangent,curvature)||
           !CircleAt(g,0U,TwoPi,exit,tangent,curvature))return;
    }
    if(rim==entry&&entry==exit)g.arcCenterMCS[1]=station;
}
inline bool ApplyQuadrants(const Geometry& input,unsigned mask,Geometry& output,const char** failureReason) noexcept
{
    if(failureReason)*failureReason=nullptr;
    // Admission-only derivation. Copy before clearing output so the producer
    // may use its fixed workspace in place. Full-mask geometry is unchanged.
    Geometry g=input;output=Geometry{};
    if(!NCG76QuadrantGeometry::ValidMask(mask)||g.quadrantMask!=15U||!Valid(g))return false;
    if(mask==15U){output=g;return true;}
    if(NCG76OrbitContour::IsBallRadial(g))return false;
    if(NCG76OrbitContour::IsRadial(g)){
        const bool joined=HasJoinedBottomContour(g);
        g.arcCenterMCS[1]=0.0;
        if(!NCG76OrbitContour::DeriveRadial(g,g.arcNormal[0],mask,failureReason))return false;
        if(joined)Detail::SetProvenBottomJoin(g,true);
        output=g;return true;
    }
    if(!g.frame.physicalZManual||(g.kind!=Kind::Sphere&&g.kind!=Kind::OrbitContour))return false;
    const bool wasJoined=HasJoinedBottomContour(g);
    g.quadrantMask=static_cast<std::uint8_t>(mask);
    NCG76::PlanInput source{};
    if(g.kind==Kind::OrbitContour)source=g.orbit.source;
    else{
        source.start=g.descriptor.input.start;source.end=g.descriptor.input.end;
        source.targetAxis=true;
    }
    Point3 delta{};
    if(NCG76OrbitContour::IsZeroDepthExpansion(g))delta=source.end;
    else for(unsigned a=0U;a<3U;++a)delta[a]=source.end[a]-source.start[a];
    NCG76::Detail::OrbitBasis basis{};
    if(!NCG76::Detail::BuildOrbitBasis(source,delta,basis)||
       NCG76SphereCoordinates::MapVector(g.frame,basis.u,g.u)!=NCG76SphereCoordinates::Status::Ok||
       NCG76SphereCoordinates::MapVector(g.frame,basis.v,g.v)!=NCG76SphereCoordinates::Status::Ok)return false;
    for(unsigned a=0U;a<3U;++a){
        g.u[a]/=g.frame.nativeScale;g.v[a]/=g.frame.nativeScale;
        const double amplitude=std::hypot(g.u[a],g.v[a]);
        const bool circle=g.kind==Kind::Sphere||NCG76OrbitContour::IsCircleContour(g);
        g.maxCircleTangentAbs[a]=!circle||amplitude==0.0?0.0:
            std::nextafter(amplitude*(1.0+16.0*std::numeric_limits<double>::epsilon()),std::numeric_limits<double>::infinity());
        g.maxCircleCurvatureAbs[a]=!circle||amplitude==0.0?0.0:g.maxCircleTangentAbs[a]/g.minimumCircleRadiusMm;
        if(g.kind==Kind::OrbitContour){g.orbit.unitU[a]=g.u[a];g.orbit.unitV[a]=g.v[a];}
    }
    NCG76QuadrantGeometry::Summary summary{};
    if(!Detail::QuadrantSummary(g,summary)||summary.count>NCG76QuadrantGeometry::MaximumPieces||
       summary.samples>NCG76QuadrantGeometry::MaximumSamples)return false;
    g.arcDirection=static_cast<int>(summary.count|(summary.samples<<8U));
    g.arcSweepRad=summary.length;g.arcCenterMCS[0]=summary.perimeter;
    double minimum=g.kind==Kind::Sphere?g.minimumCircleRadiusMm:g.radiusMm;
    if(g.kind==Kind::OrbitContour){
        if(NCG76OrbitContour::HasGrowingPolygon(g)){
            if(!NCG76OrbitContour::GrowingPolygon::Derive(g,minimum))return false;
        }else if(NCG76OrbitContour::Detail::CircularQuadrants::Supports(g)){
            if(!NCG76OrbitContour::Detail::CircularQuadrants::Derive(g,minimum))return false;
        }else{
            g.orbit.coarsePrefix.fill(0.0);
            const unsigned count=NCG76OrbitContour::Detail::RestrictedNominalCount(g);
            const unsigned stride=NCG76OrbitContour::NominalCoarseStride(g);
            if(!count||count>7U*stride)return false;
            Point8 previous=g.startMCS,current{};double total=0.0;
            for(unsigned i=0U;i<count;++i){
                if(i%stride==0U)g.orbit.coarsePrefix[i/stride]=total;
                if(!NCG76OrbitContour::Detail::RestrictedVertex(g,i+1U,current)||
                   !NCG76OrbitContour::Detail::Within(g,current))return false;
                const double length=NCG76OrbitContour::Detail::Distance(previous,current);
                if(!Detail::Positive(length)||!std::isfinite(total+length)||total+length<=total)return false;
                minimum=(std::min)(minimum,length);total+=length;previous=current;
            }
            g.orbit.nominalLengthMm=g.travelMm=total;
            // Unused coarse groups are terminal sentinels, preserving monotonic
            // prefixes for the bounded retained-path binary search.
            for(unsigned block=(count+stride-1U)/stride;block<g.orbit.coarsePrefix.size();++block)
                g.orbit.coarsePrefix[block]=total;
        }
        if(g.orbit.finishEnabled){
            const double entry=NCG76OrbitContour::FinishEntryLength(g),last=NCG76OrbitContour::FinishReturnLength(g);
            if(!Detail::Positive(entry)||!Detail::Positive(last))return false;
            minimum=(std::min)(minimum,(std::min)(entry,last));
        }
    }
    // Every selected boundary and transfer is qualified before the request is
    // published. Runtime evaluators borrow only this immutable metadata.
    for(unsigned i=0U;i<summary.count;++i){
        BoundaryPiece piece{};if(!QuadrantPieceAt(g,0U,i,piece))return false;
        minimum=(std::min)(minimum,piece.length);
        if(!Detail::Finite(piece.start)||!Detail::Finite(piece.end))return false;
        for(unsigned a=0U;a<3U;++a)if(piece.start[a]<g.boundsMinMCS[a]||piece.start[a]>g.boundsMaxMCS[a]||
            piece.end[a]<g.boundsMinMCS[a]||piece.end[a]>g.boundsMaxMCS[a])return false;
    }
    if(g.coordinateErrorBoundMm>minimum/64.0)return false;
    if(g.kind==Kind::Sphere||NCG76OrbitContour::IsCircleContour(g))
        g.maximumCircleArcLengthMm=g.radiusMm*summary.length;
    if(!Detail::Finite(g.u)||!Detail::Finite(g.v)||!Detail::Finite(g.maxCircleCurvatureAbs)||
       !Detail::Positive(summary.length))return false;
    if(wasJoined)Detail::SetProvenBottomJoin(g,true);
    output=g;return true;
}
}
