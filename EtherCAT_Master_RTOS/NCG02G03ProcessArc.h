#pragma once

#include "NCG76SphereRuntimeGeometry.h"
#include "NCPathCoreRadiusArc.h"
#include "NCTranslationArcPrecision.h"
#include "NC_Types.h"

namespace NCG02G03ProcessArc
{
inline bool IsAddressSupported(int plane, char word) noexcept
{
    NCArcPlaneAxes axes{};
    return TryGetNCArcPlaneAxes(plane,axes) &&
        (word=='X'||word=='Y'||word=='Z'||word==axes.uCenter||word==axes.vCenter||word=='R');
}

inline bool CoincidentPlaneEndpoint(const NCG76SphereCoordinates::FrozenFrame& frame,
    const NCArcPlaneAxes& axes,const NCG76SphereCoordinates::Point3& authored,
    const NCG76SphereCoordinates::Point8& native) noexcept
{
    if(frame.translation.distanceMode==91)return authored[axes.u]==0.0&&authored[axes.v]==0.0;
    float sourceRoundoff=0.0f;
    if(!TryGetNCTranslationArcRoundoffMM(frame.translation,sourceRoundoff))return false;
    double magnitude=0.0;
    for(unsigned axis:{axes.u,axes.v})
        magnitude=(std::max)({magnitude,std::fabs(frame.startMCS[axis]),std::fabs(native[axis]),
            std::fabs(authored[axis])*frame.nativeScale,std::fabs(frame.programStart[axis])*frame.nativeScale});
    const double tolerance=static_cast<double>(sourceRoundoff)+64.0*std::numeric_limits<double>::epsilon()*magnitude;
    return std::isfinite(tolerance)&&tolerance<=NCG76SphereRuntimeGeometry::MaximumArithmeticErrorMm&&
        std::hypot(native[axes.u]-frame.startMCS[axes.u],native[axes.v]-frame.startMCS[axes.v])<=tolerance;
}

inline bool Build(const NCBlock& block,const NCG76SphereCoordinates::FrozenFrame& frame,
    double feed,NCG76SphereRuntimeGeometry::Geometry& output) noexcept
{
    using namespace NCG76SphereCoordinates;
    using NCG76SphereRuntimeGeometry::Detail::Cross;
    using NCG76SphereRuntimeGeometry::Detail::Norm;
    NCArcPlaneAxes plane{};
    if((block.gCode!=2&&block.gCode!=3)||!TryGetNCArcPlaneAxes(frame.translation.rotationPlane,plane))return false;
    if(block.has('C')||block.has('U')||block.has('V')||
       (block.has('I')&&!IsAddressSupported(frame.translation.rotationPlane,'I'))||
       (block.has('J')&&!IsAddressSupported(frame.translation.rotationPlane,'J'))||
       (block.has('K')&&!IsAddressSupported(frame.translation.rotationPlane,'K')))return false;
    const bool hasPlaneEndpoint=block.has(plane.uAddress)||block.has(plane.vAddress);
    const bool hasRadius=block.has('R');
    const bool hasCenter=block.has(plane.uCenter)||block.has(plane.vCenter);
    if(hasRadius?(hasCenter||!hasPlaneEndpoint):!hasCenter)return false;

    const bool absolute=frame.translation.distanceMode==90;
    Point3 targetProgram{};
    for(unsigned axis=0U;axis<3U;++axis){
        const char word="XYZ"[axis];
        targetProgram[axis]=block.has(word)?block.val(word):absolute?frame.programStart[axis]:0.0;
    }
    Point8 target{};
    if(!hasPlaneEndpoint&&!block.has("XYZ"[plane.normal]))target=frame.startMCS;
    else if(MapPoint(frame,targetProgram,target)!=Status::Ok)return false;
    if(targetProgram[plane.normal]==(absolute?frame.programStart[plane.normal]:0.0))
        target[plane.normal]=frame.startMCS[plane.normal];
    const bool helical=target[plane.normal]!=frame.startMCS[plane.normal];
    const bool matchingPlaneEndpoint=!hasPlaneEndpoint||CoincidentPlaneEndpoint(frame,plane,targetProgram,target);
    // Preserve the established planar IJK convention (omit the planar end).
    // With normal-axis travel, explicitly repeating the start is also a turn.
    const bool fullCircle=!hasPlaneEndpoint||(helical&&matchingPlaneEndpoint);
    if(hasRadius&&matchingPlaneEndpoint)return false;
    if(fullCircle){
        target[plane.u]=frame.startMCS[plane.u];
        target[plane.v]=frame.startMCS[plane.v];
    }

    const int direction=block.gCode==2?-1:1;
    Point3 offset{};
    if(hasRadius){
        const double beginU=absolute?frame.programStart[plane.u]:0.0;
        const double beginV=absolute?frame.programStart[plane.v]:0.0;
        if(!TryResolveNCPathRadiusArcCenter(beginU,beginV,targetProgram[plane.u],targetProgram[plane.v],
            block.val('R'),direction,offset[plane.u],offset[plane.v]))return false;
    }else{
        offset[plane.u]=block.has(plane.uCenter)?block.val(plane.uCenter):0.0;
        offset[plane.v]=block.has(plane.vCenter)?block.val(plane.vCenter):0.0;
    }
    Point3 centerVector{},uProgram{},vProgram{},uNative{},vNative{};
    if(MapVector(frame,offset,centerVector)!=Status::Ok)return false;
    Point3 center{};
    for(unsigned axis=0U;axis<3U;++axis)center[axis]=frame.startMCS[axis]+centerVector[axis];
    uProgram[plane.u]=1.0;
    vProgram[plane.v]=1.0;
    if(MapVector(frame,uProgram,uNative)!=Status::Ok||MapVector(frame,vProgram,vNative)!=Status::Ok)return false;
    Point3 normal=Cross(uNative,vNative);
    const double norm=Norm(normal);
    if(!std::isfinite(norm)||norm<=0.0)return false;
    for(double& component:normal)component/=norm;
    return NCG76SphereRuntimeGeometry::BuildArc(frame,target,center,normal,direction,feed,fullCircle,output);
}
}
