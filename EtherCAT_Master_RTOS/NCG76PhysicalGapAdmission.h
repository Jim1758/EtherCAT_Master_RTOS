#pragma once
#include "NC_Types.h"
#include "NCG76SphereRuntimeGeometry.h"
#include "NCG76ExpansionPolicy.h"
#include "NCG76BallScanPolicy.h"
#include "NCG76TaperPolicy.h"
#include "NCG76QuadrantPolicy.h"
#include <cmath>

// Common physical-source shape policy for NC preparation and the RT adapter.
// Full literal/provenance, geometry, frame, travel and owner checks remain at
// their existing admission boundaries. This bounded view grants no output.
namespace NCG76PhysicalGapAdmission
{
using Geometry=NCG76SphereRuntimeGeometry::Geometry;
inline bool ContourP(unsigned p) noexcept
{return (p>=1U&&p<=7U)||(p>=11U&&p<=17U)||(p>=21U&&p<=27U)||NCG76Mode::IsBallRadialLiteral(p);}
inline bool Authored(const NCBlock& block) noexcept
{
    if(!block.hasG||block.gCount!=1||block.gCodes[0]!=block.gCode||block.mCount||
       block.isEmpty||block.isGoto||block.isBlockSkip||block.gotoTarget!=-1||
       (block.gCode!=1&&block.gCode!=2&&block.gCode!=3&&block.gCode!=33&&block.gCode!=76))return false;
    for(int i=1;i<NC_MAX_G_CODES_PER_BLOCK;++i)if(block.gCodes[i]!=0)return false;
    for(int m:block.mCode)if(m!=-1)return false;
    for(char c='A';c<='Z';++c){
        if(!block.has(c))continue;
        if(!std::isfinite(block.val(c)))return false;
        const bool common=c=='N'||c=='B'||c=='F'||c=='D'||c=='H'||c=='L';
        const bool allowed=common||(block.gCode==33?(c=='X'||c=='Y'||c=='Z'||c=='K'||c=='Q'):
            block.gCode==1?(c=='X'||c=='Y'||c=='Z'||c=='C'||c=='U'||c=='V'):
            block.gCode==76?(c=='X'||c=='Y'||c=='Z'||c=='P'||c=='R'||c=='K'||c=='Q'||c=='J'||(NCG76Mode::IsBallScanLiteral(block.val('P'))&&c=='A')||
                (block.has('P')&&NCG76ExpansionPolicy::Applies(block.val('P'))&&c=='I')||
                (block.has('P')&&NCG76BallScanPolicy::SupportsTopDown(block.val('P'))&&c=='I')||
                (block.has('P')&&NCG76TaperPolicy::Applies(block.val('P'))&&(c=='I'||c=='A'))):
            (c=='X'||c=='Y'||c=='Z'||c=='I'||c=='J'||c=='K'||c=='R'));
        if(!allowed)return false;
    }
    if(block.has('F')&&block.val('F')<=0.0)return false;
    if(block.has('B')&&(block.val('B')<0.0||block.val('B')>4.0||std::floor(block.val('B'))!=block.val('B')))return false;
    if(block.gCode==1)return block.has('X')||block.has('Y')||block.has('Z')||block.has('C')||block.has('U')||block.has('V');
    if(block.gCode==33)return (block.has('X')||block.has('Y')||block.has('Z'))&&block.has('K')&&block.val('K')!=0.0&&
        (!block.has('Q')||block.val('Q')==1.0||block.val('Q')==2.0||block.val('Q')==3.0)&&
        (!block.has('B')||block.val('B')==2.0);
    if(block.gCode==2||block.gCode==3)return block.has('I')||block.has('J')||block.has('K')||block.has('R');
    if(!block.has('P')||block.val('P')<0.0||block.val('P')>54.0||std::floor(block.val('P'))!=block.val('P')||
       !block.has('R')||block.val('R')<=0.0)return false;
    if(NCG76Mode::IsBallScanLiteral(block.val('P')))return NCG76BallScanPolicy::ShapeWords(block);
    NCG76ExpansionPolicy::Options expansion{};
    if(!NCG76ExpansionPolicy::Resolve(block,expansion)||
       (!expansion.zeroDepth&&!(block.has('X')||block.has('Y')||block.has('Z'))))return false;
    const unsigned p=static_cast<unsigned>(block.val('P'));
    unsigned taperMode=0U;double taperAngle=0.0;
    const bool hasTaperMode=block.has('I')&&!NCG76ExpansionPolicy::Applies(block.val('P'));
    if(!NCG76TaperPolicy::Resolve(block.val('P'),true,hasTaperMode,block.val('I'),
        block.has('A'),block.val('A'),taperMode,taperAngle))return false;
    unsigned quadrantMask=NCG76QuadrantPolicy::FullMask;
    if(!NCG76QuadrantPolicy::Resolve(block.val('P'),true,block.has('J'),block.val('J'),quadrantMask))return false;
    return p==50U?(block.has('K')&&block.val('K')>0.0):
        ContourP(p)&&(!block.has('B')||NCG76Mode::ContourRetreatAllowed(block.val('B'),true));
}
inline bool AdmitsGeometry(const Geometry& g,unsigned retreat) noexcept
{
    using K=NCG76SphereRuntimeGeometry::Kind;
    if(!g.valid||g.version!=NCG76SphereRuntimeGeometry::Version||!g.frame.valid||
       !g.frame.physicalZManual||g.frame.translation.axisIdentity.eccentricEnabled||retreat>4U)return false;
    if(g.kind==K::Line){
        NCG76SphereCoordinates::Point8 ratio{};
        return std::isfinite(g.travelMm)&&g.travelMm>0.0&&NCG76SphereRuntimeGeometry::LineNativeRatio(g,ratio);
    }
    if(g.kind==K::Arc)return retreat==2U&&std::isfinite(g.travelMm)&&g.travelMm>0.0&&
        std::isfinite(g.radiusMm)&&g.radiusMm>0.0&&std::isfinite(g.arcSweepRad)&&g.arcSweepRad!=0.0;
    if(g.kind==K::SphericalSpiral)return NCG76SphereRuntimeGeometry::SphericalSpiralMode(g)!=0U&&
        NCG76Mode::BallRetreatAllowed(retreat)&&g.quadrantMask==NCG76QuadrantPolicy::FullMask&&
        g.travelMm>0.0&&NCG76P51::Length(g.sphericalSpiral)>0.0;
    if(g.kind==K::Sphere)return (retreat==0U||retreat==2U||retreat==3U||retreat==4U)&&
        std::isfinite(g.travelMm)&&g.travelMm>0.0&&std::isfinite(g.radiusMm)&&g.radiusMm>0.0&&
        g.circleLayerCount!=0U&&g.circleLayerCount<=NCG76Sphere::MaximumLayers;
    if(g.kind!=K::OrbitContour||!NCG76Mode::ContourRetreatAllowed(retreat,true)||!ContourP(NCG76OrbitContour::ModeP(g))||
       (NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)&&!NCG76SphereRuntimeGeometry::SupportsJoinedBottomContour(g,retreat)))return false;
    if(NCG76Mode::IsBallRadialLiteral(NCG76OrbitContour::ModeP(g))){
        const unsigned directions=NCG76OrbitContour::RadialDirectionCount(g);
        if(!NCG76Mode::BallRetreatAllowed(retreat)||g.quadrantMask!=NCG76QuadrantPolicy::FullMask||directions<4U||directions>12U)return false;
    }
    const double nominalLength=NCG76OrbitContour::NominalLength(g);
    return std::isfinite(nominalLength)&&nominalLength>0.0;
}
inline bool MatchesSource(int sourceG,unsigned sourceP,const Geometry& g,unsigned retreat) noexcept
{
    using K=NCG76SphereRuntimeGeometry::Kind;
    if(!AdmitsGeometry(g,retreat))return false;
    if(sourceG==1)return sourceP==0U&&g.kind==K::Line;
    if(sourceG==33){
        if(sourceP!=0U||g.kind!=K::Line||retreat!=2U)return false;
        unsigned rotating=0U;
        for(unsigned axis=3U;axis<6U;++axis)if(g.startMCS[axis]!=g.endMCS[axis]){
            if(!EDM384Axes::IsRotary(g.frame.translation.axisIdentity,axis))return false;
            ++rotating;
        }
        return rotating==1U;
    }
    if(sourceG==2||sourceG==3)return sourceP==0U&&g.kind==K::Arc&&retreat==2U;
    if(sourceG!=76)return false;
    return sourceP==50U?g.kind==K::Sphere:NCG76Mode::IsBallSpiralLiteral(sourceP)?
        NCG76SphereRuntimeGeometry::SphericalSpiralMode(g)==sourceP:
        ContourP(sourceP)&&g.kind==K::OrbitContour&&NCG76OrbitContour::ModeP(g)==sourceP;
}
}
