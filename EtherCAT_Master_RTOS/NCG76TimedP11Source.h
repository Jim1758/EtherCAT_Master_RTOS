#pragma once

#include "NCG76SphereSource.h"
#include "NCG76OrbitPlan.h"
#include "NCMachiningTimePolicy.h"
#include "NCOrbitCompletionPolicy.h"

// EDM358: source/provenance for P01-P07 D/H/L and the released contours. No omitted
// timer word, numeric default, or shape-only result grants this common parent.
// R remains program radius and K remains the legacy contour angle in degrees.
// Physical P11..P17 use block-local I0 (legacy) or I1 (specified taper),
// defaulting to I1 A45. A is measured from the local orbit plane.
// P21..P27 use I1 for zero-depth expansion. In this mode authoredXYZ stores
// the resolved plane direction, including the default -Z when XYZ is omitted.
// J is a block-local quadrant digit set; omitted/J0 means the full contour.
// Native radius/travel/frame limits belong to the separate geometry builder.
namespace NCG76TimedP11Source
{
constexpr unsigned ModeP=11U;
inline bool SupportedMode(double mode) noexcept {return NCMachiningTimePolicy::TimedContourMode(mode);}

enum class Status : unsigned char
{
    Ok=0U,InvalidSource,NonLiteral,UnsupportedBlock,InvalidScalar,
    InvalidProcessOption,UnresolvedModalB
};
struct Words
{
    NCBlock authored{};
    NCG76Sphere::Point3 authoredXYZ{};
    unsigned targetMask=0U,polygonSides=0U,inspectionRounds=0U;
    double radiusProgramMm=0.0,contourAngleDeg=0.0,feedMmMin=0.0;
    unsigned requestedB=0U,quadrantMask=NCG76QuadrantPolicy::FullMask;
    // Canonical legacy options are 0/0; specified options carry the angle.
    unsigned taperMode=0U;
    double taperAngleDeg=0.0;
    bool zeroDepth=false;
    bool explicitB=false,inheritedB=false;
    NCG76SphereSource::ModalB inheritedBSource{};
    bool valid=false;
};
// All supported contour modes use the same inspection-capable parent. The
// source decoder checks the literal words and physical-only options separately.
inline bool IsOptIn(const NCBlock& block,bool /*physicalInput*/=false) noexcept
{
    return block.hasG&&block.gCode==76&&block.has('P')&&SupportedMode(block.val('P'));
}
inline Status Decode(const NCParsedBlock& parsed,const NCBlock& resolved,
    const NCG76SphereSource::ModalB& inherited,Words& output,bool physicalInput=false) noexcept
{
    // Freeze aliases before clearing caller storage, including its authored
    // block or modal proof. Failures leave an empty, invalid source receipt.
    const NCBlock frozen=resolved;
    const NCG76SphereSource::ModalB modal=inherited;
    output=Words{};
    if(!IsOptIn(frozen,physicalInput))return Status::UnsupportedBlock;
    std::uint32_t inspectionRounds=0U;
    if(!NCOrbitCompletionPolicy::Decode(parsed,frozen,inspectionRounds,physicalInput))return Status::InvalidSource;
    NCMachiningTime::Config timing{};
    if(!NCMachiningTimePolicy::Decode(parsed,frozen,timing,physicalInput))return Status::InvalidSource;
    NCBlock literal{};
    if(!NCPreparedBlockQueueShadow::TryBuildLiteralBlock(parsed,literal))return Status::NonLiteral;
    if(literal.hasG!=frozen.hasG||literal.gCode!=frozen.gCode||literal.gCount!=frozen.gCount||
       literal.mCount!=frozen.mCount||literal.isEmpty!=frozen.isEmpty||literal.isBlockSkip!=frozen.isBlockSkip||
       literal.isGoto!=frozen.isGoto||literal.gotoTarget!=frozen.gotoTarget)return Status::InvalidSource;
    for(char address='A';address<='Z';++address)if(literal.has(address)!=frozen.has(address)||
        literal.val(address)!=frozen.val(address)||std::signbit(literal.val(address))!=std::signbit(frozen.val(address)))
        return Status::InvalidSource;
    for(int i=0;i<NC_MAX_G_CODES_PER_BLOCK;++i)if(literal.gCodes[i]!=frozen.gCodes[i])return Status::InvalidSource;
    for(int i=0;i<NC_MAX_M_CODES_PER_BLOCK;++i)if(literal.mCode[i]!=frozen.mCode[i])return Status::InvalidSource;
    if(!NCMachiningTimePolicy::ExactIntegerLiteral(parsed.gExpressions[0],76U)||
       !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('P'),static_cast<unsigned>(frozen.val('P'))))return Status::NonLiteral;
    NCG76ExpansionPolicy::Options expansion{};
    if(!NCG76ExpansionPolicy::Resolve(frozen,expansion))return Status::InvalidProcessOption;
    if(!frozen.has('R')||(!expansion.zeroDepth&&!(frozen.has('X')||frozen.has('Y')||frozen.has('Z'))))
        return Status::UnsupportedBlock;
    const double maximumFeedMmMin=physicalInput?NCG76Sphere::MaximumNativeFeedMmMin:NCG76::MaximumFeedMmMin;
    if(!(frozen.val('R')>0.0)||(frozen.has('F')&&(!std::isfinite(frozen.val('F'))||
       frozen.val('F')<=0.0||frozen.val('F')>maximumFeedMmMin))||
       (frozen.has('K')&&(frozen.val('K')< -180.0||frozen.val('K')>180.0)))return Status::InvalidScalar;
    const bool explicitB=frozen.has('B');
    if(explicitB&&(!NCG76Mode::ContourRetreatAllowed(frozen.val('B'),physicalInput)||
       !NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression('B'),static_cast<unsigned>(frozen.val('B')))))
        return Status::InvalidProcessOption;
    if(!explicitB&&!NCG76SphereSource::ValidModalB(modal))return Status::UnresolvedModalB;
    if(!explicitB&&!NCG76Mode::ContourRetreatAllowed(modal.value,physicalInput))return Status::InvalidProcessOption;
    Words candidate{};
    const bool hasTaperMode=frozen.has('I')&&!NCG76ExpansionPolicy::Applies(frozen.val('P'));
    if(!NCG76TaperPolicy::Resolve(frozen.val('P'),physicalInput,hasTaperMode,frozen.val('I'),
        frozen.has('A'),frozen.val('A'),candidate.taperMode,candidate.taperAngleDeg))return Status::InvalidProcessOption;
    if(!NCG76QuadrantPolicy::Resolve(frozen.val('P'),physicalInput,frozen.has('J'),frozen.val('J'),
        candidate.quadrantMask))return Status::InvalidProcessOption;
    candidate.authored=frozen;candidate.inspectionRounds=inspectionRounds;
    for(unsigned axis=0U;axis<3U;++axis){
        const char address=static_cast<char>('X'+axis);
        if(frozen.has(address)){candidate.targetMask|=1U<<axis;candidate.authoredXYZ[axis]=frozen.val(address);}
    }
    candidate.zeroDepth=expansion.zeroDepth;
    if(candidate.zeroDepth)candidate.authoredXYZ=expansion.direction;
    candidate.polygonSides=NCMachiningTimePolicy::PolygonMode(frozen.val('P'))?static_cast<unsigned>(frozen.val('Q')):0U;
    candidate.radiusProgramMm=frozen.val('R');
    candidate.contourAngleDeg=frozen.has('K')?frozen.val('K'):0.0;
    candidate.feedMmMin=frozen.val('F');
    candidate.explicitB=explicitB;candidate.inheritedB=!explicitB;
    candidate.requestedB=explicitB?static_cast<unsigned>(frozen.val('B')):modal.value;
    if(candidate.inheritedB)candidate.inheritedBSource=modal;
    candidate.valid=true;output=candidate;return Status::Ok;
}
inline Status Decode(const NCParsedBlock& parsed,const NCG76SphereSource::ModalB& inherited,
    Words& output,bool physicalInput=false) noexcept
{
    NCBlock literal{};
    if(!NCPreparedBlockQueueShadow::TryBuildLiteralBlock(parsed,literal)){
        output=Words{};return Status::NonLiteral;
    }
    return Decode(parsed,literal,inherited,output,physicalInput);
}
inline Status Decode(const NCParsedBlock& parsed,Words& output,bool physicalInput=false) noexcept
{return Decode(parsed,NCG76SphereSource::ModalB{},output,physicalInput);}
}
