#pragma once

#include "G80MeasureTypes.h"
#include "NCG80Block.h"
#include <cstring>

namespace NCG80Measure
{
inline unsigned Number(const NCBlock& block) noexcept
{
    if(!block.has('P'))return 0U;
    const double p=block.val('P');
    if(!(p>=5000.0&&p<=5009.0))return 0U;
    const auto cycle=static_cast<unsigned>(p);
    return p==static_cast<double>(cycle)?cycle:0U;
}

inline bool ReadTool(const NCBlock& block,bool angleWords,bool ballOnly,G80Groove::Options& tool) noexcept
{
    const double mode=block.has('B')?block.val('B'):0.0;
    if(mode!=0.0&&(ballOnly||(mode!=1.0&&mode!=2.0)))return false;
    tool.toolMode=static_cast<unsigned>(mode);
    if(tool.toolMode==G80Groove::Ball){
        if(!angleWords&&(block.has('I')||block.has('J')||block.has('K')))return false;
        if(block.has('T')&&!(block.val('T')>0.0))return false;
        tool.ballDiameter=block.has('T')?block.val('T'):0.0;
        return true;
    }
    const bool box=tool.toolMode==G80Groove::RectangularElectrode;
    if(block.has('T')||!block.has('I')||!block.has('K')||block.has('J')!=box||
       !(block.val('I')>0.0)||!(block.val('K')>0.0)||(box&&!(block.val('J')>0.0)))return false;
    tool.sizeX=block.val('I');
    tool.sizeY=box?block.val('J'):tool.sizeX;
    tool.sizeZ=block.val('K');
    return true;
}

inline bool DecodeCall(const NCBlock& block,NCG80::Program& program,G80Measure::Options& options) noexcept
{
    using G80Measure::Kind;
    program={};options={};
    const unsigned cycle=Number(block);
    if(cycle<5001U||!block.hasG||block.gCode!=65||block.gCount!=1||block.gCodes[0]!=65||
       block.mCount||block.isEmpty||block.isBlockSkip||block.isGoto)return false;
    G80Measure::Options result{};
    result.kind=static_cast<Kind>(cycle-5000U);
    const char* specific="";
    switch(result.kind){
    case Kind::Hole: case Kind::Outside: specific="RSUV";break;
    case Kind::Boss: specific="RUVXYZ";break;
    case Kind::Bore: case Kind::CircleOutside: specific="RSV";break;
    case Kind::Corner: specific="LRSUV";break;
    case Kind::Angle: specific="LRSU";break;
    case Kind::Reference: specific="RXYZ";break;
    case Kind::Electrode: specific="LRSUZ";break;
    default:return false;
    }
    constexpr char common[]="ABCDEFGHIJKNPQTW";
    for(char word='A';word<='Z';++word){
        if(block.has(word)&&(!std::isfinite(block.val(word))||
           (!std::strchr(common,word)&&!std::strchr(specific,word))))return false;
    }
    constexpr char flags[]={'C','Q','W'};
    for(char word:flags)
        if(block.has(word)&&block.val(word)!=0.0&&block.val(word)!=1.0)return false;

    const bool circle=result.kind==Kind::Bore||result.kind==Kind::CircleOutside;
    if(!ReadTool(block,circle,circle||result.kind==Kind::Reference,result.tool))return false;
    result.tool.mechanical=block.has('W')&&block.val('W')==1.0;
    result.tool.sameSide=block.has('C')&&block.val('C')==1.0;
    if(block.has('D'))result.tool.depth=block.val('D');
    if(block.has('H'))result.tool.indexClearance=block.val('H');
    if(block.has('E'))result.tool.slowAllowance=block.val('E');
    NCG80::Program out{};
    out.simulation=block.has('Q')&&block.val('Q')==1.0;
    if(block.has('F'))out.feedPercent=block.val('F');
    if(result.tool.depth<0.0||result.tool.indexClearance<0.0||
       !(result.tool.slowAllowance>0.0)||!(out.feedPercent>0.0))return false;

    const bool origin=result.kind<=Kind::Corner;
    const bool single=result.kind==Kind::Boss;
    const bool external=result.kind==Kind::Boss||result.kind==Kind::Outside||
        result.kind==Kind::CircleOutside||result.kind==Kind::Corner;
    const double action=block.has('A')?block.val('A'):
        (result.kind==Kind::Reference?G80::SetOriginValue:G80::MeasureOnly);
    if(action!=G80::MeasureOnly&&action!=G80::SetOriginValue&&(!origin||action!=G80::ZeroOrigin))return false;
    result.action=static_cast<int>(action);
    const bool write=action==G80::SetOriginValue;
    if(origin){
        if(block.has('V')!=write||block.has('S')!=(write&&!single))return false;
        if(write){result.desiredWork[0]=block.val('V');if(!single)result.desiredWork[1]=block.val('S');}
    }
    if(block.has('R'))result.nominalU=block.val('R');
    if(block.has('R')&&!(result.nominalU>0.0))return false;
    const bool boxWidths=result.kind==Kind::Hole||result.kind==Kind::Boss||
        result.kind==Kind::Outside||result.kind==Kind::Corner;
    if(boxWidths){
        result.nominalV=block.has('U')?block.val('U'):result.nominalU;
        if(block.has('U')&&!(result.nominalV>0.0))return false;
    }
    if((external||circle||!origin)&&!(result.nominalU>0.0))return false;
    if((external||result.kind==Kind::Reference)&&!(result.tool.depth>0.0))return false;

    if(single){
        const char axes[]={'X','Y','Z'};
        bool seen=false;
        for(unsigned axis=0;axis<3U;++axis){
            if(!block.has(axes[axis]))continue;
            if(seen||block.val(axes[axis])!=1.0)return false;
            seen=true;
            result.axis=axis;
        }
        if(!seen)return false;
    }
    if(circle){
        const char angleWords[]={'I','J','K'};
        for(unsigned i=0;i<3U;++i)if(block.has(angleWords[i]))result.angles[i]=block.val(angleWords[i]);
    }
    if(result.kind==Kind::Corner){
        const double quadrant=block.val('L');
        if(!block.has('L')||quadrant<1.0||quadrant>4.0||std::floor(quadrant)!=quadrant)return false;
        result.quadrant=static_cast<unsigned>(quadrant);
    }
    if(result.kind==Kind::Angle){
        const double direction=block.has('L')?block.val('L'):1.0;
        if(direction!=-1.0&&direction!=1.0)return false;
        result.direction=static_cast<int>(direction);
    }
    if(result.kind==Kind::Reference){
        if(!block.has('X')||!block.has('Y')||!block.has('Z')||result.tool.sameSide)return false;
        result.preparation={block.val('X'),block.val('Y'),block.val('Z')};
        result.preparationSpecified=true;
    }
    if(result.kind==Kind::Electrode){
        using Mode=G80Measure::ElectrodeMode;
        const double mode=block.has('L')?block.val('L'):0.0;
        if(mode<0.0||mode>static_cast<unsigned>(Mode::Orientation)||std::floor(mode)!=mode)return false;
        result.electrodeMode=static_cast<Mode>(static_cast<unsigned>(mode));
        const bool bore=result.electrodeMode==Mode::Bore;
        const bool eccentric=result.electrodeMode==Mode::Eccentric;
        const bool orientation=result.electrodeMode==Mode::Orientation;
        const bool zFromBelow=result.electrodeMode==Mode::ZPlus;
        const bool rectangularSide=result.tool.toolMode==G80Groove::RectangularElectrode&&
            result.electrodeMode<=Mode::YMinus;
        if(result.tool.sameSide||(block.has('Z')&&!bore&&!orientation)||
           (block.has('S')&&!orientation&&!rectangularSide)||
           (!bore&&!zFromBelow&&result.tool.depth!=0.0))return false;
        if(block.has('Z'))result.nominalV=block.val('Z');
        if(bore&&(result.tool.toolMode==G80Groove::Ball||!(result.nominalV>result.nominalU)||
           !(result.tool.depth<result.tool.sizeZ*.5)))return false;
        if(eccentric&&result.tool.toolMode==G80Groove::RectangularElectrode)return false;
        if(orientation&&(result.tool.toolMode!=G80Groove::RectangularElectrode||
           (block.has('Z')&&(!(result.nominalV>0.0)||result.nominalV>=0.8*result.tool.sizeY))))return false;
        if(zFromBelow&&!(result.tool.depth>0.0))return false;
    }
    if(result.kind==Kind::Angle||result.kind==Kind::Electrode){
        if(block.has('U')!=write)return false;
        if(write){
            const double destination=block.val('U');
            if(destination<1.0||destination>100.0||std::floor(destination)!=destination)return false;
            result.destination=static_cast<unsigned>(destination);
        }
        if(block.has('S'))result.nominalAngle=block.val('S');
    }

    // The NC producer replaces this single authored axis with the cycle's
    // selected plane participants after it freezes the coordinate frame.
    out.direction[result.axis]=-1.0;
    out.authoredMask=out.presentMask=1U<<result.axis;
    out.p=result.tool.mechanical?1U:0U;
    out.k=1U;
    out.a=result.action;
    if(origin&&write)out.l=result.desiredWork[0];
    program=out;
    options=result;
    return true;
}
}
