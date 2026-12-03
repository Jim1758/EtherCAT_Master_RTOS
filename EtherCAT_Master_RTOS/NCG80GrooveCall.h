#pragma once

#include "G80GrooveOptions.h"
#include "NCG80Block.h"
#include <initializer_list>

namespace NCG80Groove
{
inline bool DecodeCall(const NCBlock& call, NCG80::Program& output,
    G80Groove::Options& settings) noexcept
{
    output=NCG80::Program{};
    settings=G80Groove::Options{};
    if(!call.hasG||call.gCode!=65||call.gCount!=1||call.mCount!=0||
       !call.has('P')||call.val('P')!=5000.0||(call.has('L')&&call.val('L')!=1.0))return false;
    constexpr char accepted[]="ABCDEFGHIJKLNPQRTVWXYZ";
    for(char word='A';word<='Z';++word)if(call.has(word)){
        bool allowed=false;
        for(const char c:accepted)if(c==word)allowed=true;
        if(!allowed||!std::isfinite(call.val(word)))return false;
    }
    const char axes[]={'X','Y','Z'};
    NCG80::Program p{};
    G80Groove::Options s{};
    for(unsigned axis=0U;axis<3U;++axis)if(call.has(axes[axis])){
        if(p.authoredMask||call.val(axes[axis])!=1.0)return false;
        p.presentMask=p.authoredMask=1U<<axis;
        p.direction[axis]=-1.0;
        s.axis=axis;
    }
    if(!p.authoredMask)return false;
    for(const char flag:{'C','Q','W'})
        if(call.has(flag)&&call.val(flag)!=0.0&&call.val(flag)!=1.0)return false;
    const double action=call.has('A')?call.val('A'):static_cast<double>(G80::MeasureOnly);
    if(action!=G80::ZeroOrigin&&action!=G80::MeasureOnly&&action!=G80::SetOriginValue)return false;
    if(call.has('V')!=(action==G80::SetOriginValue))return false;
    const double mode=call.has('B')?call.val('B'):0.0;
    if(mode!=0.0&&mode!=1.0&&mode!=2.0)return false;
    s.toolMode=static_cast<unsigned>(mode);
    if(s.toolMode==G80Groove::Ball){
        if(call.has('I')||call.has('J')||call.has('K'))return false;
        if(call.has('T')&&!(call.val('T')>0.0))return false;
        s.ballDiameter=call.has('T')?call.val('T'):0.0;
    }else{
        if(call.has('T')||!call.has('I')||!(call.val('I')>0.0)||
           !call.has('K')||!(call.val('K')>0.0))return false;
        const bool rectangle=s.toolMode==G80Groove::RectangularElectrode;
        if(call.has('J')!=rectangle||(rectangle&&!(call.val('J')>0.0)))return false;
        s.sizeX=call.val('I');s.sizeY=rectangle?call.val('J'):s.sizeX;s.sizeZ=call.val('K');
    }
    s.depth=call.has('D')?call.val('D'):0.0;
    s.indexClearance=call.has('H')?call.val('H'):0.0;
    s.nominalWidth=call.has('R')?call.val('R'):0.0;
    s.slowAllowance=call.has('E')?call.val('E'):s.slowAllowance;
    s.mechanical=call.has('W')&&call.val('W')==1.0;
    s.sameSide=call.has('C')&&call.val('C')==1.0;
    p.simulation=call.has('Q')&&call.val('Q')==1.0;
    p.feedPercent=call.has('F')?call.val('F'):p.feedPercent;
    if(s.depth<0.0||s.indexClearance<0.0||s.nominalWidth<0.0||
       (p.simulation&&!(s.nominalWidth>0.0))||!(s.slowAllowance>0.0)||!(p.feedPercent>0.0))return false;
    p.p=s.mechanical?1U:0U;p.k=1U;
    p.a=static_cast<int>(action);p.l=call.has('V')?call.val('V'):0.0;
    s.enabled=true;
    settings=s;output=p;
    return true;
}
}
