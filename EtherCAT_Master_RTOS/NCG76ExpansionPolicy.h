#pragma once

#include "NC_Types.h"
#include <array>
#include <cmath>

// P21..P27 use I as a block-local depth mode. In I1, XYZ is dimensionless
// and signed: its normalized direction defines the plane and the lift side.
namespace NCG76ExpansionPolicy
{
struct Options
{
    std::array<double,3U> direction{};
    bool zeroDepth=false;
};
inline bool Applies(double mode) noexcept
{return mode>=21.0&&mode<=27.0&&std::floor(mode)==mode;}

inline bool Resolve(const NCBlock& block,Options& output) noexcept
{
    output=Options{};
    if(!Applies(block.val('P'))||!block.has('I'))return true;
    const double mode=block.val('I');
    if(mode==0.0&&!std::signbit(mode))return true;
    if(mode!=1.0)return false;

    Options options{};
    options.zeroDepth=true;
    bool explicitDirection=false;
    for(unsigned axis=0U;axis<3U;++axis){
        const char address=static_cast<char>('X'+axis);
        if(!block.has(address))continue;
        const double component=block.val(address);
        if(!std::isfinite(component))return false;
        options.direction[axis]=component;
        explicitDirection=true;
    }
    if(!explicitDirection)options.direction[2]=-1.0;
    if(options.direction[0]==0.0&&options.direction[1]==0.0&&options.direction[2]==0.0)return false;
    output=options;
    return true;
}
}
