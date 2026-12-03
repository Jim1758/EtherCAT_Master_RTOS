#pragma once
#include "NCG76OscillationMode.h"
#include "NC_Types.h"
#include <cmath>

namespace NCG76BallScanPolicy
{
inline double AngleDeg(const NCBlock& block) noexcept {return block.has('A')?block.val('A'):90.0;}
inline double DirectionWord(const NCBlock& block) noexcept {return block.has('Q')?block.val('Q'):8.0;}
inline bool SupportsTopDown(double mode) noexcept {return mode==51.0||mode==52.0;}
inline bool TopDown(const NCBlock& block) noexcept
{
    // P51/P52 default to top-down finishing. I1 selects the original path.
    return SupportsTopDown(block.val('P'))&&(!block.has('I')||block.val('I')==0.0);
}

inline bool ShapeWords(const NCBlock& b) noexcept
{
    if(!b.has('P')||!NCG76Mode::IsBallScanLiteral(b.val('P'))||
       !(b.has('X')||b.has('Y')||b.has('Z'))||!b.has('R')||!(b.val('R')>0.0)||
       b.has('J')||(b.has('B')&&!NCG76Mode::BallRetreatAllowed(b.val('B'))))return false;
    if(b.has('I')&&(!SupportsTopDown(b.val('P'))||
       (b.val('I')!=0.0&&b.val('I')!=1.0)||std::signbit(b.val('I'))))return false;
    const bool radial=NCG76Mode::IsBallRadialLiteral(b.val('P'));
    const double angle=AngleDeg(b);
    if(!(angle>0.0&&angle<=(radial?180.0:90.0)))return false;
    if(!radial)return b.has('K')&&b.val('K')>0.0&&!b.has('Q');
    const double directions=DirectionWord(b);
    return !b.has('K')&&directions>=4.0&&directions<=12.0&&std::floor(directions)==directions;
}
}
