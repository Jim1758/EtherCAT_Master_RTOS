#pragma once
#include <cmath>
#include "NCG76OscillationMode.h"

// Block-local G76 J selects quadrants of the frozen local orbit plane.
// Public decimal digits are ordered quadrant numbers, not a binary mask:
// J1/J12/J13/.../J1234. Omitted J and J0 retain the full legacy contour.
// This pure shape policy never grants motion or discharge authority.
namespace NCG76QuadrantPolicy
{
constexpr unsigned FullMask=15U;
inline bool Applies(double modeP) noexcept
{
    return std::isfinite(modeP)&&std::floor(modeP)==modeP&&
        ((modeP>=1.0&&modeP<=7.0)||(modeP>=11.0&&modeP<=17.0)||
         (modeP>=21.0&&modeP<=27.0)||modeP==50.0);
}
inline bool ValidMask(unsigned mask) noexcept {return mask>=1U&&mask<=FullMask;}
inline bool Resolve(double modeP,bool physicalInput,bool hasJ,double word,unsigned& mask) noexcept
{
    mask=FullMask;
    if(!hasJ)return true;
    if((!physicalInput&&!NCG76Mode::IsVectorLiteral(modeP))||!Applies(modeP)||!std::isfinite(word)||std::signbit(word)||
       word<0.0||word>1234.0||std::floor(word)!=word)return false;
    unsigned digits=static_cast<unsigned>(word);
    if(!digits)return true;
    unsigned candidate=0U,previous=5U;
    while(digits){
        const unsigned digit=digits%10U;
        if(digit<1U||digit>4U||digit>=previous)return false;
        candidate|=1U<<(digit-1U);previous=digit;digits/=10U;
    }
    if(!ValidMask(candidate))return false;
    mask=candidate;return true;
}
}
