#pragma once
#include <cmath>
#include "NCG76OscillationMode.h"

// Source-local options for physical P11..P17 and simulated radial tapers.
// Native geometry separately validates available axial depth and radius.
namespace NCG76TaperPolicy
{
constexpr double DefaultAngleDeg=45.0;
inline bool Applies(double modeP) noexcept
{ return std::isfinite(modeP)&&modeP>=11.0&&modeP<=17.0&&std::floor(modeP)==modeP; }
inline bool ValidOptions(unsigned mode,double angleDeg) noexcept
{
    return mode==0U?(angleDeg==0.0&&!std::signbit(angleDeg)):
        mode==1U&&std::isfinite(angleDeg)&&angleDeg>0.0&&angleDeg<90.0;
}
inline bool Resolve(double modeP,bool physicalInput,bool hasMode,double modeWord,
    bool hasAngle,double angleWord,unsigned& mode,double& angleDeg) noexcept
{
    mode=0U;angleDeg=0.0;
    if(!Applies(modeP)||(!physicalInput&&!NCG76Mode::IsVectorLiteral(modeP)))return !hasMode&&!hasAngle;
    const double selected=hasMode?modeWord:1.0;
    if(!std::isfinite(selected)||std::signbit(selected)||(selected!=0.0&&selected!=1.0))return false;
    const unsigned candidateMode=static_cast<unsigned>(selected);
    if(candidateMode==0U){
        if(hasAngle)return false;
        return true;
    }
    const double candidateAngle=hasAngle?angleWord:DefaultAngleDeg;
    if(!ValidOptions(candidateMode,candidateAngle))return false;
    mode=candidateMode;angleDeg=candidateAngle;return true;
}
}
