#pragma once
#include "NCG76OrbitCompletion.h"
#include <limits>

namespace NCG76OrbitCompletion
{
// The first observed forward traversal classifies each arc length exactly
// once. Stops and retraces add no length. A gap between observations is never
// bridged with the voltage from a different sample.
inline std::uint32_t PhysicalPercent(double qualified,double total) noexcept
{
    if(!std::isfinite(qualified)||!std::isfinite(total)||qualified<=0.0||total<=0.0)return 0U;
    if(qualified>=total)return FullPercent;
    // Quantize the measured length to the existing one-millionth-percent unit.
    // Only absorb floating-point noise at an exact fixed-point boundary.
    const double units=(qualified/total)*FullPercent;
    const double numericalNoise=32.0*std::numeric_limits<double>::epsilon()*FullPercent;
    return static_cast<std::uint32_t>((std::min)(static_cast<double>(FullPercent),units+numericalNoise));
}

class PhysicalCoverage
{
public:
    bool Begin(double length) noexcept
    {
        length_=length;frontier_=excluded_=sumError_=0.0;
        return std::isfinite(length)&&length>0.0;
    }
    double Frontier() const noexcept {return frontier_;}
    double QualifiedLength() const noexcept
    {return (std::max)(0.0,frontier_-excluded_);}
    std::uint8_t StationBin(double position) const noexcept
    {return static_cast<std::uint8_t>(Index(position,BinCount));}
    bool Observe(bool connected,double previous,double position,LossMask reasons,
                 SweepDiagnostic& diagnostic) noexcept
    {
        if(!std::isfinite(position)||position<0.0||position>length_||
           (connected&&(!std::isfinite(previous)||previous<0.0||previous>length_)))return false;
        if(position<=frontier_)return true;
        const double sampleStart=connected?(std::min)(position,(std::max)(previous,frontier_)):position;
        if(sampleStart>frontier_)
            Exclude(frontier_,sampleStart,LossBit(LossReason::Continuity),false,diagnostic);
        if(position>sampleStart&&reasons)
            Exclude(sampleStart,position,reasons,true,diagnostic);
        frontier_=position;
        return true;
    }
    void Finish(SweepDiagnostic& diagnostic) noexcept
    {
        if(frontier_<length_)
            Exclude(frontier_,length_,LossBit(LossReason::Unobserved),false,diagnostic);
        frontier_=length_;
    }
private:
    unsigned Index(double position,unsigned count) const noexcept
    {return (std::min)(count-1U,static_cast<unsigned>((position/length_)*count));}
    void Exclude(double from,double to,LossMask reasons,bool sample,SweepDiagnostic& diagnostic) noexcept
    {
        const double width=to-from;
        const double corrected=width-sumError_;
        const double sum=excluded_+corrected;
        sumError_=(sum-excluded_)-corrected;
        excluded_=sum;
        const auto cause=PrimaryReason(reasons);
        diagnostic.lossMm[cause]+=width;
        const unsigned first=Index(from,SectorCount);
        unsigned last=Index(to,SectorCount);
        if(last>first && to<=length_*(static_cast<double>(last)/SectorCount))--last;
        const auto mask=((1U<<(last-first+1U))-1U)<<first;
        diagnostic.reasonSectors[cause]|=static_cast<std::uint16_t>(mask);
        if(sample&&!diagnostic.firstLoss.available){
            diagnostic.firstLoss.available=true;
            diagnostic.firstLoss.bin=StationBin(from);
            diagnostic.firstLoss.reasons=reasons;
        }
    }
    double length_=0.0,frontier_=0.0,excluded_=0.0,sumError_=0.0;
};
}
