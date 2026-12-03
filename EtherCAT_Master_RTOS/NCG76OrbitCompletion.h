#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <type_traits>

// EDM355: conservative geometric coverage for one closed inspection contour.
// A bin retains a qualified prefix only; a gap/reversal/qualification failure
// makes it bad for this attempt. Retracing cannot earn the same length twice.
// Input stations are fresh physically acknowledged scalar commands, never a
// predicted next command. This is process qualification, not part metrology.
namespace NCG76OrbitCompletion
{
constexpr unsigned BinCount=256U;
constexpr std::uint32_t PercentScale=1000000U,FullPercent=100U*PercentScale;
enum class State:std::uint8_t { Disabled,Armed,Inspecting,Retry,Passed,Fault,StoppedByTime,RetryExhausted };
constexpr unsigned MaximumRetryLimit=99U;
// First cause which condemns a bin owns its entire width, including its
// erased prefix. The first observed sample separately preserves co-causes.
enum class LossReason:std::uint8_t {
    History,GapInvalid,DemandNonPositive,Reverse,Tracking,Continuity,Unobserved,VoltageNotOpen,QualifiedShort
};
using LossMask=std::uint16_t;
constexpr unsigned LossReasonCount=9U,SectorCount=16U;
static_assert(BinCount%SectorCount==0U&&SectorCount==16U,"A sector mask covers 16 equal station intervals");
inline LossMask LossBit(LossReason reason) noexcept
{return static_cast<LossMask>(1U<<static_cast<unsigned>(reason));}
inline unsigned PrimaryReason(LossMask reasons) noexcept
{
    // Electrical evidence has priority over a coincident reversal. Keep the
    // historical ordering for simulation records without these two causes.
    if(reasons&(LossBit(LossReason::VoltageNotOpen)|LossBit(LossReason::QualifiedShort))){
        if(reasons&LossBit(LossReason::History))return static_cast<unsigned>(LossReason::History);
        if(reasons&LossBit(LossReason::GapInvalid))return static_cast<unsigned>(LossReason::GapInvalid);
        if(reasons&LossBit(LossReason::QualifiedShort))return static_cast<unsigned>(LossReason::QualifiedShort);
        return static_cast<unsigned>(LossReason::VoltageNotOpen);
    }
    unsigned primary=0U;
    while(primary+1U<LossReasonCount&&!(reasons&(1U<<primary)))++primary;
    return primary;
}
struct LagObservation
{
    std::uint64_t tick=0ULL;
    double axisError=0.0,axisTolerance=0.0;
    unsigned circle=0U;
    std::uint8_t bin=0U,axis=255U;
    char axisAddress='\0';bool rotary=false;
};
struct LowObservation
{
    std::uint64_t tick=0ULL;
    double voltageV=0.0;
    unsigned circle=0U;
    std::uint8_t bin=0U;
    bool available=false;
};
struct FirstLoss
{
    std::uint64_t tick=0ULL;
    double voltageV=0.0,demandMmMin=0.0,axisError=0.0,axisTolerance=0.0;
    unsigned circle=0U;
    LossMask reasons=0U;
    std::uint8_t axis=255U,bin=0U;
    bool available=false,gapValid=false,rotary=false;
};
struct SweepDiagnostic
{
    std::uint64_t session=0ULL,sequence=0ULL,tick=0ULL,attempt=0ULL;
    std::uint32_t percentScaled=0U,targetScaled=0U;
    unsigned circles=0U,requiredPasses=0U,qualifiedPasses=0U,retryLimit=0U;
    double expectedMm=0.0,qualifiedMm=0.0,historyDiscardedMm=0.0,zeroDemandMm=0.0;
    std::array<double,LossReasonCount> lossMm{};
    std::array<std::uint16_t,LossReasonCount> reasonSectors{};
    FirstLoss firstLoss{};
    LagObservation firstLag{};
    LowObservation firstLow{};
    std::uint64_t lagObservedTicks=0ULL;
    double voltageThresholdV=0.0;
    bool physicalVoltageRule=false,voltageThresholdValid=false;
    std::uint16_t lossSectors=0U;
    std::uint16_t radialVisited=0U,radialFailed=0U;
    // Up to 12 radial spokes or 4 P51 regions (pole to rim).
    std::array<std::uint16_t,12> regionHundredthPercent{};
    bool accepted=false,invalidatedByHistory=false,fullCircle=false,atPerimeter=false,sphericalZones=false;
};
static_assert(std::is_trivially_copyable<SweepDiagnostic>::value&&sizeof(SweepDiagnostic)<=352U,
    "Completed-sweep diagnostic must fit a fixed small mailbox entry");
// EDM365: retained observations of completed whole inspection sweeps only.
// The runtime owns its failed-sweep counter independently. These observations
// cannot supply source, physical-settle or endpoint-release authority.
struct AttemptEvidence
{
    std::uint64_t failedAttempts=0ULL;
    std::uint32_t lastPercentScaled=0U,lastQualifiedBefore=0U,peakQualified=0U;
    bool lastAvailable=false,lastAccepted=false;
};
static_assert(sizeof(AttemptEvidence)==24U,"Completed inspection evidence remains fixed-size value data");
static_assert(std::is_trivially_copyable<AttemptEvidence>::value,"Inspection evidence cannot own runtime state");
inline bool Same(const AttemptEvidence& a,const AttemptEvidence& b) noexcept
{
    return a.failedAttempts==b.failedAttempts&&a.lastPercentScaled==b.lastPercentScaled&&
        a.lastQualifiedBefore==b.lastQualifiedBefore&&a.peakQualified==b.peakQualified&&
        a.lastAvailable==b.lastAvailable&&a.lastAccepted==b.lastAccepted;
}
inline bool Empty(const AttemptEvidence& e) noexcept {return Same(e,AttemptEvidence{});}
inline bool ValidConfig(unsigned rounds,std::uint32_t target,unsigned retryLimit=0U) noexcept
{return rounds==0U?target==0U&&retryLimit==0U:
    rounds<=99U&&target>=10U*PercentScale&&target<=FullPercent&&retryLimit<=MaximumRetryLimit;}
// Diagnostic consistency only. Legacy fault snapshots may predate this
// evidence; their canonical empty value means unknown, never a passed sweep.
inline bool ValidAttemptEvidence(const AttemptEvidence& e,std::uint64_t attempts,
    unsigned required,std::uint32_t target,unsigned qualified,bool allowLegacyUnavailable=false) noexcept
{
    if(!ValidConfig(required,target)||qualified>required||attempts<qualified)return false;
    if(!required||!attempts)return !qualified&&!attempts&&Empty(e);
    if(!e.lastAvailable)return allowLegacyUnavailable&&Empty(e);
    if(e.failedAttempts>attempts||e.lastPercentScaled>FullPercent||
       e.lastAccepted!=(e.lastPercentScaled>=target)||e.lastQualifiedBefore>=required||
       e.peakQualified>required||e.peakQualified<qualified||e.peakQualified<e.lastQualifiedBefore||
       qualified!=(e.lastAccepted?e.lastQualifiedBefore+1U:0U)||
       (!e.lastAccepted&&!e.failedAttempts))return false;
    const auto successful=attempts-e.failedAttempts;
    if(successful<qualified||successful<e.peakQualified||
       successful<static_cast<std::uint64_t>(e.lastQualifiedBefore)+(e.lastAccepted?1ULL:0ULL))return false;
    if(!e.failedAttempts)return e.lastAccepted&&attempts==qualified&&e.peakQualified==qualified;
    return true;
}
class Coverage
{
public:
    bool Begin(double length) noexcept
    {
        length_=length;qualified_=0.0;fullBins_=0U;bad_.fill(false);resolvedBins_.fill(0U);
        if(!std::isfinite(length)||length<=0.0){length_=0.0;end_.fill(0.0);return false;}
        for(unsigned i=0U;i<BinCount;++i)end_[i]=Boundary(i);
        return true;
    }
    bool Observe(double from,double to,bool qualified) noexcept
    {return ObserveReasons(from,to,qualified?0U:LossBit(LossReason::DemandNonPositive),nullptr);}
    bool ObserveReasons(double from,double to,LossMask reasons,SweepDiagnostic* diagnostic,
        double demandMmMin=-1.0) noexcept
    {
        if(!std::isfinite(from)||!std::isfinite(to)||length_<=0.0||from<0.0||to<0.0||from>length_||to>length_)return false;
        const bool backwards=to<from;
        if(backwards){std::swap(from,to);reasons|=LossBit(LossReason::Reverse);}
        // Keep the original ascending arithmetic order. On a reverse span
        // the highest newly lost bin was physically traversed first.
        const bool reverseFirst=backwards&&diagnostic&&!diagnostic->firstLoss.available;
        const unsigned first=Index(from),last=Index(to);
        for(unsigned i=first;i<=last;++i){
            const double begin=Boundary(i),finish=Boundary(i+1U);
            const double a=(std::max)(from,begin),b=(std::min)(to,finish);
            if(reasons){if(b>a||from==to)MarkBad(i,reasons,diagnostic,demandMmMin,reverseFirst);continue;}
            if(b<=a||bad_[i])continue;
            // Missing/unqualified travel is not fabricated as coverage.
            if(a>end_[i])MarkBad(i,LossBit(LossReason::Continuity),diagnostic,demandMmMin,false);
            else if(b>end_[i]){
                if(b==finish&&end_[i]!=finish){++fullBins_;++resolvedBins_[Sector(i)];}
                qualified_+=b-end_[i];end_[i]=b;
            }
        }
        return true;
    }
    double QualifiedLength()const noexcept
    {return fullBins_==BinCount?length_:(std::max)(0.0,qualified_);}
    double Length()const noexcept{return length_;}
    void FinishDiagnostics(SweepDiagnostic& record) const noexcept
    {
        auto& unseen=record.reasonSectors[static_cast<unsigned>(LossReason::Unobserved)];
        for(unsigned sector=0U;sector<SectorCount;++sector)
            if(resolvedBins_[sector]<BinCount/SectorCount)
                unseen|=static_cast<std::uint16_t>(1U<<sector);
    }
private:
    static unsigned Sector(unsigned i) noexcept{return i/(BinCount/SectorCount);}
    void MarkBad(unsigned i,LossMask reasons,SweepDiagnostic* diagnostic,double demandMmMin,bool reverseFirst) noexcept
    {
        if(bad_[i])return;
        if(end_[i]==Boundary(i+1U))--fullBins_;
        else ++resolvedBins_[Sector(i)];
        qualified_-=end_[i]-Boundary(i);bad_[i]=true;
        if(diagnostic){
            // Reasons are ordered by the existing qualification predicates.
            const unsigned reason=PrimaryReason(reasons);
            const double width=Boundary(i+1U)-Boundary(i);
            diagnostic->lossMm[reason]+=width;
            if(reason==static_cast<unsigned>(LossReason::DemandNonPositive)&&demandMmMin==0.0)
                diagnostic->zeroDemandMm+=width;
            diagnostic->reasonSectors[reason]|=static_cast<std::uint16_t>(1U<<Sector(i));
            auto& sample=diagnostic->firstLoss;
            if(!sample.available||reverseFirst){
                sample.available=true;sample.bin=static_cast<std::uint8_t>(i);sample.reasons=reasons;
            }
        }
    }
    double Boundary(unsigned i)const noexcept{return i==BinCount?length_:length_*(static_cast<double>(i)/BinCount);}
    unsigned Index(double station)const noexcept
    {return station==length_?BinCount-1U:(std::min)(BinCount-1U,static_cast<unsigned>((station/length_)*BinCount));}
    std::array<double,BinCount> end_{};
    std::array<bool,BinCount> bad_{};
    // A bin is resolved when fully credited or permanently excluded. A
    // remaining, unvisited suffix needs no fabricated sample or voltage.
    std::array<std::uint8_t,SectorCount> resolvedBins_{};
    double length_=0.0,qualified_=0.0;
    unsigned fullBins_=0U;
};
inline std::uint32_t Percent(double qualified,double total) noexcept
{
    if(!std::isfinite(qualified)||!std::isfinite(total)||qualified<0.0||total<=0.0)return 0U;
    if(qualified>=total)return FullPercent;
    return static_cast<std::uint32_t>((qualified/total)*FullPercent);
}
}
