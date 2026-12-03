#pragma once
#include "NCG76OrbitCompletion.h"
#include <cmath>
#include <cstdio>
#include <cstdint>

namespace NCG76OrbitSweepLog
{
using namespace NCG76OrbitCompletion;

inline const char* ReasonName(unsigned i) noexcept
{
    switch(static_cast<LossReason>(i)){
    case LossReason::History:return "HISTORY";
    case LossReason::GapInvalid:return "GAP_INVALID";
    case LossReason::DemandNonPositive:return "GAP_DEMAND_NONPOSITIVE";
    case LossReason::Reverse:return "REVERSE";
    case LossReason::Tracking:return "TRACKING";
    case LossReason::Continuity:return "CONTINUITY";
    case LossReason::Unobserved:return "UNOBSERVED";
    case LossReason::VoltageNotOpen:return "GAP_LOW_OR_CONTACT";
    case LossReason::QualifiedShort:return "QUALIFIED_SHORT";
    }
    return "NONE";
}

// Sixteen bounded station intervals. Printing merged ranges on NC makes a
// circular machining trace readable without decoding a bit mask at the HMI.
inline void SectorRanges(std::uint16_t mask,bool fullCircle,char (&text)[128]) noexcept
{
    if(!mask){std::snprintf(text,sizeof(text),"NONE");return;}
    const double width=(fullCircle?360.0:100.0)/SectorCount;
    std::size_t used=0;
    for(unsigned i=0;i<SectorCount;){
        if(!(mask&(1U<<i))){++i;continue;}
        const unsigned first=i;
        while(i<SectorCount&&(mask&(1U<<i)))++i;
        const int n=std::snprintf(text+used,sizeof(text)-used,"%s%g-%g",
            used?",":"",first*width,i*width);
        if(n<0||static_cast<std::size_t>(n)>=sizeof(text)-used)break;
        used+=static_cast<std::size_t>(n);
    }
}

inline void ReasonList(LossMask mask,char (&text)[128]) noexcept
{
    std::size_t used=0;
    for(unsigned i=0;i<LossReasonCount;++i){
        if(!(mask&(1U<<i)))continue;
        const int n=std::snprintf(text+used,sizeof(text)-used,"%s%s",used?"+":"",ReasonName(i));
        if(n<0||static_cast<std::size_t>(n)>=sizeof(text)-used)break;
        used+=static_cast<std::size_t>(n);
    }
    if(!used)std::snprintf(text,sizeof(text),"NONE");
}

inline void OptionalValue(char (&text)[32],double value,bool valid) noexcept
{
    if(valid&&std::isfinite(value))std::snprintf(text,sizeof(text),"%.9g",value);
    else std::snprintf(text,sizeof(text),"NA");
}

// Runs on the NC consumer only. Every line fits the existing bounded
// PrintParent sink, including the largest sequence numbers and exponents.
template<class Print>
void Write(const SweepDiagnostic& s,std::uint64_t previousSequence,Print print,char axisAddress='\0')
{
    const auto session=static_cast<unsigned long long>(s.session);
    const auto sweep=static_cast<unsigned long long>(s.sequence);
    const auto missed=static_cast<unsigned long long>(s.sequence-previousSequence-1U);
    const double score=s.percentScaled/static_cast<double>(PercentScale);
    const double target=s.targetScaled/static_cast<double>(PercentScale);
    char threshold[32]{};
    OptionalValue(threshold,s.voltageThresholdV,s.physicalVoltageRule&&s.voltageThresholdValid);
    print("event=ORBIT_SWEEP_RESULT session=%llu sweep=%llu tick=%llu attempt=%llu result=%s percent=%.6f targetPercent=%.6f shortfallPctPt=%.6f qualifiedMm=%.9g totalMm=%.9g passes=%u required=%u E29=%u circles=%u missed=%llu decisionPoint=%s rule=%s E9V=%s lagObservedTicks=%llu\n",
        session,sweep,static_cast<unsigned long long>(s.tick),static_cast<unsigned long long>(s.attempt),
        s.accepted?"PASS":"FAIL",score,target,(std::max)(0.0,target-score),s.qualifiedMm,s.expectedMm,
        s.qualifiedPasses,s.requiredPasses,s.retryLimit,s.circles,missed,s.atPerimeter?"PERIMETER":"ENDPOINT",
        s.physicalVoltageRule?"GAP_ABOVE_E9":"SIGNED_DEMAND_TRACKING",threshold,
        static_cast<unsigned long long>(s.lagObservedTicks));
    if(s.sphericalZones){
        print("event=P51_ZONE_RESULT session=%llu sweep=%llu innerPct=%.2f middlePct=%.2f outerPct=%.2f rimPct=%.2f minimumPct=%.6f targetPct=%.6f rule=LOWEST_ZONE\n",
            session,sweep,s.regionHundredthPercent[0]/100.0,s.regionHundredthPercent[1]/100.0,
            s.regionHundredthPercent[2]/100.0,s.regionHundredthPercent[3]/100.0,score,target);
    }
    if(s.radialVisited){
        for(unsigned spoke=0U;spoke<s.regionHundredthPercent.size();++spoke){
            const unsigned bit=1U<<spoke;
            if(s.radialVisited&bit)print("event=RADIAL_SPOKE_RESULT session=%llu sweep=%llu spoke=%u result=%s percent=%.2f target=%.6f criterion=FIRST_OUTBOUND_LENGTH\n",
                session,sweep,spoke+1U,(s.radialFailed&bit)?"FAIL":"PASS",
                s.regionHundredthPercent[spoke]/100.0,target);
        }
    }
    const double width=(s.fullCircle?360.0:100.0)/BinCount;
    const char* unit=s.fullCircle?"DEG_FROM_ENTRY":"PCT_OF_CONTOUR";
    if(s.physicalVoltageRule&&s.firstLow.available){
        const auto& low=s.firstLow;
        print("event=ORBIT_SWEEP_LOW session=%llu sweep=%llu tick=%llu circle=%u range=%.5f-%.5f unit=%s gapV=%.9g E9V=%s\n",
            session,sweep,static_cast<unsigned long long>(low.tick),low.circle+1U,
            low.bin*width,(low.bin+1U)*width,unit,low.voltageV,threshold);
    }
    if(s.physicalVoltageRule&&s.firstLag.tick){
        const auto& lag=s.firstLag;
        print("event=ORBIT_SWEEP_LAG session=%llu sweep=%llu mode=OBSERVE_ONLY tick=%llu circle=%u range=%.5f-%.5f unit=%s axisIndex=%u axis=%c error=%.9g tolerance=%.9g axisUnit=%s\n",
            session,sweep,static_cast<unsigned long long>(lag.tick),lag.circle+1U,
            lag.bin*width,(lag.bin+1U)*width,unit,static_cast<unsigned>(lag.axis),
            lag.axisAddress?lag.axisAddress:'-',lag.axisError,lag.axisTolerance,lag.rotary?"deg":"mm");
    }
    if(!s.lossSectors&&!s.invalidatedByHistory&&!s.firstLoss.available)return;

    const auto& loss=s.lossMm;
    unsigned dominant=0;
    for(unsigned i=1;i<LossReasonCount;++i)if(loss[i]>loss[dominant])dominant=i;
    if(s.physicalVoltageRule){
        print("event=ORBIT_SWEEP_LOSS session=%llu sweep=%llu gapLowOrContactMm=%.9g qualifiedShortMm=%.9g gapInvalidMm=%.9g historyMm=%.9g reverseMm=%.9g continuityMm=%.9g unobservedMm=%.9g wholeHistoryInvalid=%u historyDiscardedMm=%.9g\n",
            session,sweep,loss[static_cast<unsigned>(LossReason::VoltageNotOpen)],
            loss[static_cast<unsigned>(LossReason::QualifiedShort)],loss[1],loss[0],loss[3],loss[5],loss[6],
            s.invalidatedByHistory?1U:0U,s.historyDiscardedMm);
    }else print("event=ORBIT_SWEEP_LOSS session=%llu sweep=%llu historyMm=%.9g gapInvalidMm=%.9g gapDemandNonpositiveMm=%.9g ofWhichNegativeMm=%.9g ofWhichZeroMm=%.9g reverseMm=%.9g trackingMm=%.9g continuityMm=%.9g unobservedMm=%.9g wholeHistoryInvalid=%u historyDiscardedMm=%.9g\n",
        session,sweep,loss[0],loss[1],loss[2],(std::max)(0.0,loss[2]-s.zeroDemandMm),s.zeroDemandMm,
        loss[3],loss[4],loss[5],loss[6],
        s.invalidatedByHistory?1U:0U,s.historyDiscardedMm);
    if(s.lossSectors){
        char all[128]{},main[128]{};
        SectorRanges(s.lossSectors,s.fullCircle,all);
        SectorRanges(s.reasonSectors[dominant],s.fullCircle,main);
        const auto& m=s.reasonSectors;
        if(s.physicalVoltageRule){
            print("event=ORBIT_SWEEP_SECTORS session=%llu sweep=%llu unit=%s all=%s mainLocal=%s mainRanges=%s history=0x%04X invalid=0x%04X low=0x%04X short=0x%04X reverse=0x%04X continuity=0x%04X unseen=0x%04X\n",
                session,sweep,unit,all,ReasonName(dominant),main,static_cast<unsigned>(m[0]),static_cast<unsigned>(m[1]),
                static_cast<unsigned>(m[static_cast<unsigned>(LossReason::VoltageNotOpen)]),
                static_cast<unsigned>(m[static_cast<unsigned>(LossReason::QualifiedShort)]),
                static_cast<unsigned>(m[3]),static_cast<unsigned>(m[5]),static_cast<unsigned>(m[6]));
        }else print("event=ORBIT_SWEEP_SECTORS session=%llu sweep=%llu unit=%s all=%s mainLocal=%s mainRanges=%s history=0x%04X invalid=0x%04X demand=0x%04X reverse=0x%04X tracking=0x%04X continuity=0x%04X unseen=0x%04X\n",
            session,sweep,s.fullCircle?"DEG_FROM_ENTRY":"PCT_OF_CONTOUR",all,ReasonName(dominant),main,
            static_cast<unsigned>(m[0]),static_cast<unsigned>(m[1]),static_cast<unsigned>(m[2]),
            static_cast<unsigned>(m[3]),static_cast<unsigned>(m[4]),static_cast<unsigned>(m[5]),static_cast<unsigned>(m[6]));
    }
    const auto& f=s.firstLoss;
    if(!f.available)return;
    char reasons[128]{},voltage[32]{},demand[32]{},error[32]{},tolerance[32]{};
    ReasonList(f.reasons,reasons);
    OptionalValue(voltage,f.voltageV,f.gapValid);
    OptionalValue(demand,f.demandMmMin,f.gapValid);
    const bool tracking=f.axis<8U;
    OptionalValue(error,f.axisError,tracking);
    OptionalValue(tolerance,f.axisTolerance,tracking);
    print("event=ORBIT_SWEEP_FIRST session=%llu sweep=%llu tick=%llu circle=%u bin=%u range=%.5f-%.5f unit=%s reasons=%s gapV=%s gapDemandMmMin=%s axisIndex=%d axis=%c error=%s tolerance=%s axisUnit=%s\n",
        session,sweep,static_cast<unsigned long long>(f.tick),f.circle+1U,static_cast<unsigned>(f.bin),
        f.bin*width,(f.bin+1U)*width,unit,reasons,
        voltage,demand,tracking?static_cast<int>(f.axis):-1,tracking&&axisAddress?axisAddress:'-',
        error,tolerance,tracking?(f.rotary?"deg":"mm"):"NA");
}
}
