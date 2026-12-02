#pragma once

#include "AlarmManager.h"
#include "NCFinishPolicy.h"
#include "NCOrbitCompletionPolicy.h"

// Called only after the authoritative decoder rejects. These checks identify
// the failing authored option without relaxing or re-running motion admission.
namespace EDMAdmissionSourceAlarm
{
inline bool ExactUnsignedWord(const NCParsedBlock& parsed,const NCBlock& block,char address,unsigned maximum) noexcept
{
    const double value=block.val(address);
    return std::isfinite(value)&&!std::signbit(value)&&value<=maximum&&std::floor(value)==value&&
        NCMachiningTimePolicy::ExactIntegerLiteral(parsed.expression(address),static_cast<unsigned>(value));
}
inline int Rejected(const NCParsedBlock& parsed,const NCBlock& block,bool physical,int fallback) noexcept
{
    if(!block.hasG||parsed.dependsOnMacroState||parsed.duplicateAddressMask||parsed.gCount!=1||parsed.mCount!=0)
        return AlarmManager::EDM_ADMIT_LITERAL;
    if(block.gCode==76){
        const double p=block.val('P');
        const bool expansionMode=NCG76ExpansionPolicy::Applies(p);
        NCG76ExpansionPolicy::Options expansion{};
        if(expansionMode&&(!NCG76ExpansionPolicy::Resolve(block,expansion)||
           (block.has('I')&&!ExactUnsignedWord(parsed,block,'I',1U))))return AlarmManager::EDM_ADMIT_SOURCE_WORDS;
        const bool hasTaperMode=block.has('I')&&!expansionMode;
        unsigned taper=0U,quadrant=0U;double angle=0.0;
        if(!NCG76TaperPolicy::Resolve(p,physical,hasTaperMode,block.val('I'),block.has('A'),block.val('A'),taper,angle)||
           (hasTaperMode&&!ExactUnsignedWord(parsed,block,'I',1U)))return AlarmManager::EDM_ADMIT_TAPER_OPTION;
        if(!NCG76QuadrantPolicy::Resolve(p,physical,block.has('J'),block.val('J'),quadrant)||
           (block.has('J')&&!ExactUnsignedWord(parsed,block,'J',1234U)))return AlarmManager::EDM_ADMIT_QUADRANT;
        if(NCMachiningTimePolicy::PolygonMode(p)&&(!block.has('Q')||block.val('Q')<3.0||
            !ExactUnsignedWord(parsed,block,'Q',12U)))return AlarmManager::EDM_ADMIT_POLYGON_SIDES;
        if(block.has('L')&&!ExactUnsignedWord(parsed,block,'L',NCOrbitCompletionPolicy::MaximumPasses))
            return AlarmManager::EDM_ADMIT_ORBIT_L;
    }else if(block.has('L')&&NCFinishPolicy::IsProcessCode(block.gCode)){
        const double l=block.val('L');
        if(!std::isfinite(l)||std::signbit(l)||l>NCFinishPolicy::MaximumForcedFlushes||std::floor(l)!=l)
            return AlarmManager::EDM_ADMIT_FINISH_L;
    }
    for(char word : {'D','H'}){
        std::uint64_t us=0U;
        if(block.has(word)&&(!NCMachiningTimePolicy::ParseMinutes(parsed.expression(word),us)||
           !NCMachiningTimePolicy::CanonicalMinutes(block.val(word),us)))return AlarmManager::EDM_ADMIT_TIME_DH;
    }
    for(char word='A';word<='Z';++word)
        if(block.has(word)&&!NCMachiningTimePolicy::AllowedAddress(block.gCode,word,block.val('P')))
            return AlarmManager::EDM_ADMIT_WORD_SCOPE;
    return fallback;
}
}
