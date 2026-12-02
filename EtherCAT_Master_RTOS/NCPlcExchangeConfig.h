// Boot-only parser. Missing configuration enables only actually mapped digital I/O.
#pragma once
#include "NCPlcExchange.h"
#include <cerrno>
#include <fstream>
#include <string>

namespace NCPlcConfig {
inline std::string Trim(const std::string& text) {
    const auto first=text.find_first_not_of(" \t\r\n");
    if(first==std::string::npos) return {};
    return text.substr(first,text.find_last_not_of(" \t\r\n")-first+1);
}
inline bool Number(const std::string& text,unsigned& n) noexcept {
    n=0;
    if(text.empty()) return false;
    for(char c:text) {
        if(c<'0'||c>'9') return false;
        n=n*10+static_cast<unsigned>(c-'0');
        if(n>=1000) return false;
    }
    return true;
}
inline bool Load(const std::string& path,NCPlcPolicy& policy,unsigned& lineNo) {
    lineNo=0;
    errno=0;
    std::ifstream file(path);
    if(!file.is_open()) return errno==ENOENT;
    std::string line;
    bool section=false;
    unsigned keys=0;
    while(std::getline(file,line)) {
        ++lineNo;
        if(lineNo==1 && line.compare(0,3,"\xEF\xBB\xBF")==0) line.erase(0,3);
        const auto comment=line.find_first_of(";#");
        line=Trim(line.substr(0,comment));
        if(line.empty()) continue;
        if(line=="[NCPLC]") {
            if(section) return false;
            section=true;
            continue;
        }
        const auto equal=line.find('=');
        if(!section || equal==std::string::npos) return false;
        const auto key=Trim(line.substr(0,equal));
        const auto list=Trim(line.substr(equal+1));
        NCPlcBank bank=NCPlcBank::R;
        unsigned access=0, mask=0;
        if(key=="RRead") {access=NCPlcPolicy::Read;mask=1;}
        else if(key=="RWrite") {access=NCPlcPolicy::Write;mask=2;}
        else if(key=="DRRead") {bank=NCPlcBank::DR;access=NCPlcPolicy::Read;mask=4;}
        else if(key=="DRWrite") {bank=NCPlcBank::DR;access=NCPlcPolicy::Write;mask=8;}
        else return false;
        if(keys & mask) return false;
        keys|=mask;
        if(list.empty()) continue;
        std::size_t start=0;
        while(start<=list.size()) {
            const auto comma=list.find(',',start);
            const auto range=Trim(list.substr(start,comma==std::string::npos ? std::string::npos : comma-start));
            const auto dash=range.find('-');
            unsigned first=0,last=0;
            if(!Number(Trim(range.substr(0,dash)),first)) return false;
            if(dash==std::string::npos) last=first;
            else if(!Number(Trim(range.substr(dash+1)),last) || last<first) return false;
            for(unsigned index=first;index<=last;++index) {
                const NCPlcAddress a{bank,static_cast<std::uint16_t>(index)};
                auto& flags=policy.flags[static_cast<unsigned>(bank)][index];
                if(access==NCPlcPolicy::Write && (NCPlcPolicy::Reserved(a) || (flags&NCPlcPolicy::Physical)))
                    return false;
                flags|=static_cast<unsigned char>(access);
            }
            if(comma==std::string::npos) break;
            start=comma+1;
        }
    }
    return section && !file.bad();
}
}
