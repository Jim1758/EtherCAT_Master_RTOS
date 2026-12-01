#pragma once
#include "AlarmManager.h"
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>

// EDM382/384: boot-only opt-in for physical GAP coordinated line motion while the
// generator is controlled externally. This grants no discharge-output authority.
namespace EDM382
{
// FileMissing means the optional file was absent. The remaining nonzero
// values are immutable diagnostic codes for errors witnessed by the loader.
enum class FileFault : std::uint16_t {
    None = 0, FileMissing = 1,
    Open = AlarmManager::MAN_CFG_OPEN,
    Read = AlarmManager::MAN_CFG_READ,
    FileSize = AlarmManager::MAN_CFG_FILE_SIZE,
    LineCount = AlarmManager::MAN_CFG_LINE_COUNT,
    LineLength = AlarmManager::MAN_CFG_LINE_LENGTH,
    Format = AlarmManager::MAN_CFG_FORMAT,
    Unknown = AlarmManager::MAN_CFG_UNKNOWN,
    MissingSchema = AlarmManager::MAN_CFG_MISSING_SCHEMA,
    DuplicateSchema = AlarmManager::MAN_CFG_DUPLICATE_SCHEMA,
    NumberSchema = AlarmManager::MAN_CFG_NUMBER_SCHEMA,
    IntegerSchema = AlarmManager::MAN_CFG_INTEGER_SCHEMA,
    MissingEnabled = AlarmManager::MAN_CFG_MISSING_ENABLED,
    DuplicateEnabled = AlarmManager::MAN_CFG_DUPLICATE_ENABLED,
    NumberEnabled = AlarmManager::MAN_CFG_NUMBER_ENABLED,
    IntegerEnabled = AlarmManager::MAN_CFG_INTEGER_ENABLED,
    MissingPower = AlarmManager::MAN_CFG_MISSING_POWER,
    DuplicatePower = AlarmManager::MAN_CFG_DUPLICATE_POWER,
    NumberPower = AlarmManager::MAN_CFG_NUMBER_POWER,
    IntegerPower = AlarmManager::MAN_CFG_INTEGER_POWER,
    MissingEcode = AlarmManager::MAN_CFG_MISSING_ECODE,
    DuplicateEcode = AlarmManager::MAN_CFG_DUPLICATE_ECODE,
    NumberEcode = AlarmManager::MAN_CFG_NUMBER_ECODE,
    IntegerEcode = AlarmManager::MAN_CFG_INTEGER_ECODE,
    Schema = AlarmManager::MAN_CFG_SCHEMA,
    Enabled = AlarmManager::MAN_CFG_ENABLED,
    Power = AlarmManager::MAN_CFG_POWER,
    Ecode = AlarmManager::MAN_CFG_ECODE,
    Ack = AlarmManager::MAN_CFG_ACK,
    Exception = AlarmManager::MAN_CFG_EXCEPTION,
};
struct Config
{
    bool enabled=false,manualExternalPower=false,configurationInvalid=false;
    std::uint32_t requiredECode=210U;
    FileFault fileFault=FileFault::None;
};
inline int FileAlarm(const Config& c,int fallback) noexcept
{
    return c.configurationInvalid && c.fileFault != FileFault::None && c.fileFault != FileFault::FileMissing ?
        static_cast<int>(c.fileFault) : fallback;
}
inline bool Valid(const Config& c) noexcept
{
    return !c.configurationInvalid&&(!c.enabled||c.manualExternalPower)&&c.requiredECode==210U;
}
inline bool AssertionReady(const Config& c,std::uint32_t selectedECode,unsigned axisMask) noexcept
{
    return c.enabled&&c.manualExternalPower&&Valid(c)&&selectedECode==c.requiredECode&&(axisMask&7U)==7U&&(axisMask&~0x3fU)==0U;
}
inline Config& BootStorage() noexcept { static Config value{};return value; }
inline const Config& Current() noexcept { return BootStorage(); }
inline bool SelectedOrInvalid() noexcept { return Current().enabled||Current().configurationInvalid; }
inline bool InstallBeforeStart(const Config& value) noexcept
{
    static bool attempted=false;
    if(attempted)return false;
    attempted=true;
    if(!Valid(value)){BootStorage()=value;BootStorage().enabled=false;BootStorage().configurationInvalid=true;return false;}
    BootStorage()=value;return true;
}
inline std::string Trim(const std::string& value)
{
    const auto first=value.find_first_not_of(" \t\r\n");
    if(first==std::string::npos)return std::string{};
    return value.substr(first,value.find_last_not_of(" \t\r\n")-first+1U);
}
inline bool Number(const std::string& token,double& output)
{
    std::istringstream stream(token);stream.imbue(std::locale::classic());
    double value=0.0;stream>>std::noskipws>>value;
    if(!stream||!stream.eof()||!std::isfinite(value))return false;
    output=value;return true;
}
inline bool LoadFile(const char* path,Config& output,std::string& error,FileFault* fault=nullptr)
{
    output=Config{};error="FILE_OPEN";
    if(fault)*fault=FileFault::None;
    const auto fail=[fault,&error](FileFault code,const std::string& message) {
        if(fault)*fault=code;
        error=message;
        return false;
    };
    errno=0;std::ifstream file(path,std::ios::binary);
    if(!file) {
        const bool missing=errno==ENOENT;
        return fail(missing?FileFault::FileMissing:FileFault::Open,missing?"FILE_MISSING":"FILE_OPEN");
    }
    Config candidate{};
    const char* keys[]={"SchemaVersion","Enabled","ManualExternalPower","RequiredECode"};
    const FileFault number[4]={FileFault::NumberSchema,FileFault::NumberEnabled,FileFault::NumberPower,FileFault::NumberEcode};
    const FileFault integer[4]={FileFault::IntegerSchema,FileFault::IntegerEnabled,FileFault::IntegerPower,FileFault::IntegerEcode};
    const FileFault missing[4]={FileFault::MissingSchema,FileFault::MissingEnabled,FileFault::MissingPower,FileFault::MissingEcode};
    const FileFault duplicate[4]={FileFault::DuplicateSchema,FileFault::DuplicateEnabled,FileFault::DuplicatePower,FileFault::DuplicateEcode};
    bool seen[4]{};std::size_t bytes=0,lines=0;std::string line;
    while(std::getline(file,line)){
        bytes+=line.size()+1U;
        if(bytes>4096U)return fail(FileFault::FileSize,"SIZE");
        if(++lines>64U)return fail(FileFault::LineCount,"SIZE");
        if(line.size()>256U)return fail(FileFault::LineLength,"SIZE");
        if(lines==1U&&line.size()>=3U&&static_cast<unsigned char>(line[0])==0xefU&&
           static_cast<unsigned char>(line[1])==0xbbU&&static_cast<unsigned char>(line[2])==0xbfU)line.erase(0,3);
        const auto text=Trim(line);if(text.empty()||text[0]=='#'||text.compare(0,2,"//")==0)continue;
        const auto equal=text.find('=');if(equal==std::string::npos)return fail(FileFault::Format,"FORMAT");
        const auto key=Trim(text.substr(0,equal)),token=Trim(text.substr(equal+1U));
        unsigned field=4U;for(unsigned i=0;i<4U;++i)if(key==keys[i]){field=i;break;}
        if(field==4U)return fail(FileFault::Unknown,"UNKNOWN_KEY:"+key);
        if(seen[field])return fail(duplicate[field],"DUPLICATE_KEY:"+key);
        seen[field]=true;
        double value=0.0;if(!Number(token,value))return fail(number[field],"NUMBER:"+key);
        {
            if(value<0.0||value>1000.0||std::floor(value)!=value)return fail(integer[field],"INTEGER:"+key);
        }
        switch(field){
        case 0:if(value!=1.0)return fail(FileFault::Schema,"SCHEMA");break;
        case 1:if(value>1.0)return fail(FileFault::Enabled,"ENABLED");candidate.enabled=value==1.0;break;
        case 2:if(value>1.0)return fail(FileFault::Power,"MANUAL_EXTERNAL_POWER");candidate.manualExternalPower=value==1.0;break;
        case 3:candidate.requiredECode=static_cast<std::uint32_t>(value);break;
        }
    }
    if(file.bad())return fail(FileFault::Read,"FILE_READ");
    for(unsigned i=0;i<4U;++i)if(!seen[i])return fail(missing[i],std::string("MISSING_KEY:")+keys[i]);
    if(!Valid(candidate)) {
        const FileFault why=candidate.requiredECode!=210U ? FileFault::Ecode :
            (candidate.enabled&&!candidate.manualExternalPower ? FileFault::Ack : FileFault::None);
        return fail(why,"RANGE_OR_ACKNOWLEDGEMENT");
    }
    output=candidate;error.clear();return true;
}
}
