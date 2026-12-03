#pragma once

#include "G213Types.h"
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <string>

namespace G213
{
inline void SimulationProfile(Options& options) noexcept
{
    options.seekSpeed = 0.10;
    options.jogSpeed = 0.20;
    options.mpgStepLimit = 0.02;
    options.seekDistance = 0.6;
    options.followDistance = 0.15;
    options.retreatDistance = 0.2;
    options.targetV = 70.0;
    options.engageMinV = 45.0;
    options.engageMaxV = 90.0;
    options.stableBandV = 5.0;
    options.shortV = 10.0;
    options.positiveGain = 0.008;
    options.negativeGain = 0.012;
    options.engageSamples = 8U;
    options.stableSamples = 40U;
    options.powerWaitTicks = 8000U;
    options.seekTicks = 40000U;
    options.lossTicks = 800U;
    options.totalTicks = 240000U;
}

inline bool LoadPhysicalProfile(const std::string& filename, Options& options)
{
    std::ifstream file(filename);
    if (!file) return false;
    double enabled = 0.0, engage = 0.0, stable = 0.0, powerMs = 0.0,
        seekMs = 0.0, lossMs = 0.0, sessionMs = 0.0, filterMs = 0.0;
    struct Entry { const char* name; double* value; bool seen; };
    Entry entries[] = {
        {"EnablePhysical",&enabled,false},{"SeekMmPerSec",&options.seekSpeed,false},
        {"JogMmPerSec",&options.jogSpeed,false},{"MpgMaxStepMm",&options.mpgStepLimit,false},
        {"SeekMm",&options.seekDistance,false},{"FollowMm",&options.followDistance,false},
        {"RetractMm",&options.retreatDistance,false},{"TargetV",&options.targetV,false},
        {"EngageMinV",&options.engageMinV,false},{"EngageMaxV",&options.engageMaxV,false},
        {"StableBandV",&options.stableBandV,false},{"ShortV",&options.shortV,false},
        {"PositiveGain",&options.positiveGain,false},{"NegativeGain",&options.negativeGain,false},
        {"EngageSamples",&engage,false},{"StableSamples",&stable,false},
        {"PowerTimeoutMs",&powerMs,false},{"SeekTimeoutMs",&seekMs,false},
        {"GapLossTimeoutMs",&lossMs,false},{"SessionTimeoutMs",&sessionMs,false},
        {"VoltageFilterMs",&filterMs,false}
    };
    std::string line;
    while (std::getline(file,line)) {
        const auto marker = line.find_first_of(";#");
        if (marker != std::string::npos) line.resize(marker);
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        const auto delimiter = line.find('=');
        if (delimiter == std::string::npos) return false;
        std::istringstream keyStream(line.substr(0,delimiter)), valueStream(line.substr(delimiter+1U));
        valueStream.imbue(std::locale::classic());
        std::string key, extra;
        double value = 0.0;
        if (!(keyStream >> key) || (keyStream >> extra) || !(valueStream >> value) ||
            (valueStream >> extra) || !std::isfinite(value)) return false;
        Entry* match = nullptr;
        for (auto& entry : entries) if (key == entry.name) {match = &entry;break;}
        if (!match || match->seen) return false;
        match->seen = true;
        *match->value = value;
    }
    if (!file.eof() || enabled != 1.0) return false;
    for (const auto& entry : entries) if (!entry.seen) return false;
    const auto count = [](double value, unsigned& out) noexcept {
        if (value < 1.0 || value > 2400000.0 || std::floor(value) != value) return false;
        out = static_cast<unsigned>(value);
        return true;
    };
    return count(engage,options.engageSamples) && count(stable,options.stableSamples) &&
        count(powerMs*4.0,options.powerWaitTicks) && count(seekMs*4.0,options.seekTicks) &&
        count(lossMs*4.0,options.lossTicks) && count(sessionMs*4.0,options.totalTicks) &&
        count(filterMs*4.0,options.voltageFilterTicks);
}
}
