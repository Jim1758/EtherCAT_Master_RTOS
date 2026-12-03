#pragma once

#include "NCG80GrooveCall.h"
#include "NCG80MeasureCall.h"
#include "G213Types.h"

namespace NCG80Direct
{
constexpr bool IsCode(int code) noexcept
{
    return code >= 200 && code <= 213;
}

inline bool Contains(const NCBlock& block) noexcept
{
    if(block.hasG&&IsCode(block.gCode))return true;
    for(int i=0;i<block.gCount&&i<NC_MAX_G_CODES_PER_BLOCK;++i)
        if(IsCode(block.gCodes[i]))return true;
    return false;
}

inline bool ReadPositive(const NCBlock& block, char word, double& value) noexcept
{
    if (!block.has(word)) return true;
    value = block.val(word);
    return std::isfinite(value) && value > 0.0;
}

inline bool DecodeSpark(const NCBlock& block, NCG80::Program& program, G213::Options& options) noexcept
{
    program = {};
    options = {};
    if (block.isEmpty || block.isBlockSkip || block.isGoto || !block.hasG || block.gCount != 1 ||
        block.gCodes[0] != 213 || block.gCode != 213 || block.mCount) return false;
    for (char word = 'A'; word <= 'Z'; ++word)
        if (block.has(word) && (!std::strchr("FGNQXYZ", word) || !std::isfinite(block.val(word)))) return false;
    const double q = block.has('Q') ? block.val('Q') : 0.0;
    if (q != 0.0 && q != 1.0) return false;
    NCG80::Program motion{};
    if (!ReadPositive(block, 'F', motion.feedPercent) || motion.feedPercent > 100.0) return false;
    G213::Options spark{};
    constexpr char axes[] = "XYZ";
    for (unsigned i = 0U; i < 3U; ++i) {
        if (!block.has(axes[i])) continue;
        const double sign = block.val(axes[i]);
        if (motion.authoredMask || (sign != -1.0 && sign != 1.0)) return false;
        motion.authoredMask = motion.presentMask = 1U << i;
        motion.direction[i] = sign;
        spark.axis = i;
        spark.sign = static_cast<int>(sign);
    }
    if (!motion.authoredMask) return false;
    motion.simulation = q == 1.0;
    motion.p = 1U; // Native machine axes.
    spark.enabled = true;
    program = motion;
    options = spark;
    return true;
}

inline bool ReadXY(const NCBlock& block, char x, char y, G80Measure::Point& location) noexcept
{
    if (!block.has(x) || !block.has(y)) return false;
    location[0] = block.val(x);
    location[1] = block.val(y);
    return std::isfinite(location[0]) && std::isfinite(location[1]);
}

inline bool DecodeWorkpieceCheck(const NCBlock& block, NCG80::Program& program,
    G80Measure::Options& measure) noexcept
{
    using G80Measure::Kind;
    const bool twoHoles = block.gCode == 210;
    const char* accepted = twoHoles ? "ADEFGJNQRSTUVXY" : "ADEFGIJNQRTUVXY";
    for (char word = 'A'; word <= 'Z'; ++word)
        if (block.has(word) && (!std::strchr(accepted, word) || !std::isfinite(block.val(word)))) return false;

    G80Measure::Options options{};
    NCG80::Program edge{};
    const double action = block.has('A') ? block.val('A') : G80::MeasureOnly;
    const bool write = action == G80::SetOriginValue;
    const double q = block.has('Q') ? block.val('Q') : 0.0;
    if ((action != G80::MeasureOnly && !(write && twoHoles)) || (q != 0.0 && q != 1.0) || (q == 1.0 && write) ||
        !block.has('R') || !ReadPositive(block, 'R', options.nominalU) ||
        !ReadPositive(block, 'E', options.tool.slowAllowance) || !ReadPositive(block, 'F', edge.feedPercent) ||
        !ReadPositive(block, 'T', options.tool.ballDiameter)) return false;

    options.nominalV = options.nominalU;
    if (twoHoles) {
        if (!ReadXY(block, 'X', 'Y', options.second) || !block.has('D') ||
            !ReadPositive(block, 'D', options.tool.depth) || !ReadPositive(block, 'J', options.nominalV) ||
            !ReadPositive(block, 'V', options.tolerance) || block.has('U') != write) return false;
        options.kind = Kind::TwoHole;
        if (block.has('S')) options.nominalAngle = block.val('S');
        if (std::fabs(options.nominalAngle) > 180.0) return false;
        if (write) {
            const double row = block.val('U');
            if (row < 1.0 || row > 100.0 || std::floor(row) != row) return false;
            options.destination = static_cast<unsigned>(row);
        }
    } else {
        if (!ReadXY(block, 'X', 'Y', options.heightSites[0]) ||
            !ReadPositive(block, 'D', options.nominalV)) return false;
        options.kind = Kind::Height;
        options.siteCount = 2U;
        if (block.has('I') || block.has('J')) {
            if (!ReadXY(block, 'I', 'J', options.heightSites[1])) return false;
            ++options.siteCount;
        }
        if (block.has('U') || block.has('V')) {
            if (options.siteCount != 3U || !ReadXY(block, 'U', 'V', options.heightSites[2])) return false;
            ++options.siteCount;
        }
    }
    options.action = static_cast<int>(action);
    options.tool.mechanical = true;
    edge.simulation = q == 1.0;
    edge.p = edge.k = 1U;
    edge.a = options.action;
    edge.authoredMask = edge.presentMask = twoHoles ? 3U : 4U;
    program = edge;
    measure = options;
    return true;
}

inline bool DecodeElectrodeCheck(NCBlock& arguments, NCG80::Program& program,
    G80Measure::Options& measure) noexcept
{
    if (!arguments.has('U') || (arguments.has('A') && arguments.val('A') != G80::MeasureOnly) ||
        (arguments.has('L') && arguments.val('L') != 9.0)) return false;
    const double row = arguments.val('U');
    double tolerance = 0.0;
    if (!(row >= 1.0 && row <= 100.0) || std::floor(row) != row ||
        !ReadPositive(arguments, 'V', tolerance)) return false;
    arguments.hasParam['U' - 'A'] = arguments.hasParam['V' - 'A'] = false;
    arguments.hasParam['L' - 'A'] = true;
    arguments.param['L' - 'A'] = 9.0;
    arguments.param['P' - 'A'] = 5009.0;
    if (!NCG80Measure::DecodeCall(arguments, program, measure)) return false;
    measure.kind = G80Measure::Kind::ElectrodeRemeasure;
    measure.destination = static_cast<unsigned>(row);
    measure.tolerance = tolerance;
    return true;
}

inline bool Decode(const NCBlock& block, NCG80::Program& program,
    G80Groove::Options& groove, G80Measure::Options& measure) noexcept
{
    program={};groove={};measure={};
    if(block.isEmpty||block.isBlockSkip||block.isGoto||!block.hasG||block.gCount!=1||
        block.mCount!=0||!IsCode(block.gCode)||block.gCode==213||block.gCodes[0]!=block.gCode||block.has('P'))return false;
    if (block.gCode == 210 || block.gCode == 211) return DecodeWorkpieceCheck(block, program, measure);

    // Normalize for the shared argument decoders; this copy never enters NC dispatch.
    NCBlock arguments=block;
    const int cycle=5000+block.gCode-200;
    arguments.gCode=arguments.gCodes[0]=65;
    arguments.hasParam['P'-'A']=true;
    arguments.param['P'-'A']=static_cast<double>(cycle);
    if (block.gCode == 212) return DecodeElectrodeCheck(arguments, program, measure);

    double tolerance = 0.0;
    if (block.gCode <= 205) {
        // Preserve G200 L1, inherited from the previous G65 call convention.
        const char limitWord = block.gCode == 200 ? 'S' : 'L';
        if (block.has(limitWord)) {
            if (!block.has('R') || !(block.val('R') > 0.0) || !ReadPositive(block, limitWord, tolerance) ||
                (block.has('Q') && block.val('Q') == 1.0 && block.has('A') && block.val('A') != G80::MeasureOnly))
                return false;
            arguments.hasParam[limitWord - 'A'] = false;
        }
    }
    const bool valid = cycle==5000 ? NCG80Groove::DecodeCall(arguments,program,groove) :
        NCG80Measure::DecodeCall(arguments,program,measure);
    if (!valid) return false;
    if (cycle == 5000) groove.tolerance = tolerance;
    else measure.tolerance = tolerance;
    return true;
}
}
