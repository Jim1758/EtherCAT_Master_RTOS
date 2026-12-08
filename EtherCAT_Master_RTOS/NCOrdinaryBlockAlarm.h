#pragma once
#include "AlarmManager.h"
#include "NC_Types.h"
#include "NCTranslationSnapshot.h"
#include <cmath>

// These checks run in the ordinary NC parser. An alternate producer (EDM or
// auxiliary interpolation) must have rejected the row before reporting them.
namespace NCOrdinaryBlockAlarm
{
inline int Feed(const NCBlock& b, int units, bool allowMissing) noexcept
{
    if (!b.has('F')) return allowMissing ? 0 : AlarmManager::NC_FEED_MISSING;
    const double value = NCTranslationLengthToMM(b.val('F'), units);
    if (!std::isfinite(value)) return AlarmManager::NC_FEED_NOT_FINITE;
    if (value <= 0.0) return AlarmManager::NC_FEED_NONPOSITIVE;
    return value > 100.0 ? AlarmManager::NC_FEED_OVER_100 : 0;
}

inline int Line(const NCBlock& b, bool allowMissing, int units, bool polar, int plane) noexcept
{
    NCArcPlaneAxes basis{};
    if (!TryGetNCArcPlaneAxes(plane, basis)) return AlarmManager::NC_FEED_PLANE_INVALID;
    if (plane != 17 && b.has('Q')) return AlarmManager::NC_LINE_Q_PLANE;
    if (units != 20 && units != 21) return AlarmManager::NC_FEED_UNITS_INVALID;
    if (b.isEmpty || b.isGoto || !b.hasG || b.gCode != 1 || b.gCount != 1 ||
        b.gCodes[0] != 1 || b.mCount) return AlarmManager::NC_BLOCK_MIXED_MOTION;
    if (const int alarm = Feed(b, units, allowMissing)) return alarm;
    if (!(b.has('X') || b.has('Y') || b.has('Z'))) return AlarmManager::NC_LINE_NO_ENDPOINT;
    for (char address = 'A'; address <= 'Z'; ++address) {
        if (!b.has(address)) continue;
        const bool axis = address == 'X' || address == 'Y' || address == 'Z';
        if (!axis && address != 'N' && address != 'F' && address != 'Q')
            return AlarmManager::NC_LINE_WORD_INVALID;
        if (!std::isfinite(b.val(address))) return AlarmManager::NC_WORD_NOT_FINITE;
        if (axis && (!polar || address != basis.vAddress) &&
            !std::isfinite(NCTranslationLengthToMM(b.val(address), units))) return AlarmManager::NC_LENGTH_CONVERSION_RANGE;
    }
    if (polar && b.has(basis.uAddress) && b.val(basis.uAddress) < 0.0)
        return AlarmManager::NC_POLAR_NEGATIVE_RADIUS;
    if (b.has('Q')) {
        if (!b.has('X') || !b.has('Y') || b.has('Z')) return AlarmManager::NC_LINE_Q_AXES;
        const double q = NCTranslationLengthToMM(b.val('Q'), units);
        if (!std::isfinite(q) || q < 0.0001 || q > 1.0) return AlarmManager::NC_LINE_Q_RANGE;
    }
    return 0;
}

inline int Arc(const NCBlock& b, bool allowMissing, int units, bool polar, int plane,
    bool allowPolarR, bool allowSparsePolarR, bool allowHelix = false) noexcept
{
    NCArcPlaneAxes axes{};
    if (!TryGetNCArcPlaneAxes(plane, axes)) return AlarmManager::NC_FEED_PLANE_INVALID;
    if (plane != 17 && b.has('P')) return AlarmManager::NC_ARC_P_NOT_G17;
    const char normal = "XYZ"[axes.normal];
    const bool allowNormal = allowHelix && !polar && !b.has('P');
    if (units != 20 && units != 21) return AlarmManager::NC_FEED_UNITS_INVALID;
    if (b.isEmpty || b.isGoto || !b.hasG || (b.gCode != 2 && b.gCode != 3) ||
        b.gCount != 1 || b.gCodes[0] != b.gCode || b.mCount) return AlarmManager::NC_BLOCK_MIXED_MOTION;
    if (const int alarm = Feed(b, units, allowMissing)) return alarm;
    if (b.has('R')) {
        if (b.has('I') || b.has('J') || b.has('K')) return AlarmManager::NC_ARC_R_AND_CENTER;
        if (b.has('P')) return AlarmManager::NC_ARC_R_WITH_P;
        const bool u = b.has(axes.uAddress), v = b.has(axes.vAddress);
        if (!u && !v) return AlarmManager::NC_ARC_R_NO_ENDPOINT;
        if (b.val('R') == 0.0) return AlarmManager::NC_ARC_R_ZERO;
        if (polar && (!allowPolarR || (!(u && v) && !allowSparsePolarR)))
            return AlarmManager::NC_ARC_POLAR_R_NOTATION;
    } else if (!b.has(axes.uCenter) && !b.has(axes.vCenter)) {
        if (b.has('I') || b.has('J') || b.has('K')) return AlarmManager::NC_ARC_WORD_INVALID;
        return AlarmManager::NC_ARC_CENTER_MISSING;
    }
    for (char address = 'A'; address <= 'Z'; ++address) {
        if (!b.has(address)) continue;
        if (address != 'N' && address != 'F' && address != axes.uAddress && address != axes.vAddress &&
            address != axes.uCenter && address != axes.vCenter && address != 'P' && address != 'R' &&
            !(allowNormal && address == normal))
            return AlarmManager::NC_ARC_WORD_INVALID;
        if (!std::isfinite(b.val(address))) return AlarmManager::NC_WORD_NOT_FINITE;
        if ((address == axes.uAddress || (!polar && address == axes.vAddress) ||
            address == axes.uCenter || address == axes.vCenter || address == 'R' || address == normal) &&
            !std::isfinite(NCTranslationLengthToMM(b.val(address), units))) return AlarmManager::NC_LENGTH_CONVERSION_RANGE;
    }
    if (polar && b.has(axes.uAddress) && b.val(axes.uAddress) < 0.0)
        return AlarmManager::NC_POLAR_NEGATIVE_RADIUS;
    if (b.has('P') && b.val('P') != 1.0) return AlarmManager::NC_ARC_P_VALUE;
    return 0;
}
}
