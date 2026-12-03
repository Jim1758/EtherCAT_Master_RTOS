#pragma once

#include "G80MeasureTypes.h"
#include "NCArcPlane.h"
#include <cmath>

namespace G80Measure
{
enum class QualityStatus : unsigned { NotRequested, Passed, Outside, Invalid };

struct Quality
{
    QualityStatus status = QualityStatus::NotRequested;
    double differenceU = 0.0, differenceV = 0.0, limit = 0.0;
};

inline Quality CheckQuality(const G80Groove::Options& groove, double grooveWidth,
    const Options& options, const Result& measured) noexcept
{
    Quality quality{};
    quality.limit = groove.enabled ? groove.tolerance : options.tolerance;
    if (quality.limit == 0.0) return quality;
    quality.status = QualityStatus::Invalid;
    if (!(quality.limit > 0.0) || !std::isfinite(quality.limit)) return quality;
    if (groove.enabled) {
        if (!(grooveWidth > 0.0) || !(groove.nominalWidth > 0.0)) return quality;
        quality.differenceU = grooveWidth - groove.nominalWidth;
    } else {
        if (!measured.valid || measured.kind != options.kind) return quality;
        if (options.kind == Kind::ElectrodeRemeasure) {
            if (!options.electrodeBaselineValid || (measured.toolMask & 4U) == 0U) return quality;
            quality.differenceU = measured.electrodeDeltaZ;
        } else {
            double nominal = options.nominalU;
            if (options.kind == Kind::Boss) {
                NCArcPlaneAxes axes{};
                if (!TryGetNCArcPlaneAxes(static_cast<int>(options.plane), axes) ||
                    (options.axis != axes.u && options.axis != axes.v)) return quality;
                if (options.axis == axes.v) nominal = options.nominalV;
            }
            if (!(measured.sizeU > 0.0) || !(nominal > 0.0)) return quality;
            quality.differenceU = measured.sizeU - nominal;
            if (options.kind == Kind::Hole || options.kind == Kind::Outside || options.kind == Kind::TwoHole) {
                if (!(measured.sizeV > 0.0) || !(options.nominalV > 0.0)) return quality;
                quality.differenceV = measured.sizeV - options.nominalV;
            }
        }
    }
    if (!std::isfinite(quality.differenceU) || !std::isfinite(quality.differenceV)) return quality;
    quality.status = std::fabs(quality.differenceU) <= quality.limit &&
        std::fabs(quality.differenceV) <= quality.limit ? QualityStatus::Passed : QualityStatus::Outside;
    return quality;
}
}
