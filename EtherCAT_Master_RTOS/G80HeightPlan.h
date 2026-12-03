#pragma once

#include "G80MeasureGeometry.h"

namespace G80Measure
{
inline bool BuildHeightPlan(const G80::Request& request, const NCTranslationSnapshot&,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    plan.Clear();
    const auto& options = request.measure;
    const auto& start = request.startMCS;
    const auto& tool = options.tool;
    constexpr Point down{0.0, 0.0, -1.0};
    const double radius = 0.5 * tool.ballDiameter;
    if (options.kind != Kind::Height || tool.toolMode != G80Groove::Ball ||
        !Geometry::Finite(start) || !std::isfinite(radius) || radius <= 0.0 ||
        !std::isfinite(tool.slowAllowance) || tool.slowAllowance <= 0.0 ||
        options.siteCount < 2U || options.siteCount > 4U ||
        hitCount > options.siteCount || (hitCount != 0U && !hits)) return false;

    std::array<Point, 4> sites{};
    sites[0] = start;
    for (unsigned i = 1; i < options.siteCount; ++i) {
        const auto& location = options.heightSites[i - 1U];
        if (!std::isfinite(location[0]) || !std::isfinite(location[1])) return false;
        sites[i] = start;
        sites[i][0] = location[0];
        sites[i][1] = location[1];
        for (unsigned previous = 0; previous < i; ++previous)
            if (sites[i] == sites[previous]) return false;
    }

    // Keeping every crossover at the taught clearance makes the route
    // independent of earlier readings. Each site is entered and left in Z.
    for (unsigned i = 0; i < options.siteCount; ++i) {
        const double depth = i == 0U ? options.nominalU : options.nominalV;
        if (!std::isfinite(depth) || depth <= radius) return false;
        auto contact = sites[i];
        contact[2] -= depth - radius;
        auto entry = contact;
        entry[2] = (std::min)(start[2], contact[2] + tool.slowAllowance);
        if (!Geometry::Finite(contact) || entry[2] <= contact[2] ||
            !plan.Move(sites[i]) || !plan.Probe(entry, down, contact) ||
            !plan.Move(sites[i])) return false;
    }
    if (!plan.Move(start)) return false;
    if (hitCount != options.siteCount) return true;

    Result result{};
    for (unsigned i = 0; i < options.siteCount; ++i) {
        if (!Geometry::Finite(hits[i]) || hits[i][2] >= start[2]) return false;
        result.heights[i] = hits[i][2] - radius;
        if (!std::isfinite(result.heights[i])) return false;
    }
    const auto bounds = std::minmax_element(result.heights.begin(), result.heights.begin() + options.siteCount);
    result.sizeU = result.heights[0] - result.heights[1];
    result.sizeV = *bounds.second - *bounds.first;
    if (!std::isfinite(result.sizeU) || !std::isfinite(result.sizeV)) return false;

    result.centerMCS = hits[0];
    result.centerMCS[2] = result.heights[0];
    result.auxiliaryMCS = hits[1];
    result.auxiliaryMCS[2] = result.heights[1];
    result.parkMCS = start;
    result.heightCount = result.touchCount = options.siteCount;
    result.mask = 4U;
    result.kind = Kind::Height;
    result.virtualCenter = true;
    result.valid = true;
    plan.result = result;
    return true;
}
}
