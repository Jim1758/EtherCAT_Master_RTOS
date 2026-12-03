#pragma once

#include "G80MeasureGeometry.h"

namespace G80Measure
{
inline bool BuildTwoHolePlan(const G80::Request& request, const NCTranslationSnapshot&,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    constexpr std::size_t contactsPerHole = 3U;
    constexpr std::size_t totalContacts = 2U * contactsPerHole;
    const auto& options = request.measure;
    const auto& tool = options.tool;
    const double ball = tool.ballDiameter;
    const double diameters[] = {options.nominalU, options.nominalV};
    const double nominalSpan = std::hypot(options.second[0] - request.startMCS[0],
        options.second[1] - request.startMCS[1]);
    plan.Clear();
    if (options.kind != Kind::TwoHole || options.plane != 17U || tool.toolMode != G80Groove::Ball ||
        tool.sameSide || !Geometry::Finite(request.startMCS) || !Geometry::Finite(options.second) ||
        !std::isfinite(ball) || !(ball > 0.0) || !std::isfinite(tool.depth) || !(tool.depth > 0.0) ||
        !std::isfinite(tool.slowAllowance) || !(tool.slowAllowance > 0.0) ||
        !std::isfinite(diameters[0]) || !(diameters[0] > ball) ||
        !std::isfinite(diameters[1]) || !(diameters[1] > ball) ||
        !std::isfinite(nominalSpan) || !(nominalSpan > 0.5 * diameters[0] + 0.5 * diameters[1]) ||
        hitCount > totalContacts || (hitCount != 0U && !hits)) return false;

    const Point xAxis{1.0, 0.0, 0.0}, yAxis{0.0, 1.0, 0.0};
    Point clearance = request.startMCS;
    Point centers[2]{};
    double measuredDiameters[2]{};
    for (std::size_t hole = 0U; hole < 2U; ++hole) {
        if (hole == 1U) {
            clearance[0] = options.second[0];
            clearance[1] = options.second[1];
        }
        auto seed = clearance;
        seed[2] -= tool.depth;
        const double reach = (diameters[hole] - ball) * 0.5;
        if (!Geometry::Finite(seed) || !plan.Move(clearance) || !plan.Move(seed)) return false;

        double contactX[contactsPerHole]{}, contactY[contactsPerHole]{};
        for (std::size_t ray = 0U; ray < contactsPerHole; ++ray) {
            constexpr double angleIncrement = 120.0;
            const auto direction = Geometry::PlanarDirection(xAxis, yAxis,
                static_cast<double>(ray) * angleIncrement);
            const auto contact = Geometry::Shift(seed, direction, reach);
            const auto approach = Geometry::Shift(seed, direction, (std::max)(0.0, reach - tool.slowAllowance));
            if (!Geometry::Finite(contact) || !Geometry::Finite(approach) ||
                !plan.Probe(approach, direction, contact) || !plan.Move(seed)) return false;

            const std::size_t hitIndex = contactsPerHole * hole + ray;
            if (hitIndex >= hitCount) continue;
            const auto& hit = hits[hitIndex];
            if (!Geometry::Finite(hit) || !(Geometry::Project(hit, seed, direction) > 0.0)) return false;
            contactX[ray] = hit[0] - seed[0];
            contactY[ray] = hit[1] - seed[1];
        }
        // Always leave the bore from its entered centreline before crossing the workpiece.
        if (!plan.Move(clearance)) return false;
        if (hitCount < contactsPerHole * (hole + 1U)) continue;

        double offsetX = 0.0, offsetY = 0.0, radius = 0.0;
        if (!Geometry::FitCircle(contactX[0], contactY[0], contactX[1], contactY[1], contactX[2], contactY[2],
            offsetX, offsetY, radius) || !(std::hypot(offsetX, offsetY) < radius)) return false;
        centers[hole] = seed;
        centers[hole][0] += offsetX;
        centers[hole][1] += offsetY;
        measuredDiameters[hole] = 2.0 * radius + ball;
        if (!Geometry::Finite(centers[hole]) || !std::isfinite(measuredDiameters[hole])) return false;
    }

    if (hitCount != totalContacts) return true;
    const double dx = centers[1][0] - centers[0][0];
    const double dy = centers[1][1] - centers[0][1];
    const double baseline = std::hypot(dx, dy);
    const double angle = std::atan2(dy, dx) * Geometry::Degrees;
    auto park = centers[1];
    park[2] = request.startMCS[2];
    if (!std::isfinite(baseline) || !(baseline > 0.5 * measuredDiameters[0] + 0.5 * measuredDiameters[1]) ||
        !std::isfinite(angle) || !plan.Move(park)) return false;

    auto& result = plan.result;
    result.kind = Kind::TwoHole;
    result.centerMCS = centers[0];
    result.auxiliaryMCS = centers[1];
    result.parkMCS = park;
    result.sizeU = measuredDiameters[0];
    result.sizeV = measuredDiameters[1];
    result.span = baseline;
    result.angleDeg = angle <= -180.0 ? 180.0 : angle;
    result.mask = 3U;
    result.touchCount = static_cast<unsigned>(totalContacts);
    result.virtualCenter = result.orientationValid = result.valid = true;
    return true;
}
}
