#pragma once

#include "G80MeasureReference.h"

namespace G80Measure
{
inline bool BuildElectrodeRemeasurePlan(const G80::Request& request, const NCTranslationSnapshot& frame,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    plan.Clear();
    const auto& options = request.measure;
    const double allowance = options.tool.slowAllowance;
    if (options.kind != Kind::ElectrodeRemeasure || options.electrodeMode != ElectrodeMode::ZMinus ||
        options.action != G80::MeasureOnly || !options.datumValid || !options.electrodeBaselineValid ||
        !Geometry::Finite(request.startMCS) || !Geometry::Finite(options.datum) ||
        !std::isfinite(options.electrodeBaselineZ) || !Reference::Positive(options.nominalU) ||
        !Reference::Positive(allowance) || !std::isfinite(options.tool.indexClearance) ||
        options.tool.indexClearance < 0.0 || frame.toolLengthMode != 49 || frame.workMode != 169 ||
        frame.rotationMode != 69 || hitCount > 1U || (hitCount != 0U && hits == nullptr)) return false;

    double reach = 0.0;
    if (!Reference::ElectrodeReach(options, 2U, request.startMCS[3], reach)) return false;

    Point expectedCenter = request.startMCS;
    for (unsigned axis = 0U; axis < 3U; ++axis) expectedCenter[axis] = options.datum[axis];
    const double clearance = request.startMCS[2];
    if (request.inputSource == 1U) {
        // The model stays near the operator's clear start, independent of saved H.
        const double separation = (std::max)(options.tool.indexClearance + allowance, reach + 3.0 * allowance);
        expectedCenter[2] = clearance - separation;
    } else {
        expectedCenter[2] += options.electrodeBaselineZ;
    }
    const Point expectedTouch = Geometry::Shift(expectedCenter, Reference::Native(2U), reach);
    if (!Geometry::Finite(expectedTouch) || clearance - expectedTouch[2] < 2.0 * allowance ||
        clearance - expectedCenter[2] < options.tool.indexClearance) return false;

    // Traverse XY at the already confirmed clearance, then use the shared
    // electrode top-contact route and return to clearance before publishing.
    Reference::Route route(plan, request.startMCS, clearance, allowance);
    if (!route.Top(expectedTouch)) return false;
    if (hitCount == 0U) return true;
    if (!Geometry::Finite(hits[0])) return false;

    const double deltaZ = hits[0][2] - expectedTouch[2];
    const double measuredZ = options.electrodeBaselineZ + deltaZ;
    if (!std::isfinite(deltaZ) || !std::isfinite(measuredZ)) return false;

    auto& result = plan.result;
    result.centerMCS = expectedCenter;
    result.centerMCS[2] = hits[0][2] - reach;
    if (!Geometry::Finite(result.centerMCS)) return false;
    result.parkMCS = route.Position();
    result.offset[2] = measuredZ;
    result.sizeU = options.electrodeBaselineZ;
    result.sizeV = measuredZ;
    result.electrodeDeltaZ = deltaZ;
    result.errorMm = std::fabs(deltaZ);
    result.mask = result.toolMask = 4U;
    result.touchCount = 1U;
    result.kind = options.kind;
    result.valid = result.virtualCenter = true;
    return true;
}
}
