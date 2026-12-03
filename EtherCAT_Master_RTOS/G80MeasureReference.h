#pragma once

#include "G80Cycle.h"
#include "G80MeasureGeometry.h"
#include "G80MeasureTypes.h"

namespace G80Measure
{
namespace Reference
{
inline Point Native(unsigned axis, double sign = 1.0) noexcept
{
    Point direction{};
    direction[axis] = sign;
    return direction;
}

inline bool Positive(double value) noexcept
{
    return std::isfinite(value) && value > 0.0;
}

inline double Distance(const Point& a, const Point& b) noexcept
{
    return std::hypot(std::hypot(a[0] - b[0], a[1] - b[1]), a[2] - b[2]);
}

// Each site is left along its known open approach before any cross-site travel.
// The upper crossing plane and the optional under-ball plane are distinct.
class Route
{
public:
    Route(Plan& plan, Point start, double clearance, double allowance) noexcept
        : plan_(plan), current_(start), clearance_(clearance), allowance_(allowance) {}

    bool AtClearance(double x, double y, double c) noexcept
    {
        auto first = current_;
        first[2] = clearance_;
        if (!Move(first)) return false;
        first[3] = c;
        if (!Move(first)) return false;
        first[0] = x;
        first[1] = y;
        return Move(first);
    }

    bool Side(const Point& contact, const Point& direction) noexcept
    {
        const auto entry = Geometry::Shift(contact, direction, -allowance_);
        return AtClearance(entry[0], entry[1], entry[3]) && Move(entry) &&
            Probe(entry, direction, contact) && Move(entry) &&
            AtClearance(entry[0], entry[1], entry[3]);
    }

    bool Top(const Point& contact) noexcept
    {
        const auto direction = Native(2U, -1.0);
        const auto entry = Geometry::Shift(contact, direction, -allowance_);
        return clearance_ >= entry[2] && AtClearance(entry[0], entry[1], entry[3]) &&
            Probe(entry, direction, contact) && AtClearance(entry[0], entry[1], entry[3]);
    }

    bool Bottom(const Point& contact, double lowerZ, double radialClearance) noexcept
    {
        const auto direction = Native(2U);
        auto entry = Geometry::Shift(contact, direction, -allowance_);
        auto underneath = entry;
        underneath[2] = lowerZ;
        auto outside = underneath;
        outside[0] += radialClearance;
        return entry[2] >= lowerZ && AtClearance(outside[0], outside[1], outside[3]) &&
            Move(outside) && Move(underneath) && Probe(entry, direction, contact) &&
            Move(underneath) && Move(outside) && AtClearance(outside[0], outside[1], outside[3]);
    }

    bool Inside(const Point& center, const Point& direction, double radius) noexcept
    {
        const auto contact = Geometry::Shift(center, direction, radius);
        const auto entry = Geometry::Shift(center, direction, (std::max)(0.0, radius - allowance_));
        return AtClearance(center[0], center[1], center[3]) && Move(center) &&
            Probe(entry, direction, contact) && Move(center) &&
            AtClearance(center[0], center[1], center[3]);
    }

    const Point& Position() const noexcept { return current_; }

private:
    bool Move(const Point& target) noexcept
    {
        if (!Geometry::Finite(target) || (target != current_ && !plan_.Move(target))) return false;
        current_ = target;
        return true;
    }

    bool Probe(const Point& entry, const Point& direction, const Point& contact) noexcept
    {
        if (!Geometry::Finite(entry) || !Geometry::Finite(contact) || !plan_.Probe(entry, direction, contact)) return false;
        // A seek leaves the spindle near the touch after its own G80 retreat.
        // Mark that coordinate so the explicit outward move is never elided.
        current_ = contact;
        return true;
    }

    Plan& plan_;
    Point current_{};
    double clearance_ = 0.0, allowance_ = 0.0;
};

inline bool FitReferenceSphere(const Point* hits, const Point& nominal, double radius,
    double tolerance, Point& center, double& deviation) noexcept
{
    for (unsigned i = 0U; i < 5U; ++i) if (!Geometry::Finite(hits[i])) return false;
    // The two chords are measured parallel to their respective MCS axes.
    if (hits[1][0] - hits[0][0] <= radius || hits[3][1] - hits[2][1] <= radius) return false;
    center = nominal;
    center[0] += ((hits[0][0] - nominal[0]) + (hits[1][0] - nominal[0])) * .5;
    center[1] += ((hits[2][1] - nominal[1]) + (hits[3][1] - nominal[1])) * .5;
    const double lateral = std::hypot(hits[4][0] - center[0], hits[4][1] - center[1]) / radius;
    if (!std::isfinite(lateral) || lateral >= .75) return false;
    center[2] = hits[4][2] - radius * std::sqrt(1.0 - lateral * lateral);
    deviation = 0.0;
    for (unsigned i = 0U; i < 5U; ++i) deviation = (std::max)(deviation, std::fabs(Distance(hits[i], center) - radius));
    return Geometry::Finite(center) && std::isfinite(deviation) && deviation <= tolerance;
}

inline bool Balls(const G80::Request& request, const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    const auto& o = request.measure;
    const double radius = .5 * o.nominalU + .5 * o.tool.ballDiameter;
    if (!o.preparationSpecified || !Geometry::Finite(o.preparation) || o.tool.toolMode != G80Groove::Ball ||
        !Positive(o.nominalU) || !Positive(o.tool.ballDiameter) || !Positive(radius) ||
        !Positive(o.tool.depth) || hitCount > 5U) return false;
    auto center = request.startMCS;
    center[0] = o.preparation[0];
    center[1] = o.preparation[1];
    center[2] = o.preparation[2] - o.tool.depth;
    const double clearance = (std::max)(o.preparation[2], center[2] + o.tool.indexClearance);
    if (!Geometry::Finite(center) || !std::isfinite(clearance) ||
        clearance - center[2] < radius + o.tool.slowAllowance) return false;
    Route route(plan, request.startMCS, clearance, o.tool.slowAllowance);
    if (!route.AtClearance(center[0], center[1], center[3])) return false;
    for (unsigned axis = 0U; axis < 2U; ++axis) {
        const auto direction = Native(axis);
        if (!route.Side(Geometry::Shift(center, direction, -radius), direction) ||
            !route.Side(Geometry::Shift(center, direction, radius), Native(axis, -1.0))) return false;
    }
    if (!route.Top(Geometry::Shift(center, Native(2U), radius))) return false;
    if (hitCount != 5U) return true;
    auto& result = plan.result;
    const double tolerance = (std::max)(.005, 4.0 * request.config.maxMeanErrorMm);
    if (!FitReferenceSphere(hits, center, radius, tolerance, result.centerMCS, result.errorMm)) return false;
    result.parkMCS = route.Position();
    result.sizeU = o.nominalU;
    result.sizeV = o.tool.ballDiameter;
    result.mask = 7U;
    result.touchCount = 5U;
    result.kind = o.kind;
    result.valid = result.virtualCenter = true;
    return true;
}

struct SideReading { unsigned axis = 0U; int direction = 1; double reach = 0.0; };

inline bool ClockedRectangular(const Options& o) noexcept
{
    return o.tool.toolMode == G80Groove::RectangularElectrode && o.electrodeMode <= ElectrodeMode::YMinus;
}

inline bool ElectrodeReach(const Options& o, unsigned axis, double c, double& reach) noexcept
{
    if (ClockedRectangular(o)) c += o.nominalAngle;
    if (!G80Groove::Reach(o.tool, Native(axis), c, reach)) return false;
    reach += .5 * o.nominalU;
    return Positive(reach);
}

inline bool ElectrodeSite(const Options& o, Route& route, const Point& datum,
    const SideReading& site, double radialClearance) noexcept
{
    auto contact = datum;
    contact[site.axis] -= site.direction * site.reach;
    if (site.axis != 2U)
        return route.Side(contact, Native(site.axis, static_cast<double>(site.direction)));
    if (site.direction < 0) return route.Top(contact);
    return o.tool.depth >= site.reach + o.tool.slowAllowance &&
        route.Bottom(contact, datum[2] - o.tool.depth, radialClearance);
}

inline bool AddSite(const Options& o, Route& route, const Point& datum, unsigned axis, int direction,
    double radialClearance, SideReading& site) noexcept
{
    site.axis = axis;
    site.direction = direction;
    return ElectrodeReach(o, axis, datum[3], site.reach) && ElectrodeSite(o, route, datum, site, radialClearance);
}

inline bool SolveSides(const SideReading* sites, const Point* hits, std::size_t count, const Point& datum,
    Point& center, unsigned& mask, double& deviation) noexcept
{
    Point sum{}, negative{}, positive{}, pairedReach{};
    std::array<unsigned, 3U> counts{};
    center = datum;
    for (std::size_t i = 0U; i < count; ++i) {
        const auto& site = sites[i];
        if (!Geometry::Finite(hits[i])) return false;
        const double value = hits[i][site.axis] - datum[site.axis] + site.direction * site.reach;
        if (!std::isfinite(value)) return false;
        if (site.direction > 0) negative[site.axis] = hits[i][site.axis];
        else positive[site.axis] = hits[i][site.axis];
        pairedReach[site.axis] += site.reach;
        sum[site.axis] += value;
        ++counts[site.axis];
    }
    mask = 0U;
    deviation = 0.0;
    for (unsigned axis = 0U; axis < 3U; ++axis) {
        if (!counts[axis]) continue;
        if (counts[axis] == 2U) {
            // The observed chord may be shorter than the expected diameter
            // before the common perpendicular coordinate is corrected.
            const double span = positive[axis] - negative[axis];
            if (!std::isfinite(span) || span <= .25 * pairedReach[axis]) return false;
            const double mismatch = .5 * std::fabs(span - pairedReach[axis]);
            deviation = (std::max)(deviation, mismatch);
        }
        center[axis] += sum[axis] / static_cast<double>(counts[axis]);
        mask |= 1U << axis;
    }
    return mask != 0U && Geometry::Finite(center) && std::isfinite(deviation);
}

inline bool Regular(const G80::Request& request, const Point* hits, std::size_t hitCount,
    Route& route, const Point& datum, double radialClearance, Result& result) noexcept
{
    const auto& o = request.measure;
    const unsigned mode = static_cast<unsigned>(o.electrodeMode);
    std::array<SideReading, 5U> sites{};
    std::size_t count = 0U;
    const auto site = [&](unsigned axis, int direction) noexcept {
        if (!AddSite(o, route, datum, axis, direction, radialClearance, sites[count])) return false;
        ++count;
        return true;
    };
    if (mode <= static_cast<unsigned>(ElectrodeMode::Y)) {
        if ((mode != static_cast<unsigned>(ElectrodeMode::Y) && (!site(0U, 1) || !site(0U, -1))) ||
            (mode != static_cast<unsigned>(ElectrodeMode::X) && (!site(1U, 1) || !site(1U, -1)))) return false;
        if (o.electrodeMode == ElectrodeMode::XYZ) {
            auto topDatum = datum;
            if (hitCount >= count) {
                unsigned mask = 0U;
                double deviation = 0.0;
                if (!SolveSides(sites.data(), hits, count, datum, topDatum, mask, deviation)) return false;
            }
            // Center the upper Z touch on the just-measured electrode XY.
            // In particular, a spherical electrode no longer probes off its pole.
            if (!AddSite(o, route, topDatum, 2U, -1, radialClearance, sites[count])) return false;
            ++count;
        }
    } else {
        const unsigned selected = mode - static_cast<unsigned>(ElectrodeMode::XPlus);
        if (selected >= 6U || !site(selected / 2U, selected % 2U == 0U ? 1 : -1)) return false;
    }
    if (hitCount > count) return false;
    if (hitCount < count) return true;
    if (!SolveSides(sites.data(), hits, count, datum, result.centerMCS, result.toolMask, result.errorMm)) return false;
    for (unsigned axis = 0U; axis < 3U; ++axis) if (result.toolMask & (1U << axis))
        result.offset[axis] = result.centerMCS[axis] - datum[axis];
    result.valid = true;
    return Geometry::Finite(result.offset);
}

inline bool Bore(const G80::Request& request, const Point* hits, std::size_t hitCount,
    Route& route, const Point& datum, Result& result) noexcept
{
    const auto& o = request.measure;
    const double radialTravel = .5 * (o.nominalV - o.nominalU);
    const double limitingOuterWidth = o.tool.toolMode == G80Groove::RoundElectrode ?
        o.tool.sizeX : (std::min)(o.tool.sizeX, o.tool.sizeY);
    if (o.tool.toolMode == G80Groove::Ball || !Positive(radialTravel) || o.nominalV >= limitingOuterWidth ||
        o.tool.depth >= .5 * o.tool.sizeZ || hitCount > 3U)
        return false;
    auto section = datum;
    section[2] -= o.tool.depth;
    for (double angle : o.angles) if (!route.Inside(section,
        Geometry::PlanarDirection(Native(0U), Native(1U), angle), radialTravel)) return false;
    if (hitCount < 3U) return true;
    for (unsigned i = 0U; i < 3U; ++i) if (!Geometry::Finite(hits[i])) return false;
    double x = 0.0, y = 0.0, radius = 0.0;
    if (!Geometry::FitCircle(hits[0][0] - datum[0], hits[0][1] - datum[1],
        hits[1][0] - datum[0], hits[1][1] - datum[1], hits[2][0] - datum[0], hits[2][1] - datum[1], x, y, radius)) return false;
    result.centerMCS = datum;
    result.centerMCS[0] += x;
    result.centerMCS[1] += y;
    result.offset[0] = x;
    result.offset[1] = y;
    result.sizeU = 2.0 * radius + o.nominalU;
    result.errorMm = std::fabs(result.sizeU - o.nominalV);
    result.toolMask = 3U;
    result.valid = Geometry::Finite(result.centerMCS) && Positive(result.sizeU);
    return result.valid;
}

inline bool SelectC(const G80::Request& request, double base, double current, double phase, double& c) noexcept
{
    return Geometry::IndexTarget(base, current, phase, (request.travelMask & 8U) != 0U,
        request.travelMin[3], request.travelMax[3], c);
}

inline bool Eccentric(const G80::Request& request, const Point* hits, std::size_t hitCount,
    Route& route, const Point& datum, double radialClearance, Result& result) noexcept
{
    if (request.measure.tool.toolMode == G80Groove::RectangularElectrode || hitCount > 16U) return false;
    std::array<double, 4U> indexed{};
    std::array<SideReading, 4U> sites{};
    for (unsigned index = 0U; index < 4U; ++index) {
        if (!SelectC(request, datum[3], route.Position()[3], 90.0 * static_cast<double>(index), indexed[index])) return false;
        auto sample = datum;
        sample[3] = indexed[index];
        for (unsigned axis = 0U; axis < 2U; ++axis) {
            if (!AddSite(request.measure, route, sample, axis, 1, radialClearance, sites[axis * 2U]) ||
                !AddSite(request.measure, route, sample, axis, -1, radialClearance, sites[axis * 2U + 1U])) return false;
        }
    }
    result.indexed = true;
    if (hitCount < 16U) return true;
    std::array<Point, 4U> centers{};
    auto mean = datum;
    for (unsigned index = 0U; index < 4U; ++index) {
        unsigned mask = 0U;
        double deviation = 0.0;
        if (!SolveSides(sites.data(), hits + index * 4U, sites.size(), datum, centers[index], mask, deviation)) return false;
        mean[0] += .25 * (centers[index][0] - datum[0]);
        mean[1] += .25 * (centers[index][1] - datum[1]);
    }
    for (unsigned index = 0U; index < 4U; ++index) {
        double sine = 0.0, cosine = 0.0;
        G80Groove::GeometryDetail::Angle(indexed[index], sine, cosine);
        const double x = centers[index][0] - mean[0], y = centers[index][1] - mean[1];
        result.offset[0] += .25 * (cosine * x + sine * y);
        result.offset[1] += .25 * (-sine * x + cosine * y);
    }
    for (unsigned index = 0U; index < 4U; ++index) {
        double sine = 0.0, cosine = 0.0;
        G80Groove::GeometryDetail::Angle(indexed[index], sine, cosine);
        const double x = mean[0] + cosine * result.offset[0] - sine * result.offset[1];
        const double y = mean[1] + sine * result.offset[0] + cosine * result.offset[1];
        result.errorMm = (std::max)(result.errorMm, std::hypot(x - centers[index][0], y - centers[index][1]));
    }
    const double mismatch = std::hypot(mean[0] - datum[0], mean[1] - datum[1]);
    const double tolerance = (std::max)(.005, 4.0 * request.config.maxMeanErrorMm);
    if (result.errorMm > tolerance || (request.measure.action == 2 && mismatch > tolerance)) return false;
    result.sizeU = std::hypot(result.offset[0], result.offset[1]);
    result.sizeV = mismatch;
    result.centerMCS = mean;
    result.toolMask = 3U;
    result.valid = Geometry::Finite(mean) && Geometry::Finite(result.offset) && std::isfinite(result.sizeU);
    return result.valid;
}

inline bool Orientation(const G80::Request& request, const Point* hits, std::size_t hitCount,
    Route& route, const Point& datum, Result& result) noexcept
{
    const auto& o = request.measure;
    if (o.tool.toolMode != G80Groove::RectangularElectrode || hitCount > 3U) return false;
    const double span = o.nominalV > 0.0 ? o.nominalV : .45 * o.tool.sizeY;
    const double radius = .5 * o.nominalU + .5 * o.tool.sizeX;
    if (!Positive(span) || span >= .8 * o.tool.sizeY || !Positive(radius)) return false;
    auto contact = datum;
    if (!SelectC(request, -o.nominalAngle, route.Position()[3], 0.0, contact[3])) return false;
    contact[0] -= radius;
    for (double delta : {-.5, 0.0, .5}) {
        contact[1] = datum[1] + delta * span;
        if (!route.Side(contact, Native(0U))) return false;
    }
    result.indexed = contact[3] != request.startMCS[3];
    if (hitCount < 3U) return true;
    for (unsigned i = 0U; i < 3U; ++i) if (!Geometry::Finite(hits[i])) return false;
    const double dx = hits[2][0] - hits[0][0], dy = hits[2][1] - hits[0][1];
    if (!std::isfinite(dx) || !std::isfinite(dy) || dy < .75 * span) return false;
    const double residualCorrection = std::atan2(dx, dy) * Geometry::Degrees;
    result.errorMm = std::fabs((hits[1][0] - hits[0][0]) * dy - (hits[1][1] - hits[0][1]) * dx) / std::hypot(dx, dy);
    const double tolerance = (std::max)(.005, 4.0 * request.config.maxMeanErrorMm);
    if (!std::isfinite(result.errorMm) || result.errorMm > tolerance || std::fabs(residualCorrection) >= 45.0) return false;
    // S chose an approximate raw index of -S. Store the complete correction
    // to C zero so a tool record is usable independently of that guess.
    result.angleDeg = std::remainder(residualCorrection - o.nominalAngle, 360.0);
    if (!std::isfinite(result.angleDeg)) return false;
    result.centerMCS = datum;
    result.orientationValid = result.valid = true;
    return true;
}

inline bool Electrode(const G80::Request& request, const NCTranslationSnapshot& frame,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    const auto& o = request.measure;
    if (!o.datumValid || !Geometry::Finite(o.datum) || !Positive(o.nominalU) ||
        (o.tool.depth > 0.0 && o.electrodeMode != ElectrodeMode::ZPlus && o.electrodeMode != ElectrodeMode::Bore)) return false;
    const bool eccentric = o.electrodeMode == ElectrodeMode::Eccentric;
    const bool orientation = o.electrodeMode == ElectrodeMode::Orientation;
    if ((eccentric || orientation) && (!G80Groove::HasElectrodeC(frame.axisIdentity) || !(o.axisMask & 8U))) return false;
    if (ClockedRectangular(o)) {
        const double face = request.startMCS[3] + o.nominalAngle;
        if (!std::isfinite(face) || std::fabs(std::remainder(face, 90.0)) > 1.0e-3) return false;
    }
    auto datum = request.startMCS;
    for (unsigned axis = 0U; axis < 3U; ++axis) datum[axis] = o.datum[axis];
    double zReach = 0.0, xReach = 0.0, yReach = 0.0;
    if (!ElectrodeReach(o, 2U, datum[3], zReach) || !ElectrodeReach(o, 0U, datum[3], xReach) ||
        !ElectrodeReach(o, 1U, datum[3], yReach)) return false;
    const double allowance = o.tool.slowAllowance;
    const double clearance = (std::max)({request.startMCS[2], datum[2] + o.tool.indexClearance,
        datum[2] + zReach + 2.0 * allowance});
    const double radialClearance = std::hypot(xReach, yReach) + 2.0 * allowance;
    if (!std::isfinite(clearance) || !Positive(radialClearance)) return false;
    Route route(plan, request.startMCS, clearance, allowance);
    auto& result = plan.result;
    bool ok = false;
    if (eccentric) ok = Eccentric(request, hits, hitCount, route, datum, radialClearance, result);
    else if (orientation) ok = Orientation(request, hits, hitCount, route, datum, result);
    else if (o.electrodeMode == ElectrodeMode::Bore) ok = Bore(request, hits, hitCount, route, datum, result);
    else ok = Regular(request, hits, hitCount, route, datum, radialClearance, result);
    if (!ok) return false;
    if (!result.valid) return true;
    if (!route.AtClearance(datum[0], datum[1], datum[3])) return false;
    result.parkMCS = route.Position();
    result.mask = result.toolMask;
    result.touchCount = static_cast<unsigned>(hitCount);
    result.kind = o.kind;
    result.virtualCenter = true;
    return true;
}
}

inline bool BuildReferencePlan(const G80::Request& request, const NCTranslationSnapshot& frame,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    plan.Clear();
    if ((hitCount && hits == nullptr) || !Geometry::Finite(request.startMCS) ||
        !Reference::Positive(request.measure.tool.slowAllowance) ||
        !std::isfinite(request.measure.tool.depth) || request.measure.tool.depth < 0.0 ||
        !std::isfinite(request.measure.tool.indexClearance) || request.measure.tool.indexClearance < 0.0 ||
        frame.toolLengthMode != 49 || frame.workMode != 169 || frame.rotationMode != 69) return false;
    switch (request.measure.kind) {
    case Kind::Reference: return Reference::Balls(request, hits, hitCount, plan);
    case Kind::Electrode: return Reference::Electrode(request, frame, hits, hitCount, plan);
    default: return false;
    }
}
}
