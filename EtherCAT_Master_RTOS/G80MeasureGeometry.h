#pragma once

#include "G80GrooveGeometry.h"
#include "G80MeasureTypes.h"
#include "G80Cycle.h"
#include "NCArcPlane.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace G80Measure
{
namespace Geometry
{
using G80::Point6;
constexpr double Pi = 3.141592653589793238462643383279502884;
constexpr double Degrees = 180.0 / Pi;

inline bool Finite(const Point6& p) noexcept
{
    for (double value : p) if (!std::isfinite(value)) return false;
    return true;
}

inline double Dot(const Point6& a, const Point6& b) noexcept
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline double Project(const Point6& point, const Point6& origin, const Point6& axis) noexcept
{
    return (point[0] - origin[0]) * axis[0] + (point[1] - origin[1]) * axis[1] +
        (point[2] - origin[2]) * axis[2];
}

inline Point6 Shift(Point6 p, const Point6& direction, double distance) noexcept
{
    for (unsigned i = 0; i < 3; ++i) p[i] = std::fma(direction[i], distance, p[i]);
    return p;
}

inline Point6 Along(Point6 direction, double sign) noexcept
{
    for (unsigned i = 0; i < 3; ++i) direction[i] *= sign;
    return direction;
}

inline Point6 PlanarDirection(const Point6& u, const Point6& v, double angleDeg) noexcept
{
    double sine = 0.0, cosine = 0.0;
    G80Groove::GeometryDetail::Angle(angleDeg, sine, cosine);
    return Shift(Along(u, cosine), v, sine);
}

inline bool Plane(const NCTranslationSnapshot& frame, const Point6& mcs, unsigned plane,
    bool mechanical, NCArcPlaneAxes& axes, Point6& u, Point6& v, Point6& normal) noexcept
{
    if (!TryGetNCArcPlaneAxes(plane, axes)) return false;
    double scale = 0.0;
    if (!G80Groove::Direction(frame, mcs, axes.u, mechanical, u, scale) ||
        !G80Groove::Direction(frame, mcs, axes.v, mechanical, v, scale)) return false;
    normal = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const double handedness = (normal[axes.normal] < 0.0) ? -1.0 : 1.0;
    normal = Along(normal, handedness);
    return std::fabs(Dot(u, v)) < 1.0e-12 && std::fabs(Dot(normal, normal) - 1.0) < 1.0e-12;
}

// Fit the probe-centre locus in native millimetres using a relative origin.
// Different walls sharing nearly the same contact ray produce an ill-conditioned result.
inline bool FitCircle(double ax, double ay, double bx, double by, double cx, double cy,
    double& centerU, double& centerV, double& radius) noexcept
{
    const double dx = bx - ax, dy = by - ay, ex = cx - ax, ey = cy - ay;
    const double length = std::hypot(dx, dy), otherLength = std::hypot(ex, ey);
    const double thirdLength = std::hypot(cx - bx, cy - by);
    const double largest = (std::max)({length, otherLength, thirdLength});
    if (!std::isfinite(largest) || !(largest > 0.0)) return false;
    const double dU = dx / largest, dV = dy / largest, eU = ex / largest, eV = ey / largest;
    const double area = dU * eV - dV * eU;
    if (!std::isfinite(area) || std::fabs(area) < 0.025) return false;
    const double b = 0.5 * (dU * dU + dV * dV), c = 0.5 * (eU * eU + eV * eV);
    const double u = largest * ((b * eV - c * dV) / area);
    const double v = largest * ((c * dU - b * eU) / area);
    centerU = ax + u;
    centerV = ay + v;
    radius = std::hypot(u, v);
    return std::isfinite(centerU) && std::isfinite(centerV) && std::isfinite(radius) && radius > 0.0;
}

inline bool GoodAngles(const std::array<double, 3>& angles) noexcept
{
    double x[3]{}, y[3]{};
    for (unsigned i = 0; i < 3; ++i) {
        if (!std::isfinite(angles[i])) return false;
        G80Groove::GeometryDetail::Angle(angles[i], y[i], x[i]);
    }
    double u = 0.0, v = 0.0, radius = 0.0;
    return FitCircle(x[0], y[0], x[1], y[1], x[2], y[2], u, v, radius);
}

inline bool RotateForDirection(const Point6& first, const Point6& next, double& relative) noexcept
{
    // A rotation about machine Z leaves the axial component unchanged.
    constexpr double tolerance = 1.0e-12;
    if (std::fabs(first[2] - next[2]) > tolerance || std::hypot(first[0], first[1]) <= tolerance ||
        std::hypot(next[0], next[1]) <= tolerance) return false;
    relative = std::remainder((std::atan2(next[1], next[0]) - std::atan2(first[1], first[0])) * Degrees, 360.0);
    return std::isfinite(relative);
}

inline bool IndexTarget(double initialC, double currentC, double phase, bool bounded,
    double low, double high, double& selected) noexcept
{
    const double nominal = initialC + phase;
    const double closestTurn = std::round((currentC - nominal) / 360.0);
    if (!std::isfinite(nominal) || !std::isfinite(closestTurn)) return false;
    double turn = closestTurn;
    if (bounded) {
        const double first = std::ceil((low - nominal) / 360.0);
        const double last = std::floor((high - nominal) / 360.0);
        if (!std::isfinite(first) || !std::isfinite(last) || first > last) return false;
        turn = (std::max)(first, (std::min)(last, turn));
    }
    selected = std::fma(360.0, turn, nominal);
    return std::isfinite(selected) && std::fabs(selected - currentC) <= 360.0 &&
        std::fabs(std::remainder(selected - initialC - phase, 360.0)) <= 1.0e-9 &&
        (!bounded || (selected >= low && selected <= high));
}
}

namespace Geometry
{
class Planner
{
public:
    Planner(const G80::Request& request, const NCTranslationSnapshot& frame, const Point* hits,
        std::size_t hitCount, Plan& plan) noexcept
        : req_(request), frame_(frame), o_(request.measure), hits_(hits), hitCount_(hitCount), plan_(plan) {}

    bool Build() noexcept
    {
        plan_.Clear();
        const auto& tool = o_.tool;
        if (!Finite(req_.startMCS) || (hitCount_ > 0 && !hits_) ||
            !std::isfinite(tool.depth) || tool.depth < 0.0 ||
            !std::isfinite(tool.indexClearance) || tool.indexClearance < 0.0 ||
            !std::isfinite(tool.slowAllowance) || tool.slowAllowance <= 0.0 ||
            !std::isfinite(o_.nominalU) || o_.nominalU < 0.0 ||
            !std::isfinite(o_.nominalV) || o_.nominalV < 0.0 ||
            !Plane(frame_, req_.startMCS, o_.plane, tool.mechanical, axes_, u_, v_, normal_)) return false;
        anchor_ = req_.startMCS;
        firstC_ = currentC_ = anchor_[3];
        nominalV_ = o_.nominalV > 0.0 ? o_.nominalV : o_.nominalU;
        switch (o_.kind) {
        case Kind::Hole:
            anchor_[2] -= tool.depth;
            return CheckIndex(true, false) && Opposed(false, false);
        case Kind::Boss:
        case Kind::Outside:
        case Kind::CircleOutside:
        case Kind::Corner:
            if (tool.depth <= 0.0) return false;
            anchor_ = Shift(anchor_, normal_, -tool.depth);
            lift_ = (std::max)(tool.depth, tool.indexClearance);
            if (!CheckIndex(false, o_.kind == Kind::Boss)) return false;
            if (o_.kind == Kind::CircleOutside) return Circular(true);
            if (o_.kind == Kind::Corner) return Corner();
            return Opposed(true, o_.kind == Kind::Boss);
        case Kind::Bore:
            anchor_[2] -= tool.depth;
            return CheckIndex(true, false) && Circular(false);
        case Kind::Angle:
            anchor_[2] -= tool.depth;
            return Angle();
        default:
            return false;
        }
    }

private:
    enum class SiteStatus { Error, Pending, Measured };

    bool Reach(const Point& direction, double angle, double& support) const noexcept
    {
        return G80Groove::Reach(o_.tool, direction, angle, support);
    }

    bool CFor(const Point& direction, double& target) noexcept
    {
        target = currentC_;
        if (!o_.tool.sameSide || !G80Groove::HasElectrodeC(frame_.axisIdentity) || !(o_.axisMask & 8U)) return true;
        if (!haveFirstDirection_) {
            firstDirection_ = direction;
            haveFirstDirection_ = true;
            return true;
        }
        double phase = 0.0;
        if (!RotateForDirection(firstDirection_, direction, phase)) return true;
        if (!IndexTarget(firstC_, currentC_, phase, (req_.travelMask & 8U) != 0U,
            req_.travelMin[3], req_.travelMax[3], target)) return false;
        return target == currentC_ || frame_.axisIdentity.eccentricEnabled == 0U || frame_.toolLengthMode == 49;
    }

    void StartIndexGroup() noexcept
    {
        firstC_ = currentC_;
        haveFirstDirection_ = false;
    }

    bool CheckIndex(bool interior, bool single) noexcept
    {
        if (!o_.tool.sameSide || !G80Groove::HasElectrodeC(frame_.axisIdentity) || !(o_.axisMask & 8U)) return true;
        const auto next = [this, interior](const Point& direction) noexcept {
            double target = currentC_;
            if (!CFor(direction, target)) return false;
            if (target != currentC_ && interior && o_.tool.depth <= 0.0 && o_.tool.indexClearance <= 0.0 &&
                o_.tool.toolMode == G80Groove::RectangularElectrode) return false;
            currentC_ = target;
            return true;
        };
        bool valid = true;
        if (o_.kind == Kind::Bore || o_.kind == Kind::CircleOutside) {
            const double sign = interior ? 1.0 : -1.0;
            for (double angle : o_.angles) valid = valid && next(Along(PlanarDirection(u_, v_, angle), sign));
        } else if (o_.kind == Kind::Corner) {
            const double su = o_.quadrant == 1U || o_.quadrant == 4U ? 1.0 : -1.0;
            const double sv = o_.quadrant <= 2U ? 1.0 : -1.0;
            valid = next(Along(u_, -su)) && next(Along(v_, -sv));
        } else {
            const double sign = interior ? 1.0 : -1.0;
            if (!single || o_.axis == axes_.u)
                valid = next(Along(u_, -sign)) && next(Along(u_, sign));
            StartIndexGroup();
            if (valid && (!single || o_.axis == axes_.v))
                valid = next(Along(v_, -sign)) && next(Along(v_, sign));
        }
        currentC_ = req_.startMCS[3];
        StartIndexGroup();
        return valid;
    }

    bool At(Point point, double c) noexcept
    {
        point[3] = c;
        return Finite(point) && plan_.Move(point);
    }

    bool Index(Point position, double target) noexcept
    {
        if (target == currentC_) return true;
        if (!At(position, target)) return false;
        currentC_ = target;
        indexed_ = true;
        return true;
    }

    SiteStatus FinishTouch(const Point& direction, const Point& positionAfter,
        Point& hit) noexcept
    {
        if (hitIndex_ == hitCount_) return SiteStatus::Pending;
        if (!Finite(hits_[hitIndex_]) || !Finite(direction)) return SiteStatus::Error;
        hit = hits_[hitIndex_++];
        // G80 has already retracted and qualified release. Finish withdrawal
        // on the same proven ray before any transverse move or C indexing.
        return At(positionAfter, currentC_) ? SiteStatus::Measured : SiteStatus::Error;
    }

    SiteStatus Interior(Point seed, const Point& direction, double nominalHalfWidth,
        Point& hit, double& support) noexcept
    {
        double targetC = currentC_;
        if (!CFor(direction, targetC) || !At(seed, currentC_)) return SiteStatus::Error;
        if (targetC != currentC_) {
            const double lift = (std::max)(o_.tool.depth, o_.tool.indexClearance);
            auto raised = seed;
            raised[2] += lift;
            if (lift <= 0.0 && o_.tool.toolMode == G80Groove::RectangularElectrode)
                return SiteStatus::Error;
            if (!At(raised, currentC_) || !Index(raised, targetC) || !At(seed, currentC_))
                return SiteStatus::Error;
        }
        if (!Reach(direction, currentC_, support)) return SiteStatus::Error;
        const double gap = nominalHalfWidth - support;
        if ((nominalHalfWidth > 0.0 && !(gap > 0.0)) ||
            (req_.inputSource == 1U && !(nominalHalfWidth > 0.0))) return SiteStatus::Error;
        seed[3] = currentC_;
        auto contact = seed;
        auto approach = seed;
        if (nominalHalfWidth > 0.0) {
            contact = Shift(seed, direction, gap);
            approach = Shift(seed, direction, (std::max)(0.0, gap - o_.tool.slowAllowance));
        }
        if (!Finite(contact) || !Finite(approach) || !plan_.Probe(approach, direction, contact))
            return SiteStatus::Error;
        return FinishTouch(direction, seed, hit);
    }

    SiteStatus Exterior(const Point& outward, double nominalHalfWidth, Point& hit, double& support) noexcept
    {
        if (!(nominalHalfWidth > 0.0)) return SiteStatus::Error;
        const auto direction = Along(outward, -1.0);
        double targetC = currentC_;
        if (!CFor(direction, targetC) || !Reach(outward, targetC, support)) return SiteStatus::Error;
        auto contact = Shift(anchor_, outward, nominalHalfWidth + support);
        auto approach = Shift(contact, outward, o_.tool.slowAllowance);
        auto raised = Shift(approach, normal_, lift_);
        contact[3] = approach[3] = targetC;
        // Every crossover starts from the clearance plane. At the first site
        // only, bring the origin up from the declared starting clearance if H>D.
        if (hitIndex_ == 0U && !At(Shift(anchor_, normal_, lift_), currentC_)) return SiteStatus::Error;
        if (!At(raised, currentC_) || !Index(raised, targetC) || !At(approach, currentC_) ||
            !Finite(contact) || !plan_.Probe(approach, direction, contact)) return SiteStatus::Error;
        const auto status = FinishTouch(direction, approach, hit);
        if (status != SiteStatus::Measured) return status;
        return At(raised, currentC_) ? SiteStatus::Measured : SiteStatus::Error;
    }

    bool Finish(Point center, Point park, double sizeU, double sizeV, unsigned mask) noexcept
    {
        if (hitCount_ != hitIndex_ || !Finite(center) || !Finite(park) ||
            !std::isfinite(sizeU) || !std::isfinite(sizeV) || sizeU < 0.0 || sizeV < 0.0 || !At(park, currentC_)) return false;
        auto& result = plan_.result;
        center[3] = park[3] = currentC_;
        result.kind = o_.kind;
        result.centerMCS = center;
        result.parkMCS = park;
        result.sizeU = sizeU;
        result.sizeV = sizeV;
        result.touchCount = static_cast<unsigned>(hitCount_);
        result.mask = mask;
        result.indexed = indexed_;
        result.virtualCenter = center != park;
        result.valid = true;
        return true;
    }

    bool Opposed(bool outside, bool single) noexcept
    {
        if (single && o_.axis != axes_.u && o_.axis != axes_.v) return false;
        const unsigned first = single && o_.axis == axes_.v ? 1U : 0U;
        auto center = anchor_;
        double widths[2]{};
        for (unsigned i = first; i < (single ? first + 1U : 2U); ++i) {
            StartIndexGroup();
            const auto& axis = i == 0U ? u_ : v_;
            const double size = i == 0U ? o_.nominalU : nominalV_;
            double walls[2]{};
            // Correct the second internal search line with the measured midpoint
            // of the first wall pair. Do not alter the external clearance locus.
            const auto& reference = outside ? anchor_ : center;
            for (unsigned side = 0; side < 2; ++side) {
                const double sign = side == 0U ? -1.0 : 1.0;
                const auto outward = Along(axis, sign);
                Point hit{};
                double support = 0.0;
                const auto status = outside ? Exterior(outward, size * 0.5, hit, support) :
                    Interior(reference, outward, size * 0.5, hit, support);
                if (status != SiteStatus::Measured) return status == SiteStatus::Pending;
                const double local = Project(hit, reference, axis);
                if (!std::isfinite(local) || local * sign <= 0.0) return false;
                walls[side] = local + sign * support * (outside ? -1.0 : 1.0);
            }
            widths[i] = walls[1] - walls[0];
            if (!(widths[i] > 0.0)) return false;
            center = Shift(center, axis, (walls[0] + walls[1]) * 0.5);
        }
        const auto park = outside ? Shift(center, normal_, lift_) : center;
        return Finish(center, park, widths[first], single ? 0.0 : widths[1], single ? (1U << o_.axis) : axes_.mask);
    }

    bool Circular(bool outside) noexcept
    {
        if (o_.tool.toolMode != G80Groove::Ball || !(o_.nominalU > 0.0) || !GoodAngles(o_.angles)) return false;
        double positionsU[3]{}, positionsV[3]{};
        for (unsigned i = 0U; i < 3U; ++i) {
            Point hit{};
            double support = 0.0;
            const auto outward = PlanarDirection(u_, v_, o_.angles[i]);
            const auto status = outside ? Exterior(outward, o_.nominalU * 0.5, hit, support) :
                Interior(anchor_, outward, o_.nominalU * 0.5, hit, support);
            if (status != SiteStatus::Measured) return status == SiteStatus::Pending;
            positionsU[i] = Project(hit, anchor_, u_);
            positionsV[i] = Project(hit, anchor_, v_);
        }
        double u = 0.0, v = 0.0, radius = 0.0;
        if (!FitCircle(positionsU[0], positionsV[0], positionsU[1], positionsV[1], positionsU[2], positionsV[2],
            u, v, radius)) return false;
        const double diameter = 2.0 * radius + (outside ? -o_.tool.ballDiameter : o_.tool.ballDiameter);
        if (!(diameter > 0.0)) return false;
        const auto center = Shift(Shift(anchor_, u_, u), v_, v);
        const auto park = outside ? Shift(center, normal_, lift_) : center;
        return Finish(center, park, diameter, diameter, axes_.mask);
    }

    bool Corner() noexcept
    {
        if (o_.quadrant == 0U || o_.quadrant > 4U) return false;
        const double su = o_.quadrant == 1U || o_.quadrant == 4U ? 1.0 : -1.0;
        const double sv = o_.quadrant <= 2U ? 1.0 : -1.0;
        auto corner = anchor_;
        for (unsigned i = 0U; i < 2U; ++i) {
            const auto outward = i == 0U ? Along(u_, su) : Along(v_, sv);
            const double nominal = i == 0U ? o_.nominalU : nominalV_;
            Point hit{};
            double support = 0.0;
            const auto status = Exterior(outward, nominal * 0.5, hit, support);
            if (status != SiteStatus::Measured) return status == SiteStatus::Pending;
            const double offset = Project(hit, anchor_, outward) - support;
            if (!(offset > 0.0)) return false;
            corner = Shift(corner, outward, offset);
        }
        return Finish(corner, Shift(corner, normal_, lift_), 0.0, 0.0, axes_.mask);
    }

    bool Angle() noexcept
    {
        if (!std::isfinite(o_.nominalAngle) || !(o_.nominalU > 0.0) ||
            (o_.direction != -1 && o_.direction != 1)) return false;
        const auto tangent = PlanarDirection(u_, v_, o_.nominalAngle);
        const auto outward = PlanarDirection(u_, v_, o_.nominalAngle + o_.direction * 90.0);
        const auto direction = Along(outward, -1.0);
        Point contacts[3]{};
        for (unsigned i = 0U; i < 3U; ++i) {
            const auto start = Shift(anchor_, tangent, (static_cast<double>(i) - 1.0) * o_.nominalU * 0.5);
            const auto nominal = Shift(start, direction, o_.tool.slowAllowance);
            if (i == 0U && !At(anchor_, currentC_)) return false;
            if (!At(start, currentC_) || !Finite(nominal) || !plan_.Probe(start, direction, nominal)) return false;
            const auto status = FinishTouch(direction, start, contacts[i]);
            if (status != SiteStatus::Measured) return status == SiteStatus::Pending;
        }
        // Work geometry determines the safe approach. The output is the
        // absolute machine-plane angle, never the residual in the rotated WCS.
        const double a = contacts[2][axes_.u] - contacts[0][axes_.u];
        const double b = contacts[2][axes_.v] - contacts[0][axes_.v];
        const double length = std::hypot(a, b);
        if (!(length >= o_.nominalU * 0.5) || !std::isfinite(length)) return false;
        const double d = contacts[1][axes_.u] - contacts[0][axes_.u];
        const double e = contacts[1][axes_.v] - contacts[0][axes_.v];
        const double error = std::fabs(d * (b / length) - e * (a / length));
        if (!std::isfinite(error) || error > req_.config.maxMeanErrorMm) return false;
        double angle = std::atan2(b, a) * Degrees;
        if (angle <= -180.0) angle = 180.0;
        if (!At(anchor_, currentC_) || !Finish(contacts[1], req_.startMCS, length, 0.0, 0U)) return false;
        plan_.result.angleDeg = angle;
        plan_.result.errorMm = error;
        plan_.result.orientationValid = true;
        return true;
    }

    const G80::Request& req_;
    const NCTranslationSnapshot& frame_;
    const Options& o_;
    const Point* hits_;
    std::size_t hitCount_;
    Plan& plan_;
    NCArcPlaneAxes axes_{};
    Point anchor_{}, u_{}, v_{}, normal_{}, firstDirection_{};
    double lift_ = 0.0, nominalV_ = 0.0;
    double currentC_ = 0.0, firstC_ = 0.0;
    std::size_t hitIndex_ = 0U;
    bool haveFirstDirection_ = false, indexed_ = false;
};
}

inline bool BuildGeometryPlan(const G80::Request& request, const NCTranslationSnapshot& frame,
    const Point* hits, std::size_t hitCount, Plan& plan) noexcept
{
    return Geometry::Planner(request, frame, hits, hitCount, plan).Build();
}
}
