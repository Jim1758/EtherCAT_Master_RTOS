#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

// Native X millimetres. The calibration owner supplies its sealed correction envelope.
// Limit 1 follows the frozen G22/G23 policy. Limits 2 and 3 are independent.
namespace OrdinaryFeedCompensatedTravel
{
template<class Axis, class Compensation>
inline bool Within(const Axis& axis, const Compensation& calibration, int stroke,
    double pathMinimum, double pathMaximum) noexcept
{
    if ((stroke != 22 && stroke != 23) || !std::isfinite(pathMinimum) ||
        !std::isfinite(pathMaximum) || pathMinimum > pathMaximum ||
        !calibration.AllowsGroupAxis(0, axis))
        return false;
    const bool active[3] = { stroke == 22 && axis.travelLimit1Enable,
        axis.travelLimit2Enable, axis.travelLimit3Enable };
    const double lows[3] = { axis.travelLimit1Negative_unit, axis.travelLimit2Negative_unit, axis.travelLimit3Negative_unit };
    const double highs[3] = { axis.travelLimit1Positive_unit, axis.travelLimit2Positive_unit, axis.travelLimit3Positive_unit };
    for (unsigned i = 0; i < 3; ++i) {
        if (!active[i]) continue;
        double low = lows[i], high = highs[i];
        if (!std::isfinite(low) || !std::isfinite(high) || low >= high ||
            !calibration.RestrictGroupTravel(0, low, high) ||
            pathMinimum < low || pathMaximum > high) return false;
    }
    return true;
}

// Extend an already proved start/end interval in pulse coordinates. Component
// zero is the cosine axis of the active plane, one the sine axis (X in G18).
inline bool IncludeArcExtrema(double center, double radius, double start, double sweep,
    unsigned component, double& low, double& high) noexcept
{
    constexpr double pi = 3.141592653589793238462643383279502884;
    constexpr double turn = 2.0 * pi;
    constexpr double tolerance = 64.0 * std::numeric_limits<double>::epsilon() * turn;
    if (component > 1 || !std::isfinite(center) || !std::isfinite(radius) || radius <= 0.0 ||
        !std::isfinite(start) || !std::isfinite(sweep) || sweep == 0.0 ||
        std::fabs(sweep) > turn + tolerance || !std::isfinite(low) || !std::isfinite(high) || low > high)
        return false;
    for (unsigned pole = 0; pole < 2; ++pole) {
        const double angle = component * (pi / 2.0) + pole * pi;
        double travel = std::fmod(sweep > 0.0 ? angle - start : start - angle, turn);
        if (travel < 0.0) travel += turn;
        if (travel <= std::fabs(sweep) + tolerance || turn - travel <= tolerance) {
            const double value = pole == 0 ? center + radius : center - radius;
            if (!std::isfinite(value)) return false;
            low = (std::min)(low,value); high = (std::max)(high,value);
        }
    }
    return true;
}
}
