#pragma once
#include "AlarmManager.h"
#include "MotionFeedLineReceipt.h"
#include "MotionFeedArcReceipt.h"
#include "NCEccentricCRuntime.h"

namespace NCOrdinaryGeometryAlarm
{
// Decode the builder's own enum. The same integer has different meanings for
// a linear XYZ segment, a rotary segment and coordinated linear/rotary axes.
inline int Cartesian(NCPathCoreFeedLineCode code) noexcept
{
    using Code = NCPathCoreFeedLineCode;
    switch (code) {
    case Code::INVALID_AXIS_MASK: return AlarmManager::NC_GEOM_AXIS_MASK;
    case Code::INVALID_FEED: return AlarmManager::NC_GEOM_FEED_RANGE;
    case Code::NONFINITE_COORDINATE: return AlarmManager::NC_GEOM_NONFINITE_POSITION;
    case Code::OUTSIDE_AXIS_CHANGED: return AlarmManager::NC_GEOM_STATIONARY_AXIS;
    case Code::INVALID_AXIS_CONFIGURATION: return AlarmManager::NC_GEOM_AXIS_CONFIG;
    case Code::NONFINITE_GEOMETRY: return AlarmManager::NC_GEOM_NONFINITE_RESULT;
    case Code::ZERO_LENGTH_MISMATCH: return AlarmManager::NC_GEOM_ZERO_LENGTH;
    case Code::DIRECTION_MISMATCH: return AlarmManager::NC_GEOM_DIRECTION;
    case Code::INVALID_GROUP_VELOCITY: return AlarmManager::NC_GEOM_VELOCITY;
    case Code::AXIS_VELOCITY_LIMIT: return AlarmManager::NC_GEOM_AXIS_SPEED;
    default: return AlarmManager::PATH_GEOMETRY_INVALID;
    }
}

inline int ArcGeometry(NCPathCoreFeedArcCode code) noexcept
{
    using Code = NCPathCoreFeedArcCode;
    switch (code) {
    case Code::INVALID_DIRECTION: return AlarmManager::NC_ARC_DIRECTION;
    case Code::INVALID_FEED: return AlarmManager::NC_GEOM_FEED_RANGE;
    case Code::NONFINITE_COORDINATE: return AlarmManager::NC_GEOM_NONFINITE_POSITION;
    case Code::OUTSIDE_AXIS_CHANGED: return AlarmManager::NC_GEOM_STATIONARY_AXIS;
    case Code::INVALID_AXIS_CONFIGURATION: return AlarmManager::NC_GEOM_AXIS_CONFIG;
    case Code::UNEQUAL_AXIS_SCALE: return AlarmManager::NC_ARC_AXIS_SCALE;
    case Code::NONFINITE_GEOMETRY: return AlarmManager::NC_GEOM_NONFINITE_RESULT;
    case Code::INVALID_RADIUS: return AlarmManager::NC_ARC_GEOM_RADIUS;
    case Code::RADIUS_MISMATCH: return AlarmManager::NC_ARC_RADIUS_MATCH;
    case Code::SPACE_MISMATCH: return AlarmManager::NC_ARC_SPACE_MATCH;
    case Code::INVALID_FULL_CIRCLE: return AlarmManager::NC_ARC_FULL_ENDPOINT;
    case Code::DEGENERATE_ARC: return AlarmManager::NC_ARC_DEGENERATE;
    case Code::PRECISION_BUDGET: return AlarmManager::NC_ARC_PRECISION;
    case Code::INVALID_GROUP_VELOCITY: return AlarmManager::NC_GEOM_VELOCITY;
    case Code::AXIS_VELOCITY_LIMIT: return AlarmManager::NC_GEOM_AXIS_SPEED;
    case Code::INVALID_PLANE: return AlarmManager::NC_ARC_NATIVE_PLANE;
    default: return AlarmManager::PATH_GEOMETRY_INVALID;
    }
}

inline int Rotary(NCRotaryFeedLineCode code) noexcept
{
    using Code = NCRotaryFeedLineCode;
    switch (code) {
    case Code::INVALID_AXIS_IDENTITY: return AlarmManager::NC_GEOM_AXIS_IDENTITY;
    case Code::INVALID_AXIS_MASK: return AlarmManager::NC_GEOM_AXIS_MASK;
    case Code::INVALID_FEED: return AlarmManager::NC_GEOM_FEED_RANGE;
    case Code::NONFINITE_COORDINATE: return AlarmManager::NC_GEOM_NONFINITE_POSITION;
    case Code::OUTSIDE_AXIS_CHANGED: return AlarmManager::NC_GEOM_STATIONARY_AXIS;
    case Code::INVALID_AXIS_CONFIGURATION: return AlarmManager::NC_GEOM_AXIS_CONFIG;
    case Code::NONFINITE_GEOMETRY: return AlarmManager::NC_GEOM_NONFINITE_RESULT;
    case Code::ZERO_LENGTH_MISMATCH: return AlarmManager::NC_GEOM_ZERO_LENGTH;
    case Code::DIRECTION_MISMATCH: return AlarmManager::NC_GEOM_DIRECTION;
    case Code::DELTA_CONVERSION_MISMATCH: return AlarmManager::NC_GEOM_DELTA_CONVERSION;
    case Code::BELOW_CONSUMER_RESOLUTION: return AlarmManager::NC_GEOM_RESOLUTION;
    case Code::INVALID_VELOCITY: return AlarmManager::NC_GEOM_VELOCITY;
    case Code::AXIS_VELOCITY_LIMIT: return AlarmManager::NC_GEOM_AXIS_SPEED;
    default: return AlarmManager::PATH_GEOMETRY_INVALID;
    }
}

template<class Code>
inline int Coordinated(Code code) noexcept
{
    switch (code) {
    case Code::INVALID_AXIS_IDENTITY: return AlarmManager::NC_GEOM_AXIS_IDENTITY;
    case Code::INVALID_AXIS_MASK: return AlarmManager::NC_GEOM_AXIS_MASK;
    case Code::INVALID_FEED: return AlarmManager::NC_GEOM_FEED_RANGE;
    case Code::NONFINITE_COORDINATE: return AlarmManager::NC_GEOM_NONFINITE_POSITION;
    case Code::OUTSIDE_AXIS_CHANGED: return AlarmManager::NC_GEOM_STATIONARY_AXIS;
    case Code::INVALID_AXIS_CONFIGURATION: return AlarmManager::NC_GEOM_AXIS_CONFIG;
    case Code::INVALID_AUTHORED_DELTA: return AlarmManager::NC_GEOM_AUTHORED_DELTA;
    case Code::ENDPOINT_MISMATCH: return AlarmManager::NC_GEOM_ENDPOINT_MATCH;
    case Code::NONFINITE_GEOMETRY: return AlarmManager::NC_GEOM_NONFINITE_RESULT;
    case Code::DIRECTION_MISMATCH: return AlarmManager::NC_GEOM_DIRECTION;
    case Code::DELTA_CONVERSION_MISMATCH: return AlarmManager::NC_GEOM_DELTA_CONVERSION;
    case Code::BELOW_CONSUMER_RESOLUTION: return AlarmManager::NC_GEOM_RESOLUTION;
    case Code::INVALID_VELOCITY: return AlarmManager::NC_GEOM_VELOCITY;
    case Code::AXIS_VELOCITY_LIMIT: return AlarmManager::NC_GEOM_AXIS_SPEED;
    case Code::ROTARY_FEED_LIMIT: return AlarmManager::NC_GEOM_ROTARY_SPEED;
    case Code::INVALID_ABSOLUTE_TARGET: return AlarmManager::NC_GEOM_ABSOLUTE_TARGET;
    default: return AlarmManager::PATH_GEOMETRY_INVALID;
    }
}

template<class Code>
inline int Admission(Code code) noexcept
{
    switch (code) {
    case Code::INVALID_INPUT: return AlarmManager::NC_FEED_MOTION_INPUT;
    case Code::NOT_READY: return AlarmManager::NC_FEED_AXES_NOT_READY;
    case Code::PRODUCER_REJECTED: return AlarmManager::NC_FEED_SUBMISSION_REJECTED;
    default: return AlarmManager::PATH_MOTION_NOT_ADMITTED;
    }
}

inline int Line(const MotionFeedLineReceipt& receipt) noexcept
{
    if (receipt.travelLimitRejected) return AlarmManager::PROGRAMMED_OVER_TRAVEL;
    if (receipt.code != MotionFeedLineCode::GEOMETRY_REJECTED) return Admission(receipt.code);
    const auto raw = receipt.geometryCode;
    if (raw > 255U) return AlarmManager::PATH_GEOMETRY_INVALID;
    if (receipt.eccentricFeed) {
        using Code = NCEccentricCRuntimeCode;
        switch (static_cast<Code>(raw)) {
        case Code::INVALID_GEOMETRY: return AlarmManager::NC_ECCENTRIC_GEOMETRY;
        case Code::INVALID_TIMING: return AlarmManager::NC_ECCENTRIC_TIMING;
        case Code::INVALID_PULSE_MAPPING: return AlarmManager::NC_ECCENTRIC_PULSE_MAPPING;
        case Code::NUMERIC_RANGE: return AlarmManager::NC_ECCENTRIC_RANGE;
        default: return AlarmManager::PATH_GEOMETRY_INVALID;
        }
    }
    if (receipt.rotaryFeed) return Rotary(static_cast<NCRotaryFeedLineCode>(raw));
    if (receipt.zcFeed) return Coordinated(static_cast<NCZCFeedLineCode>(raw));
    if (receipt.xyzcFeed) return Coordinated(static_cast<NCXYZCFeedLineCode>(raw));
    if (receipt.xyzcuvFeed) return Coordinated(static_cast<NCXYZCUVFeedLineCode>(raw));
    return Cartesian(static_cast<NCPathCoreFeedLineCode>(raw));
}

inline int Arc(const MotionFeedArcReceipt& receipt) noexcept
{
    if (receipt.code != MotionFeedArcCode::GEOMETRY_REJECTED) return Admission(receipt.code);
    return receipt.geometryCode > 255U ? AlarmManager::PATH_GEOMETRY_INVALID :
        ArcGeometry(static_cast<NCPathCoreFeedArcCode>(receipt.geometryCode));
}
}
