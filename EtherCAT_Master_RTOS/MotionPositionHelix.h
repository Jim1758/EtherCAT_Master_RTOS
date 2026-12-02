#pragma once

// Included after MotionCommand is declared in MotionCore.h. The dedicated
// positioningOperation tag keeps this private payload out of other lanes.
#include "NCXYZFeedScope.h"

#include <array>
#include <cmath>

namespace MotionPositionHelix
{
constexpr unsigned AxisCount = 4U;

struct Plan
{
    std::array<double, AxisCount> startPulse{};
    std::array<double, AxisCount> ppu{};
    std::array<double, AxisCount> startNative{}; // Machine mm/degrees, C unwrapped.
    std::array<double, AxisCount> endNative{};
    double feed = 0.0; // Authored F in mm/min, zero only when omitted.
    double lead = 0.0; // Signed K in mm/rev.
};

inline bool IsCode(int code) noexcept { return code == 34 || code == 35; }

inline bool Frame(const NCTranslationSnapshot& frame) noexcept
{
    if (!IsNCTranslationSnapshotValid(frame) || !IsNCXYZFeedAxisScopeValid(frame.axisIdentity) ||
        frame.unitsMode != 21 || frame.polarMode != 15 || frame.cutterMode != 40 ||
        frame.rotationMode != 69 || frame.scalingMode != 50 || frame.mirrorMask != 0U ||
        NCTranslationHasWorkPlaneRotation(frame) || frame.axisIdentity.eccentricEnabled != 0U)
        return false;

    const auto& identity = frame.axisIdentity;
    for (unsigned slot = 0U; slot < AxisCount; ++slot)
    {
        const bool rotary = slot == 3U;
        if (!identity.exists[slot] || identity.address[slot] != "XYZC"[slot] ||
            identity.nativeUnit[slot] != (rotary ? 2U : 1U) ||
            identity.axisType[slot] != (rotary ? 1U : 0U))
            return false;
    }
    return true;
}

inline double XYZLength(const std::array<double, AxisCount>& start,
    const std::array<double, AxisCount>& end) noexcept
{
    return std::hypot(std::hypot(end[0] - start[0], end[1] - start[1]), end[2] - start[2]);
}

inline double XYZLength(const Plan& plan) noexcept { return XYZLength(plan.startNative, plan.endNative); }

inline bool EndC(double start, double distance, double lead, double& end) noexcept
{
    if (!std::isfinite(start) || !std::isfinite(distance) || distance <= 0.0 ||
        !std::isfinite(lead) || lead == 0.0)
        return false;
    const double travel = (distance / lead) * 360.0;
    const double target = start + travel;
    const double formed = target - start;
    if (!std::isfinite(travel) || !std::isfinite(target) || !std::isfinite(formed) ||
        travel == 0.0 || formed == 0.0 || std::fabs(formed - travel) > std::fabs(travel) / 64.0)
        return false;
    end = target;
    return true;
}

inline bool ValidLead(const Plan& plan, double length) noexcept
{
    double end = 0.0;
    return std::isfinite(plan.feed) && plan.feed >= 0.0 &&
        EndC(plan.startNative[3], length, plan.lead, end) && end == plan.endNative[3];
}

inline bool Target(const Plan& plan, unsigned slot, const AxisContext& axis, double& pulse) noexcept
{
    if (slot >= AxisCount || !axis.isExist || axis.isVirtualAxis ||
        axis.axisIndex != static_cast<int>(slot) ||
        axis.axisType != (slot < 3U ? AxisType::LINEAR : AxisType::ROTARY) ||
        !std::isfinite(axis.finalLead) || axis.finalLead <= 0.0 ||
        !std::isfinite(axis.resolution_PPR) || axis.resolution_PPR <= 0.0)
        return false;

    const double ppu = axis.resolution_PPR / axis.finalLead;
    const double start = plan.startNative[slot];
    const double end = plan.endNative[slot];
    const double startPulse = plan.startPulse[slot];
    if (!std::isfinite(ppu) || ppu <= 0.0 || ppu != plan.ppu[slot] ||
        !std::isfinite(start) || !std::isfinite(end) || !std::isfinite(startPulse) ||
        (start * ppu != startPulse && startPulse / ppu != start &&
            startPulse * axis.finalLead / axis.resolution_PPR != start))
        return false;

    // Inactive axes retain their exact sampled pulses. C always preserves
    // its full signed rotation, regardless of rotaryModulo/useShortestPath.
    const double candidate = end == start ? startPulse : end * ppu;
    if (!std::isfinite(candidate) || !std::isfinite(candidate - startPulse))
        return false;
    pulse = candidate;
    return true;
}

inline void Stamp(MotionCommand& command, const Plan& plan) noexcept
{
    for (unsigned slot = 0U; slot < AxisCount; ++slot)
    {
        command.mem_startPos[slot] = plan.startPulse[slot];
        command.mem_startPos[slot + AxisCount] = plan.startNative[slot];
        command.mem_ratio[slot] = plan.ppu[slot];
        command.mem_ratio[slot + AxisCount] = plan.endNative[slot];
    }
    command.mem_radius = plan.feed;
    command.mem_totalAngle = plan.lead;
}

inline Plan Read(const MotionCommand& command) noexcept
{
    Plan plan{};
    for (unsigned slot = 0U; slot < AxisCount; ++slot)
    {
        plan.startPulse[slot] = command.mem_startPos[slot];
        plan.startNative[slot] = command.mem_startPos[slot + AxisCount];
        plan.ppu[slot] = command.mem_ratio[slot];
        plan.endNative[slot] = command.mem_ratio[slot + AxisCount];
    }
    plan.feed = command.mem_radius;
    plan.lead = command.mem_totalAngle;
    return plan;
}

inline bool Source(const MotionCommand& command) noexcept
{
    const auto& frame = command.sourceTranslation;
    if (!IsCode(command.positioningOperation) || command.mode != InterpolationMode::LINEAR ||
        command.axisCount != static_cast<int>(AxisCount) ||
        command.commandPathMode != MotionCommandPathMode::EXACT_STOP ||
        command.execution.source != MotionCommandSource::NC_MEMORY ||
        command.ownerLease.owner != MotionOwner::AUTO || !command.ownerLease.IsValid() ||
        !Frame(frame) || command.sourceWCS != frame.wcsCode ||
        command.sourceIsAbsoluteMode != (frame.distanceMode == 90) ||
        command.sourcePlaneMode != frame.rotationPlane ||
        command.sourceToolLengthMode != frame.toolLengthMode || command.sourceHCode != frame.toolHCode ||
        command.sourceG168Active != (frame.workMode == 168) || command.sourceWCode != frame.workWCode ||
        command.sourceToolRadiusMode != 40 || command.sourceDCode != 0 ||
        command.sourceG68Active || command.sourceG68Angle != 0.0 ||
        command.sourceG51Active || command.sourceScaleRatio != 1.0 ||
        command.sourceMirrorMask != 0U || command.sourceG16Active || command.sourceG162Active ||
        command.cncFeedLookahead || command.cncCornerBlend || command.cncPrefixVelocityPPS != 0.0 ||
        command.pathCorePlanarCircle || command.pathCoreFullCircle ||
        command.pathCoreRetainedTraversal || command.pathCoreRetainedReverse ||
        command.pathCoreFeedExactStop || command.pathCoreRotaryFeedExactStop ||
        command.pathCoreZCFeedExactStop || command.pathCoreXYZCFeedExactStop ||
        command.pathCoreXYZCUVFeedExactStop || command.pathCoreEccentricCFeedExactStop ||
        command.replayTerminalAlreadyPublished || command.mem_enableTransform ||
        command.g80EdgeFind || command.g76SphereAir || command.edmSpindleAxisMask != 0U ||
        command.edm173G76Gap || command.edm173ChildOrdinal != 0U || command.edm173ChildCount != 0U ||
        command.edm149ZOnlyCommissioning || command.edm150XYZOnlyCommissioning || command.edm154SparseCommissioning)
        return false;

    for (unsigned slot = 0U; slot < AxisCount; ++slot)
        if (command.axisIndices[slot] != static_cast<int>(slot)) return false;
    return true;
}
}
