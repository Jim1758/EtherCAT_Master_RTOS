#include "G76BatchReceiptAlarm.h"
#include "MotionCore.h"
#include "NCG76StartDiagnostic.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include <windows.h>
#include <rtapi.h>

namespace
{
    // Same native-tail seal as G00; this translation unit owns no new RT state.
    std::uint64_t ReferencePairTailFingerprint(
        const std::array<double, MAX_AXES>& pulse, const double* mcs,
        double rapidOverride) noexcept
    {
        std::uint64_t fingerprint = MOTION_QUEUE_TAIL_FINGERPRINT_SEED;
        const auto fold = [&fingerprint](double value)
        {
            std::uint64_t bits = 0ULL;
            static_assert(sizeof(bits) == sizeof(value), "Native tail double size.");
            std::memcpy(&bits, &value, sizeof(bits));
            fingerprint = (fingerprint ^ bits) * 1099511628211ULL;
        };
        for (int axis = 0; axis < MAX_AXES; ++axis)
        {
            fold(mcs != nullptr ? mcs[axis] : 0.0);
            fold(pulse[static_cast<std::size_t>(axis)]);
        }
        fold(rapidOverride);
        return fingerprint;
    }
}

void MotionCore::G28_Move(const std::vector<int>& axes,
    const std::vector<double>& nativeTargets,
    const std::vector<double>* intermediateTargets, BufferMode mode)
{
    // The legacy void API has no native-MCS transaction/capture contract.
    // Only the explicit NC pair API below may publish two reference legs.
    if (intermediateTargets != nullptr)
    {
        MotionCommand rejected{};
        rejected.mode = InterpolationMode::LINEAR;
        rejected.sourceLinePC = m_pendingSourcePC;
        rejected.commandPathMode = MotionCommandPathMode::EXACT_STOP;
        RejectInvalidProducerMotionCommand(rejected, GetCurrentExecutionEpoch(),
            m_pendingCommandSource.load(std::memory_order_acquire),
            GetMotionOwnerLease(), nullptr, nullptr);
        return;
    }
    (void)TryG00MoveInternal(axes, nativeTargets, mode,
        MotionCommandPathMode::EXACT_STOP, G00_overrideRatio,
        nullptr, false, nullptr, false, false, 28);
}

bool MotionCore::TryReferencePositionPairTransactionalTail(
    const std::vector<int>& axes,
    const std::vector<double>& intermediateNativeTargets,
    const std::vector<double>& finalNativeTargets,
    std::uint32_t intermediateMask, int profileCode,
    double* commandedMCSTail)
{
    const MotionExecutionEpoch plannedEpoch = GetCurrentExecutionEpoch();
    const MotionOwnerLease plannedOwner = GetMotionOwnerLease();
    const MotionCommandSource source = m_pendingCommandSource.load(std::memory_order_acquire);
    const double rapidOverride = G00_overrideRatio;
    MotionQueueTailCommitReceipt receipt{};
    receipt.transactionSequence = AllocateQueueTailTransactionSequence();
    receipt.attempted = true;
    receipt.beforeFingerprint = ReferencePairTailFingerprint(
        m_g00ProducerQueueTailPulse, commandedMCSTail, rapidOverride);
    receipt.committedFingerprint = receipt.beforeFingerprint;

    const auto reject = [&](bool invalid, bool formal, MotionRejectReason reason) -> bool
    {
        if (formal)
        {
            MotionCommand command{};
            command.mode = InterpolationMode::LINEAR;
            command.sourceLinePC = m_pendingSourcePC;
            command.commandPathMode = MotionCommandPathMode::EXACT_STOP;
            if (reason == MotionRejectReason::INVALID_GEOMETRY)
                RejectInvalidProducerMotionCommand(command, GetCurrentExecutionEpoch(),
                    source, GetMotionOwnerLease(), &receipt.identity, &receipt.ownerLease);
            else
                RejectNonGeometryProducerMotionCommand(command, GetCurrentExecutionEpoch(),
                    source, GetMotionOwnerLease(), reason, &receipt.identity, &receipt.ownerLease);
        }
        receipt.commandAccepted = false;
        receipt.commandedMCSCommitted = false;
        receipt.lastQueuedPulseCommitted = false;
        receipt.rapidOverrideCommitted = false;
        receipt.endpointExact = false;
        receipt.committedFingerprint = ReferencePairTailFingerprint(
            m_g00ProducerQueueTailPulse, commandedMCSTail, G00_overrideRatio);
        receipt.preservedOnReject = receipt.committedFingerprint == receipt.beforeFingerprint;
        receipt.accountingValid = receipt.preservedOnReject;
        PublishQueueTailTransactionReceipt(receipt, invalid);
        return false;
    };

    if (m_pContexts == nullptr || m_pCoordMgr == nullptr || commandedMCSTail == nullptr ||
        m_pContexts->size() > static_cast<std::size_t>(MAX_AXES) ||
        (profileCode != 28 && profileCode != 30 && profileCode != 32) ||
        axes.empty() || axes.size() > static_cast<std::size_t>(MAX_AXES) ||
        axes.size() != intermediateNativeTargets.size() || axes.size() != finalNativeTargets.size() ||
        intermediateMask == 0U || (intermediateMask >> MAX_AXES) != 0U ||
        !std::isfinite(rapidOverride) || rapidOverride < 0.0)
        return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
    if (plannedEpoch == MOTION_EXECUTION_EPOCH_INVALID)
        return reject(false, true, MotionRejectReason::STALE_EPOCH);
    if (!plannedOwner.IsValid() || plannedOwner.owner != MotionOwner::AUTO ||
        source != MotionCommandSource::NC_MEMORY)
        return reject(false, true, MotionRejectReason::OWNER_CONFLICT);

    // Native reference targets do not apply transformations. A frozen source
    // remains an identity/handoff proof, and keeps the existing XYZ-only gate.
    if (!m_pendingIsAbsoluteMode || m_pendingPlaneMode != 17 ||
        m_pendingTranslation.unitsMode != 21 ||
        m_pendingToolMode != 49 || m_pendingHCode != 0 ||
        m_pendingToolRadMode != 40 || m_pendingDCode != 0 || m_pendingG162Active ||
        m_pendingG68Active || m_pendingG168Active || m_pendingWCode != 0 ||
        m_pendingG51Active || m_pendingMirrorMask != 0U || m_pendingG16Active ||
        !IsPendingFixedTranslationSourceAllowed() || HasPendingSafetyOrRecoveryRequests() ||
        !IsGroupDone() || GetQueueSize() != 0U || GetCommandIngressSize() != 0U ||
        GetCommandReplaySize() != 0U ||
        !HasExactExecutionDrainAcknowledgement(plannedEpoch, plannedOwner) ||
        (!IsNCTranslationSnapshotEmpty(m_pendingTranslation) &&
            CheckG53NativeHandoff(m_pendingTranslation, plannedEpoch, plannedOwner) !=
                MotionNCTranslationTransitionResult::ACCEPTED) ||
        !m_programBlockMotionCaptureActive || m_programBlockMotionCapture.overflow ||
        m_programBlockMotionCapture.count != 0U)
        return reject(false, true, MotionRejectReason::NOT_READY);

    std::array<double, MAX_AXES> startPulse{};
    std::array<double, MAX_AXES> stagedPulse{};
    std::array<double, MAX_AXES> stagedMCS{};
    std::uint32_t enabledMask = 0U;
    for (int axisIndex = 0; axisIndex < MAX_AXES; ++axisIndex)
    {
        const std::size_t axisSlot = static_cast<std::size_t>(axisIndex);
        stagedMCS[axisSlot] = commandedMCSTail[axisIndex];
        if (axisSlot >= m_pContexts->size() || !(*m_pContexts)[axisSlot].isExist) continue;
        // Exactly one logical-position load per enabled axis for both legs.
        startPulse[axisSlot] = (*m_pContexts)[axisSlot].logicalCmdPos.Load();
        if (!std::isfinite(startPulse[axisSlot]))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        enabledMask |= 1U << static_cast<unsigned>(axisIndex);
    }
    if (enabledMask == 0U || (intermediateMask & ~enabledMask) != 0U)
        return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);

    std::vector<double> firstPulse(axes.size(), 0.0);
    std::vector<double> finalPulse(axes.size(), 0.0);
    std::uint32_t selectedMask = 0U;
    double groupAcc = 0.0, groupDec = 0.0;
    double squaredPulse[2] = {}, squaredUnit[2] = {}, maxTime[2] = {};
    bool displaced[2] = {};
    for (std::size_t slot = 0U; slot < axes.size(); ++slot)
    {
        const int index = axes[slot];
        if (index < 0 || index >= MAX_AXES || index >= static_cast<int>(m_pContexts->size()))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        const std::size_t axisSlot = static_cast<std::size_t>(index);
        const std::uint32_t bit = 1U << static_cast<unsigned>(index);
        const AxisContext& axis = (*m_pContexts)[axisSlot];
        if ((selectedMask & bit) != 0U || !axis.isExist || axis.axisIndex != index ||
            (axis.axisType != AxisType::LINEAR && axis.axisType != AxisType::ROTARY &&
                axis.axisType != AxisType::ROTARY_CONTINUOUS) ||
            !std::isfinite(intermediateNativeTargets[slot]) || !std::isfinite(finalNativeTargets[slot]))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        selectedMask |= bit;
        if (!axis.isHomed)
        {
            AlarmManager::GetInstance().Trigger(AlarmManager::axis_is_not_Homed, m_pendingSourcePC, index);
            return reject(false, true, MotionRejectReason::NOT_READY);
        }

        const double acc = profileCode == 28 ? axis.G28_acc_time :
            profileCode == 30 ? axis.G30_acc_time : axis.G32_acc_time;
        const double dec = profileCode == 28 ? axis.G28_dec_time :
            profileCode == 30 ? axis.G30_dec_time : axis.G32_dec_time;
        const double profilePPS = profileCode == 28 ? axis.G28_PPS :
            profileCode == 30 ? axis.G30_PPS : axis.G32_PPS;
        if (!std::isfinite(acc) || acc < 0.0 || !std::isfinite(dec) || dec < 0.0 ||
            !std::isfinite(profilePPS) || profilePPS <= 0.0 ||
            !std::isfinite(axis.maxVel_PPS) || axis.maxVel_PPS <= 0.0 ||
            !std::isfinite(axis.finalLead) || axis.finalLead <= 0.0 ||
            !std::isfinite(axis.resolution_PPR) || axis.resolution_PPR <= 0.0)
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        const double maxPPS = (std::min)(profilePPS, axis.maxVel_PPS);
        groupAcc = (std::max)(groupAcc, acc);
        groupDec = (std::max)(groupDec, dec);
        const bool shortest = axis.axisType == AxisType::ROTARY && axis.useShortestPath;
        double pulsePerUnit = 0.0;
        if (!TryGetMotionPulsePerUnit(axis.resolution_PPR, axis.finalLead, shortest, pulsePerUnit))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);

        const auto withinTravel = [&](double target) -> bool
        {
            if (!std::isfinite(target)) return false;
            if (m_pCoordMgr->IsTargetWithinSoftwareTravelLimit(axis, target)) return true;
            AlarmManager::GetInstance().Trigger(m_pCoordMgr->GetSoftwareTravelLimitAlarmCode(
                axis, AlarmManager::PROGRAMMED_OVER_TRAVEL), m_pendingSourcePC, index);
            return false;
        };
        const bool intermediateSelected = (intermediateMask & bit) != 0U;
        const double authoredFirst = intermediateSelected ? intermediateNativeTargets[slot] :
            startPulse[axisSlot] / pulsePerUnit;
        if (!withinTravel(authoredFirst) || !withinTravel(finalNativeTargets[slot]))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);

        // Omitted intermediate words retain their exact sampled pulse. Do not
        // round-trip the native value or apply modulo to that stationary axis.
        firstPulse[slot] = startPulse[axisSlot];
        if (intermediateSelected &&
            !TryResolveMotionTargetPulse(startPulse[axisSlot], authoredFirst * pulsePerUnit,
                pulsePerUnit, shortest, axis.rotaryModulo, firstPulse[slot]))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        // The second rotary leg starts at the resolved, unwrapped first end.
        if (!TryResolveMotionTargetPulse(firstPulse[slot], finalNativeTargets[slot] * pulsePerUnit,
            pulsePerUnit, shortest, axis.rotaryModulo, finalPulse[slot]) ||
            !withinTravel(firstPulse[slot] / pulsePerUnit) ||
            !withinTravel(finalPulse[slot] / pulsePerUnit))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);

        if (shortest)
        {
            // The existing RT loader resolves rotary packets once more.
            // A half-turn rounded across its tie can otherwise reverse the
            // first leg and invalidate the planned start of the second leg.
            // Prove both transported endpoints are exact fixed points before
            // admission; never silently change the authored tie direction.
            double consumerFirst = 0.0, consumerFinal = 0.0;
            if (!TryResolveMotionTargetPulse(startPulse[axisSlot], firstPulse[slot],
                    pulsePerUnit, true, axis.rotaryModulo, consumerFirst) ||
                !TryResolveMotionTargetPulse(firstPulse[slot], finalPulse[slot],
                    pulsePerUnit, true, axis.rotaryModulo, consumerFinal) ||
                std::memcmp(&consumerFirst, &firstPulse[slot], sizeof(double)) != 0 ||
                std::memcmp(&consumerFinal, &finalPulse[slot], sizeof(double)) != 0)
                return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        }

        stagedPulse[axisSlot] = finalPulse[slot];
        // Keep the same authored-MCS / resolved-pulse convention as G00.
        stagedMCS[axisSlot] = finalNativeTargets[slot];
        const double from[2] = { startPulse[axisSlot], firstPulse[slot] };
        const double to[2] = { firstPulse[slot], finalPulse[slot] };
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const double pulseDistance = std::abs(to[leg] - from[leg]);
            const double unitDistance = pulseDistance / pulsePerUnit;
            displaced[leg] = displaced[leg] || pulseDistance > 0.0;
            squaredPulse[leg] += pulseDistance * pulseDistance;
            squaredUnit[leg] += unitDistance * unitDistance;
            maxTime[leg] = (std::max)(maxTime[leg], pulseDistance / maxPPS);
        }
    }
    if (selectedMask != enabledMask)
        return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
    receipt.axisMask = enabledMask;
    if (groupAcc < 0.001) groupAcc = 0.2;
    if (groupDec < 0.001) groupDec = 0.2;
    double velocity[2] = {};
    for (unsigned leg = 0U; leg < 2U; ++leg)
    {
        const double pulseDistance = std::sqrt(squaredPulse[leg]);
        const double unitDistance = std::sqrt(squaredUnit[leg]);
        if (maxTime[leg] > 0.0) velocity[leg] = pulseDistance / maxTime[leg];
        if (!std::isfinite(pulseDistance) || !std::isfinite(unitDistance) ||
            !std::isfinite(maxTime[leg]) || !std::isfinite(velocity[leg]) ||
            !std::isfinite(velocity[leg] / groupAcc) ||
            !std::isfinite(velocity[leg] / groupDec) ||
            // The existing RT linear loader requires at least 1 pulse/s
            // for a displaced leg. Reject both before leg one is admitted;
            // never raise the velocity above a configured per-axis cap.
            (displaced[leg] && velocity[leg] < 1.0))
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
    }
    // Prove the complete pair while neither leg has been published.
    if (m_CompEngine.IsXStagedProfileAdmitted())
    {
        double middleX = startPulse[0];
        for (std::size_t slot = 0; slot < axes.size(); ++slot)
            if (axes[slot] == 0) middleX = firstPulse[slot];
        if (!IsCalibratedPositioningXTravelAllowed(m_pendingTranslation, startPulse[0], middleX) ||
            !IsCalibratedPositioningXTravelAllowed(m_pendingTranslation, middleX, stagedPulse[0]))
        {
            AlarmManager::GetInstance().Trigger(AlarmManager::PROGRAMMED_OVER_TRAVEL, m_pendingSourcePC, 0);
            return reject(true, true, MotionRejectReason::INVALID_GEOMETRY);
        }
    }
    const std::uint64_t stagedFingerprint = ReferencePairTailFingerprint(
        stagedPulse, stagedMCS.data(), rapidOverride);

    // EDM280: both private packets retain the ORIGINAL reference operation,
    // including the intermediate leg. G32's no-short-stop policy must not be
    // lost by treating its first leg as an ordinary G00.
    using CollisionOperation = EDMShortCircuitProtection::Operation;
    const CollisionOperation operation = profileCode == 28 ? CollisionOperation::G28 :
        profileCode == 30 ? CollisionOperation::G30 : CollisionOperation::G32;
    const std::uint8_t positioningOperation = static_cast<std::uint8_t>(operation);
    MotionCommand first{}, second{};
    if (!TryLineMove(axes, firstPulse, velocity[0], groupAcc, groupDec,
        BufferMode::ABORTING, MotionCommandPathMode::EXACT_STOP,
        &receipt.identity, &receipt.ownerLease, plannedEpoch, &plannedOwner,
        false, nullptr, 0.0, false, &first,
        false, nullptr, false, nullptr, false, nullptr, false, nullptr,
        nullptr, positioningOperation) ||
        !TryLineMove(axes, finalPulse, velocity[1], groupAcc, groupDec,
            BufferMode::ABORTING, MotionCommandPathMode::EXACT_STOP,
            &receipt.identity, &receipt.ownerLease, plannedEpoch, &plannedOwner,
            false, nullptr, 0.0, false, &second,
            false, nullptr, false, nullptr, false, nullptr, false, nullptr,
            nullptr, positioningOperation))
        return reject(false, false, MotionRejectReason::NOT_READY);

    // Both complete packets and every endpoint are private at this boundary.
    // One producer owns the ring; its consumer can only increase free space.
    if (!m_Group.cmdQueue.ProducerHasCapacity(2U))
        return reject(false, true, MotionRejectReason::QUEUE_FULL);
    MotionExecutionEpoch publishedEpoch = MOTION_EXECUTION_EPOCH_INVALID;
    if (!TryPublishOwnerAuthorizedAbortingExecutionEpoch(source, plannedEpoch, plannedOwner, publishedEpoch))
    {
        const MotionRejectReason reason = !IsMotionOwnerLeaseCurrent(plannedOwner)
            ? MotionRejectReason::OWNER_CONFLICT : GetCurrentExecutionEpoch() != plannedEpoch
            ? MotionRejectReason::STALE_EPOCH : MotionRejectReason::NOT_READY;
        return reject(false, true, reason);
    }
    AssignExecutionIdentity(first, publishedEpoch, source, plannedOwner);
    AssignExecutionIdentity(second, publishedEpoch, source, plannedOwner);
    receipt.identity = second.execution;
    receipt.ownerLease = second.ownerLease;
    if (!TryEnqueueMotionCommandPair(first, second))
        return reject(false, false, MotionRejectReason::NOT_READY);

    const auto tupleStable = [&]() -> bool
    {
        const std::uint64_t ownerState1 = m_motionOwnerState.load(std::memory_order_acquire);
        const MotionExecutionEpoch epoch1 = GetCurrentExecutionEpoch();
        const MotionOwnerLease owner1 = UnpackMotionOwnerState(ownerState1);
        const MotionExecutionEpoch epoch2 = GetCurrentExecutionEpoch();
        const std::uint64_t ownerState2 = m_motionOwnerState.load(std::memory_order_acquire);
        const MotionOwnerLease owner2 = UnpackMotionOwnerState(ownerState2);
        return first.execution.IsAssigned() && second.execution.IsAssigned() &&
            first.execution.segmentId != second.execution.segmentId &&
            first.execution.epoch == second.execution.epoch &&
            first.execution.sourceBlockId == second.execution.sourceBlockId &&
            first.execution.source == source && second.execution.source == source &&
            first.ownerLease.Matches(plannedOwner) && second.ownerLease.Matches(plannedOwner) &&
            epoch1 == publishedEpoch && epoch2 == publishedEpoch &&
            owner1.IsValid() && owner2.IsValid() && owner1.Matches(plannedOwner) &&
            owner2.Matches(plannedOwner) && ownerState1 == ownerState2 &&
            !UnpackMotionOwnerSafetyHandshake(ownerState2) &&
            UnpackMotionOwnerSafetyRequestTicket(ownerState2) ==
                m_safetyRequestAcknowledgedTicket.load(std::memory_order_acquire);
    };
    const auto failAcceptedCommit = [&](bool assigned, int alarmCode) -> bool
    {
        // Admission is atomic, not completion: later HOLD/RESET may stop either
        // leg. Any post-admission drift invalidates the future-tail seal.
        m_g00ProducerQueueTailEpoch = MOTION_EXECUTION_EPOCH_INVALID;
        m_g00ProducerQueueTailOwnerLease = MotionOwnerLease{};
        m_g00ProducerQueueTailValidMask = 0U;
        receipt.commandAccepted = true;
        receipt.commandedMCSCommitted = assigned;
        receipt.lastQueuedPulseCommitted = assigned;
        receipt.rapidOverrideCommitted = assigned;
        receipt.preservedOnReject = false;
        receipt.endpointExact = false;
        receipt.accountingValid = false;
        receipt.committedFingerprint = assigned ? stagedFingerprint : receipt.beforeFingerprint;
        PublishQueueTailTransactionReceipt(receipt, false);
        (void)TryPublishGroupMappingIntegrityAlarmRequest(GetCurrentExecutionEpoch(), alarmCode);
        RequestEmergencyStopAllAxes();
        return false;
    };
    if (!tupleStable()) return failAcceptedCommit(false, AlarmManager::GROUP_POST_ACCEPT_STALE);
    bool captureMatches = m_programBlockMotionCaptureActive &&
        !m_programBlockMotionCapture.overflow && m_programBlockMotionCapture.count == 2U;
    if (captureMatches)
    {
        const MotionCommand* commands[2] = { &first, &second };
        for (unsigned leg = 0U; leg < 2U; ++leg)
        {
            const MotionProgramBlockSubmission& captured = m_programBlockMotionCapture.submissions[leg];
            const MotionExecutionIdentity& identity = commands[leg]->execution;
            captureMatches = captureMatches && captured.producerAccepted &&
                captured.immediateRejectReason == MotionRejectReason::NONE &&
                captured.commandPathMode == MotionCommandPathMode::EXACT_STOP &&
                captured.translationGeneration == m_pendingTranslation.generation &&
                captured.identity.epoch == identity.epoch && captured.identity.segmentId == identity.segmentId &&
                captured.identity.sourceBlockId == identity.sourceBlockId && captured.identity.source == identity.source;
        }
    }
    if (!captureMatches || !IsPendingFixedTranslationSourceAllowed() ||
        (!IsNCTranslationSnapshotEmpty(m_pendingTranslation) && !MatchesNCTranslation(m_pendingTranslation)))
        return failAcceptedCommit(false, AlarmManager::GROUP_POST_ACCEPT_CAPTURE);

    // The pair's single release-store is its admission point. Commit only the
    // final endpoint; the intermediate endpoint never becomes a producer tail.
    m_g00ProducerQueueTailPulse = stagedPulse;
    for (int index = 0; index < MAX_AXES; ++index)
    {
        const std::size_t slot = static_cast<std::size_t>(index);
        if ((enabledMask & (1U << static_cast<unsigned>(index))) != 0U)
            (*m_pContexts)[slot].lastQueuedPulse.Store(stagedPulse[slot]);
        commandedMCSTail[index] = stagedMCS[slot];
    }
    m_g00ProducerQueueTailValidMask = enabledMask;
    G00_overrideRatio = rapidOverride;
    if (!tupleStable()) return failAcceptedCommit(true, AlarmManager::GROUP_POST_COMMIT_STALE);
    m_g00ProducerQueueTailEpoch = publishedEpoch;
    m_g00ProducerQueueTailOwnerLease = plannedOwner;
    if (!tupleStable()) return failAcceptedCommit(true, AlarmManager::GROUP_POST_COMMIT_STALE);

    receipt.commandAccepted = true;
    receipt.commandedMCSCommitted = true;
    receipt.lastQueuedPulseCommitted = true;
    receipt.rapidOverrideCommitted = true;
    receipt.preservedOnReject = false;
    receipt.endpointExact = true;
    receipt.accountingValid = true;
    receipt.committedFingerprint = stagedFingerprint;
    // Existing capture binding scans identities, so only leg two receives this
    // block's final-tail receipt. Both legs retain their independent ledgers.
    PublishQueueTailTransactionReceipt(receipt, false);
    RtPrintf("[REFERENCE][PAIR] g=%d epoch=%llu first=%llu second=%llu capture=2 tail=1\n",
        profileCode, static_cast<unsigned long long>(publishedEpoch),
        static_cast<unsigned long long>(first.execution.segmentId),
        static_cast<unsigned long long>(second.execution.segmentId));
    return true;
}

bool MotionCore::TryG76MoveTransactionalTail(const NCG76::NativePlan& plan,
    double* commandedMCSTail, MotionG76OrbitReceipt& result)
{
    // The only production caller is the NC G76 admission path, never the PDO callback.
    PrintNCG76StartCheckpoint("PRODUCER_ENTRY", m_pendingSourcePC);
    result.Clear();
    auto& receipt=result.tail;
    const auto plannedEpoch=GetCurrentExecutionEpoch();
    const auto plannedOwner=GetMotionOwnerLease();
    const auto source=m_pendingCommandSource.load(std::memory_order_acquire);
    const double rapidOverride=G00_overrideRatio;
    receipt.transactionSequence=AllocateQueueTailTransactionSequence();
    receipt.attempted=true;
    receipt.beforeFingerprint=ReferencePairTailFingerprint(m_g00ProducerQueueTailPulse,commandedMCSTail,rapidOverride);
    receipt.committedFingerprint=receipt.beforeFingerprint;
    const auto reject=[&](bool invalid,bool formal,MotionRejectReason reason,
        MotionG76AdmissionGate gate,int axis=-1,int segment=-1)->bool {
        result.rejectionGate=gate; result.rejectionAxis=axis; result.rejectionSegment=segment;
        result.rejectionReason=reason;
        if (formal) {
            MotionCommand command{}; command.mode=InterpolationMode::LINEAR;
            command.sourceLinePC=m_pendingSourcePC; command.commandPathMode=MotionCommandPathMode::EXACT_STOP;
            if (invalid) RejectInvalidProducerMotionCommand(command,GetCurrentExecutionEpoch(),source,
                GetMotionOwnerLease(),&receipt.identity,&receipt.ownerLease,
                G76GeometryGateAlarm(gate, AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY), axis);
            else RejectNonGeometryProducerMotionCommand(command,GetCurrentExecutionEpoch(),source,
                GetMotionOwnerLease(),reason,&receipt.identity,&receipt.ownerLease);
        }
        receipt.committedFingerprint=ReferencePairTailFingerprint(m_g00ProducerQueueTailPulse,commandedMCSTail,G00_overrideRatio);
        receipt.preservedOnReject=receipt.committedFingerprint==receipt.beforeFingerprint;
        receipt.accountingValid=receipt.preservedOnReject;
        PublishQueueTailTransactionReceipt(receipt,invalid);
        return false;
    };
    // Complete expansion/fixed-radius AIR plans opt into the existing fixed
    // W translation/yaw frame. Validation still rebuilds all 26 points; older
    // taper and retained B2 producers keep their original frame gate.
    const bool allowExpansionWork=NCG76::UsesExpansionAirWorkFrame264(plan.program);
    const bool allowFixedRadiusWork=NCG76::UsesFixedRadiusAirWorkFrame265(plan.program);
    const bool allowOrbitWork=allowExpansionWork || allowFixedRadiusWork;
    if (!NCG76::ValidNative(plan,allowOrbitWork,allowOrbitWork) ||
        !m_g76OrbitProducer || m_pContexts==nullptr || m_pCoordMgr==nullptr ||
        commandedMCSTail==nullptr || m_pContexts->size()<3U || m_pContexts->size()>MAX_AXES ||
        !std::isfinite(rapidOverride) || rapidOverride<0.0)
        return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::PLAN_INPUT);
    PrintNCG76StartCheckpoint("PRODUCER_PLAN_READY", m_pendingSourcePC);
    if (!plannedOwner.IsValid() || plannedOwner.owner!=MotionOwner::AUTO || source!=MotionCommandSource::NC_MEMORY ||
        !plannedEpoch || m_pendingSourcePC<0 || !IsMotionOwnerLeaseCurrent(plannedOwner))
        return reject(false,true,MotionRejectReason::OWNER_CONFLICT,MotionG76AdmissionGate::OWNER_SCOPE);
    const auto hold=GetFeedHoldStopSnapshot();
    if (!IsPendingFixedTranslationSourceAllowed() || !IsNCTranslationSnapshotValid(m_pendingTranslation) ||
        plan.translationGeneration!=m_pendingTranslation.generation ||
        !SameNCTranslationSnapshot(plan.translation,m_pendingTranslation) || !MatchesNCTranslation(m_pendingTranslation) ||
        m_pendingPlaneMode!=17 || m_pendingTranslation.rotationPlane!=17 || m_pendingToolRadMode!=40 ||
        m_pendingG16Active || m_pendingTranslation.polarMode!=15 ||
        (m_pendingG162Active && m_pendingToolMode!=49))
        return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::SOURCE_FRAME);
    if (HasPendingSafetyOrRecoveryRequests() || m_edm94.Active() || m_edm94Claim.load(std::memory_order_acquire)!=0ULL ||
        !IsGroupDone() || GetQueueSize()!=0U || GetCommandIngressSize()!=0U || GetCommandReplaySize()!=0U ||
        !HasExactExecutionDrainAcknowledgement(plannedEpoch,plannedOwner) ||
        !hold.groupDone || hold.groupActive || !hold.commandStopped || hold.groupFaulted || hold.groupEmergencyStopped ||
        hold.safetyOrRecoveryPending || hold.faultedAxes || hold.overrideZero ||
        !std::isfinite(hold.feedrateOverride) || hold.feedrateOverride!=1.0)
        return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::RUNTIME_READY);
    if (!m_programBlockMotionCaptureActive || m_programBlockMotionCapture.overflow || m_programBlockMotionCapture.count!=0U)
        return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::CAPTURE_SCOPE);
    PrintNCG76StartCheckpoint("PRODUCER_SCOPE_READY", m_pendingSourcePC);
    auto& workspace=*m_g76OrbitProducer;
    workspace.startPulse.fill(0.0); workspace.stagedPulse.fill(0.0);
    result.startMCS=plan.startMCS; result.translationGeneration=plan.translationGeneration;
    result.count=plan.count; result.axisMask=7U;
    double groupAcc=0.0,groupDec=0.0;
    std::uint32_t enabledMask=0U;
    for (unsigned index=0U; index<MAX_AXES; ++index) {
        const auto slot=static_cast<std::size_t>(index);
        if (std::memcmp(&plan.startMCS[slot],&commandedMCSTail[index],sizeof(double))!=0)
            return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::START_MCS,static_cast<int>(index));
        workspace.stagedMCS[slot]=commandedMCSTail[index];
        if (slot>=m_pContexts->size() || !(*m_pContexts)[slot].isExist) continue;
        const auto& axis=(*m_pContexts)[slot];
        if (axis.axisIndex!=static_cast<int>(index) || (index<3U && axis.axisType!=AxisType::LINEAR) ||
            !std::isfinite(axis.finalLead) || axis.finalLead<=0.0 ||
            !std::isfinite(axis.resolution_PPR) || axis.resolution_PPR<=0.0)
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::AXIS_MAPPING,static_cast<int>(index));
        // Same native-feed HOME policy as existing G01: the normal CNC
        // hardware/software limit and safety gates remain authoritative.
        enabledMask|=1U<<index;
        const double sampled=axis.logicalCmdPos.Load();
        const double ppu=axis.resolution_PPR/axis.finalLead;
        if (!std::isfinite(sampled) || !std::isfinite(ppu) || ppu<=0.0)
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::AXIS_SCALE,static_cast<int>(index));
        const bool acceptedNative=m_g00ProducerQueueTailEpoch==plannedEpoch &&
            m_g00ProducerQueueTailOwnerLease.Matches(plannedOwner) && (m_g00ProducerQueueTailValidMask&(1U<<index))!=0U &&
            m_g00ProducerQueueTailPulse[slot]==sampled;
        // Match the existing G01/START native basis contract in both exact
        // conversion directions. A legitimate inverse conversion need not
        // round-trip through multiplication to the identical pulse double.
        double sampledNative=sampled*axis.finalLead/axis.resolution_PPR;
        if (axis.axisType==AxisType::ROTARY && std::isfinite(axis.rotaryModulo) && axis.rotaryModulo>0.0) {
            sampledNative=std::fmod(sampledNative,axis.rotaryModulo);
            if (sampledNative<0.0) sampledNative+=axis.rotaryModulo;
        }
        if (plan.startMCS[slot]*ppu!=sampled && !acceptedNative &&
            !(std::isfinite(sampledNative) && sampledNative==plan.startMCS[slot]))
            return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::NATIVE_BASELINE,static_cast<int>(index));
        if (m_pCoordMgr->GetInvalidSoftwareTravelLimitMask(axis)!=0U) {
            AlarmManager::GetInstance().Trigger(AlarmManager::SOFTWARE_TRAVEL_LIMIT_INVALID_CONFIG,m_pendingSourcePC,static_cast<int>(index));
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::TRAVEL_CONFIG,static_cast<int>(index));
        }
        if (!m_pCoordMgr->IsTargetWithinSoftwareTravelLimit(axis,plan.startMCS[slot])) {
            AlarmManager::GetInstance().Trigger(m_pCoordMgr->GetSoftwareTravelLimitAlarmCode(axis,
                AlarmManager::PROGRAMMED_OVER_TRAVEL),m_pendingSourcePC,static_cast<int>(index));
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::TRAVEL_START,static_cast<int>(index));
        }
        workspace.startPulse[slot]=workspace.stagedPulse[slot]=sampled;
        result.pulsePerUnit[slot]=ppu;
        if (index<3U) {
            if (!std::isfinite(axis.maxVel_PPS) || axis.maxVel_PPS<=0.0 ||
                !std::isfinite(axis.G00_acc_time) || axis.G00_acc_time<0.0 ||
                !std::isfinite(axis.G00_dec_time) || axis.G00_dec_time<0.0)
                return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::AXIS_DYNAMICS,static_cast<int>(index));
            groupAcc=(std::max)(groupAcc,axis.G00_acc_time); groupDec=(std::max)(groupDec,axis.G00_dec_time);
        }
    }
    if ((enabledMask&7U)!=7U) return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::AXIS_MAPPING);
    if (groupAcc<0.001) groupAcc=0.2;
    if (groupDec<0.001) groupDec=0.2;
    result.startPulse=workspace.startPulse; result.validAxisMask=enabledMask; receipt.axisMask=enabledMask;
    for (unsigned segment=0U; segment<plan.count; ++segment) {
        double lengthMM=0.0,lengthPulse=0.0,maxTime=0.0;
        for (unsigned axisIndex=0U; axisIndex<MAX_AXES; ++axisIndex) {
            const auto slot=static_cast<std::size_t>(axisIndex);
            const auto& endpoint=plan.pointsMCS[segment];
            if (slot>=m_pContexts->size() || !(*m_pContexts)[slot].isExist) continue;
            const auto& axis=(*m_pContexts)[slot];
            if (!m_pCoordMgr->IsTargetWithinSoftwareTravelLimit(axis,endpoint[slot])) {
                AlarmManager::GetInstance().Trigger(m_pCoordMgr->GetSoftwareTravelLimitAlarmCode(axis,
                    AlarmManager::PROGRAMMED_OVER_TRAVEL),m_pendingSourcePC,static_cast<int>(axisIndex));
                return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::TRAVEL_ENDPOINT,static_cast<int>(axisIndex),static_cast<int>(segment));
            }
            if (axisIndex>=3U) continue;
            const double previous=segment?plan.pointsMCS[segment-1U][slot]:plan.startMCS[slot];
            const double target=endpoint[slot]==previous?workspace.stagedPulse[slot]:
                endpoint[slot]==plan.startMCS[slot]?workspace.startPulse[slot]:endpoint[slot]*result.pulsePerUnit[slot];
            if (!std::isfinite(target)) return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::POINT_CONVERSION,static_cast<int>(axisIndex),static_cast<int>(segment));
            const double deltaPulse=target-workspace.stagedPulse[slot];
            lengthMM=std::hypot(lengthMM,deltaPulse/result.pulsePerUnit[slot]);
            lengthPulse=std::hypot(lengthPulse,deltaPulse);
            maxTime=(std::max)(maxTime,std::fabs(deltaPulse)/axis.maxVel_PPS);
            workspace.targetPulse[slot]=target;
        }
        const double seconds=lengthMM/(plan.feedMmMin[segment]/60.0);
        const double duration=(std::max)(seconds,maxTime);
        const double velocity=lengthPulse/duration;
        if (!(lengthMM>0.0) || !std::isfinite(lengthMM) || !std::isfinite(lengthPulse) ||
            !std::isfinite(duration) || duration<=0.0 || !std::isfinite(velocity) || velocity<1.0 ||
            !std::isfinite(velocity/groupAcc) || !std::isfinite(velocity/groupDec))
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::POINT_DYNAMICS,-1,static_cast<int>(segment));
        if (!TryLineMove(workspace.axes,workspace.targetPulse,velocity,groupAcc,groupDec,
            BufferMode::ABORTING,MotionCommandPathMode::EXACT_STOP,&receipt.identity,&receipt.ownerLease,
            plannedEpoch,&plannedOwner,false,nullptr,0.0,false,&workspace.commands[segment]))
            return reject(false,false,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::LINE_STAGE,-1,static_cast<int>(segment));
        // FIX14: G76 is a contour feed, including legs inside the physical
        // settling window. Reuse the existing immutable retained LINE
        // transport so every nonzero leg interpolates at its admitted F.
        // This is the same native-compound marker already used by G76 B2.
        auto& command=workspace.commands[segment];
        command.pathCoreRetainedTraversal=true;
        command.pathCoreRetainedReverse=false;
        command.mem_totalDist=lengthPulse;
        command.mem_transformOrigin[0]=0.0;
        command.mem_transformOrigin[1]=1.0;
        command.mem_transformOrigin[2]=2.0;
        if(allowOrbitWork && plan.translation.workMode==168)
        {
            // Disabled-transform storage carries source identity only. It
            // never reapplies WORK to these already transformed MCS points.
            for(unsigned row=0U;row<3U;++row)
                for(unsigned column=0U;column<3U;++column)
                    command.mem_transformMatrix[row][column]=0.0;
            command.mem_transformMatrix[0U][0U]=allowFixedRadiusWork?265.0:264.0;
            command.mem_transformMatrix[0U][1U]=1.0;
            command.mem_transformMatrix[0U][2U]=static_cast<double>(plan.modeP);
            command.mem_transformMatrix[1U][0U]=26.0;
            command.mem_transformMatrix[1U][1U]=static_cast<double>(segment+1U);
            command.mem_transformMatrix[2U][0U]=(allowFixedRadiusWork?2650000.0:2640000.0)+
                static_cast<double>(plan.modeP)*100.0+static_cast<double>(segment+1U);
        }
        for (unsigned axis=0U; axis<MAX_AXES; ++axis) {
            command.mem_startPos[axis]=workspace.stagedPulse[axis];
            command.mem_ratio[axis]=axis<3U?workspace.targetPulse[axis]:workspace.stagedPulse[axis];
        }
        for (unsigned axis=0U; axis<3U; ++axis) workspace.stagedPulse[axis]=workspace.targetPulse[axis];
        result.legEndPulse[segment]=workspace.stagedPulse;
        result.legEndMCS[segment]=plan.pointsMCS[segment];
    }
    workspace.stagedMCS=plan.pointsMCS[plan.count-1U];
    result.endMCS=workspace.stagedMCS; result.endPulse=workspace.stagedPulse;
    const auto stagedFingerprint=ReferencePairTailFingerprint(workspace.stagedPulse,workspace.stagedMCS.data(),rapidOverride);
    if (!m_Group.cmdQueue.ProducerHasCapacity(plan.count)) return reject(false,true,MotionRejectReason::QUEUE_FULL,MotionG76AdmissionGate::QUEUE_CAPACITY);
    // Diagnostic stages bracket publication; they deliberately perturb admission timing.
    PrintNCG76StartCheckpoint("PRODUCER_BATCH_STAGED", m_pendingSourcePC);
    MotionExecutionEpoch publishedEpoch=MOTION_EXECUTION_EPOCH_INVALID;
    if (!TryPublishOwnerAuthorizedAbortingExecutionEpoch(source,plannedEpoch,plannedOwner,publishedEpoch))
        return reject(false,true,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::EPOCH_COMMIT);
    PrintNCG76StartCheckpoint("PRODUCER_EPOCH_READY", m_pendingSourcePC);
    for (unsigned index=0U; index<plan.count; ++index) {
        AssignExecutionIdentity(workspace.commands[index],publishedEpoch,source,plannedOwner);
        result.identities[index]=workspace.commands[index].execution;
    }
    receipt.identity=result.identities[plan.count-1U]; receipt.ownerLease=result.ownerLease=plannedOwner;
    PrintNCG76StartCheckpoint("PRODUCER_IDENTITIES_READY", m_pendingSourcePC);
    // Qualify the exact assigned packets with the existing consumer checks
    // before any child becomes visible to the RT queue.
    for (unsigned segment=0U; segment<plan.count; ++segment)
        if (!IsG76MixedPreparedCommandGeometryValid(workspace.commands[segment]))
            return reject(true,true,MotionRejectReason::INVALID_GEOMETRY,MotionG76AdmissionGate::LINE_STAGE,-1,static_cast<int>(segment));
    // FIX16: identify the compiled producer after retained geometry qualification.
    RtPrintf("%s", "[EDM173_FIX16] event=G76_BUILD component=MotionCore_G28 revision=FIX16 includes=FIX14_RETAINED_LINEAR phase=BATCH_QUALIFIED discharge=0\n");
    if (!TryEnqueueMotionCommandBatch(workspace.commands.data(),plan.count,true))
        return reject(false,false,MotionRejectReason::NOT_READY,MotionG76AdmissionGate::QUEUE_PUBLISH);
    PrintNCG76StartCheckpoint("PRODUCER_QUEUE_RETURNED", m_pendingSourcePC);
    result.commandAccepted=receipt.commandAccepted=true;
    const auto tupleStable=[&]()->bool {
        const auto ownerState1=m_motionOwnerState.load(std::memory_order_acquire);
        const auto epoch1=GetCurrentExecutionEpoch();
        const auto owner1=UnpackMotionOwnerState(ownerState1);
        const auto epoch2=GetCurrentExecutionEpoch();
        const auto ownerState2=m_motionOwnerState.load(std::memory_order_acquire);
        const auto owner2=UnpackMotionOwnerState(ownerState2);
        return epoch1==publishedEpoch && epoch2==publishedEpoch && ownerState1==ownerState2 &&
            owner1.IsValid() && owner1.Matches(plannedOwner) && owner2.IsValid() && owner2.Matches(plannedOwner) &&
            !UnpackMotionOwnerSafetyHandshake(ownerState2) && UnpackMotionOwnerSafetyRequestTicket(ownerState2)==
                m_safetyRequestAcknowledgedTicket.load(std::memory_order_acquire);
    };
    const auto failAccepted=[&](bool committed,MotionG76AdmissionGate gate)->bool {
        result.rejectionGate=gate; result.rejectionReason=MotionRejectReason::NOT_READY;
        m_g00ProducerQueueTailEpoch=MOTION_EXECUTION_EPOCH_INVALID;
        m_g00ProducerQueueTailOwnerLease=MotionOwnerLease{}; m_g00ProducerQueueTailValidMask=0U;
        receipt.commandedMCSCommitted=receipt.lastQueuedPulseCommitted=committed;
        receipt.rapidOverrideCommitted=committed; receipt.preservedOnReject=false;
        receipt.endpointExact=receipt.accountingValid=false;
        receipt.committedFingerprint=committed?stagedFingerprint:receipt.beforeFingerprint;
        PublishQueueTailTransactionReceipt(receipt,false);
        (void)TryPublishGroupMappingIntegrityAlarmRequest(GetCurrentExecutionEpoch(),
            gate == MotionG76AdmissionGate::CAPTURE_BIND ? AlarmManager::GROUP_POST_ACCEPT_CAPTURE : AlarmManager::GROUP_POST_COMMIT_STALE); RequestEmergencyStopAllAxes();
        return false;
    };
    bool captureMatches=tupleStable() && m_programBlockMotionCaptureActive && !m_programBlockMotionCapture.overflow &&
        m_programBlockMotionCapture.count==plan.count;
    for (unsigned index=0U; captureMatches && index<plan.count; ++index) {
        const auto& command=workspace.commands[index]; const auto& captured=m_programBlockMotionCapture.submissions[index];
        captureMatches=command.execution.IsAssigned() && command.execution.epoch==publishedEpoch &&
            command.execution.source==source && command.execution.sourceBlockId==static_cast<MotionSourceBlockId>(m_pendingSourcePC) &&
            command.ownerLease.Matches(plannedOwner) && captured.producerAccepted &&
            captured.immediateRejectReason==MotionRejectReason::NONE && captured.commandPathMode==MotionCommandPathMode::EXACT_STOP &&
            captured.translationGeneration==plan.translationGeneration &&
            captured.identity.epoch==command.execution.epoch && captured.identity.segmentId==command.execution.segmentId &&
            captured.identity.sourceBlockId==command.execution.sourceBlockId && captured.identity.source==command.execution.source;
        for (unsigned prior=0U; captureMatches && prior<index; ++prior)
            captureMatches=result.identities[prior].segmentId!=command.execution.segmentId;
    }
    if (!captureMatches || !IsPendingFixedTranslationSourceAllowed() ||
        !SameNCTranslationSnapshot(plan.translation,m_pendingTranslation) || !MatchesNCTranslation(m_pendingTranslation))
        return failAccepted(false,MotionG76AdmissionGate::CAPTURE_BIND);
    PrintNCG76StartCheckpoint("PRODUCER_CAPTURE_VERIFIED", m_pendingSourcePC);
    result.captureBound=true;
    m_g00ProducerQueueTailPulse=workspace.stagedPulse;
    for (unsigned index=0U; index<MAX_AXES; ++index) {
        if ((enabledMask&(1U<<index))!=0U) (*m_pContexts)[index].lastQueuedPulse.Store(workspace.stagedPulse[index]);
        commandedMCSTail[index]=workspace.stagedMCS[index];
    }
    m_g00ProducerQueueTailValidMask=enabledMask; G00_overrideRatio=rapidOverride;
    if (!tupleStable()) return failAccepted(true,MotionG76AdmissionGate::POST_ACCEPT_TUPLE);
    m_g00ProducerQueueTailEpoch=publishedEpoch; m_g00ProducerQueueTailOwnerLease=plannedOwner;
    if (!tupleStable()) return failAccepted(true,MotionG76AdmissionGate::POST_ACCEPT_TUPLE);
    receipt.commandedMCSCommitted=receipt.lastQueuedPulseCommitted=receipt.rapidOverrideCommitted=true;
    receipt.endpointExact=receipt.accountingValid=true; receipt.preservedOnReject=false;
    receipt.committedFingerprint=stagedFingerprint;
    result.valid=result.tailCommitted=true;
    PublishQueueTailTransactionReceipt(receipt,false);
    return true;
}
