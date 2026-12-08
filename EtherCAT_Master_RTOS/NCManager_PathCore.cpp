// NC-0.2L.2AS / Path Core Shadow Implementation Unit Isolation.
// These eight NCManager method definitions are moved verbatim from AR.
// The existing caller, member layout and observer order are unchanged.
// This is a translation-unit boundary, NOT a thread, queue or lifecycle
// boundary. Same NC thread, live owners and no reentry still required.
// No source snapshot, new runtime state or validation shortcut is added.
// Compile this file exactly once together with the matching NCManager.cpp.
#include "NCManager.h"
#include "GMCodeHandlers.h"
#include "NCOrdinaryBlockAlarm.h"
#include "NCProgramControlAlarm.h"
#include "NCXYZFeedScope.h"
#include "NCPositionHelix.h"
#include "NCRotaryFeedScope.h"
#include "NCZCFeedScope.h"
#include "NCXYZCFeedScope.h"
#include "NCXYZCUVFeedScope.h"
#include "NCEccentricCFeedScope.h"
#include <cstdint>
#include <type_traits>
#include <cstring>
#include <limits>
#include <cmath>
#include <windows.h>
#include <rtapi.h>

// NC-0.2L.2AT / Split-Unit Link Pairing Guard.
// Link-only MSVC/COFF pairing of the two AS implementation units. Each unit
// contributes its own revisioned witness and requires the peer's witness.
// A partial AT/legacy-AS update must not silently link. detect_mismatch also
// rejects different TAGGED contract revisions; it does not hash source bytes.
// These non-exported empty symbols are never called by NC/CRT/PDO code. They
// are retained by /INCLUDE, not a callback, object or runtime registration.
// Keep both stamps in sync when changing this split-unit contract. Do not
// remove a witness or enable /FORCE:UNRESOLVED to bypass a missing-peer error.
// This is not a complete duplicate detector: extra untagged legacy objects,
// both-old files, or same-tag altered code still require source/SHA auditing.
#if defined(_MSC_VER)
#pragma detect_mismatch("NCPathCore.SplitPair", "AT1")
#if defined(_M_IX86)
#pragma comment(linker, "/include:_NCPathCoreSplit_AT1_ManagerWitness")
#else
#pragma comment(linker, "/include:NCPathCoreSplit_AT1_ManagerWitness")
#endif
extern "C" void __cdecl NCPathCoreSplit_AT1_PathCoreWitness() noexcept {}
#endif

#if defined(_MSC_VER)
#define NC_PATH_CORE_NOINLINE __declspec(noinline)
#elif defined(__GNUC__) || defined(__clang__)
#define NC_PATH_CORE_NOINLINE __attribute__((noinline))
#else
#define NC_PATH_CORE_NOINLINE
#endif

NC_PATH_CORE_NOINLINE
void NCManager::ObservePathCoreAcceptedReadAheadInput(
    const NCOrdinaryG00InflightRegistrationProof& proof,
    const NCPreparedHeadCutoverContext& context) noexcept
{
    // L.2A receives an already-created K.7 proof by reference and extracts
    // only scalar identity.  This observer has no return value and cannot
    // participate in Runtime, Gate, PC, Alarm or Motion control decisions.
    m_pathCoreInputContractShadow.ObserveAcceptedReadAhead(
        static_cast<std::uint64_t>(proof.session),
        static_cast<std::uint64_t>(proof.entrySequence),
        proof.dispatchId,
        static_cast<std::uint64_t>(proof.commitSequence),
        static_cast<std::uint64_t>(proof.identity.epoch),
        static_cast<std::uint64_t>(proof.identity.segmentId),
        static_cast<std::int32_t>(proof.sourcePC),
        static_cast<std::int32_t>(proof.sourceLineNumber));

    // L.2AN isolates the existing D geometry fence and argument temporaries.
    ObservePathCoreAcceptedGeometrySameThread(proof, context);

    // BN: one live commanded-value admission, with no control return or logging.
    AdmitPathCoreLiveRetentionSameThread(proof, context);

    // L.2AO confines the borrowed D/F pairs to their immediate consumers.
    // Both groups always run, including neutral/invalid input observations.
    ObservePathCoreCommittedLinkAndSegmentSameThread();
    ObservePathCoreLinkedSegmentRunBoundarySameThread();

    // L.2J derives only the component-wise commanded net displacement
    // between the proven L.2I run head and current tail. It stores no
    // endpoint list, path length or retrace information.
    m_pathCoreLinkedCommittedSegmentRunDisplacementShadow.
        ObserveLatestBoundarySameThread(
            m_pathCoreLinkedCommittedSegmentRunBoundaryShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunBoundaryShadow.
            GetNewestObservationSameThread(0U));

    // L.2K consumes only the newest two L.2J observations and classifies
    // current run-head/tail endpoint closure with scalar axis masks. It
    // stores no geometry array and cannot influence any control decision.
    m_pathCoreLinkedCommittedSegmentRunClosureShadow.
        ObserveLatestDisplacementSameThread(
            m_pathCoreLinkedCommittedSegmentRunDisplacementShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunDisplacementShadow.
            GetNewestObservationSameThread(0U));

    // L.2L consumes only the adjacent newest two proven L.2K closure
    // observations. It records scalar endpoint return-state transitions and
    // cannot preserve a path, issue Motion, or influence control decisions.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionShadow.
        ObserveImmediateClosureTransitionSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureShadow.
            GetNewestObservationSameThread(0U));

    // L.2M accumulates only scalar event-set coverage and saturating counts
    // from directly adjacent proven L.2L transitions. It stores no event
    // order, endpoint array, traversable path, or control-consumed state.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow.
        ObserveLatestTransitionSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionShadow.
            GetNewestObservationSameThread());

    // L.2N qualifies only scalar endpoint-state and direct return/reopen
    // coverage from adjacent proven L.2M summaries. It stores no transition
    // order, coordinates, path history, or control-consumed state.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow.
        ObserveLatestSummarySameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow.
            GetNewestObservationSameThread(0U));
    // L.2O compares only the newest adjacent L.2N qualifications after
    // exact same-interval proof. Scalar changes only; no control consumer.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow.
        ObserveLatestQualificationSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow.
            GetNewestObservationSameThread(0U));
    // L.2P checks the shared scalar projection of two adjacent L.2O
    // transitions, then describes pair-local qualification relations only.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow.
        ObserveImmediateQualificationTransitionPairSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow.
            GetNewestObservationSameThread(0U));
    // L.2Q validates the retained overlap of adjacent L.2P pairs.
    // Only scalar continuity identities and counts are retained.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow.
        ObserveImmediateQualificationTransitionPairContinuitySameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow.
            GetNewestObservationSameThread(0U));
    // L.2R counts locally consecutive proven Q certificates only.
    // Any unproven boundary clears the scalar accumulation.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow.
        ObserveLatestQualificationTransitionPairContinuitySameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow.
            GetNewestObservationSameThread(0U));
    // L.2S captures the observed R head and latest scalar references.
    // A missing head is never reconstructed from publication counts.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow.
        ObserveLatestQualificationTransitionPairContinuityRunSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow.
            GetNewestObservationSameThread(0U));
    // L.2T observes the two direct S certificate availability states.
    // Invalid or stale proof never becomes an availability-loss event.
    m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow.
        ObserveImmediateQualificationTransitionPairContinuityRunBoundaryAvailabilitySameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow.
            GetNewestObservationSameThread(0U));
    // L.2U proves only the shared identity/state of two adjacent T records.
    // Missing or invalid proof never becomes a loss/gain pair.
    m_pathCoreBoundaryAvailabilityTransitionPairShadow.
        ObserveImmediateBoundaryAvailabilityTransitionPairSameThread(
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow.
            GetNewestObservationSameThread(0U));
    // L.2V starts from two proven U certificates and extends only locally.
    // Rejected input clears the count; no interrupted run is bridged.
    m_pathCoreBoundaryAvailabilityTransitionPairRunShadow.
        ObserveImmediateBoundaryAvailabilityTransitionPairRunSameThread(
            m_pathCoreBoundaryAvailabilityTransitionPairShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreBoundaryAvailabilityTransitionPairShadow.
            GetNewestObservationSameThread(0U));
    // L.2W starts coverage only at an observed V head with both U sources.
    // A missed head or interruption never reconstructs earlier patterns.
    m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow.
        ObserveLatestBoundaryAvailabilityTransitionPairRunSameThread(
            m_pathCoreBoundaryAvailabilityTransitionPairRunShadow.
            GetNewestObservationSameThread(0U),
            m_pathCoreBoundaryAvailabilityTransitionPairShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreBoundaryAvailabilityTransitionPairShadow.
            GetNewestObservationSameThread(0U));
    // L.2X reports pattern additions only across a proven adjacent W pair.
    // A missing or invalid summary cannot prove loss or full-coverage exit.
    m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow.
        ObserveLatestBoundaryAvailabilityTransitionPairRunCoverageSameThread(
            m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow.
            GetNewestObservationSameThread(0U));
    // L.2Y describes only a proven local pair of X discovery transitions.
    // Shared summaries must bind; interruption never implies pattern loss.
    m_pathCoreRunCoverageTransitionPairShadow.
        ObserveLatestRunCoverageTransitionPairSameThread(
            m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow.
            GetNewestObservationSameThread(0U));
    // L.2Z starts at two proven Y records and extends only direct links.
    // Rejected observations clear the local count; no path length is implied.
    m_pathCoreRunCoverageTransitionPairRunShadow.
        ObserveLatestRunCoverageTransitionPairRunSameThread(
            m_pathCoreRunCoverageTransitionPairShadow.
            GetNewestObservationSameThread(1U),
            m_pathCoreRunCoverageTransitionPairShadow.
            GetNewestObservationSameThread(0U));
    // L.2AA retains only the observed first-Y coverage mask and its gain.
    // A missed Z head is unavailable; no later source reconstructs it.
    m_pathCoreRunCoverageBoundaryShadow.ObserveLatestRunCoverageBoundarySameThread(
        m_pathCoreRunCoverageTransitionPairRunShadow.GetNewestObservationSameThread(1U),
        m_pathCoreRunCoverageTransitionPairRunShadow.GetNewestObservationSameThread(0U));
    // L.2AB compares adjacent AA observations with exact diagnostic reasons.
    // This is boundary-certificate availability, without an execution claim.
    m_pathCoreRunCoverageBoundaryAvailabilityShadow.
        ObserveLatestRunCoverageBoundaryAvailabilitySameThread(
            m_pathCoreRunCoverageBoundaryShadow.GetNewestObservationSameThread(1U),
            m_pathCoreRunCoverageBoundaryShadow.GetNewestObservationSameThread(0U));
    // L.2AC validates the shared AA observation of two adjacent AB proofs.
    // This scalar pair does not retain an event list or execution history.
    m_pathCoreRunCoverageBoundaryAvailabilityPairShadow.
        ObserveLatestRunCoverageBoundaryAvailabilityPairSameThread(
            m_pathCoreRunCoverageBoundaryAvailabilityShadow.GetNewestObservationSameThread(1U),
            m_pathCoreRunCoverageBoundaryAvailabilityShadow.GetNewestObservationSameThread(0U));
    // L.2AD counts directly overlapping AC proofs in this observer only.
    // Availability loss/gain does not imply one common geometric run.
    m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow.
        ObserveImmediateRunCoverageBoundaryAvailabilityPairRunSameThread(
            m_pathCoreRunCoverageBoundaryAvailabilityPairShadow.GetNewestObservationSameThread(1U),
            m_pathCoreRunCoverageBoundaryAvailabilityPairShadow.GetNewestObservationSameThread(0U));
    // L.2AE checks current AD/AC/AB/AA semantic coherence and projects only
    // source AD's local certificate scope, never path/execution readiness.
    m_pathCoreCurrentProofScopeShadow.ObserveCurrentProofScopeSameThread(
        m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryAvailabilityPairShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryAvailabilityShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryShadow.GetNewestObservationSameThread());
    // L.2AF emits only a compact identity for the current AE-bound proof frontier.
    // It authorizes no path capture, queue operation, Motion action or B2 behavior.
    m_pathCoreProofFrontierShadow.ObserveProofFrontierSameThread(
        m_pathCoreCurrentProofScopeShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryAvailabilityPairShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryAvailabilityShadow.GetNewestObservationSameThread(),
        m_pathCoreRunCoverageBoundaryShadow.GetNewestObservationSameThread());
    // L.2AN isolates AI's temporary owner view from this long-lived frame.
    // Sampling, readback and compact publication remain in the same order.
    SamplePathCoreCurrentFrontierSameThread();
    // L.2AK consumes AJ once after AI; only a private diagnostic is retained.
    // The void probe result cannot participate in control/PC/Motion decisions.
    ProbePathCoreLastSampleReadbackSameThread();
    m_pathCoreInputHandoffCompactShadow.ObserveReadAheadInputEvent();
}

// NC-0.2L.2AO / Immediate-Pair Borrow-Scope Isolation.
// D is not published again while E/F borrow its two newest records. F is
// published before the next helper borrows its pair for G/H/I. Only const
// slot pointers are borrowed locally; no record, geometry, or history copy.
// These scopes are not locks, snapshots, epochs, or cross-thread protection.
// Keep E/F and G/H/I unconditional and ordered, even on rejected evidence.
// This preserves every predecessor proof fence and all later J->AF work.
NC_PATH_CORE_NOINLINE
void NCManager::ObservePathCoreCommittedLinkAndSegmentSameThread() noexcept
{
    // L.2E compares only the two newest L.2D records. Numeric endpoint
    // continuity and the opaque queue-tail seal remain orthogonal evidence;
    // neither this observer nor a mismatch can influence existing control.
    const NCPathCoreOrdinaryG00CommittedEndpointPairV1* const
        previousCommittedGeometry =
        m_pathCoreCommittedGeometryShadow.
        GetNewestObservationSameThread(1U);
    const NCPathCoreOrdinaryG00CommittedEndpointPairV1* const
        currentCommittedGeometry =
        m_pathCoreCommittedGeometryShadow.
        GetNewestObservationSameThread(0U);
    m_pathCoreCommittedGeometryLinkShadow.
        ObserveImmediatePairSameThread(
            previousCommittedGeometry,
            currentCommittedGeometry);

    // L.2F consumes only the newest proven L.2E relationship and forms a
    // bounded commanded endpoint-segment description. A neutral/invalid
    // result remains history-only and cannot affect the accepted G00 path.
    m_pathCoreLinkedCommittedSegmentShadow.
        ObserveLinkedCommittedPairSameThread(
            m_pathCoreCommittedGeometryLinkShadow.
            GetNewestObservationSameThread(),
            previousCommittedGeometry,
            currentCommittedGeometry);

    // NC-0.2L.2AV: first runtime consumer of AU, after current E/F publish.
    // Always replace the last diagnostic, including rejection; never gate
    // the following G->AF/AI/readback work or alter accepted motion/control.
    // No geometry is copied or retained here. The result ages immediately
    // when sources change and is not a current-proof/lifecycle token.
    m_pathCoreCommandedSegmentLastCheck =
        CheckPathCoreCurrentCommandedSegmentSameThread();
}

NC_PATH_CORE_NOINLINE
void NCManager::ObservePathCoreLinkedSegmentRunBoundarySameThread() noexcept
{
    // L.2G consumes only the newest two L.2F observations. It records one
    // immediate scalar continuity relation and cannot accumulate a path,
    // publish geometry, or influence any existing control decision.
    const NCPathCoreLinkedCommittedSegmentRecordV1* const
        previousLinkedCommittedSegment =
        m_pathCoreLinkedCommittedSegmentShadow.
        GetNewestObservationSameThread(1U);
    const NCPathCoreLinkedCommittedSegmentRecordV1* const
        currentLinkedCommittedSegment =
        m_pathCoreLinkedCommittedSegmentShadow.
        GetNewestObservationSameThread(0U);
    m_pathCoreLinkedCommittedSegmentPairShadow.
        ObserveImmediatePairSameThread(
            previousLinkedCommittedSegment,
            currentLinkedCommittedSegment);

    // L.2H reduces directly overlapping proven L.2G pairs to one scalar
    // run summary. It stores no endpoint arrays or per-segment history and
    // cannot become a traversable path or influence any control decision.
    m_pathCoreLinkedCommittedSegmentRunShadow.
        ObserveLatestPairSameThread(
            m_pathCoreLinkedCommittedSegmentPairShadow.
            GetNewestObservationSameThread());

    // L.2I consumes only the newest proven L.2H run, its source L.2G pair
    // and the same two L.2F segment observations. It retains only the run
    // head/tail commanded endpoints; no intermediate path is accumulated.
    m_pathCoreLinkedCommittedSegmentRunBoundaryShadow.
        ObserveLatestRunSameThread(
            m_pathCoreLinkedCommittedSegmentRunShadow.
            GetNewestObservationSameThread(),
            m_pathCoreLinkedCommittedSegmentPairShadow.
            GetNewestObservationSameThread(),
            previousLinkedCommittedSegment,
            currentLinkedCommittedSegment);

}

// L.2AN: the existing D observation, still immediately after B/C.
// Reference-only inputs; no proof/context/endpoint snapshot or new fence.
NC_PATH_CORE_NOINLINE
void NCManager::ObservePathCoreAcceptedGeometrySameThread(
    const NCOrdinaryG00InflightRegistrationProof& proof,
    const NCPreparedHeadCutoverContext& context) noexcept
{
    // L.2D observes the authoritative pre-resolve commanded MCS image and
    // the endpoint committed transactionally by the existing G00 producer.
    // It cannot alter the already-accepted Runtime, Gate, PC or Motion path.
    const NCPathCoreAcceptedInputRecord* const acceptedInput =
        m_pathCoreInputContractShadow.GetNewestSameThread();
    const bool committedGeometryFenceValid =
        acceptedInput != nullptr &&
        context.capturedBeforeResolve &&
        context.hasHead &&
        context.runtimeModalBeforeValid &&
        context.runtimeModalBefore.imageValid &&
        context.runtimeModalBefore.commandedMCSValid &&
        proof.registered &&
        proof.exact &&
        proof.active &&
        proof.readAheadCutover &&
        proof.bounded &&
        !proof.shadowOnly &&
        proof.runtimeInfluence &&
        !proof.motionWrite &&
        proof.accountingValid &&
        proof.session == context.queue.session &&
        proof.session == context.head.session &&
        proof.entrySequence == context.head.entrySequence &&
        proof.sourcePC == context.sourcePC &&
        proof.sourcePC == context.head.sourcePC &&
        proof.sourceLineNumber == context.sourceLineNumber &&
        proof.sourceLineNumber == context.head.sourceLineNumber &&
        proof.sourceExecutionEpoch ==
        context.runtimeSource.executionEpoch &&
        static_cast<std::uint64_t>(proof.identity.epoch) ==
        context.runtimeSource.executionEpoch &&
        acceptedInput->preparedSession ==
        static_cast<std::uint64_t>(proof.session) &&
        acceptedInput->preparedEntrySequence ==
        static_cast<std::uint64_t>(proof.entrySequence) &&
        acceptedInput->dispatchId == proof.dispatchId &&
        acceptedInput->commitSequence ==
        static_cast<std::uint64_t>(proof.commitSequence) &&
        acceptedInput->motionExecutionEpoch ==
        static_cast<std::uint64_t>(proof.identity.epoch) &&
        acceptedInput->motionSegmentId ==
        static_cast<std::uint64_t>(proof.identity.segmentId) &&
        acceptedInput->sourcePC == proof.sourcePC &&
        acceptedInput->sourceLineNumber == proof.sourceLineNumber;
    // These const scalar getters do not modify the accepted-input owner.
    // Materialize them before the wide D call to avoid live call operands.
    const NCPathCoreAcceptedInputPairRelation acceptedPairRelation =
        m_pathCoreInputContractShadow.GetPairRelationSameThread();
    const std::uint32_t acceptedRunLength =
        m_pathCoreInputContractShadow.GetLatestAcceptedHandoffRunLengthSameThread();
    m_pathCoreCommittedGeometryShadow.
        ObserveAcceptedOrdinaryG00CommittedEndpointPair(
            acceptedInput,
            acceptedPairRelation,
            acceptedRunLength,
            static_cast<std::uint64_t>(
                proof.queueTailTransactionSequence),
            proof.queueTailAxisMask,
            proof.queueTailBeforeFingerprint,
            proof.queueTailCommittedFingerprint,
            context.runtimeModalBefore.commandedMCS,
            CoordSys.commandedMCS,
            committedGeometryFenceValid);

}

// NC-0.2L.2AQ / Single-Source Frontier Owner Binding.
// Both AI sampling and AJ reading borrow THIS manager's same six owners here.
// Return a small reference view, never an owner/record snapshot or ring pointer.
// No cached view, publication check, validation shortcut or lifetime extension.
// The caller must remain on the NC thread, with live owners and no reentry;
// consume this view within the call and do not retain it across owner lifetime.
// AG/AH/AJ still perform their complete current-source validation afterward.
// C++14 may copy the view; that only copies its six references, not the owners.
NC_PATH_CORE_NOINLINE
NCPathCoreFrontierOwnersSameThread
NCManager::BorrowPathCoreFrontierOwnersSameThread() const noexcept
{
    // NC-0.2L.2AR / Borrowed Frontier View Field Contract Guard.
    // AG's 48-byte check alone does not specify how each field borrows an
    // owner. Bind every DECLARED view-field type to this manager's approved
    // member type: exactly a const lvalue reference, never a value, pointer,
    // mutable/rvalue/volatile reference or same-sized substitute.
    // Use unparenthesized member names in decltype: inspect declarations,
    // not the value category of an access through this const function.
    // Compile-time only; the existing six-owner initializer stays unchanged.
    // These checks do NOT prove instance identity, live owners, publication
    // freshness, same-thread execution, no allocation or lifetime extension.
    // Keep all AG/AH/AJ validation and the reviewed AP/FIX1 storage guards.
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::frontier),
        const decltype(m_pathCoreProofFrontierShadow)&>::value,
        "AR view field frontier must be its exact const owner reference.");
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::audit),
        const decltype(m_pathCoreCurrentProofScopeShadow)&>::value,
        "AR view field audit must be its exact const owner reference.");
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::run),
        const decltype(m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow)&>::value,
        "AR view field run must be its exact const owner reference.");
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::pair),
        const decltype(m_pathCoreRunCoverageBoundaryAvailabilityPairShadow)&>::value,
        "AR view field pair must be its exact const owner reference.");
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::transition),
        const decltype(m_pathCoreRunCoverageBoundaryAvailabilityShadow)&>::value,
        "AR view field transition must be its exact const owner reference.");
    static_assert(std::is_same<
        decltype(NCPathCoreFrontierOwnersSameThread::boundary),
        const decltype(m_pathCoreRunCoverageBoundaryShadow)&>::value,
        "AR view field boundary must be its exact const owner reference.");

    return NCPathCoreFrontierOwnersSameThread{
        m_pathCoreProofFrontierShadow,
        m_pathCoreCurrentProofScopeShadow,
        m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow,
        m_pathCoreRunCoverageBoundaryAvailabilityPairShadow,
        m_pathCoreRunCoverageBoundaryAvailabilityShadow,
        m_pathCoreRunCoverageBoundaryShadow
    };
}

// NC-0.2L.2AN / Accepted-Input Temporary-Frame Isolation.
// AI's six borrowed const owner references exist only during this call, not
// in the enclosing B->AF / readback frame. No source record is copied here.
// Keep this separate from the readback probe: merging them would retain the
// owner-view frame beneath its 112-byte output and nested validation again.
// No new state, validation shortcut, callback, or task is introduced. The
// entire chain still requires the same NC thread, live owners and no reentry.
NC_PATH_CORE_NOINLINE
void NCManager::SamplePathCoreCurrentFrontierSameThread() noexcept
{
    const NCPathCoreFrontierOwnersSameThread owners =
        BorrowPathCoreFrontierOwnersSameThread();
    m_pathCoreFrontierReadProbe.SampleCurrentFrontierSameThread(owners);
}

// NC-0.2L.2AJ: read-side diagnostic; no call site is added to any task/loop.
// Select corresponding private owners here, not in an external caller.
NC_PATH_CORE_NOINLINE
NCPathCoreSampleReadResult NCManager::ReadPathCoreLastFrontierSampleSameThread(
    NCPathCoreFrontierReadValueV1& output) const noexcept
{
    output.Clear();
    const NCPathCoreFrontierOwnersSameThread owners =
        BorrowPathCoreFrontierOwnersSameThread();
    const NCPathCoreSampleReadResult result = ValidateLastFrontierSampleSameThread(
        m_pathCoreFrontierReadProbe, owners);
    if (result.IsBound())
        output = m_pathCoreFrontierReadProbe.GetLastSampleSameThread().value;
    return result;
}

// NC-0.2L.2AM / Exact-Guarded Readback Consumer Consolidation.
// AJ performs current-source revalidation; AL then checks its complete receipt
// and exact copy-out against AI. After AL succeeds, its V1 contract entails:
// - either one of the six recognized rejection codes with EMPTY output; or
// - a bound available/unavailable result with output exactly equal to the
//   successful-shaped AI value, including ALL ticket and AF scalar fields.
// Repeating IsBound/IsEmpty/HasCapturedShape/availability checks here adds no
// rejection under the same-thread, no-mutation precondition. Classify only
// AFTER the unchanged guard. Unknown/future codes retain mismatch by default.
// No source validation is bypassed or cached, no extra certificate/history or
// member is added, and no result participates in control/HMI/PDO decisions.
// The existing 112-byte caller-owned output is disjoint from NCManager and
// discarded on return. These private fields describe the LAST CALL, not live
// readiness, a RESET/STOP epoch, or a Path Queue/Motion/B2 execution permit.
NC_PATH_CORE_NOINLINE
void NCManager::ProbePathCoreLastSampleReadbackSameThread() noexcept
{
    using Disposition = PathCoreSampleReadbackDisposition;
    using ReadCode = NCPathCoreSampleReadCode;
    m_pathCoreSampleReadbackDisposition = Disposition::READBACK_CONTRACT_MISMATCH;
    NCPathCoreFrontierReadValueV1 output{};
    m_pathCoreSampleReadbackResult = ReadPathCoreLastFrontierSampleSameThread(output);
    if (!IsLastSampleReadbackConsistentSameThread(
        m_pathCoreFrontierReadProbe.GetLastSampleSameThread(),
        m_pathCoreSampleReadbackResult, output)) return;

    switch (m_pathCoreSampleReadbackResult.code)
    {
    case ReadCode::BOUND_CURRENT_BOUNDARY_AVAILABLE:
        m_pathCoreSampleReadbackDisposition = Disposition::READ_BOUNDARY_AVAILABLE;
        break;
    case ReadCode::BOUND_CURRENT_BOUNDARY_UNAVAILABLE:
        m_pathCoreSampleReadbackDisposition = Disposition::READ_BOUNDARY_UNAVAILABLE;
        break;
    case ReadCode::NOT_SAMPLED:
    case ReadCode::SAMPLE_CAPTURE_REJECTED:
    case ReadCode::SAMPLE_READ_REJECTED:
    case ReadCode::SAMPLE_STATUS_MISMATCH:
    case ReadCode::INVALID_SAMPLE_RECORD:
    case ReadCode::CURRENT_VALUE_REJECTED:
        m_pathCoreSampleReadbackDisposition = Disposition::READ_REJECTED_EMPTY_OUTPUT;
        break;
    default:
        break; // NOT_CHECKED/unknown is never promoted to consistent rejection.
    }
}

// NC-0.2L.2AU / Current Commanded Segment Source Revalidation Contract.
// Internal same-NC-thread diagnostic; AV samples it immediately after E/F.
// This manager chooses its matching owners. Return only an instantaneous
// status, never an endpoint/record snapshot, slot pointer or execution permit.
NC_PATH_CORE_NOINLINE
NCPathCoreCommandedSegmentCheck
NCManager::CheckPathCoreCurrentCommandedSegmentSameThread() const noexcept
{
    return CheckCurrentCommandedSegmentSameThread(
        m_pathCoreLinkedCommittedSegmentShadow,
        m_pathCoreCommittedGeometryLinkShadow,
        m_pathCoreCommittedGeometryShadow);
}

// NC-0.2L.2AW: mathematical chord of newest D, including FIRST_INPUT.
// No source admission/Motion claim and no periodic call is introduced here.
NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordCode
NCManager::EvaluatePathCoreCurrentCommandedChordAxisSameThread(
    std::uint32_t axisIndex, double unitParameter,
    NCPathCoreCommandedChordAxisValueV1& output) const noexcept
{
    return EvaluateCurrentCommandedChordAxisSameThread(
        m_pathCoreCommittedGeometryShadow, axisIndex, unitParameter, output);
}

// NC-0.2L.2AX: single-axis inverse of the commanded D endpoint chord.
// No production caller, geometry snapshot or execution-progress inference.
NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordLocateCode
NCManager::LocatePathCoreCurrentCommandedChordAxisSameThread(
    const std::uint32_t axisIndex, const double queryCoordinateMCS,
    NCPathCoreCommandedChordLocationV1& output) const noexcept
{
    return LocateCurrentCommandedChordAxisSameThread(
        m_pathCoreCommittedGeometryShadow, axisIndex, queryCoordinateMCS, output);
}

// NC-0.2L.2AY: one explicit commanded chord, including FIRST/BOUNDARY D.
// Output storage is supplied by the caller; no production caller is added.
NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordSegmentCaptureCode
NCManager::CapturePathCoreCurrentCommandedChordSegmentSameThread(
    NCPathCoreCommandedChordSegmentV1& output) const noexcept
{
    return CaptureCurrentCommandedChordSegmentSameThread(
        m_pathCoreCommittedGeometryShadow, output);
}


// BN: this namespace is constant-initialized before global Master construction.
// Only startup/creation on one thread may allocate an owner tag.
namespace
{
    NCPathCoreLiveRetentionOwnerCounter g_pathCoreLiveOwnerCounter{};

    bool PathCoreLiveSegmentValuesEqual(
        const NCPathCoreCommandedChordSegmentV1& a,
        const NCPathCoreCommandedChordSegmentV1& b) noexcept
    {
        if (a.localIdentity.geometryPublicationSequence != b.localIdentity.geometryPublicationSequence ||
            a.localIdentity.acceptedInputChainGeneration != b.localIdentity.acceptedInputChainGeneration ||
            a.axisMask != b.axisMask || a.acceptedInputRunLength != b.acceptedInputRunLength ||
            a.schemaVersion != b.schemaVersion || a.sourcePairRelation != b.sourcePairRelation ||
            a.kind != b.kind || a.frame != b.frame || a.extent != b.extent ||
            a.reserved[0U] != b.reserved[0U] || a.reserved[1U] != b.reserved[1U])
            return false;
        for (std::size_t axis = 0U; axis < 8U; ++axis)
        {
            if (std::memcmp(&a.startMCS[axis], &b.startMCS[axis], sizeof(double)) != 0 ||
                std::memcmp(&a.endMCS[axis], &b.endMCS[axis], sizeof(double)) != 0)
                return false;
        }
        return true;
    }
}

std::uint64_t NCManager::AllocatePathCoreLiveOwnerTagStartup() noexcept
{
    return g_pathCoreLiveOwnerCounter.Allocate();
}

NC_PATH_CORE_NOINLINE
NCPathCoreLiveRetentionScopeV1 NCManager::BuildPathCoreLiveScopeSameThread() const noexcept
{
    NCPathCoreLiveRetentionScopeV1 scope{};
    scope.runToken = m_pathCoreLiveBookkeeping.currentRunToken;
    scope.cacheGeneration = GetBaseProgramCache().GetGeneration();
    scope.programScope = static_cast<std::uint32_t>(GetBaseProgramScope());
    scope.operationMode = static_cast<std::uint32_t>(m_mode);
    scope.ownerLease = m_programMotionLease;
    return scope;
}

NC_PATH_CORE_NOINLINE
void NCManager::CapturePathCoreLiveNativeConfigSameThread() noexcept
{
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        const AxisContext& native = m_motion.GetAxisContext(static_cast<int>(axis));
        m_pathCoreLiveNative.lead[axis] = native.finalLead;
        m_pathCoreLiveNative.resolution[axis] = native.resolution_PPR;
        m_pathCoreLiveNative.axisIndex[axis] = static_cast<std::int32_t>(native.axisIndex);
        m_pathCoreLiveNative.axisType[axis] = static_cast<std::uint8_t>(native.axisType);
        m_pathCoreLiveNative.axisName[axis] = m_axisNames[axis];
        m_pathCoreLiveNative.exists[axis] = native.isExist ? 1U : 0U;
    }
    m_pathCoreLiveBookkeeping.nativeBound = true;
}

NC_PATH_CORE_NOINLINE
bool NCManager::IsPathCoreLiveNativeConfigCurrentSameThread(bool ignoreLegacyAxisTimes) noexcept
{
    if (CoordSys.IsTranslationRunFrozen() &&
        (!CoordSys.IsTranslationRunCurrent() || !IsFixedTranslationTravelCurrentSameThread(ignoreLegacyAxisTimes))) return false;
    if (!m_pathCoreLiveBookkeeping.nativeBound ||
        (CoordSys.IsTranslationRunBound() && !CoordSys.IsTranslationAxisIdentityCurrent())) return false;
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        const AxisContext& native = m_motion.GetAxisContext(static_cast<int>(axis));
        const std::uint32_t type = static_cast<std::uint32_t>(native.axisType);
        if ((native.isExist && (native.axisIndex != static_cast<int>(axis) ||
                !std::isfinite(native.finalLead) || native.finalLead <= 0.0 ||
                !std::isfinite(native.resolution_PPR) || native.resolution_PPR <= 0.0)) ||
            type > static_cast<std::uint32_t>(AxisType::ROTARY_CONTINUOUS) ||
            static_cast<std::int32_t>(native.axisIndex) != m_pathCoreLiveNative.axisIndex[axis] ||
            type != static_cast<std::uint32_t>(m_pathCoreLiveNative.axisType[axis]) ||
            m_axisNames[axis] != m_pathCoreLiveNative.axisName[axis] ||
            (native.isExist ? 1U : 0U) != m_pathCoreLiveNative.exists[axis] ||
            std::memcmp(&native.finalLead, &m_pathCoreLiveNative.lead[axis], sizeof(double)) != 0 ||
            std::memcmp(&native.resolution_PPR, &m_pathCoreLiveNative.resolution[axis], sizeof(double)) != 0)
            return false;
    }
    return true;
}

NC_PATH_CORE_NOINLINE
void NCManager::QueuePathCoreLiveSummarySameThread() noexcept
{
    // No I/O here: this helper is also reached from the accepted-input Observe.
    // BO keeps old identity feedback after capacity/epoch closes BN admission.
    m_pathCoreExecutionLink.Seal(static_cast<std::uint8_t>(m_pathCoreLiveStatus.reason));
    if (m_pathCoreLiveStatus.runToken == 0ULL ||
        m_pathCoreLiveBookkeeping.runSummaryQueued ||
        m_pathCoreLiveBookkeeping.summaryPending) return;
    m_pathCoreLiveSummary.status = m_pathCoreLiveStatus;
    m_pathCoreLiveSummary.readbackCount = m_pathCoreLiveBookkeeping.readbackCount;
    m_pathCoreLiveSummary.holdCount = m_pathCoreLiveBookkeeping.holdCount;
    m_pathCoreLiveSummary.resumeCount = m_pathCoreLiveBookkeeping.resumeCount;
    m_pathCoreLiveSummary.lastReadbackMatched = m_pathCoreLiveBookkeeping.lastReadbackMatched;
    m_pathCoreLiveBookkeeping.runSummaryQueued = true;
    m_pathCoreLiveBookkeeping.summaryPending = true;
}

NC_PATH_CORE_NOINLINE
void NCManager::FlushPathCoreLiveSummarySameThread() noexcept
{
    // BR-BEGIN
    FlushPathCoreReturnSummarySameThread();
    // BR-END
        // Only ProcessTask entry and completed fresh Start call this low-rate seam.
    // BP-BEGIN
    FlushPathCoreCompletedSummarySameThread();
    // BP-END
    // BQ-BEGIN
    FlushPathCoreCommittedRunSummarySameThread();
    // BQ-END
    FlushPathCoreExecutionSummarySameThread();
    if (!m_pathCoreLiveBookkeeping.summaryPending) return;
    const NCPathCoreLiveRetentionStatusV1& s = m_pathCoreLiveSummary.status;
    RtPrintf("[PCORE-V1] run=%llu life=%llu state=%u reason=%u count=%u accepted=%u replay=%u readback=%llu holds=%u resumes=%u matched=%u store=%u\n",
        static_cast<unsigned long long>(s.runToken),
        static_cast<unsigned long long>(s.lifetime),
        static_cast<unsigned int>(s.state),
        static_cast<unsigned int>(s.reason),
        static_cast<unsigned int>(s.storedCount),
        static_cast<unsigned int>(s.admittedCount),
        static_cast<unsigned int>(s.replayCount),
        static_cast<unsigned long long>(m_pathCoreLiveSummary.readbackCount),
        static_cast<unsigned int>(m_pathCoreLiveSummary.holdCount),
        static_cast<unsigned int>(m_pathCoreLiveSummary.resumeCount),
        m_pathCoreLiveSummary.lastReadbackMatched ? 1U : 0U,
        static_cast<unsigned int>(s.lastStoreCode));
    m_pathCoreLiveBookkeeping.summaryPending = false;
}

NC_PATH_CORE_NOINLINE
void NCManager::FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason reason) noexcept
{
    // Constructor-safe: no NC state, Scope, Alarm or AxisContext reads.
// BP-BEGIN
    // Only this synchronous end attempt may keep an unpublished candidate.
    // Every other fence also revokes the last detached manager result.
    if (reason != PathCoreLiveFenceReason::PROGRAM_END)
        DiscardPathCoreCompletedSnapshotSameThread();
    // BP-END
    // BQ-BEGIN
        // Epoch-only BN admission loss does not end this distinct BQ run.
        // Explicit NC boundaries revoke BQ; successful End publishes below its Gate.
    if (reason != PathCoreLiveFenceReason::PROGRAM_END &&
        reason != PathCoreLiveFenceReason::EPOCH_CHANGED)
        ClosePathCoreCommittedRunSameThread();
    // BQ-END
    ClosePathCoreExecutionLinkSameThread(reason);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.runToken == 0ULL) return;
    const std::uint32_t retainedBeforeFence = m_pathCoreLiveStatus.storedCount;
    m_pathCoreLiveRetention.Fence(reason);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    // The end report's count is the retained count immediately before Fence.
    m_pathCoreLiveStatus.storedCount = retainedBeforeFence;
    QueuePathCoreLiveSummarySameThread();
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    m_pathCoreLiveCapture.Clear();
    m_pathCoreLiveReadback.Clear();
    m_pathCoreLiveHandle.Clear();
}

NC_PATH_CORE_NOINLINE
bool NCManager::ValidatePathCoreLiveRetentionSameThread() noexcept
{
    // BQ-FIX2-BEGIN
        // A proven BQ receipt can still await its producer epoch acknowledgement.
        // Keep all live queries unavailable while that existing pending guard is
        // set; do not let BN's generic pending fence discard the saved receipt.
    DrainPathCorePendingCommandedCaptureSameThread();
    if (m_pathCoreCommittedBookkeeping.pendingAdmission) return false;
    // BQ-FIX2-END
    using State = NCPathCoreLiveRetentionState;
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.state != State::ARMED &&
        m_pathCoreLiveStatus.state != State::OPEN &&
        m_pathCoreLiveStatus.state != State::HELD) return false;
    if (Close_System_Com_flag)
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::INTERRUPTION);
        return false;
    }
    const NCState state = m_state.load(std::memory_order_acquire);
    if (state != NCState::RUN && state != NCState::HOLD)
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::STATE_CHANGE);
        return false;
    }
    if (AlarmManager::GetInstance().HasAlarm() ||
        m_motion.HasPendingSafetyOrRecoveryRequests() ||
        !m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease))
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::SCOPE_CHANGED);
        return false;
    }
    if (Homing.IsActive())
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::HOME);
        return false;
    }
    if (!m_macroStack.empty())
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::MACRO);
        return false;
    }
    if (!IsPathCoreLiveNativeConfigCurrentSameThread())
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::AXIS_CONFIG);
        return false;
    }
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    if (!m_pathCoreLiveRetention.CheckScope(scope, m_motion.GetCurrentExecutionEpoch()))
    {
        m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
        QueuePathCoreLiveSummarySameThread();
        return false;
    }
    if (state == NCState::HOLD)
    {
        const bool alreadyHeld = m_pathCoreLiveStatus.state == State::HELD;
        m_pathCoreLiveRetention.Hold(scope, m_motion.GetCurrentExecutionEpoch());
        m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
        if (!alreadyHeld && m_pathCoreLiveStatus.state == State::HELD &&
            m_pathCoreLiveBookkeeping.holdCount < (std::numeric_limits<std::uint32_t>::max)())
            ++m_pathCoreLiveBookkeeping.holdCount;
        return false;
    }
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    // A provisional RUN or arbitrary state write cannot release a saved HOLD.
    return m_pathCoreLiveStatus.state == State::ARMED ||
        m_pathCoreLiveStatus.state == State::OPEN;
}

NC_PATH_CORE_NOINLINE
void NCManager::ArmPathCoreLiveRetentionSameThread() noexcept
{
    // Called only after the fresh Start admission's final successful End.
    FlushPathCoreLiveSummarySameThread();
    FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::EXPLICIT_FENCE);
    FlushPathCoreLiveSummarySameThread();
    if (m_pathCoreLiveBookkeeping.lastRunToken ==
        (std::numeric_limits<std::uint64_t>::max)())
    {
        m_pathCoreLiveRetention.DisableExhausted(PathCoreLiveFenceReason::RUN_EXHAUSTED);
        m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
        QueuePathCoreLiveSummarySameThread();
        return;
    }
    ++m_pathCoreLiveBookkeeping.lastRunToken;
    m_pathCoreLiveBookkeeping.currentRunToken = m_pathCoreLiveBookkeeping.lastRunToken;
    m_pathCoreLiveBookkeeping.readbackCount = 0ULL;
    m_pathCoreLiveBookkeeping.holdCount = 0U;
    m_pathCoreLiveBookkeeping.resumeCount = 0U;
    m_pathCoreLiveBookkeeping.lastReadbackMatched = false;
    m_pathCoreLiveBookkeeping.runSummaryQueued = false;
    CapturePathCoreLiveNativeConfigSameThread();
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    m_pathCoreLiveRetention.Arm(scope);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.state != NCPathCoreLiveRetentionState::ARMED)
        QueuePathCoreLiveSummarySameThread();
    else
        (void)m_pathCoreExecutionLink.Arm(m_pathCoreLiveStatus.ownerTag,
            m_pathCoreLiveStatus.runToken, m_lastConsumedMotionFeedbackSequence);
    // BQ-BEGIN
    ArmPathCoreCommittedRunSameThread();
    // BQ-END
}

NC_PATH_CORE_NOINLINE
void NCManager::PausePathCoreLiveRetentionSameThread() noexcept
{
    // BQ-BEGIN
    if (ValidatePathCoreCommittedRunSameThread()) m_pathCoreCommittedRun.Hold();
    // BQ-END
    if (!ValidatePathCoreLiveRetentionSameThread()) return;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    m_pathCoreLiveRetention.Hold(scope, m_motion.GetCurrentExecutionEpoch());
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.state == NCPathCoreLiveRetentionState::HELD &&
        m_pathCoreLiveBookkeeping.holdCount < (std::numeric_limits<std::uint32_t>::max)())
        ++m_pathCoreLiveBookkeeping.holdCount;
}

NC_PATH_CORE_NOINLINE
void NCManager::ResumePathCoreLiveRetentionSameThread() noexcept
{
    // BQ-BEGIN
    if (ValidatePathCoreCommittedRunSameThread() && m_state == NCState::RUN)
        m_pathCoreCommittedRun.Resume();
    // BQ-END
        // Only the two completed PROGRAM/single-block Resume transactions call here.
    (void)ValidatePathCoreLiveRetentionSameThread();
    if (m_pathCoreLiveStatus.state != NCPathCoreLiveRetentionState::HELD ||
        m_state != NCState::RUN) return;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    m_pathCoreLiveRetention.Resume(scope, m_motion.GetCurrentExecutionEpoch(), true);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.state != NCPathCoreLiveRetentionState::ARMED &&
        m_pathCoreLiveStatus.state != NCPathCoreLiveRetentionState::OPEN)
        QueuePathCoreLiveSummarySameThread();
    else if (m_pathCoreLiveBookkeeping.resumeCount < (std::numeric_limits<std::uint32_t>::max)())
        ++m_pathCoreLiveBookkeeping.resumeCount;
}

NC_PATH_CORE_NOINLINE
void NCManager::AdmitPathCoreLiveRetentionSameThread(
    const NCOrdinaryG00InflightRegistrationProof& proof,
    const NCPreparedHeadCutoverContext& context) noexcept
{
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        // A newly observed accepted input during HOLD cannot be silently skipped.
        if (m_pathCoreLiveStatus.state == NCPathCoreLiveRetentionState::HELD)
        {
            m_pathCoreLiveRetention.Reject(PathCoreLiveFenceReason::ADMISSION_DURING_HOLD);
            m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
            QueuePathCoreLiveSummarySameThread();
        }
        return;
    }
    const NCPathCoreOrdinaryG00CommittedEndpointPairV1* const d =
        m_pathCoreCommittedGeometryShadow.GetNewestObservationSameThread();
    const MotionExecutionEpoch epoch = m_motion.GetCurrentExecutionEpoch();
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    const bool exactSource = d != nullptr && d->IsAcceptedCommandCommitted() &&
        proof.registered && proof.exact && proof.active && proof.readAheadCutover &&
        proof.bounded && !proof.shadowOnly && proof.runtimeInfluence &&
        !proof.motionWrite && proof.accountingValid &&
        context.capturedBeforeResolve && context.hasHead &&
        proof.identity.IsAssigned() && proof.identity.epoch == epoch &&
        proof.identity.source == MotionCommandSource::NC_MEMORY &&
        proof.identity.sourceBlockId == static_cast<MotionSourceBlockId>(proof.sourcePC) &&
        proof.ownerLease.Matches(scope.ownerLease) &&
        proof.sourceExecutionEpoch == static_cast<std::uint64_t>(epoch) &&
        proof.sourceExecutionEpoch == context.runtimeSource.executionEpoch &&
        proof.scope == GetBaseProgramScope() && proof.cacheGeneration == scope.cacheGeneration &&
        proof.frameId == NC_PROGRAM_FRAME_ID_INVALID &&
        proof.owner == static_cast<std::uint8_t>(scope.ownerLease.owner) &&
        proof.ownerGeneration == static_cast<std::uint64_t>(scope.ownerLease.generation) &&
        context.runtimeSource.scope == proof.scope &&
        context.runtimeSource.cacheGeneration == proof.cacheGeneration &&
        context.runtimeSource.frameId == proof.frameId &&
        context.runtimeSource.owner == proof.owner &&
        context.runtimeSource.ownerGeneration == proof.ownerGeneration &&
        context.runtimeSource.programFlowGeneration == proof.programFlowGeneration &&
        proof.programFlowGeneration ==
        m_gmBlockTransactionCounters.m98Calls + m_gmBlockTransactionCounters.m99Returns &&
        proof.session == context.queue.session && proof.session == context.head.session &&
        proof.entrySequence == context.head.entrySequence &&
        proof.sourcePC == context.sourcePC && proof.sourcePC == context.head.sourcePC &&
        proof.sourceLineNumber == context.sourceLineNumber &&
        proof.sourceLineNumber == context.head.sourceLineNumber &&
        d->preparedSession == static_cast<std::uint64_t>(proof.session) &&
        d->preparedEntrySequence == static_cast<std::uint64_t>(proof.entrySequence) &&
        d->dispatchId == proof.dispatchId &&
        d->commitSequence == static_cast<std::uint64_t>(proof.commitSequence) &&
        d->motionExecutionEpoch == static_cast<std::uint64_t>(epoch) &&
        d->motionSegmentId == static_cast<std::uint64_t>(proof.identity.segmentId) &&
        d->sourcePC == proof.sourcePC && d->sourceLineNumber == proof.sourceLineNumber &&
        d->queueTailTransactionSequence == proof.queueTailTransactionSequence &&
        d->queueTailBeforeFingerprint == proof.queueTailBeforeFingerprint &&
        d->queueTailCommittedFingerprint == proof.queueTailCommittedFingerprint &&
        d->axisMask == proof.queueTailAxisMask;
    if (!exactSource)
    {
        m_pathCoreLiveRetention.Reject(PathCoreLiveFenceReason::CAPTURE_REJECTED);
        m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
        QueuePathCoreLiveSummarySameThread();
        return;
    }
    const NCPathCoreCommandedChordSegmentCaptureCode captured =
        CapturePathCoreCurrentCommandedChordSegmentSameThread(m_pathCoreLiveCapture);
    if ((captured != NCPathCoreCommandedChordSegmentCaptureCode::CAPTURED_LINE_CHORD &&
        captured != NCPathCoreCommandedChordSegmentCaptureCode::CAPTURED_POINT_CHORD) ||
        m_pathCoreLiveCapture.localIdentity.geometryPublicationSequence != d->publicationSequence ||
        m_pathCoreLiveCapture.localIdentity.acceptedInputChainGeneration !=
        d->acceptedInputChainGeneration)
    {
        m_pathCoreLiveRetention.Reject(PathCoreLiveFenceReason::CAPTURE_REJECTED);
        m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
        QueuePathCoreLiveSummarySameThread();
        m_pathCoreLiveCapture.Clear();
        return;
    }
    if (!ValidatePathCoreLiveRetentionSameThread() ||
        m_motion.GetCurrentExecutionEpoch() != epoch)
    {
        FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason::EPOCH_CHANGED);
        return;
    }
    const NCPathCoreCommandedChordStoreCode admitted = m_pathCoreLiveRetention.Admit(
        m_pathCoreLiveCapture, scope, epoch, m_pathCoreLiveHandle);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (admitted != NCPathCoreCommandedChordStoreCode::APPENDED &&
        admitted != NCPathCoreCommandedChordStoreCode::ALREADY_RETAINED)
    {
        QueuePathCoreLiveSummarySameThread();
        m_pathCoreLiveCapture.Clear();
        return;
    }
    const NCPathCoreCommandedChordStoreCode read = m_pathCoreLiveRetention.Read(
        scope, m_motion.GetCurrentExecutionEpoch(), m_pathCoreLiveHandle,
        m_pathCoreLiveReadback);
    m_pathCoreLiveBookkeeping.lastReadbackMatched =
        read == NCPathCoreCommandedChordStoreCode::VALUE_READ &&
        PathCoreLiveSegmentValuesEqual(m_pathCoreLiveCapture, m_pathCoreLiveReadback);
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (!m_pathCoreLiveBookkeeping.lastReadbackMatched)
    {
        // Read may already have fenced a concurrently advanced RT epoch.
        // Preserve that CLOSED scope result; only an OPEN data mismatch faults.
        if (m_pathCoreLiveStatus.state == NCPathCoreLiveRetentionState::OPEN)
            m_pathCoreLiveRetention.Reject(PathCoreLiveFenceReason::READBACK_REJECTED, read);
    }
    else if (m_pathCoreLiveBookkeeping.readbackCount <
        (std::numeric_limits<std::uint64_t>::max)())
        ++m_pathCoreLiveBookkeeping.readbackCount;
    (void)ValidatePathCoreLiveRetentionSameThread();
    m_pathCoreLiveRetention.Describe(m_pathCoreLiveStatus);
    if (m_pathCoreLiveStatus.state != NCPathCoreLiveRetentionState::OPEN)
        QueuePathCoreLiveSummarySameThread();
    else if (m_pathCoreLiveBookkeeping.lastReadbackMatched)
        (void)m_pathCoreExecutionLink.Bind(m_pathCoreLiveHandle,
            proof.identity, proof.ownerLease);
    m_pathCoreLiveCapture.Clear();
    m_pathCoreLiveReadback.Clear();
    m_pathCoreLiveHandle.Clear();
}

NC_PATH_CORE_NOINLINE
void NCManager::GetPathCoreLiveRetentionStatusSameThread(
    NCPathCoreLiveRetentionStatusV1& output) noexcept
{
    (void)ValidatePathCoreLiveRetentionSameThread();
    m_pathCoreLiveRetention.Describe(output);
}

NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordStoreCode NCManager::GetPathCoreLiveRetainedHandleSameThread(
    std::uint32_t ordinal, NCPathCoreCommandedChordStoreHandleV1& output) noexcept
{
    output.Clear();
    if (!ValidatePathCoreLiveRetentionSameThread())
        return NCPathCoreCommandedChordStoreCode::NOT_OPEN;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    const NCPathCoreCommandedChordStoreCode result = m_pathCoreLiveRetention.GetHandleAtOrdinal(
        scope, m_motion.GetCurrentExecutionEpoch(), ordinal, output);
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        output.Clear();
        return NCPathCoreCommandedChordStoreCode::NOT_OPEN;
    }
    return result;
}

NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordStoreCode NCManager::ReadPathCoreLiveRetainedSegmentSameThread(
    const NCPathCoreCommandedChordStoreHandleV1& handle,
    NCPathCoreCommandedChordSegmentV1& output) noexcept
{
    output.Clear();
    if (!ValidatePathCoreLiveRetentionSameThread())
        return NCPathCoreCommandedChordStoreCode::NOT_OPEN;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    const NCPathCoreCommandedChordStoreCode result = m_pathCoreLiveRetention.Read(
        scope, m_motion.GetCurrentExecutionEpoch(), handle, output);
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        output.Clear();
        return NCPathCoreCommandedChordStoreCode::NOT_OPEN;
    }
    return result;
}



NC_PATH_CORE_NOINLINE
NCPathCoreCommandedChordSnapshotCode NCManager::CapturePathCoreLiveSnapshotSameThread(
    const NCPathCoreCommandedChordSubpathV1& subpath,
    NCPathCoreCommandedChordSegmentV1& workspace,
    NCPathCoreCommandedChordSnapshotV1& output) noexcept
{
    workspace.Clear();
    output.Clear();
    if (!ValidatePathCoreLiveRetentionSameThread())
        return NCPathCoreCommandedChordSnapshotCode::STORE_CLOSED;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    const NCPathCoreCommandedChordSnapshotCode result =
        m_pathCoreLiveRetention.CaptureSnapshot(scope,
            m_motion.GetCurrentExecutionEpoch(), subpath, workspace, output);
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        workspace.Clear();
        output.Clear();
        return NCPathCoreCommandedChordSnapshotCode::STORE_CLOSED;
    }
    return result;
}


// BO helpers remain in the paired PathCore translation unit.
NC_PATH_CORE_NOINLINE
void NCManager::ClosePathCoreExecutionLinkSameThread(PathCoreLiveFenceReason reason) noexcept
{
    // Constructor-safe and data-only. Do not sample Motion here: constructor
    // configuration loading can fence before all runtime dependencies exist.
    if (!m_pathCoreExecutionLink.Close(static_cast<std::uint8_t>(reason))) return;
    m_pathCoreExecutionLink.Describe(m_pathCoreExecutionSummary);
    m_pathCoreExecutionBookkeeping.summaryPending = true;
}

NC_PATH_CORE_NOINLINE
void NCManager::FlushPathCoreExecutionSummarySameThread() noexcept
{
    if (!m_pathCoreExecutionBookkeeping.summaryPending) return;
    const NCPathCoreExecutionLinkStatusV1& s = m_pathCoreExecutionSummary;
    RtPrintf("[PCORE-EXEC] run=%llu life=%llu state=%u fault=%u bound=%u accepted=%u started=%u completed=%u failed=%u pending=%u retain=%u end=%u\n",
        static_cast<unsigned long long>(s.runToken),
        static_cast<unsigned long long>(s.lifetime),
        static_cast<unsigned int>(s.state),
        static_cast<unsigned int>(s.fault),
        static_cast<unsigned int>(s.bound),
        static_cast<unsigned int>(s.accepted),
        static_cast<unsigned int>(s.started),
        static_cast<unsigned int>(s.completed),
        static_cast<unsigned int>(s.failed),
        static_cast<unsigned int>(s.pending),
        static_cast<unsigned int>(s.retentionReason),
        static_cast<unsigned int>(s.endReason));
    m_pathCoreExecutionBookkeeping.summaryPending = false;
}

NC_PATH_CORE_NOINLINE
bool NCManager::ReadPathCoreLiveExecutionSameThread(
    const NCPathCoreCommandedChordStoreHandleV1& handle,
    NCPathCoreExecutionRecordV1& output) noexcept
{
    output.Clear();
    if (!ValidatePathCoreLiveRetentionSameThread()) return false;
    const bool found = m_pathCoreExecutionLink.Read(handle, output);
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        output.Clear();
        return false;
    }
    return found;
}

// BP-BEGIN
// BP is a detached data result prepared before the original fresh End sample.
NC_PATH_CORE_NOINLINE
void NCManager::DiscardPathCoreCompletedSnapshotSameThread() noexcept
{
    m_pathCoreCompletedBookkeeping.prepared = false;
    m_pathCoreCompletedBookkeeping.readable = false;
    m_pathCoreCompletedSnapshot.Clear();
    m_pathCoreCompletedWorkspace.Clear();
    m_pathCoreCompletedInfo = NCPathCoreCompletedSnapshotInfoV1{};
    m_pathCoreCompletedRecord.Clear();
    m_pathCoreCompletedSample.Clear();
    // A queued summary is historical evidence and is flushed at the old seam.
}

NC_PATH_CORE_NOINLINE
void NCManager::PreparePathCoreCompletedSnapshotSameThread() noexcept
{
    DiscardPathCoreCompletedSnapshotSameThread();
    m_pathCoreCompletedSummary = PathCoreCompletedSummary{};
    m_pathCoreCompletedSummary.code = NCPathCoreCompletedSnapshotCode::NOT_LIVE;
    const bool live = ValidatePathCoreLiveRetentionSameThread();
    m_pathCoreCompletedSummary.run = m_pathCoreLiveStatus.runToken;
    m_pathCoreCompletedSummary.lifetime = m_pathCoreLiveStatus.lifetime;
    if (!live) return;
    const NCPathCoreLiveRetentionScopeV1 scope = BuildPathCoreLiveScopeSameThread();
    m_pathCoreCompletedSummary.code = m_pathCoreCompletedSnapshot.Capture(
        m_pathCoreLiveRetention, scope, m_motion.GetCurrentExecutionEpoch(),
        m_pathCoreExecutionLink, m_pathCoreCompletedWorkspace);
    if (m_pathCoreCompletedSummary.code != NCPathCoreCompletedSnapshotCode::CAPTURED) return;
    // Mark hidden ownership before final validation, which may itself Fence.
    m_pathCoreCompletedBookkeeping.prepared = true;
    if (!ValidatePathCoreLiveRetentionSameThread())
    {
        DiscardPathCoreCompletedSnapshotSameThread();
        m_pathCoreCompletedSummary.code = NCPathCoreCompletedSnapshotCode::NOT_LIVE;
    }
}

NC_PATH_CORE_NOINLINE
void NCManager::PublishPathCoreCompletedSnapshotSameThread() noexcept
{
    // Called only after original Release + Fence + MarkFinalized succeeded.
    // Exercise the actual detached output after live geometry/BO reads ended.
    if (m_pathCoreCompletedBookkeeping.prepared &&
        m_pathCoreCompletedSummary.code == NCPathCoreCompletedSnapshotCode::CAPTURED)
    {
        m_pathCoreCompletedSnapshot.Describe(m_pathCoreCompletedInfo);
        m_pathCoreCompletedSummary.count = m_pathCoreCompletedInfo.count;
        for (std::uint32_t index = 1U; index <= m_pathCoreCompletedInfo.count; ++index)
        {
            if (m_pathCoreCompletedSnapshot.ReadPiece(index,
                m_pathCoreCompletedWorkspace.segment, m_pathCoreCompletedRecord,
                m_pathCoreCompletedWorkspace.piece, m_pathCoreCompletedWorkspace.info) !=
                NCPathCoreCompletedSnapshotCode::PIECE_READ)
            {
                m_pathCoreCompletedSummary.code = NCPathCoreCompletedSnapshotCode::QUERY_REJECTED;
                break;
            }
            ++m_pathCoreCompletedSummary.reads;
            for (std::uint32_t query = 0U; query < 3U; ++query)
            {
                const double sourceU = static_cast<double>(query) * 0.5;
                if (m_pathCoreCompletedSnapshot.EvaluatePiece(index, sourceU,
                    m_pathCoreCompletedSample, m_pathCoreCompletedRecord) !=
                    NCPathCoreCompletedSnapshotCode::EVALUATED)
                {
                    m_pathCoreCompletedSummary.code = NCPathCoreCompletedSnapshotCode::QUERY_REJECTED;
                    break;
                }
                ++m_pathCoreCompletedSummary.evaluations;
            }
            if (m_pathCoreCompletedSummary.code != NCPathCoreCompletedSnapshotCode::CAPTURED) break;
        }
        if (m_pathCoreCompletedSummary.code == NCPathCoreCompletedSnapshotCode::CAPTURED)
        {
            m_pathCoreCompletedBookkeeping.readable = true;
            m_pathCoreCompletedBookkeeping.prepared = false;
            m_pathCoreCompletedSummary.published = true;
        }
        else
            DiscardPathCoreCompletedSnapshotSameThread();
    }
    m_pathCoreCompletedSummary.pending = m_pathCoreCompletedSummary.run != 0ULL;
}

NC_PATH_CORE_NOINLINE
void NCManager::FlushPathCoreCompletedSummarySameThread() noexcept
{
    if (!m_pathCoreCompletedSummary.pending) return;
    const PathCoreCompletedSummary& s = m_pathCoreCompletedSummary;
    RtPrintf("[PCORE-DONE] run=%llu life=%llu code=%u pieces=%u read=%u eval=%u published=%u\n",
        static_cast<unsigned long long>(s.run),
        static_cast<unsigned long long>(s.lifetime),
        static_cast<unsigned int>(s.code), static_cast<unsigned int>(s.count),
        static_cast<unsigned int>(s.reads), static_cast<unsigned int>(s.evaluations),
        s.published ? 1U : 0U);
    m_pathCoreCompletedSummary.pending = false;
}

NC_PATH_CORE_NOINLINE
bool NCManager::GetPathCoreCompletedSnapshotInfoSameThread(
    NCPathCoreCompletedSnapshotInfoV1& output) const noexcept
{
    output = NCPathCoreCompletedSnapshotInfoV1{};
    if (!m_pathCoreCompletedBookkeeping.readable) return false;
    m_pathCoreCompletedSnapshot.Describe(output);
    return output.count != 0U;
}

NC_PATH_CORE_NOINLINE
NCPathCoreCompletedSnapshotCode NCManager::ReadPathCoreCompletedPieceSameThread(
    std::uint32_t index, NCPathCoreCommandedChordSegmentV1& segment,
    NCPathCoreExecutionRecordV1& execution,
    NCPathCoreCommandedChordSubpathPieceV1& piece,
    NCPathCoreCommandedChordSubpathInfoV1& info) const noexcept
{
    segment.Clear(); execution.Clear(); piece.Clear(); info.Clear();
    if (!m_pathCoreCompletedBookkeeping.readable)
        return NCPathCoreCompletedSnapshotCode::NOT_CAPTURED;
    return m_pathCoreCompletedSnapshot.ReadPiece(index, segment, execution, piece, info);
}

NC_PATH_CORE_NOINLINE
NCPathCoreCompletedSnapshotCode NCManager::EvaluatePathCoreCompletedPieceSameThread(
    std::uint32_t index, double sourceU,
    NCPathCoreCommandedChordPositionSampleV1& sample,
    NCPathCoreExecutionRecordV1& execution) const noexcept
{
    sample.Clear(); execution.Clear();
    if (!m_pathCoreCompletedBookkeeping.readable)
        return NCPathCoreCompletedSnapshotCode::NOT_CAPTURED;
    return m_pathCoreCompletedSnapshot.EvaluatePiece(index, sourceU, sample, execution);
}
// BP-END

// BQ-BEGIN
namespace
{
    bool BQFullIdentity(const MotionExecutionIdentity& a,
        const MotionExecutionIdentity& b) noexcept
    {
        return a.epoch == b.epoch && a.segmentId == b.segmentId &&
            a.sourceBlockId == b.sourceBlockId && a.source == b.source;
    }
    bool BQSameReceipt(const MotionQueueTailCommitReceipt& a,
        const MotionQueueTailCommitReceipt& b) noexcept
    {
        return BQFullIdentity(a.identity, b.identity) && a.ownerLease.Matches(b.ownerLease) &&
            a.transactionSequence == b.transactionSequence && a.axisMask == b.axisMask &&
            a.beforeFingerprint == b.beforeFingerprint && a.committedFingerprint == b.committedFingerprint &&
            a.attempted == b.attempted && a.commandAccepted == b.commandAccepted &&
            a.commandedMCSCommitted == b.commandedMCSCommitted &&
            a.lastQueuedPulseCommitted == b.lastQueuedPulseCommitted &&
            a.rapidOverrideCommitted == b.rapidOverrideCommitted &&
            a.preservedOnReject == b.preservedOnReject && a.endpointExact == b.endpointExact &&
            a.captureBound == b.captureBound && a.accountingValid == b.accountingValid;
    }
    bool BQSameCommitSource(const NCProgramCommitSnapshot& a,
        const NCProgramCommitSnapshot& b) noexcept
    {
        return a.scope == b.scope && a.cacheGeneration == b.cacheGeneration &&
            a.frameId == b.frameId && a.sourcePC == b.sourcePC;
    }
}

NC_PATH_CORE_NOINLINE
NCPathCoreCommittedScopeV1 NCManager::BuildPathCoreCommittedScopeSameThread() const noexcept
{
    NCPathCoreCommittedScopeV1 scope{};
    scope.ownerTag = m_pathCoreCommittedScope.ownerTag;
    scope.runToken = m_pathCoreLiveBookkeeping.currentRunToken;
    scope.cacheGeneration = GetBaseProgramCache().GetGeneration();
    scope.programScope = static_cast<std::uint32_t>(GetBaseProgramScope());
    scope.operationMode = static_cast<std::uint32_t>(m_mode);
    scope.ownerLease = m_programMotionLease;
    return scope;
}

NC_PATH_CORE_NOINLINE
bool NCManager::IsPathCoreCommittedNativeConfigCurrentSameThread() noexcept
{
    if (!IsPathCoreLiveNativeConfigCurrentSameThread()) return false;
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        const double& modulo = m_motion.GetAxisContext(static_cast<int>(axis)).rotaryModulo;
        if (std::memcmp(&modulo, &m_pathCoreCommittedRotaryModulo[axis], sizeof(double)) != 0)
            return false;
    }
    return true;
}

NC_PATH_CORE_NOINLINE
bool NCManager::ValidatePathCoreCommittedBaseScopeSameThread() noexcept
{
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    if (m_pathCoreCommittedStatus.state != NCPathCoreCommittedRunState::TRACKING) return false;
    const NCState state = m_state.load(std::memory_order_acquire);
    if (Close_System_Com_flag || (state != NCState::RUN && state != NCState::HOLD) ||
        m_mode != NCOperationMode::MEMORY || AlarmManager::GetInstance().HasAlarm() ||
        !m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease) || Homing.IsActive() ||
        !m_macroStack.empty() || !IsPathCoreCommittedNativeConfigCurrentSameThread())
    {
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::SCOPE);
        ClosePathCoreCommittedRunSameThread();
        return false;
    }
    const NCPathCoreCommittedScopeV1 scope = BuildPathCoreCommittedScopeSameThread();
    if (!m_pathCoreCommittedRun.CheckScope(scope))
    {
        ClosePathCoreCommittedRunSameThread();
        return false;
    }
    return true;
}

NC_PATH_CORE_NOINLINE
bool NCManager::ValidatePathCoreCommittedRunSameThread() noexcept
{
    if (m_pathCoreCommittedBookkeeping.pendingAdmission)
    {
        DrainPathCorePendingCommandedCaptureSameThread();
        // A saved receipt is not admitted/readable until every existing pending
        // safety/epoch request has cleared. No sleep, spin or NC control wait.
        if (m_pathCoreCommittedBookkeeping.pendingAdmission) return false;
    }
    if (!ValidatePathCoreCommittedBaseScopeSameThread()) return false;
    if (m_motion.HasPendingSafetyOrRecoveryRequests())
    {
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::SCOPE);
        ClosePathCoreCommittedRunSameThread();
        return false;
    }
    return true;
}

NC_PATH_CORE_NOINLINE
void NCManager::DrainPathCorePendingCommandedCaptureSameThread() noexcept
{
    if (!m_pathCoreCommittedBookkeeping.pendingAdmission) return;
    if (!ValidatePathCoreCommittedBaseScopeSameThread() ||
        m_pathCoreCommandedReceipt.transaction.identity.epoch != m_motion.GetCurrentExecutionEpoch() ||
        !m_pathCoreCommandedReceipt.transaction.ownerLease.Matches(m_programMotionLease))
    {
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::SCOPE);
        ClosePathCoreCommittedRunSameThread();
        return;
    }
    if (m_motion.HasPendingSafetyOrRecoveryRequests()) return;
    // Capture/commit/Ledger provenance was checked synchronously in Commit.
    // The sole pending slot cannot be reused by a later dispatch below.
    (void)m_pathCoreCommittedRun.Admit(m_pathCoreCommandedReceipt,
        m_pathCoreCommittedBookkeeping.dispatchId,
        m_pathCoreCommittedBookkeeping.pendingCommitSequence);
    m_pathCoreCommittedBookkeeping.pendingAdmission = false;
    m_pathCoreCommittedBookkeeping.pendingCommitSequence = 0ULL;
    m_pathCoreCommittedBookkeeping.dispatchId = NC_BLOCK_DISPATCH_ID_INVALID;
    m_pathCoreCommandedReceipt.Clear();
}

NC_PATH_CORE_NOINLINE
void NCManager::ArmPathCoreCommittedRunSameThread() noexcept
{
    m_pathCoreReturnCursor = PathCoreReturnCursor{};
    m_pathCoreCommandedReceipt.Clear();
    m_pathCoreCommittedBookkeeping = PathCoreCommittedBookkeeping{};
    m_pathCoreCommittedScope.ownerTag = m_pathCoreLiveStatus.ownerTag;
    m_pathCoreCommittedScope = BuildPathCoreCommittedScopeSameThread();
    for (std::size_t axis = 0U; axis < 8U; ++axis)
        m_pathCoreCommittedRotaryModulo[axis] =
        m_motion.GetAxisContext(static_cast<int>(axis)).rotaryModulo;
    if (!m_pathCoreCommittedRun.Arm(m_pathCoreCommittedScope,
        m_lastConsumedMotionFeedbackSequence)) return;
    (void)ValidatePathCoreCommittedRunSameThread();
}

NC_PATH_CORE_NOINLINE
void NCManager::ClosePathCoreCommittedRunSameThread() noexcept
{
    InvalidatePathCoreReturnCursorSameThread();
    m_pathCoreCommittedBookkeeping.pendingAdmission = false;
    m_pathCoreCommittedBookkeeping.pendingCommitSequence = 0ULL;
    m_pathCoreCommandedReceipt.Clear();
    m_pathCoreCommittedBookkeeping.eligible = false;
    m_pathCoreCommittedBookkeeping.requested = false;
    m_pathCoreCommittedBookkeeping.dispatchId = NC_BLOCK_DISPATCH_ID_INVALID;
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    const bool alreadyClosed = m_pathCoreCommittedBookkeeping.closed;
    m_pathCoreCommittedRun.Close();
    if (m_pathCoreCommittedStatus.runToken != 0ULL && !alreadyClosed)
    {
        m_pathCoreCommittedBookkeeping.closed = true;
        m_pathCoreCommittedBookkeeping.published = false;
        m_pathCoreCommittedRun.Describe(m_pathCoreCommittedSummary);
        m_pathCoreCommittedBookkeeping.summaryPending = true;
    }
}

NC_PATH_CORE_NOINLINE
void NCManager::BeginPathCoreCommandedCaptureSameThread(const NCBlock& block,
    NCBlockDispatchId dispatchId) noexcept
{
    // BASE-PLANE-2 does not export non-XY rapids into the old commanded
    // return store. Close the whole older run, not just this one receipt.
    if (CoordSys.activePlane != 17)
    {
        ClosePathCoreCommittedRunSameThread();
        return;
    }
    ObservePathCoreReturnDispatchSameThread(block);
    // A later dispatch must never overwrite an unadmitted committed receipt.
    // This revokes only BQ data if RT requests are still pending; NC continues.
    DrainPathCorePendingCommandedCaptureSameThread();
    if (m_pathCoreCommittedBookkeeping.pendingAdmission)
    {
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::SCOPE);
        ClosePathCoreCommittedRunSameThread();
        return;
    }
    // Clear even when G00 exits before reaching Motion or the block is unsupported.
    m_pathCoreCommandedReceipt.Clear();
    m_pathCoreCommittedBookkeeping.dispatchId = dispatchId;
    m_pathCoreCommittedBookkeeping.requested = false;
    // BU: P1 is local to a well-formed explicit G172, never ordinary G00 P.
    m_pathCoreCommittedBookkeeping.eligible = (!block.has('P') ||
        (block.gCode == 172 && IsPathCoreReturnBlockShapeValid(block))) && block.mCount == 0 &&
        !block.isEmpty && dispatchId != NC_BLOCK_DISPATCH_ID_INVALID &&
        ValidatePathCoreCommittedRunSameThread() && m_state == NCState::RUN;
}

NC_PATH_CORE_NOINLINE
MotionCommandedEndpointReceiptV1* NCManager::GetPathCoreCommandedReceiptWorkspaceSameThread() noexcept
{
    // Called only by the ordinary Handle_G00 after the same block's modal commit.
    if (!m_pathCoreCommittedBookkeeping.eligible ||
        (!CoordSys.isAbsoluteMode && (!CoordSys.IsTranslationRunFrozen() ||
            !CoordSys.IsTranslationRunCurrent() ||
            !IsNCTranslationDistanceModeAllowed(false, CoordSys.GetTranslationSnapshot()))) ||
        m_pathCoreCommittedBookkeeping.dispatchId != m_currentExecutingBlockDispatchId ||
        !ValidatePathCoreCommittedRunSameThread() || m_state != NCState::RUN) return nullptr;
    m_pathCoreCommittedBookkeeping.requested = true;
    return &m_pathCoreCommandedReceipt;
}

NC_PATH_CORE_NOINLINE
void NCManager::CommitPathCoreCommandedCaptureSameThread(NCBlockDispatchId dispatchId,
    const MotionProgramBlockCapture& capture, const NCProgramCommitSnapshot& commit,
    bool commitSucceeded, bool ledgerFound, const NCBlockLifecycleSnapshot& ledger,
    int sourcePC, int sourceLineNumber) noexcept
{
    const bool requested = m_pathCoreCommittedBookkeeping.requested;
    m_pathCoreCommittedBookkeeping.requested = false;
    m_pathCoreCommittedBookkeeping.eligible = false;
    if (!ValidatePathCoreCommittedBaseScopeSameThread())
    {
        m_pathCoreCommandedReceipt.Clear();
        return;
    }
    if (capture.count == 0U && !capture.overflow && !m_pathCoreCommandedReceipt.valid)
    {
        m_pathCoreCommandedReceipt.Clear();
        return; // Modal and M00/M30-only blocks do not manufacture geometry.
    }
    if (!requested)
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::UNSUPPORTED);
    else if (capture.count != 1U || capture.overflow ||
        dispatchId != m_pathCoreCommittedBookkeeping.dispatchId || !commitSucceeded ||
        !commit.IsValid() || !ledgerFound || ledger.dispatchId != dispatchId ||
        !ledger.programCommitted || ledger.ncDispatchFailed || ledger.motionCaptureOverflow ||
        ledger.motionSegmentCount != 1U || ledger.sourceLineNumber != sourceLineNumber ||
        sourcePC < 0 || sourceLineNumber <= 0 || commit.sourcePC != sourcePC ||
        commit.scope != NCProgramScope::MEMORY || commit.frameId != NC_PROGRAM_FRAME_ID_INVALID ||
        commit.cacheGeneration != m_pathCoreCommittedScope.cacheGeneration ||
        !BQSameCommitSource(commit, ledger.programTarget) ||
        !BQSameCommitSource(commit, ledger.programCommit) ||
        commit.sequence != ledger.programCommit.sequence)
        m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::LEDGER);
    else
    {
        const MotionProgramBlockSubmission& submission = capture.submissions[0U];
        const NCBlockMotionSegmentSnapshot& segment = ledger.motionSegments[0U];
        const MotionQueueTailCommitReceipt& receipt = m_pathCoreCommandedReceipt.transaction;
        if (!submission.producerAccepted || submission.immediateRejectReason != MotionRejectReason::NONE ||
            submission.commandPathMode != MotionCommandPathMode::EXACT_STOP ||
            !segment.producerAccepted || segment.immediateRejectReason != MotionRejectReason::NONE ||
            !BQFullIdentity(submission.identity, receipt.identity) ||
            !BQFullIdentity(segment.identity, receipt.identity) ||
            receipt.identity.source != MotionCommandSource::NC_MEMORY ||
            receipt.identity.sourceBlockId != static_cast<MotionSourceBlockId>(sourcePC) ||
            receipt.identity.epoch != m_motion.GetCurrentExecutionEpoch() ||
            !receipt.ownerLease.Matches(m_programMotionLease) ||
            !BQSameReceipt(receipt, submission.queueTailReceipt))
            m_pathCoreCommittedRun.Fail(NCPathCoreCommittedRunFault::RECEIPT);
        else
        {
            // ABORTING has legitimately published its own epoch, which the RT
            // consumer may not have acknowledged yet. Keep exactly this proven
            // receipt; do not confuse that transient state with an invalid run.
            m_pathCoreCommittedBookkeeping.pendingCommitSequence = commit.sequence;
            m_pathCoreCommittedBookkeeping.pendingAdmission = true;
            DrainPathCorePendingCommandedCaptureSameThread();
            return;
        }
    }
    m_pathCoreCommandedReceipt.Clear();
    m_pathCoreCommittedBookkeeping.dispatchId = NC_BLOCK_DISPATCH_ID_INVALID;
}

NC_PATH_CORE_NOINLINE
void NCManager::PreparePathCoreCommittedRunSameThread() noexcept
{
    if (ValidatePathCoreCommittedRunSameThread() && m_pathCoreCommittedRun.Prepare())
        InvalidatePathCoreReturnCursorSameThread();
}

NC_PATH_CORE_NOINLINE
void NCManager::PublishPathCoreCommittedRunSameThread() noexcept
{
    m_pathCoreCommittedBookkeeping.reads = 0U;
    m_pathCoreCommittedBookkeeping.evaluations = 0U;
    m_pathCoreCommittedRun.CheckTransport(
        m_motion.GetMotionFeedbackOverflowCount() == 0ULL &&
        m_motion.GetMotionFeedbackProducerNoticeOverflowCount() == 0ULL &&
        m_motionFeedbackSequenceGapCount == 0ULL);
    bool good = m_pathCoreCommittedRun.Publish();
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    for (std::uint32_t index = 0U; good && index < m_pathCoreCommittedStatus.count; ++index)
    {
        good = m_pathCoreCommittedRun.Read(index, m_pathCoreCommittedRecord);
        if (!good) break;
        ++m_pathCoreCommittedBookkeeping.reads;
        for (std::uint32_t point = 0U; good && point < 3U; ++point)
        {
            good = m_pathCoreCommittedRun.Evaluate(index,
                static_cast<double>(point) * 0.5, m_pathCoreCommittedSample);
            if (good) ++m_pathCoreCommittedBookkeeping.evaluations;
        }
    }
    if (!good) ClosePathCoreCommittedRunSameThread();
    m_pathCoreCommittedBookkeeping.published = good;
    m_pathCoreCommittedBookkeeping.closed = true;
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedSummary);
    m_pathCoreCommittedBookkeeping.summaryPending = m_pathCoreCommittedSummary.runToken != 0ULL;
}

NC_PATH_CORE_NOINLINE
void NCManager::FlushPathCoreCommittedRunSummarySameThread() noexcept
{
    if (!m_pathCoreCommittedBookkeeping.summaryPending) return;
    const NCPathCoreCommittedRunStatusV1& s = m_pathCoreCommittedSummary;
    RtPrintf("[PCORE-BQ] run=%llu state=%u fault=%u count=%u acc=%u start=%u done=%u fail=%u pending=%u epochs=%u seams=%u holds=%u resumes=%u read=%u eval=%u published=%u\n",
        static_cast<unsigned long long>(s.runToken), static_cast<unsigned int>(s.state),
        static_cast<unsigned int>(s.fault), static_cast<unsigned int>(s.count),
        static_cast<unsigned int>(s.accepted), static_cast<unsigned int>(s.started),
        static_cast<unsigned int>(s.completed), static_cast<unsigned int>(s.failed),
        static_cast<unsigned int>(s.pending), static_cast<unsigned int>(s.epochChanges),
        static_cast<unsigned int>(s.discontinuities), static_cast<unsigned int>(s.holds),
        static_cast<unsigned int>(s.resumes), static_cast<unsigned int>(m_pathCoreCommittedBookkeeping.reads),
        static_cast<unsigned int>(m_pathCoreCommittedBookkeeping.evaluations),
        m_pathCoreCommittedBookkeeping.published ? 1U : 0U);
    m_pathCoreCommittedBookkeeping.summaryPending = false;
}

NC_PATH_CORE_NOINLINE
bool NCManager::ValidatePathCorePublishedCommittedRunSameThread() noexcept
{
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    if (m_pathCoreCommittedStatus.state != NCPathCoreCommittedRunState::PUBLISHED) return false;
    // End releases the lease. Historical queries check source/config, not a new permit.
    if (Close_System_Com_flag || m_mode != NCOperationMode::MEMORY ||
        GetBaseProgramScope() != NCProgramScope::MEMORY || !m_macroStack.empty() || Homing.IsActive() ||
        GetBaseProgramCache().GetGeneration() != m_pathCoreCommittedScope.cacheGeneration ||
        !IsPathCoreCommittedNativeConfigCurrentSameThread())
    {
        ClosePathCoreCommittedRunSameThread();
        return false;
    }
    return true;
}

NC_PATH_CORE_NOINLINE
bool NCManager::ReadPathCoreCommittedRunPieceSameThread(std::uint32_t index,
    NCPathCoreCommittedRecordV1& output) noexcept
{
    output.Clear();
    if (!ValidatePathCorePublishedCommittedRunSameThread()) return false;
    return m_pathCoreCommittedRun.Read(index, output);
}

NC_PATH_CORE_NOINLINE
bool NCManager::EvaluatePathCoreCommittedRunPieceSameThread(std::uint32_t index, double u,
    NCPathCoreCommittedSampleV1& output) noexcept
{
    output.Clear();
    if (!ValidatePathCorePublishedCommittedRunSameThread()) return false;
    return m_pathCoreCommittedRun.Evaluate(index, u, output);
}
// BQ-END

// BR-BEGIN
namespace
{
    // FIX1: RtPrintf did not render floating conversions on the target.
    // Transport the exact binary64 payload through its proven integer path.
    NC_PATH_CORE_NOINLINE
        std::uint64_t PathCoreReturnDoubleBits(double value) noexcept
    {
        static_assert(sizeof(double) == sizeof(std::uint64_t), "BR requires binary64 storage.");
        std::uint64_t bits = 0ULL;
        std::memcpy(&bits, &value, sizeof(bits));
        return bits;
    }
}

NC_PATH_CORE_NOINLINE
bool NCManager::IsPathCoreReturnBlockShapeValid(const NCBlock& block) noexcept
{
    const bool stepReturn = block.gCode == 172;
    if (block.isEmpty || block.isGoto || !block.hasG ||
        (block.gCode != 171 && !stepReturn && block.gCode != 173) ||
        block.gCount != 1 || block.gCodes[0] != block.gCode || block.mCount != 0 ||
        !block.has('F') || !std::isfinite(block.val('F')) ||
        block.val('F') <= 0.0 || block.val('F') > 100.0) return false;
    for (int address = 0; address < 26; ++address)
        if (block.hasParam[address] && address != ('F' - 'A') && address != ('N' - 'A') &&
            !(stepReturn && (address == ('L' - 'A') || address == ('P' - 'A'))))
            return false;
    if (stepReturn && block.has('L') &&
        (!std::isfinite(block.val('L')) || block.val('L') < 1.0 ||
            block.val('L') > 32.0 || std::floor(block.val('L')) != block.val('L')))
        return false;
    // BU opt-in belongs to the initial suffix selection only.
    if (stepReturn && block.has('P') &&
        (!block.has('L') || !std::isfinite(block.val('P')) || block.val('P') != 1.0))
        return false;
    return true;
}

NC_PATH_CORE_NOINLINE
void NCManager::RejectPathCoreReturnSameThread(std::uint32_t code, int alarmCode)
{
    m_pathCoreReturnSummary.code = code;
    m_pathCoreReturnSummary.pending = true;
    if (m_pathCoreReturnCommand == 172U || m_pathCoreReturnCommand == 173U)
    {
        m_pathCoreReturnCursor.forwardAvailable = false;
        m_pathCoreReturnCursor.state = PathCoreReturnCursorState::INVALID;
        LogPathCoreReturnCursorSameThread("REJECTED");
    }
    // Only the explicitly requested G171/G172 fails. Existing autonomous data
    // capture/overflow never calls this path or changes NC control.
    if (!AlarmManager::GetInstance().HasAlarm())
        AlarmManager::GetInstance().Trigger(alarmCode);
    ChangeState(NCState::ALARM);
}

// BT-BEGIN
NC_PATH_CORE_NOINLINE
void NCManager::LogPathCoreReturnCursorSameThread(const char* phase) const noexcept
{
    const PathCoreReturnCursor& c = m_pathCoreReturnCursor;
    RtPrintf(m_pathCoreReturnCommand == 173U ?
        "[PCORE-BV] command=173 run=%llu dispatch=%llu phase=%s state=%u code=%u sourceCount=%u requested=%u remaining=%u srcOrd=%u nextOrd=%u firstOrd=%u expectedCount=%u newPC=%d newEpoch=%u newSeg=%llu newSource=%u\n" :
        "[PCORE-BT] command=172 run=%llu dispatch=%llu phase=%s state=%u code=%u sourceCount=%u requested=%u remaining=%u srcOrd=%u nextOrd=%u firstOrd=%u expectedCount=%u newPC=%d newEpoch=%u newSeg=%llu newSource=%u\n",
        static_cast<unsigned long long>(m_pathCoreReturnSummary.run),
        static_cast<unsigned long long>(m_pathCoreReturnSummary.dispatch), phase,
        static_cast<unsigned int>(c.state), static_cast<unsigned int>(m_pathCoreReturnSummary.code),
        static_cast<unsigned int>(c.sourceCount), static_cast<unsigned int>(c.requested),
        static_cast<unsigned int>(c.remaining), static_cast<unsigned int>(c.selectedOrdinal),
        static_cast<unsigned int>(c.nextOrdinal), static_cast<unsigned int>(c.lowerBound),
        static_cast<unsigned int>(c.expectedCount), static_cast<int>(c.expectedIdentity.sourceBlockId),
        static_cast<unsigned int>(c.expectedIdentity.epoch),
        static_cast<unsigned long long>(c.expectedIdentity.segmentId),
        static_cast<unsigned int>(c.expectedIdentity.source));
}

NC_PATH_CORE_NOINLINE
void NCManager::InvalidatePathCoreReturnCursorSameThread() noexcept
{
    m_pathCoreReturnCursor.forwardAvailable = false;
    m_pathCoreReturnCursor.completionReady = false;
    if (m_pathCoreReturnCursor.state == PathCoreReturnCursorState::ACTIVE ||
        m_pathCoreReturnCursor.state == PathCoreReturnCursorState::PENDING)
    {
        m_pathCoreReturnCursor.state = PathCoreReturnCursorState::INVALID;
        LogPathCoreReturnCursorSameThread("INVALIDATED");
    }
    else if (m_pathCoreReturnCursor.state == PathCoreReturnCursorState::NEW)
        m_pathCoreReturnCursor.state = PathCoreReturnCursorState::INVALID;
}

NC_PATH_CORE_NOINLINE
void NCManager::ObservePathCoreReturnDispatchSameThread(const NCBlock& block) noexcept
{
    if (m_pathCoreReturnCursor.state == PathCoreReturnCursorState::NEW ||
        m_pathCoreReturnCursor.state == PathCoreReturnCursorState::INVALID ||
        (m_pathCoreReturnCursor.state == PathCoreReturnCursorState::EXHAUSTED &&
            !m_pathCoreReturnCursor.forwardAvailable)) return;
    if (NCGCodeSemantics::Contains(block, 172) || NCGCodeSemantics::Contains(block, 173)) return;
    // Only a standalone M00/M30 may intervene once a suffix has been chosen.
    bool allowedPauseOrEnd = !block.isEmpty && !block.isGoto && !block.hasG &&
        block.gCount == 0 && block.mCount == 1 &&
        (block.mCode[0] == 0 || block.mCode[0] == 30);
    for (int address = 0; address < 26; ++address)
        if (block.hasParam[address] && address != ('N' - 'A')) allowedPauseOrEnd = false;
    if (!allowedPauseOrEnd) InvalidatePathCoreReturnCursorSameThread();
}

NC_PATH_CORE_NOINLINE
bool NCManager::PreparePathCoreReturnCursorSourceSameThread(const NCBlock& block)
{
    if (block.gCode == 173) return PreparePathCoreAdvanceCursorSourceSameThread();
    PathCoreReturnCursor& c = m_pathCoreReturnCursor;
    const bool first = c.state == PathCoreReturnCursorState::NEW;
    if (c.forward || (first && !block.has('L')) ||
        (!first && (block.has('L') || block.has('P') || c.state != PathCoreReturnCursorState::ACTIVE ||
            c.run != m_pathCoreLiveBookkeeping.currentRunToken || c.remaining == 0U ||
            c.nextOrdinal < c.lowerBound || c.nextOrdinal > c.sourceCount)))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    // The last retained row seals freshness. During a walk this must be the
    // previous NEW return receipt, never the older source row being revisited.
    if (!m_pathCoreCommittedRun.ReadLastCompleted(m_pathCoreCommittedRecord))
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    if (!first && (m_pathCoreCommittedStatus.count != c.expectedCount ||
        !BQFullIdentity(m_pathCoreCommittedRecord.receipt.transaction.identity, c.expectedIdentity)))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        if (!std::isfinite(CoordSys.commandedMCS[axis]) ||
            CoordSys.commandedMCS[axis] != m_pathCoreCommittedRecord.receipt.endMCS[axis])
        {
            RejectPathCoreReturnSameThread(5U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
    }
    if (first)
    {
        const std::uint32_t requested = static_cast<std::uint32_t>(block.val('L'));
        const std::uint32_t count = m_pathCoreCommittedStatus.count;
        if (requested > count)
        {
            RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
        if (count + requested > 32U)
        {
            RejectPathCoreReturnSameThread(10U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
        const bool mixedAxes = block.has('P');
        const std::uint32_t axisMask = m_pathCoreCommittedRecord.receipt.transaction.axisMask;
        const std::uint32_t validMask = m_pathCoreCommittedRecord.receipt.validAxisMask;
        if (axisMask == 0U || (axisMask & ~0xffU) != 0U ||
            (validMask & ~0xffU) != 0U || (axisMask & validMask) != axisMask)
        {
            RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
        // Reuse the existing disjoint record workspace one row at a time.
        // Check EVERY selected source and target before the first Motion call.
        for (std::uint32_t index = count - requested; index < count; ++index)
        {
            if (!m_pathCoreCommittedRun.ReadCompleted(index, m_pathCoreCommittedRecord))
            {
                RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
                return false;
            }
            const MotionCommandedEndpointReceiptV1& source = m_pathCoreCommittedRecord.receipt;
            const std::uint32_t rowMask = source.transaction.axisMask;
            if (rowMask == 0U || (rowMask & ~0xffU) != 0U ||
                (rowMask & validMask) != rowMask ||
                (!mixedAxes && rowMask != axisMask) || source.validAxisMask != validMask)
            {
                RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
                return false;
            }
            for (std::size_t axis = 0U; axis < 8U; ++axis)
            {
                const bool selected = (rowMask & (1U << axis)) != 0U;
                const AxisContext& context = m_motion.GetAxisContext(static_cast<int>(axis));
                if (!std::isfinite(source.startMCS[axis]) || !std::isfinite(source.endMCS[axis]) ||
                    (selected && (!context.isExist || context.axisType != AxisType::LINEAR)) ||
                    (!selected && (mixedAxes ?
                        std::memcmp(&source.startMCS[axis], &source.endMCS[axis], sizeof(double)) != 0 :
                        (std::memcmp(&source.startMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0 ||
                            std::memcmp(&source.endMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0))))
                {
                    RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
                    return false;
                }
                if (selected && !CoordSys.IsTargetWithinSoftwareTravelLimit(context, source.startMCS[axis]))
                {
                    RejectPathCoreReturnSameThread(7U, CoordSys.GetSoftwareTravelLimitAlarmCode(context, AlarmManager::PROGRAMMED_OVER_TRAVEL));
                    return false;
                }
            }
        }
        c.run = m_pathCoreLiveBookkeeping.currentRunToken;
        c.sourceCount = count;
        c.requested = requested;
        c.remaining = requested;
        c.nextOrdinal = count;
        c.lowerBound = count - requested + 1U;
        c.expectedCount = count;
        c.sourceAxisMask = static_cast<std::uint8_t>(axisMask);
        c.sourceValidMask = static_cast<std::uint8_t>(validMask);
        c.mixedAxes = mixedAxes;
        c.state = PathCoreReturnCursorState::ACTIVE;
    }
    if (!m_pathCoreCommittedRun.ReadCompleted(c.nextOrdinal - 1U, m_pathCoreCommittedRecord))
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    if ((!c.mixedAxes && m_pathCoreCommittedRecord.receipt.transaction.axisMask != c.sourceAxisMask) ||
        m_pathCoreCommittedRecord.receipt.validAxisMask != c.sourceValidMask)
    {
        RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    // In P1 mode this names the current row, never a union of axes.
    c.sourceAxisMask = static_cast<std::uint8_t>(m_pathCoreCommittedRecord.receipt.transaction.axisMask);
    c.selectedOrdinal = c.nextOrdinal;
    return true;
}

NC_PATH_CORE_NOINLINE
bool NCManager::CompletePathCoreReturnCursorSameThread()
{
    PathCoreReturnCursor& c = m_pathCoreReturnCursor;
    // NC's completion gate may poll the same successful wait callback again.
    // Only this exact dispatch may replay readiness; never consume a second step.
    const bool completedThisDispatch = c.completionReady &&
        m_pathCoreReturnCommand == (c.forward ? 173U : 172U) &&
        c.completedDispatch == m_pathCoreReturnSummary.dispatch &&
        c.run == m_pathCoreLiveBookkeeping.currentRunToken &&
        (c.state == PathCoreReturnCursorState::ACTIVE ||
            c.state == PathCoreReturnCursorState::EXHAUSTED);
    if (!completedThisDispatch && (c.state != PathCoreReturnCursorState::PENDING ||
        c.run != m_pathCoreLiveBookkeeping.currentRunToken))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    // Repeated readiness still obeys the existing G00/G171 Hold/standstill gate.
    if (IsFeedHoldActive() || !m_motion.IsGroupDone()) return false;
    if (completedThisDispatch) return true;
    if (!ValidatePathCoreCommittedRunSameThread())
    {
        // The proven receipt can still await the existing RT epoch ack.
        if (m_pathCoreCommittedBookkeeping.pendingAdmission && m_state == NCState::RUN)
            return false;
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    m_pathCoreCommittedRun.CheckTransport(
        m_motion.GetMotionFeedbackOverflowCount() == 0ULL &&
        m_motion.GetMotionFeedbackProducerNoticeOverflowCount() == 0ULL &&
        m_motionFeedbackSequenceGapCount == 0ULL);
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    if (m_pathCoreCommittedStatus.state != NCPathCoreCommittedRunState::TRACKING ||
        m_pathCoreCommittedStatus.fault != NCPathCoreCommittedRunFault::NONE ||
        m_pathCoreCommittedStatus.failed != 0U)
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    if (m_pathCoreCommittedStatus.count != c.expectedCount || c.remaining == 0U)
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    // GroupDone alone does not consume the pending step. All retained rows
    // must have Ledger-confirmed ACCEPTED and successful COMPLETED feedback.
    if (!m_pathCoreCommittedRun.ReadLastCompleted(m_pathCoreCommittedRecord))
    {
        // A terminal row with an error/reject payload cannot become successful
        // on a later poll. Only genuinely pending feedback may keep waiting.
        if (m_pathCoreCommittedStatus.pending == 0U)
            RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    if (!BQFullIdentity(m_pathCoreCommittedRecord.receipt.transaction.identity, c.expectedIdentity))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        if (CoordSys.commandedMCS[axis] != m_pathCoreCommittedRecord.receipt.endMCS[axis])
        {
            RejectPathCoreReturnSameThread(5U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
    }
    --c.remaining;
    if (c.forward) ++c.nextOrdinal;
    else --c.nextOrdinal;
    if (!c.forward && c.remaining == 0U) c.forwardAvailable = true;
    c.state = c.remaining == 0U ? PathCoreReturnCursorState::EXHAUSTED :
        PathCoreReturnCursorState::ACTIVE;
    c.completedDispatch = m_pathCoreReturnSummary.dispatch;
    c.completionReady = true;
    LogPathCoreReturnCursorSameThread("COMPLETED");
    return true;
}
// BT-END

// BV-BEGIN
NC_PATH_CORE_NOINLINE
bool NCManager::PreparePathCoreAdvanceCursorSourceSameThread()
{
    PathCoreReturnCursor& c = m_pathCoreReturnCursor;
    const bool first = !c.forward;
    if (c.run != m_pathCoreLiveBookkeeping.currentRunToken ||
        c.sourceCount == 0U || c.sourceCount > 32U || c.requested == 0U ||
        c.requested > c.sourceCount || c.lowerBound != c.sourceCount - c.requested + 1U ||
        (first && (c.state != PathCoreReturnCursorState::EXHAUSTED ||
            c.remaining != 0U || !c.forwardAvailable)) ||
        (!first && (c.state != PathCoreReturnCursorState::ACTIVE || c.remaining == 0U ||
            c.nextOrdinal < c.lowerBound || c.nextOrdinal > c.sourceCount)))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    if (!m_pathCoreCommittedRun.ReadLastCompleted(m_pathCoreCommittedRecord))
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    if (m_pathCoreCommittedStatus.count != c.expectedCount ||
        !BQFullIdentity(m_pathCoreCommittedRecord.receipt.transaction.identity, c.expectedIdentity))
    {
        RejectPathCoreReturnSameThread(11U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        if (!std::isfinite(CoordSys.commandedMCS[axis]) ||
            CoordSys.commandedMCS[axis] != m_pathCoreCommittedRecord.receipt.endMCS[axis])
        {
            RejectPathCoreReturnSameThread(5U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
    }
    if (first)
    {
        // Retreat admission is unchanged. Reserve the whole optional forward
        // traversal now, before issuing its first command.
        if (m_pathCoreCommittedStatus.count + c.requested > 32U)
        {
            RejectPathCoreReturnSameThread(10U, AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
        for (std::uint32_t index = c.lowerBound - 1U; index < c.sourceCount; ++index)
        {
            if (!m_pathCoreCommittedRun.ReadCompleted(index, m_pathCoreCommittedRecord))
            {
                RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
                return false;
            }
            const MotionCommandedEndpointReceiptV1& source = m_pathCoreCommittedRecord.receipt;
            const std::uint32_t mask = source.transaction.axisMask;
            if (mask == 0U || (mask & ~0xffU) != 0U ||
                (source.validAxisMask & ~0xffU) != 0U ||
                (mask & source.validAxisMask) != mask ||
                source.validAxisMask != c.sourceValidMask ||
                (!c.mixedAxes && mask != c.sourceAxisMask))
            {
                RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
                return false;
            }
            for (std::size_t axis = 0U; axis < 8U; ++axis)
            {
                const bool selected = (mask & (1U << axis)) != 0U;
                const AxisContext& context = m_motion.GetAxisContext(static_cast<int>(axis));
                if (!std::isfinite(source.startMCS[axis]) || !std::isfinite(source.endMCS[axis]) ||
                    (selected && (!context.isExist || context.axisType != AxisType::LINEAR)) ||
                    (!selected && (c.mixedAxes ?
                        std::memcmp(&source.startMCS[axis], &source.endMCS[axis], sizeof(double)) != 0 :
                        (std::memcmp(&source.startMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0 ||
                            std::memcmp(&source.endMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0))))
                {
                    RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
                    return false;
                }
                if (selected && !CoordSys.IsTargetWithinSoftwareTravelLimit(context, source.endMCS[axis]))
                {
                    RejectPathCoreReturnSameThread(7U, CoordSys.GetSoftwareTravelLimitAlarmCode(context, AlarmManager::PROGRAMMED_OVER_TRAVEL));
                    return false;
                }
            }
        }
        c.forward = true;
        c.forwardAvailable = false;
        c.remaining = c.requested;
        c.nextOrdinal = c.lowerBound;
        c.state = PathCoreReturnCursorState::ACTIVE;
    }
    if (!m_pathCoreCommittedRun.ReadCompleted(c.nextOrdinal - 1U, m_pathCoreCommittedRecord))
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    if ((!c.mixedAxes && m_pathCoreCommittedRecord.receipt.transaction.axisMask != c.sourceAxisMask) ||
        m_pathCoreCommittedRecord.receipt.validAxisMask != c.sourceValidMask)
    {
        RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
        return false;
    }
    c.sourceAxisMask = static_cast<std::uint8_t>(m_pathCoreCommittedRecord.receipt.transaction.axisMask);
    c.selectedOrdinal = c.nextOrdinal;
    return true;
}
// BV-END

// BU-BEGIN
NC_PATH_CORE_NOINLINE
bool NCManager::CheckPathCoreMixedReturnOutputSameThread() noexcept
{
    // Borrow the same producer output. No receipt copy or new RT observer.
    const MotionCommandedEndpointReceiptV1& output = m_pathCoreCommandedReceipt;
    const PathCoreReturnSummary& s = m_pathCoreReturnSummary;
    std::uint32_t outsideMovedMask = 0U;
    bool finite = true;
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        finite = finite && std::isfinite(output.startMCS[axis]) && std::isfinite(output.endMCS[axis]);
        if ((s.sourceAxisMask & (1U << axis)) == 0U &&
            std::memcmp(&output.startMCS[axis], &output.endMCS[axis], sizeof(double)) != 0)
            outsideMovedMask |= (1U << axis);
    }
    RtPrintf("[PCORE-BU] run=%llu dispatch=%llu mode=1 srcOrd=%u sourceMask=%u newMask=%u validMask=%u outsideMovedMask=%u savedOutsideDiffMask=%u outputValid=%u finite=%u\n",
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned int>(s.sourceOrdinal), static_cast<unsigned int>(s.sourceAxisMask),
        static_cast<unsigned int>(s.newAxisMask), static_cast<unsigned int>(s.newValidMask),
        static_cast<unsigned int>(outsideMovedMask), static_cast<unsigned int>(s.otherEndMask),
        output.valid ? 1U : 0U, finite ? 1U : 0U);
    return output.valid && finite && outsideMovedMask == 0U;
}
// BU-END

NC_PATH_CORE_NOINLINE
WaitConditionFunc NCManager::StartPathCoreReturnSameThread(const NCBlock& block)
{
    FlushPathCoreReturnSummarySameThread();
    m_pathCoreReturnCommand = static_cast<std::uint16_t>(block.gCode);
    const bool forwardReturn = block.gCode == 173;
    const bool stepReturn = block.gCode == 172 || forwardReturn;
    if (stepReturn)
    {
        m_pathCoreReturnCursor.completionReady = false;
        m_pathCoreReturnCursor.completedDispatch = 0ULL;
    }
    m_pathCoreReturnSummary = PathCoreReturnSummary{};
    m_pathCoreReturnSummary.run = m_pathCoreLiveBookkeeping.currentRunToken;
    m_pathCoreReturnSummary.dispatch = m_currentExecutingBlockDispatchId;
    m_pathCoreReturnSummary.rapidPercent = block.val('F');
    if (!IsPathCoreReturnBlockShapeValid(block))
    {
        RejectPathCoreReturnSameThread(2U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    if (m_state != NCState::RUN || m_mode != NCOperationMode::MEMORY ||
        !CoordSys.isAbsoluteMode || m_isG66Active ||
        m_currentExecutingBlockDispatchId == NC_BLOCK_DISPATCH_ID_INVALID ||
        m_pathCoreCommittedBookkeeping.dispatchId != m_currentExecutingBlockDispatchId ||
        !m_pathCoreCommittedBookkeeping.eligible ||
        !ValidatePathCoreCommittedRunSameThread())
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    m_pathCoreCommittedRun.CheckTransport(
        m_motion.GetMotionFeedbackOverflowCount() == 0ULL &&
        m_motion.GetMotionFeedbackProducerNoticeOverflowCount() == 0ULL &&
        m_motionFeedbackSequenceGapCount == 0ULL);
    if (stepReturn)
    {
        if (!PreparePathCoreReturnCursorSourceSameThread(block)) return nullptr;
    }
    else if (!m_pathCoreCommittedRun.ReadLastCompleted(m_pathCoreCommittedRecord))
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    m_pathCoreCommittedRun.Describe(m_pathCoreCommittedStatus);
    m_pathCoreReturnSummary.sourceOrdinal = static_cast<std::uint16_t>(stepReturn ?
        m_pathCoreReturnCursor.selectedOrdinal : m_pathCoreCommittedStatus.count);
    m_pathCoreReturnSummary.source = m_pathCoreCommittedRecord.receipt.transaction.identity;
    m_pathCoreReturnSummary.seamsBefore = m_pathCoreCommittedStatus.discontinuities;
    m_pathCoreReturnSummary.sourceFlags = m_pathCoreCommittedRecord.boundaryFlags;
    // Reserve room for the new return command's own captured receipt.
    if (m_pathCoreCommittedStatus.count >= 32U)
    {
        RejectPathCoreReturnSameThread(10U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    const MotionCommandedEndpointReceiptV1& source = m_pathCoreCommittedRecord.receipt;
    const auto& targetMCS = forwardReturn ? source.endMCS : source.startMCS;
    const auto& sourceBaseline = forwardReturn ? source.startMCS : source.endMCS;
    m_pathCoreReturnSummary.sourceValidMask = static_cast<std::uint8_t>(source.validAxisMask);
    // BS: the captured programmed mask names native axis indices. Every
    // selected axis must still exist and be linear under the validated config.
    const std::uint32_t sourceMask = source.transaction.axisMask;
    m_pathCoreReturnSummary.sourceAxisMask = static_cast<std::uint8_t>(sourceMask);
    if (sourceMask == 0U || (sourceMask & ~0xffU) != 0U ||
        (sourceMask & source.validAxisMask) != sourceMask)
    {
        RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        const bool selected = (sourceMask & (1U << axis)) != 0U;
        const AxisContext& context = m_motion.GetAxisContext(static_cast<int>(axis));
        if (!std::isfinite(source.startMCS[axis]) || !std::isfinite(source.endMCS[axis]) ||
            (!selected && source.startMCS[axis] != source.endMCS[axis]) ||
            (selected && (!context.isExist || context.axisType != AxisType::LINEAR)))
        {
            RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
            return nullptr;
        }
        // Recheck unselected slots before every submission. BT retains the
        // frozen baseline contract. BU P1 requires the saved row itself to
        // leave these slots unchanged; Motion chooses the current baseline.
        if (stepReturn && !selected && (m_pathCoreReturnCursor.mixedAxes ?
            std::memcmp(&source.startMCS[axis], &source.endMCS[axis], sizeof(double)) != 0 :
            (std::memcmp(&source.startMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0 ||
                std::memcmp(&source.endMCS[axis], &CoordSys.commandedMCS[axis], sizeof(double)) != 0)))
        {
            RejectPathCoreReturnSameThread(4U, AlarmManager::G_Code_Invalid_parameter);
            return nullptr;
        }
        // This is a source freshness guard, not an atomic producer start seal.
        // Motion still chooses its own baseline inside the existing transaction.
        if (!stepReturn && CoordSys.commandedMCS[axis] != source.endMCS[axis])
        {
            RejectPathCoreReturnSameThread(5U, AlarmManager::G_Code_Invalid_parameter);
            return nullptr;
        }
    }
    m_pathCoreReturnSummary.fromX = sourceBaseline[0U];
    m_pathCoreReturnSummary.targetX = targetMCS[0U];
    if (!m_motion.IsGroupDone() || m_motion.GetAxisCommandMailboxDepth() != 0U ||
        m_motion.GetAxisCommandResultDepth() != 0U || m_motion.GetCommandIngressSize() != 0U ||
        m_motion.GetCommandReplaySize() != 0U || m_motion.GetMotionFeedbackDepth() != 0U ||
        m_motion.GetMotionFeedbackProducerNoticeDepth() != 0U)
    {
        RejectPathCoreReturnSameThread(6U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    // Check the complete selected target set before any producer submission.
    std::uint32_t axisCount = 0U;
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        if ((sourceMask & (1U << axis)) == 0U) continue;
        const AxisContext& context = m_motion.GetAxisContext(static_cast<int>(axis));
        if (!CoordSys.IsTargetWithinSoftwareTravelLimit(context, targetMCS[axis]))
        {
            RejectPathCoreReturnSameThread(7U, CoordSys.GetSoftwareTravelLimitAlarmCode(context, AlarmManager::PROGRAMMED_OVER_TRAVEL));
            return nullptr;
        }
        ++axisCount;
    }
    m_pathCoreReturnSummary.axisCount = static_cast<std::uint8_t>(axisCount);
    MotionCommandedEndpointReceiptV1* output = GetPathCoreCommandedReceiptWorkspaceSameThread();
    if (output == nullptr)
    {
        RejectPathCoreReturnSameThread(3U, AlarmManager::G_Code_Invalid_parameter);
        return nullptr;
    }
    // Both capacities were allocated for eight slots at construction. Shrink
    // and regrow only within that capacity; never allocate in this request.
    m_pathCoreReturnAxes.resize(axisCount);
    m_pathCoreReturnTargets.resize(axisCount);
    std::uint32_t slot = 0U;
    for (std::size_t axis = 0U; axis < 8U; ++axis)
    {
        if ((sourceMask & (1U << axis)) == 0U) continue;
        m_pathCoreReturnAxes[slot] = static_cast<int>(axis);
        m_pathCoreReturnTargets[slot] = targetMCS[axis];
        ++slot;
    }
    const bool accepted = m_motion.TryG00MoveTransactionalTail(
        m_pathCoreReturnAxes, m_pathCoreReturnTargets, BufferMode::ABORTING,
        MotionCommandPathMode::EXACT_STOP, block.val('F') / 100.0,
        CoordSys.commandedMCS, output);
    if (!accepted)
    {
        RejectPathCoreReturnSameThread(8U, AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        return nullptr;
    }
    // The new producer assigns the new tuple. Never submit the saved identity.
    m_pathCoreReturnSummary.submitted = output->transaction.identity;
    m_pathCoreReturnSummary.code = output->valid ? 1U : 9U;
    m_pathCoreReturnSummary.pending = true;
    // FIX1 diagnostic copy only: never alter the accepted command, receipt,
    // commanded tail, BQ seam definition, qualification or completion gates.
    m_pathCoreReturnSummary.outputValid = output->valid;
    m_pathCoreReturnSummary.newValidMask = static_cast<std::uint8_t>(output->validAxisMask);
    m_pathCoreReturnSummary.newStartX = output->startMCS[0U];
    m_pathCoreReturnSummary.newEndX = output->endMCS[0U];
    m_pathCoreReturnSummary.newAxisMask =
        static_cast<std::uint8_t>(output->transaction.axisMask);
    m_pathCoreReturnSummary.targetExact = output->valid &&
        output->transaction.axisMask == sourceMask;
    if (output->valid)
    {
        for (std::size_t axis = 0U; axis < 8U; ++axis)
        {
            const std::uint8_t bit = static_cast<std::uint8_t>(1U << axis);
            const bool byteDifference = std::memcmp(
                &sourceBaseline[axis], &output->startMCS[axis], sizeof(double)) != 0;
            const bool selected = (sourceMask & bit) != 0U;
            const bool otherEndDifference = !selected && std::memcmp(
                &source.endMCS[axis], &output->endMCS[axis], sizeof(double)) != 0;
            if (selected)
            {
                const bool exact = std::memcmp(
                    &targetMCS[axis], &output->endMCS[axis], sizeof(double)) == 0;
                if (!exact)
                {
                    m_pathCoreReturnSummary.targetMismatchMask |= bit;
                    m_pathCoreReturnSummary.targetExact = false;
                }
                // Every programmed axis supplies target evidence, even when
                // no seam was observed. Borrow the two existing workspaces.
                RtPrintf(forwardReturn ?
                    "[PCORE-BV-AXIS] run=%llu dispatch=%llu axis=%u savedStartBits=%llu savedEndBits=%llu newStartBits=%llu newEndBits=%llu targetExact=%u\n" :
                    "[PCORE-BS-AXIS] run=%llu dispatch=%llu axis=%u savedStartBits=%llu savedEndBits=%llu newStartBits=%llu newEndBits=%llu targetExact=%u\n",
                    static_cast<unsigned long long>(m_pathCoreReturnSummary.run),
                    static_cast<unsigned long long>(m_pathCoreReturnSummary.dispatch),
                    static_cast<unsigned int>(axis),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(source.startMCS[axis])),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(source.endMCS[axis])),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(output->startMCS[axis])),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(output->endMCS[axis])),
                    exact ? 1U : 0U);
            }
            if (byteDifference) m_pathCoreReturnSummary.startByteMask |= bit;
            if (sourceBaseline[axis] != output->startMCS[axis])
                m_pathCoreReturnSummary.startNumericMask |= bit;
            if (otherEndDifference) m_pathCoreReturnSummary.otherEndMask |= bit;
            if (byteDifference || otherEndDifference)
            {
                // At most eight lines per explicit G171, in the NC task while
                // both existing workspaces are still valid. No RT observer.
                RtPrintf(forwardReturn ?
                    "[PCORE-BV-SEAM] run=%llu dispatch=%llu axis=%u sourceStartBits=%llu newStartBits=%llu newEndBits=%llu\n" :
                    "[PCORE-BR-AXIS] run=%llu dispatch=%llu axis=%u prevEndBits=%llu newStartBits=%llu newEndBits=%llu\n",
                    static_cast<unsigned long long>(m_pathCoreReturnSummary.run),
                    static_cast<unsigned long long>(m_pathCoreReturnSummary.dispatch),
                    static_cast<unsigned int>(axis),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(sourceBaseline[axis])),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(output->startMCS[axis])),
                    static_cast<unsigned long long>(PathCoreReturnDoubleBits(output->endMCS[axis])));
            }
        }
    }
    if (stepReturn)
    {
        // A submitted command is not a completed cursor step. If its export
        // cannot prove the selected targets, fail through the existing Alarm
        // boundary and never attempt another submission for this step.
        const bool outsideValid = m_pathCoreReturnCursor.mixedAxes ?
            CheckPathCoreMixedReturnOutputSameThread() : m_pathCoreReturnSummary.otherEndMask == 0U;
        if (!output->valid || !m_pathCoreReturnSummary.targetExact || !outsideValid ||
            output->validAxisMask != m_pathCoreReturnCursor.sourceValidMask)
        {
            RejectPathCoreReturnSameThread(9U, AlarmManager::G_Code_Invalid_parameter);
            return nullptr;
        }
        m_pathCoreReturnCursor.expectedIdentity = output->transaction.identity;
        ++m_pathCoreReturnCursor.expectedCount;
        m_pathCoreReturnCursor.state = PathCoreReturnCursorState::PENDING;
        LogPathCoreReturnCursorSameThread("SUBMITTED");
        return [](NCManager* nc) {
            return nc->CompletePathCoreReturnCursorSameThread();
        };
    }
    // Match the existing ordinary G00 waiting contract. Capture/Ledger and
    // original completion/end gates own execution acknowledgement and PC.
    return [](NCManager* nc) {
        return !nc->IsFeedHoldActive() && nc->m_motion.IsGroupDone();
    };
}

NC_PATH_CORE_NOINLINE
void NCManager::FlushPathCoreReturnSummarySameThread() noexcept
{
    if (!m_pathCoreReturnSummary.pending) return;
    const PathCoreReturnSummary& s = m_pathCoreReturnSummary;
    RtPrintf("[PCORE-RETURN] command=%u run=%llu dispatch=%llu code=%u\n",
        static_cast<unsigned int>(m_pathCoreReturnCommand),
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned int>(s.code));
    RtPrintf(m_pathCoreReturnCommand == 173U ?
        "[PCORE-BV-MASK] run=%llu dispatch=%llu sourceMask=%u newMask=%u axes=%u targetMismatchMask=%u targetExact=%u otherEndMask=%u\n" :
        "[PCORE-BS] run=%llu dispatch=%llu sourceMask=%u newMask=%u axes=%u targetMismatchMask=%u targetExact=%u otherEndMask=%u\n",
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned int>(s.sourceAxisMask), static_cast<unsigned int>(s.newAxisMask),
        static_cast<unsigned int>(s.axisCount), static_cast<unsigned int>(s.targetMismatchMask),
        s.targetExact ? 1U : 0U, static_cast<unsigned int>(s.otherEndMask));
    // Retain the BR diagnostic names for compatibility. BR-GEO is the X-slot
    // view; BS-AXIS carries each selected axis, and targetExact covers the set.
    RtPrintf(m_pathCoreReturnCommand == 173U ?
        "[PCORE-BV-IDENTITY] run=%llu dispatch=%llu code=%u srcOrd=%u srcPC=%d srcEpoch=%u srcSeg=%llu newPC=%d newEpoch=%u newSeg=%llu\n" :
        "[PCORE-BR] run=%llu dispatch=%llu code=%u srcOrd=%u srcPC=%d srcEpoch=%u srcSeg=%llu newPC=%d newEpoch=%u newSeg=%llu\n",
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned int>(s.code), static_cast<unsigned int>(s.sourceOrdinal),
        static_cast<int>(s.source.sourceBlockId), static_cast<unsigned int>(s.source.epoch),
        static_cast<unsigned long long>(s.source.segmentId),
        static_cast<int>(s.submitted.sourceBlockId), static_cast<unsigned int>(s.submitted.epoch),
        static_cast<unsigned long long>(s.submitted.segmentId));
    RtPrintf(m_pathCoreReturnCommand == 173U ?
        "[PCORE-BV-GEO] run=%llu dispatch=%llu fromXBits=%llu targetXBits=%llu newStartXBits=%llu newEndXBits=%llu FBits=%llu outputValid=%u targetExact=%u\n" :
        "[PCORE-BR-GEO] run=%llu dispatch=%llu fromXBits=%llu targetXBits=%llu newStartXBits=%llu newEndXBits=%llu FBits=%llu outputValid=%u targetExact=%u\n",
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(s.fromX)),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(s.targetX)),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(s.newStartX)),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(s.newEndX)),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(s.rapidPercent)),
        s.outputValid ? 1U : 0U, s.targetExact ? 1U : 0U);
    RtPrintf(m_pathCoreReturnCommand == 173U ?
        "[PCORE-BV-JOIN] run=%llu dispatch=%llu seamsBefore=%u sourceFlags=%u startByteMask=%u startNumericMask=%u otherEndMask=%u srcValidMask=%u newValidMask=%u\n" :
        "[PCORE-BR-JOIN] run=%llu dispatch=%llu seamsBefore=%u sourceFlags=%u startByteMask=%u startNumericMask=%u otherEndMask=%u srcValidMask=%u newValidMask=%u\n",
        static_cast<unsigned long long>(s.run), static_cast<unsigned long long>(s.dispatch),
        static_cast<unsigned int>(s.seamsBefore), static_cast<unsigned int>(s.sourceFlags),
        static_cast<unsigned int>(s.startByteMask), static_cast<unsigned int>(s.startNumericMask),
        static_cast<unsigned int>(s.otherEndMask), static_cast<unsigned int>(s.sourceValidMask),
        static_cast<unsigned int>(s.newValidMask));
    m_pathCoreReturnSummary.pending = false;
}
// BR-END

#undef NC_PATH_CORE_NOINLINE

namespace
{
    // Cutter selection is a whole-block boundary. The initial inactive G40
    // may share legacy cancel setup; changed selections are always standalone.
    bool PathCoreDecodeCutterSelection(const NCBlock& block,
        const CoordinateManager& coord, int& mode, int& dCode) noexcept
    {
        unsigned selections = 0U;
        int selected = 40;
        for (int code : {40, 41, 42})
            if (NCGCodeSemantics::Contains(block, code)) { selected = code; ++selections; }
        if (selections != 1U || block.isGoto || block.isBlockSkip || block.mCount != 0 ||
            !TryDecodeNCToolRadiusSelection(selected, block.has('D'), block.val('D'), mode, dCode)) return false;
        const int count = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
        const bool initialCancel = selected == 40 && coord.toolRadiusMode == 40 &&
            !coord.IsTranslationRunFrozen();
        if ((!initialCancel && count != 1) || count < 1 ||
            (count > 1 && NCGCodeSemantics::GetPrimaryActionCode(block) >= 0)) return false;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word) && ((word != 'N' && word != 'G' &&
                !(selected != 40 && word == 'D')) || !std::isfinite(block.val(word)))) return false;
        if (selected != 40 && coord.toolRadiusMode != 40 &&
            (selected != coord.toolRadiusMode || dCode != coord.currentDCode)) return false;
        return coord.IsToolRadiusSelectionSupported(mode, dCode);
    }

    // G10 L12 is an explicit RAM-only physical-radius table edit. It cannot
    // fall through to the legacy tool-length write/save path.
    bool PathCoreDecodeCutterTableWrite(const NCBlock& block,
        const CoordinateManager& coord, int& dCode, double& radiusMM) noexcept
    {
        const int count = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
        if (count != 1 || !NCGCodeSemantics::Contains(block, 10) || block.mCount != 0 ||
            block.isGoto || block.isBlockSkip || !block.has('L') || block.val('L') != 12.0 ||
            !block.has('P') || !block.has('R') || coord.toolRadiusMode != 40 ||
            coord.IsTranslationRunFrozen()) return false;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word) && ((word != 'N' && word != 'G' && word != 'L' &&
                word != 'P' && word != 'R') || !std::isfinite(block.val(word)))) return false;
        const double row = block.val('P');
        radiusMM = coord.ToInternalUnit(block.val('R'), false);
        if (!std::isfinite(row) || row < 1.0 || row > 100.0 ||
            row > static_cast<double>(coord.m_ToolRadius.size()) || std::floor(row) != row ||
            !std::isfinite(radiusMM) || radiusMM < 0.0) return false;
        dCode = static_cast<int>(row);
        return true;
    }

    // Polar is input interpretation metadata. Changed selections are one
    // standalone drained block; initial inactive G15 may join cancel setup.
    bool PathCoreDecodePolarSelection(const NCBlock& block,
        const CoordinateManager& coord, int& mode) noexcept
    {
        const bool select = NCGCodeSemantics::Contains(block, 16);
        const bool cancel = NCGCodeSemantics::Contains(block, 15);
        if (select == cancel) return false;
        mode = select ? 16 : 15;
        const int count = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
        const bool initialCancel = cancel && !coord.IsTranslationRunFrozen() &&
            !coord.isPolarCoordinateActive;
        if (block.mCount != 0 || ((!initialCancel || count == 1) && count != 1) ||
            (count > 1 && NCGCodeSemantics::GetPrimaryActionCode(block) >= 0)) return false;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word) && ((word != 'N' && word != 'G') ||
                !std::isfinite(block.val(word)))) return false;
        return mode == 15 || (coord.isAbsoluteMode && coord.IsBaseArcPlaneSelectionSupported(coord.activePlane) &&
            !coord.isCAxisOffsetRotationEnabled && coord.toolRadiusMode == 40);
    }

    // Decode one authored scale/mirror selector before any T/M/modal effect.
    // The legacy initial all-cancel setup may group only inactive G50/G150.
    bool PathCoreDecodeScaleMirrorSelection(const NCBlock& block,
        const CoordinateManager& coord, int& code, double* values,
        bool* hasAxis, double& factor) noexcept
    {
        code = 0; factor = 1.0;
        for (unsigned axis = 0U; axis < 8U; ++axis)
        { values[axis] = 0.0; hasAxis[axis] = false; }
        unsigned selections = 0U;
        for (int g : {50, 51, 150, 151})
            if (NCGCodeSemantics::Contains(block, g)) { code = g; ++selections; }
        if (selections == 0U) return false;
        const int count = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
        bool initialCancel = !coord.IsTranslationRunFrozen() && !coord.IsScaleMirrorActive() &&
            !NCGCodeSemantics::Contains(block, 51) && !NCGCodeSemantics::Contains(block, 151);
        if (count > 1 && NCGCodeSemantics::GetPrimaryActionCode(block) >= 0) return false;
        if (block.mCount != 0 || ((!initialCancel || count == 1) && (count != 1 || selections != 1U))) return false;
        for (char word = 'A'; word <= 'Z'; ++word)
        {
            if (!block.has(word)) continue;
            const bool xyz = word == 'X' || word == 'Y' || word == 'Z';
            const bool allowed = word == 'N' || word == 'G' ||
                (count == 1 && ((code == 51 && word == 'P') || (code != 50 && xyz)));
            if (!allowed || !std::isfinite(block.val(word))) return false;
        }
        for (unsigned axis = 0U; axis < 3U; ++axis)
        {
            hasAxis[axis] = block.has("XYZ"[axis]);
            if (hasAxis[axis]) values[axis] = coord.ToInternalUnit(block.val("XYZ"[axis]), false);
            if (!std::isfinite(values[axis])) return false;
        }
        if (code == 51)
        {
            factor = block.val('P');
            if (!block.has('P') || !std::isfinite(factor) || factor <= 0.0 ||
                !hasAxis[0] || !hasAxis[1] || !hasAxis[2]) return false;
        }
        if (code == 151 && !hasAxis[0] && !hasAxis[1] && !hasAxis[2]) return false;
        if ((code == 51 || code == 151) && (coord.isCAxisOffsetRotationEnabled ||
            !coord.IsBaseArcPlaneSelectionSupported(coord.activePlane) || coord.toolRadiusMode != 40)) return false;
        return true;
    }
}

// Fixed native translation. All methods run on the existing NC producer thread.
// The XYZC lane additionally freezes the X/Y profiles. Existing XYZ, rotary
// and ZC admission keeps its prior currentness contract on unselected axes.
bool NCManager::IsXYZCFeedProfileCurrentSameThread() const noexcept
{
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    if (CoordSys.GetTranslationSnapshot().generation != m_fixedTranslationTravelGeneration) return false;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const AxisContext& axis = m_motion.GetAxisContext(static_cast<int>(i));
        const FixedTranslationTravelPolicy& captured = m_fixedTranslationTravel[i];
        if (!axis.isExist || axis.axisType != (i < 3U ? AxisType::LINEAR : AxisType::ROTARY) ||
            std::memcmp(&captured.maximumVelocity, &axis.maxVel_PPS, sizeof(double)) != 0 ||
            std::memcmp(&captured.accelerationTime, &axis.G00_acc_time, sizeof(double)) != 0 ||
            std::memcmp(&captured.decelerationTime, &axis.G00_dec_time, sizeof(double)) != 0 ||
            (i >= 3U && (captured.shortestPath != axis.useShortestPath ||
                std::memcmp(&captured.rotaryModulo, &axis.rotaryModulo, sizeof(double)) != 0))) return false;
    }
    return true;
}

// The six-axis lane freezes the profiles of all selected physical axes.
bool NCManager::IsXYZCUVFeedProfileCurrentSameThread() const noexcept
{
    const NCTranslationSnapshot& source = CoordSys.GetTranslationSnapshot();
    if (!IsNCXYZCUVFeedAxisScopeValid(source.axisIdentity)) return false;
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    if (source.generation != m_fixedTranslationTravelGeneration) return false;
    for (unsigned i = 0U; i < 8U; ++i)
    {
        const AxisContext& axis = m_motion.GetAxisContext(static_cast<int>(i));
        const bool exists = source.axisIdentity.exists[i] != 0U;
        if (axis.isExist != exists) return false;
        if (!exists) continue;
        const FixedTranslationTravelPolicy& captured = m_fixedTranslationTravel[i];
        if (static_cast<unsigned>(axis.axisType) != source.axisIdentity.axisType[i] ||
            std::memcmp(&captured.maximumVelocity, &axis.maxVel_PPS, sizeof(double)) != 0 ||
            std::memcmp(&captured.accelerationTime, &axis.G00_acc_time, sizeof(double)) != 0 ||
            std::memcmp(&captured.decelerationTime, &axis.G00_dec_time, sizeof(double)) != 0 ||
            (i >= 3U && axis.axisType == AxisType::ROTARY &&
                (captured.shortestPath != axis.useShortestPath ||
                std::memcmp(&captured.rotaryModulo, &axis.rotaryModulo, sizeof(double)) != 0))) return false;
    }
    return true;
}

// BASE79J: generated X/Y and authored C or Z/C share one immutable profile.
// XYZC already checks the captured V/A/D and C modulo policy bit-for-bit; the
// shared source classifier additionally fixes the role, units and H radius.
bool NCManager::IsEccentricCFeedProfileCurrentSameThread() const noexcept
{
    if (!IsNCEccentricCFeedFrame(CoordSys.GetTranslationSnapshot()) ||
        !IsXYZCFeedProfileCurrentSameThread()) return false;
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    for (unsigned i = 0U; i < 4U; ++i)
    {
        const AxisContext& axis = m_motion.GetAxisContext(static_cast<int>(i));
        if (std::memcmp(&m_fixedTranslationTravel[i].stopDecelerationTime,
            &axis.Stop_dec_time, sizeof(double)) != 0) return false;
    }
    return true;
}

bool NCManager::IsFixedTranslationTravelCurrentSameThread(bool ignoreLegacyAxisTimes) const noexcept
{
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    const NCTranslationSnapshot snapshot = CoordSys.GetTranslationSnapshot();
    if (snapshot.generation != m_fixedTranslationTravelGeneration) return false;
    // EDM295: the velocity owner invalidates HOME only on its frozen C/U/V
    // claim. This expected one-way change cannot retire the XYZ source frame
    // or relax any native scale, travel, or profile comparison below.
    const std::uint32_t spindleMask = IsRotarySpindleXYZProgramSameThread() ?
        m_motion.GetRotarySpindleConcurrentAxisMask(
            m_motion.GetCurrentExecutionEpoch(), m_programMotionLease) : 0U;
    for (unsigned i = 0U; i < 8U; ++i)
    {
        const AxisContext& axis = m_motion.GetAxisContext(static_cast<int>(i));
        const FixedTranslationTravelPolicy& captured = m_fixedTranslationTravel[i];
        const double minimum[3] = { axis.travelLimit1Negative_unit,
            axis.travelLimit2Negative_unit, axis.travelLimit3Negative_unit };
        const double maximum[3] = { axis.travelLimit1Positive_unit,
            axis.travelLimit2Positive_unit, axis.travelLimit3Positive_unit };
        const bool enabled[3] = { axis.travelLimit1Enable,
            axis.travelLimit2Enable, axis.travelLimit3Enable };
        if (captured.homed != axis.isHomed &&
            !(captured.homed && !axis.isHomed && i >= 3U && i <= 5U &&
                (spindleMask & (1U << i)) != 0U)) return false;
        const bool positionalRotary = axis.isExist && axis.axisType == AxisType::ROTARY;
        if (captured.positionalRotary != positionalRotary) return false;
        if (positionalRotary && (captured.shortestPath != axis.useShortestPath ||
            std::memcmp(&captured.rotaryModulo, &axis.rotaryModulo, sizeof(double)) != 0)) return false;
        // BASE70: the physical Z profile is part of the frozen common-time proof.
        if ((positionalRotary || (i == 2U && axis.isExist && axis.axisType == AxisType::LINEAR)) &&
            (std::memcmp(&captured.maximumVelocity, &axis.maxVel_PPS, sizeof(double)) != 0 ||
            (!ignoreLegacyAxisTimes&&
             (std::memcmp(&captured.accelerationTime, &axis.G00_acc_time, sizeof(double)) != 0 ||
              std::memcmp(&captured.decelerationTime, &axis.G00_dec_time, sizeof(double)) != 0)))) return false;
        for (unsigned j = 0U; j < 3U; ++j)
            if (captured.enabled[j] != enabled[j] ||
                std::memcmp(&captured.minimum[j], &minimum[j], sizeof(double)) != 0 ||
                std::memcmp(&captured.maximum[j], &maximum[j], sizeof(double)) != 0) return false;
    }
    return true;
}

void NCManager::RetireFixedTranslationSameThread() noexcept
{
    if (CoordSys.IsTranslationRunFrozen())
    {
        const NCTranslationSnapshot snapshot = CoordSys.GetTranslationSnapshot();
        RtPrintf("[COORD][RETIRED] run=%llu generation=%llu wcs=%d\n",
            static_cast<unsigned long long>(snapshot.runToken),
            static_cast<unsigned long long>(snapshot.generation), snapshot.wcsCode);
    }
    m_motion.RetireNCTranslation();
    m_motion.SetNextCommandTranslation(NCTranslationSnapshot{});
    CoordSys.RetireTranslationRun();
    m_fixedTranslationTravelGeneration = 0ULL;
}

// EDM03 FIX1 through EDM12: opt-in P22-P27 retain their XYZ-only source lane while
// GAP/PathHold owns admission. P26/P27 grant only their bounded proven source-window
// slots. Ordinary runtimeClear and every native/legacy lane remain unchanged.
// This whole-block classification grants no Motion authority.
bool NCManager::IsEDMPathXYZTranslationBlockAllowedSameThread(const NCBlock& block,
    const NCTranslationSnapshot& source, std::uint32_t presentMask)
{
    if (m_state != NCState::RUN || m_mode != NCOperationMode::MEMORY ||
        !CoordSys.IsTranslationRunBound() || !CoordSys.IsTranslationRunFrozen() ||
        !CoordSys.IsTranslationRunCurrent() || !IsNCXYZFeedNeutralFrame(source) ||
        presentMask != NCXYZFeedPresentMask(source.axisIdentity) ||
        source.runToken == 0ULL || source.runToken != m_pathCoreLiveBookkeeping.currentRunToken ||
        source.rotationPlane != 17 || source.unitsMode != 21 || source.distanceMode != 90 ||
        source.toolLengthMode != 49 || source.rotationMode != 69 || source.workMode != 169 ||
        source.scalingMode != 50 || source.mirrorMask != 0U ||
        Close_System_Com_flag || AlarmManager::GetInstance().HasAlarm() ||
        !m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease) ||
        m_motion.HasPendingSafetyOrRecoveryRequests() ||
        m_isG66Active || !m_macroStack.empty() || Homing.IsActive() ||
        m_cncFeed.selected || m_cncFeed.active || m_cncFeed.count != 0U ||
        m_pathFeed.pending || m_pathArc.pending || m_pathReplay.pending ||
        m_gapDryRun.active || m_cutterLine.leadOutRequired) return false;
    const bool arm = IsNCXYZFeedSingleGBlock(block, 178) && block.has('P') &&
        (block.val('P') == 22.0 || block.val('P') == 23.0 || block.val('P') == 24.0 || block.val('P') == 25.0 || block.val('P') == 26.0 || block.val('P') == 27.0 || block.val('P') == 28.0) && IsPathCoreHoldBlockShapeValid(block);
    if (arm)
        return !m_pathHold.armed && !m_pathHold.bound && !m_gapPath.active && !m_edmPathProcess.active &&
            !m_gapWindow.active && !m_edmSourceSession.active;
    const auto& session = m_edmSourceSession;
    const bool edmWindow = session.active;
    if (edmWindow)
    {
        if (!IsEDMSourceSessionScopeValidSameThread() || !m_pathHold.armed || m_pathHold.bound ||
            m_gapWindow.budgetProven || m_gapTail.active || !m_edmPathProcess.active ||
            !m_edmPathProcess.returnProbe ||
            m_edmPathProcess.repeated != (session.cyclesPerSource > 1U) ||
            m_edmPathProcess.cycleLimit != session.cyclesPerSource ||
            session.translationGeneration != source.generation)
            return false;
    }
    else
    {
        if (m_gapWindow.active) return false; // P10-P21 never inherit P26's six-axis lane.
        if (session.configured)
        {
            // Final source completion clears PathHold. Keep only scoped G179
            // cleanup after completion/cancellation, never an extra source slot.
            return IsNCXYZFeedSingleGBlock(block, 179) && IsPathCoreHoldBlockShapeValid(block) &&
                !m_pathHold.armed && !m_pathHold.bound && !m_pathHold.automaticEnabled &&
                !m_pathHold.automaticHoldOwned && !m_pathHold.automaticAdmissionOwned &&
                !m_gapPath.active && !m_gapTail.active && !m_edmPathProcess.active &&
                session.sourceLimit >= 2U && session.sourceLimit <= 8U &&
                session.cyclesPerSource >= 1U && session.cyclesPerSource <= 8U &&
                (session.recoveryLimitMs == 0U || (session.recoveryLimitMs >= 1000U &&
                    session.recoveryLimitMs <= 30000U && session.recoveryLimitMs % 1000U == 0U)) &&
                session.stopAckLimitMs <= 30000U &&
                (session.stopAckLimitMs == 0U || session.recoveryLimitMs != 0U) &&
                session.sourceIndex >= 1U && session.sourceIndex <= session.sourceLimit &&
                session.completedSources <= session.sourceLimit &&
                session.run == source.runToken && session.cache != 0ULL &&
                session.cache == GetBaseProgramCache().GetGeneration() &&
                session.translationGeneration == source.generation &&
                session.lease.Matches(m_programMotionLease);
        }
    }
    // A successful P22-P25 records this source generation before its next G01.
    // Revocation keeps the record for manual takeover/cleanup. Every newly
    // admitted G178/G179 clears it, so a legacy arm cannot inherit this lane.
    const auto& process = m_edmPathProcess;
    if (process.run == 0ULL || process.run != source.runToken || process.run != m_pathHold.run ||
        process.cache == 0ULL || process.cache != GetBaseProgramCache().GetGeneration() ||
        process.cache != m_pathHold.cache || process.translationGeneration != source.generation ||
        !process.lease.Matches(m_programMotionLease) || !process.lease.Matches(m_pathHold.lease) ||
        !m_pathHold.crossSegment || !m_pathHold.requireReturnAuthorization ||
        (process.returnProbe && !process.repeated && process.cycleLimit != 1U) ||
        (process.repeated ? (process.cycleLimit < 2U || process.cycleLimit > 8U ||
            m_pathHold.cycleLimit != process.cycleLimit) : m_pathHold.cycleLimit != 1U) ||
        m_pathHold.bound || m_pathHold.blocked) return false;
    if (m_gapPath.active)
    {
        if (!process.active || !m_pathHold.armed || !m_pathHold.automaticEnabled ||
            !m_gapPath.automaticResume || !m_gapPath.repeating || !m_gapPath.lowRetreat ||
            (process.returnProbe ? (!m_gapPath.repeatedLowRetreat || !m_gapPath.returnLowTest ||
                !m_gapPath.repeatedReturnLow || m_gapPath.returnProbeLimit != 1U) :
                (m_gapPath.repeatedLowRetreat != process.repeated || m_gapPath.returnLowTest || m_gapPath.repeatedReturnLow)))
            return false;
    }
    else if (process.active || m_pathHold.automaticEnabled || m_pathHold.automaticHoldOwned ||
        m_pathHold.automaticAdmissionOwned) return false;
    if (!edmWindow && IsNCXYZFeedSingleGBlock(block, 179) && IsPathCoreHoldBlockShapeValid(block)) return true;
    // P26/P27 also admit explicit XYIJF G17 arcs; P22-P25 keep their line-only lane.
    // Even C0/U0/V0, mixed modal rows and rotary producers remain rejected.
    // A bound source resumes through its existing J5 Prepare/Commit transaction;
    // it is never resubmitted or reauthorized by this block-scope exception.
    return m_pathHold.armed && (IsNCXYZFeedLineBlockAllowed(block, 1) ||
        (edmWindow && IsNCEDMSourceArcBlockAllowed(block)));
}

bool NCManager::PrepareFixedTranslationMotionSameThread(const NCBlock& block, int gCode)
{
    if (NCPositionHelix::IsCode(gCode)) return PrepareHelixPositionSameThread(block);
    if(gCode==76&&IsG76SphereBlock(block))return PrepareG76SphereTranslationSameThread(block);
    if((gCode==1||gCode==2||gCode==3||gCode==33)&&IsEDMProcessPathCandidateSameThread(block))
        return PrepareEDMProcessPathTranslationSameThread(block);
    if(gCode==80)return PrepareG80TranslationSameThread(block);
    if (gCode==76 || (m_edm171Air->selected && (gCode==1 || gCode==2 || gCode==3))) return PrepareG76OrbitTranslationSameThread(block);
    // BASE58-BEGIN: repeatable side-effect-free extra-axis XYZ feed policy.
    std::uint32_t xyzFeedPresentMask = 0U;
    for (int axis = 0; axis < 8; ++axis)
        if (m_motion.GetAxisContext(axis).isExist) xyzFeedPresentMask |= 1U << axis;
    const NCTranslationSnapshot xyzFeedSource = CoordSys.GetTranslationSnapshot();
    const bool xyzFeedFrozen = CoordSys.IsTranslationRunFrozen();
    const bool xyzFeedRuntimeClear = m_state == NCState::RUN &&
        !m_isG66Active && m_macroStack.empty() && !Homing.IsActive() &&
        !m_cncFeed.selected && !m_cncFeed.active && m_cncFeed.count == 0U &&
        !m_pathFeed.pending && !m_pathArc.pending && !m_pathHold.armed && !m_pathHold.bound &&
        !m_pathReplay.pending && !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active &&
        !m_cutterLine.leadOutRequired;
    const bool xyzFeedMemoryBound = m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound();
    // EDM277_FIX1: the first G00 of a literal G00/G80 parent must freeze the
    // same native XYZCUV frame as G80 before endpoint conversion. The generic
    // first-motion lane only opens extra axes for feed, so G91 otherwise
    // rejects here and neutral G90 falls back without ever forming the pair.
    const bool g80ApproachAllowed = gCode==0 && xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask==NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsG80ApproachMotionSameThread(block);
    // BASE68 is a separate degree-domain producer. Only its complete
    // neutral, explicit, single-axis shape may replace an XYZ-only rejection.
    const bool rotaryFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCRotaryFeedBlockAllowed(xyzFeedSource, block);
    // BASE70 is independently classified; it never broadens the XYZ lane.
    const bool zcFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCZCFeedBlockAllowed(xyzFeedSource, block);
    const bool xyzcFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCXYZCFeedBlockAllowed(xyzFeedSource, block);
    const bool xyzcuvFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        (IsNCXYZCUVFeedBlockAllowed(xyzFeedSource, block) || IsEDM149ZFeedBlockSameThread(block) || IsEDM150XYZFeedBlockSameThread(block) || IsEDM154SparseFeedBlockSameThread(block));
    const bool eccentricFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCEccentricCFeedBlockAllowed(xyzFeedSource, block);
    const bool eccentricSelectionRequested = xyzFeedMemoryBound &&
        (NCGCodeSemantics::Contains(block, 162) || NCGCodeSemantics::Contains(block, 163));
    const bool eccentricSelectionAllowed = eccentricSelectionRequested && xyzFeedRuntimeClear &&
        IsNCEccentricCRotationSelectionBlockAllowed(block) &&
        CoordSys.IsEccentricRotationSelectionSupported(block.gCode == 162);
    const bool activeEccentricH = xyzFeedMemoryBound && CoordSys.isCAxisOffsetRotationEnabled &&
        (CoordSys.toolLengthMode == 43 || CoordSys.toolLengthMode == 44);
    const bool edmPathXYZAllowed = IsEDMPathXYZTranslationBlockAllowedSameThread(block, xyzFeedSource, xyzFeedPresentMask);
    NCXYZFeedScopeDecision xyzFeedDecision = (g80ApproachAllowed || edmPathXYZAllowed || eccentricFeedAllowed || rotaryFeedAllowed || zcFeedAllowed || xyzcFeedAllowed || xyzcuvFeedAllowed) ?
        NCXYZFeedScopeDecision::ALLOWED : EvaluateNCXYZFeedScope(
            xyzFeedSource, block, xyzFeedPresentMask, xyzFeedFrozen,
            xyzFeedMemoryBound, xyzFeedRuntimeClear);
    // Active eccentric H can never fall back into legacy endpoint transforms,
    // macro motion or neutral XYZ/native producers. Cancel G163 before frame
    // edits. Initial standalone distance selection is interpretation only.
    if (eccentricSelectionRequested)
        xyzFeedDecision = eccentricSelectionAllowed ?
            NCXYZFeedScopeDecision::ALLOWED : NCXYZFeedScopeDecision::REJECTED;
    else if (activeEccentricH)
        xyzFeedDecision = eccentricFeedAllowed ||
            (xyzFeedRuntimeClear && IsNCTranslationSnapshotValid(xyzFeedSource) &&
                xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
                (IsNCEccentricCFrozenNonMotionBlockAllowed(block) ||
                    (!xyzFeedFrozen && IsNCXYZFeedDistanceBlockAllowed(block)))) ?
            NCXYZFeedScopeDecision::ALLOWED : NCXYZFeedScopeDecision::REJECTED;
    // Preserve the existing formal mapping-integrity stop for source drift;
    // a changed live configuration must not become a syntax-only rejection.
    if (xyzFeedDecision != NCXYZFeedScopeDecision::UNCHANGED && xyzFeedMemoryBound &&
        (!IsPathCoreLiveNativeConfigCurrentSameThread() ||
            (xyzcFeedAllowed && !IsXYZCFeedProfileCurrentSameThread()) ||
            (xyzcuvFeedAllowed && !IsXYZCUVFeedProfileCurrentSameThread()) ||
            (eccentricFeedAllowed && !IsEccentricCFeedProfileCurrentSameThread()) ||
            (activeEccentricH && !IsXYZCFeedProfileCurrentSameThread())))
    {
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        m_motion.RequestEmergencyStopAllAxes();
        return false;
    }
    if (xyzFeedDecision == NCXYZFeedScopeDecision::REJECTED ||
        (xyzFeedDecision == NCXYZFeedScopeDecision::ALLOWED && gCode != block.gCode))
    {
        RtPrintf("[BASE58][XYZ-FEED-REJECT] run=%llu presentMask=%u auxiliaryMask=%u frozen=%u beforeSubmit=1\n",
            static_cast<unsigned long long>(xyzFeedSource.runToken),
            static_cast<unsigned>(xyzFeedPresentMask), static_cast<unsigned>(xyzFeedPresentMask & ~7U),
            xyzFeedFrozen ? 1U : 0U);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    // BASE58-END: existing source/currentness and Motion authority gates follow.
    // Recheck the selected plane at the motion entry, before a legacy/MDI
    // caller or an unfrozen G00 fallback could bypass the whole-block gate.
    if (CoordSys.activePlane != 17 && (gCode == 0 || gCode == 1) &&
        (m_mode != NCOperationMode::MEMORY || !CoordSys.IsTranslationRunBound() ||
            !CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane) ||
            !IsPathCoreBasePlaneLinearBlockShapeValid(block, CoordSys.isInchMode ? 20 : 21,
                CoordSys.isPolarCoordinateActive, CoordSys.activePlane) ||
            gCode != block.gCode || m_cncFeed.selected || m_cncFeed.active ||
            m_pathHold.armed || m_pathHold.bound || m_pathReplay.pending ||
            m_gapDryRun.active || m_gapPath.active || m_gapWindow.active ||
            m_isG66Active || !m_macroStack.empty()))
    {
        RtPrintf("[PLANE][REJECT] plane=%d g=%d reason=LINE_SCOPE beforeSubmit=1\n", CoordSys.activePlane, gCode);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (CoordSys.toolRadiusMode != 40 &&
        (m_mode != NCOperationMode::MEMORY || !CoordSys.IsTranslationRunBound() ||
            !IsNCTranslationCutterNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode ? 90 : 91,
                CoordSys.isPolarCoordinateActive ? 16 : 15) || !IsNCArcPlaneCode(CoordSys.activePlane) || CoordSys.isCAxisOffsetRotationEnabled ||
            gCode != block.gCode ||
            !IsCutterContourBlockShapeValid(block, CoordSys.isInchMode ? 20 : 21, CoordSys.activePlane, CoordSys.isPolarCoordinateActive, CoordSys.isAbsoluteMode ? 90 : 91)))
    {
        RtPrintf("[CUTTER][REJECT] reason=MOTION_SCOPE beforeSubmit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (CoordSys.isPolarCoordinateActive &&
        (m_mode != NCOperationMode::MEMORY || !CoordSys.IsTranslationRunBound() ||
            !CoordSys.isAbsoluteMode || !CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane) ||
            CoordSys.isCAxisOffsetRotationEnabled))
    {
        RtPrintf("[POLAR][REJECT] reason=MOTION_SCOPE beforeSubmit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (m_mode != NCOperationMode::MEMORY) return true;
    if (CoordSys.IsTranslationRunBound() && !IsPathCoreLiveNativeConfigCurrentSameThread())
    {
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        m_motion.RequestEmergencyStopAllAxes();
        return false;
    }
    if (gCode >= 0 && gCode <= 3)
    {
        for (int axisIndex = 0; axisIndex < 8; ++axisIndex)
        {
            const unsigned invalidMask = CoordSys.GetInvalidSoftwareTravelLimitMask(m_motion.GetAxisContext(axisIndex));
            if (invalidMask != 0U)
            {
                RtPrintf("[TRAVEL-CONFIG][REJECT] unit=MOTION axis=%d invalidMask=%u beforeSubmit=1\n", axisIndex, invalidMask);
                AlarmManager::GetInstance().Trigger(AlarmManager::SOFTWARE_TRAVEL_LIMIT_INVALID_CONFIG, 0, axisIndex);
                m_state = NCState::ALARM;
                return false;
            }
        }
    }
    // Fixed G90 rotations admit G17 P1 arcs and bounded full-XY G01 Q.
    // The Q producer still proves literal next-row geometry before submit;
    // this check also protects modal motion and callers after preflight.
    const bool rotatedQueuedArc = CoordSys.isAbsoluteMode && CoordSys.activePlane == 17 &&
        (gCode == 2 || gCode == 3) && block.gCode == gCode &&
        IsPathCoreArcBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive) && block.has('P') && block.val('P') == 1.0;
    const bool rotatedQueuedCorner = CoordSys.isAbsoluteMode && CoordSys.activePlane == 17 &&
        !CoordSys.isCAxisOffsetRotationEnabled && gCode == 1 && block.gCode == 1 &&
        IsPathCoreFeedBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive, CoordSys.activePlane) && block.has('Q');
    if ((CoordSys.IsFixedPlanarRotationActive() || CoordSys.IsScaleMirrorActive() || CoordSys.isPolarCoordinateActive || !CoordSys.isAbsoluteMode) && gCode >= 0 && gCode <= 3 &&
        (block.has('P') || block.has('Q')) && !rotatedQueuedArc && !rotatedQueuedCorner)
    {
        RtPrintf("[ROTATION][REJECT] reason=MOTION_SHAPE g=%d beforeSubmit=1\n", gCode);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (CoordSys.IsTranslationRunFrozen())
    {
        if (CoordSys.IsTranslationRunCurrent() && IsFixedTranslationTravelCurrentSameThread() &&
            m_motion.MatchesNCTranslation(CoordSys.GetTranslationSnapshot())) return true;
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        return false;
    }
    if (gCode < 0 || gCode > 3) return true;
    // A modal-only rapid does not commit a coordinate target.
    if (gCode == 0)
    {
        bool hasProgrammedAxis = false;
        for (int i = 0; i < 8; ++i)
            if (m_axisNames[i] != ' ' && m_axisNames[i] != '\0' &&
                m_axisNames[i] != 'N' && block.has(m_axisNames[i])) hasProgrammedAxis = true;
        if (!hasProgrammedAxis) return true;
    }
    const NCTranslationSnapshot candidate = CoordSys.GetTranslationSnapshot();
    // BASE60: qualifying G01/G02/G03 may freeze the native XYZ source.
    // Unfrozen G00 retains its existing fallback and never opens this lane.
    const bool extraAxisRotaryFeed = gCode == 1 && !xyzFeedFrozen && rotaryFeedAllowed;
    const bool extraAxisZCFeed = gCode == 1 && !xyzFeedFrozen && zcFeedAllowed;
    const bool extraAxisXYZCFeed = gCode == 1 && !xyzFeedFrozen && xyzcFeedAllowed;
    const bool extraAxisXYZCUVFeed = gCode == 1 && !xyzFeedFrozen && xyzcuvFeedAllowed;
    const bool extraAxisEccentricCFeed = gCode == 1 && !xyzFeedFrozen && eccentricFeedAllowed;
    const bool extraAxisG80Approach = !xyzFeedFrozen && g80ApproachAllowed;
    const bool extraAxisXYZFeed = gCode >= 1 && gCode <= 3 && !xyzFeedFrozen &&
        !extraAxisRotaryFeed && !extraAxisZCFeed && !extraAxisXYZCFeed && !extraAxisXYZCUVFeed &&
        !extraAxisEccentricCFeed && xyzFeedDecision == NCXYZFeedScopeDecision::ALLOWED;
    unsigned rotaryAxis = 8U;
    if (extraAxisRotaryFeed &&
        !TryGetNCRotaryFeedAxis(candidate.axisIdentity, block, rotaryAxis)) return false;
    bool scopeValid = IsNCTranslationSnapshotValid(candidate) &&
        m_axisNames[0] == 'X' && m_axisNames[1] == 'Y' && m_axisNames[2] == 'Z';
    for (int i = 0; i < 8; ++i)
    {
        const AxisContext& axis = m_motion.GetAxisContext(i);
        if (i < 3 && (!axis.isExist || axis.axisType != AxisType::LINEAR)) scopeValid = false;
        if (i >= 3 && ((axis.isExist && !extraAxisXYZFeed && !extraAxisRotaryFeed && !extraAxisZCFeed && !extraAxisXYZCFeed && !extraAxisXYZCUVFeed && !extraAxisEccentricCFeed && !extraAxisG80Approach) ||
            (m_axisNames[i] != ' ' && block.has(m_axisNames[i]) &&
                !(extraAxisRotaryFeed && static_cast<unsigned>(i) == rotaryAxis) &&
                !((extraAxisZCFeed || extraAxisXYZCFeed || extraAxisEccentricCFeed) && i == 3) &&
                !((extraAxisXYZCUVFeed || extraAxisG80Approach) && i >= 3 && i < 6)))) scopeValid = false;
    }
    if (!scopeValid)
    {
        // Existing uncompensated rapid fallback remains available. Active H
        // or WORK cannot bypass the fixed source contract through legacy G00.
        if (gCode == 0 && CoordSys.activePlane == 17 && !CoordSys.isInchMode && CoordSys.isAbsoluteMode && CoordSys.toolLengthMode == 49 && !CoordSys.isG68Active &&
            !CoordSys.isWorkpieceRotationActive && CoordSys.currentWCode == 0 && !CoordSys.IsScaleMirrorActive() &&
            !CoordSys.isPolarCoordinateActive && CoordSys.toolRadiusMode == 40) return true;
        RtPrintf("[COORD][REJECT] op=FEED_SCOPE g=%d run=%llu beforeSubmit=1\n", gCode,
            static_cast<unsigned long long>(candidate.runToken));
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (!CoordSys.FreezeTranslationRun())
    {
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        return false;
    }
    CaptureFixedTranslationTravelSameThread();
    const NCTranslationSnapshot frozen = CoordSys.GetTranslationSnapshot();
    RtPrintf("[COORD][DISTANCE] run=%llu generation=%llu mode=%d frozen=1\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation), frozen.distanceMode);
    RtPrintf("[COORD][STROKE] run=%llu generation=%llu mode=%d frozen=1 limit1Only=1\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation), frozen.storedStrokeMode);
    RtPrintf("[COORD][UNITS] run=%llu generation=%llu mode=%d frozen=1 native=MM_DEG\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation), frozen.unitsMode);
    RtPrintf("[SCALE-MIRROR][FROZEN] run=%llu generation=%llu scaling=%d mirrorMask=%u factorBits=%llu\n",
        static_cast<unsigned long long>(frozen.runToken), static_cast<unsigned long long>(frozen.generation),
        frozen.scalingMode, static_cast<unsigned>(frozen.mirrorMask),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.scalingFactor)));
    RtPrintf("[POLAR][FROZEN] run=%llu generation=%llu mode=%d native=CARTESIAN_MM\n",
        static_cast<unsigned long long>(frozen.runToken), static_cast<unsigned long long>(frozen.generation),
        frozen.polarMode);
    RtPrintf("[CUTTER][FROZEN] run=%llu generation=%llu mode=%d D=%d radiusMMBits=%llu native=TOOL_CENTER_MM\n",
        static_cast<unsigned long long>(frozen.runToken), static_cast<unsigned long long>(frozen.generation),
        frozen.cutterMode, frozen.cutterD, static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.cutterRadiusMM)));
    // The full row and any fixed G168 MCS center are now validated/frozen.
    // Apply the complete transform exactly once through native mm geometry,
    // never through the legacy pulse-space matrix.
    if (frozen.workMode == 168 || frozen.rotationMode == 68)
        m_motion.SetCoordinateTransform(false, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    if (!SameNCTranslationSnapshot(candidate, frozen) || !m_motion.PublishNCTranslation(frozen))
    {
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        return false;
    }
    if (extraAxisEccentricCFeed)
        RtPrintf("[BASE79M][ECC-C-FEED-ADMITTED] run=%llu generation=%llu role=4 H=%d sign=%d presentMask=%u mode=%d unit=%s zc=%u xyzc=%u maxSweepDeg=10 maxZMM=1 maxLinearMM=1 maxRadiusMM=2 exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), frozen.toolHCode,
            frozen.toolLengthMode == 43 ? 1 : -1, static_cast<unsigned>(xyzFeedPresentMask),
            frozen.distanceMode, (block.has('X') || block.has('Y')) ? "XYZ_MM_MIN" :
                block.has('Z') ? "Z_MM_MIN" : "DEG_MIN", block.has('Z') ? 1U : 0U,
            (block.has('X') || block.has('Y')) ? 1U : 0U);
    if (extraAxisRotaryFeed)
        RtPrintf("[BASE69][ROTARY-FEED-ADMITTED] run=%llu generation=%llu axis=%u presentMask=%u mode=%d unit=DEG_MIN exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), rotaryAxis,
            static_cast<unsigned>(xyzFeedPresentMask), frozen.distanceMode);
    if (extraAxisZCFeed)
        RtPrintf("[BASE71][ZC-FEED-ADMITTED] run=%llu generation=%llu mask=12 presentMask=%u mode=%d unit=Z_MM_MIN exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), static_cast<unsigned>(xyzFeedPresentMask), frozen.distanceMode);
    if (extraAxisXYZCUVFeed)
        RtPrintf("[BASE74][XYZCUV-FEED-ADMITTED] run=%llu generation=%llu mask=63 presentMask=%u mode=%d unit=XYZ_MM_MIN exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken), static_cast<unsigned long long>(frozen.generation),
            static_cast<unsigned>(xyzFeedPresentMask), frozen.distanceMode);
    if (extraAxisXYZCFeed)
        RtPrintf("[BASE75][XYZC-FEED-ADMITTED] run=%llu generation=%llu mask=15 presentMask=%u mode=%d unit=XYZ_MM_MIN exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), static_cast<unsigned>(xyzFeedPresentMask), frozen.distanceMode);
    if (extraAxisXYZFeed)
    {
        RtPrintf("[BASE58][XYZ-FEED-ADMITTED] run=%llu generation=%llu presentMask=%u auxiliaryMask=%u feedAxisLimit=7 exactStop=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation),
            static_cast<unsigned>(xyzFeedPresentMask), static_cast<unsigned>(xyzFeedPresentMask & ~7U));
        RtPrintf("[BASE59][XYZ-FEED-MODE] run=%llu generation=%llu mode=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), frozen.distanceMode);
        RtPrintf("[BASE60][XYZ-ARC-SCOPE] run=%llu generation=%llu firstG=%d plane=%d mode=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), gCode,
            frozen.rotationPlane, frozen.distanceMode);
        RtPrintf("[BASE61][XYZ-PLANE-SCOPE] run=%llu generation=%llu firstG=%d plane=%d mode=%d exactStop=1 auxiliaryStationary=1 nativeXYZ=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), gCode,
            frozen.rotationPlane, frozen.distanceMode);
        RtPrintf("[BASE62][XYZ-ARC-PLANES] run=%llu generation=%llu firstG=%d plane=%d mode=%d exactStop=1 auxiliaryStationary=1 nativePlane=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), gCode,
            frozen.rotationPlane, frozen.distanceMode);
        RtPrintf("[BASE63][XYZ-WCS-SCOPE] run=%llu generation=%llu wcs=%d plane=%d mode=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), frozen.wcsCode,
            frozen.rotationPlane, frozen.distanceMode);
        RtPrintf("[BASE64][XYZ-TOOL-SCOPE] run=%llu generation=%llu wcs=%d plane=%d mode=%d tool=%d H=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), frozen.wcsCode,
            frozen.rotationPlane, frozen.distanceMode, frozen.toolLengthMode, frozen.toolHCode);
        RtPrintf("[BASE65][XYZ-WORK-SCOPE] run=%llu generation=%llu wcs=%d plane=%d mode=%d tool=%d H=%d work=%d W=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation), frozen.wcsCode,
            frozen.rotationPlane, frozen.distanceMode, frozen.toolLengthMode, frozen.toolHCode,
            frozen.workMode, frozen.workWCode);
        RtPrintf("[BASE66][XYZ-ROTATION-SCOPE] run=%llu generation=%llu plane=%d mode=%d rotation=%d work=%d W=%d exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation),
            frozen.rotationPlane, frozen.distanceMode, frozen.rotationMode,
            frozen.workMode, frozen.workWCode);
        RtPrintf("[BASE67][XYZ-SCALE-MIRROR-SCOPE] run=%llu generation=%llu plane=%d mode=%d scaling=%d mirrorMask=%u factorBits=%llu exactStop=1 auxiliaryStationary=1 beforeSubmit=1\n",
            static_cast<unsigned long long>(frozen.runToken),
            static_cast<unsigned long long>(frozen.generation),
            frozen.rotationPlane, frozen.distanceMode, frozen.scalingMode,
            static_cast<unsigned>(frozen.mirrorMask),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.scalingFactor)));
    }
    // Use the existing integer transport: the target RtPrintf prints float conversions as "f".
    RtPrintf("[AXIS-IDENTITY][FROZEN] schema=%u run=%llu generation=%llu exists=%u%u%u%u%u%u%u%u role=%u mode=%u ecc=%u\n",
        frozen.schema, static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation),
        static_cast<unsigned>(frozen.axisIdentity.exists[0]), static_cast<unsigned>(frozen.axisIdentity.exists[1]),
        static_cast<unsigned>(frozen.axisIdentity.exists[2]), static_cast<unsigned>(frozen.axisIdentity.exists[3]),
        static_cast<unsigned>(frozen.axisIdentity.exists[4]), static_cast<unsigned>(frozen.axisIdentity.exists[5]),
        static_cast<unsigned>(frozen.axisIdentity.exists[6]), static_cast<unsigned>(frozen.axisIdentity.exists[7]),
        static_cast<unsigned>(frozen.axisIdentity.electrodeAxisPlusOne), static_cast<unsigned>(frozen.axisIdentity.systemMode),
        static_cast<unsigned>(frozen.axisIdentity.eccentricEnabled));
    RtPrintf("[COORD][FROZEN] run=%llu generation=%llu revision=%llu wcs=%d offsetXMMBits=%llu offsetYMMBits=%llu offsetZMMBits=%llu\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation),
        static_cast<unsigned long long>(frozen.revision), frozen.wcsCode,
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.extOffsetMM[0] + frozen.wcsOffsetMM[0])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.extOffsetMM[1] + frozen.wcsOffsetMM[1])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.extOffsetMM[2] + frozen.wcsOffsetMM[2])));
    RtPrintf("[TOOL][FROZEN] run=%llu generation=%llu mode=%d H=%d rawXMMBits=%llu rawYMMBits=%llu rawZMMBits=%llu effectiveXMMBits=%llu effectiveYMMBits=%llu effectiveZMMBits=%llu\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation), frozen.toolLengthMode, frozen.toolHCode,
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.toolOffsetMM[0])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.toolOffsetMM[1])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.toolOffsetMM[2])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 0U))),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 1U))),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 2U))));
    RtPrintf("[WORK][FROZEN] run=%llu generation=%llu mode=%d W=%d rawXMMBits=%llu rawYMMBits=%llu rawZMMBits=%llu effectiveXMMBits=%llu effectiveYMMBits=%llu effectiveZMMBits=%llu\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation), frozen.workMode, frozen.workWCode,
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[0])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[1])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[2])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 0U))),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 1U))),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(NCTranslationAxisOffsetMM(frozen, 2U))));
    RtPrintf("[ROTATION][FROZEN] run=%llu generation=%llu schema=%u mode=%d plane=%d centerUMMBits=%llu centerVMMBits=%llu angleDegBits=%llu\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation),
        static_cast<unsigned int>(frozen.schema), frozen.rotationMode, frozen.rotationPlane,
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.rotationCenterMM[0])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.rotationCenterMM[1])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.rotationAngleDeg)));
    RtPrintf("[WORK-ROTATION][FROZEN] run=%llu generation=%llu schema=%u mode=%d W=%d plane=%d centerUMMBits=%llu centerVMMBits=%llu yawDegBits=%llu pitchDegBits=%llu rollDegBits=%llu matrix=0\n",
        static_cast<unsigned long long>(frozen.runToken),
        static_cast<unsigned long long>(frozen.generation),
        static_cast<unsigned int>(frozen.schema), frozen.workMode, frozen.workWCode,
        frozen.rotationPlane,
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workRotationCenterMM[0])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workRotationCenterMM[1])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[CoordinateManager::WO_ANGLE_XY_YAW])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[CoordinateManager::WO_ANGLE_XZ_PITCH])),
        static_cast<unsigned long long>(PathCoreReturnDoubleBits(frozen.workOffset[CoordinateManager::WO_ANGLE_YZ_ROLL])));
    return true;
}

int NCManager::GetG53NativeScopeAlarmSameThread()
{
    if (!CoordSys.isAbsoluteMode || CoordSys.activePlane != 17 ||
        CoordSys.toolRadiusMode != 40 || CoordSys.currentDCode != 0 ||
        m_cutterLine.leadOutRequired || m_pathHold.armed || m_pathHold.bound ||
        m_pathReplay.pending || m_gapDryRun.active || m_gapPath.active || m_gapWindow.active ||
        !m_macroStack.empty() || m_isG66Active)
        return AlarmManager::G_Code_Invalid_parameter;
    if (CoordSys.IsTranslationRunBound() &&
        (!CoordSys.IsTranslationAxisIdentityCurrent() || !IsPathCoreLiveNativeConfigCurrentSameThread()))
        return AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY;
    if (!CoordSys.IsTranslationRunFrozen())
        return (CoordSys.toolLengthMode != 49 || CoordSys.isG68Active ||
            CoordSys.isWorkpieceRotationActive || CoordSys.currentWCode != 0 ||
            CoordSys.IsScaleMirrorActive() || CoordSys.isPolarCoordinateActive)
            ? AlarmManager::G_Code_Invalid_parameter : 0;
    if (m_mode != NCOperationMode::MEMORY || m_state != NCState::RUN ||
        Close_System_Com_flag || AlarmManager::GetInstance().HasAlarm() || Homing.IsActive() ||
        IsFeedHoldActive() || CoordSys.isCAxisOffsetRotationEnabled ||
        m_pathFeed.pending || m_pathArc.pending || m_cncFeed.active || m_cncFeed.selected ||
        m_cncFeed.count != 0U || m_pathCoreCommittedBookkeeping.pendingAdmission)
        return AlarmManager::G_Code_Invalid_parameter;
    if (!CoordSys.IsTranslationRunCurrent() || !IsFixedTranslationTravelCurrentSameThread() ||
        !m_motion.MatchesNCTranslation(CoordSys.GetTranslationSnapshot()))
        return AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY;
    return 0;
}

bool NCManager::PrepareG53NativeHandoffSameThread()
{
    return PreparePositioningHandoffSameThread(53);
}

bool NCManager::PreparePositioningHandoffSameThread(int profileCode)
{
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    int alarm = GetG53NativeScopeAlarmSameThread();
    if (alarm == 0)
    {
        const MotionNCTranslationTransitionResult result = m_motion.CheckG53NativeHandoff(
            CoordSys.GetTranslationSnapshot(), m_motion.GetCurrentExecutionEpoch(), m_programMotionLease);
        if (result == MotionNCTranslationTransitionResult::ACCEPTED) return true;
        if (result == MotionNCTranslationTransitionResult::DEFERRED &&
            CoordSys.IsTranslationRunCurrent() && m_motion.MatchesNCTranslation(CoordSys.GetTranslationSnapshot()))
            return false; // No dispatch, mutation or console I/O while RT publication is busy.
        alarm = result == MotionNCTranslationTransitionResult::UNSUPPORTED_PREDECESSOR
            ? static_cast<int>(AlarmManager::G_Code_Invalid_parameter)
            : static_cast<int>(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
    }
    RtPrintf("[G%d][REJECT] alarm=%d reason=HANDOFF beforeCommit=1\n", profileCode, alarm);
    AlarmManager::GetInstance().Trigger(alarm);
    ChangeState(AlarmManager::ParentCode(alarm) == AlarmManager::G_Code_Invalid_parameter ? NCState::HOLD : NCState::ALARM);
    return false;
}

void NCManager::CommitG53NativeHandoffSameThread() noexcept
{
    CommitPositioningHandoffSameThread(53);
}

void NCManager::CommitPositioningHandoffSameThread(int profileCode) noexcept
{
    // Positioning is a boundary, never a retained cutting segment. Only
    // the accepted native tail may sever old history. The coordinate descriptor
    // stays identical; the aborting motion epoch fences every older packet.
    ClearPathCoreReplayHistorySameThread();
    ClosePathCoreCommittedRunSameThread();
    if (CoordSys.IsTranslationRunFrozen())
    {
        const NCTranslationSnapshot& frame = CoordSys.GetTranslationSnapshot();
        RtPrintf("[G%d][HANDOFF] run=%llu generation=%llu epoch=%u native=1 historyCleared=1\n",
            profileCode, static_cast<unsigned long long>(frame.runToken),
            static_cast<unsigned long long>(frame.generation),
            static_cast<unsigned int>(m_motion.GetCurrentExecutionEpoch()));
    }
}

bool NCManager::RequiresFixedTranslationSelectionTransitionSameThread(const NCBlock& block) const
{
    // BASE42: an unfrozen two-leg reference also needs the exact current
    // epoch/owner drain proof before dispatch. An older HOME/START sample or
    // a busy RT publication must defer this PC, not fail inside pair admission.
    // Direct reference blocks retain their existing pre-dispatch contract.
    if (NCGCodeSemantics::Contains(block, 28) || NCGCodeSemantics::Contains(block, 30) ||
        NCGCodeSemantics::Contains(block, 32))
        for (int axis = 0; axis < 8; ++axis)
        {
            const char letter = m_axisNames[axis];
            if (letter >= 'A' && letter <= 'Z' && letter != 'N' && block.has(letter)) return true;
        }
    if (!CoordSys.IsTranslationRunFrozen()) return false;
    if (NCGCodeSemantics::Contains(block, 162) || NCGCodeSemantics::Contains(block, 163))
        return !IsNCEccentricCRotationSelectionBlockAllowed(block) ||
            !CoordSys.IsEccentricRotationSelectionSupported(block.gCode == 162) ||
            CoordSys.isCAxisOffsetRotationEnabled != (block.gCode == 162);
    for (int positioning : {7, 28, 30, 32, 53, 161})
        if (NCGCodeSemantics::Contains(block, positioning)) return true;
    if (NCGCodeSemantics::Contains(block, 22) || NCGCodeSemantics::Contains(block, 23))
        return (NCGCodeSemantics::Contains(block, 22) ? 22 : 23) !=
            CoordSys.GetTranslationSnapshot().storedStrokeMode;

    if (NCGCodeSemantics::Contains(block, 40) || NCGCodeSemantics::Contains(block, 41) ||
        NCGCodeSemantics::Contains(block, 42))
    {
        int mode = 40, dCode = 0;
        NCTranslationSnapshot next{};
        return !PathCoreDecodeCutterSelection(block, CoordSys, mode, dCode) ||
            !CoordSys.PrepareToolRadiusSelectionTransition(mode, dCode, next) ||
            !SameNCTranslationSnapshot(CoordSys.GetTranslationSnapshot(), next);
    }
    if (NCGCodeSemantics::Contains(block, 15) || NCGCodeSemantics::Contains(block, 16))
    {
        int polarMode = 15;
        NCTranslationSnapshot next{};
        return !PathCoreDecodePolarSelection(block, CoordSys, polarMode) ||
            !CoordSys.PreparePolarTransition(polarMode, next) ||
            !SameNCTranslationSnapshot(CoordSys.GetTranslationSnapshot(), next);
    }
    for (int selector : {50, 51, 150, 151})
        if (NCGCodeSemantics::Contains(block, selector))
        {
            int code = 0; double values[8] = {}; bool axes[8] = {}; double factor = 1.0;
            NCTranslationSnapshot next{};
            return !PathCoreDecodeScaleMirrorSelection(block, CoordSys, code, values, axes, factor) ||
                !CoordSys.PrepareScaleMirrorTransition(code, values, axes, factor, next) ||
                !SameNCTranslationSnapshot(CoordSys.GetTranslationSnapshot(), next);
        }
    for (int code : {168, 169})
    {
        int workMode = 169, wCode = 0;
        if (NCGCodeSemantics::Contains(block, code) &&
            TryDecodeNCWorkSelection(code, block.has('W'), block.val('W'), workMode, wCode) &&
            (workMode != (CoordSys.isWorkpieceRotationActive ? 168 : 169) ||
             wCode != CoordSys.currentWCode || (workMode == 168 &&
                (block.has('X') || block.has('Y'))))) return true;
    }
    NCArcPlaneAxes rotationAxes{};
    if (!TryGetNCArcPlaneAxes(CoordSys.activePlane, rotationAxes)) return true;
    if ((NCGCodeSemantics::Contains(block, 69) && CoordSys.isG68Active) ||
        (NCGCodeSemantics::Contains(block, 68) &&
            (!CoordSys.isG68Active ||
             PathCoreReturnDoubleBits(CoordSys.ToInternalUnit(block.val(rotationAxes.uAddress), false)) != PathCoreReturnDoubleBits(CoordSys.g68CenterWCS[rotationAxes.u]) ||
             PathCoreReturnDoubleBits(CoordSys.ToInternalUnit(block.val(rotationAxes.vAddress), false)) != PathCoreReturnDoubleBits(CoordSys.g68CenterWCS[rotationAxes.v]) ||
             PathCoreReturnDoubleBits(block.val('R')) != PathCoreReturnDoubleBits(CoordSys.g68Angle)))) return true;
    for (int plane : {17, 18, 19})
        if (NCGCodeSemantics::Contains(block, plane) && CoordSys.activePlane != plane) return true;
    if ((!CoordSys.isInchMode && NCGCodeSemantics::Contains(block, 20)) ||
        (CoordSys.isInchMode && NCGCodeSemantics::Contains(block, 21))) return true;
    if ((CoordSys.isAbsoluteMode && NCGCodeSemantics::Contains(block, 91)) ||
        (!CoordSys.isAbsoluteMode && NCGCodeSemantics::Contains(block, 90))) return true;
    // The project has ten banks of six WCS rows. Iterate stored codes, not
    // a continuous numeric range; invalid bank gaps are never selectors.
    if (block.gCount > NC_MAX_G_CODES_PER_BLOCK) return true;
    const int wcsCount = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
    for (int i = 0; i < wcsCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        if (IsNCWorkCoordinateCode(code) && code != CoordSys.GetCurrentWCSGCode())
            return true;
    }
    for (int code : {43, 44, 49})
    {
        int toolMode = 49, hCode = 0;
        if (NCGCodeSemantics::Contains(block, code) &&
            TryDecodeNCToolLengthSelection(code, block.has('H'), block.val('H'), toolMode, hCode) &&
            (toolMode != CoordSys.toolLengthMode || hCode != CoordSys.currentHCode)) return true;
    }
    return false;
}

bool NCManager::TransitionFixedTranslationSelectionSameThread(const NCBlock& block)
{
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    if (NCGCodeSemantics::Contains(block, 53))
        return GCodeHandlers::ValidateG53Block(block, this) && PrepareG53NativeHandoffSameThread();
    for (int positioning : {7, 161})
        if (NCGCodeSemantics::Contains(block, positioning))
            return GCodeHandlers::ValidatePositioningBlock(block, this, positioning) &&
                PreparePositioningHandoffSameThread(positioning);
    for (int reference : {28, 30, 32})
        if (NCGCodeSemantics::Contains(block, reference))
            return GCodeHandlers::ValidateReferencePositionBlock(block, this) &&
                PreparePositioningHandoffSameThread(reference);
    const bool eccentricSelection = NCGCodeSemantics::Contains(block, 162) ||
        NCGCodeSemantics::Contains(block, 163);
    if (eccentricSelection && !IsFixedTranslationBlockAllowedSameThread(block)) return false;
    const bool eccentricEnabled = block.gCode == 162;
    const int arcPlane = NCGCodeSemantics::Contains(block, 18) ? 18 :
        (NCGCodeSemantics::Contains(block, 19) ? 19 : (NCGCodeSemantics::Contains(block, 17) ? 17 : 0));
    const bool planeSelection = arcPlane != 0;
    if (planeSelection && !IsFixedTranslationBlockAllowedSameThread(block)) return false;
    const int strokeMode = NCGCodeSemantics::Contains(block, 22) ? 22 :
        (NCGCodeSemantics::Contains(block, 23) ? 23 : 0);
    const bool strokeSelection = strokeMode != 0;
    // Revalidate standalone shape and source even for an idempotent selector.
    if (strokeSelection && !IsFixedTranslationBlockAllowedSameThread(block)) return false;

    int cutterMode = 40, cutterD = 0;
    const bool cutterSelection = NCGCodeSemantics::Contains(block, 40) ||
        NCGCodeSemantics::Contains(block, 41) || NCGCodeSemantics::Contains(block, 42);
    const bool cutterShape = !cutterSelection || PathCoreDecodeCutterSelection(block, CoordSys, cutterMode, cutterD);
    int polarMode = 15;
    const bool polarSelection = NCGCodeSemantics::Contains(block, 15) || NCGCodeSemantics::Contains(block, 16);
    const bool polarShape = !polarSelection || PathCoreDecodePolarSelection(block, CoordSys, polarMode);
    int affineCode = 0; double affineValues[8] = {}; bool affineAxes[8] = {}; double affineFactor = 1.0;
    const bool affineSelection = NCGCodeSemantics::Contains(block, 50) ||
        NCGCodeSemantics::Contains(block, 51) || NCGCodeSemantics::Contains(block, 150) ||
        NCGCodeSemantics::Contains(block, 151);
    const bool affineShape = !affineSelection || PathCoreDecodeScaleMirrorSelection(block,
        CoordSys, affineCode, affineValues, affineAxes, affineFactor);
    const int unitsMode = NCGCodeSemantics::Contains(block, 20) ? 20 :
        (NCGCodeSemantics::Contains(block, 21) ? 21 : 0);
    const bool unitsSelection = unitsMode != 0;
    const int mode = NCGCodeSemantics::Contains(block, 91) ? 91 :
        (NCGCodeSemantics::Contains(block, 90) ? 90 : 0);
    int wcs = 0;
    const int wcsCount = block.gCount > 0 ?
        (std::min)(block.gCount, NC_MAX_G_CODES_PER_BLOCK) : (block.hasG ? 1 : 0);
    for (int i = 0; i < wcsCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        if (IsNCWorkCoordinateCode(code)) wcs = code;
    }
    const bool workCoordinateSelection = wcs != 0;
    // An equal extended selector is still a checked standalone operation.
    if (wcs > 59 && !IsFixedTranslationBlockAllowedSameThread(block)) return false;
    int toolMode = 49, hCode = 0;
    bool toolSelection = false;
    for (int code : {43, 44, 49})
        if (NCGCodeSemantics::Contains(block, code) &&
            TryDecodeNCToolLengthSelection(code, block.has('H'), block.val('H'), toolMode, hCode))
            toolSelection = true;
    int workMode = 169, wCode = 0;
    bool workpieceSelection = false;
    for (int code : {168, 169})
        if (NCGCodeSemantics::Contains(block, code) &&
            TryDecodeNCWorkSelection(code, block.has('W'), block.val('W'), workMode, wCode))
            workpieceSelection = true;
    NCArcPlaneAxes workAxes{};
    if (!TryGetNCArcPlaneAxes(CoordSys.activePlane, workAxes)) return false;
    const bool hasWorkCenter = workpieceSelection &&
        (block.has(workAxes.uAddress) || block.has(workAxes.vAddress));
    const double workCenterU = hasWorkCenter ?
        CoordSys.ToInternalUnit(block.val(workAxes.uAddress), false) : 0.0;
    const double workCenterV = hasWorkCenter ?
        CoordSys.ToInternalUnit(block.val(workAxes.vAddress), false) : 0.0;
    const int rotationMode = NCGCodeSemantics::Contains(block, 68) ? 68 :
        (NCGCodeSemantics::Contains(block, 69) ? 69 : 0);
    const bool rotationSelection = rotationMode != 0;
    NCArcPlaneAxes rotationAxes{};
    if (!TryGetNCArcPlaneAxes(CoordSys.activePlane, rotationAxes)) return false;
    // Idempotent new-plane rotation/affine/H/WORK selections must still
    // pass whole-block validation; no settings or T/M effects can hide here.
    if ((rotationSelection || affineSelection || toolSelection || workpieceSelection) &&
        CoordSys.activePlane != 17 &&
        !IsFixedTranslationBlockAllowedSameThread(block)) return false;
    if (!RequiresFixedTranslationSelectionTransitionSameThread(block)) return true;
    const char* selectionKind = eccentricSelection ? "ECCENTRIC" : planeSelection ? "PLANE" : strokeSelection ? "STROKE" : cutterSelection ? "CUTTER" : polarSelection ? "POLAR" : affineSelection ? "SCALE-MIRROR" : (workpieceSelection ? "WORK" : (rotationSelection ? "ROTATION" :
        (toolSelection ? "TOOL" : (workCoordinateSelection ? "WCS" : (unitsSelection ? "UNITS" : "MODE")))));
    const auto reject = [this, selectionKind](const char* reason) -> bool
    {
        RtPrintf("[COORD][%s-REJECT] reason=%s beforeCommit=1\n", selectionKind, reason);
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        return false;
    };
    const int codeCount = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
    if (codeCount != 1 || block.mCount != 0 || !affineShape || !polarShape || !cutterShape) return reject("SHAPE");
    for (char word = 'A'; word <= 'Z'; ++word)
        if (word != 'N' && word != 'G' && !(toolSelection && word == 'H') &&
            !(cutterSelection && cutterMode != 40 && word == 'D') &&
            !(workpieceSelection && (word == 'W' ||
                (workMode == 168 && (word == workAxes.uAddress || word == workAxes.vAddress)))) &&
            !(rotationMode == 68 && (word == rotationAxes.uAddress || word == rotationAxes.vAddress || word == 'R')) &&
            !(affineSelection && (word == 'X' || word == 'Y' || word == 'Z' || (affineCode == 51 && word == 'P'))) &&
            block.has(word)) return reject("SHAPE");
    if ((rotationMode == 68 && (!block.has(rotationAxes.uAddress) || !block.has(rotationAxes.vAddress) || !block.has('R'))) ||
        (workpieceSelection && block.has(workAxes.uAddress) != block.has(workAxes.vAddress)))
        return reject("SHAPE");
    // Completion includes NC receipts and RT ingress/replay/physical drain.
    // Never invalidate outstanding work to make a coordinate change appear ready.
    if (m_state != NCState::RUN || m_mode != NCOperationMode::MEMORY ||
        Close_System_Com_flag || AlarmManager::GetInstance().HasAlarm() ||
        Homing.IsActive() || IsFeedHoldActive() || !m_macroStack.empty() || m_isG66Active ||
        m_pathFeed.pending || m_pathArc.pending || m_pathReplay.pending ||
        m_cncFeed.active || m_cncFeed.selected || m_cncFeed.count != 0U ||
        m_pathHold.armed || m_pathHold.bound || m_gapDryRun.active ||
        m_gapPath.active || m_gapWindow.active || m_pathCoreCommittedBookkeeping.pendingAdmission ||
        !IsPathCoreLiveNativeConfigCurrentSameThread() || !IsFixedTranslationTravelCurrentSameThread())
        return reject("SCOPE");
    const NCTranslationSnapshot previous = CoordSys.GetTranslationSnapshot();
    NCTranslationSnapshot next{};
    const MotionExecutionEpoch epoch = m_motion.GetCurrentExecutionEpoch();
    if (!CoordSys.IsTranslationRunCurrent() ||
        !m_motion.MatchesNCTranslation(previous)) return reject("SOURCE");
    bool prepared = false;
    if (eccentricSelection) prepared = CoordSys.PrepareEccentricRotationTransition(eccentricEnabled, next);
    else if (planeSelection) prepared = CoordSys.PrepareArcPlaneTransition(arcPlane, next);
    else if (strokeSelection) prepared = CoordSys.PrepareStoredStrokeTransition(strokeMode, next);
    else if (cutterSelection) prepared = CoordSys.PrepareToolRadiusSelectionTransition(cutterMode, cutterD, next);
    else if (polarSelection) prepared = CoordSys.PreparePolarTransition(polarMode, next);
    else if (affineSelection) prepared = CoordSys.PrepareScaleMirrorTransition(affineCode, affineValues, affineAxes, affineFactor, next);
    else if (workpieceSelection) prepared = CoordSys.PrepareWorkpieceTransition(workMode, wCode,
        hasWorkCenter, workCenterU, workCenterV, next);
    else if (rotationSelection) prepared = CoordSys.PreparePlanarRotationTransition(rotationMode,
        rotationMode == 68 ? CoordSys.ToInternalUnit(block.val(rotationAxes.uAddress), false) : 0.0,
        rotationMode == 68 ? CoordSys.ToInternalUnit(block.val(rotationAxes.vAddress), false) : 0.0,
        rotationMode == 68 ? block.val('R') : 0.0, next);
    else if (toolSelection) prepared = CoordSys.PrepareToolLengthTransition(toolMode, hCode, next);
    else if (workCoordinateSelection) prepared = CoordSys.PrepareWorkCoordinateTransition(wcs, next);
    else if (unitsSelection) prepared = CoordSys.PrepareUnitModeTransition(unitsMode, next);
    else prepared = CoordSys.PrepareDistanceModeTransition(mode, next);
    if (!prepared)
    {
        if (!eccentricSelection && !planeSelection && !workCoordinateSelection && !toolSelection && !rotationSelection && !workpieceSelection && !affineSelection && !polarSelection && !cutterSelection)
            return reject("SOURCE");
        RtPrintf("[COORD][%s-REJECT] wcs=%d H=%d W=%d reason=TARGET_FRAME beforeCommit=1\n",
            selectionKind, wcs, hCode, wCode);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (workpieceSelection && SameNCTranslationSnapshot(previous, next))
    {
        // Explicit XY may resolve to the already selected native pivot. Keep
        // the descriptor/history intact, but bind the normal setter to this
        // exact original request so it cannot reinterpret XY in the new frame.
        if (!m_motion.HasExactExecutionDrainAcknowledgement(epoch, m_programMotionLease))
            return false;
        if (!CoordSys.CommitWorkpieceTransition(workMode, wCode, hasWorkCenter,
            workCenterU, workCenterV, next)) return reject("COMMIT");
        RtPrintf("[COORD][WORK-NOOP] run=%llu generation=%llu revision=%llu W=%d epoch=%u drained=1\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            static_cast<unsigned long long>(next.revision), next.workWCode, static_cast<unsigned int>(epoch));
        return true;
    }
    const MotionNCTranslationTransitionResult transition =
        m_motion.TryTransitionNCTranslation(previous, next, epoch, m_programMotionLease);
    if (transition == MotionNCTranslationTransitionResult::UNSUPPORTED_PREDECESSOR)
    {
        RtPrintf("[COORD][%s-REJECT] reason=PREDECESSOR_REQUIRES_EXACT_STOP beforeCommit=1\n",
            selectionKind);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (transition != MotionNCTranslationTransitionResult::ACCEPTED)
    {
        // PUBLICATION_BUSY and reservation contention are bounded retry
        // outcomes, not mapping corruption. No dispatch or setting exists yet.
        if (CoordSys.IsTranslationRunCurrent() && m_motion.MatchesNCTranslation(previous))
            return false;
        return reject("SOURCE_CHANGED");
    }
    bool committed = false;
    if (eccentricSelection) committed = CoordSys.CommitEccentricRotationTransition(next);
    else if (planeSelection) committed = CoordSys.CommitArcPlaneTransition(next);
    else if (strokeSelection) committed = CoordSys.CommitStoredStrokeTransition(next);
    else if (cutterSelection) committed = CoordSys.CommitToolRadiusSelectionTransition(next);
    else if (polarSelection) committed = CoordSys.CommitPolarTransition(next);
    else if (affineSelection) committed = CoordSys.CommitScaleMirrorTransition(next);
    else if (workpieceSelection) committed = CoordSys.CommitWorkpieceTransition(workMode, wCode,
        hasWorkCenter, workCenterU, workCenterV, next);
    else if (rotationSelection) committed = CoordSys.CommitPlanarRotationTransition(next);
    else if (toolSelection) committed = CoordSys.CommitToolLengthTransition(next);
    else if (workCoordinateSelection) committed = CoordSys.CommitWorkCoordinateTransition(next);
    else if (unitsSelection) committed = CoordSys.CommitUnitModeTransition(next);
    else committed = CoordSys.CommitDistanceModeTransition(next);
    if (!committed) return reject("COMMIT");
    m_fixedTranslationTravelGeneration = next.generation;
    m_motion.SetNextCommandTranslation(next);
    ClearPathCoreReplayHistorySameThread();
    InvalidatePathCoreReturnCursorSameThread();
    const int oldAffineSelection = affineCode <= 51 ? previous.scalingMode : static_cast<int>(previous.mirrorMask);
    const int newAffineSelection = affineCode <= 51 ? next.scalingMode : static_cast<int>(next.mirrorMask);
    RtPrintf("[COORD][%s-SWITCH] run=%llu from=%d to=%d oldGeneration=%llu generation=%llu revision=%llu epoch=%u drained=1\n",
        selectionKind, static_cast<unsigned long long>(next.runToken),
        eccentricSelection ? (previous.axisIdentity.eccentricEnabled ? 162 : 163) : planeSelection ? previous.rotationPlane : strokeSelection ? previous.storedStrokeMode : cutterSelection ? previous.cutterMode : polarSelection ? previous.polarMode : affineSelection ? oldAffineSelection : workpieceSelection ? previous.workMode : (rotationSelection ? previous.rotationMode :
            (toolSelection ? previous.toolLengthMode : (workCoordinateSelection ? previous.wcsCode : (unitsSelection ? previous.unitsMode : previous.distanceMode)))),
        eccentricSelection ? (next.axisIdentity.eccentricEnabled ? 162 : 163) : planeSelection ? next.rotationPlane : strokeSelection ? next.storedStrokeMode : cutterSelection ? next.cutterMode : polarSelection ? next.polarMode : affineSelection ? newAffineSelection : workpieceSelection ? next.workMode : (rotationSelection ? next.rotationMode :
            (toolSelection ? next.toolLengthMode : (workCoordinateSelection ? next.wcsCode : (unitsSelection ? next.unitsMode : next.distanceMode)))),
        static_cast<unsigned long long>(previous.generation), static_cast<unsigned long long>(next.generation),
        static_cast<unsigned long long>(next.revision), static_cast<unsigned int>(epoch));
    if (cutterSelection)
        RtPrintf("[CUTTER][SELECTED] run=%llu generation=%llu mode=%d D=%d radiusMMBits=%llu native=TOOL_CENTER_MM\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            next.cutterMode, next.cutterD, static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.cutterRadiusMM)));
    if (polarSelection)
        RtPrintf("[POLAR][SELECTED] run=%llu generation=%llu mode=%d native=CARTESIAN_MM\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation), next.polarMode);
    if (affineSelection)
        RtPrintf("[SCALE-MIRROR][SELECTED] run=%llu generation=%llu g=%d scaling=%d mirrorMask=%u factorBits=%llu scaleXBits=%llu scaleYBits=%llu scaleZBits=%llu mirrorXBits=%llu mirrorYBits=%llu mirrorZBits=%llu\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            affineCode, next.scalingMode, static_cast<unsigned>(next.mirrorMask),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.scalingFactor)),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.scalingCenterMM[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.scalingCenterMM[1])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.scalingCenterMM[2])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.mirrorCenterMM[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.mirrorCenterMM[1])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.mirrorCenterMM[2])));
    if (workpieceSelection)
        RtPrintf("[WORK][SELECTED] run=%llu generation=%llu mode=%d oldW=%d W=%d plane=%d rawXMMBits=%llu rawYMMBits=%llu rawZMMBits=%llu yawDegBits=%llu pitchDegBits=%llu rollDegBits=%llu nativeCenterUMMBits=%llu nativeCenterVMMBits=%llu matrix=0\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            next.workMode, previous.workWCode, next.workWCode, next.rotationPlane,
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[1])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[2])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[CoordinateManager::WO_ANGLE_XY_YAW])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[CoordinateManager::WO_ANGLE_XZ_PITCH])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workOffset[CoordinateManager::WO_ANGLE_YZ_ROLL])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workRotationCenterMM[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.workRotationCenterMM[1])));
    if (rotationSelection)
        RtPrintf("[ROTATION][SELECTED] run=%llu generation=%llu mode=%d plane=%d centerUMMBits=%llu centerVMMBits=%llu angleDegBits=%llu matrix=0\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            next.rotationMode, next.rotationPlane,
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.rotationCenterMM[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.rotationCenterMM[1])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.rotationAngleDeg)));
    if (toolSelection)
        RtPrintf("[TOOL][SELECTED] run=%llu generation=%llu mode=%d oldH=%d H=%d rawXMMBits=%llu rawYMMBits=%llu rawZMMBits=%llu\n",
            static_cast<unsigned long long>(next.runToken), static_cast<unsigned long long>(next.generation),
            next.toolLengthMode, previous.toolHCode, next.toolHCode,
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.toolOffsetMM[0])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.toolOffsetMM[1])),
            static_cast<unsigned long long>(PathCoreReturnDoubleBits(next.toolOffsetMM[2])));
    return true;
}

bool NCManager::IsFixedTranslationBlockAllowedSameThread(const NCBlock& block)
{
    if(m_g76Sphere->active){
        RejectG76SphereSameThread("NEXT_BLOCK_BEFORE_P50_COMPLETION",AlarmManager::PATH_EXECUTION_NOT_READY);
        return false;
    }
    // EDM307: a completed EDM path can reach a literal M00 or M30 in
    // its exact frozen frame. A newer proven motion owns subsequent stops.
    const auto& parent = *m_g76Sphere;
    const int checkpointM = block.mCount == 1 ? block.mCode[0] : -1;
    const bool analytic = (parent.sourceG >= 1 && parent.sourceG <= 3) || parent.sourceG == 33;
    const bool g76Checkpoint = parent.sourceG == 76 &&
        (checkpointM == 0 || NCG76Mode::IsImplemented(parent.sourceP) ||
         (parent.sourceP == 50U && parent.request.orbitInspectionRounds != 0U));
    if ((checkpointM == 0 || checkpointM == 30) && parent.completed &&
        (analytic || g76Checkpoint) &&
        parent.run == m_pathCoreLiveBookkeeping.currentRunToken &&
        parent.cache == GetBaseProgramCache().GetGeneration())
    {
        const auto completedLaterMotion = [&]() noexcept
        {
            // Keep the original EDM check when the epoch changed without an
            // intervening successful, program-committed motion (e.g. a stop).
            auto& last = m_edm171Air->ledger;
            if (!m_blockLifecycleLedger.GetLastMotionCompletedSnapshot(last) ||
                last.dispatchId <= parent.dispatch ||
                last.dispatchId >= m_currentExecutingBlockDispatchId ||
                !last.programCommitted || !last.programCommit.IsValid() ||
                last.programCommit.scope != NCProgramScope::MEMORY ||
                last.programCommit.cacheGeneration != parent.cache ||
                last.programCommit.sequence <= parent.commit ||
                !last.terminalSuccess || last.terminalFailure || last.motionCaptureOverflow ||
                !last.motionSegmentCount || last.motionSegmentCount > last.motionSegments.size() ||
                last.motionFailedCount ||
                last.motionCompletedCount != last.motionSegmentCount ||
                last.motionTerminalCount != last.motionSegmentCount ||
                parent.owner.owner != MotionOwner::AUTO ||
                !parent.owner.Matches(m_programMotionLease) ||
                !m_motion.IsMotionOwnerLeaseCurrent(parent.owner) ||
                m_motion.HasPendingSafetyOrRecoveryRequests() ||
                !m_motion.IsGroupNCDrained() || !m_motion.IsGroupDone())
                return false;

            const auto epoch = m_motion.GetCurrentExecutionEpoch();
            for (unsigned i = 0U; i < last.motionSegmentCount; ++i)
            {
                const auto& segment = last.motionSegments[i];
                if (!segment.completed || !segment.terminal || !segment.identity.IsAssigned() ||
                    segment.identity.source != MotionCommandSource::NC_MEMORY ||
                    segment.identity.sourceBlockId != static_cast<MotionSourceBlockId>(last.programCommit.sourcePC) ||
                    segment.identity.epoch != epoch || segment.owner != parent.owner.owner ||
                    segment.ownerGeneration != parent.owner.generation)
                    return false;
            }
            return true;
        };
        if (!completedLaterMotion())
        {
            if (!IsCompletedEDMProcessPathTerminalAllowedSameThread(block, checkpointM))
            {
                RejectG76SphereSameThread(checkpointM == 0 ? "COMPLETED_PARENT_M00_SCOPE" :
                    "PROCESS_PATH_M30_COMPLETION_SCOPE", AlarmManager::PATH_EXECUTION_NOT_READY);
                return false;
            }
            if (checkpointM == 0)
                RtPrintf("[EDM340_FIX3] event=COMPLETED_PARENT_M00_ACCEPTED session=%llu parentPC=%d pc=%d sourceG=%d evidence=EXACT_COMPLETED_PARENT_FRAME_LEDGER_DRAIN motionSubmitted=0 discharge=0\n",
                    static_cast<unsigned long long>(parent.session), parent.pc, GetActiveDispatchPC(), parent.sourceG);
            return true;
        }
        RtPrintf("[EDM340] event=CHECKPOINT_AFTER_LATER_MOTION M=%d parentPC=%d motionPC=%d pc=%d epoch=%llu\n",
            checkpointM, parent.pc, m_edm171Air->ledger.programCommit.sourcePC, GetActiveDispatchPC(),
            static_cast<unsigned long long>(m_motion.GetCurrentExecutionEpoch()));
    }
    if(IsG76SphereBlock(block))return ValidateG76SphereBlockSameThread(block,GetActiveDispatchPC(),0);
    if(IsEDMProcessPathCandidateSameThread(block))
        return ValidateEDMProcessPathBlockSameThread(block,GetActiveDispatchPC(),0);
    if(NCGCodeSemantics::Contains(block,80))return ValidateG80BlockSameThread(block,GetActiveDispatchPC(),0);
    if (m_edm171Air->selected && (NCGCodeSemantics::Contains(block,1) || NCGCodeSemantics::Contains(block,2) || NCGCodeSemantics::Contains(block,3)))
        return IsEDM171AirGrantCurrentSameThread() &&
            IsG76OrbitFrameCurrentSameThread(m_edm171Air->mode==2U,m_edm171Air->mode==2U) &&
            !m_g76Orbit->active && IsPathCoreLiveNativeConfigCurrentSameThread();
    if (NCGCodeSemantics::Contains(block,76)) return IsG76OrbitBlockAllowedSameThread(block);
    if (m_g76Orbit->active)
    {
        RejectG76OrbitSameThread("NEXT_BLOCK_BEFORE_CYCLE_COMPLETION",AlarmManager::PATH_EXECUTION_NOT_READY);
        return false;
    }
    // WCS selection belongs to stopped prearm setup. A frozen coordinate
    // handoff runs before ExecuteBlock, so fence even an idle EDM173 arm here
    // before its selected frame can change ahead of the authored-source guard.
    if (m_edm94.latched && EDM173::IsArm(m_edm94.gapHistoryArm))
    {
        bool workCoordinateSelection = block.hasG && IsNCWorkCoordinateCode(block.gCode);
        const int storedCount = block.gCount > 0 ?
            (std::min)(block.gCount, NC_MAX_G_CODES_PER_BLOCK) : 0;
        for (int i = 0; i < storedCount; ++i)
            workCoordinateSelection = workCoordinateSelection || IsNCWorkCoordinateCode(block.gCodes[i]);
        if (workCoordinateSelection)
        {
            RejectG76OrbitSameThread("EDM173_WCS_AFTER_ARM",AlarmManager::PATH_EXECUTION_NOT_READY);
            return false;
        }
    }
    // EDM184: the completed EDM173 bracket retains its frozen work rotation
    // through M30. Its exact terminal source/stop/owner proof is independent
    // of the generic XYZ feed frame; this grants no new motion authority.
    if (m_edm94.latched && EDM173::IsArm(m_edm94.gapHistoryArm) &&
        block.mCount == 1 && block.mCode[0] == 30)
    {
        if (IsEDM173TerminalBlockAllowedSameThread(block)) return true;
        RejectG76OrbitSameThread("EDM173_TERMINAL_SCOPE",AlarmManager::PATH_EXECUTION_NOT_READY);
        return false;
    }
    if (m_g76PowerInhibited && NCGCodeSemantics::Contains(block,180)
        && !IsEDM173BracketBlockSameThread(block))
    {
        // EDM234_RETIRED_G76_LINE_BRACKET_BEGIN
        // The power inhibit also belongs to true GAP G76. Keep it asserted
        // while admitting only the released sequence's exact line controls.
        const auto retiredG76LineControl = [&]() noexcept {
            const auto& history=m_edm237;const auto& q=m_edm234;const auto& s=m_edm94;const int pc=GetActiveDispatchPC();
            if(history.authorized)
            {
                // A retired G76 keeps power inhibited through each following four-row parent.
                // ExecuteBlock advances the finish ordinal before this gate.
                if(!IsEDM237SequenceScopeCurrentSameThread()||!history.parentIndex||history.parentIndex>=history.parentCount||history.parentIndex>=4U||
                    (history.kinds[history.parentIndex-1U]!=2U&&!(((history.program==240U||history.program==241U||history.program==243U)&&
                        (history.kinds[history.parentIndex-1U]==6U||history.kinds[history.parentIndex-1U]==7U))||
                        (history.program==244U&&history.kinds[history.parentIndex-1U]==7U)||
                        (history.program==245U&&history.kinds[history.parentIndex-1U]==6U)||
                        (history.program==246U&&history.kinds[history.parentIndex-1U]==7U)))||history.kinds[history.parentIndex]!=5U||!history.firstRecipeBound||
                    !history.firstReleased||!history.firstSession||history.previousSession<history.firstSession||
                    history.releasePending||!history.previousFinishDispatch||history.releaseTick<=history.previousReleaseFloorTick||
                    m_g76Orbit->active||!IsEDM234BracketShapeValid(block))return false;
                const int armPC=history.armPC[history.parentIndex];
                if(block.val('P')==274.0)
                    return pc==armPC&&IsEDM237NextArmCurrentSameThread(pc,274U)&&
                        IsEDM94TranslationBracketAllowedSameThread(block);
                return block.val('P')==275.0&&pc==armPC+5&&history.stageRecipeBound&&history.stageStarted&&!history.awaitNext&&
                    s.latched&&s.gapHistoryArm==274U&&s.armPC==armPC&&s.session==history.currentSession&&s.session>history.previousSession&&
                    s.ready&&s.everArmed&&!s.armPending&&s.moves==4U&&s.next==5U&&history.currentRowBound==4U&&
                    history.motionDispatch&&m_currentExecutingBlockDispatchId>history.motionDispatch&&
                    s.pc[0U]==armPC+1&&s.pc[1U]==armPC+2&&s.pc[2U]==armPC+3&&s.pc[3U]==armPC+4&&s.pc[4U]==pc&&
                    s.run==history.run&&s.cache==history.cache&&s.lease.Matches(history.lease)&&
                    !s.cancelled&&!s.resetSeen&&!s.resetCommitted&&!s.releaseRequested&&!s.rtFaultReported&&
                    !s.finishPending&&!s.complete&&!s.normalEndCommitted&&!s.completionReleaseRequested&&
                    IsEDM94TranslationBracketAllowedSameThread(block);
            }
            if(q.authorized&&q.program==236U)
            {
                // The first G76 of the reverse four-stage sequence leaves
                // discharge inhibited across all three ordinary parents.
                // Each arm/finish uses only its own current stage receipt.
                if(!IsEDM236SequenceScopeCurrentSameThread()||!q.parentIndex||q.parentIndex>=4U||
                    q.kinds[q.parentIndex]==2U||!q.firstRecipeBound||!q.firstSession||!q.previousSession||
                    q.releasePending||!q.firstFinishDispatch||q.releaseTick<=q.previousReleaseFloorTick||
                    m_g76Orbit->active||!IsEDM234BracketShapeValid(block))return false;
                const int armPC=q.firstArmPC+static_cast<int>(q.parentIndex*3U);
                if(block.val('P')==274.0)
                    return pc==armPC&&IsEDM236NextArmCurrentSameThread(pc,274U)&&
                        IsEDM94TranslationBracketAllowedSameThread(block);
                return block.val('P')==275.0&&pc==armPC+2&&q.stageRecipeBound&&q.stageStarted&&!q.awaitNext&&
                    s.latched&&s.gapHistoryArm==274U&&s.armPC==armPC&&s.session==q.currentSession&&s.session>q.previousSession&&
                    s.ready&&s.everArmed&&!s.armPending&&s.moves==1U&&s.next==s.moves+1U&&q.motionDispatch&&
                    m_currentExecutingBlockDispatchId>q.motionDispatch&&s.pc[0U]==armPC+1&&s.pc[1U]==pc&&
                    s.run==q.run&&s.cache==q.cache&&s.lease.Matches(q.lease)&&
                    !s.cancelled&&!s.resetSeen&&!s.resetCommitted&&!s.releaseRequested&&!s.rtFaultReported&&
                    !s.finishPending&&!s.complete&&!s.normalEndCommitted&&!s.completionReleaseRequested&&
                    IsEDM94TranslationBracketAllowedSameThread(block);
            }
            if(!q.authorized||q.arms[0U]!=EDM173::B2ArmP||q.arms[1U]!=274U||
                !q.firstRecipeBound||!q.firstSession||!q.firstReleased||q.releasePending||
                !q.firstFinishDispatch||q.releaseTick<=q.releaseFloorTick||
                !IsEDM234SequenceScopeCurrentSameThread()||m_g76Orbit->active||
                !IsEDM234BracketShapeValid(block))return false;
            if(block.val('P')==274.0)
                return pc==q.firstArmPC+3&&IsEDM234NextArmCurrentSameThread(pc,274U)&&
                    IsEDM94TranslationBracketAllowedSameThread(block);
            // ExecuteBlock's authored guard has advanced the one motion row
            // to its finish ordinal before this frozen-frame gate runs.
            return block.val('P')==275.0&&pc==q.firstArmPC+5&&q.secondStarted&&
                s.latched&&s.gapHistoryArm==274U&&s.armPC==q.firstArmPC+3&&s.session>q.firstSession&&
                s.ready&&s.everArmed&&!s.armPending&&s.moves==1U&&s.next==s.moves+1U&&q.motionDispatch&&
                m_currentExecutingBlockDispatchId>q.motionDispatch&&s.pc[0U]==q.firstArmPC+4&&s.pc[1U]==pc&&
                s.run==q.run&&s.cache==q.cache&&s.lease.Matches(q.lease)&&
                !s.cancelled&&!s.resetSeen&&!s.resetCommitted&&!s.releaseRequested&&!s.rtFaultReported&&
                !s.finishPending&&!s.complete&&!s.normalEndCommitted&&!s.completionReleaseRequested&&
                IsEDM94TranslationBracketAllowedSameThread(block);
        };
        if(!retiredG76LineControl())
        {
            RejectG76OrbitSameThread("EDM_BRACKET_DURING_AIR_RUN",AlarmManager::G_Code_Invalid_parameter);
            return false;
        }
        // EDM234_RETIRED_G76_LINE_BRACKET_END
    }
    // EDM94 is a separately preflighted, stopped-only G91 physical bracket.
    // Only its exact P85/P86 scope may bypass the generic retained/GAP ban.
    if (IsEDM94TranslationBracketAllowedSameThread(block)) return true;
    // This pure shape gate may run before dispatch for a frozen frame. Exact
    // authored-source preflight still precedes every ExecuteBlock side effect.
    if (IsEDMRecipeEditRequest(block))
    {
        if(m_edm237.authorized&&(m_edm237.program==240U||m_edm237.program==241U||m_edm237.program==242U||m_edm237.program==243U||m_edm237.program==244U||m_edm237.program==245U||m_edm237.program==246U||m_edm237.program==247U||m_edm237.program==248U))
        {
            const int pc=GetActiveDispatchPC();const auto* source=GetBaseProgramCache().TryGetLine(pc);
            EDMRecipeControl::Request decoded{};
            if(source&&DecodeEDMRecipeEditBlock(block,source->parsedBlock,decoded)&&IsEDM240RecipeBridgeCurrentSameThread(pc))return true;
            RejectEDM94SameThread("EDM240_FIXED_BRIDGE_SCOPE",m_gapDryRun.sourceLine);return false;
        }
        if (IsEDMRecipeEditBlockShapeValid(block) && IsEDMRecipeStoppedAuthorityCurrentSameThread()) return true;
        RejectEDMRecipeEditSameThread(0, "FIXED_EDIT_SCOPE", EDMRecipe::Error::None);
        return false;
    }
    // EDM16 selectors interpret no geometry. Keep the captured frame untouched,
    // including frozen XYZ/rotary/plane profiles, and prove stopped authority.
    if (IsEDMRecipeSelectionRequest(block))
    {
        if (IsEDMRecipeStoppedSelectionAllowedSameThread(block)) return true;
        RejectEDMRecipeSelectionSameThread(0, "FIXED_SELECTION_SCOPE");
        return false;
    }
    // EDM270_M30_BEGIN
    // A completed ordinary B2 WORK compound can end directly at literal M30.
    // Reuse its committed parent and every child receipt; the program-end gate
    // still owns the current 200-cycle settle proof and final owner handoff.
    if (block.mCount == 1 && block.mCode[0] == 30 &&
        CoordSys.GetTranslationSnapshot().workMode == 168 && m_g76Orbit->mixed)
    {
        const auto completedMixedTerminal = [&]() noexcept {
            const auto& s = *m_g76Orbit;
            const auto& r = s.receipt;
            const auto& plan = m_edm171Air->plan;
            const auto& input = plan.input;
            const auto& nominal = input.nominal;
            const auto& frozen = CoordSys.GetTranslationSnapshot();
            const int pc = GetActiveDispatchPC();
            if (s.active || !s.bound || !s.completed || s.mode != 2U ||
                !(s.sourceG == 1 || s.sourceG == 2 || s.sourceG == 3 || s.sourceG == 76) ||
                !m_g76PowerInhibited || !IsEDM171AirGrantCurrentSameThread() || m_edm94.latched ||
                m_state != NCState::RUN || IsFeedHoldActive() || Homing.IsActive() ||
                !s.run || s.run != m_pathCoreLiveBookkeeping.currentRunToken ||
                !s.cache || s.cache != GetBaseProgramCache().GetGeneration() || !s.dispatch || !s.commit ||
                s.pc < 0 || pc != s.pc + 1 || m_currentExecutingBlockDispatchId <= s.dispatch ||
                plan.status != NCG76Mixed::Status::BUILT || plan.count < 3U || plan.count > NCG76Mixed::MaximumLegs ||
                plan.count != r.count || nominal.count == 0U || nominal.count > NCG76Mixed::MaximumNominal ||
                plan.reverseCount == 0U || plan.reverseCount > NCG76Mixed::HistoryCapacity ||
                plan.count != nominal.count + 2U * plan.reverseCount || nominal.pc != s.pc || nominal.line != s.line ||
                input.scope.run != s.run || input.scope.cache != s.cache ||
                input.scope.translationGeneration != frozen.generation || !input.scope.lease.Matches(m_programMotionLease) ||
                !m_g76Modal.valid || m_g76Modal.mode != 2U || m_g76Modal.run != s.run || m_g76Modal.cache != s.cache ||
                m_g76Modal.commit != s.commit || !m_g76Modal.lease.Matches(m_programMotionLease) ||
                !r.valid || !r.commandAccepted || !r.captureBound || !r.tailCommitted ||
                r.axisMask == 0U || (r.axisMask & ~7U) != 0U || (r.validAxisMask & r.axisMask) != r.axisMask ||
                !r.tail.IsCommitted() || !r.tail.captureBound || r.tail.axisMask != r.validAxisMask ||
                !r.tail.ownerLease.Matches(r.ownerLease) || !BQFullIdentity(r.tail.identity, r.identities[r.count - 1U]) ||
                !m_programMotionLease.IsValid() || m_programMotionLease.owner != MotionOwner::AUTO ||
                !r.ownerLease.Matches(m_programMotionLease) || !m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease) ||
                !CoordSys.IsTranslationRunFrozen() || !IsG76OrbitFrameCurrentSameThread(true, true) ||
                !IsFixedTranslationTravelCurrentSameThread() || !IsPathCoreLiveNativeConfigCurrentSameThread() ||
                r.translationGeneration != frozen.generation || !SameNCTranslationSnapshot(input.translation, frozen) ||
                !m_motion.MatchesNCTranslation(frozen) ||
                m_pathFeed.pending || m_pathArc.pending || m_pathReplay.pending || m_pathHold.armed || m_pathHold.bound ||
                m_gapDryRun.active || m_gapPath.active || m_gapWindow.active ||
                m_cncFeed.selected || m_cncFeed.active || m_cncFeed.count != 0U || m_cutterLine.leadOutRequired ||
                m_motion.HasPendingSafetyOrRecoveryRequests() || !m_motion.IsGroupDone() || !m_motion.IsGroupNCDrained() ||
                m_motion.GetCommandIngressSize() != 0U || m_motion.GetCommandReplaySize() != 0U ||
                m_motion.GetMotionFeedbackOverflowCount() != 0ULL ||
                m_motion.GetMotionFeedbackProducerNoticeOverflowCount() != 0ULL ||
                m_motionFeedbackSequenceGapCount != 0ULL) return false;
            if (s.sourceG == 76 ? nominal.kind != NCG76Mixed::Kind::G76 ||
                    nominal.count != NCG76Mixed::NominalCountForOrbit(nominal.orbit) || nominal.orbit.modeP != s.program.modeP :
                nominal.count != 1U || nominal.kind != (s.sourceG == 1 ? NCG76Mixed::Kind::LINE : NCG76Mixed::Kind::ARC)) return false;
            const auto* authored = GetBaseProgramCache().TryGetLine(pc);
            NCBlock literal{};
            if (!authored || authored->parsedBlock.error != NCParseError::NONE ||
                authored->parsedBlock.duplicateAddressMask != 0U || authored->parsedBlock.dependsOnMacroState ||
                authored->parsedBlock.controlType != NCParsedControlType::NONE ||
                !NCPreparedBlockQueueShadow::TryBuildLiteralBlock(authored->parsedBlock, literal)) return false;
            const auto pureM30 = [](const NCBlock& b) noexcept {
                if (b.isEmpty || b.isBlockSkip || b.isGoto || b.gotoTarget != -1 ||
                    b.hasG || b.gCode != -1 || b.gCount != 0 || b.mCount != 1 || b.mCode[0] != 30) return false;
                for (int code : b.gCodes) if (code != 0) return false;
                for (unsigned k = 1U; k < NC_MAX_M_CODES_PER_BLOCK; ++k) if (b.mCode[k] != -1) return false;
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (b.has(word) ? (word != 'N' || !std::isfinite(b.val(word))) :
                        PathCoreReturnDoubleBits(b.val(word)) != 0ULL) return false;
                return true;
            };
            if (!pureM30(block) || !pureM30(literal)) return false;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) != literal.has(word) ||
                    PathCoreReturnDoubleBits(block.val(word)) != PathCoreReturnDoubleBits(literal.val(word))) return false;
            const auto counters = m_blockLifecycleLedger.GetCounters();
            if (counters.activeBlockOverwrite != 0ULL || counters.activeSegmentIndexOverwrite != 0ULL ||
                counters.orphanFeedback != 0ULL || counters.duplicateTerminalFeedback != 0ULL ||
                counters.terminalFeedbackConflict != 0ULL) return false;
            NCBlockLifecycleSnapshot& ledger = m_edm171Air->ledger;
            if (!m_blockLifecycleLedger.TryGetSnapshot(s.dispatch, ledger) || ledger.dispatchId != s.dispatch ||
                !ledger.programCommitted || ledger.ncDispatchFailed || ledger.motionCaptureOverflow || ledger.terminalFailure ||
                !ledger.programCommit.IsValid() || ledger.programCommit.sequence != s.commit ||
                ledger.programCommit.scope != NCProgramScope::MEMORY || ledger.programCommit.cacheGeneration != s.cache ||
                ledger.programCommit.sourcePC != s.pc || ledger.programCommit.frameId != NC_PROGRAM_FRAME_ID_INVALID ||
                ledger.sourceLineNumber != s.line || ledger.motionSegmentCount != r.count ||
                ledger.motionCompletedCount != r.count || ledger.motionTerminalCount != r.count || ledger.motionFailedCount != 0U) return false;
            const auto epoch = m_motion.GetCurrentExecutionEpoch();
            for (unsigned k = 0U; k < r.count; ++k)
            {
                const auto& id = r.identities[k];
                const auto& child = ledger.motionSegments[k];
                if (!id.IsAssigned() || id.epoch != epoch || id.source != MotionCommandSource::NC_MEMORY ||
                    id.sourceBlockId != static_cast<MotionSourceBlockId>(s.pc) ||
                    !s.accepted[k] || !s.started[k] || !s.done[k] ||
                    !BQFullIdentity(child.identity, id) || !child.completed || !child.terminal) return false;
            }
            NCBlockMotionBoundarySnapshot boundary{};
            if (!m_blockLifecycleLedger.GetMotionBoundarySnapshot(s.dispatch, boundary) ||
                boundary.dispatchId != s.dispatch || boundary.state != NCBlockMotionBoundaryState::SUCCEEDED ||
                boundary.motionSegmentCount != r.count || boundary.motionCompletedCount != r.count ||
                boundary.motionTerminalCount != r.count || boundary.motionFailedCount != 0U) return false;
            const auto& tail = plan.legs[plan.count - 1U];
            for (unsigned axis = 0U; axis < 8U; ++axis)
            {
                double end = 0.0;
                if (!EvaluateNCPathCoreRetainedAxisCanonical(tail.geometry, axis, tail.endU, end) ||
                    PathCoreReturnDoubleBits(end) != PathCoreReturnDoubleBits(r.endMCS[axis]) ||
                    PathCoreReturnDoubleBits(CoordSys.commandedMCS[axis]) != PathCoreReturnDoubleBits(r.endMCS[axis]) ||
                    PathCoreReturnDoubleBits(r.endMCS[axis]) != PathCoreReturnDoubleBits(nominal.geometry[nominal.count - 1U].endMCS[axis])) return false;
            }
            return true;
        };
        if (!completedMixedTerminal())
        {
            RejectG76OrbitSameThread("EDM270_WORK_B2_TERMINAL_SCOPE", AlarmManager::PATH_EXECUTION_NOT_READY);
            return false;
        }
        RtPrintf("[EDM270] event=WORK_B2_AIR_M30_ACCEPTED dispatch=%llu parentDispatch=%llu g=%d P=%u B=2 children=%u evidence=COMPLETED_PARENT_CURRENT_FRAME_AND_DRAIN power=INHIBITED discharge=0\n",
            static_cast<unsigned long long>(m_currentExecutingBlockDispatchId),
            static_cast<unsigned long long>(m_g76Orbit->dispatch), m_g76Orbit->sourceG,
            m_g76Orbit->sourceG == 76 ? m_g76Orbit->program.modeP : 0U, m_g76Orbit->receipt.count);
        return true;
    }
    // EDM270_M30_END
    // EDM264_FIX3_M30_BEGIN
    // P0/P2 B0 may retain a fixed WORK yaw after its last child. A literal M30
    // has no feed geometry; prove that exact completed parent here without
    // widening the neutral XYZ feed policy or the ordinary program-end gate.
    if (block.mCount == 1 && block.mCode[0] == 30 &&
        CoordSys.GetTranslationSnapshot().workMode == 168 &&
        (NCG76::UsesExpansionAirWorkFrame264(m_g76Orbit->program) ||
         NCG76::UsesFixedRadiusAirWorkFrame265(m_g76Orbit->program)))
    {
        const auto completedExpansionTerminal = [&]() noexcept {
            const auto& s = *m_g76Orbit;
            const auto& r = s.receipt;
            const auto& frozen = CoordSys.GetTranslationSnapshot();
            const int pc = GetActiveDispatchPC();
            if (s.active || !s.bound || !s.completed || s.mixed || s.mode != 0U || s.sourceG != 76 ||
                !m_g76PowerInhibited || !IsEDM171AirGrantCurrentSameThread() || m_edm94.latched ||
                m_state != NCState::RUN || IsFeedHoldActive() || Homing.IsActive() ||
                !s.run || s.run != m_pathCoreLiveBookkeeping.currentRunToken ||
                !s.cache || s.cache != GetBaseProgramCache().GetGeneration() || !s.dispatch || !s.commit ||
                s.pc < 0 || pc <= s.pc || m_currentExecutingBlockDispatchId <= s.dispatch ||
                s.program.count != 26U || s.native.count != 26U || r.count != 26U ||
                !r.valid || !r.commandAccepted || !r.captureBound || !r.tailCommitted || r.axisMask != 7U ||
                !r.tail.IsCommitted() || !r.tail.captureBound || !r.tail.ownerLease.Matches(r.ownerLease) ||
                !BQFullIdentity(r.tail.identity, r.identities[25U]) ||
                !m_programMotionLease.IsValid() || m_programMotionLease.owner != MotionOwner::AUTO ||
                !r.ownerLease.Matches(m_programMotionLease) || !m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease) ||
                !CoordSys.IsTranslationRunFrozen() || !IsG76OrbitFrameCurrentSameThread(true, true) ||
                !IsFixedTranslationTravelCurrentSameThread() || !IsPathCoreLiveNativeConfigCurrentSameThread() ||
                r.translationGeneration != frozen.generation ||
                !SameNCTranslationSnapshot(s.native.translation, frozen) || !m_motion.MatchesNCTranslation(frozen) ||
                m_pathFeed.pending || m_pathArc.pending || m_pathReplay.pending || m_pathHold.armed || m_pathHold.bound ||
                m_gapDryRun.active || m_gapPath.active || m_gapWindow.active ||
                m_cncFeed.selected || m_cncFeed.active || m_cncFeed.count != 0U || m_cutterLine.leadOutRequired ||
                m_motion.HasPendingSafetyOrRecoveryRequests() || !m_motion.IsGroupDone() || !m_motion.IsGroupNCDrained() ||
                m_motion.GetCommandIngressSize() != 0U || m_motion.GetCommandReplaySize() != 0U ||
                m_motion.GetMotionFeedbackOverflowCount() != 0ULL ||
                m_motion.GetMotionFeedbackProducerNoticeOverflowCount() != 0ULL ||
                m_motionFeedbackSequenceGapCount != 0ULL) return false;
            const auto* authored = GetBaseProgramCache().TryGetLine(pc);
            NCBlock literal{};
            if (!authored || authored->parsedBlock.error != NCParseError::NONE ||
                authored->parsedBlock.duplicateAddressMask != 0U || authored->parsedBlock.dependsOnMacroState ||
                authored->parsedBlock.controlType != NCParsedControlType::NONE ||
                !NCPreparedBlockQueueShadow::TryBuildLiteralBlock(authored->parsedBlock, literal)) return false;
            const auto pureM30 = [](const NCBlock& b) noexcept {
                if (b.isEmpty || b.isBlockSkip || b.isGoto || b.gotoTarget != -1 ||
                    b.hasG || b.gCode != -1 || b.gCount != 0 || b.mCount != 1 || b.mCode[0] != 30) return false;
                for (int code : b.gCodes) if (code != 0) return false;
                for (unsigned k = 1U; k < NC_MAX_M_CODES_PER_BLOCK; ++k) if (b.mCode[k] != -1) return false;
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (b.has(word) ? (word != 'N' || !std::isfinite(b.val(word))) :
                        PathCoreReturnDoubleBits(b.val(word)) != 0ULL) return false;
                return true;
            };
            if (!pureM30(block) || !pureM30(literal)) return false;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) != literal.has(word) ||
                    PathCoreReturnDoubleBits(block.val(word)) != PathCoreReturnDoubleBits(literal.val(word))) return false;
            const auto counters = m_blockLifecycleLedger.GetCounters();
            if (counters.activeBlockOverwrite != 0ULL || counters.activeSegmentIndexOverwrite != 0ULL ||
                counters.orphanFeedback != 0ULL || counters.duplicateTerminalFeedback != 0ULL ||
                counters.terminalFeedbackConflict != 0ULL) return false;
            NCBlockLifecycleSnapshot& ledger = m_edm171Air->ledger;
            if (!m_blockLifecycleLedger.TryGetSnapshot(s.dispatch, ledger) || ledger.dispatchId != s.dispatch ||
                !ledger.programCommitted || ledger.ncDispatchFailed || ledger.motionCaptureOverflow || ledger.terminalFailure ||
                !ledger.programCommit.IsValid() || ledger.programCommit.sequence != s.commit ||
                ledger.programCommit.scope != NCProgramScope::MEMORY ||
                ledger.programCommit.cacheGeneration != s.cache || ledger.programCommit.sourcePC != s.pc ||
                ledger.programCommit.frameId != NC_PROGRAM_FRAME_ID_INVALID || ledger.sourceLineNumber != s.line ||
                ledger.motionSegmentCount != 26U || ledger.motionCompletedCount != 26U ||
                ledger.motionTerminalCount != 26U || ledger.motionFailedCount != 0U) return false;
            const auto epoch = m_motion.GetCurrentExecutionEpoch();
            for (unsigned k = 0U; k < 26U; ++k)
            {
                const auto& id = r.identities[k];
                const auto& child = ledger.motionSegments[k];
                if (!id.IsAssigned() || id.epoch != epoch || id.source != MotionCommandSource::NC_MEMORY ||
                    id.sourceBlockId != static_cast<MotionSourceBlockId>(s.pc) ||
                    !s.accepted[k] || !s.started[k] || !s.done[k] ||
                    !BQFullIdentity(child.identity, id) || !child.completed || !child.terminal) return false;
            }
            NCBlockMotionBoundarySnapshot boundary{};
            if (!m_blockLifecycleLedger.GetMotionBoundarySnapshot(s.dispatch, boundary) ||
                boundary.dispatchId != s.dispatch || boundary.state != NCBlockMotionBoundaryState::SUCCEEDED ||
                boundary.motionSegmentCount != 26U || boundary.motionCompletedCount != 26U ||
                boundary.motionTerminalCount != 26U || boundary.motionFailedCount != 0U) return false;
            for (unsigned axis = 0U; axis < 8U; ++axis)
                if (PathCoreReturnDoubleBits(CoordSys.commandedMCS[axis]) != PathCoreReturnDoubleBits(r.endMCS[axis]) ||
                    PathCoreReturnDoubleBits(r.endMCS[axis]) != PathCoreReturnDoubleBits(s.native.pointsMCS[25U][axis])) return false;
            return true;
        };
        if (!completedExpansionTerminal())
        {
            RejectG76OrbitSameThread(NCG76Mode::IsFixedRadius(m_g76Orbit->program.modeP) ?
                "EDM265_FIXED_RADIUS_AIR_TERMINAL_SCOPE" : "EDM264_EXPANSION_AIR_TERMINAL_SCOPE", AlarmManager::PATH_EXECUTION_NOT_READY);
            return false;
        }
        // ExecuteBlock visits this non-coordinate terminal once per dispatch.
        if (NCG76Mode::IsFixedRadius(m_g76Orbit->program.modeP))
            RtPrintf("[EDM265] event=FIXED_RADIUS_AIR_M30_ACCEPTED dispatch=%llu parentDispatch=%llu P=%u B=0 children=26 evidence=COMPLETED_PARENT_CURRENT_FRAME_AND_DRAIN power=INHIBITED discharge=0\n",
                static_cast<unsigned long long>(m_currentExecutingBlockDispatchId),
                static_cast<unsigned long long>(m_g76Orbit->dispatch), m_g76Orbit->program.modeP);
        else
            RtPrintf("[EDM264] event=EXPANSION_AIR_M30_ACCEPTED dispatch=%llu parentDispatch=%llu P=%u B=0 children=26 evidence=COMPLETED_PARENT_CURRENT_FRAME_AND_DRAIN power=INHIBITED discharge=0\n",
                static_cast<unsigned long long>(m_currentExecutingBlockDispatchId),
                static_cast<unsigned long long>(m_g76Orbit->dispatch), m_g76Orbit->program.modeP);
        return true;
    }
    // EDM264_FIX3_M30_END
    if (NCPositionHelix::IsCode(block.gCode))
        return ValidateHelixPositionRowSameThread(block, GetActiveDispatchPC(), 0);

    // BASE58-BEGIN: repeatable side-effect-free extra-axis XYZ feed policy.
    std::uint32_t xyzFeedPresentMask = 0U;
    for (int axis = 0; axis < 8; ++axis)
        if (m_motion.GetAxisContext(axis).isExist) xyzFeedPresentMask |= 1U << axis;
    const NCTranslationSnapshot xyzFeedSource = CoordSys.GetTranslationSnapshot();
    const bool xyzFeedFrozen = CoordSys.IsTranslationRunFrozen();
    const bool xyzFeedRuntimeClear = m_state == NCState::RUN &&
        !m_isG66Active && m_macroStack.empty() && !Homing.IsActive() &&
        !m_cncFeed.selected && !m_cncFeed.active && m_cncFeed.count == 0U &&
        !m_pathFeed.pending && !m_pathArc.pending && !m_pathHold.armed && !m_pathHold.bound &&
        !m_pathReplay.pending && !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active &&
        !m_cutterLine.leadOutRequired;
    const bool xyzFeedMemoryBound = m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound();
    // BASE68 is a separate degree-domain producer. Only its complete
    // neutral, explicit, single-axis shape may replace an XYZ-only rejection.
    const bool rotaryFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCRotaryFeedBlockAllowed(xyzFeedSource, block);
    // BASE70 is independently classified; it never broadens the XYZ lane.
    const bool zcFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCZCFeedBlockAllowed(xyzFeedSource, block);
    const bool xyzcFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCXYZCFeedBlockAllowed(xyzFeedSource, block);
    const bool xyzcuvFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        (IsNCXYZCUVFeedBlockAllowed(xyzFeedSource, block) || IsEDM149ZFeedBlockSameThread(block) || IsEDM150XYZFeedBlockSameThread(block) || IsEDM154SparseFeedBlockSameThread(block));
    const bool eccentricFeedAllowed = xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        IsNCEccentricCFeedBlockAllowed(xyzFeedSource, block);
    const bool eccentricSelectionRequested = xyzFeedMemoryBound &&
        (NCGCodeSemantics::Contains(block, 162) || NCGCodeSemantics::Contains(block, 163));
    const bool eccentricSelectionAllowed = eccentricSelectionRequested && xyzFeedRuntimeClear &&
        IsNCEccentricCRotationSelectionBlockAllowed(block) &&
        CoordSys.IsEccentricRotationSelectionSupported(block.gCode == 162);
    const bool activeEccentricH = xyzFeedMemoryBound && CoordSys.isCAxisOffsetRotationEnabled &&
        (CoordSys.toolLengthMode == 43 || CoordSys.toolLengthMode == 44);
    const bool edmPathXYZAllowed = IsEDMPathXYZTranslationBlockAllowedSameThread(block, xyzFeedSource, xyzFeedPresentMask);
    // EDM295: the generic frozen XYZ policy predates spindle M13/M16 and
    // accepts only M00/M30. Admit just the immutable concurrent program's
    // nonpositioning spindle/dwell/control rows, keeping the same neutral
    // frame, live configuration and runtime-clear checks below.
    const bool spindleCommand = NCSpindleSource::HasReservedM(block);
    const auto* spindleXYZSource = (spindleCommand || IsRotarySpindleXYZProgramSameThread()) ?
        GetBaseProgramCache().TryGetLine(GetActiveDispatchPC()) : nullptr;
    const auto spindleXYZKind = spindleXYZSource ?
        NCSpindleSource::ClassifyProgramRow(spindleXYZSource->parsedBlock) :
        NCSpindleSource::ProgramRowKind::Invalid;
    // A spindle M has no positional words. The first spindle may occur after
    // a completed EDM parent froze this frame. Re-read its exact source here;
    // the spindle owner separately admits the entire program, map and RPM.
    const bool literalSpindle = spindleCommand && spindleXYZSource &&
        spindleXYZKind == NCSpindleSource::ProgramRowKind::Spindle &&
        NCSpindleSource::ValidateProgramResolved(spindleXYZSource->parsedBlock,block) &&
        xyzFeedMemoryBound && xyzFeedRuntimeClear && CoordSys.IsTranslationRunCurrent() &&
        m_motion.IsMotionOwnerLeaseCurrent(m_programMotionLease) && !m_motion.HasPendingSafetyOrRecoveryRequests() &&
        (!m_rotarySpindle.active || IsRotarySpindleScopeCurrentSameThread());
    const bool firstSpindleOnCompletedEDM = literalSpindle && !m_rotarySpindle.active &&
        parent.completed && parent.endpointCommitted && parent.run==m_pathCoreLiveBookkeeping.currentRunToken &&
        parent.cache==GetBaseProgramCache().GetGeneration() && parent.owner.Matches(m_programMotionLease) &&
        IsEDM171AirGrantCurrentSameThread(true);
    const bool spindleXYZNonMotion = xyzFeedFrozen && xyzFeedMemoryBound && xyzFeedRuntimeClear &&
        xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
        (IsNCXYZFeedNeutralFrame(xyzFeedSource) ||
            ((firstSpindleOnCompletedEDM || m_rotarySpindle.concurrentEDM) &&
                CoordSys.IsTranslationRunCurrent() && IsNCTranslationSnapshotValid(xyzFeedSource))) &&
        (firstSpindleOnCompletedEDM || IsRotarySpindleScopeCurrentSameThread()) &&
        spindleXYZSource && NCSpindleSource::ValidateProgramResolved(spindleXYZSource->parsedBlock, block) &&
        (spindleXYZKind == NCSpindleSource::ProgramRowKind::Spindle ||
            spindleXYZKind == NCSpindleSource::ProgramRowKind::Dwell ||
            spindleXYZKind == NCSpindleSource::ProgramRowKind::Control);
    NCXYZFeedScopeDecision xyzFeedDecision = (spindleXYZNonMotion || edmPathXYZAllowed || eccentricFeedAllowed || rotaryFeedAllowed || zcFeedAllowed || xyzcFeedAllowed || xyzcuvFeedAllowed) ?
        NCXYZFeedScopeDecision::ALLOWED : EvaluateNCXYZFeedScope(
            xyzFeedSource, block, xyzFeedPresentMask, xyzFeedFrozen,
            xyzFeedMemoryBound, xyzFeedRuntimeClear);
    // Active eccentric H can never fall back into legacy endpoint transforms,
    // macro motion or neutral XYZ/native producers. Cancel G163 before frame
    // edits. Initial standalone distance selection is interpretation only.
    if (eccentricSelectionRequested)
        xyzFeedDecision = eccentricSelectionAllowed ?
            NCXYZFeedScopeDecision::ALLOWED : NCXYZFeedScopeDecision::REJECTED;
    else if (activeEccentricH)
        xyzFeedDecision = spindleXYZNonMotion || eccentricFeedAllowed ||
            (xyzFeedRuntimeClear && IsNCTranslationSnapshotValid(xyzFeedSource) &&
                xyzFeedPresentMask == NCXYZFeedPresentMask(xyzFeedSource.axisIdentity) &&
                (IsNCEccentricCFrozenNonMotionBlockAllowed(block) ||
                    (!xyzFeedFrozen && IsNCXYZFeedDistanceBlockAllowed(block)))) ?
            NCXYZFeedScopeDecision::ALLOWED : NCXYZFeedScopeDecision::REJECTED;
    // Preserve the existing formal mapping-integrity stop for source drift;
    // a changed live configuration must not become a syntax-only rejection.
    if (xyzFeedDecision != NCXYZFeedScopeDecision::UNCHANGED && xyzFeedMemoryBound &&
        (!IsPathCoreLiveNativeConfigCurrentSameThread() ||
            (xyzcFeedAllowed && !IsXYZCFeedProfileCurrentSameThread()) ||
            (xyzcuvFeedAllowed && !IsXYZCUVFeedProfileCurrentSameThread()) ||
            (eccentricFeedAllowed && !IsEccentricCFeedProfileCurrentSameThread()) ||
            (activeEccentricH && !IsXYZCFeedProfileCurrentSameThread())))
    {
        AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
        m_state = NCState::ALARM;
        m_motion.RequestEmergencyStopAllAxes();
        return false;
    }
    if (CoordSys.IsTranslationRunBound() && CoordSys.isCAxisOffsetRotationEnabled &&
        (block.gCode == 18 || block.gCode == 19) && IsNCXYZFeedPlaneBlockAllowed(block))
    {
        const int pc = GetActiveDispatchPC();
        const auto* program = m_macroStack.empty() ? &GetBaseProgramCache() : m_macroStack.back().program;
        const auto* row = program ? program->TryGetLine(pc) : nullptr;
        const int line = row ? row->sourceLineNumber : 0;
        RtPrintf("[PLANE][REJECT] plane=%d requested=%d reason=G162_ACTIVE action=G163 line=%d alarm=%d beforeCommit=1\n",
            CoordSys.activePlane, block.gCode, line, static_cast<int>(AlarmManager::NCP_PLANE_ECCENTRIC));
        AlarmManager::GetInstance().Trigger(AlarmManager::NCP_PLANE_ECCENTRIC, line);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (xyzFeedDecision == NCXYZFeedScopeDecision::REJECTED)
    {
        RtPrintf("[BASE58][XYZ-FEED-REJECT] run=%llu presentMask=%u auxiliaryMask=%u frozen=%u beforeCommit=1\n",
            static_cast<unsigned long long>(xyzFeedSource.runToken),
            static_cast<unsigned>(xyzFeedPresentMask), static_cast<unsigned>(xyzFeedPresentMask & ~7U),
            xyzFeedFrozen ? 1U : 0U);
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    // BASE58-END: existing source/currentness and Motion authority gates follow.
    // Validate the complete tool selection before earlier settings/T/M in this
    // same block can commit. H is a tool index only for G43/G44/G49: accepted
    // G178 gap-time H and G65/G66 macro arguments retain their own semantics.
    const int codeCount = block.gCount > 0 ? block.gCount : (block.hasG ? 1 : 0);
    if (codeCount > NC_MAX_G_CODES_PER_BLOCK)
    {
        RtPrintf("[COORD][WCS-REJECT] reason=CODE_COUNT beforeCommit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    // BASE50: reject invalid dwell duration before same-row settings/T/M effects.
    if (NCGCodeSemantics::Contains(block, 4) &&
        !GCodeHandlers::ValidateG04Block(block, this)) return false;
    // BASE41: these commands own their entire row. Check them before any
    // ExecuteBlock setting, T/M effect or HOME retention fence can commit.
    if (NCGCodeSemantics::Contains(block, 81) &&
        !GCodeHandlers::ValidateG81Block(block, this)) return false;
    for (int positioning : {7, 161})
        if (NCGCodeSemantics::Contains(block, positioning) &&
            !GCodeHandlers::ValidatePositioningBlock(block, this, positioning)) return false;
    if ((NCGCodeSemantics::Contains(block, 28) || NCGCodeSemantics::Contains(block, 30) ||
        NCGCodeSemantics::Contains(block, 32)) &&
        !GCodeHandlers::ValidateReferencePositionBlock(block, this)) return false;
    if (block.isEmpty && codeCount == 0 && block.mCount == 0 && !block.isGoto)
    {
        bool emptyWords = true;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word)) emptyWords = false;
        if (emptyWords) return true;
    }
    // BASE-PLANE-6 adds standalone H and translation-only WORK selections to
    // the scale/mirror/G68/polar stopped lane. Reject mixed selectors, unsupported transforms, macros
    // and retained/EDM controls before any setter or T/M side effect. G17 is unchanged.
    int requestedPlane = 0;
    for (int i = 0; i < codeCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        if (IsNCArcPlaneCode(code)) requestedPlane = code;
    }
    const bool basePlaneLane = CoordSys.activePlane != 17 || requestedPlane == 18 || requestedPlane == 19;
    // Validated standalone G163 cancellation does not interpolate in the selected plane.
    const bool eccentricCancel = block.gCode == 163 && eccentricSelectionAllowed;
    if (CoordSys.IsTranslationRunBound() && basePlaneLane)
    {
        bool allowed = !block.isGoto && !block.isBlockSkip &&
            !m_pathHold.armed && !m_pathHold.bound &&
            !m_pathReplay.pending && !m_gapDryRun.active && !m_gapPath.active &&
            !m_gapWindow.active && m_macroStack.empty() && !m_isG66Active;
        if (requestedPlane != 0)
        {
            allowed = allowed && codeCount == 1 && block.mCount == 0 &&
                CoordSys.IsBaseArcPlaneSelectionSupported(requestedPlane) &&
                (!(CoordSys.isG68Active || CoordSys.isPolarCoordinateActive) || requestedPlane == CoordSys.activePlane);
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) && ((word != 'N' && word != 'G') ||
                    !std::isfinite(block.val(word)))) allowed = false;
        }
        else if (literalSpindle)
        {
            // M3/M13/M16 and their reverse/stop variants do not interpolate
            // in the selected plane. Their immutable S/decode check is above.
            allowed = allowed && CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane);
        }
        else if (!eccentricCancel)
        {
            // Neutral XYZ lines/rapids, circles, dwell, unit/distance/WCS
            // selectors and M00/M30. All new-plane motion is exact-stop.
            allowed = allowed && CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane) &&
                codeCount <= 1 && block.mCount >= 0 && block.mCount <= 1;
            const int action = codeCount == 1 ? (block.gCount > 0 ? block.gCodes[0] : block.gCode) : -1;
            const bool arc = action == 2 || action == 3;
            const bool linear = action == 0 || action == 1;
            const bool dwell = action == 4;
            const bool rotation = action == 68 || action == 69;
            const bool affine = action == 50 || action == 51 || action == 150 || action == 151;
            const bool tool = action == 43 || action == 44 || action == 49;
            const bool work = action == 168 || action == 169;
            const bool cutter = action == 40 || action == 41 || action == 42;
            const bool selector = action == 15 || action == 16 || action == 20 || action == 21 || action == 90 || action == 91 ||
                IsNCWorkCoordinateCode(action);
            if (codeCount != 0 && !arc && !linear && !dwell && !selector && !rotation &&
                !affine && !tool && !work && !cutter) allowed = false;
            if (codeCount != 0 && block.mCount != 0) allowed = false;
            if (block.mCount == 1 && block.mCode[0] != 0 && block.mCode[0] != 30) allowed = false;
            if (linear)
                allowed = allowed && IsPathCoreBasePlaneLinearBlockShapeValid(block,
                    CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive, CoordSys.activePlane);
            else if (arc)
            {
                const bool polarR = IsNCPolarRadiusArcNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode,
                    CoordSys.isPolarCoordinateActive, CoordSys.toolRadiusMode);
                allowed = allowed && NCOrdinaryBlockAlarm::Arc(block, true, CoordSys.isInchMode ? 20 : 21,
                    CoordSys.isPolarCoordinateActive, CoordSys.activePlane, polarR, polarR, true) == 0;
            }
            else if (cutter)
            {
                int mode = 40, dCode = 0;
                allowed = allowed && PathCoreDecodeCutterSelection(block, CoordSys, mode, dCode);
            }
            else if (tool || work)
            {
                // One whole block owns this descriptor selection. H/W are
                // row indices, never motion axes. A bounded nonzero G168 may
                // additionally own exactly the active plane's centre pair.
                int mode = tool ? 49 : 169, row = 0;
                allowed = allowed && (tool ?
                    (TryDecodeNCToolLengthSelection(action, block.has('H'), block.val('H'), mode, row) &&
                        CoordSys.IsToolLengthSelectionSupported(mode, row)) :
                    (TryDecodeNCWorkSelection(action, block.has('W'), block.val('W'), mode, row) &&
                        CoordSys.IsWorkpieceSelectionSupported(mode, row)));
                NCArcPlaneAxes workPlane{};
                bool allowWorkCenter = false;
                if (work && action == 168 && allowed && TryGetNCArcPlaneAxes(CoordSys.activePlane, workPlane))
                {
                    const unsigned angleField = CoordSys.activePlane == 18 ?
                        CoordinateManager::WO_ANGLE_XZ_PITCH : (CoordSys.activePlane == 19 ?
                            CoordinateManager::WO_ANGLE_YZ_ROLL : CoordinateManager::WO_ANGLE_XY_YAW);
                    const bool rotatedWork = CoordSys.m_WorkOffset[row - 1][angleField] != 0.0;
                    const bool sameWork = CoordSys.isWorkpieceRotationActive && CoordSys.currentWCode == row;
                    const bool hasU = block.has(workPlane.uAddress);
                    const bool hasV = block.has(workPlane.vAddress);
                    allowWorkCenter = hasU && hasV;
                    if (rotatedWork)
                        allowed = allowed && ((allowWorkCenter && CoordSys.isAbsoluteMode) ||
                            (!hasU && !hasV && sameWork));
                    else
                        allowed = allowed && !hasU && !hasV;
                }
                for (char word = 'A'; word <= 'Z'; ++word)
                {
                    if (!block.has(word)) continue;
                    const bool permitted = word == 'N' || word == 'G' || word == (tool ? 'H' : 'W') ||
                        (work && action == 168 && allowWorkCenter &&
                            (word == workPlane.uAddress || word == workPlane.vAddress));
                    if (!permitted || !std::isfinite(block.val(word))) allowed = false;
                }
            }
            else if (affine)
            {
                int code = 0; double values[8] = {}; bool selected[8] = {}; double factor = 1.0;
                allowed = allowed && PathCoreDecodeScaleMirrorSelection(block,
                    CoordSys, code, values, selected, factor);
            }
            else if (rotation)
            {
                NCArcPlaneAxes axes{};
                allowed = allowed && TryGetNCArcPlaneAxes(CoordSys.activePlane, axes);
                if (action == 68)
                    allowed = allowed && CoordSys.isAbsoluteMode &&
                        block.has(axes.uAddress) && block.has(axes.vAddress) && block.has('R') &&
                        std::isfinite(CoordSys.ToInternalUnit(block.val(axes.uAddress), false)) &&
                        std::isfinite(CoordSys.ToInternalUnit(block.val(axes.vAddress), false)) &&
                        std::isfinite(block.val('R')) && std::fabs(block.val('R')) <= 360.0;
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (block.has(word) && ((word != 'N' && word != 'G' &&
                        !(action == 68 && (word == axes.uAddress || word == axes.vAddress || word == 'R'))) ||
                        !std::isfinite(block.val(word)))) allowed = false;
            }
            else
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (block.has(word) && ((word != 'N' && word != 'G' &&
                        !(dwell && (word == 'P' || word == 'X'))) ||
                        !std::isfinite(block.val(word)))) allowed = false;
        }
        if (!allowed)
        {
            RtPrintf("[PLANE][REJECT] plane=%d requested=%d reason=BASE_SCOPE beforeCommit=1\n",
                CoordSys.activePlane, requestedPlane);
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    // This decoder owns every word of a standalone G53. Its absolute native
    // axis words bypass polar/scale/rotation interpretation, while immutable
    // source, cutter, travel and retained-excursion gates remain mandatory.
    if (NCGCodeSemantics::Contains(block, 53))
        return GCodeHandlers::ValidateG53Block(block, this);
    // Validate the entire G92 request against the prior native frame before
    // ExecuteBlock can commit any same-row T, WCS, unit or M side effect.
    if (NCGCodeSemantics::Contains(block, 92))
    {
        bool fields[8] = {};
        double targets[8] = {};
        int alarm=AlarmManager::NONE;
        if (!CoordSys.TryDecodeG92Origin(block, this, fields, targets,&alarm))
        {
            RtPrintf("[ORIGIN][REJECT] g=92 reason=INPUT_OR_FRAME beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(alarm);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    // Ordinary G10 owns one complete table-write block. Validate before any
    // WCS/unit/tool setting or M side effect can run from the same source line.
    // G10 L12 keeps its existing scalar-radius decoder below.
    if (NCGCodeSemantics::Contains(block, 10) && !block.has('L'))
    {
        int row = -1;
        bool fields[8] = {};
        double values[8] = {};
        if (!CoordSys.TryDecodeToolTableWrite(block, this, row, fields, values))
        {
            RtPrintf("[TOOL][REJECT] g=10 reason=TABLE_INPUT beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::ToolTable(block,CoordSys));
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    bool extendedWCSSelection = false;
    for (int i = 0; i < codeCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        extendedWCSSelection = extendedWCSSelection || (code > 59 && IsNCWorkCoordinateCode(code));
    }
    if (CoordSys.IsTranslationRunBound() && extendedWCSSelection)
    {
        // New banks use one standalone selector even before first motion.
        // Preserve legacy G54..G59 pre-freeze setup compatibility.
        bool shapeValid = codeCount == 1 && block.mCount == 0 && !block.isGoto && !block.isBlockSkip;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word) && ((word != 'N' && word != 'G') ||
                !std::isfinite(block.val(word)))) shapeValid = false;
        const bool scopeValid = m_mode == NCOperationMode::MEMORY &&
            CoordSys.toolRadiusMode == 40 && !m_cutterLine.leadOutRequired &&
            !m_pathHold.armed && !m_pathHold.bound && !m_pathReplay.pending &&
            !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active &&
            m_macroStack.empty() && !m_isG66Active;
        if (!shapeValid || !scopeValid)
        {
            RtPrintf("[COORD][WCS-REJECT] reason=%s beforeCommit=1\n",
                shapeValid ? "ACTION_SCOPE" : "BLOCK_SHAPE");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
        if (!CoordSys.IsTranslationAxisIdentityCurrent() || !IsPathCoreLiveNativeConfigCurrentSameThread() ||
            (CoordSys.IsTranslationRunFrozen() &&
                (!CoordSys.IsTranslationRunCurrent() || !IsFixedTranslationTravelCurrentSameThread() ||
                    !m_motion.MatchesNCTranslation(CoordSys.GetTranslationSnapshot()))))
        {
            RtPrintf("[COORD][WCS-REJECT] reason=SOURCE_CHANGED beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
            m_state = NCState::ALARM;
            return false;
        }
    }
    const bool strokeSelection = NCGCodeSemantics::Contains(block, 22) ||
        NCGCodeSemantics::Contains(block, 23);
    if (strokeSelection)
    {
        bool valid = codeCount == 1 && block.mCount == 0 && !block.isGoto && !block.isBlockSkip &&
            CoordSys.toolRadiusMode == 40 && !m_cutterLine.leadOutRequired;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (block.has(word) && ((word != 'N' && word != 'G') ||
                !std::isfinite(block.val(word)))) valid = false;
        if (!valid)
        {
            RtPrintf("[COORD][STROKE-REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
        const int requestedStrokeMode = NCGCodeSemantics::Contains(block, 22) ? 22 : 23;
        for (int axisIndex = 0; axisIndex < 8; ++axisIndex)
        {
            const unsigned invalidMask = CoordSys.GetInvalidSoftwareTravelLimitMask(
                m_motion.GetAxisContext(axisIndex), requestedStrokeMode);
            if (invalidMask != 0U)
            {
                RtPrintf("[TRAVEL-CONFIG][REJECT] unit=STROKE axis=%d invalidMask=%u mode=%d beforeCommit=1\n", axisIndex, invalidMask, requestedStrokeMode);
                AlarmManager::GetInstance().Trigger(AlarmManager::SOFTWARE_TRAVEL_LIMIT_INVALID_CONFIG, 0, axisIndex);
                m_state = NCState::ALARM;
                return false;
            }
        }
        if (CoordSys.IsTranslationRunFrozen() &&
            (!CoordSys.IsTranslationRunCurrent() || !IsPathCoreLiveNativeConfigCurrentSameThread() ||
                !IsFixedTranslationTravelCurrentSameThread() ||
                !m_motion.MatchesNCTranslation(CoordSys.GetTranslationSnapshot())))
        {
            RtPrintf("[COORD][STROKE-REJECT] reason=SOURCE_CHANGED beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY);
            m_state = NCState::ALARM;
            return false;
        }
    }
    const bool cutterSelection = NCGCodeSemantics::Contains(block, 40) ||
        NCGCodeSemantics::Contains(block, 41) || NCGCodeSemantics::Contains(block, 42);
    if (NCGCodeSemantics::Contains(block, 10) && block.has('L'))
    {
        int dCode = 0;
        double radiusMM = 0.0;
        if (!PathCoreDecodeCutterTableWrite(block, CoordSys, dCode, radiusMM))
        {
            RtPrintf("[CUTTER][REJECT] reason=TABLE_SYNTAX beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::RadiusTable(block,CoordSys));
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    if (cutterSelection)
    {
        int mode = 40, dCode = 0;
        bool valid = PathCoreDecodeCutterSelection(block, CoordSys, mode, dCode);
        if (mode == 40 && CoordSys.toolRadiusMode != 40 && m_cutterLine.valid && !m_cutterLine.terminal)
            valid = false;
        if (mode != 40)
            valid = valid && m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound() &&
                IsNCTranslationCutterNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode ? 90 : 91,
                    CoordSys.isPolarCoordinateActive ? 16 : 15) && IsNCArcPlaneCode(CoordSys.activePlane) &&
                !CoordSys.isCAxisOffsetRotationEnabled && !m_pathHold.armed && !m_pathHold.bound &&
                !m_pathReplay.pending && !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active &&
                m_macroStack.empty() && !m_isG66Active;
        if (!valid)
        {
            RtPrintf("[CUTTER][REJECT] reason=SELECTION_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::Cutter(NCGCodeSemantics::Contains(block,40)?40:NCGCodeSemantics::Contains(block,41)?41:42,block));
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    // The already committed standalone G40 is revalidated during ExecuteBlock
    // after capture marks lead-out pending. It has no geometric side effect.
    const bool committedCutterCancel = cutterSelection && codeCount == 1 &&
        NCGCodeSemantics::Contains(block, 40) && CoordSys.toolRadiusMode == 40;
    if (m_cutterLine.leadOutRequired && !committedCutterCancel &&
        (block.gCode != 1 || !IsCutterContourBlockShapeValid(block, CoordSys.isInchMode ? 20 : 21, CoordSys.activePlane, CoordSys.isPolarCoordinateActive, CoordSys.isAbsoluteMode ? 90 : 91) ||
            (CoordSys.activePlane != 17 && m_cutterLine.plane != CoordSys.activePlane)))
    {
        RtPrintf("[CUTTER][REJECT] reason=LEAD_OUT_REQUIRED beforeCommit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (CoordSys.toolRadiusMode != 40)
    {
        const bool valid = m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound() &&
            IsNCTranslationCutterNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode ? 90 : 91,
                    CoordSys.isPolarCoordinateActive ? 16 : 15) && IsNCArcPlaneCode(CoordSys.activePlane) &&
            !CoordSys.isCAxisOffsetRotationEnabled && !m_pathHold.armed && !m_pathHold.bound &&
            !m_pathReplay.pending && !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active &&
            m_macroStack.empty() && !m_isG66Active && !block.isBlockSkip &&
            (cutterSelection || IsCutterContourBlockShapeValid(block, CoordSys.isInchMode ? 20 : 21, CoordSys.activePlane, CoordSys.isPolarCoordinateActive, CoordSys.isAbsoluteMode ? 90 : 91));
        if (!valid)
        {
            RtPrintf("[CUTTER][REJECT] reason=ACTION_SCOPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    const bool polarSelection = NCGCodeSemantics::Contains(block, 15) || NCGCodeSemantics::Contains(block, 16);
    if (polarSelection)
    {
        int mode = 15;
        const bool selectionValid=PathCoreDecodePolarSelection(block,CoordSys,mode);
        bool valid=selectionValid;
        if (mode == 16)
            valid = valid && m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound() &&
                !m_pathHold.armed && !m_pathHold.bound && !m_pathReplay.pending && !m_gapDryRun.active &&
                !m_gapPath.active && !m_gapWindow.active;
        if (!valid)
        {
            RtPrintf("[POLAR][REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(selectionValid?AlarmManager::NCP_POLAR_BUSY:
                NCGCodeSemantics::Contains(block,16)?AlarmManager::NCP_POLAR_ENABLE:AlarmManager::NCP_POLAR_CANCEL);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    if (CoordSys.isPolarCoordinateActive)
    {
        bool valid = m_mode == NCOperationMode::MEMORY && CoordSys.IsTranslationRunBound() &&
            CoordSys.isAbsoluteMode && CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane) &&
            !CoordSys.isCAxisOffsetRotationEnabled &&
            (CoordSys.toolRadiusMode == 40 || IsNCTranslationCutterNotationAllowed(CoordSys.activePlane,
                CoordSys.isAbsoluteMode ? 90 : 91, 16)) && !m_pathHold.armed && !m_pathHold.bound && !m_pathReplay.pending &&
            !m_gapDryRun.active && !m_gapPath.active && !m_gapWindow.active;
        for (int i = 0; i < codeCount; ++i)
        {
            const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
            if ((NCGCodeSemantics::IsMotionAction(code) && !(code >= 0 && code <= 3)) ||
                (code >= 171 && code <= 180) ||
                (IsNCArcPlaneCode(code) && code != CoordSys.activePlane) || code == 91 ||
                ((code == 41 || code == 42) && !IsNCTranslationCutterNotationAllowed(CoordSys.activePlane,
                    CoordSys.isAbsoluteMode ? 90 : 91, 16)) || code == 162 || code == 92) valid = false;
        }
        // A setting-only row cannot silently discard polar endpoint words.
        // Coordinate centres retain their existing Cartesian parameter owners.
        const bool coordinateParameterOwner = NCGCodeSemantics::Contains(block, 10) ||
            NCGCodeSemantics::Contains(block, 51) || NCGCodeSemantics::Contains(block, 68) ||
            NCGCodeSemantics::Contains(block, 150) || NCGCodeSemantics::Contains(block, 151) ||
            NCGCodeSemantics::Contains(block, 160) || NCGCodeSemantics::Contains(block, 168);
        if (NCGCodeSemantics::GetPrimaryActionCode(block) < 0 && !coordinateParameterOwner &&
            (block.has('X') || block.has('Y') || block.has('Z') || block.has('I') || block.has('J') ||
                block.has('K') || block.has('R') || block.has('F') || block.has('Q') || block.has('P'))) valid = false;
        if (NCGCodeSemantics::Contains(block, 1) &&
            !IsPathCoreFeedBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, true, CoordSys.activePlane)) valid = false;
        if ((NCGCodeSemantics::Contains(block, 2) || NCGCodeSemantics::Contains(block, 3)) &&
            !IsPathCoreArcBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, true,
                CoordSys.activePlane, IsNCPolarRadiusArcNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode,
                CoordSys.isPolarCoordinateActive, CoordSys.toolRadiusMode),
            IsNCPolarRadiusArcNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode,
                CoordSys.isPolarCoordinateActive, CoordSys.toolRadiusMode))) valid = false;
        if (NCGCodeSemantics::Contains(block, 0))
        {
            if (codeCount != 1 || block.mCount != 0) valid = false;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) && ((word != 'N' && word != 'G' && word != 'X' &&
                    word != 'Y' && word != 'Z' && word != 'F') || !std::isfinite(block.val(word)))) valid = false;
            NCArcPlaneAxes basis{};
            if (!TryGetNCArcPlaneAxes(CoordSys.activePlane, basis)) valid = false;
            else
            {
                if (block.has(basis.uAddress) && block.val(basis.uAddress) < 0.0) valid = false;
                for (char word : {'X', 'Y', 'Z'})
                    if (block.has(word) && word != basis.vAddress &&
                        !std::isfinite(CoordSys.ToInternalUnit(block.val(word), false))) valid = false;
            }
        }
        if (!valid)
        {
            RtPrintf("[POLAR][REJECT] reason=ACTION_SCOPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    const bool affineSelection = NCGCodeSemantics::Contains(block, 50) ||
        NCGCodeSemantics::Contains(block, 51) || NCGCodeSemantics::Contains(block, 150) ||
        NCGCodeSemantics::Contains(block, 151);
    if (CoordSys.IsTranslationRunBound() && affineSelection)
    {
        int code = 0; double values[8] = {}; bool axes[8] = {}; double factor = 1.0;
        const bool selectionValid=PathCoreDecodeScaleMirrorSelection(block,CoordSys,code,values,axes,factor);
        if (!selectionValid ||
            ((code == 51 || code == 151) && (m_pathHold.armed || m_pathHold.bound ||
                m_pathReplay.pending || m_gapDryRun.active || m_gapPath.active || m_gapWindow.active)))
        {
            RtPrintf("[SCALE-MIRROR][REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(selectionValid?AlarmManager::NCP_AFFINE_SCOPE:
                NCProgramControlAlarm::Affine(NCGCodeSemantics::Contains(block,51)?51:NCGCodeSemantics::Contains(block,151)?151:
                    NCGCodeSemantics::Contains(block,50)?50:150,block,true));
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    if (CoordSys.IsTranslationRunBound() && CoordSys.IsScaleMirrorActive())
    {
        bool allowed = !CoordSys.isCAxisOffsetRotationEnabled;
        for (int i = 0; i < codeCount; ++i)
        {
            const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
            if ((NCGCodeSemantics::IsMotionAction(code) && !(code >= 0 && code <= 3)) ||
                (code >= 171 && code <= 180) || code == 162 || code == 92) allowed = false;
        }
        if (m_pathHold.armed || m_pathHold.bound || m_pathReplay.pending || m_gapDryRun.active ||
            m_gapPath.active || m_gapWindow.active) allowed = false;
        if (NCGCodeSemantics::Contains(block, 1) &&
            !IsPathCoreFeedBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive, CoordSys.activePlane)) allowed = false;
        if (NCGCodeSemantics::Contains(block, 2) || NCGCodeSemantics::Contains(block, 3))
        {
            const bool polarR = IsNCPolarRadiusArcNotationAllowed(CoordSys.activePlane, CoordSys.isAbsoluteMode,
                CoordSys.isPolarCoordinateActive, CoordSys.toolRadiusMode);
            if (NCOrdinaryBlockAlarm::Arc(block, true, CoordSys.isInchMode ? 20 : 21,
                CoordSys.isPolarCoordinateActive, CoordSys.activePlane, polarR, polarR, true) != 0) allowed = false;
        }
        if (NCGCodeSemantics::Contains(block, 0))
        {
            if (codeCount != 1 || block.mCount != 0) allowed = false;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (block.has(word) && word != 'N' && word != 'G' && word != 'X' &&
                    word != 'Y' && word != 'Z' && word != 'F') allowed = false;
        }
        if (!allowed)
        {
            RtPrintf("[SCALE-MIRROR][REJECT] reason=ACTION_SCOPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    // Unit-bearing motion words remain authored values until their producer.
    // A unit change is a standalone barrier; never reinterpret one block after
    // some settings/T/M words have already committed. Preserve initial G21 setup.
    if (CoordSys.IsTranslationRunBound())
    {
        const bool inchSelection = NCGCodeSemantics::Contains(block, 20);
        const bool metricSelection = NCGCodeSemantics::Contains(block, 21);
        // An arm may predate the first frozen motion. Its retained/GAP arguments
        // are native-mm-only and cannot be inherited by this unit extension.
        // Permit G21 recovery; m_pathReplay.armed is normal fresh-run capture.
        const bool unsupportedInchRetainedState = m_pathHold.armed || m_pathHold.bound ||
            m_pathReplay.pending || m_gapDryRun.active || m_gapPath.active || m_gapWindow.active;
        if ((inchSelection || (CoordSys.isInchMode && !metricSelection)) &&
            unsupportedInchRetainedState)
        {
            RtPrintf("[COORD][UNITS-REJECT] reason=RETAINED_SCOPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
        if (inchSelection || metricSelection)
        {
            bool unsupportedInchFrame = CoordSys.toolRadiusMode != 40 ||
                !CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane);
            for (unsigned axis = 3U; axis < 8U; ++axis)
                unsupportedInchFrame = unsupportedInchFrame || CoordSys.isMirrorActive[axis];
            bool shapeValid = !(inchSelection && metricSelection) &&
                !(inchSelection && unsupportedInchFrame);
            if (inchSelection || CoordSys.isInchMode || CoordSys.IsTranslationRunFrozen())
            {
                shapeValid = shapeValid && codeCount == 1 && block.mCount == 0;
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (word != 'N' && word != 'G' && block.has(word)) shapeValid = false;
            }
            if (!shapeValid)
            {
                RtPrintf("[COORD][UNITS-REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
                AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
                ChangeState(NCState::HOLD);
                return false;
            }
        }
        // This stage establishes native-unit G00/G01/G02/G03 and coordinate
        // selections. Older retained/GAP actions have independent mm-only
        // arguments and must not silently inherit inch semantics.
        if (CoordSys.isInchMode)
        {
            for (int i = 0; i < codeCount; ++i)
            {
                const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
                if ((code >= 171 && code <= 180) ||
                    // G53 passed its standalone native-unit decoder above.
                    (NCGCodeSemantics::IsMotionAction(code) && code != 53 && !(code >= 0 && code <= 3)))
                {
                    RtPrintf("[COORD][UNITS-REJECT] reason=ACTION_SCOPE beforeCommit=1\n");
                    AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
                    ChangeState(NCState::HOLD);
                    return false;
                }
            }
        }
    }
    // A changed frozen WCS is one standalone selection, including when G91 or
    // G68 is active. Reject mixed effects before creating a dispatch or setter.
    if (CoordSys.IsTranslationRunFrozen())
    {
        bool changesWCS = false;
        for (int i = 0; i < codeCount; ++i)
        {
            const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
            if (IsNCWorkCoordinateCode(code) && code != CoordSys.GetCurrentWCSGCode())
                changesWCS = true;
        }
        if (changesWCS)
        {
            bool shapeValid = codeCount == 1 && block.mCount == 0;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' && block.has(word)) shapeValid = false;
            if (!shapeValid)
            {
                RtPrintf("[COORD][WCS-REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
                AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
                ChangeState(NCState::HOLD);
                return false;
            }
        }
    }
    // G68 setup is a whole-block operation: reject ambiguous centers, modes
    // and unrelated effects before any setting, tool or M-code can commit.
    if (CoordSys.IsTranslationRunBound())
    {
        // Incremental geometry is supported only by the audited fixed XYZ
        // exact-stop producers. Distance changes are standalone drain barriers;
        // preflight rejects mixed effects before any modal/T/M commit.
        const bool selectIncremental = NCGCodeSemantics::Contains(block, 91);
        const bool standaloneDistance = selectIncremental ||
            (NCGCodeSemantics::Contains(block, 90) &&
                (CoordSys.IsTranslationRunFrozen() || !CoordSys.isAbsoluteMode));
        const bool incrementalScope = selectIncremental ||
            (!CoordSys.isAbsoluteMode && !NCGCodeSemantics::Contains(block, 90));
        bool incrementalShapeValid = true;
        if (standaloneDistance)
        {
            incrementalShapeValid = codeCount == 1 && block.mCount == 0;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' && block.has(word)) incrementalShapeValid = false;
        }
        if (incrementalScope)
        {
            const bool explicitIncrementalMotion = NCGCodeSemantics::Contains(block, 0) ||
                NCGCodeSemantics::Contains(block, 1) || NCGCodeSemantics::Contains(block, 2) ||
                NCGCodeSemantics::Contains(block, 3);
            for (int i = 0; i < codeCount; ++i)
            {
                const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
                if ((NCGCodeSemantics::IsMotionAction(code) && !(code >= 0 && code <= 3)) ||
                    (code >= 171 && code <= 180) ||
                    ((code == 41 || code == 42) &&
                        !IsNCTranslationCutterDistanceModeAllowed(CoordSys.activePlane, 91)) ||
                    code == 16 || (code == 162 && !eccentricSelectionAllowed) || code == 92)
                    incrementalShapeValid = false;
            }
            const bool orphanGeometry = NCGCodeSemantics::GetPrimaryActionCode(block) < 0 &&
                (block.has('X') || block.has('Y') || block.has('Z') || block.has('I') ||
                    block.has('J') || block.has('K') || block.has('R') || block.has('F'));
            if ((!affineSelection && orphanGeometry) || (explicitIncrementalMotion &&
                (codeCount != 1 || block.mCount != 0 || block.has('P') || block.has('Q'))))
                incrementalShapeValid = false;
            if (NCGCodeSemantics::Contains(block, 0))
            {
                // G00 must not commit T/M or other settings before a later
                // frozen-source / axis-scope rejection in the motion handler.
                for (char word = 'A'; word <= 'Z'; ++word)
                    if (block.has(word) &&
                        (word != 'N' && word != 'G' && word != 'X' && word != 'Y' &&
                            word != 'Z' && word != 'F')) incrementalShapeValid = false;
            }
        }
        if (!incrementalShapeValid)
        {
            RtPrintf("[COORD][REJECT] reason=G91_BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::G_Code_Invalid_parameter);
            ChangeState(NCState::HOLD);
            return false;
        }
        const bool selectRotation = NCGCodeSemantics::Contains(block, 68);
        const bool cancelRotation = NCGCodeSemantics::Contains(block, 69);
        bool rotationShapeValid = true;
        if (selectRotation)
        {
            NCArcPlaneAxes axes{};
            rotationShapeValid = TryGetNCArcPlaneAxes(CoordSys.activePlane, axes) &&
                codeCount == 1 && block.mCount == 0 &&
                block.has(axes.uAddress) && block.has(axes.vAddress) && block.has('R') &&
                std::isfinite(CoordSys.ToInternalUnit(block.val(axes.uAddress), false)) &&
                std::isfinite(CoordSys.ToInternalUnit(block.val(axes.vAddress), false)) &&
                std::isfinite(block.val('R')) && std::fabs(block.val('R')) <= 360.0 &&
                CoordSys.isAbsoluteMode &&
                CoordSys.IsBaseArcPlaneSelectionSupported(CoordSys.activePlane) && !CoordSys.isCAxisOffsetRotationEnabled;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' && word != axes.uAddress && word != axes.vAddress &&
                    word != 'R' && block.has(word)) rotationShapeValid = false;
        }
        if (cancelRotation)
        {
            // Initial/idempotent grouped setup remains legal. A changed frozen
            // cancellation is one standalone drained selection, including G91.
            const bool changesRotation = CoordSys.IsTranslationRunFrozen() && CoordSys.isG68Active;
            if (selectRotation || block.mCount != 0 || (changesRotation && codeCount != 1))
                rotationShapeValid = false;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' &&
                    (changesRotation || (word != 'H' && word != 'W')) &&
                    block.has(word)) rotationShapeValid = false;
        }
        const bool explicitMotion = NCGCodeSemantics::Contains(block, 0) ||
            NCGCodeSemantics::Contains(block, 1) || NCGCodeSemantics::Contains(block, 2) ||
            NCGCodeSemantics::Contains(block, 3);
        const unsigned workAngleField = CoordSys.activePlane == 18 ?
            CoordinateManager::WO_ANGLE_XZ_PITCH : (CoordSys.activePlane == 19 ?
                CoordinateManager::WO_ANGLE_YZ_ROLL : CoordinateManager::WO_ANGLE_XY_YAW);
        const bool workPlaneRotationActive = CoordSys.isWorkpieceRotationActive &&
            CoordSys.IsWorkpieceSelectionSupported(168, CoordSys.currentWCode) &&
            CoordSys.m_WorkOffset[CoordSys.currentWCode - 1][workAngleField] != 0.0;
        const bool cancelWorkRotation = NCGCodeSemantics::Contains(block, 169);
        if ((CoordSys.isG68Active && !cancelRotation) ||
            (workPlaneRotationActive && !cancelWorkRotation))
        {
            // Fixed rotation cannot enter an older machine-motion handler,
            // nor commit incompatible modal/T/M changes before motion rejects.
            for (int i = 0; i < codeCount; ++i)
            {
                const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
                const bool retainedControl = code >= 171 && code <= 179;
                if ((NCGCodeSemantics::IsMotionAction(code) &&
                        !(code >= 0 && code <= 3) && !retainedControl) ||
                    (IsNCArcPlaneCode(code) && code != CoordSys.activePlane) ||
                    code == 162 || code == 92)
                    rotationShapeValid = false;
            }
            // This controller dispatches explicit motion codes. Endpoint/feed
            // words on a setting-only row must not be silently ignored.
            const bool orphanGeometry = NCGCodeSemantics::GetPrimaryActionCode(block) < 0 &&
                (block.has('X') || block.has('Y') || block.has('Z') || block.has('I') ||
                    block.has('J') || block.has('K') || block.has('R') || block.has('F'));
            // Marked fixed-rotation motion is limited to G90 G17 P1 arcs
            // and full-XY G01 Q. Existing shape gates reject P on G01, Z,
            // extra settings and M codes before any modal commit.
            const bool rotatedQueuedArc = CoordSys.isAbsoluteMode && CoordSys.activePlane == 17 &&
                IsPathCoreArcBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive) && block.has('P') && block.val('P') == 1.0;
            const bool rotatedQueuedCorner = CoordSys.isAbsoluteMode && CoordSys.activePlane == 17 &&
                !CoordSys.isCAxisOffsetRotationEnabled &&
                IsPathCoreFeedBlockShapeValid(block, true, CoordSys.isInchMode ? 20 : 21, CoordSys.isPolarCoordinateActive, CoordSys.activePlane) && block.has('Q');
            if ((!selectRotation && !affineSelection && orphanGeometry) ||
                (explicitMotion && (block.has('P') || block.has('Q')) &&
                    !rotatedQueuedArc && !rotatedQueuedCorner))
                rotationShapeValid = false;
        }
        if (!rotationShapeValid)
        {
            RtPrintf("[ROTATION][REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::Rotation(block,NCGCodeSemantics::Contains(block,68)));
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    // Decode WORK table commands before any setting/T/M can commit. W in
    // G168/G169 is a row selector; ordinary configured W-axis words and macro
    // arguments keep their own semantics outside these explicit commands.
    bool hasWorkSelection = false;
    int selectedWorkMode = 169;
    int selectedW = 0;
    for (int i = 0; i < codeCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        if (code == 160)
        {
            int row = -1;
            bool fields[8] = {};
            double values[8] = {};
            if (!CoordSys.TryDecodeWorkTableWrite(block, row, fields, values))
            {
                RtPrintf("[WORK][REJECT] g=160 reason=TABLE_SYNTAX beforeCommit=1\n");
                AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::WorkTable(block,CoordSys));
                ChangeState(NCState::HOLD);
                return false;
            }
        }
        if (code != 168 && code != 169) continue;
        int mode = 169;
        int wCode = 0;
        bool shapeValid = true;
        if (CoordSys.IsTranslationRunBound() && code == 168)
        {
            NCArcPlaneAxes plane{};
            shapeValid = TryGetNCArcPlaneAxes(CoordSys.activePlane, plane);
            shapeValid = codeCount == 1 && block.mCount == 0 &&
                !CoordSys.isCAxisOffsetRotationEnabled && shapeValid;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' && word != 'W' &&
                    word != plane.uAddress && word != plane.vAddress && block.has(word)) shapeValid = false;
            shapeValid = shapeValid && block.has(plane.uAddress) == block.has(plane.vAddress) &&
                (!block.has(plane.uAddress) ||
                    (std::isfinite(CoordSys.ToInternalUnit(block.val(plane.uAddress), false)) &&
                     std::isfinite(CoordSys.ToInternalUnit(block.val(plane.vAddress), false))));
        }
        if (CoordSys.IsTranslationRunFrozen() && code == 169 &&
            (CoordSys.isWorkpieceRotationActive || CoordSys.currentWCode != 0))
        {
            shapeValid = codeCount == 1 && block.mCount == 0;
            for (char word = 'A'; word <= 'Z'; ++word)
                if (word != 'N' && word != 'G' && word != 'W' && block.has(word)) shapeValid = false;
        }
        const bool selectionValid =
            TryDecodeNCWorkSelection(code, block.has('W'), block.val('W'), mode, wCode) &&
            (!CoordSys.IsTranslationRunBound() || CoordSys.IsWorkpieceSelectionSupported(mode, wCode));
        if (shapeValid && selectionValid && CoordSys.IsTranslationRunBound() && code == 168)
        {
            NCArcPlaneAxes plane{};
            shapeValid = TryGetNCArcPlaneAxes(CoordSys.activePlane, plane);
            const unsigned angleField = CoordSys.activePlane == 18 ?
                CoordinateManager::WO_ANGLE_XZ_PITCH : (CoordSys.activePlane == 19 ?
                    CoordinateManager::WO_ANGLE_YZ_ROLL : CoordinateManager::WO_ANGLE_XY_YAW);
            const bool hasPlaneRotation =
                CoordSys.m_WorkOffset[wCode - 1][angleField] != 0.0;
            const bool sameWork = CoordSys.isWorkpieceRotationActive && CoordSys.currentWCode == wCode;
            // Validate the complete prior source before resolving an explicit
            // centre; centre-free selection is only idempotent for a proven W.
            shapeValid = shapeValid && (hasPlaneRotation ? (CoordSys.IsTranslationRunCurrent() &&
                (block.has(plane.uAddress) ? CoordSys.isAbsoluteMode : sameWork)) :
                !block.has(plane.uAddress));
        }
        if (!shapeValid || !selectionValid ||
            (hasWorkSelection && (selectedWorkMode != mode || selectedW != wCode)))
        {
            RtPrintf("[WORK][REJECT] g=%d reason=W_SELECTION beforeCommit=1\n", code);
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::Work(code,block,!selectionValid?AlarmManager::NCP_W_TABLE:!shapeValid?AlarmManager::NCP_W_SHAPE:AlarmManager::NCP_W_CONFLICT));
            ChangeState(NCState::HOLD);
            return false;
        }
        hasWorkSelection = true;
        selectedWorkMode = mode;
        selectedW = wCode;
    }
    bool wHasAxisOwner = false;
    for (unsigned axis = 0U; axis < 8U; ++axis)
        if (m_axisNames[axis] == 'W') wHasAxisOwner = true;
    const bool wHasMacroOwner = NCGCodeSemantics::Contains(block, 65) ||
        NCGCodeSemantics::Contains(block, 66);
    if (CoordSys.IsTranslationRunBound() && block.has('W') &&
        !hasWorkSelection && !wHasAxisOwner && !wHasMacroOwner)
    {
        RtPrintf("[WORK][REJECT] reason=W_REQUIRES_OWNER beforeCommit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::NCP_W_OWNER);
        ChangeState(NCState::HOLD);
        return false;
    }
    bool hasToolSelection = false;
    int selectedToolMode = 49;
    int selectedH = 0;
    for (int i = 0; i < codeCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        if (code != 43 && code != 44 && code != 49) continue;
        int mode = 49;
        int hCode = 0;
        const bool selectionValid=TryDecodeNCToolLengthSelection(code,block.has('H'),block.val('H'),mode,hCode)&&
            CoordSys.IsToolLengthSelectionSupported(mode,hCode);
        if (!selectionValid ||
            (hasToolSelection && (selectedToolMode != mode || selectedH != hCode)))
        {
            RtPrintf("[TOOL][REJECT] g=%d reason=H_SELECTION beforeCommit=1\n", code);
            AlarmManager::GetInstance().Trigger(NCProgramControlAlarm::ToolLength(code,block,selectionValid?AlarmManager::NCP_H_CONFLICT:AlarmManager::NCP_H_TABLE));
            ChangeState(NCState::HOLD);
            return false;
        }
        hasToolSelection = true;
        selectedToolMode = mode;
        selectedH = hCode;
    }
    const bool hHasOtherOwner = NCGCodeSemantics::Contains(block, 178) ||
        NCGCodeSemantics::Contains(block, 65) || NCGCodeSemantics::Contains(block, 66);
    if (block.has('H') && !hasToolSelection && !hHasOtherOwner)
    {
        RtPrintf("[TOOL][REJECT] reason=H_REQUIRES_TOOL_SELECTION beforeCommit=1\n");
        AlarmManager::GetInstance().Trigger(AlarmManager::NCP_H_OWNER);
        ChangeState(NCState::HOLD);
        return false;
    }
    if (!CoordSys.IsTranslationRunFrozen()) return true;
    if (hasToolSelection &&
        (selectedToolMode != CoordSys.toolLengthMode || selectedH != CoordSys.currentHCode))
    {
        bool shapeValid = codeCount == 1 && block.mCount == 0;
        for (char word = 'A'; word <= 'Z'; ++word)
            if (word != 'N' && word != 'G' && word != 'H' && block.has(word)) shapeValid = false;
        if (!shapeValid)
        {
            RtPrintf("[COORD][TOOL-REJECT] reason=BLOCK_SHAPE beforeCommit=1\n");
            AlarmManager::GetInstance().Trigger(AlarmManager::NCP_H_SHAPE);
            ChangeState(NCState::HOLD);
            return false;
        }
    }
    for (int i = 0; i < codeCount; ++i)
    {
        const int code = block.gCount > 0 ? block.gCodes[i] : block.gCode;
        // Standalone units/distance/WCS/H/G68/WORK changes use the drained handoff.
        // Other idempotent setup cannot change the frozen descriptor.
        if (code == 90 || code == 91 ||
            code == 20 || code == 21 ||
            ((code == 22 || code == 23) && strokeSelection) ||
            IsNCArcPlaneCode(code) ||
            IsNCWorkCoordinateCode(code) ||
            ((code == 43 || code == 44 || code == 49) && hasToolSelection) ||
            ((code == 40 || code == 41 || code == 42) && cutterSelection) ||
            code == 69 || code == 68 ||
            ((code == 168 || code == 169) && hasWorkSelection) ||
            ((code == 50 || code == 51 || code == 150 || code == 151) && affineSelection) ||
            ((code == 15 || code == 16) && polarSelection) ||
            ((code == 162 || code == 163) && eccentricSelectionAllowed)) continue;
        const bool workCoordinate = IsNCWorkCoordinateCode(code);
        const bool mutation = workCoordinate || code == 10 || code == 92 || code == 160 ||
            code == 20 || code == 21 || code == 17 || code == 18 || code == 19 ||
            code == 22 || code == 23 || code == 90 || code == 91 ||
            code == 40 || code == 41 || code == 42 || code == 43 || code == 44 || code == 49 ||
            code == 50 || code == 51 || code == 68 || code == 69 || code == 150 || code == 151 ||
            code == 162 || code == 163 || code == 168 || code == 169 || code == 15 || code == 16;
        if (mutation)
        {
            (void)CoordSys.GuardCoordinateMutation("NC_BLOCK", this, true);
            return false;
        }
    }
    return true;
}
