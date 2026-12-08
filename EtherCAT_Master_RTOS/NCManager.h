#pragma once
#include "NC_Types.h"
#include "NCExecutionRecordBook.h"
#include "NCHoldPolicy.h"
#include "NCOrbitCompletionBinding.h"
#include "NCG76DHBatchDiagnostic.h" // NC-only retained D/H terminal observations.
#include "NCAuxiliaryHandshake.h"
#include "RotarySpindleConfig.h"
#include "NCSpindleDispatch.h"
#include "RotarySpindleTelemetry.h"
#include "NCG80Block.h"
#include "G80GrooveOptions.h"
#include "G80Cycle.h"
#include "G80Coordinates.h"
#include "EDM127ModalB.h"
#include "EDM140LocalAssignment.h"
#include "EDM141MotionWords.h"
#include "EDM179G76Coordinates.h" // NC-only frozen G90 coordinate expressions.
#include "EDM146BoundaryObservation.h"
#include "EDMPLCOutputState.h"
#include "EDM130WorkTimeBinding.h"
#include "EDM157GapPause.h"
#include "EDM169ManualVoltage.h" // Scoped operator voltage intent only; existing CNC Motion owns axes.
#include "EDMGapSignal.h"
#include "EDMGapInput.h"
#include "EDMPhysicalRecipeCapture.h" // EDM67: no-axis frozen physical recipe receipt.
#include "EDMPhysicalServoRTSession.h" // EDM69: session-owned physical RT calculation, no axis output.
#include "EDMPhysicalRecipeWindow.h" // EDM68: continuous physical source/calculation receipt.
#include "EDMGapPhysicalSource.h" // EDM63: owner-thread physical PDO shadow; no Motion authority.
#include "EDMProcessProfile.h"
#include "EDMProcessTuningContract.h" // EDM20 owner-thread shadow calculations only.
class EtherCatMaster;
namespace NCSpindleSource { struct Words; }
namespace NCHoldTelemetry { struct Image; }
namespace NCMachiningTelemetry { struct Image; }
struct NCMacroAssignmentCommit;
#include "EDMProcessSimulationTest.h" // EDM01: no physical output or motion.
#include "EDMFeedRetreatSimulationTest.h" // EDM02: simulated consumer only.
#include "EDMGapAcquisitionSimulationTest.h" // EDM14: synthetic ADC shadow only.
#include "EDMVoltageSimulationTest.h" // EDM15: parameterized synthetic voltage.
#include "EDMFlushRecipeBinding.h" // EDM58: owner-thread effective condition snapshot for physical SIM flush.
#include "EDMGapServoRecipeBinding.h" // EDM59: immutable E8/E9 and installed P/N curve for explicit SIM fixture.
#include "EDMPhysicalRecipeSequencePlan.h" // EDM79: NC-only pinned Q2 recipe expectations.
#include "EDMMultiAxisSimulation.h" // EDM81: detached six-axis simulation, no Motion/PDO output.
#include "EDMCNCRetainedRTSession.h" // EDM83: explicit private RT calculator; no axis/PDO output.
#include "EDMCoordinatedRTFixture.h" // EDM84 FIX1: persistent NC fixture workspace; no axis/PDO output.
#include "EDMNCAuthoredPath.h" // EDM85: immutable NC geometry data after the execution M30.
#include "EDMToolHeadProfile.h" // EDM87: one boot-installed value catalog; no physical output.
#include "EDMCNCRetainedSimulation.h" // EDM82: detached retained CNC geometry, no Motion/PDO output.
#include "EDMRecipeControl.h" // EDM17: exact-generation owner-thread recipe edits.
#include "EDMRecipeSimulationTest.h" // EDM16: immutable catalog / shadow recipe selection.
#include "EDMShortFlushSimulationTest.h" // EDM22: isolated synthetic short/flush executor.
#include "EDMAutomaticFlushSimulationTest.h" // EDM23: isolated automatic cycle fixtures.
#include "EDMLiveAutomaticFlush.h" // EDM24: actual COND/GAP, virtual actuator only.
#include "EDMProcessCoordinatorSimulationTest.h" // EDM25: isolated feed/short/flush arbitration.
#include "EDMGapServoRTSession.h" // EDM55: SIM-only continuous RT servo; no axis/PDO output.
#include "EDMRTShadowChannel.h" // EDM48: actual RT shadow transport, no motor output.
#include "EDMExecutionCompletion.h" // EDM49: local RT physical terminal proof; no drive ACK.
#include "EDMExecutionHandoff.h" // EDM47: local shadow handoff; no RT or drive receipts.
#include "EDMProcessMotionIntent.h" // EDM46: bounded linear-axis intent; shadow only.
#include "EDMLiveProcessCoordinator.h" // EDM26: current COND/GAP into one virtual EDM action.
#include "EDMMotionReplaySimulationTest.h" // EDM27: isolated SIM intent/receipt bridge; no Motion calls.
#include "EDMZGapShortReplanFixture.h"
#include "EDMZGapFeedFixture.h"
#include "EDMZGapRapidFixture.h"
#include "EDMZGapReplanFixture.h" // EDM40: finite motion interrupted by fresh simulated GAP changes.
#include "EDMZGapCurveFixture.h" // EDM39: fixed real voltage curve for scoped finite segments.
#include "EDMZGapShortFixture.h" // EDM37: fixed SIM voltage into the real short detector.
#include "EDMZFixtureSession.h" // EDM28/29: explicit unloaded local Z finite-position diagnostics.
#include "EDMAutomaticFlushRecipe.h" // EDM23: read-only actual recipe binding.
#include "MotionCore.h"
#include "NCG76OrbitPlan.h"
#include "NCG76MixedPlan.h"
#include "EDM173G76Gap.h"
#include "EDM171G76Config.h"
#include "MotionG76OrbitReceipt.h"
#include "NCG76SphereArchitecture.h"
#include "NCG76SphereProcess.h"
#include "NCG76SphereGapBinding.h"
#include "MotionCore_G76Sphere.h"
#include "EDMSixAxisCurveFixture.h" // EDM112 NC-only curve fixture; no physical arc output.
#include "EDMSixAxisCurveRuntime.h" // EDM113 independent RT observation receipts; no arc authority.
#include "EDMSixAxisArcExecution.h"
#include "EDMSixAxisModeFlush.h"
#include "EDMSixAxisModeInterruption.h" // EDM118/119 requested B2 return/retreat HOLD evidence; no resume authority.
#include "EDMSixAxisCurveB2Excursion.h" // EDM114 actual LINEAR6/ARC2 execution proof.
#include "HomingManager.h"
#include "HmiCoordinateSetupWire.h"
#include "HmiMeasureWire.h"
#include "HmiWcsWire.h"
#include "CoordinateManager.h"
#include "MacroEngine.h"       // 必須要有
#include "MacroParser.h"       // 必須要有
#include "GCodeParser.h"       // 🌟 解決 Parser 找不到的關鍵！
#include "NCPlcDispatch.h"
#include "NCProgramCache.h"    // Stage NC-0.2C：Parsed Program Cache
#include "NCPreparedBlockQueueShadow.h" // Stage NC-0.2K.1：Prepared Queue Shadow
#include "NCPreparedHeadEquivalenceShadow.h" // Stage NC-0.2K.2：Prepared Head Exact Equivalence
#include "NCPreparedHeadCutoverGate.h" // Stage NC-0.2K.3.1：Ordinary G00 Cutover
#include "NCPreparedHeadPreResolveAdmissionShadow.h" // Stage NC-0.2K.4：Pre-Resolve Admission Shadow
#include "NCPreparedHeadResolverBypassGate.h" // Stage NC-0.2K.4.2：Ordinary G00 Controlled Resolver Bypass
#include "NCOrdinaryG00BufferedExactStopAdmissionShadow.h" // Stage NC-0.2K.5：Ordinary G00 Buffered Exact-Stop Admission Shadow
#include "NCOrdinaryG00InflightTerminalRegistryShadow.h" // Stage NC-0.2K.6.3：Bounded In-Flight Terminal Registry Shadow
#include "NCOrdinaryG00FeedHoldCohortShadow.h" // Stage NC-0.2K.7.3：Two-Entry Feed Hold / Resume Terminal Cohort Shadow
#include "NCOrdinaryG00FeedHoldCohortCutoverGate.h" // Stage NC-0.2K.7.4：Terminal Cohort Controlled Cutover
#include "NCOrdinaryG00FeedHoldCohortRearmShadow.h" // Stage NC-0.2K.7.5：Repeated Cohort Re-arm Shadow
#include "NCOrdinaryG00FeedHoldCohortRearmCutoverGate.h" // Stage NC-0.2K.7.6：Repeated Cohort Re-arm Controlled Cutover
#include "NCOrdinaryG00FeedHoldRollingRearmShadow.h" // Stage NC-0.2K.7.7：Same-Session Rolling Re-arm Continuity Shadow
#include "NCOrdinaryG00FeedHoldRollingRearmCutoverGate.h" // Stage NC-0.2K.7.8：Rolling Re-arm Continuity Controlled Cutover
#include "NCOrdinaryG00ReadAheadCutoverGate.h" // Stage NC-0.2K.7.1：Two-Entry Ordinary G00 Read-Ahead Cutover
#include "NCPlcRuntimeFeedback.h"
#include "NCBlockLifecycleLedger.h" // Stage NC-0.2D：Block / Motion Lifecycle
#include "NCBlockCompletionBoundary.h" // Stage NC-0.2F：Motion Completion Dual-Key Guard
#include "NCProgramEndBoundary.h" // Stage NC-0.2G：Program End / Cycle End Gate
#include "NCSingleBlockBoundary.h" // Stage NC-0.2I.1：Single Block Shadow Boundary
#include "NCSingleBlockHoldGate.h" // Stage NC-0.2I.4：Single Block Controlled HOLD Cutover
#include "NCFeedHoldBoundary.h" // Stage NC-0.2I.2：Feed Hold Request/Ack Shadow
#include "NCFeedHoldResumeGate.h" // Stage NC-0.2I.3：Feed Hold ACK-Gated Resume Cutover
#include "NCLifecycleInterruptionBoundary.h" // Stage NC-0.2J.1：Failure / Epoch Cancellation Shadow
#include "NCResetReleaseGate.h" // Stage NC-0.2J.3：Reset Stable-Standstill Release Gate
#include "NCAlarmEmergencyStopBoundary.h" // Stage NC-0.2J.6.1：Alarm / E-stop RT ACK Shadow
#include "NCPathCoreInputHandoffCompactShadow.h" // Stage NC-0.2L.2A：Path Core accepted-input contract
#include "NCPathCoreCommittedGeometryShadow.h" // Stage NC-0.2L.2D：committed endpoint-pair contract
#include "NCPathCoreCommittedGeometryLinkShadow.h" // Stage NC-0.2L.2E：immediate committed link relation
#include "NCPathCoreLinkedCommittedSegmentShadow.h" // Stage NC-0.2L.2F：linked committed segment geometry
#include "NCPathCoreLinkedCommittedSegmentPairShadow.h" // Stage NC-0.2L.2G：immediate linked segment-pair continuity
#include "NCPathCoreLinkedCommittedSegmentRunShadow.h" // Stage NC-0.2L.2H：proven linked segment run-length
#include "NCPathCoreLinkedCommittedSegmentRunBoundaryShadow.h" // Stage NC-0.2L.2I：run endpoint boundary
#include "NCPathCoreLinkedCommittedSegmentRunDisplacementShadow.h" // Stage NC-0.2L.2J：run endpoint net displacement
#include "NCPathCoreLinkedCommittedSegmentRunClosureShadow.h" // Stage NC-0.2L.2K：run endpoint closure / returned-axis relation
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionShadow.h" // Stage NC-0.2L.2L：run endpoint return transition
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow.h" // Stage NC-0.2L.2M：run endpoint return transition coverage
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow.h" // Stage NC-0.2L.2N：return coverage qualification
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow.h" // Stage NC-0.2L.2O: return coverage qualification transition
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow.h" // Stage NC-0.2L.2P: qualification transition pair relation
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow.h" // Stage NC-0.2L.2Q: qualification transition pair continuity
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow.h" // Stage NC-0.2L.2R: local continuity certificate run length
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow.h" // Stage NC-0.2L.2S: observed local continuity run boundary
#include "NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow.h" // Stage NC-0.2L.2T: boundary certificate availability transition
#include "NCPathCoreBoundaryAvailabilityTransitionPairShadow.h" // Stage NC-0.2L.2U: adjacent availability transition pair continuity
#include "NCPathCoreBoundaryAvailabilityTransitionPairRunShadow.h" // Stage NC-0.2L.2V: local availability continuity certificate count
#include "NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow.h" // Stage NC-0.2L.2W: observed local run pattern coverage
#include "NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow.h" // Stage NC-0.2L.2X: adjacent run pattern coverage change
#include "NCPathCoreRunCoverageTransitionPairShadow.h" // Stage NC-0.2L.2Y: adjacent pattern discovery transition pair
#include "NCPathCoreRunCoverageTransitionPairRunShadow.h" // Stage NC-0.2L.2Z: local consecutive discovery pair certificates
#include "NCPathCoreRunCoverageBoundaryShadow.h" // Stage NC-0.2L.2AA: observed first-Y coverage boundary
#include "NCPathCoreRunCoverageBoundaryAvailabilityShadow.h" // Stage NC-0.2L.2AB: adjacent boundary availability
#include "NCPathCoreRunCoverageBoundaryAvailabilityPairShadow.h" // Stage NC-0.2L.2AC: adjacent availability transition pair
#include "NCPathCoreRunCoverageBoundaryAvailabilityPairRunShadow.h" // Stage NC-0.2L.2AD: local consecutive availability pair certificates
#include "NCPathCoreCurrentProofScopeShadow.h" // Stage NC-0.2L.2AE: current local proof-scope coherence audit
#include "NCPathCoreProofFrontierShadow.h" // Stage NC-0.2L.2AF: coherent current proof-frontier certificate
#include "NCPathCoreFrontierTicketContract.h" // Stage NC-0.2L.2AG: contract-only newest-owner revalidation; no runtime consumer
#include "NCPathCoreFrontierReadContract.h" // Stage NC-0.2L.2AH: ticket-bound scalar value read; no runtime consumer
#include "NCPathCoreFrontierReadProbe.h" // Stage NC-0.2L.2AI: first diagnostic-only AG/AH runtime probe
#include "NCPathCoreSampleReadContract.h" // Stage NC-0.2L.2AJ: revalidated last-sample read boundary
#include "NCPathCoreReadbackCheckContract.h" // Stage NC-0.2L.2AL: exact AI/result/copy-out consistency
#include "NCPathCoreCommandedSegmentCheck.h" // NC-0.2L.2AU: current D/E/F source revalidation
#include "NCPathCoreCommandedChordEval.h" // NC-0.2L.2AW: commanded chord, not actual motion
#include "NCPathCoreCommandedChordLocate.h" // NC-0.2L.2AX: inverse single-axis chord query
#include "NCPathCoreCommandedChordSegment.h" // NC-0.2L.2AY: explicit single commanded chord value
#include "NCPathCoreLiveRetention.h" // BN: finite live commanded retention
// BP-BEGIN
#include "NCPathCoreCompletedSnapshot.h" // BP: detached completed retained set
// BQ-BEGIN
#include "NCPathCoreCommittedRun.h"
#include "MotionFeedLineReceipt.h"
#include "MotionEccentricCProducer.h"
#include <memory>
#include "NCPathCoreCutterContour.h"
#include "NCPathCoreRetainedPath.h"
#include "MotionPathCoreRetainedReceipt.h"
// BQ-END

// BP-END
#include "NCPathCoreExecutionLink.h" // BO: retained segment / Motion feedback association

#include <queue>
#include <vector>
#include <string>
#include <map>                 // Parsed Macro Cache 使用穩定節點位址
#include <stack>               // 🌟 新增：為了支援副程式返回堆疊
#include <cstdint>
#include <limits>
#include <atomic>
#include <type_traits>
class NCManager;
struct PositionAutoTuneNCState; // TUNE01: NC-only storage, defined out of line.

// 🌟 終極解法：定義一個「檢查條件」的函數指標。
// 回傳 true 代表條件滿足 (等待結束)，false 代表繼續等
using WaitConditionFunc = bool (*)(NCManager* nc);

// =============================================================================
// Stage NC-0.2H - G/M Same-Block Transaction Barrier
//
// A single NC block may contain one G action and one M action.  Their wait
// callbacks must never overwrite each other.  The transaction waits for both
// sub-actions, then applies the deferred control action (M00/M01/M98/M99/M02/
// M30) only after the existing NC-0.2F Motion Completion Guard has released the
// block.  Transaction bookkeeping is fixed-size; existing Macro file loading
// remains on the non-servo 10 ms supervisory path.
// =============================================================================
enum class NCGMBlockPostAction : std::uint8_t
{
    NONE = 0,
    PROGRAM_STOP_M00,
    OPTIONAL_STOP_M01,
    CALL_M98,
    RETURN_M99,
    PROGRAM_END_M02,
    PROGRAM_END_M30
};

enum class NCGMBlockTransactionPhase : std::uint8_t
{
    IDLE = 0,
    WAITING,
    READY_TO_FINALIZE,
    FINALIZED,
    CANCELLED,
    FAILED
};

struct NCGMBlockTransactionSnapshot
{
    std::uint64_t sequence = 0ULL;
    NCBlockDispatchId dispatchId = NC_BLOCK_DISPATCH_ID_INVALID;
    NCGMBlockTransactionPhase phase = NCGMBlockTransactionPhase::IDLE;
    NCGMBlockPostAction postAction = NCGMBlockPostAction::NONE;

    int sourcePC = -1;
    int sourceLineNumber = 0;
    int mCode = -1;
    int pValue = 0;
    int repeatCount = 1;

    bool active = false;
    bool gWaitRequired = false;
    bool gWaitComplete = true;
    bool mWaitRequired = false;
    bool mWaitComplete = true;
    bool fromMainProgram = false;
    bool postActionApplied = false;
};

struct NCGMBlockTransactionCounters
{
    std::uint64_t started = 0ULL;
    std::uint64_t gWaitComponents = 0ULL;
    std::uint64_t mWaitComponents = 0ULL;
    std::uint64_t dualComponentTransactions = 0ULL;
    std::uint64_t evaluations = 0ULL;
    std::uint64_t gWaitSamples = 0ULL;
    std::uint64_t mWaitSamples = 0ULL;
    std::uint64_t readyTransitions = 0ULL;
    std::uint64_t finalized = 0ULL;
    std::uint64_t cancelled = 0ULL;
    std::uint64_t finalizeFailed = 0ULL;
    std::uint64_t m00Stops = 0ULL;
    std::uint64_t m01Stops = 0ULL;
    std::uint64_t m98Calls = 0ULL;
    std::uint64_t m99Returns = 0ULL;
    std::uint64_t m02Ends = 0ULL;
    std::uint64_t m30Ends = 0ULL;
};

static_assert(
    std::is_trivially_copyable<NCGMBlockTransactionSnapshot>::value,
    "NCGMBlockTransactionSnapshot must remain trivially copyable.");

static_assert(
    std::is_trivially_copyable<NCGMBlockTransactionCounters>::value,
    "NCGMBlockTransactionCounters must remain trivially copyable.");

// =============================================================================
// Stage NC-0.2J.4 - Pre-dispatch Stop / Settle Barrier Shadow
//
// M00/M01/M02/M30, macro flow and other barrier blocks may wait before a
// lifecycle block or Program-End request exists.  This fixed-size observer
// makes that otherwise invisible wait explicit without changing the barrier.
// =============================================================================
enum class NCPreDispatchBarrierKind : std::uint8_t
{
    NONE = 0,
    MACRO_EOF,
    ASSIGNMENT,
    GOTO_CONTROL,
    MACRO_DEPENDENCY,
    M00,
    M01,
    M02,
    M30,
    M98,
    M99,
    G_CODE_BARRIER,
    SINGLE_BLOCK_BARRIER,
    BLOCK_BARRIER
};

struct NCPreDispatchBarrierSnapshot
{
    std::uint64_t sequence = 0ULL;
    NCPreDispatchBarrierKind kind = NCPreDispatchBarrierKind::NONE;

    int sourcePC = -1;
    int sourceLineNumber = 0;
    int mCode = -1;

    std::uint64_t waitSamples = 0ULL;
    std::uint64_t commandQueueDepth = 0ULL;

    bool active = false;
    bool commandQueuePending = false;
    bool groupStandstill = false;
};

struct NCPreDispatchBarrierCounters
{
    std::uint64_t activations = 0ULL;
    std::uint64_t evaluations = 0ULL;
    std::uint64_t waitCommandQueue = 0ULL;
    std::uint64_t waitGroupStandstill = 0ULL;
    std::uint64_t cleared = 0ULL;
};

static_assert(
    std::is_trivially_copyable<NCPreDispatchBarrierSnapshot>::value,
    "NCPreDispatchBarrierSnapshot must remain trivially copyable.");
static_assert(
    std::is_trivially_copyable<NCPreDispatchBarrierCounters>::value,
    "NCPreDispatchBarrierCounters must remain trivially copyable.");
static_assert(
    sizeof(std::atomic<NCState>) == sizeof(NCState),
    "NCState atomic must remain one machine word.");
static_assert(
    ATOMIC_INT_LOCK_FREE == 2,
    "NCState atomic requires always-lock-free int atomics.");

class NCManager {
public:
    NCManager(MotionCore& motion);
    void CloseExecutionRecordAfterCallbacksStopped() noexcept;
    // Parameters load once before cyclic workers; execution uses committed MEMORY sessions.
    void LoadRotarySpindleParametersBeforeStart(const std::string& path) noexcept;
    // NC-owner display only. axes is the just-exported native-degree debug image.
    void ExportRotarySpindleTelemetrySameThread(const SHM_AxisDebugInfo* axes,
        RotarySpindleTelemetry::Image& out) noexcept;
    bool ValidateRotarySpindleSourceSameThread(const NCBlock& block,int sourcePC,int sourceLineNumber,NCSpindleSource::Words& words) noexcept;
    bool ValidateRotarySpindleBlockSameThread(const NCBlock& block,int sourcePC,int sourceLineNumber) noexcept;
    WaitConditionFunc HandleRotarySpindleMCodeSameThread(const NCBlock& block) noexcept;
    bool ValidateRotarySpindleParsedScopeSameThread(const NCParsedBlock&,int) noexcept;
    bool IsRotarySpindleXYZProgramSameThread() const noexcept;
    bool GetEDMConcurrentSpindleMaskSameThread(unsigned& mask) const noexcept;
    bool IsRotarySpindleXYZFeedBlockSameThread(const NCBlock&) const noexcept;
    bool IsRotarySpindleXYZResumeReadySameThread() noexcept;
    bool IsRotarySpindleXYZHoldReadySameThread() const noexcept;
    bool CompleteRotarySpindleXYZResumeSameThread() noexcept;
    void CommitRotarySpindleCaptureSameThread(NCBlockDispatchId,const MotionProgramBlockCapture&,
        const NCProgramCommitSnapshot&,bool,bool,const NCBlockLifecycleSnapshot&,int,int) noexcept;
    void ServiceRotarySpindleSameThread() noexcept;
    bool TryHoldRotarySpindleSameThread() noexcept;
    bool TryResumeRotarySpindleSameThread() noexcept;
    void CancelRotarySpindleSameThread(NCSpindleDispatch::State,const char*) noexcept;
    static bool WaitForRotarySpindleCallback(NCManager*) noexcept;
    // EDM16: one boot ownership transfer, before NC/RT cyclic threads start.
    bool InstallEDMRecipeCatalogBeforeStart(std::unique_ptr<EDMRecipe::Catalog> catalog) noexcept;
    // One startup logical selection: restore the last COND, always load E1.
    // Called before cyclic threads; an alarm does not hide the loaded values.
    bool SelectEDMRecipeAtStartupBeforeStart(std::uint32_t tableId, bool recoveryDisplayOnly = false) noexcept;
    bool IsEDMRecipeSelectionPersistenceAllowedSameThread() const noexcept { return !m_recipeRecoveryDisplayOnly; }
    // Same NC owning thread only. Summary may retain logical HOLD selection;
    // bool reports usable RUN state. Field false clears caller-owned small output.
    bool ReadEDMRecipeSummarySameThread(EDMRecipe::Summary& output) noexcept;
    bool ReadEDMRecipeFieldSameThread(std::uint16_t fieldId, EDMRecipe::ParameterSnapshot& output) noexcept;
    // Owner NC thread only; no reentrancy, queued transport or shared ABI.
    // Caller-owned outputs must be disjoint from this manager and inputs.
    struct EDMRecipeEditContext
    {
        EDMRecipeControl::Key key{};
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch = MOTION_EXECUTION_EPOCH_INVALID;
        std::uint64_t run = 0ULL, cache = 0ULL, controlGeneration = 0ULL;
    };
    bool ReadEDMRecipeEditContextSameThread(std::uint16_t fieldId,
        EDMRecipeEditContext& context, EDMRecipe::ParameterSnapshot& field) noexcept;
    bool ApplyEDMRecipeEditSameThread(const EDMRecipeEditContext& context,
        const EDMRecipeControl::Request& request, EDMRecipeControl::Result& result) noexcept;
    // EDM19 owner-thread bridge. Detached optimistic context; no motion permit.
    void ReadEDMRecipeHmiContextSameThread(EDMRecipeControl::HmiContext& output) noexcept;
    bool ApplyEDMRecipeHmiCommandSameThread(const EDMRecipeControl::HmiContext& expected,
        const EDMRecipeControl::HmiCommand& command, EDMRecipeControl::HmiResult& result) noexcept;
    // Worker must validate candidate in full and retain exclusive ownership.
    // Success swaps pointers only; worker must release retired off the NC thread.
    bool ReloadValidatedEDMRecipeCatalogSameThread(const EDMRecipeControl::HmiContext& expected,
        std::unique_ptr<EDMRecipe::Catalog>& candidate, std::unique_ptr<const EDMRecipe::Catalog>& retired,
        EDMRecipeControl::HmiResult& result) noexcept;
    // EDM15 boot-only, before NC service starts; immutable one-attempt profile install.
    // No runtime reload, HMI/SHM/API access or cross-thread polling is introduced.
    // EDM18 observation only; the NC owner reads the PDO-owned atomic snapshot.
    bool InstallEDMGapInputBeforeStart(const EDMGapInput::Profile& profile, EtherCatMaster* master) noexcept;
    EDMGapInput::Snapshot ReadEDMGapInputSnapshotSameThread() noexcept;
    // EDM20: boot-only install; gains are copied from CNC parameters for data
    // resolution only. Neither this interface nor the snapshot writes Motion.
    enum class EDMProcessShadowReason : std::uint8_t
    {
        ConfigUnavailable, Closing, ClockInvalid, GapInvalid, RecoveryDisplay,
        RecipeUnavailable, MachineProfileMismatch, SemanticUnitMismatch,
        Alarm, Reset, Hold, NotReady, AwaitFreshSample, SampleIdentity,
        CurveInvalid, Ready
    };
    struct EDMProcessShadowSnapshot
    {
        bool profileReady = false, recipeReady = false, previewAvailable = false;
        std::uint32_t configRevision = 0U, machineProfileId = 0U;
        std::uint32_t tableId = 0U, activeAxisMask = 0U;
        std::uint16_t eCode = 0U;
        std::uint64_t recipeGeneration = 0ULL, observedAtMs = 0ULL, sampleSequence = 0ULL;
        EDMGap::Source source = EDMGap::Source::NONE;
        EDMProcessShadowReason reason = EDMProcessShadowReason::ConfigUnavailable;
        double voltageV = 0.0, referenceV = 0.0, overridePercent = 0.0;
        double previewSpeedMmPerMin = 0.0;
        double machiningScenarioSpeedMmPerMin = 0.0; // Hypothetical machining short policy only.
        EDMGapServo::Result curve{};
        EDMGapServo::ShortResult idleShort{}, machiningShort{};
        EDMGapServo::RetreatResult shortRetreatPreview{};
        std::array<EDM20::GainResolution, 8> dischargeGains{}, flushGains{};
        constexpr bool PhysicalMotionEnabled() const noexcept { return false; }
        constexpr bool PhysicalDischargeEnabled() const noexcept { return false; }
    };
    struct ProcessInstallFailure { int code = 0; int axis = -1; };
    bool InstallEDMProcessProfileBeforeStart(const EDM20::ProcessProfile& profile,
        const AxisContext* axes, std::size_t axisCount, ProcessInstallFailure* failure = nullptr) noexcept;
    // Copy of the last owner-thread observation, not a cross-thread SDK or
    // current motion authorization. Caller owns output; no mutable reference.
    void ReadEDMProcessShadowSnapshotSameThread(EDMProcessShadowSnapshot& output) const noexcept;
    // NC owner only. SDK transport calls these through the independent mailbox.
    void ReadEDMProcessTuningSameThread(EDMProcessTuningContext& context, EDMProcessTuningValues& values) const noexcept;
    EDMProcessTuningStatus ApplyEDMProcessTuningSameThread(const EDMProcessTuningRequest& request) noexcept;
    void ReadEDMRecipeDisplaySameThread(EDMRecipe::ActiveSnapshot& output) noexcept;
    const EDMRecipe::Catalog* ReadEDMRecipeCatalogSameThread() const noexcept { return m_recipe.GetCatalog(); }
    bool InstallEDMVoltageProfileBeforeStart(const EDMVoltage::Profile& profile) noexcept;
    // Existing HMI @990 write event only. Never reads a persistent variable as a new command.
    bool SetEDM169ManualVoltageSameThread(double voltageV) noexcept;
    bool GetG213ManualScope(std::uint64_t& session,unsigned& lockedAxis,bool& manualReady,bool& simulation) const noexcept;
    bool SubmitG213ManualIntent(std::uint64_t session,const G80::Point6& jog,const G80::Point6& mpg,
        bool manualValid,bool neutral) noexcept;
    bool StageG213OriginSameThread(int axis,double desiredWCS,bool save,bool& handled) noexcept;
    bool StageG213OriginSaveSameThread(bool& handled) noexcept;
    HmiCoordinateSetup::Result ApplyHmiCoordinateSetupSameThread(const HmiCoordinateSetup::Page& request);
    bool IsHmiWcsWriteReadySameThread() noexcept;
    HmiWcs::Result ApplyHmiWcsSameThread(const HmiWcs::Request& request,
        HmiWcs::SaveRetry& retry, std::uint32_t& flags);
    // Called exactly once during boot, including an empty invalid catalog when
    // the optional file is unavailable. No runtime reload or shared ABI.
    bool InstallEDMToolHeadCatalogBeforeStart(const EDM87::Catalog& catalog) noexcept;
    // Diagnostic copy of the last synthetic VIRTUAL_CASES observation only.
    // Same NC owning thread, no reentrancy. Not a physical reading or control permit.
    // captured/observed/ageMs describe that virtual observation, not wall-clock freshness.
    EDMVoltage::Snapshot ReadEDMVoltageSnapshotSameThread() noexcept;
    bool InitializeEccentricCProducer() noexcept;
    bool IsEccentricCProducerReady() const noexcept;
    std::size_t EccentricCProducerStorageBytes() const noexcept;

    // NC-0.2L.2AJ: internal NC-thread diagnostic only; NEVER HMI/SHM/API polling.
    // No reentrancy/owner mutation during the entire call. Caller-owned output
    // must be disjoint from this manager. Failure clears it; never recaptures.
    // A successful copy is current only at this call, not a lifecycle/permit.
    NCPathCoreSampleReadResult ReadPathCoreLastFrontierSampleSameThread(
        NCPathCoreFrontierReadValueV1& output) const noexcept;

    // NC-0.2L.2AU: instantaneous NC-thread D/E/F check; no geometry is returned.
    // AV samples this privately after F. Not a ticket, control permit or HMI/SHM API.
    NCPathCoreCommandedSegmentCheck CheckPathCoreCurrentCommandedSegmentSameThread() const noexcept;

    // AW: evaluate one axis of the newest D endpoint chord, including first D.
    // Same NC thread, live sources/no reentry; output must not overlap this.
    // No production caller; not G00 interpolation, length, progress or permit.
    NCPathCoreCommandedChordCode EvaluatePathCoreCurrentCommandedChordAxisSameThread(
        std::uint32_t axisIndex, double unitParameter,
        NCPathCoreCommandedChordAxisValueV1& output) const noexcept;

    // AX: locate u from ONE axis coordinate, not measured path/execution progress.
    // Same unchanged owner/thread as AW; output must not overlap this manager.
    // Constant-axis/point queries are non-unique; no runtime consumer is added.
    NCPathCoreCommandedChordLocateCode LocatePathCoreCurrentCommandedChordAxisSameThread(
        std::uint32_t axisIndex, double queryCoordinateMCS,
        NCPathCoreCommandedChordLocationV1& output) const noexcept;

    // AY: capture newest D into a disjoint caller-provided HEAP-OWNED value.
    // Same NC thread/live owner/no reentry. No member, observer or caller added.
    // Later value queries need no D slot; NOT current proof or Motion history.
    NCPathCoreCommandedChordSegmentCaptureCode CapturePathCoreCurrentCommandedChordSegmentSameThread(
        NCPathCoreCommandedChordSegmentV1& output) const noexcept;


    // BN: internal NC-thread data access, not an exported HMI/SHM interface.
    bool ReadPathCoreLiveExecutionSameThread(
        const NCPathCoreCommandedChordStoreHandleV1& handle,
        NCPathCoreExecutionRecordV1& output) noexcept;
    // All outputs are caller-owned/disjoint; Segment output must be heap-owned.
    // Each call revalidates live NC scope. Held/stale/fenced payload reads fail.
    void GetPathCoreLiveRetentionStatusSameThread(
        NCPathCoreLiveRetentionStatusV1& output) noexcept;
    NCPathCoreCommandedChordStoreCode GetPathCoreLiveRetainedHandleSameThread(
        std::uint32_t ordinal, NCPathCoreCommandedChordStoreHandleV1& output) noexcept;
    NCPathCoreCommandedChordStoreCode ReadPathCoreLiveRetainedSegmentSameThread(
        const NCPathCoreCommandedChordStoreHandleV1& handle,
        NCPathCoreCommandedChordSegmentV1& output) noexcept;

    // BN: detached mathematical snapshot; all three referenced objects are
    // disjoint caller-owned heap values. No snapshot member or Motion permit.
    NCPathCoreCommandedChordSnapshotCode CapturePathCoreLiveSnapshotSameThread(
        const NCPathCoreCommandedChordSubpathV1& subpath,
        NCPathCoreCommandedChordSegmentV1& workspace,
        NCPathCoreCommandedChordSnapshotV1& output) noexcept;

    // BP-BEGIN
        // Internal NC-thread queries of the LAST successfully finalized retained set.
        // All outputs are disjoint caller-owned heap values. Not current permission,
        // full NC coverage, physical trajectory, or a cross-thread/SHM interface.
    bool GetPathCoreCompletedSnapshotInfoSameThread(
        NCPathCoreCompletedSnapshotInfoV1& output) const noexcept;
    NCPathCoreCompletedSnapshotCode ReadPathCoreCompletedPieceSameThread(
        std::uint32_t index, NCPathCoreCommandedChordSegmentV1& segment,
        NCPathCoreExecutionRecordV1& execution,
        NCPathCoreCommandedChordSubpathPieceV1& piece,
        NCPathCoreCommandedChordSubpathInfoV1& info) const noexcept;
    NCPathCoreCompletedSnapshotCode EvaluatePathCoreCompletedPieceSameThread(
        std::uint32_t index, double sourceU,
        NCPathCoreCommandedChordPositionSampleV1& sample,
        NCPathCoreExecutionRecordV1& execution) const noexcept;

    // BP-END
    // BQ-BEGIN
        // BQ: NC-thread producer workspace and published native-MCS commanded run.
        // Outputs are disjoint caller-owned heap values, never Motion authority.
    MotionCommandedEndpointReceiptV1* GetPathCoreCommandedReceiptWorkspaceSameThread() noexcept;
    int GetG53NativeScopeAlarmSameThread();
    void CommitG53NativeHandoffSameThread() noexcept;
    void CommitPositioningHandoffSameThread(int profileCode) noexcept;
    bool ReadPathCoreCommittedRunPieceSameThread(std::uint32_t index,
        NCPathCoreCommittedRecordV1& output) noexcept;
    bool EvaluatePathCoreCommittedRunPieceSameThread(std::uint32_t index, double u,
        NCPathCoreCommittedSampleV1& output) noexcept;
    // BQ-END
        // 1. 系統狀態控制
    void ChangeMode(NCOperationMode newMode);
    void ChangeState(NCState newState);
    bool TryCommitHomingResume(
        const MotionOwnerLease& expectedHomeLease) noexcept;
    void TryRollbackHomingResume() noexcept;

    // =========================================================
// NC State Query
//
// 提供給外部控制層（例如 NCPLCManager）判斷
// NC 當前狀態。
// =========================================================
    NCState GetState() const
    {
        return m_state.load(std::memory_order_acquire);
    }

    // CO_FIX1 / EDM01_FIX1: same-thread diagnostic deferral only.
    // G180 P1/P2 also need prompt NC service, including while paused.
    // This getter is consumed only by the compact HMI diagnostic route.
    bool IsGapPathSimulationActiveSameThread() const noexcept
    {
        return m_gapDryRun.active || m_gapPath.active || m_gapWindow.active;
    }

    // EDM13 FIX2: NC-thread diagnostics only; neither method grants motion.
    bool IsEDMDiagnosticQuietSameThread() const noexcept;
    // EDM35 FIX2: defer passive console IO while the physical fixture needs NC service.
    bool IsEDMZFixtureDiagnosticQuietSameThread() const noexcept;
    // FIX8: same-thread P50 bulk diagnostics only; never a motion/safety gate.
    bool IsEDM173DiagnosticQuietSameThread() const noexcept;
    void DrainEDMDiagnosticsSameThread() noexcept;
    // EDM40 FIX1: at most one deferred console line after fresh RT release.
    bool DrainEDMGapReplanDiagnosticsSameThread() noexcept;

    NCOperationMode GetMode() const
    {
        return m_mode;
    }

    // 🌟 新增功能：載入 NC 程式檔
    bool LoadProgram(const std::string& filepath);
    std::uint64_t MainProgramGenerationSameThread() const noexcept { return m_programCache.GetGeneration(); }
    bool RejectProgramLoad(const char* reason, const std::string& filepath, bool blockStart = true) noexcept;

    // 🌟 新增：呼叫與返回副程式的介面
    bool CallMacro(const std::string& filename);
    void ReturnMacro(bool queueAlreadyDrained = false);

    // 2. 指令交握介面 (給 HMI 人機介面呼叫的)
    void CycleStart();  // 按下啟動鍵
    void CycleStartHmiMeasureSameThread();
    bool LoadHmiManualMotionSameThread(const std::string& content);
    void CycleStartHmiManualMotionSameThread(std::uint64_t generation);
    bool CancelPendingHmiManualMotionStartSameThread(std::uint64_t generation) noexcept;
    std::uint64_t ManualProgramGenerationSameThread() const noexcept { return m_manualProgramCache.GetGeneration(); }
    bool DidHmiManualMotionCompleteSameThread(std::uint64_t generation) const noexcept;
    // BASE65 START_DIAG1: supervisory-thread observation only; no admission.
    void PrintProgramStartDiagnostic() const noexcept;
    // NC owner thread only. HMI MDI observes the existing START and cache scopes.
    bool HasPendingProgramRunStartSameThread() const noexcept { return m_programRunStartPending; }
    std::uint64_t MdiProgramGenerationSameThread() const noexcept { return m_mdiProgramCache.GetGeneration(); }
    std::uint64_t HmiElectrodeExecutionRunSameThread() const noexcept
    { return m_pathCoreLiveBookkeeping.currentRunToken; }
    bool CancelPendingMdiStartSameThread(std::uint64_t generation) noexcept
    {
        if (!m_programRunStartPending || m_pendingProgramRunMode != NCOperationMode::MDI ||
            m_pendingProgramRunCacheGeneration != generation) return false;
        ReleasePendingProgramRunMotionOwner();
        ClearPendingProgramRunStart(true);
        m_programEndBoundary.Cancel();
        m_programEndAlarmRaised = false;
        return true;
    }
    void FeedHold();    // 按下暫停鍵
    void Reset();       // 按下重置鍵
    // =========================================================
// External Machine Ready Interlock
//
// NCManager 不知道這個訊號來自 PLC C11、Safety PLC、
// EtherCAT 或其他來源。
//
// true  = 外部條件允許 NC 運轉
// false = 外部條件尚未 Ready
// =========================================================

    void SetExternalReadyInterlock(bool ready)
    {
        m_externalReadyInterlock = ready;
    }

    bool IsExternalReadyInterlock() const
    {
        return m_externalReadyInterlock;
    }

    void Reset_Gode();       // 重置G碼相關
    // EDM331 retained HOLD budget for motion and the legacy observation page.
    std::uint32_t GetHoldRetreatSegmentsSameThread() const noexcept {return m_holdPolicy.RetainedPreviousSegments();}
    bool IsHoldRetreatDeclarationActiveSameThread() const noexcept {return m_holdPolicy.declared;}
    const NCHoldRecovery::Config& GetHoldRecoveryConfigSameThread() const noexcept;
    void ExportHoldRecoveryTelemetrySameThread(NCHoldTelemetry::Image&) const noexcept;
    void ExportMachiningTelemetrySameThread(NCMachiningTelemetry::Image&) const noexcept;
    void ClearMachiningTimeTelemetrySameThread() noexcept;
    void FinalizeG76OrbitCompletionSummarySameThread() noexcept; // EDM366 passive finalized-run observation
    // EDM333 display-only committed parent PC; never grants motion or resume.
    bool TryGetCommittedProcessParentDisplayPCSameThread(int& pc) const noexcept;
    bool TryG76SphereInspectionJogSameThread(int axis,int direction);
    bool IsDeclaredHoldRecoveryPathSupportedSameThread(const NCBlock&) const noexcept;
    bool ValidateHoldPolicyBlockSameThread(const NCBlock&,int pc,int line,bool report=true);
    bool CommitHoldPolicySameThread(const NCBlock&,int pc,int line);
    bool CommitManualGapAssertionSameThread(const NCBlock&,int pc,int line);
    bool IsFeedHoldActive() const {
        return m_state == NCState::HOLD;
    }



    // 3. 接收解碼器傳來的單節指令 (MDI 或 自動模式)
    void PushBlock(const NCBlock& block);

    // 4. 核心執行緒 (放在 Main Loop 執行)
    // G80 owns direction and F-percent words before general modal handling.
    bool ValidateG80BlockSameThread(const NCBlock& block,int pc,int line,bool report=true);
    int HmiMeasureCodeForBlockSameThread(const NCBlock& block, int pc) const noexcept;
    bool PrepareG80TranslationSameThread(const NCBlock& block);
    WaitConditionFunc StartG80GrooveSameThread(const NCBlock& block);
    bool IsG80GrooveFrameCurrentSameThread(NCProgramFrameId frameId, NCProgramCacheGeneration cache, int pc) const noexcept;
    bool IsG80SessionSourceCurrentSameThread() const noexcept;
    WaitConditionFunc StartG80SameThread(const NCBlock& block);
    bool IsG80ApproachCandidateSameThread(const NCParsedBlock& rapid,int pc) const noexcept;
    bool IsG80ApproachMotionSameThread(const NCBlock& rapid) const noexcept;
    bool TryStartG80ApproachSameThread(const NCBlock& rapid,const double* targetMCS,
        const bool* programmed,double overrideRatio,bool& handled);
    bool IsG80CompoundContinuationSameThread(const NCBlock& block,int pc,int line) const noexcept;
    bool PollG80SameThread();
    void ServiceG80SameThread();
    void CancelG80SameThread(const char* reason) noexcept;
    void PublishG80SameThread() noexcept;
    bool IsG80ActiveSameThread() const noexcept;
    void SyncG80ActiveToPLCSameThread() noexcept;
    void LogG80FeedbackSameThread(const MotionG80Feedback& observed) noexcept;
    void LogG80CompletedCoordinatesSameThread() const noexcept;
    bool StageG80SameThread(const NCBlock& block,int pc,int line,const G80::Point6* approachEnd=nullptr,
        double rapidOverride=1.0,const NCG80::Program* grooveProgram=nullptr,
        const G80Groove::Options* grooveOptions=nullptr,const G80Measure::Options* measureOptions=nullptr,
        const G213::Options* sparkOptions=nullptr);
    static bool WaitG80Callback(NCManager* nc) {return nc->PollG80SameThread();}
    void ProcessTask();

    // ======================================================
    // 🌟 5. 新增：資源存取介面 (讓外部的 Handler 檔案可以操作系統資源)
    // ======================================================
    MotionCore& GetMotion() { return m_motion; }

    // BASE50: owned by the existing NC supervisory thread, never the 250 us task.
    struct G04TimerState
    {
        std::uint64_t frequency = 0ULL;
        std::uint64_t targetTicks = 0ULL;
        std::uint64_t elapsedTicks = 0ULL;
        std::uint64_t lastTick = 0ULL;
        bool active = false;
        bool paused = false;
        bool completed = false;
    };
    G04TimerState& GetG04TimerSameThread() { return m_g04Timer; }

    // Remaining milliseconds are a display mirror, not the timing authority.
    void SetG04TimeMs(double ms) { m_G04_TimeMs = ms; }
    double GetG04TimeMs() const { return m_G04_TimeMs; }


    // EDM282: control-thread PLC auxiliary request/finish protocol.
    bool BeginAuxiliaryHandshakeSameThread(int tCode, int mCode) noexcept;
    bool PollAuxiliaryHandshakeSameThread() noexcept;
    void ServiceAuxiliaryHandshakeSameThread(bool allowDispatch) noexcept;
    void CancelAuxiliaryHandshakeSameThread() noexcept;
    void ResetAuxiliaryHandshakeSameThread() noexcept;
    void SyncAuxiliaryHandshakeToPLCSameThread() noexcept;
    static bool WaitForAuxiliaryHandshakeCallback(NCManager* nc);

    int GetSimulatedTicks() const { return m_simulatedTicks; }
    void SetSimulatedTicks(int ticks) { m_simulatedTicks = ticks; }

    CoordinateManager& GetCoordSys() { return CoordSys; }

    // --- 子系統 ---
    CoordinateManager CoordSys;
    MacroEngine MacroSys;       // 變數引擎
    MacroParser MathParser;     // 🌟 2. 補上數學解譯器 (夾在中間)
    GCodeParser Parser;         // 字串翻譯官

    // ⚠️ 註解掉舊的 ExecState，因為我們已經全面採用頂端的 WaitState 來做狀態機了
    // enum class ExecState { RUNNING, WAITING_DWELL, WAITING_SYNC };
    // ExecState m_execState = ExecState::RUNNING;

    // ======================================================
    // 🌟 動態軸對應系統 (Dynamic Axis Mapping)
    // ======================================================
    char m_axisNames[8]; // 開機時從 ini 讀入：{'X','Y','Z','C','U','V','A','W'}

    // 從 D 槽讀取 AXIS_CFG.ini
    void LoadAxisConfiguration();

    // 🌟 核心 API：傳入英文字母 (如 'X')，回傳它是 0~7 的哪一軸。找不到回傳 -1。
    int GetAxisIndex(char gcodeLetter) const;


    // ======================================================
    // Dynamic Axis Mapping Query
    //
    // 回傳 AXIS_CFG.ini 對應的軸代號。
    // 例如 Axis3=C -> GetAxisName(3) == 'C'。
    // 無效或未設定則回傳 '?'。
    // ======================================================
    char GetAxisName(int axisIndex) const;


    const size_t MAX_MDI_LINES = 20;                        // MDI 模式最大行數
    const size_t MAX_MANUAL_AUTO_BYTES = 1024 * 1024;       // MANUAL 自動模式最大字串 (1024KB = 1MB)

    // 🌟 模式專用 API
    bool LoadMDI(const std::string& mdiContent);
    bool LoadManualAuto(const std::string& manualContent);

    // 🌟 任務分流函式
    void ProcessExecutionEngine();
    void ProcessManualMode(); // 只保留純手動 JOG 的部分

    // 🌟 新增：將 NC 狀態同步給 PLC
    void SyncNCStateToPLC();
    void SyncNCRuntimeFeedbackToPLCSameThread(bool gapSampled) noexcept;
    void RecordNCPLCCompletedBoundarySameThread(int sourceLine) noexcept;


    // 🌟 1. 新增：面板操作功能開關 (可由 HMI 或 PLC 同步設定)
    bool m_isSingleBlockEnabled = false;   // 單步執行
    bool m_isOptionalStopEnabled = false;  // 選擇性暫停 (M01)
    bool m_isBlockSkipEnabled = false;     // 選擇性跳躍 (/)


    // =========================================================
// Single Block
// =========================================================

    void SetSingleBlockEnabled(bool enabled);
    void SetPositioningDryRunRequested(bool requested) noexcept
    {
        m_positioningDryRunRequested = requested;
    }
    bool IsPositioningDryRunActive() const noexcept { return m_positioningDryRun; }

    bool IsSingleBlockEnabled() const
    {
        return m_isSingleBlockEnabled;
    }


    // =========================================================
    // Optional Stop
    // =========================================================

    void SetOptionalStopEnabled(bool enabled)
    {
        m_isOptionalStopEnabled = enabled;
    }

    bool IsOptionalStopEnabled() const
    {
        return m_isOptionalStopEnabled;
    }


    // =========================================================
    // Block Skip
    // =========================================================

    void SetBlockSkipEnabled(bool enabled)
    {
        m_isBlockSkipEnabled = enabled;
    }

    bool IsBlockSkipEnabled() const
    {
        return m_isBlockSkipEnabled;
    }

    // =========================================================
    // Stage NC-0.1D - NC Motion Feedback Snapshot / Counters
    //
    // NCManager 是 Final Feedback Ring 的唯一 Consumer。
    // 這些欄位由 NC 10 ms Task 更新；外部執行緒不可直接競爭讀取。
    // HMI / API 應透過既有 SHM / Snapshot 邊界複製後查詢，
    // 且不可直接從 MotionCore 再 Pop 一次。
    // =========================================================
    bool GetLastMotionFeedback(
        MotionFeedbackEvent& event) const noexcept
    {
        if (m_lastMotionFeedback.sequence ==
            MOTION_FEEDBACK_SEQUENCE_INVALID)
        {
            return false;
        }

        event = m_lastMotionFeedback;
        return true;
    }

    MotionExecutionIdentity GetLastAcceptedMotionIdentity() const noexcept
    {
        return m_lastAcceptedMotionIdentity;
    }

    MotionExecutionIdentity GetLastStartedMotionIdentity() const noexcept
    {
        return m_lastStartedMotionIdentity;
    }

    MotionExecutionIdentity GetLastCompletedMotionIdentity() const noexcept
    {
        return m_lastCompletedMotionIdentity;
    }

    MotionExecutionIdentity GetLastRejectedMotionIdentity() const noexcept
    {
        return m_lastRejectedMotionIdentity;
    }

    MotionExecutionIdentity GetLastAbortedMotionIdentity() const noexcept
    {
        return m_lastAbortedMotionIdentity;
    }

    MotionExecutionIdentity GetLastCancelledMotionIdentity() const noexcept
    {
        return m_lastCancelledMotionIdentity;
    }

    MotionExecutionIdentity GetLastFaultedMotionIdentity() const noexcept
    {
        return m_lastFaultedMotionIdentity;
    }

    MotionFeedbackSequence GetLastConsumedMotionFeedbackSequence() const noexcept
    {
        return m_lastConsumedMotionFeedbackSequence;
    }

    std::uint64_t GetMotionFeedbackSequenceGapCount() const noexcept
    {
        return m_motionFeedbackSequenceGapCount;
    }

    std::uint64_t GetProcessedMotionFeedbackCount() const noexcept
    {
        return m_processedMotionFeedbackCount;
    }

    std::uint64_t GetAcceptedMotionFeedbackCount() const noexcept
    {
        return m_acceptedMotionFeedbackCount;
    }

    std::uint64_t GetStartedMotionFeedbackCount() const noexcept
    {
        return m_startedMotionFeedbackCount;
    }

    std::uint64_t GetCompletedMotionFeedbackCount() const noexcept
    {
        return m_completedMotionFeedbackCount;
    }

    std::uint64_t GetRejectedMotionFeedbackCount() const noexcept
    {
        return m_rejectedMotionFeedbackCount;
    }

    std::uint64_t GetAbortedMotionFeedbackCount() const noexcept
    {
        return m_abortedMotionFeedbackCount;
    }

    std::uint64_t GetCancelledMotionFeedbackCount() const noexcept
    {
        return m_cancelledMotionFeedbackCount;
    }

    std::uint64_t GetFaultedMotionFeedbackCount() const noexcept
    {
        return m_faultedMotionFeedbackCount;
    }

    // Stage NC-0.2C：Dispatch PC 與 Program Commit PC 明確分離。
    // Commit 表示 Pure Parse -> Runtime Resolve -> NC Side Effect / Downstream
    // Dispatch 已完成；它不等同馬達 COMPLETED，後者仍由 Motion Feedback 表示。
    int GetActiveDispatchPC() const noexcept;
    int GetActiveCommittedPC() const noexcept;
    // EDM299: NC-owner display only. -1 means no current accepted B mode;
    // pending selectors and read-ahead never participate in this value.
    int GetCurrentRetreatModeSameThread() const noexcept;

    NCProgramCommitSnapshot GetLastProgramCommitSnapshot() const noexcept
    {
        return m_lastProgramCommit;
    }


    bool GetLastBlockLifecycleSnapshot(
        NCBlockLifecycleSnapshot& snapshot) const noexcept
    {
        return m_blockLifecycleLedger.GetLastDispatchedSnapshot(snapshot);
    }

    bool GetLastProgramCommittedBlockLifecycleSnapshot(
        NCBlockLifecycleSnapshot& snapshot) const noexcept
    {
        return m_blockLifecycleLedger.GetLastProgramCommittedSnapshot(snapshot);
    }

    bool GetLastMotionCompletedBlockLifecycleSnapshot(
        NCBlockLifecycleSnapshot& snapshot) const noexcept
    {
        return m_blockLifecycleLedger.GetLastMotionCompletedSnapshot(snapshot);
    }

    bool GetLastTerminalBlockLifecycleSnapshot(
        NCBlockLifecycleSnapshot& snapshot) const noexcept
    {
        return m_blockLifecycleLedger.GetLastTerminalSnapshot(snapshot);
    }

    NCBlockLifecycleCounters GetBlockLifecycleCounters() const noexcept
    {
        return m_blockLifecycleLedger.GetCounters();
    }

    NCBlockCompletionBoundarySnapshot
        GetLastBlockCompletionBoundarySnapshot() const noexcept
    {
        return m_blockCompletionBoundaryObserver.GetLastSnapshot();
    }

    NCBlockCompletionBoundaryCounters
        GetBlockCompletionBoundaryCounters() const noexcept
    {
        return m_blockCompletionBoundaryObserver.GetCounters();
    }

    NCProgramEndGateSnapshot GetProgramEndGateSnapshot() const noexcept
    {
        return m_programEndBoundary.GetSnapshot();
    }

    NCProgramEndGateCounters GetProgramEndGateCounters() const noexcept
    {
        return m_programEndBoundary.GetCounters();
    }

    NCGMBlockTransactionSnapshot
        GetGMBlockTransactionSnapshot() const noexcept
    {
        return m_gmBlockTransaction.snapshot;
    }

    NCGMBlockTransactionCounters
        GetGMBlockTransactionCounters() const noexcept
    {
        return m_gmBlockTransactionCounters;
    }

    NCPreDispatchBarrierSnapshot
        GetPreDispatchBarrierSnapshot() const noexcept
    {
        return m_preDispatchBarrierSnapshot;
    }

    NCPreDispatchBarrierCounters
        GetPreDispatchBarrierCounters() const noexcept
    {
        return m_preDispatchBarrierCounters;
    }

    NCPreparedBlockQueueSnapshot
        GetPreparedBlockQueueSnapshot() const noexcept
    {
        return m_preparedBlockQueueShadow.GetSnapshot();
    }

    NCPreparedBlockQueueCounters
        GetPreparedBlockQueueCounters() const noexcept
    {
        return m_preparedBlockQueueShadow.GetCounters();
    }

    bool GetPreparedBlockQueueEntry(
        std::size_t logicalOffset,
        NCPreparedBlockEntrySnapshot& entry) const noexcept
    {
        return m_preparedBlockQueueShadow.TryGetEntry(
            logicalOffset,
            entry);
    }

    NCPreparedHeadEquivalenceSnapshot
        GetPreparedHeadEquivalenceSnapshot() const noexcept
    {
        return m_preparedHeadEquivalenceShadow.GetSnapshot();
    }

    NCPreparedHeadEquivalenceCounters
        GetPreparedHeadEquivalenceCounters() const noexcept
    {
        return m_preparedHeadEquivalenceShadow.GetCounters();
    }

    void SetPreparedHeadCutoverEnabled(bool enabled) noexcept
    {
        m_preparedHeadCutoverGate.SetEnabled(enabled);
    }

    bool IsPreparedHeadCutoverEnabled() const noexcept
    {
        return m_preparedHeadCutoverGate.IsEnabled();
    }

    NCPreparedHeadCutoverSnapshot
        GetPreparedHeadCutoverSnapshot() const noexcept
    {
        return m_preparedHeadCutoverGate.GetSnapshot();
    }

    NCPreparedHeadCutoverCounters
        GetPreparedHeadCutoverCounters() const noexcept
    {
        return m_preparedHeadCutoverGate.GetCounters();
    }

    NCPreparedPreResolveAdmissionSnapshot
        GetPreparedPreResolveAdmissionSnapshot() const noexcept
    {
        return m_preparedHeadPreResolveAdmissionShadow.GetSnapshot();
    }

    NCPreparedPreResolveAdmissionCounters
        GetPreparedPreResolveAdmissionCounters() const noexcept
    {
        return m_preparedHeadPreResolveAdmissionShadow.GetCounters();
    }

    void SetPreparedResolverBypassEnabled(bool enabled) noexcept
    {
        m_preparedHeadResolverBypassGate.SetEnabled(enabled);
    }

    bool IsPreparedResolverBypassEnabled() const noexcept
    {
        return m_preparedHeadResolverBypassGate.IsEnabled();
    }

    NCPreparedResolverBypassSnapshot
        GetPreparedResolverBypassSnapshot() const noexcept
    {
        return m_preparedHeadResolverBypassGate.GetSnapshot();
    }

    NCPreparedResolverBypassCounters
        GetPreparedResolverBypassCounters() const noexcept
    {
        return m_preparedHeadResolverBypassGate.GetCounters();
    }

    NCOrdinaryG00AdmissionSnapshot
        GetOrdinaryG00AdmissionSnapshot() const noexcept
    {
        return m_ordinaryG00AdmissionShadow.GetSnapshot();
    }

    NCOrdinaryG00AdmissionCounters
        GetOrdinaryG00AdmissionCounters() const noexcept
    {
        return m_ordinaryG00AdmissionShadow.GetCounters();
    }

    NCOrdinaryG00InflightRegistrySnapshot
        GetOrdinaryG00InflightRegistrySnapshot() const noexcept
    {
        return m_ordinaryG00InflightRegistryShadow.GetSnapshot();
    }

    NCOrdinaryG00InflightRegistryCounters
        GetOrdinaryG00InflightRegistryCounters() const noexcept
    {
        return m_ordinaryG00InflightRegistryShadow.GetCounters();
    }

    bool GetOrdinaryG00InflightRegistryEntry(
        std::size_t slot,
        NCOrdinaryG00InflightEntrySnapshot& entry) const noexcept
    {
        return m_ordinaryG00InflightRegistryShadow.TryGetEntry(
            slot,
            entry);
    }

    NCOrdinaryG00FeedHoldCohortSnapshot
        GetOrdinaryG00FeedHoldCohortSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortShadow.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldCohortCounters
        GetOrdinaryG00FeedHoldCohortCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortShadow.GetCounters();
    }

    void SetOrdinaryG00FeedHoldCohortCutoverEnabled(
        bool enabled) noexcept
    {
        m_ordinaryG00FeedHoldCohortCutoverGate.SetEnabled(enabled);
    }

    bool IsOrdinaryG00FeedHoldCohortCutoverEnabled() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortCutoverGate.IsEnabled();
    }

    NCOrdinaryG00FeedHoldCohortCutoverSnapshot
        GetOrdinaryG00FeedHoldCohortCutoverSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortCutoverGate.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldCohortCutoverCounters
        GetOrdinaryG00FeedHoldCohortCutoverCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortCutoverGate.GetCounters();
    }

    NCOrdinaryG00FeedHoldCohortRearmSnapshot
        GetOrdinaryG00FeedHoldCohortRearmSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortRearmShadow.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldCohortRearmCounters
        GetOrdinaryG00FeedHoldCohortRearmCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortRearmShadow.GetCounters();
    }

    void SetOrdinaryG00FeedHoldRearmCutoverEnabled(
        bool enabled) noexcept
    {
        m_ordinaryG00FeedHoldCohortRearmCutoverGate.SetEnabled(enabled);
    }

    bool IsOrdinaryG00FeedHoldRearmCutoverEnabled() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortRearmCutoverGate.IsEnabled();
    }

    NCOrdinaryG00FeedHoldRearmCutoverSnapshot
        GetOrdinaryG00FeedHoldRearmCutoverSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortRearmCutoverGate.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldRearmCutoverCounters
        GetOrdinaryG00FeedHoldRearmCutoverCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldCohortRearmCutoverGate.GetCounters();
    }

    NCOrdinaryG00FeedHoldRollingRearmSnapshot
        GetOrdinaryG00FeedHoldRollingRearmSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldRollingRearmShadow.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldRollingRearmCounters
        GetOrdinaryG00FeedHoldRollingRearmCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldRollingRearmShadow.GetCounters();
    }

    void SetOrdinaryG00FeedHoldRollingCutoverEnabled(
        bool enabled) noexcept
    {
        m_ordinaryG00FeedHoldRollingRearmCutoverGate.SetEnabled(enabled);
    }

    bool IsOrdinaryG00FeedHoldRollingCutoverEnabled() const noexcept
    {
        return m_ordinaryG00FeedHoldRollingRearmCutoverGate.IsEnabled();
    }

    NCOrdinaryG00FeedHoldRollingCutoverSnapshot
        GetOrdinaryG00FeedHoldRollingCutoverSnapshot() const noexcept
    {
        return m_ordinaryG00FeedHoldRollingRearmCutoverGate.GetSnapshot();
    }

    NCOrdinaryG00FeedHoldRollingCutoverCounters
        GetOrdinaryG00FeedHoldRollingCutoverCounters() const noexcept
    {
        return m_ordinaryG00FeedHoldRollingRearmCutoverGate.GetCounters();
    }

    void SetOrdinaryG00ReadAheadCutoverEnabled(bool enabled) noexcept
    {
        m_ordinaryG00ReadAheadCutoverGate.SetEnabled(enabled);
    }

    bool IsOrdinaryG00ReadAheadCutoverEnabled() const noexcept
    {
        return m_ordinaryG00ReadAheadCutoverGate.IsEnabled();
    }

    NCOrdinaryG00ReadAheadSnapshot
        GetOrdinaryG00ReadAheadSnapshot() const noexcept
    {
        return m_ordinaryG00ReadAheadCutoverGate.GetSnapshot();
    }

    NCOrdinaryG00ReadAheadCounters
        GetOrdinaryG00ReadAheadCounters() const noexcept
    {
        return m_ordinaryG00ReadAheadCutoverGate.GetCounters();
    }

    bool ConsumeOrdinaryG00ReadAheadMotionAuthorization() noexcept
    {
        return m_ordinaryG00ReadAheadCutoverGate.
            ConsumeMotionAuthorization(
                m_currentExecutingBlockDispatchId);
    }

    NCSingleBlockShadowSnapshot
        GetSingleBlockShadowSnapshot() const noexcept
    {
        return m_singleBlockBoundaryShadow.GetSnapshot();
    }

    NCSingleBlockShadowCounters
        GetSingleBlockShadowCounters() const noexcept
    {
        return m_singleBlockBoundaryShadow.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2I.4 - Single Block Completion-Gated HOLD
    //
    // Default is enabled. Set false to return subsequent Single
    // Block execution to the legacy m_pauseAfterBlock path.
    // Disabling never creates an automatic RUN transition.
    // =========================================================
    void SetSingleBlockCompletionGateEnabled(bool enabled) noexcept;

    bool IsSingleBlockCompletionGateEnabled() const noexcept
    {
        return m_singleBlockHoldGate.IsEnabled();
    }

    NCSingleBlockHoldGateSnapshot
        GetSingleBlockHoldGateSnapshot() const noexcept
    {
        return m_singleBlockHoldGate.GetSnapshot();
    }

    NCSingleBlockHoldGateCounters
        GetSingleBlockHoldGateCounters() const noexcept
    {
        return m_singleBlockHoldGate.GetCounters();
    }


    NCFeedHoldBoundarySnapshot
        GetFeedHoldBoundarySnapshot() const noexcept
    {
        return m_feedHoldBoundaryShadow.GetSnapshot();
    }

    NCFeedHoldBoundaryCounters
        GetFeedHoldBoundaryCounters() const noexcept
    {
        return m_feedHoldBoundaryShadow.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2I.3 - Program Feed Hold ACK-Gated Resume
    //
    // Default is enabled.  Set false to return Cycle Start to the
    // legacy immediate-resume path.  Disabling while a resume is
    // deferred leaves the machine in HOLD; it never auto-runs.
    // =========================================================
    void SetFeedHoldAckGateEnabled(bool enabled) noexcept
    {
        m_feedHoldResumeGate.SetEnabled(enabled);
    }

    bool IsFeedHoldAckGateEnabled() const noexcept
    {
        return m_feedHoldResumeGate.IsEnabled();
    }

    NCFeedHoldResumeGateSnapshot
        GetFeedHoldResumeGateSnapshot() const noexcept
    {
        return m_feedHoldResumeGate.GetSnapshot();
    }

    NCFeedHoldResumeGateCounters
        GetFeedHoldResumeGateCounters() const noexcept
    {
        return m_feedHoldResumeGate.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2J.1 - Lifecycle Failure / Epoch Cancellation
    // Shadow Boundary. Diagnostics only; no SHM ABI expansion and
    // no Reset / Alarm / Motion behavior cutover in this stage.
    // =========================================================
    NCLifecycleInterruptionSnapshot
        GetLifecycleInterruptionSnapshot() const noexcept
    {
        return m_lifecycleInterruptionShadow.GetSnapshot();
    }

    NCLifecycleInterruptionCounters
        GetLifecycleInterruptionCounters() const noexcept
    {
        return m_lifecycleInterruptionShadow.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2J.3 - Reset Stable-Standstill Release Gate.
    // READY and SAFETY-owner release require an exact matching
    // QUIESCENT_PROVED boundary with the full stable sample count.
    // =========================================================
    NCResetReleaseGateSnapshot
        GetResetReleaseGateSnapshot() const noexcept
    {
        return m_resetReleaseGate.GetSnapshot();
    }

    NCResetReleaseGateCounters
        GetResetReleaseGateCounters() const noexcept
    {
        return m_resetReleaseGate.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2J.6.1 - Alarm / Emergency-stop RT ACK Shadow.
    // Read-only diagnostics; no Alarm clear or recovery permission.
    // =========================================================
    NCAlarmEmergencyStopSnapshot
        GetAlarmEmergencyStopSnapshot() const noexcept
    {
        return m_alarmEmergencyStopShadow.GetSnapshot();
    }

    NCAlarmEmergencyStopCounters
        GetAlarmEmergencyStopCounters() const noexcept
    {
        return m_alarmEmergencyStopShadow.GetCounters();
    }

    // =========================================================
    // Stage NC-0.2L.1E2 - scalar HMI state and change token only.
    // The HMI receives no counters, snapshot or control permit.
    // =========================================================
    NCPathCoreInputHandoffCompactState
        GetPathCoreInputHandoffCompactState() const noexcept
    {
        return m_pathCoreInputHandoffCompactShadow.GetCompactState();
    }

    std::uint32_t GetPathCoreInputHandoffChangeToken() const noexcept
    {
        return m_pathCoreInputHandoffCompactShadow.GetChangeToken();
    }

    static bool WaitForGMBlockTransactionCallback(NCManager* nc);
    static bool WaitAndHoldCallback(NCManager* nc);
    static bool WaitAndClearQueueCallback(NCManager* nc);
    static bool WaitForSingleBlockControlledHoldCallback(NCManager* nc);
    static bool WaitForCycleStartCallback(NCManager* nc); // 新增：專等 CycleStart 按鈕

    // Stage NC-0.1F：G81 HOME 完成後，接回 HOME 交還的新一代 Program Lease。
    bool AdoptProgramMotionLease(
        const MotionOwnerLease& lease) noexcept;
private:
    HmiCoordinateSetup::Result CheckHmiCoordinateMutationSameThread(NCState state,
        std::uint32_t axisMask, std::uint32_t rotaryMask,
        AlarmManager::MotionAdmissionReservation* admission);
    void SyncEDMPLCOutputsSameThread() noexcept;
    void ForceEDMPLCOutputsOffSameThread(const char* reason) noexcept;
    EDM137PLC::State m_edm137PLC{};

    // Stage NC-0.1E：NC Program Owner Lease 生命週期。
    bool AcquireProgramMotionOwner() noexcept;
    void ReleaseProgramMotionOwner() noexcept;

    MotionOwnerLease m_programMotionLease{};
    MotionOwnerLease m_safetyMotionLease{};

    // Stage NC-0.1D：每個 NC 10 ms Cycle 先 Drain Motion Feedback Ring。
    void ProcessMotionFeedback() noexcept;
    // Startup may inherit a quiescent SAFETY owner from the runtime bootstrap.
    // This is a one-time, read-only-evidence-gated handoff; it never clears
    // alarms/faults and never enables physical motion.
    void ObserveBootstrapSafetyHandoff() noexcept;
    bool EnsureMappingIntegrityAlarmBoundaryBeforeFeedback() noexcept;
    enum class ResetPreDrainReconcileResult : std::uint8_t
    {
        READY = 0,
        DEFERRED,
        SUPERSEDED
    };
    ResetPreDrainReconcileResult
        ReconcileResetPreDrainMappingAlarmBoundary() noexcept;

    // Stage NC-0.2D：Program Commit 與 Motion Segment Feedback 的對照表。
    NCBlockLifecycleLedger m_blockLifecycleLedger{};
    NCExecutionRecordBook m_executionRecords{};
    struct ExecutionRecordBlock {
        NCBlockDispatchId dispatch = 0;
        std::uint64_t occurrence = 0;
        bool waiting = false;
    };
    std::array<ExecutionRecordBlock, NC_BLOCK_LIFECYCLE_CAPACITY> m_executionRecordBlocks{};
    std::size_t m_executionRecordCount = 0;
    bool m_executionRecordRun = false;
    bool m_executionRecordHold = false;
    std::size_t FindExecutionRecordIndex(NCBlockDispatchId dispatch) const noexcept;
    std::uint64_t FindExecutionRecordBlock(NCBlockDispatchId dispatch) const noexcept;
    void BeginExecutionRecordBlockSameThread(int g);
    void CaptureRangeMotionRecordSameThread(NCBlockDispatchId dispatch, int line,
        const MotionProgramBlockCapture& capture);
    void TrackExecutionRecordBlock(NCBlockDispatchId dispatch, std::uint64_t occurrence);
    void CompleteExecutionRecordParentSameThread(NCBlockDispatchId dispatch, std::uint64_t periodic,
        std::uint64_t forced, bool unqualified);
    void SyncExecutionRecordHoldSameThread();
    struct ExecutionRecordHoldExit {
        NCManager& nc;
        ~ExecutionRecordHoldExit() { nc.SyncExecutionRecordHoldSameThread(); }
    };
    void ServiceExecutionRecordsSameThread();
    void EndExecutionRecordRunSameThread(NCExecutionRecordWire::Status result, int alarm = 0);
    void MarkExecutionRecordWait(NCBlockDispatchId dispatch, bool waiting) noexcept;
    void CloseExecutionRecordBlock(std::size_t index, NCExecutionRecordWire::Status result,
        int alarm = 0, bool unqualified = false);


    // Stage NC-0.2J.1：Reset / Alarm / Epoch replacement and failed
    // terminal feedback share one fixed-size diagnostic interruption chain.
    NCLifecycleInterruptionBoundaryShadow m_lifecycleInterruptionShadow{};
    NCResetReleaseGate m_resetReleaseGate{};
    NCAlarmEmergencyStopBoundaryShadow m_alarmEmergencyStopShadow{};
    bool m_lifecycleInterruptionAlarmLatched = false;
    std::uint64_t m_lastHandledMappingIntegrityAlarmRequestCount = 0ULL;

    // The first program image is a boot image, not a replacement of an
    // already-running program.  Defer a retained SAFETY owner handoff until
    // the 250 us runtime publishes clean standstill evidence.
    bool m_bootProgramImageLoaded = false;
    bool m_programLoadStartBlocked = false;
    // Diagnostic strings below are static literals, never control inputs.
    const char* m_programLoadRejectDiagnostic = "NONE";
    const char* m_programLoadContextDiagnostic = "NONE";
    const char* m_startDiagnosticEvent = "NONE";
    const char* m_startDiagnosticFinish = "NONE";
    std::uint64_t m_startDiagnosticRequests = 0ULL;
    std::uint64_t m_startDiagnosticWaitScans = 0ULL;
    std::uint64_t m_startDiagnosticCancelled = 0ULL;
    bool m_bootSafetyHandoffPending = true;

    // Stage NC-0.2F：已追蹤 Motion Block 的 Wait Callback 採 Dual-Key
    // Guard；非 Motion Callback 維持 Legacy 行為。
    NCBlockCompletionBoundaryObserver m_blockCompletionBoundaryObserver{};
    NCBlockDispatchId m_waitingBlockDispatchId =
        NC_BLOCK_DISPATCH_ID_INVALID;

    // Stage NC-0.2G：M02 / M30 / Natural EOF 共用同一個 Cycle End Gate。
    NCProgramEndBoundary m_programEndBoundary{};
    bool m_programEndAlarmRaised = false;

    // NC-0.2J.5.3: Cycle Start publishes a fresh Execution Epoch before the
    // Program Run boundary is opened.  The 250 us Motion consumer must first
    // acknowledge that publication; otherwise the run-start safety sample
    // sees its own Epoch PENDING bit and rejects every start as START_DIRTY.
    // Keep the exact Epoch latched so a newer Reset/Stop/Fault publication
    // can only cancel this start, never accidentally authorize it.
    bool m_programRunStartPending = false;
    bool m_positioningDryRunRequested = false;
    bool m_positioningDryRun = false;
    enum class ProgramRunStartPhase : std::uint8_t
    {
        IDLE = 0,
        ALARM_ADMISSION,
        EPOCH_ACK,
        EDM94_RELEASE
    };
    ProgramRunStartPhase m_pendingProgramRunPhase =
        ProgramRunStartPhase::IDLE;
    MotionExecutionEpoch m_pendingProgramRunExecutionEpoch =
        MOTION_EXECUTION_EPOCH_INVALID;
    MotionOwnerLease m_pendingProgramRunOwnerLease{};
    NCOperationMode m_pendingProgramRunMode = NCOperationMode::EDIT;
    NCState m_pendingProgramRunOriginState = NCState::NOT_READY;
    NCProgramScope m_pendingProgramRunScope = NCProgramScope::NONE;
    NCProgramCacheGeneration m_pendingProgramRunCacheGeneration =
        NC_PROGRAM_CACHE_GENERATION_INVALID;
    std::uint32_t m_pendingProgramRunAlarmUpdateCount = 0U;
    std::uint64_t m_pendingProgramRunAlarmSafetyIntentState = 0ULL;
    std::uint64_t m_pendingProgramRunSafetyProvenanceGeneration = 0ULL;
    // FIX16: an explicit button may wait for its exact completed EDM94
    // retirement. This is not Motion authority and is never released as one.
    std::uint64_t m_pendingProgramRunEDM94Session = 0ULL;
    MotionExecutionEpoch m_pendingProgramRunEDM94Epoch = MOTION_EXECUTION_EPOCH_INVALID;
    MotionOwnerLease m_pendingProgramRunEDM94IdleLease{};
    MotionOwnerGeneration m_pendingProgramRunEDM94NoneGeneration = MOTION_OWNER_GENERATION_INVALID;

    // Stage NC-0.2K.6.2: GOTO publishes a replacement Epoch before the
    // 250 us consumer can acknowledge/drain it.  Keep that exact identity
    // separate from the legacy m_programChanged macro-flow flag so a later
    // Safety/Reset Epoch can never authorize a stale GOTO rebase.
    bool m_gotoQueueTailRebasePending = false;
    MotionExecutionEpoch m_pendingGotoQueueTailRebaseExecutionEpoch =
        MOTION_EXECUTION_EPOCH_INVALID;
    MotionOwnerLease m_pendingGotoQueueTailRebaseOwnerLease{};
    int m_pendingGotoQueueTailRebaseSourceLine = 0;

    struct NCGMBlockTransactionState
    {
        NCGMBlockTransactionSnapshot snapshot{};
        WaitConditionFunc gCallback = nullptr;
        WaitConditionFunc mCallback = nullptr;
        bool optionalStopAtDispatch = false;
    };

    NCAuxiliaryHandshake m_auxiliaryHandshake{};
    NCGMBlockTransactionState m_gmBlockTransaction{};
    NCGMBlockTransactionCounters m_gmBlockTransactionCounters{};
    std::uint64_t m_nextGMBlockTransactionSequence = 1ULL;

    NCPreDispatchBarrierSnapshot m_preDispatchBarrierSnapshot{};
    NCPreDispatchBarrierCounters m_preDispatchBarrierCounters{};
    std::uint64_t m_nextPreDispatchBarrierSequence = 1ULL;

    // Stage NC-0.2K.1: fixed-capacity, observation-only Prepared Block Queue.
    // It is deliberately separate from m_blockQueue and MotionCore queues.
    NCPreparedBlockQueueShadow m_preparedBlockQueueShadow{};

    // Stage NC-0.2K.2: one exact-head dual-path proof.  It remains a pure
    // observer; K.3 owns the separate, reversible value-source decision.
    NCPreparedHeadEquivalenceShadow
        m_preparedHeadEquivalenceShadow{};

    // Stage NC-0.2K.3.1: after one full K.2 lifecycle proof has qualified the
    // current session, an exact current head may supply the NCBlock value to
    // the unchanged handler path.  Ordinary no-P G00 additionally requires
    // the same-pass legacy drain proof.  Default enabled; setter above is the
    // immediate rollback switch for undispatched heads.
    NCPreparedHeadCutoverGate m_preparedHeadCutoverGate{};

    // Stage NC-0.2K.4: captures one immutable Prepared head before the legacy
    // resolver, then uses the unchanged K.2/K.3 result as its oracle.  This is
    // observation-only: it cannot bypass ResolveBlock or influence Runtime.
    NCPreparedHeadPreResolveAdmissionShadow
        m_preparedHeadPreResolveAdmissionShadow{};

    // Stage NC-0.2K.4.1: after one complete per-lane legacy proof, this
    // reversible gate may skip ResolveBlock only for PURE_MODAL_COPY or an
    // exact literal G00 P1 head.  It owns a separate lifecycle proof and
    // never fabricates a K.2/K.3/K.4 legacy comparison for bypassed tokens.
    NCPreparedHeadResolverBypassGate
        m_preparedHeadResolverBypassGate{};

    // Stage NC-0.2K.5: models the future ordinary no-P G00
    // BUFFERED + command-local EXACT_STOP admission contract.  It only reads
    // K.4.2 and lifecycle evidence; the accepted drain/ABORTING/callback path
    // remains the sole Runtime path in this stage.
    NCOrdinaryG00BufferedExactStopAdmissionShadow
        m_ordinaryG00AdmissionShadow{};

    // Stage NC-0.2K.6.3/K.7.1: independently binds each accepted ordinary G00
    // to one fixed-capacity terminal slot.  It never writes Motion, PC,
    // callback, Epoch, owner, or PDO state; K.7.1 makes successful registration
    // a mandatory post-submit proof for its controlled path.
    NCOrdinaryG00InflightTerminalRegistryShadow
        m_ordinaryG00InflightRegistryShadow{};

    // Stage NC-0.2K.7.3: captures the exact two active K.7.1 identities at a
    // PROGRAM Feed Hold edge and observes ACK, Resume and ordered terminals.
    // K.7.4 may consume its immutable proof, but this observer never acts.
    NCOrdinaryG00FeedHoldCohortShadow
        m_ordinaryG00FeedHoldCohortShadow{};

    // Stage NC-0.2K.7.4: consumes only the exact K.7.3 cohort proof at the
    // K.7.1 admission seam.  It prevents a third read-ahead G00 from joining
    // a Feed-Hold cohort before both captured members reach ordered terminal.
    // Failure selects the existing legacy drain path; Motion remains untouched.
    NCOrdinaryG00FeedHoldCohortCutoverGate
        m_ordinaryG00FeedHoldCohortCutoverGate{};

    // Stage NC-0.2K.7.5: observes two consecutive exact K.7.4 cohorts in one
    // Queue session and proves clean release-before-rearm, monotonic
    // generations and cross-generation Motion identity isolation.  Shadow
    // only; no admission or Motion result consumes this evidence.
    NCOrdinaryG00FeedHoldCohortRearmShadow
        m_ordinaryG00FeedHoldCohortRearmShadow{};

    // Stage NC-0.2K.7.6: consumes the exact K.7.5 second-generation proof at
    // the K.7.1 admission seam.  It waits until SECOND_RELEASED /
    // REARM_PROVEN and selects legacy drain on any cross-generation mismatch.
    // It owns no Motion storage and never writes Motion or PDO state.
    NCOrdinaryG00FeedHoldCohortRearmCutoverGate
        m_ordinaryG00FeedHoldCohortRearmCutoverGate{};

    // Stage NC-0.2K.7.7: the exact K.7.5/K.7.6 two-generation proof seeds
    // continuous same-session observation of later K.7.3/K.7.4 cohorts.
    // Observation only; no admission decision or Motion/PDO write.
    NCOrdinaryG00FeedHoldRollingRearmShadow
        m_ordinaryG00FeedHoldRollingRearmShadow{};

    // Stage NC-0.2K.7.8: consumes only K.7.7 generation-three-and-later
    // continuity at the K.7.1 ordinary G00 admission seam.  A bound rolling
    // generation waits for exact K.7.7/K.7.4/Registry release; mismatch keeps
    // the current Queue session on legacy drain.  No Motion/PDO write.
    NCOrdinaryG00FeedHoldRollingRearmCutoverGate
        m_ordinaryG00FeedHoldRollingRearmCutoverGate{};

    // Stage NC-0.2K.7.1: reversible, qualification-gated Runtime cutover.
    // It owns no Motion storage and cannot exceed two active registry entries.
    NCOrdinaryG00ReadAheadCutoverGate
        m_ordinaryG00ReadAheadCutoverGate{};

    // Stage NC-0.2I.1：只觀察 Single Block 正確完成點。
    NCSingleBlockBoundaryShadow m_singleBlockBoundaryShadow{};
    bool m_legacySingleBlockPausePending = false;
    NCPlcRuntimeFeedback::HoldCause m_ncPlcHoldCause = NCPlcRuntimeFeedback::HoldCause::None;
    std::int32_t m_ncPlcCompletedLine = 0;
    std::int32_t m_ncPlcCompletionSequence = 0;

    // Stage NC-0.2I.4：已通過 Shadow 驗證的 Boundary 正式接管
    // Program Single Block HOLD，並保留 Runtime Legacy 回退。
    NCSingleBlockHoldGate m_singleBlockHoldGate{};


    // NC-0.2J.5：區分 Feed Hold Request、Legacy HOLD 顯示與正式的
    // RT 連續 Settle Acknowledge。
    NCFeedHoldBoundaryShadowObserver m_feedHoldBoundaryShadow{};
    // NC-0.2L.2T_M00_FIX1: current PROGRAM Feed Hold lifetime only.
    // Retained FAILED diagnostics must not own a later M00/M01 HOLD.
    // Explicit cancellation clears this even when the observer is inactive.
    bool m_programFeedHoldLifetimeActive = false;
    MotionNCSettleRequestSequence m_feedHoldNCSettleRequestSequence =
        MOTION_NC_SETTLE_REQUEST_SEQUENCE_INVALID;

    // Stage NC-0.2J.5：Reset release is tied to one RT-owned settle/rebase
    // transaction.  Sequence zero is never a valid request.
    MotionNCSettleRequestSequence m_resetNCSettleRequestSequence =
        MOTION_NC_SETTLE_REQUEST_SEQUENCE_INVALID;

    // Stage NC-0.2K.6.2: one operator Reset owns one fresh SAFETY
    // generation request.  If a bounded Motion reservation defers the
    // handshake, subsequent 10 ms scans continue against this original
    // generation instead of minting another generation/Epoch.
    enum class ResetContinuationPhase : std::uint8_t
    {
        IDLE = 0,
        // A Reset received during an ordinary G00/G01 interpolation group
        // first lets the existing SAFETY-owned StopGroup trajectory decelerate
        // the physical axes.  No Reset PDO hold or Reset batch is published
        // until that trajectory has terminated.
        PRE_RESET_CONTROLLED_STOP,
        BUTTON_ADMISSION,
        OUTPUT_HOLD,
        PRE_DRAIN,
        AUTHORITY,
        EPOCH,
        BATCH,
        ALARM_CLEAR,
        CLEANUP,
        SETTLE,
        RELEASE_GATE,
        BLOCKED
    };

    ResetContinuationPhase m_resetContinuationPhase =
        ResetContinuationPhase::IDLE;
    MotionOwnerGeneration m_resetAuthorityEntryGeneration =
        MOTION_OWNER_GENERATION_INVALID;
    std::uint32_t m_resetAuthorityBaselineTicket = 0U;
    std::uint32_t m_resetAuthorityRequestTicket = 0U;
    std::uint64_t m_resetButtonCutoffProvenanceGeneration = 0ULL;
    std::uint64_t m_resetAuthorityProvenanceGeneration = 0ULL;
    bool m_resetSafetyOutputHoldActive = false;
    std::uint32_t m_resetAuthorityAlarmUpdateCount = 0U;
    std::uint64_t m_resetAuthorityAlarmSafetyIntentState = 0ULL;
    std::uint64_t m_resetAuthorityMappingAlarmRequestCount = 0ULL;
    std::uint64_t m_resetLifecycleInterruptionSequence = 0ULL;
    // NC-0.2K.7.1.1: a Reset pressed while an ordinary group is active opens
    // its lifecycle boundary before the smooth controlled-stop pre-phase.
    // Keep that exact old Epoch/AUTO/active-block identity across a deferred
    // button-admission retry so the later ABORTED active command and stale
    // read-ahead retirement remain provably owned by this operator Reset.
    bool m_resetLifecycleBoundaryPrearmedByControlledStop = false;
    MotionExecutionEpoch m_resetContinuationExecutionEpoch =
        MOTION_EXECUTION_EPOCH_INVALID;
    MotionNCResetExecutionState m_resetContinuationExecutionState{};

    // Stage NC-0.2I.3：PROGRAM Feed Hold 的 Cycle Start 在 ACK 前只
    // 先鎖存；ACK 成立後才允許真正恢復。保留 Runtime Legacy 回退開關。
    NCFeedHoldResumeGate m_feedHoldResumeGate{};
    enum class HoldResumeAdmissionKind : std::uint8_t
    {
        NONE = 0,
        CONTROLLED_SINGLE_BLOCK,
        PROGRAM_HOLD
    };
    HoldResumeAdmissionKind m_holdResumeAdmissionKind =
        HoldResumeAdmissionKind::NONE;
    std::uint32_t m_holdResumeAlarmUpdateCount = 0U;
    std::uint64_t m_holdResumeAlarmSafetyIntentState = 0ULL;
    bool m_holdResumeGateControlled = false;

    MotionFeedbackEvent m_lastMotionFeedback{};
    MotionFeedbackEvent m_deferredResetMotionFeedback{};
    bool m_deferredResetMotionFeedbackValid = false;
    MotionExecutionIdentity m_lastAcceptedMotionIdentity{};
    MotionExecutionIdentity m_lastStartedMotionIdentity{};
    MotionExecutionIdentity m_lastCompletedMotionIdentity{};
    MotionExecutionIdentity m_lastRejectedMotionIdentity{};
    MotionExecutionIdentity m_lastCancelledMotionIdentity{};
    MotionExecutionIdentity m_lastAbortedMotionIdentity{};
    MotionExecutionIdentity m_lastFaultedMotionIdentity{};

    MotionFeedbackSequence m_lastConsumedMotionFeedbackSequence =
        MOTION_FEEDBACK_SEQUENCE_INVALID;
    std::uint64_t m_motionFeedbackSequenceGapCount = 0ULL;

    std::uint64_t m_processedMotionFeedbackCount = 0ULL;
    std::uint64_t m_acceptedMotionFeedbackCount = 0ULL;
    std::uint64_t m_startedMotionFeedbackCount = 0ULL;
    std::uint64_t m_completedMotionFeedbackCount = 0ULL;
    std::uint64_t m_rejectedMotionFeedbackCount = 0ULL;
    std::uint64_t m_cancelledMotionFeedbackCount = 0ULL;
    std::uint64_t m_abortedMotionFeedbackCount = 0ULL;
    std::uint64_t m_faultedMotionFeedbackCount = 0ULL;

    // 🌟 新增：統一暫停旗標 (用來標記這行跑完後是否需要停下來)
    bool m_pauseAfterBlock = false;
    // 🌟 判斷這行單節是否為「真的會產生機台移動」的指令
    bool IsRealMotionBlock(const NCBlock& block);

    // Stage NC-0.2A：同一 Block 先 Commit 相容 Modal，再擷取 Motion 標籤。
    struct FixedTranslationTravelPolicy
    {
        double minimum[3] = {}, maximum[3] = {};
        bool enabled[3] = {}, homed = false;
        // BASE70: rotary interpretation and rotary/Z profiles cannot drift after freeze.
        double rotaryModulo = 0.0, maximumVelocity = 0.0;
        double accelerationTime = 0.0, decelerationTime = 0.0;
        double stopDecelerationTime = 0.0;
        bool positionalRotary = false, shortestPath = false;
    };
    std::array<FixedTranslationTravelPolicy, 8U> m_fixedTranslationTravel{};
    std::uint64_t m_fixedTranslationTravelGeneration = 0ULL;
    bool IsFixedTranslationTravelCurrentSameThread(bool ignoreLegacyAxisTimes=false) const noexcept;
    bool ValidateHelixPositionRowSameThread(const NCBlock& block, int pc, int line);
    bool RejectHelixPositionSameThread(int alarm, int line = 0);
    bool PrepareHelixPositionSameThread(const NCBlock& block);
    WaitConditionFunc StartHelixPositionSameThread(const NCBlock& block);
    static bool WaitHelixPositionCallback(NCManager* nc);
    void CaptureFixedTranslationTravelSameThread();
    MotionExecutionIdentity m_helixPositionIdentity{};
    NCBlockDispatchId m_helixPositionDispatch = NC_BLOCK_DISPATCH_ID_INVALID;
    bool PrepareFixedTranslationMotionSameThread(const NCBlock& block, int gCode);
    bool IsEDMPathXYZTranslationBlockAllowedSameThread(const NCBlock& block,
        const NCTranslationSnapshot& source, std::uint32_t presentMask);
    bool PrepareG53NativeHandoffSameThread();
    bool PreparePositioningHandoffSameThread(int profileCode);
    bool IsFixedTranslationBlockAllowedSameThread(const NCBlock& block);
    bool RequiresFixedTranslationSelectionTransitionSameThread(const NCBlock& block) const;
    bool TransitionFixedTranslationSelectionSameThread(const NCBlock& block);
    void RetireFixedTranslationSameThread() noexcept;
    void CapturePendingCommandState(int sourcePC);
    WaitConditionFunc DispatchSingleGCode(
        const NCBlock& sourceBlock,
        int gCode);

    void BeginGMBlockTransaction(
        WaitConditionFunc gCallback,
        WaitConditionFunc mCallback,
        NCGMBlockPostAction postAction,
        int sourcePC,
        int sourceLineNumber,
        NCBlockDispatchId dispatchId,
        int mCode,
        int pValue,
        int repeatCount,
        bool fromMainProgram) noexcept;
    bool EvaluateGMBlockTransaction() noexcept;
    bool FinalizeGMBlockTransaction();
    void CancelGMBlockTransaction(bool superseded) noexcept;
    std::uint64_t AllocateGMBlockTransactionSequence() noexcept;

    void ObservePreDispatchBarrier(
        NCPreDispatchBarrierKind kind,
        int sourcePC,
        int sourceLineNumber,
        int mCode,
        std::uint64_t commandQueueDepth,
        bool groupStandstill) noexcept;
    void ClearPreDispatchBarrier() noexcept;

    NCPreparedSourceIdentity
        BuildPreparedBlockSourceIdentity() const noexcept;
    NCPreparedModalSnapshot
        BuildPreparedBlockModalSnapshot() const noexcept;
    NCPreparedRuntimeProof
        BuildPreparedBlockRuntimeProof() const noexcept;
    NCPreparedInvalidationReason
        GetPreparedBlockInactiveReason() const noexcept;
    void ObservePreparedBlockQueueShadow(bool allowPlanning) noexcept;
    void ObservePathCoreAcceptedReadAheadInput(
        const NCOrdinaryG00InflightRegistrationProof& proof,
        const NCPreparedHeadCutoverContext& context) noexcept;
    NCPreparedHeadCutoverContext CapturePreparedHeadBeforeResolve(
        int sourcePC,
        int sourceLineNumber) const noexcept;
    bool ObservePreparedHeadEquivalenceResolved(
        int sourcePC,
        int sourceLineNumber,
        const NCParsedBlock& parsedBlock,
        const NCBlock& legacyBlock,
        bool legacyDrainRequired,
        NCPreparedHeadCutoverContext& cutoverContext) noexcept;
    void ObservePreparedHeadEquivalenceResolveFailure(
        const NCPreparedHeadCutoverContext& cutoverContext) noexcept;
    void ObservePreparedHeadEquivalenceUpstreamProof(
        const NCPreparedRuntimeProof& proof) noexcept;
    bool BindPreparedHeadEquivalenceDispatch(
        NCBlockDispatchId dispatchId,
        const NCProgramCommitSnapshot& dispatchTarget) noexcept;
    void CompletePreparedHeadEquivalence(
        NCBlockDispatchId dispatchId,
        const NCProgramCommitSnapshot& commitTarget,
        bool commitSucceeded) noexcept;
    void FailPreparedHeadEquivalenceRuntime(
        NCBlockDispatchId dispatchId) noexcept;

    static NCSingleBlockCandidateKind ClassifySingleBlockCandidate(
        const NCBlock& block) noexcept;
    void ArmSingleBlockShadow(
        NCSingleBlockCandidateKind candidateKind,
        NCBlockDispatchId dispatchId,
        const NCProgramCommitSnapshot& target,
        int sourceLineNumber) noexcept;
    void EvaluateSingleBlockShadow(bool callbackComplete) noexcept;
    void ObserveSingleBlockHoldGate() noexcept;
    bool ApplyControlledSingleBlockHold() noexcept;
    bool ApplyControlledSingleBlockResume() noexcept;
    void ObserveLegacySingleBlockHold() noexcept;
    void CancelSingleBlockShadow(bool superseded) noexcept;


    NCFeedHoldBoundarySample BuildFeedHoldBoundarySample() const noexcept;
    void BeginFeedHoldBoundaryShadow(NCFeedHoldSource source) noexcept;
    void ObserveFeedHoldBoundaryShadow() noexcept;
    void ObserveFeedHoldLegacyHoldShadow() noexcept;
    void ObserveFeedHoldResumeRequestedShadow() noexcept;
    void ObserveFeedHoldResumeAppliedShadow() noexcept;
    void CancelFeedHoldBoundaryShadow(bool superseded) noexcept;
    void BeginOrdinaryG00FeedHoldCohortShadow() noexcept;
    void ObserveOrdinaryG00FeedHoldCohortBoundary() noexcept;
    void ObserveOrdinaryG00FeedHoldCohortCutover() noexcept;

    bool IsProgramFeedHoldResumeCandidate() const noexcept;
    bool ApplyProgramHoldResume(bool gateControlled) noexcept;
    bool ProcessFeedHoldResumeGate() noexcept;
    bool ArmHoldResumeAlarmAdmission(
        HoldResumeAdmissionKind kind) noexcept;
    void ClearHoldResumeAlarmAdmission(
        HoldResumeAdmissionKind kind) noexcept;

    NCLifecycleInterruptionSample
        BuildLifecycleInterruptionSample() const noexcept;
    void BeginLifecycleInterruptionShadow(
        NCLifecycleInterruptionCause cause,
        bool expectsEpochChange,
        bool preserveCompletedEDM94 = false,
        bool carryBranchRecipe = false) noexcept;
    void RecordLifecycleInterruptionEpochPublished(
        MotionExecutionEpoch executionEpoch) noexcept;
    void ObserveLifecycleInterruptionShadow() noexcept;
    NCAlarmEmergencyStopSample
        BuildAlarmEmergencyStopSample() const noexcept;
    void BeginAlarmEmergencyStopShadow() noexcept;
    void ObserveAlarmEmergencyStopShadow() noexcept;
    static bool IsLifecycleFailureFeedback(
        MotionFeedbackType type) noexcept;
    static NCLifecycleInterruptionCause
        LifecycleInterruptionCauseFromFeedback(
            MotionFeedbackType type) noexcept;

    // Stage NC-0.2C：Parsed Program Cache / Program Commit Boundary。
    NCProgramCache& GetBaseProgramCache() noexcept;
    const NCProgramCache& GetBaseProgramCache() const noexcept;

    int GetBasePCValue() const noexcept;
    int& GetBaseCommittedPC() noexcept;
    int GetBaseCommittedPCValue() const noexcept;
    NCProgramScope GetBaseProgramScope() const noexcept;

    bool TryGetCurrentJumpTarget(
        int sequenceNumber,
        int& targetPC) const;

    NCProgramCommitSnapshot MakeCurrentProgramCommitTarget(
        int sourcePC) const noexcept;
    bool CommitProgramBlock(
        const NCProgramCommitSnapshot& target,
        NCProgramCommitSnapshot& committedSnapshot) noexcept;
    void BindProgramBlockMotionCapture(
        NCBlockDispatchId dispatchId,
        const MotionProgramBlockCapture& capture) noexcept;

    void BindCompletionWaitBoundary(
        NCBlockDispatchId dispatchId,
        WaitConditionFunc callback) noexcept;
    bool ApplyCompletionWaitBoundaryGuard(bool legacyReady) noexcept;
    void ClearCompletionWaitBoundary(bool superseded) noexcept;

    NCProgramEndGateSample BuildProgramEndGateSample() const noexcept;
    bool BeginProgramRunBoundary(MotionExecutionEpoch executionEpoch) noexcept;
    bool IsPendingProgramRunStartIdentityCurrent() const noexcept;
    void ReleasePendingProgramRunMotionOwner() noexcept;
    void ClearPendingProgramRunStart(bool cancelled) noexcept;
    bool ProcessPendingProgramRunStart() noexcept;
    bool ArmPendingGotoQueueTailRebase(
        MotionExecutionEpoch executionEpoch,
        int sourceLineNumber) noexcept;
    bool IsPendingGotoQueueTailRebaseIdentityCurrent() const noexcept;
    void ClearPendingGotoQueueTailRebase() noexcept;
    bool RequestProgramEnd(
        NCProgramEndCause cause,
        int sourcePC,
        int sourceLineNumber,
        NCBlockDispatchId markerDispatchId) noexcept;
    void ProcessProgramEndBoundary();
    void FinalizeProgramEnd();
    void CancelProgramEndBoundary() noexcept;

    void ResetActiveProgramCommitBoundary() noexcept;
    void ResetAllProgramCommitBoundaries() noexcept;
    NCProgramFrameId AllocateMacroFrameId() noexcept;
    bool EnterMacroSameThread(const std::string& filename, const NCBlock* grooveCall);
    bool CheckGrooveRowSameThread(const NCBlock& block, int pc, int line);
public:
    uint32_t NC_RunCount;//NC執行迴圈數
    uint32_t API_RunCount;//API執行迴圈數
    MotionCore& m_motion;

    // =========================================================
    // G81 HOME Manager
    //
    // NCManager 擁有一個 HomingManager。
    //
    // HomingManager：
    //     負責 G81 HOME 流程 / 狀態機 / 多軸排程。
    //
    // MotionCore：
    //     仍負責真正的軸運動。
    //
    // 這裡直接使用 m_motion 建立，
    // 所以不需要另外 new / delete。
    // =========================================================

    HomingManager Homing{ m_motion };

    NCOperationMode m_mode = NCOperationMode::MANUAL;
    std::atomic<NCState> m_state{ NCState::NOT_READY };
    EDMState m_edmState = EDMState::NOT_READY;


    // =========================================================
// External Machine Ready Interlock
// =========================================================
    bool m_externalReadyInterlock = false;

    bool Close_System_Com_flag = 0;//關閉核心命令

    // 🌟 新增：主程式與副程式追蹤變數
    std::string m_mainProgramName = "";
    std::string m_macroProgramName = "";
    int m_macroProgramPC = -1; // -1 代表目前沒有在執行副程式


  // ==========================================
    // 🌟 新增：多層副程式 (Macro) 執行框架結構
    // ==========================================
    struct MacroFrame {
        std::string programName;            // 這層副程式的檔名 (例如 O1234.nc)
        const NCProgramCache* program = nullptr; // 指向穩定的 Parsed Macro Cache
        NCProgramFrameId frameId = NC_PROGRAM_FRAME_ID_INVALID;
        int currentPC = 0;                  // 下一個要 Dispatch 的 PC
        int committedPC = -1;               // 最近完成 Program Commit 的 PC
        int returnPC = 0;                   // M99 返回上一層的 PC
        int repeatCount = 1;
        NCBlock grooveCall{};
        bool grooveG65 = false;
        bool grooveIssued = false;
    };

    // 🌟 這是解決錯誤的關鍵：用來儲存最多 8 層的副程式堆疊
    // (請把舊的 m_macroMemory 和 m_returnStack 刪掉，換成這個)
    std::vector<MacroFrame> m_macroStack;

    bool m_programChanged = false;          // 🌟 標記是否發生了程式跳轉 (M98/M99)

    // Stage NC-0.2C：主程式只在 LoadProgram 時 Parse 一次。
    NCProgramCache m_programCache;
    int m_programPC = 0;                  // 下一個要 Dispatch 的 PC
    int m_programCommittedPC = -1;        // 最近完成 Program Commit 的 PC

    // 同一主程式執行期間，Macro 第一次載入後共用 Parsed Cache。
    // Reset / 載入新主程式會清除，避免編輯後沿用舊內容。
    std::map<std::string, NCProgramCache> m_macroProgramCaches;

    // NC 指令緩衝區
    std::queue<NCBlock> m_blockQueue;

    // 內部執行功能
    void ExecuteBlock(
        const NCBlock& block,
        int sourcePC,
        int sourceLineNumber,
        NCBlockDispatchId dispatchId);

    // Valid only while ExecuteBlock is synchronously dispatching one block.
    // G00 consumes a K.7.1 authorization through the public one-shot API.
    NCBlockDispatchId m_currentExecutingBlockDispatchId =
        NC_BLOCK_DISPATCH_ID_INVALID;

    // 🌟 替換：捨棄 Enum，改用統一的檢查回呼函式
    WaitConditionFunc m_waitCallback = nullptr;

    struct G80NCSession {
        NCProgramFrameId grooveFrameId=NC_PROGRAM_FRAME_ID_INVALID;
        int directGCode=0;
        int hmiMeasurementCode=0;
        bool hmiWorkAngleSaved=false;
        std::uint8_t hmiMeasurementPlane=0U;
        NCG80::Program program{};
        G80::Request request{};
        G80::Feedback feedback{};
        G80Measure::Result measureResult{};
        G80MeasurementTableEdit measureEdit{};
        G80::Point6 meanWCS{},endpoint{};
        G80::Point6 sparkOriginPose{},sparkOriginValue{};
        G213::Status sparkStatus{};
        std::uint64_t sparkIntentSequence=0ULL;
        unsigned sparkOriginMask=0U;
        bool sparkFinishReleased=false,sparkFinishRequested=false,sparkSaveRequested=false,sparkManualNeutral=false;
        NCTranslationSnapshot frame{},measurementFrame{},originCandidate{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
        std::uint64_t run=0ULL,cache=0ULL,session=0ULL,lastPublishedTick=0ULL;
        int sourcePC=-1,sourceLine=0,approachPC=-1;
        std::uint32_t machineMask=0U,ncFault=0U,runtimeFault=0U,alarmCode=0U,reportSource=0U,simScenario=0U;
        std::uint64_t inputSequence=0ULL;
        double simProjectedDistance=0.0,simPlaneDistance=0.0;
        double voltage=0.0;
        // EDM278: NC-only diagnostics; no authority, motion or public result layout.
        std::uint32_t diagnosticEvents=0U,lastDiagnosticSlowCount=0U,plcDiagnosticEvents=0U;
        G80::Phase lastDiagnosticPhase=G80::Phase::Idle;
        unsigned plcDiagnosticState=0U;
        bool diagnosticInitialized=false,lastDiagnosticHeld=false,junctionLogged=false;
        bool plcDiagnosticInitialized=false,plcDiagnosticHeld=false,plcTerminalLogged=false;
        char cancelReason[48]{};
        bool staged=false,active=false,submitted=false,compound=false,claimed=false;
        bool endpointCommitted=false,originPrepared=false,originCommitted=false,success=false;
    } m_g80{};
    std::uint64_t m_g80NextSession=1ULL,m_g80Publication=0ULL;
    struct HmiMeasureAdmissionFailure {
        std::uint64_t cache=0ULL, run=0ULL;
        int code=0;
        std::uint32_t alarm=0U;
    } m_hmiMeasureAdmissionFailure{};
    HmiMeasure::Admission m_hmiMeasureAdmission{};

    int m_simulatedTicks = 0; // (測試用) 模擬馬達跑了多久
    double m_G04_TimeMs = 0.0;
    G04TimerState m_g04Timer{};


    // 🌟 MDI 專屬變數
    NCProgramCache m_mdiProgramCache;
    int m_mdiPC = 0;
    int m_mdiCommittedPC = -1;

    // 🌟 MANUAL (輕量自動) 專屬變數
    NCProgramCache m_manualProgramCache;
    int m_manualPC = 0;
    int m_manualCommittedPC = -1;
    bool m_manualAutoRunning = false;

    NCProgramCommitSnapshot m_lastProgramCommit{};
    NCProgramCommitSequence m_nextProgramCommitSequence = 1ULL;
    NCProgramFrameId m_nextMacroFrameId = 1ULL;

    // 動態獲取目前模式的 Base Dispatch PC。
    int& GetBasePC();

    bool LoadDynamicCode(const std::string& content, const HmiMeasure::Request* measurement = nullptr);

    // 🌟 新增：提供給 HMI 狀態廣播用的動態指標
    int GetActivePC() {
        return GetBasePC();
    }

    EDMState GetMachineEDMState();
    // 取得已經存好的狀態變數
    EDMState GetCurrentEDMState() const { return m_edmState; }


    // 🌟 集中更新所有 $ 變數 (供 G00, G01, G92, Reset 結束時即時呼叫)
    void UpdateSystemVariables();
    void UpdateMacroProcessValuesSameThread(const EDMGapInput::Snapshot& gap);
    void PublishCompletedMacroReceiptSameThread();

    int UpdateSystemVariables_initialize_flag = 0;

    // 🌟 G66 模態巨集專用狀態
    bool m_isG66Active = false; // G66 開關
    int m_g66P = 0;             // 記住呼叫的副程式名稱 (P)
    int m_g66L = 1;             // 記住重複次數 (L)
    NCBlock m_g66Block;         // 記住 G66 當下夾帶的所有變數 (A, B, C...)

private:
    struct HmiManualMotionRun
    {
        NCProgramCacheGeneration cache = NC_PROGRAM_CACHE_GENERATION_INVALID;
        NCProgramRunId run = NC_PROGRAM_RUN_ID_INVALID;
        NCProgramRunId completedRun = NC_PROGRAM_RUN_ID_INVALID;
        std::uint64_t coordinateRevision = 0ULL;
        bool startConsumed = false;
    } m_hmiManualMotion{};
    bool IsHmiManualMotionImageSameThread(std::uint64_t generation) const noexcept;
    bool IsHmiManualMotionStartContextCurrentSameThread() const noexcept;
    bool LoadDynamicCodeSameThread(const std::string& content,
        const HmiMeasure::Request* measurement, bool hmiManualMotion);
    void CycleStartSameThread(bool hmiMeasure, std::uint64_t hmiManualGeneration = 0ULL);
    // EDM289: startup-loaded parameters and NC-owned committed spindle session.
    RotarySpindleFile::Settings m_rotarySpindleParameters{};
    RotarySpindleFile::Error m_rotarySpindleParameterError{};
    RotarySpindleFile::LoadStatus m_rotarySpindleParameterStatus=RotarySpindleFile::LoadStatus::Invalid;
    struct RotarySpindleNCState {
        NCSpindleDispatch::Broker broker{};
        NCSpindleDispatch::Authority authority{};
        NCSpindleDispatch::Config config{};
        NCSpindleDispatch::Row stagedRow{};
        std::array<std::uint64_t,3> submitted{};
        std::uint64_t lifecycleSequence=0ULL,waitSequence=0ULL,diagnosticLastMs=0ULL;
        std::uint64_t plcFeedbackTick=0ULL;
        std::uint64_t telemetryTick=0ULL,telemetryTickMs=0ULL,telemetryClockMs=0ULL,telemetryScope=0ULL;
        bool telemetryClaim=false;
        int firstEDMPC=-1;
        bool concurrentEDM=false; // Exact physical EDM program sharing disjoint spindle axes.
        bool concurrentXYZ=false; // EDM295: literal XYZ G01 shares only disjoint axes.
        std::uint64_t edmResumeSession=0ULL,edmResumeHold=0ULL,edmResumeStart=0ULL;
        bool edmResumeIssued=false;
        bool combinedResumeCommitInProgress=false; // Only the combined service may enter generic XYZ resume.
        unsigned waitSpindle=0U,progressLogCount=0U;
        unsigned plcActiveMask=0U,plcLogCount=0U;
        bool firstFaultLogged=false; // Observation only; reset once per accepted run.
        bool active=false,rtBegun=false,waitActive=false,waitComplete=false,servicing=false,resumeReadyPending=false;
    } m_rotarySpindle{};
    std::uint64_t m_rotarySpindleParameterGeneration=0ULL;
    bool BuildRotarySpindleRuntimeSameThread(NCSpindleDispatch::Config&,RotarySpindleFile::Error&) noexcept;
    bool IsRotarySpindleScopeCurrentSameThread() noexcept;
    bool PublishRotarySpindleRequestsSameThread() noexcept;
    void PublishRotarySpindlePLCActiveSameThread(unsigned,const char*) noexcept;
    void SyncRotarySpindlePLCFeedbackSameThread(const MotionRotarySpindleFeedback&) noexcept;
    void RejectRotarySpindleSameThread(const char*,int,int=0) noexcept;
    // TUNE01: one callback-owned diagnostic cycle; no live gain changes.
    std::shared_ptr<PositionAutoTuneNCState> m_positionAutoTune;
    void InitializePositionAutoTuneSameThread() noexcept;
    bool ValidatePositionAutoTuneBlockSameThread(const NCBlock&, int, int) noexcept;
    WaitConditionFunc StartPositionAutoTuneSameThread(const NCBlock&);
    void ServicePositionAutoTuneSameThread() noexcept;
    bool AdmitPositionAutoTuneResetSameThread() noexcept;
    bool ConsumePositionAutoTuneResetBypassSameThread() noexcept;
    bool CompletePositionAutoTuneSameThread() noexcept;
    void AbortPositionAutoTuneSameThread(const char* reason, bool raiseAlarm) noexcept;
    void PublishPositionAutoTuneSameThread() noexcept;
    static bool WaitPositionAutoTuneCallback(NCManager*) noexcept;

    // NC-0.2L.1A2 through L.2A: HMI remains scalar-only. NCManager is
    // heap-owned, so these fixed tail members do not consume RT thread stack.
    NCPathCoreInputHandoffCompactShadow
        m_pathCoreInputHandoffCompactShadow{};

    // NC-0.2L.2A: last two accepted K.7 handoff identities. History-only;
    // never consulted by a Runtime, Gate, PC, Alarm or Motion decision.
    NCPathCoreInputContractShadow m_pathCoreInputContractShadow{};

    // NC-0.2L.2D: last two accepted ordinary G00 committed commanded
    // endpoint-pair observations. Heap-resident, same-thread and history-only.
    NCPathCoreCommittedGeometryShadow m_pathCoreCommittedGeometryShadow{};

    // NC-0.2L.2E: immediate L.2D endpoint seam and opaque queue-tail seal.
    // Fixed heap-resident history only; never consulted by control decisions.
    NCPathCoreCommittedGeometryLinkShadow
        m_pathCoreCommittedGeometryLinkShadow{};

    // NC-0.2L.2F: current committed endpoint segment formed only from a
    // proven L.2E link. Fixed heap-resident history; no control consumer.
    NCPathCoreLinkedCommittedSegmentShadow
        m_pathCoreLinkedCommittedSegmentShadow{};

    // NC-0.2L.2G: immediate continuity relation between the newest two
    // formed L.2F segments. Compact fixed history; no control consumer.
    NCPathCoreLinkedCommittedSegmentPairShadow
        m_pathCoreLinkedCommittedSegmentPairShadow{};

    // NC-0.2L.2H: scalar run summary formed only from directly overlapping
    // proven L.2G pairs. No endpoint arrays, traversal or control consumer.
    NCPathCoreLinkedCommittedSegmentRunShadow
        m_pathCoreLinkedCommittedSegmentRunShadow{};

    // NC-0.2L.2I: commanded head/tail endpoint boundary of the newest
    // proven L.2H run. No intermediate segment history or control consumer.
    NCPathCoreLinkedCommittedSegmentRunBoundaryShadow
        m_pathCoreLinkedCommittedSegmentRunBoundaryShadow{};

    // NC-0.2L.2J: component-wise net displacement from the proven L.2I
    // run head to current tail. No endpoint list, traversal or control use.
    NCPathCoreLinkedCommittedSegmentRunDisplacementShadow
        m_pathCoreLinkedCommittedSegmentRunDisplacementShadow{};

    // NC-0.2L.2K: scalar endpoint-open / returned-axis classification of
    // the proven L.2J run displacement. No geometry array or control use.
    NCPathCoreLinkedCommittedSegmentRunClosureShadow
        m_pathCoreLinkedCommittedSegmentRunClosureShadow{};

    // NC-0.2L.2L: immediate scalar transition between adjacent proven
    // L.2K closure states. No geometry, traversal or control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionShadow{};

    // NC-0.2L.2M: bounded scalar coverage of directly adjacent proven
    // L.2L transition events. No event order, geometry or control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow{};

    // NC-0.2L.2N: scalar qualification of which endpoint states and direct
    // return/reopen transitions L.2M has covered. No event order or geometry.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow{};

    // NC-0.2L.2O: direct scalar qualification changes inside one proven
    // coverage interval. Fixed heap-resident history; no control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow{};

    // NC-0.2L.2P: direct pair relations across overlapping L.2O scalar
    // projections. Fixed heap-resident history; no control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow{};

    // NC-0.2L.2Q: retained scalar overlap continuity across adjacent L.2P
    // pairs. Fixed heap-resident history; no control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow{};

    // NC-0.2L.2R: counts only consecutive proven L.2Q certificates.
    // Fixed heap-resident history; no control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow{};

    // NC-0.2L.2S: retains head/latest references only after observing
    // the actual R run head. Fixed heap history; no control consumer.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow{};

    // NC-0.2L.2T: direct S certificate availability changes only.
    // Fixed heap history; unavailable does not mean run completion.
    NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow
        m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow{};

    // NC-0.2L.2U: joins adjacent T certificates on shared identity/state.
    // Two scalar heap records; no same-run restoration or control claim.
    NCPathCoreBoundaryAvailabilityTransitionPairShadow
        m_pathCoreBoundaryAvailabilityTransitionPairShadow{};

    // NC-0.2L.2V: counts only directly bound U certificates in a local run.
    // Two fixed scalar heap records; no segment count or execution claim.
    NCPathCoreBoundaryAvailabilityTransitionPairRunShadow
        m_pathCoreBoundaryAvailabilityTransitionPairRunShadow{};

    // NC-0.2L.2W: summarizes eight U patterns only after observing V head.
    // Fixed scalar heap history; missing prefix and event order stay unknown.
    NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow
        m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow{};

    // NC-0.2L.2X: compares two adjacent proven W coverage summaries.
    // Fixed scalar heap history; interruption never implies pattern loss.
    NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow
        m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow{};

    // NC-0.2L.2Y: joins two directly adjacent proven X transitions.
    // Fixed scalar heap history; no event list or continuity through gaps.
    NCPathCoreRunCoverageTransitionPairShadow
        m_pathCoreRunCoverageTransitionPairShadow{};

    // NC-0.2L.2Z: counts a local suffix of directly linked Y certificates.
    // Fixed scalar heap history; a gap clears the count and starts no bridge.
    NCPathCoreRunCoverageTransitionPairRunShadow
        m_pathCoreRunCoverageTransitionPairRunShadow{};

    // NC-0.2L.2AA: pins first-Y coverage only at an observed Z START.
    // Missing the head leaves this scalar boundary unproven until a new START.
    NCPathCoreRunCoverageBoundaryShadow
        m_pathCoreRunCoverageBoundaryShadow{};

    // NC-0.2L.2AB: classifies directly adjacent AA certificate availability.
    // Invalid or missing proof creates no transition and controls no motion.
    NCPathCoreRunCoverageBoundaryAvailabilityShadow
        m_pathCoreRunCoverageBoundaryAvailabilityShadow{};

    // NC-0.2L.2AC: one compatible pair of adjacent AB availability transitions.
    // Missing or invalid proof yields no pair and controls no motion.
    NCPathCoreRunCoverageBoundaryAvailabilityPairShadow
        m_pathCoreRunCoverageBoundaryAvailabilityPairShadow{};

    // NC-0.2L.2AD: counts only consecutive overlapping AC certificates here.
    // Any proof interruption ends the local count; no motion interval is inferred.
    NCPathCoreRunCoverageBoundaryAvailabilityPairRunShadow
        m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow{};

    // NC-0.2L.2AE: terminal current-source coherence and explicit local proof scope.
    // Fixed small heap history only; no control consumer or new run accumulator.
    NCPathCoreCurrentProofScopeShadow m_pathCoreCurrentProofScopeShadow{};

    // NC-0.2L.2AF: compact identity for the currently rebound AE proof frontier.
    // No path admission, queue ownership, geometry capture or motion consumer.
    NCPathCoreProofFrontierShadow m_pathCoreProofFrontierShadow{};
    // L.2AI: one last-sampled read workspace; no history/publication or control use.
    NCPathCoreFrontierReadProbe m_pathCoreFrontierReadProbe{};

    // NC-0.2L.2AK: last CALL receipt only, not a retained frontier/certificate.
    // This private diagnostic never drives control and is not HMI/SHM data.
    enum class PathCoreSampleReadbackDisposition : std::uint8_t
    {
        NOT_CALLED = 0U,
        READ_REJECTED_EMPTY_OUTPUT = 1U,
        READ_BOUNDARY_AVAILABLE = 2U,
        READ_BOUNDARY_UNAVAILABLE = 3U,
        READBACK_CONTRACT_MISMATCH = 4U
    };
    static_assert(sizeof(PathCoreSampleReadbackDisposition) == 1U,
        "AK readback disposition is one byte.");
    NCPathCoreSampleReadResult m_pathCoreSampleReadbackResult{};
    PathCoreSampleReadbackDisposition m_pathCoreSampleReadbackDisposition =
        PathCoreSampleReadbackDisposition::NOT_CALLED;
    // NC-0.2L.2AP / Declared Path Core Member Storage Budget Guard.
    // Audit the ACTUAL member declarations, not only their named record types.
    // An array, pointer/reference or same-sized substitute is not the approved
    // in-object owner. This block has no data, constructor or runtime work.
    // The 34-member inventory totals 9769 sizeof-bytes (9760 owners/workspace
    // plus 9 diagnostic bytes). Inter-member/NCManager padding, other members,
    // allocator metadata, external allocations and call-chain stack are NOT
    // included; this is NOT sizeof(NCManager) or process/RTSS memory usage.
    // New members MUST be added to this reviewed inventory explicitly: C++14
    // has no automatic enumeration of future class members. Equal size/traits
    // do not prove no allocation, a history capacity, or safe observer copying.
    // Keep existing ownership/lifetime/source-proof rules and header guards.
    // A failed assertion requires a storage-contract review, NOT an automatic
    // increase of this budget. Existing early bounded geometry is preserved.
#define NC_PATH_CORE_AP_MEMBER_CHECK(member, expected, bytes, alignment) \
    static_assert(std::is_same<decltype(member), expected>::value, \
        "AP member type changed: " #member); \
    static_assert(sizeof(member) == bytes && alignof(decltype(member)) == alignment, \
        "AP member storage changed: " #member); \
    static_assert(std::is_trivially_copyable<decltype(member)>::value && \
        std::is_trivially_destructible<decltype(member)>::value, \
        "AP member lifetime traits changed: " #member)
#define NC_PATH_CORE_AP_NONCOPYABLE_MEMBER_CHECK(member, expected, bytes, alignment) \
    static_assert(std::is_same<decltype(member), expected>::value, \
        "AP member type changed: " #member); \
    static_assert(sizeof(member) == bytes && alignof(decltype(member)) == alignment, \
        "AP member storage changed: " #member); \
    static_assert(std::is_trivially_destructible<decltype(member)>::value && \
        !std::is_copy_constructible<decltype(member)>::value && \
        !std::is_copy_assignable<decltype(member)>::value && \
        !std::is_move_constructible<decltype(member)>::value && \
        !std::is_move_assignable<decltype(member)>::value, \
        "AP noncopyable member lifetime contract changed: " #member)

    static_assert(sizeof(void*) == 8U, "AP member budget requires the x64 target.");
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreInputHandoffCompactShadow,
        NCPathCoreInputHandoffCompactShadow, 8U, 4U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreInputContractShadow,
        NCPathCoreInputContractShadow, 120U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreCommittedGeometryShadow,
        NCPathCoreCommittedGeometryShadow, 504U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreCommittedGeometryLinkShadow,
        NCPathCoreCommittedGeometryLinkShadow, 224U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentShadow,
        NCPathCoreLinkedCommittedSegmentShadow, 448U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentPairShadow,
        NCPathCoreLinkedCommittedSegmentPairShadow, 288U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunShadow,
        NCPathCoreLinkedCommittedSegmentRunShadow, 280U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunBoundaryShadow,
        NCPathCoreLinkedCommittedSegmentRunBoundaryShadow, 592U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunDisplacementShadow,
        NCPathCoreLinkedCommittedSegmentRunDisplacementShadow, 464U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureShadow, 368U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionShadow, 400U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow, 488U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow, 576U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow, 320U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow, 320U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow, 192U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow, 240U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow, 320U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow,
        NCPathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow, 80U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreBoundaryAvailabilityTransitionPairShadow,
        NCPathCoreBoundaryAvailabilityTransitionPairShadow, 112U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreBoundaryAvailabilityTransitionPairRunShadow,
        NCPathCoreBoundaryAvailabilityTransitionPairRunShadow, 176U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow,
        NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow, 208U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow,
        NCPathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow, 240U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageTransitionPairShadow,
        NCPathCoreRunCoverageTransitionPairShadow, 256U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageTransitionPairRunShadow,
        NCPathCoreRunCoverageTransitionPairRunShadow, 320U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageBoundaryShadow,
        NCPathCoreRunCoverageBoundaryShadow, 352U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageBoundaryAvailabilityShadow,
        NCPathCoreRunCoverageBoundaryAvailabilityShadow, 400U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageBoundaryAvailabilityPairShadow,
        NCPathCoreRunCoverageBoundaryAvailabilityPairShadow, 448U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow,
        NCPathCoreRunCoverageBoundaryAvailabilityPairRunShadow, 512U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreCurrentProofScopeShadow,
        NCPathCoreCurrentProofScopeShadow, 208U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreProofFrontierShadow,
        NCPathCoreProofFrontierShadow, 176U, 8U);
    NC_PATH_CORE_AP_NONCOPYABLE_MEMBER_CHECK(m_pathCoreFrontierReadProbe,
        NCPathCoreFrontierReadProbe, 120U, 8U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreSampleReadbackResult,
        NCPathCoreSampleReadResult, 8U, 1U);
    NC_PATH_CORE_AP_MEMBER_CHECK(m_pathCoreSampleReadbackDisposition,
        PathCoreSampleReadbackDisposition, 1U, 1U);
#undef NC_PATH_CORE_AP_NONCOPYABLE_MEMBER_CHECK
#undef NC_PATH_CORE_AP_MEMBER_CHECK

    static_assert(
        sizeof(m_pathCoreInputHandoffCompactShadow) +
        sizeof(m_pathCoreInputContractShadow) +
        sizeof(m_pathCoreCommittedGeometryShadow) +
        sizeof(m_pathCoreCommittedGeometryLinkShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentPairShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunBoundaryShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunDisplacementShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionSummaryShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryShadow) +
        sizeof(m_pathCoreLinkedCommittedSegmentRunClosureTransitionCoverageQualificationTransitionPairContinuityRunBoundaryAvailabilityTransitionShadow) +
        sizeof(m_pathCoreBoundaryAvailabilityTransitionPairShadow) +
        sizeof(m_pathCoreBoundaryAvailabilityTransitionPairRunShadow) +
        sizeof(m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageShadow) +
        sizeof(m_pathCoreBoundaryAvailabilityTransitionPairRunCoverageTransitionShadow) +
        sizeof(m_pathCoreRunCoverageTransitionPairShadow) +
        sizeof(m_pathCoreRunCoverageTransitionPairRunShadow) +
        sizeof(m_pathCoreRunCoverageBoundaryShadow) +
        sizeof(m_pathCoreRunCoverageBoundaryAvailabilityShadow) +
        sizeof(m_pathCoreRunCoverageBoundaryAvailabilityPairShadow) +
        sizeof(m_pathCoreRunCoverageBoundaryAvailabilityPairRunShadow) +
        sizeof(m_pathCoreCurrentProofScopeShadow) +
        sizeof(m_pathCoreProofFrontierShadow) +
        sizeof(m_pathCoreFrontierReadProbe) +
        sizeof(m_pathCoreSampleReadbackResult) +
        sizeof(m_pathCoreSampleReadbackDisposition) == 9769U,
        "AP reviewed Path Core member-size sum changed; review the inventory and budget.");

    // NC-0.2L.2AV: last synchronous AU check, diagnostic only. Initial
    // NO_CURRENT_SEGMENT does not prove this call has run. This byte is NOT
    // a live proof, ticket, lifecycle epoch or Motion/Path Queue permission.
    // A subsequent rejected check overwrites success; no retained fallback.
    // No reset/stop/idle hook is added. Only the NC thread may inspect it.
    NCPathCoreCommandedSegmentCheck m_pathCoreCommandedSegmentLastCheck =
        NCPathCoreCommandedSegmentCheck::NO_CURRENT_SEGMENT;
    // Keep AP's original 34-member 9769-byte subtotal and FIX1 unchanged.
    // AV adds one separately checked byte: reviewed named total = 9770.
    static_assert(std::is_same<decltype(m_pathCoreCommandedSegmentLastCheck),
        NCPathCoreCommandedSegmentCheck>::value &&
        sizeof(m_pathCoreCommandedSegmentLastCheck) == 1U &&
        alignof(decltype(m_pathCoreCommandedSegmentLastCheck)) == 1U,
        "AV commanded-segment diagnostic must remain its exact one-byte type.");
    static_assert(std::is_trivially_copyable<decltype(m_pathCoreCommandedSegmentLastCheck)>::value&&
        std::is_trivially_destructible<decltype(m_pathCoreCommandedSegmentLastCheck)>::value,
        "AV commanded-segment diagnostic lifetime traits changed.");


    static_assert(static_cast<std::uint32_t>(NCProgramScope::MEMORY) == 1U &&
        static_cast<std::uint32_t>(NCProgramScope::MDI) == 2U &&
        static_cast<std::uint32_t>(NCProgramScope::MANUAL_AUTO) == 3U &&
        static_cast<std::uint32_t>(NCOperationMode::MEMORY) == 0U &&
        static_cast<std::uint32_t>(NCOperationMode::MDI) == 1U &&
        static_cast<std::uint32_t>(NCOperationMode::MANUAL) == 2U,
        "BN scope encodings must match existing NC enums.");
    // BN is a separate 5904-byte named heap-member budget; AP/AV stay 9770.
    using PathCoreLiveFenceReason = NCPathCoreLiveRetentionReason;
    struct PathCoreLiveNativeConfig
    {
        double lead[8U]{};
        double resolution[8U]{};
        std::int32_t axisIndex[8U]{};
        std::uint8_t axisType[8U]{};
        char axisName[8U]{};
        std::uint8_t exists[8U]{};
    };
    struct PathCoreLiveBookkeeping
    {
        std::uint64_t lastRunToken = 0ULL;
        std::uint64_t currentRunToken = 0ULL;
        std::uint64_t readbackCount = 0ULL;
        std::uint32_t holdCount = 0U;
        std::uint32_t resumeCount = 0U;
        bool lastReadbackMatched = false;
        bool nativeBound = false;
        bool runSummaryQueued = false;
        bool summaryPending = false;
        std::uint8_t reserved[4U]{};
    };
    struct PathCoreLiveSummary
    {
        NCPathCoreLiveRetentionStatusV1 status{};
        std::uint64_t readbackCount = 0ULL;
        std::uint32_t holdCount = 0U;
        std::uint32_t resumeCount = 0U;
        bool lastReadbackMatched = false;
        std::uint8_t reserved[7U]{};
    };
    NCPathCoreLiveRetention m_pathCoreLiveRetention;
    NCPathCoreCommandedChordSegmentV1 m_pathCoreLiveCapture{};
    NCPathCoreCommandedChordSegmentV1 m_pathCoreLiveReadback{};
    NCPathCoreCommandedChordStoreHandleV1 m_pathCoreLiveHandle{};
    NCPathCoreLiveRetentionStatusV1 m_pathCoreLiveStatus{};
    PathCoreLiveNativeConfig m_pathCoreLiveNative{};
    PathCoreLiveBookkeeping m_pathCoreLiveBookkeeping{};
    PathCoreLiveSummary m_pathCoreLiveSummary{};
    static_assert(sizeof(PathCoreLiveNativeConfig) == 184U &&
        alignof(PathCoreLiveNativeConfig) == 8U &&
        sizeof(PathCoreLiveBookkeeping) == 40U &&
        alignof(PathCoreLiveBookkeeping) == 8U &&
        sizeof(PathCoreLiveSummary) == 72U &&
        alignof(PathCoreLiveSummary) == 8U,
        "BN fixed native/small-summary layout changed.");
    static_assert(std::is_trivially_copyable<PathCoreLiveNativeConfig>::value&&
        std::is_trivially_copyable<PathCoreLiveBookkeeping>::value&&
        std::is_trivially_copyable<PathCoreLiveSummary>::value,
        "BN scalar scope and summary must remain fixed values.");
    static_assert(std::is_same<decltype(m_pathCoreLiveRetention),
        NCPathCoreLiveRetention>::value &&
        sizeof(m_pathCoreLiveRetention) == 5200U &&
        alignof(NCPathCoreLiveRetention) == 8U &&
        std::is_trivially_destructible<NCPathCoreLiveRetention>::value &&
        !std::is_copy_constructible<NCPathCoreLiveRetention>::value &&
        !std::is_copy_assignable<NCPathCoreLiveRetention>::value &&
        !std::is_move_constructible<NCPathCoreLiveRetention>::value &&
        !std::is_move_assignable<NCPathCoreLiveRetention>::value,
        "BN retention is one fixed, noncopyable heap-owned member.");
    static_assert(sizeof(m_pathCoreLiveRetention) +
        sizeof(m_pathCoreLiveCapture) + sizeof(m_pathCoreLiveReadback) +
        sizeof(m_pathCoreLiveHandle) + sizeof(m_pathCoreLiveStatus) +
        sizeof(m_pathCoreLiveNative) + sizeof(m_pathCoreLiveBookkeeping) +
        sizeof(m_pathCoreLiveSummary) == 5904U,
        "BN named runtime addition changed; review independently of AP/AV.");

    // BO adds 3200 named heap-member bytes; BN/AP/AV budgets stay separate.
    NCPathCoreExecutionLink m_pathCoreExecutionLink{};
    NCPathCoreExecutionLinkStatusV1 m_pathCoreExecutionSummary{};
    struct PathCoreExecutionBookkeeping
    {
        bool summaryPending = false;
        std::uint8_t reserved[7U]{};
    } m_pathCoreExecutionBookkeeping{};
    static_assert(sizeof(m_pathCoreExecutionLink) == 3128U &&
        sizeof(m_pathCoreExecutionSummary) == 64U &&
        sizeof(m_pathCoreExecutionBookkeeping) == 8U &&
        sizeof(m_pathCoreExecutionLink) + sizeof(m_pathCoreExecutionSummary) +
        sizeof(m_pathCoreExecutionBookkeeping) == 3200U,
        "BO fixed heap member budget changed.");
    void ClosePathCoreExecutionLinkSameThread(PathCoreLiveFenceReason reason) noexcept;
    void FlushPathCoreExecutionSummarySameThread() noexcept;

    // BP-BEGIN
    NCPathCoreCompletedSnapshotV1 m_pathCoreCompletedSnapshot{};
    NCPathCoreCompletedSnapshotWorkspaceV1 m_pathCoreCompletedWorkspace{};
    NCPathCoreCompletedSnapshotInfoV1 m_pathCoreCompletedInfo{};
    NCPathCoreExecutionRecordV1 m_pathCoreCompletedRecord{};
    NCPathCoreCommandedChordPositionSampleV1 m_pathCoreCompletedSample{};
    struct PathCoreCompletedSummary
    {
        std::uint64_t run = 0ULL, lifetime = 0ULL;
        std::uint32_t count = 0U, reads = 0U, evaluations = 0U;
        NCPathCoreCompletedSnapshotCode code = NCPathCoreCompletedSnapshotCode::NONE;
        bool published = false, pending = false;
        std::uint8_t reserved = 0U;
    } m_pathCoreCompletedSummary{};
    struct PathCoreCompletedBookkeeping
    {
        bool prepared = false, readable = false;
        std::uint8_t reserved[6U]{};
    } m_pathCoreCompletedBookkeeping{};
    static_assert(sizeof(m_pathCoreCompletedSnapshot) == 8336U &&
        sizeof(m_pathCoreCompletedWorkspace) == 432U &&
        sizeof(m_pathCoreCompletedInfo) == 40U &&
        sizeof(m_pathCoreCompletedRecord) == 96U &&
        sizeof(m_pathCoreCompletedSample) == 120U &&
        sizeof(m_pathCoreCompletedSummary) == 32U &&
        sizeof(m_pathCoreCompletedBookkeeping) == 8U &&
        sizeof(m_pathCoreCompletedSnapshot) + sizeof(m_pathCoreCompletedWorkspace) +
        sizeof(m_pathCoreCompletedInfo) + sizeof(m_pathCoreCompletedRecord) +
        sizeof(m_pathCoreCompletedSample) + sizeof(m_pathCoreCompletedSummary) +
        sizeof(m_pathCoreCompletedBookkeeping) == 9064U,
        "BP adds 9064 named heap bytes; AP/AV/BN/BO budgets remain separate.");
    void DiscardPathCoreCompletedSnapshotSameThread() noexcept;
    void PreparePathCoreCompletedSnapshotSameThread() noexcept;
    void PublishPathCoreCompletedSnapshotSameThread() noexcept;
    void FlushPathCoreCompletedSummarySameThread() noexcept;

    // BP-END
    // BQ-BEGIN
    NCPathCoreCommittedRun m_pathCoreCommittedRun{};
    NCPathCoreCommittedScopeV1 m_pathCoreCommittedScope{};
    std::array<double, 8U> m_pathCoreCommittedRotaryModulo{};
    MotionCommandedEndpointReceiptV1 m_pathCoreCommandedReceipt{};
    NCPathCoreCommittedRunStatusV1 m_pathCoreCommittedStatus{};
    NCPathCoreCommittedRunStatusV1 m_pathCoreCommittedSummary{};
    NCPathCoreCommittedRecordV1 m_pathCoreCommittedRecord{};
    NCPathCoreCommittedSampleV1 m_pathCoreCommittedSample{};
    struct PathCoreCommittedBookkeeping
    {
        NCBlockDispatchId dispatchId = NC_BLOCK_DISPATCH_ID_INVALID;
        std::uint32_t reads = 0U, evaluations = 0U;
        bool eligible = false, requested = false, summaryPending = false;
        bool published = false, closed = false, pendingAdmission = false;
        std::uint8_t reserved[2U]{};
        std::uint64_t pendingCommitSequence = 0ULL;
    } m_pathCoreCommittedBookkeeping{};
    static_assert(sizeof(m_pathCoreCommittedRun) == 8272U &&
        sizeof(m_pathCoreCommittedScope) == 40U && sizeof(m_pathCoreCommittedRotaryModulo) == 64U &&
        sizeof(m_pathCoreCommandedReceipt) == 216U && sizeof(m_pathCoreCommittedStatus) == 72U &&
        sizeof(m_pathCoreCommittedSummary) == 72U && sizeof(m_pathCoreCommittedRecord) == 256U &&
        sizeof(m_pathCoreCommittedSample) == 128U && sizeof(m_pathCoreCommittedBookkeeping) == 32U &&
        sizeof(m_pathCoreCommittedRun) + sizeof(m_pathCoreCommittedScope) +
        sizeof(m_pathCoreCommittedRotaryModulo) + sizeof(m_pathCoreCommandedReceipt) +
        sizeof(m_pathCoreCommittedStatus) + sizeof(m_pathCoreCommittedSummary) +
        sizeof(m_pathCoreCommittedRecord) + sizeof(m_pathCoreCommittedSample) +
        sizeof(m_pathCoreCommittedBookkeeping) == 9152U,
        "BQ adds 9152 named heap bytes; previous AP/AV/BN/BO/BP stays 27938.");
    NCPathCoreCommittedScopeV1 BuildPathCoreCommittedScopeSameThread() const noexcept;
    bool IsPathCoreCommittedNativeConfigCurrentSameThread() noexcept;
    bool ValidatePathCoreCommittedBaseScopeSameThread() noexcept;
    bool ValidatePathCoreCommittedRunSameThread() noexcept;
    void DrainPathCorePendingCommandedCaptureSameThread() noexcept;
    bool ValidatePathCorePublishedCommittedRunSameThread() noexcept;
    void ArmPathCoreCommittedRunSameThread() noexcept;
    void ClosePathCoreCommittedRunSameThread() noexcept;
    void BeginPathCoreCommandedCaptureSameThread(const NCBlock& block,
        NCBlockDispatchId dispatchId) noexcept;
    void CommitPathCoreCommandedCaptureSameThread(NCBlockDispatchId dispatchId,
        const MotionProgramBlockCapture& capture, const NCProgramCommitSnapshot& commit,
        bool commitSucceeded, bool ledgerFound, const NCBlockLifecycleSnapshot& ledger,
        int sourcePC, int sourceLineNumber) noexcept;
    void PreparePathCoreCommittedRunSameThread() noexcept;
    void PublishPathCoreCommittedRunSameThread() noexcept;
    void FlushPathCoreCommittedRunSummarySameThread() noexcept;
    // BQ-END
    static std::uint64_t AllocatePathCoreLiveOwnerTagStartup() noexcept;
    NCPathCoreLiveRetentionScopeV1 BuildPathCoreLiveScopeSameThread() const noexcept;
    void CapturePathCoreLiveNativeConfigSameThread() noexcept;
    bool IsPathCoreLiveNativeConfigCurrentSameThread(bool ignoreLegacyAxisTimes=false) noexcept;
    bool ValidatePathCoreLiveRetentionSameThread() noexcept;
    void ArmPathCoreLiveRetentionSameThread() noexcept;
    void FencePathCoreLiveRetentionSameThread(PathCoreLiveFenceReason reason) noexcept;
    void PausePathCoreLiveRetentionSameThread() noexcept;
    void ResumePathCoreLiveRetentionSameThread() noexcept;
    void AdmitPathCoreLiveRetentionSameThread(
        const NCOrdinaryG00InflightRegistrationProof& proof,
        const NCPreparedHeadCutoverContext& context) noexcept;
    void QueuePathCoreLiveSummarySameThread() noexcept;
    void FlushPathCoreLiveSummarySameThread() noexcept;

    // BS: one G171 request uses at most eight native linear-axis slots.
    // Allocate at NCManager construction; request-time resize stays within
    // this startup capacity. No additional retained history or snapshot.
    std::vector<int> m_pathCoreReturnAxes = std::vector<int>(8U, 0);
    std::vector<double> m_pathCoreReturnTargets = std::vector<double>(8U, 0.0);
    struct PathCoreReturnSummary
    {
        std::uint64_t run = 0ULL, dispatch = 0ULL;
        MotionExecutionIdentity source{}, submitted{};
        double fromX = 0.0, targetX = 0.0, rapidPercent = 0.0;
        double newStartX = 0.0, newEndX = 0.0;
        std::uint32_t code = 0U, seamsBefore = 0U;
        // Qualified reads bound the ordinal to 1..32; receipt flags are uint8.
        // Both fit in uint16. Fill the 128-byte summary without tail padding
        // so its value reset does not need a larger aggregate temporary.
        std::uint16_t sourceOrdinal = 0U, sourceFlags = 0U;
        bool pending = false;
        std::uint8_t startByteMask = 0U, startNumericMask = 0U, otherEndMask = 0U;
        std::uint8_t sourceValidMask = 0U, newValidMask = 0U;
        bool outputValid = false, targetExact = false;
        std::uint8_t sourceAxisMask = 0U, newAxisMask = 0U;
        std::uint8_t axisCount = 0U, targetMismatchMask = 0U;
    } m_pathCoreReturnSummary{};
    static_assert(sizeof(PathCoreReturnSummary) == 128U,
        "BS summary remains 128 named heap bytes; two eight-element vectors are separate.");
    // BT: a bounded cursor names a frozen suffix in the same BQ owner.
    // New return receipts remain in BQ but never become this cursor's sources.
    enum class PathCoreReturnCursorState : std::uint8_t
    {
        NEW = 0U, ACTIVE = 1U, PENDING = 2U, EXHAUSTED = 3U, INVALID = 4U
    };
    struct PathCoreReturnCursor
    {
        std::uint64_t run = 0ULL, completedDispatch = 0ULL;
        MotionExecutionIdentity expectedIdentity{};
        std::uint32_t sourceCount = 0U, requested = 0U, remaining = 0U;
        std::uint32_t nextOrdinal = 0U, lowerBound = 0U, expectedCount = 0U;
        std::uint32_t selectedOrdinal = 0U;
        std::uint8_t sourceAxisMask = 0U, sourceValidMask = 0U;
        PathCoreReturnCursorState state = PathCoreReturnCursorState::NEW;
        bool completionReady = false;
        // BU: opt-in P1 retains each source row's programmed axis mask.
        bool mixedAxes = false;
        // BV: one forward traversal may follow a fully completed retreat.
        bool forward = false, forwardAvailable = false;
    } m_pathCoreReturnCursor{};
    static_assert(sizeof(PathCoreReturnCursor) <= 96U,
        "BT cursor is bounded scalar state; it never owns a path snapshot.");
    std::uint16_t m_pathCoreReturnCommand = 171U;
    bool PreparePathCoreReturnCursorSourceSameThread(const NCBlock& block);
    bool CompletePathCoreReturnCursorSameThread();
    bool PreparePathCoreAdvanceCursorSourceSameThread();
    bool CheckPathCoreMixedReturnOutputSameThread() noexcept;
    void InvalidatePathCoreReturnCursorSameThread() noexcept;
    void ObservePathCoreReturnDispatchSameThread(const NCBlock& block) noexcept;
    void LogPathCoreReturnCursorSameThread(const char* phase) const noexcept;
    static bool IsPathCoreReturnBlockShapeValid(const NCBlock& block) noexcept;
    WaitConditionFunc StartPathCoreReturnSameThread(const NCBlock& block);
    void RejectPathCoreReturnSameThread(std::uint32_t code, int alarmCode);
    void FlushPathCoreReturnSummarySameThread() noexcept;

    // EH: NC-owned effective feed snapshot. Epoch belongs to each Motion
    // receipt; a committed F may cross ordinary motion epoch boundaries.
    struct CncFeedValueSnapshot
    {
        MotionOwnerLease ownerLease{};
        double feedMMMin = 0.0;
        std::uint64_t run = 0ULL, cache = 0ULL, sourceCommit = 0ULL, sourceDispatch = 0ULL;
        int sourcePC = -1;
        bool valid = false, programmed = false;
    } m_cncModalFeed{};
    void ClearCncModalFeedSameThread() noexcept;
    bool CaptureCncFeedValueSameThread(const NCBlock& block,
        CncFeedValueSnapshot& snapshot, bool physicalEdm=false) const noexcept;
    bool IsCncFeedValueCurrentSameThread(const CncFeedValueSnapshot& snapshot, bool physicalEdm=false) const noexcept;
    void CommitCncModalFeedSameThread(const CncFeedValueSnapshot& snapshot,
        NCBlockDispatchId dispatch, std::uint64_t commit, int pc, int line) noexcept;

    // G76 P11 finite air-run prototype; one original NC block owns all children.
    struct G76OrbitState
    {
        NCG76::ProgramPlan program{};
        NCG76::NativePlan native{};
        MotionG76OrbitReceipt receipt{};
        CncFeedValueSnapshot feed{};
        std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,commit=0ULL;
        int pc=-1,line=0;
        unsigned loggedChildren=0U;
        std::array<MotionFeedbackSequence,128U> lastFeedback{};
        std::array<bool,128U> accepted{},started{},done{};
        bool active=false,bound=false,completed=false,inheritedB=false,mixed=false;
        unsigned mode=0U; int sourceG=76;
    };
    std::unique_ptr<G76OrbitState> m_g76Orbit{new G76OrbitState{}};
    // EDM286: one source row / one Motion identity, independent of legacy
    // 25/26-child G76 batches. Planning scratch stays off the RT stack.
    struct G76SphereNCState
    {
        NCG76SphereArchitecture::Preparation prepared{};
        NCG76SphereArchitecture::Workspace workspace{};
        NCG76SphereCycle::Request request{};
        // NC-only canonical cursor; observation never grants GAP or power authority.
        NCG76SpherePath::Descriptor path{};
        NCG76SphereProcess::Envelope process{};
        NCG76SphereGapBinding::Binding gapBinding{};
        NCOrbitCompletionBinding::Binding orbitCompletionBinding{};
        NCBlock orbitCompletionSource{}; // Original metadata+geometry, NC owner only.
        std::uint64_t orbitLoggedAttempt=0ULL,orbitReportedSweep=0ULL,b2ArcPublication=0ULL;
        std::array<std::uint64_t,MotionG76B3LineTracking::Count> b3LinePublications{};
        std::uint32_t orbitLoggedPercent=0U,orbitLoggedQualified=0U;
        std::uint8_t orbitLoggedState=0U;unsigned orbitDiagnosticEvents=0U;
        bool orbitLogInitialized=false;
        NCG76SphereGapProcess::Feedback gapShadow{};
        std::uint64_t gapRequestLogged=0ULL;
        // NC-only authenticated E5 edit chain; never changes gapBinding's
        // admitted recipe/source identity. Latest timing request may coalesce.
        std::uint64_t e5LiveAcceptedGeneration=0ULL,e5LiveWorkTimeUs=0ULL;
        std::uint64_t e5LiveUpdateSequence=0ULL,e5LivePublishedSequence=0ULL;
        std::uint64_t e5LiveObservedWorkTimeUs=0ULL;
        // Full NC source profile authenticates only the accepted live tuning
        // chain. The admitted binding/config is never rewritten by an edit.
        EDM20::ProcessProfile liveTuningSourceProfile{};
        NCG76SphereGapProcess::Config liveTuningConfig{};
        std::uint64_t liveTuningAcceptedGeneration=0ULL,liveTuningPublishedGeneration=0ULL;
        std::uint64_t liveTuningCurveObserved=0ULL,liveTuningFlushObserved=0ULL;
        // Owner-only complete recipe provenance. Mutable 200-field images and
        // preview storage stay in this heap-owned state, never on the RT stack.
        EDMRecipe::Controller liveRecipePreview{};
        EDMRecipe::ActiveSnapshot liveRecipeSnapshot{},liveRecipeObservedSnapshot{},liveRecipePreparedSnapshot{};
        NCG76SphereGapBinding::Binding liveRecipeBinding{},liveRecipePreparedBinding{};
        NCOrbitCompletionBinding::Binding liveOrbitBinding{},liveOrbitPreparedBinding{};
        NCG76SphereGapProcess::Config liveRecipeConfig{},liveRecipePreparedConfig{};
        NCG76SphereCycle::Request liveRecipeValidationRequest{},completionViewRequest{};
        std::uint64_t liveRecipeSequence=0ULL,liveRecipePublishedSequence=0ULL;
        std::uint64_t liveRecipeObservedSequence=0ULL,liveFlushObservedSequence=0ULL,liveOrbitObservedSequence=0ULL;
        std::uint64_t flushAcceptedLogged=0ULL,flushCompletedLogged=0ULL,flushAbandonedLogged=0ULL;
        std::uint64_t pendingFlushDiagnosticTick=0ULL;
        unsigned flushDiagnosticEvents=0U;
        std::uint32_t returnGapCaptureLogged=0U,returnGapHandoffLogged=0U;
        unsigned returnGapDiagnosticEvents=0U; // NC-only, never formatted on RT.
        std::uint64_t e5WaitLogged=0ULL,e5StartLogged=0ULL,e5PauseLogged=0ULL,e5ResumeLogged=0ULL,e5DueLogged=0ULL;
        bool e5ConfigLogged=false; // NC-only E5 event observations; never motion authority.
        std::uint64_t e5LegacyCompleteLogged=0ULL,e5LegacyAbortLogged=0ULL;
        bool e5LegacyInitialized=false,e5LegacyStarted=false,e5LegacyEligible=false;
        unsigned gapDiagnosticEvents=0U;
        unsigned orbitFeedDiagnosticEvents=0U;
        int gapLastDirection=0;
        bool gapShadowRevoked=false,gapDiagnosticInitialized=false,gapLastValid=false,gapLastSuspended=false;
        NCTranslationSnapshot frame{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease owner{};
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
        MotionG76SphereFeedback feedback{};
        unsigned macroTerminalStatus=0;
        std::uint64_t macroFrequency=0;
        MotionG76SphereFeedback macroObserver{}; // NC-owned scratch, not on RT stack.
        CncFeedValueSnapshot feed{};
        NCG76SphereCoordinates::Point8 endpoint{};
        std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,commit=0ULL,session=0ULL;
        std::uint64_t holdSequence=0ULL,startSequence=0ULL;
        unsigned diagnosticEvents=0U,lastLayer=0U;
        NCG76SphereCycle::Phase lastPhase=NCG76SphereCycle::Phase::Idle;
        int pc=-1,line=0,sourceG=76;
        unsigned sourceP=50U; // EDM341: actual G76 source mode; zero for G01/G02/G03.
        NCTranslationSnapshot scopeTranslation{}; // Explicit-output comparison scratch, NC only.
        NCBlock pathSource{}; // EDM307 exact authored G01/G02/G03, never a synthetic P50.
        double processMotionCeiling=0.0; // EDM308 native parameter envelope; never a fabricated modal F.
        NCMachiningTime::Config machiningTime{};
        NCG76DHBatchDiagnostic::Batch dhBatch{}; // EDM357: bounded same-run result summary.
        std::uint64_t timeLoggedSecond=0ULL;
        std::uint8_t timeLoggedPhase=0U,timeLoggedTotalState=0U,timeLoggedAdditionalState=0U;
        unsigned timeDiagnosticEvents=0U;
        unsigned shortRetreatDiagnosticEvents=0U;
        bool timeLogInitialized=false,timeTelemetryCleared=false;
        std::uint32_t finishRequiredCount=0U,finishLoggedVerified=0U;
        std::uint64_t finishLoggedAttempt=0ULL,finishLoggedCompleted=0ULL,finishLoggedRework=0ULL;
        std::uint8_t finishLoggedPhase=0U;bool finishLogInitialized=false; // EDM335 NC-only diagnostics.
        bool staged=false,active=false,submitted=false,bound=false,endpointCommitted=false;
        bool resumePending=false,completed=false,diagnosticInitialized=false;
        bool processSeedLogged=false; // One coherent RT continuation diagnostic per real source.
        std::uint64_t startupTraceMask=0ULL; // NC-only, first occurrence of each bounded startup stage.
    };
    std::unique_ptr<G76SphereNCState> m_g76Sphere{new G76SphereNCState{}};
    std::uint64_t m_g76SphereNextSession=1ULL;
    // NC-only journal for an unpublished, literal physical machining block.
    struct EDMDispatchRetry {
        NCBlockDispatchId dispatch=0ULL;
        std::uint64_t startTick=0ULL,run=0ULL,cache=0ULL,recipe=0ULL,tuning=0ULL;
        std::int64_t clockStart=0,clockLast=0,clockFrequency=0;
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
        MotionOwnerLease owner{};
        int pc=-1,line=0,alarm=0;
        std::uint32_t maxMisses=0U;
        bool deferred=false,readyForDispatch=false;
        NCTranslationSnapshot frame{};
    } m_edmDispatchRetry{};
    std::uint64_t m_edmDispatchStartTick=0ULL;
    bool IsPhysicalEDMDispatchSameThread(const NCBlock& block) const noexcept;
    bool DeferUnpublishedEDMDispatchSameThread(int alarm) noexcept;
    void CheckUnpublishedEDMDispatchSameThread() noexcept;
    void RetireUnpublishedEDMDispatchSameThread() noexcept;
    void ResumeUnpublishedEDMDispatchSameThread(const NCBlock& block,int pc);
    NCHoldPolicy::State m_holdPolicy{};
    std::uint64_t m_g76InspectionJogSequence=0ULL;
    bool IsEDMProcessPathCandidateSameThread(const NCBlock&) const noexcept;
    bool ValidateEDMProcessPathBlockSameThread(const NCBlock&,int pc,int line=0);
    bool PrepareEDMProcessPathTranslationSameThread(const NCBlock&);
    WaitConditionFunc StartEDMProcessPathSameThread(const NCBlock&);
    bool IsCompletedEDMProcessPathTerminalAllowedSameThread(const NCBlock&,int expectedM=30);
    static bool IsG76SphereBlock(const NCBlock&) noexcept;
    bool ValidateG76SphereBlockSameThread(const NCBlock&,int pc,int line=0);
    bool PrepareG76SphereTranslationSameThread(const NCBlock&);
    bool IsG76OrbitFeedCurrentSameThread() const noexcept;
    bool IsG76SphereScopeCurrentSameThread(int* alarm=nullptr,int* failedAxis=nullptr);
    bool IsG76SphereLiveProcessCurrentSameThread(std::uint64_t e5Generation,std::uint64_t e5WorkTimeUs) const noexcept;
    bool IsG76SphereLiveRecipeCurrentSameThread() const noexcept;
    bool PrepareG76SphereLiveRecipeSameThread(const EDMRecipe::Controller& recipe,
        const EDM20::ProcessProfile& profile,std::uint64_t tuningGeneration,
        NCG76SphereGapBinding::Binding& binding,NCOrbitCompletionBinding::Binding& orbit,
        NCG76SphereGapProcess::Config& config);
    void AcceptG76SphereLiveRecipeSameThread(const NCG76SphereGapBinding::Binding& binding,
        const NCOrbitCompletionBinding::Binding& orbit,const EDM20::ProcessProfile& profile,
        std::uint64_t tuningGeneration,const NCG76SphereGapProcess::Config& config) noexcept;
    bool UpdateG76SphereCompletionViewSameThread(const MotionG76SphereFeedback& feedback) const noexcept;
    bool IsPhysicalLiveRecipeCarryScopeCurrentSameThread() const noexcept;
    bool IsPhysicalLiveRecipeSelectionCurrentSameThread() const noexcept;
    void RememberPhysicalLiveRecipeSameThread() noexcept;
    EDMRecipe::ActiveSnapshot m_physicalLiveRecipeSnapshot{};
    mutable EDMRecipe::ActiveSnapshot m_physicalLiveRecipeScratch{};
    const EDMRecipe::Catalog* m_physicalLiveRecipeCatalog=nullptr;
    std::uint64_t m_physicalLiveRecipeRun=0ULL,m_physicalLiveRecipeCache=0ULL;
    MotionExecutionEpoch m_physicalLiveRecipeEpoch=MOTION_EXECUTION_EPOCH_INVALID;
    MotionOwnerLease m_physicalLiveRecipeOwner{};
    bool PrepareG76SphereLiveTuningSameThread(const EDM20::ProcessProfile& candidate,
        std::uint64_t generation,NCG76SphereGapProcess::Config& output);
    WaitConditionFunc StartG76SphereSameThread(const NCBlock&);
    static bool WaitForG76SphereCallback(NCManager*);
    bool ValidateG76SphereWaitCallbackSameThread(WaitConditionFunc);
    // NC-only return-slot observations. These never authorize or alter motion.
    // Storage outlives one parent preparation; pointers are usable only while
    // the corresponding ProcessTask/ProcessExecutionEngine frame is alive.
    struct NCReturnProbe
    {
        const void* slot=nullptr;
        std::uintptr_t expected=0U;
        std::uint64_t loggedSession=0ULL,mismatchLoggedSession=0ULL;
        bool available=false,active=false;
    };
    static bool ReadNCReturnProbeSameThread(const NCReturnProbe&,std::uintptr_t&) noexcept;
    void TraceG76SphereReturnProbeSameThread(NCReturnProbe&,const char*,unsigned,bool finish=false);
    enum G76SphereStartupStage : unsigned
    {
        G76SphereStartupFeedbackReadBegin=0U, G76SphereStartupFeedbackReadEnd=1U,
        G76SphereStartupScopeCheckBegin=2U, G76SphereStartupScopeCheckEnd=3U,
        G76SphereStartupRecipeCheckBegin=4U, G76SphereStartupRecipeCheckEnd=5U,
        G76SphereStartupServiceDone=6U, G76SphereStartupCallbackEnter=7U,
        G76SphereStartupCallbackLeave=8U,
        G76SphereStartupCoordinateCurrentBegin=9U, G76SphereStartupCoordinateCurrentEnd=10U,
        G76SphereStartupFrameCompareBegin=11U, G76SphereStartupFrameCompareEnd=12U,
        G76SphereStartupNativeConfigBegin=13U, G76SphereStartupNativeConfigEnd=14U,
        G76SphereStartupTravelConfigBegin=15U, G76SphereStartupTravelConfigEnd=16U,
        G76SphereStartupServiceEnter=17U, G76SphereStartupEngineReturnCheck=18U,
        G76SphereStartupEngineReturned=19U, G76SphereStartupPreparedPostBegin=20U,
        G76SphereStartupPreparedPostEnd=21U, G76SphereStartupLifecyclePostEnd=22U,
        G76SphereStartupEDMPLCExitDone=23U, G76SphereStartupAuxExitDone=24U,
        G76SphereStartupSpindleExitDone=25U, G76SphereStartupTaskReturnCheck=26U,
        G76SphereStartupParentBindReturned=27U,
        G76SphereStartupPostParentCommits=28U, G76SphereStartupWaitBoundaryBound=29U,
        G76SphereStartupCallbackDispatch=30U, G76SphereStartupTaskNextEntry=31U
    };
    void TraceG76SphereStartupSameThread(unsigned,const char*);
    void CommitG76SphereCaptureSameThread(NCBlockDispatchId,const MotionProgramBlockCapture&,
        const NCProgramCommitSnapshot&,bool,bool,const NCBlockLifecycleSnapshot&,int,int);
    void PrintG76OrbitSweepsSameThread();
    void ServiceG76SphereSameThread();
    void DrainMachiningExecutionFacts() noexcept;
    bool HasTerminalMachiningExecutionFact(NCBlockDispatchId dispatch) const noexcept
    { return dispatch && m_recordFactsTerminalDispatch==dispatch; }
    std::uint64_t m_recordFactsLastSession=0,m_recordFactsLastDispatch=0,m_recordFactsTerminalDispatch=0;
    int m_recordFactsE=-1;
    bool PollG76SphereSameThread();
    bool TryHoldG76SphereSameThread();
    bool TryResumeG76SphereSameThread(std::uint64_t startSequence=0ULL);
    bool IsConcurrentEDMParentHeldSameThread();
    bool CommitConcurrentEDMResumeSameThread();
    void CancelG76SphereSameThread(const char*);
    void RejectG76SphereSameThread(const char*,int,int sourceLine=0,int axisIndex=-1,
        const MotionG76SphereFeedback* runtimeReceipt=nullptr);
    NCG76SphereSource::ModalB CaptureG76SphereModalBSameThread() const noexcept;
    struct G76ModalState
    {
        MotionOwnerLease lease{};
        std::uint64_t run=0ULL,cache=0ULL,commit=0ULL;
        unsigned mode=0U;
        bool valid=false;
    } m_g76Modal{};
    struct G76Confirmation
    {
        std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,startRequests=0ULL;
        int firstPC=-1,terminalPC=-1,physicalG76PC=-1;
        NCBlockDispatchId physicalG76Dispatch=0ULL;
        MotionOwnerLease physicalG76Lease{};
        bool waiting=false,confirmed=false;
    } m_g76Confirmation{};
    bool m_g76PowerInhibited=false;
    struct EDM171AirWorkspace
    {
        NCG76Mixed::RollingHistory history{};
        NCG76Mixed::HistorySnapshot historySnapshot{};
        NCG76Mixed::Input input{};
        NCG76Mixed::Plan plan{};
        NCPathCoreFeedLineInput lineInput{};
        NCPathCoreFeedLineV2 line{};
        NCPathCoreFeedArcInput arcInput{};
        NCPathCoreFeedArcV2 arc{};
        NCPathCoreRetainedGeometry geometry{};
        NCBlock literal{},normalized{};
        EDM171Config::G76CenterReturnSpeeds speeds{};
        // Authorized at fresh M00 START; ordinary owned motion epochs may advance.
        EDMRecipe::ParameterSnapshot e6{};
        EDMRecipe::Summary e6Recipe{};
        const EDMRecipe::Catalog* e6Catalog=nullptr;
        MotionExecutionEpoch e6Epoch=MOTION_EXECUTION_EPOCH_INVALID;
        bool e6Ready=false;
        NCBlockLifecycleSnapshot ledger{};
        std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,translationGeneration=0ULL;
        MotionOwnerLease lease{};
        unsigned mode=0U;
        int pc=-1,lineNumber=0;
        bool selected=false,bound=false,configured=false,inherited=false;
    };
    std::unique_ptr<EDM171AirWorkspace> m_edm171Air{new EDM171AirWorkspace{}};
    struct NCDispatchScratch
    {
        MotionProgramBlockCapture capture{};
        // Explicit output storage for aggregate snapshots on the NC writer.
        NCTranslationSnapshot pendingTranslation{},displayTranslation{},processValidationTranslation{};
        NCBlockLifecycleSnapshot readAheadLedger{},bypassLedger{},commitLedger{};
        NCReturnProbe taskReturnProbe{},engineReturnProbe{}; // Never held in resettable parent state.
    };
    std::unique_ptr<NCDispatchScratch> m_ncDispatchScratch{new NCDispatchScratch{}};
    NCPlcRowState m_ncPlcRow{};
    NCProgramCacheGeneration m_controlProofCache = NC_PROGRAM_CACHE_GENERATION_INVALID;
    bool m_controlsOnlyProgram = false;
    void RetireNCPlcRowSameThread() noexcept;
    bool IsEDM171AirProgramSameThread(int firstPC, int* terminalPC = nullptr, int* rejectedLine = nullptr) const noexcept;
    unsigned CapturePhysicalBranchRecipeSameThread(int pc,int targetPC,MotionExecutionEpoch previousEpoch) noexcept;
    void CarryPhysicalBranchRecipeSameThread(unsigned receipts,MotionExecutionEpoch previousEpoch,MotionExecutionEpoch nextEpoch) noexcept;
    bool IsSinglePhysicalG76GrantSourceSameThread(int pc) const noexcept;
    bool IsEDM171AirGrantCurrentSameThread(bool processPathSingleBlock = false,
        int physicalG76PC = -1, NCBlockDispatchId physicalG76Dispatch = 0ULL) const noexcept;
    void CaptureEDM171AirE6SameThread() noexcept;
    bool ReadEDM171AirE6SameThread(EDMRecipe::ParameterSnapshot&) const noexcept;
    bool NormalizeEDM171AirBlockSameThread(const NCBlock&,NCBlock&,int,int,NCBlockDispatchId);
    void CommitEDM171AirBlockSameThread(NCBlockDispatchId,const MotionProgramBlockCapture&,
        const NCProgramCommitSnapshot&,bool,bool,const NCBlockLifecycleSnapshot&,int,int);
    WaitConditionFunc StartEDM171MixedMotionSameThread(const NCBlock&);
    bool BuildEDM171NominalSameThread(const NCBlock&,bool orbit);
    bool BuildEDM171LineSameThread(const std::array<double,8U>&,const std::array<double,8U>&,
        const std::array<double,8U>&,const std::array<double,8U>&,double,NCPathCoreRetainedGeometry&);
    void ObserveEDM171NominalFeedbackSameThread(const MotionFeedbackEvent&,bool);
    void AppendEDM171HistorySameThread(const NCPathCoreRetainedGeometry&,const MotionExecutionIdentity&,
        std::uint64_t,std::uint64_t,int,int,unsigned);
    void ResetG76OrbitStateSameThread() noexcept;

    static bool IsG76OrbitBlockShapeValid(const NCBlock& block,bool allowMissingFeed=true,int unitsMode=21) noexcept;
    bool IsG76OrbitFrameCurrentSameThread(bool allowFixedWorkTranslation = false, bool allowWorkXYRotation = false) const noexcept;
    bool IsG76OrbitBlockAllowedSameThread(const NCBlock& block) noexcept;
    bool PrepareG76OrbitTranslationSameThread(const NCBlock& block);
    WaitConditionFunc StartG76OrbitSameThread(const NCBlock& block);
    void CommitG76OrbitCaptureSameThread(NCBlockDispatchId dispatch,const MotionProgramBlockCapture& capture,
        const NCProgramCommitSnapshot& commit,bool committed,bool ledgerFound,const NCBlockLifecycleSnapshot& ledger,
        int pc,int line);
    void ObserveG76OrbitFeedbackSameThread(const MotionFeedbackEvent&,bool ledgerAccepted);
    bool CompleteG76OrbitSameThread();
    void ServiceG76OrbitSameThread();
    void RejectG76OrbitSameThread(const char* reason, int alarm, int axis = -1);
    void CaptureG76OrbitConfirmationSameThread(int pc,NCBlockDispatchId dispatch) noexcept;
    void CommitG76OrbitConfirmationResumeSameThread() noexcept;

    // One NC parent owns all 25 genuine GAP-controlled nominal children.
    struct EDM173NCState
    {
        EDM173::Plan plan{};
        NCG76::NativePlan nominal{};
        NCG76Mixed::NominalSource canonical{};
        NCBlock authored{};
        EDM179::Row coordinateRow{};
        EDM173::Scope coordinateScope{};
        EDM173::Feedback retained{};
        std::uint64_t loggedTriggers=0ULL,loggedCompletions=0ULL;
        unsigned loggedPhase=0U;
        bool prepared=false,published=false,parentCommitted=false,completed=false;
    };
    std::unique_ptr<EDM173NCState> m_edm173{};
    // EDM233 retains the one initial M00 grant across exactly two parents.
    // Each parent keeps its independent EDM173 session and E5 ledger.
    struct EDM233NCState
    {
        NCTranslationSnapshot translation{};
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
        std::array<unsigned,2U> arms{};
        std::uint64_t run=0ULL,cache=0ULL,confirmationDispatch=0ULL,startRequests=0ULL;
        std::uint64_t recipeGeneration=0ULL,processGeneration=0ULL;
        std::uint64_t firstSession=0ULL,firstFinishDispatch=0ULL,releaseFloorTick=0ULL,releaseTick=0ULL;
        int firstArmPC=-1;
        bool authorized=false,releasePending=false,firstReleased=false,secondStarted=false;
    } m_edm233{};
    bool IsEDM233SequenceScopeCurrentSameThread() noexcept;
    bool IsEDM233SecondArmCurrentSameThread(int,unsigned) noexcept;
    bool BeginEDM233SequenceSameThread(int) noexcept;
    bool ConsumeEDM233ParentReleaseSameThread();
    // EDM237 seals two alternating history/G76 parents; EDM238 seals four.
    // Every handoff consumes its own stopped fresh-session receipt.
    struct EDM237NCState
    {
        NCTranslationSnapshot translation{};
        EDM130::Recipe firstRecipe{},currentRecipe{};
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID,currentArmEpoch=MOTION_EXECUTION_EPOCH_INVALID;
        std::array<unsigned,4U> kinds{};
        std::array<int,4U> armPC{{-1,-1,-1,-1}};
        std::uint64_t run=0ULL,cache=0ULL,confirmationDispatch=0ULL,startRequests=0ULL;
        std::uint64_t recipeGeneration=0ULL,processGeneration=0ULL,firstSession=0ULL,currentSession=0ULL,previousSession=0ULL;
        std::uint64_t motionDispatch=0ULL,currentFinishDispatch=0ULL,firstFinishDispatch=0ULL,releaseFloorTick=0ULL,releaseTick=0ULL;
        // EDM237 FIX1: NC-only observation cadence; never motion authority.
        std::uint64_t b2TraceTick=0ULL;
        std::uint64_t previousFinishDispatch=0ULL,previousReleaseFloorTick=0ULL;
        int firstArmPC=-1;
        unsigned program=0U,parentCount=0U,parentIndex=0U,currentRowBound=0U,retiredMask=0U;
        bool authorized=false,firstRecipeBound=false,stageRecipeBound=false,stageStarted=false;
        bool awaitNext=false,releasePending=false,firstReleased=false;
        struct EDM240Bridge
        {
            EDM130::Recipe previewRecipe{};
            EDMRecipeControl::Key beforeKey{},afterKey{};
            MotionOwnerLease lease{};
            MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
            std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,controlGeneration=0ULL,releaseTick=0ULL;
            std::uint64_t previousSession=0ULL,finishDispatch=0ULL,beforeGeneration=0ULL,afterGeneration=0ULL;
            int pc=-1,line=0;
            bool prepared=false,committed=false;
        };
        std::array<EDM240Bridge,3U> bridges{};
        unsigned bridgeMask=0U;
    } m_edm237{};
    bool IsEDM237SequenceScopeCurrentSameThread(bool nativeParentReceipt=false,bool recipeBridgeReceipt=false) noexcept;
    bool IsEDM240RecipeBridgeCurrentSameThread(int pc,bool afterApply=false) noexcept;
    bool PrepareEDM240RecipeBridgeSameThread(const NCBlock&,int,int,NCBlockDispatchId);
    bool CommitEDM240RecipeBridgeSameThread(const NCBlock&);
    bool AcceptEDM240RecipeBridgeSameThread(const EDMRecipeControl::Result&,const EDM130::Recipe&) noexcept;
    bool IsEDM237NextArmCurrentSameThread(int,unsigned) noexcept;
    bool BeginEDM237SequenceSameThread(int) noexcept;
    bool PreflightEDM237OrdinarySameThread(int) noexcept;
    bool BindEDM237RecipeSameThread() noexcept;
    bool ConsumeEDM237ConfirmationSameThread(int) noexcept;
    bool BindEDM237ParentEpochSameThread(MotionExecutionEpoch,std::uint64_t,int) noexcept;
    bool FinishEDM237ParentSameThread();
    bool ConsumeEDM237ParentReleaseSameThread();
    bool IsEDM237FinalStateSameThread() const noexcept;
    struct EDM234NCState
    {
        NCTranslationSnapshot translation{};
        EDM130::Recipe firstRecipe{};
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch=MOTION_EXECUTION_EPOCH_INVALID;
        std::array<unsigned,2U> arms{};
        std::uint64_t run=0ULL,cache=0ULL,confirmationDispatch=0ULL,startRequests=0ULL;
        std::uint64_t recipeGeneration=0ULL,processGeneration=0ULL,firstSession=0ULL;
        std::uint64_t motionDispatch=0ULL,firstFinishDispatch=0ULL,currentFinishDispatch=0ULL,releaseFloorTick=0ULL,releaseTick=0ULL;
        int firstArmPC=-1;
        unsigned program=0U,ordinaryGCode=0U;
        // EDM236 adds a bounded four-parent cursor; legacy two-parent fields
        // above retain their original 234/235 meaning.
        std::array<unsigned,4U> kinds{};
        EDM130::Recipe currentRecipe{};
        std::uint64_t currentSession=0ULL,previousSession=0ULL,previousReleaseFloorTick=0ULL;
        unsigned parentIndex=0U,retiredMask=0U;
        bool stageRecipeBound=false,stageStarted=false,awaitNext=false;
        bool authorized=false,firstRecipeBound=false,releasePending=false,firstReleased=false,secondStarted=false;
    } m_edm234{};
    static bool IsEDM234BracketShapeValid(const NCBlock&) noexcept;
    bool IsEDM234SequenceScopeCurrentSameThread() noexcept;
    bool IsEDM234NextArmCurrentSameThread(int,unsigned) noexcept;
    bool BeginEDM234SequenceSameThread(int) noexcept;
    bool PreflightEDM234LineSameThread(int) noexcept;
    bool BindEDM234RecipeSameThread() noexcept;
    bool BindEDM234ParentEpochSameThread(MotionExecutionEpoch,std::uint64_t,int) noexcept;
    bool FinishEDM234ParentSameThread();
    bool ConsumeEDM234ParentReleaseSameThread();
    bool IsEDM236SequenceScopeCurrentSameThread() noexcept;
    bool IsEDM236NextArmCurrentSameThread(int,unsigned) noexcept;
    bool BeginEDM236SequenceSameThread(int) noexcept;
    bool PreflightEDM236OrdinarySameThread(int) noexcept;
    bool BindEDM236RecipeSameThread() noexcept;
    bool ConsumeEDM236ConfirmationSameThread(int) noexcept;
    bool BindEDM236ParentEpochSameThread(MotionExecutionEpoch,std::uint64_t,int) noexcept;
    bool FinishEDM236ParentSameThread();
    bool ConsumeEDM236ParentReleaseSameThread();
    static bool IsEDM173BracketShapeValid(const NCBlock&) noexcept;
    static bool IsEDM173OrbitBlockShapeValid(const NCBlock&) noexcept;
    bool IsEDM173BracketBlockSameThread(const NCBlock&) noexcept;
    bool IsEDM173OrbitAllowedSameThread(const NCBlock&) noexcept;
    bool IsEDM173TerminalBlockAllowedSameThread(const NCBlock&) noexcept;
    bool FreezeEDM173TranslationSameThread();
    bool PreflightEDM173ProgramSameThread(int) noexcept;
    bool FreezeEDM179CoordinatesSameThread();
    bool IsEDM179CoordinateCandidateSameThread(const NCParsedBlock&,int) noexcept;
    bool MatchesEDM179CoordinatesSameThread(const NCParsedBlock&,const NCBlock&,int) noexcept;
    bool BindEDM173RecipeSameThread() noexcept;
    bool GuardEDM173BlockSameThread(const NCBlock&,int,int);
    WaitConditionFunc StartEDM173SameThread(const NCBlock&);
    WaitConditionFunc StartEDM173OrbitSameThread(const NCBlock&);
    bool WaitEDM173SameThread();
    bool IsEDM173RuntimeCompleteSameThread() noexcept;
    void ServiceEDM173SameThread() noexcept;

    // Cutter nominal contour is distinct from the accepted physical tool centre.
    // Only a validated program/ledger commit advances this tail. HOLD retains it;
    // invalidation/RESET retires it, so an interrupted contour cannot be resumed.
    struct CutterLineState
    {
        std::array<double, 8U> nominal{}, stagedNominal{};
        std::array<double, 8U> physicalTail{};
        std::array<double, 2U> expectedNext{}, stagedNext{}; // canonical (u,v), not physical XY
        NCPathCoreCutterPrimitive expectedPrimitive{}, stagedPrimitive{}, stagedNextPrimitive{};
        NCPathCoreCutterContourOutput stagedGeometry{};
        std::uint64_t stagedRun = 0ULL, stagedCache = 0ULL, stagedGeneration = 0ULL, stagedDispatch = 0ULL;
        int stagedPC = -1;
        int plane = 17, stagedPlane = 17;
        int distanceMode = 90, stagedDistanceMode = 90;
        int polarMode = 15, stagedPolarMode = 15;
        std::uint64_t run = 0ULL, cache = 0ULL, generation = 0ULL;
        std::uint64_t commit = 0ULL, dispatch = 0ULL;
        int nextPC = -1, stagedNextPC = -1;
        bool valid = false, staged = false, terminal = false, stagedTerminal = false;
        bool leadOutRequired = false;
    } m_cutterLine{};
    static bool IsCutterContourBlockShapeValid(const NCBlock& block, int unitsMode, int planeCode = 17, bool polar = false, int distanceMode = 90) noexcept;
    // G91 cutter and G40 lead-out use the committed NOMINAL contour tail,
    // not the already offset Motion tail. This preview never commits state.
    bool PreviewCutterIncrementalEndpointSameThread(const NCBlock& block,
        std::array<double, 8U>& endpoint) const noexcept;
    // Literal G90 G16 endpoints and a G40 lead-out use one source identity.
    // Sparse G01 and PARTIAL G02/G03 infer omitted words only from the
    // accepted NOMINAL tail. Full circles retain exact complete authored
    // pairs in both the preceding line and circle, plus their seam proof.
    bool PreviewCutterPolarEndpointSameThread(const NCBlock& block,
        std::array<double, 8U>& endpoint) const noexcept;
    // BASE-PLANE-33: Cartesian G90 G01 and G40 lead-out decode a missing
    // absolute word from the accepted NOMINAL tail, never the cutter tail.
    bool PreviewCutterAbsoluteLineEndpointSameThread(const NCBlock& block,
        std::array<double, 8U>& endpoint) const noexcept;
    bool PreviewCutterAbsoluteEndpointSameThread(const NCBlock& block,
        std::array<double, 8U>& endpoint) const noexcept;
    bool BuildCutterContourSameThread(const NCBlock& block, int sourcePC,
        std::uint64_t run, std::uint64_t cache, std::uint64_t dispatch,
        std::array<double, 8U>& endpoint, std::array<double, 2U>& nativeCenterOffset, int& direction);
    bool CommitCutterContourSameThread(std::uint64_t run, std::uint64_t cache,
        std::uint64_t dispatch, std::uint64_t commit, std::uint64_t generation,
        int sourcePC, const std::array<double, 8U>& physicalEnd) noexcept;
    void LogCutterContourSameThread(std::uint64_t run, std::uint64_t dispatch, int sourcePC) const noexcept;

    // EDM94: NC-owned bracket; ordinary G1 owns every motion block/receipt.
    struct EDM94NCState
    {
        // FIX8: NC-owned immutable completed-receipt wait. RT owns the
        // continuous incoming-axis readiness dwell; this stores no stop proof.
        struct FeedBoundary
        {
            MotionExecutionIdentity identity{};
            std::array<double, 6U> endPulse{};
            std::uint64_t dispatch = 0ULL, commit = 0ULL, sequence = 0ULL, translation = 0ULL;
            std::uint64_t firstNowUs = 0ULL, lastNowUs = 0ULL, lastTick = 0ULL;
            unsigned polls = 0U;
        } boundary{};
        EDM94::Feedback feedback{};
        MotionOwnerLease lease{};
        MotionExecutionEpoch armEpoch = MOTION_EXECUTION_EPOCH_INVALID;
        std::array<std::array<double, 6U>, 16U> increment{};
        std::array<double, 16U> feed{};
        std::array<std::uint8_t, 16U> authoredGCode{}; // EDM153: immutable accepted row kind; no inferred fixed schedule.
        std::array<int, 18U> pc{};
        std::array<int, 16U> selectorPC{}; // P129: one explicit P131 before each physical row.
        std::uint64_t session = 0ULL, run = 0ULL, cache = 0ULL, armDispatch = 0ULL;
        std::uint64_t inspectedCache = 0ULL, lastTick = 0ULL;
        unsigned moves = 0U, next = 0U, polls = 0U;
        int armPC = -1;
        bool program = false, latched = false, armPending = false, ready = false;
        bool finishPending = false, complete = false, cancelled = false;
        bool resetSeen = false, resetCommitted = false, everArmed = false;
        bool releaseRequested = false, terminalLogged = false, rtFaultReported = false;
        MotionOwnerLease completionIdleLease{};
        MotionExecutionEpoch completionEpoch = MOTION_EXECUTION_EPOCH_INVALID;
        MotionOwnerGeneration completionNoneGeneration = MOTION_OWNER_GENERATION_INVALID;
        std::uint64_t completionSafetyProvenance = 0ULL;
        std::uint64_t completionAlarmSafetyIntent = 0ULL;
        std::uint32_t completionAlarmUpdate = 0U;
        bool normalEndCommitted = false, completionReleaseRequested = false;
        // EDM95: the RT source controls only the next authored G1 boundary.
        // Neither a read nor this NC wait consumes the one-use RT permit.
        EDM95::Feedback gapFeedback{};
        MotionExecutionEpoch gapWaitEpoch = MOTION_EXECUTION_EPOCH_INVALID;
        std::uint64_t gapWaitFirstUs = 0ULL, gapWaitLastUs = 0ULL, gapWaitLastTick = 0ULL;
        std::uint64_t gapLoggedAccepted = 0ULL, gapLoggedPhase = 0ULL;
        unsigned gapWaitStep = 0U, gapWaitPolls = 0U;
        bool gapBoundaryProfile = false, gapWaiting = false, gapPermitReady = false;
        // EDM96 reuses the existing immutable source-wait clock only while
        // arming. Feedback is read locally; no trajectory lives in NC state.
        bool gapSegmentProfile = false;
        // EDM97: authored Q/R/S are immutable for this arm and every feed.
        EDM97::Tuning gapTuning{};
        bool gapGainProfile = false;
        // EDM98 adds fresh near-reference noise to the same frozen arm.
        bool gapNoiseProfile = false;
        // EDM99 qualifies sustained low voltage by capture time and suppresses short pulses.
        bool gapBurstProfile = false;
        // EDM100: eight authored segments retain the same capture-time burst servo.
        bool gapContinuousProfile = false;
        // EDM102: only literal P99/P100 selects the exact sixteen-segment bracket.
        bool gapEnduranceProfile = false;
        // EDM104: P101/P102 permits eight independently authored closed pairs.
        bool gapPairedProfile = false;
        // EDM105: P103/P104 adds a bounded command-scalar flush to each outward segment.
        bool gapFlushProfile = false;
        // EDM107-115: P109/P111/P113/P115/P117/P119/P121/P123/P125/P127 freeze bounded flush parameters for this arm.
        EDM107::FlushProfile gapFlushParameters{};
        bool gapFlushParameterized = false;
        bool gapCommonPath = false; // P115/P117/P119/P121/P123 use actual common G01 mapping.
        bool gapB2CrossSegment = false; // P117/P118: one B2; P119 through P124: two via gapB2Repeat.
        bool gapB2Repeat = false; // P119 through P124: two events on the third/fifth G01.
        bool gapCurveGeometry = false; // P121 through P124: numerical curve fixture and actual G01 shadows.
        bool gapCurveRuntime = false; // P123/P124: RT curve observation only; no physical arc authority.
        bool gapHistoryServo = false; // P158/P160: GAP-driven retained geometry; NC dispatch never reverses.
        bool gapWorkTime = false; // P174/P176: frozen E5 controls the shared flush clock.
        bool gapPhysicalAd = false; // P170/P172: actual AD drives the guarded shared GAP history.
        bool gapHistoryMode = false; // P166/P168: shared GAP history with coordinated modal B excursions.
        unsigned gapHistoryArm = 0U;
        bool gapPhysicalCurve = false; // P125/P126 and P127/P128: explicit physical G17 ARC2 and six-axis G01.
        bool gapModeFlush = false; // P129/P130 and P132/P133: independent B0/B1/B2 per row.
        bool gapModeInterruption = false; // P134/P135 return or P136/P137 retreat HOLD; RESET required.
        unsigned gapModeInterruptionArm = 0U; // Explicit profile selector; never inferred from parity.
        EDM116::Fixture gapModeFixture = EDM116::Fixture::Canonical116; // Frozen by arm preflight; survives ledger reset.
        bool gapCurveB2 = false; // P127/P128 only: two physical ARC2/LINEAR6 B2 excursions.
        // First-flush cancellation: default P105/P107 or parameterized P111/P113; zero selects full cycle.
        unsigned gapFlushInterruptArm = 0U;
        std::uint64_t gapFlushInterruptSampleTick = 0ULL, gapFlushInterruptEpoch = 0ULL;
        bool gapFlushInterruptRequested = false;
    } m_edm94{};
    // FIX3: FIX2 adds one 224-byte first-fault snapshot to cached Feedback.
    // Preserve the original bracket budget and its fixed authored capacities.
    static_assert(sizeof(EDM94::FaultAxisDiagnostic) <= 224U,
        "EDM158 first-fault axis snapshot remains within its fixed storage budget.");
    static_assert(sizeof(EDM94NCState) <= 3584U + sizeof(EDM94::FaultAxisDiagnostic),
        "EDM102 bounded NC bracket plus one bounded first-fault snapshot.");
    static_assert(std::tuple_size<decltype(EDM94NCState::increment)>::value == 16U &&
        sizeof(EDM94NCState::increment) == 16U * 6U * sizeof(double) &&
        std::tuple_size<decltype(EDM94NCState::feed)>::value == 16U &&
        std::tuple_size<decltype(EDM94NCState::authoredGCode)>::value == 16U &&
        std::tuple_size<decltype(EDM94NCState::pc)>::value == 18U &&
        std::tuple_size<decltype(EDM94NCState::selectorPC)>::value == 16U,
        "EDM102 bounded NC bracket retains sixteen authored increments and eighteen PCs.");
    // Persistent NC workspace; never construct/copy the retained ledger on the RTSS stack.
    struct EDM109NCState
    {
        EDM109::CompletedLedger ledger{};
        EDM109::B2Plan plan{};
        EDM109::Line line{};
        EDM109::Source source{};
        EDM109::Completion completion{};
        EDM109::Feedback feedback{};
        std::array<std::uint64_t, 6U> configFingerprint{}, mappingFingerprint{};
        std::uint64_t plans = 0ULL, mappedSegments = 0ULL, lastMappingTick = 0ULL;
    } m_edm109{};
    static_assert(sizeof(EDM109NCState) <= 12288U, "EDM109 NC completed-path workspace remains fixed and off-stack.");
    struct EDM110NCState
    {
        EDM110::CompletionToken token{};
        EDM110::MotionFeedback feedback{}, first{};
        bool complete = false, firstRetained = false;
    } m_edm110{};
    static_assert(sizeof(EDM110NCState) <= 1024U, "EDM110 NC token and evidence stay small and off-stack.");
    struct EDM112NCState
    {
        EDM112::Workspace workspace{};
        EDM112::Result result{};
        std::uint64_t session = 0ULL, run = 0ULL, cache = 0ULL, ownerGeneration = 0ULL;
        bool valid = false;
    } m_edm112{};
    static_assert(sizeof(EDM112NCState) <= 8192U, "EDM112 curve fixture storage remains fixed and off-stack.");
    struct EDM113NCState
    {
        EDM113::Feedback feedback{}, retained{};
        unsigned acknowledgedRows = 0U;
        bool failureLogged = false; // Diagnostic only; reset with the session evidence.
    } m_edm113{};
    static_assert(sizeof(EDM113NCState) <= 1536U, "EDM113 RT evidence remains fixed and off-stack.");
    bool IsEDM113RuntimeCurrentSameThread(unsigned completed,
        std::uint64_t mappingTick = 0ULL) noexcept;
    void LogEDM113RuntimeSameThread() const noexcept;
    struct EDM114NCState
    {
        EDM114::Feedback feedback{}, retained{};
        std::uint64_t completionTick = 0ULL, completionCommit = 0ULL;
        unsigned acknowledgedRows = 0U, arcFlushRows = 0U;
        bool failureLogged = false;
    } m_edm114{};
    static_assert(sizeof(EDM114NCState) <= 1280U, "EDM114 completed execution evidence remains fixed and off-stack.");
    struct EDM126NCState
    {
        NCTranslationSnapshot initialTranslation{};
        std::uint64_t initialBoundaryTick = 0ULL, initialBoundaryUs = 0ULL;
        bool initialBoundaryReady = false, initialTranslationValid = false, initialBoundaryLogged = false;
    } m_edm126{};
    static_assert(sizeof(EDM126NCState) <= 1024U, "EDM126 bounded NC readiness evidence; trajectory stays in RT.");
    bool WaitEDM126InitialBoundarySameThread() noexcept;
    bool IsEDM126CurrentSameThread(unsigned completed) const noexcept;
    void LogEDM126SameThread(const char* event) const noexcept;
    struct EDM130NCState
    {
        EDM130::Recipe recipe{};
        EDM130::WorkEvidence retainedWork{};
        std::array<unsigned, EDM116::ModeCount> retainedModeEvents{};
        std::uint64_t loggedTriggers = 0ULL, loggedCompletions = 0ULL;
        std::uint32_t loggedFlushPhase = 0U, loggedSpeedStage = 0U; // EDM137 observer only.
        bool bound = false, retainedRowEvent = false;
    } m_edm130{};
    bool PreflightEDM158VisibleTravelSameThread() noexcept;
    bool PreflightEDM159XYZVisibleTravelSameThread() noexcept;
    bool PreflightEDM167SixVisibleTravelSameThread() noexcept;
    bool PreflightEDM160BoundedTravelSameThread() noexcept;
    bool BindEDM130WorkTimeSameThread() noexcept;
    bool IsEDM130RecipePreambleSameThread(const NCParsedBlock& block, int pc) const noexcept;
    bool IsEDM130CurrentSameThread(unsigned completed, EDM146::Failure* observation = nullptr) const noexcept;
    void LogEDM130SameThread(const char* event, unsigned step) const noexcept;
    struct EDM147NCState
    {
        std::uint64_t session=0ULL,started=0ULL,completed=0ULL,qualified=0ULL,interrupted=0ULL;
        bool lowPrompted=false,restorePrompted=false,invalidLogged=false;
    } m_edm147{};
    void ServiceEDM147PhysicalGapSameThread() noexcept;
    void LogEDM147PhysicalGapSameThread(const char* event) const noexcept;
    // EDM140: NC-only exact local bookkeeping plan; no RT geometry authority.
    struct EDM140NCState
    {
        std::array<EDM140::Specification, EDM140::AssignmentCapacity> specifications{};
        std::array<int, EDM140::AssignmentCapacity> pc{};
        std::array<unsigned, EDM140::AssignmentCapacity> afterRows{};
        std::array<double, 2U> values{};
        std::uint64_t session = 0ULL, run = 0ULL, cache = 0ULL;
        std::uint64_t armEpoch = 0ULL, ownerGeneration = 0ULL, lastCommit = 0ULL;
        unsigned count = 0U, next = 0U, definedMask = 0U;
        bool sealed = false;
    } m_edm140{};
    static_assert(sizeof(EDM140NCState) <= 768U, "EDM140 bounded NC local bookkeeping plan.");
    bool IsEDM140AssignmentCandidateSameThread(const NCParsedBlock& block, int pc) const noexcept;
    bool AuthorizeEDM140AssignmentSameThread(const NCParsedBlock& block, int pc) noexcept;
    bool ValidateEDM140AssignmentSameThread(const NCParsedBlock& block, int pc,
        const NCMacroAssignmentCommit& assignment) const noexcept;
    bool CompleteEDM140AssignmentSameThread(const NCParsedBlock& block, int pc,
        const NCMacroAssignmentCommit& assignment, const NCProgramCommitSnapshot& commit) noexcept;
    struct EDM141NCState
    {
        std::array<EDM141::Row, EDM141::RowCapacity> rows{};
        std::array<double, EDM140::AssignmentCapacity> assignmentValues{};
        unsigned plannedRows = 0U, expressionRows = 0U, verifiedRows = 0U;
    } m_edm141{};
    static_assert(sizeof(EDM141NCState) <= 16384U, "EDM141 bounded NC frozen geometry provenance.");
    bool IsEDM141MotionCandidateSameThread(const NCParsedBlock& block, int pc) noexcept;
    bool MatchesEDM141MotionSameThread(const NCParsedBlock& parsed, const NCBlock& resolved, int pc) noexcept;
    struct EDM129NCState
    {
        EDM129::Binding sourceBinding{};
        bool sourceBound = false;
    } m_edm129{};
    static_assert(sizeof(EDM129NCState) <= 384U, "EDM129 immutable physical source admission evidence.");
    bool IsEDM129SourceCurrentSameThread(const EDM126::MotionFeedback* history = nullptr, EDM146::Failure* observation = nullptr) const noexcept;
    bool IsEDM129CurrentSameThread(unsigned completed) const noexcept;
    bool AuthorizeEDM129SameThread(const NCBlock& block, int gcode, const std::array<double, 2U>& center) noexcept;
    bool RetainEDM129CompletedSameThread(const EDM94::Feedback& guard) noexcept;
    void LogEDM129SameThread(const char* event, unsigned step) const noexcept;
    bool IsEDM128CurrentSameThread(unsigned completed) const noexcept;
    bool AuthorizeEDM128SameThread(const NCBlock& block, int gcode, const std::array<double, 2U>& center) noexcept;
    bool RetainEDM128CompletedSameThread(const EDM94::Feedback& guard) noexcept;
    void LogEDM128SameThread(const char* event, unsigned step) const noexcept;
    struct EDM115NCState
    {
        EDM115::CompletionToken token{};
        std::array<EDM115::CompletionToken, 2U> tokens{};
        std::array<EDM114::Feedback, 2U> previousRows{}, triggerRows{};
        EDM115::MotionFeedback feedback{};
        std::array<EDM115::MotionFeedback, 2U> receipts{};
        std::array<std::uint64_t, 2U> completionTick{}, completionUs{}, completionCommit{};
        unsigned retainedEvents = 0U;
        bool failureLogged = false;
    } m_edm115{};
    static_assert(sizeof(EDM115NCState) <= 8192U, "EDM115 two completed event receipts remain fixed and off-stack.");
    struct EDM127NCState
    {
        std::array<EDM116::Mode, 16U> expectedMode{};
        std::array<int, 16U> expectedOriginPC{};
        std::array<std::uint64_t, 16U> expectedOriginRevision{};
        std::array<bool, 16U> authoredInline{};
        EDM127::Selection current{}, pending{};
        int lastPC = -1;
        std::uint64_t lastDispatch = 0ULL;
        unsigned explicitRows = 0U, inheritedRows = 0U, standaloneSelections = 0U;
    } m_edm127{};
    static_assert(sizeof(EDM127NCState) <= 384U, "EDM127 bounded NC modal plan and committed selection.");
    bool IsEDM127SelectionBoundarySameThread(int pc) noexcept;
    bool CheckEDM146SelectionBoundarySameThread(int pc, EDM146::Failure& observation) noexcept;
    bool PrepareEDM127RowSameThread(const NCBlock& block) noexcept;
    bool ProcessEDM127BlockSameThread(const NCBlock& input, NCBlock& geometry, bool& settingOnly) noexcept;
    void LogEDM127SameThread(const char* event, unsigned step) const noexcept;
    struct EDM116NCState
    {
        std::array<EDM116::Policy, 16U> policies{}, completedPolicies{};
        std::array<EDM114::Source, 16U> completedSources{};
        std::array<std::uint64_t, 16U> issuedDispatch{}, issuedEpoch{};
        EDM115::CompletionToken token{};
        std::array<EDM115::CompletionToken, 2U> tokens{};
        std::array<EDM114::Feedback, 2U> previousRows{};
        std::array<EDM114::Feedback, 8U> triggerRows{};
        EDM116::MotionFeedback feedback{};
        std::array<EDM116::MotionFeedback, 8U> receipts{};
        std::array<std::uint64_t, 8U> completionTick{}, completionUs{}, completionCommit{};
        NCTranslationSnapshot initialTranslation{};
        std::uint64_t initialBoundaryTick = 0ULL, initialBoundaryUs = 0ULL;
        unsigned selected = 0U, consumed = 0U, acknowledgedRows = 0U, retainedEvents = 0U;
        bool pending = false, failureLogged = false;
        bool initialBoundaryReady = false, initialTranslationValid = false, initialBoundaryLogged = false;
    } m_edm116{};
    static_assert(sizeof(EDM116NCState) <= 18432U, "EDM116 sixteen source/policy readbacks and eight physical receipts remain fixed and off-stack.");
    bool WaitEDM116InitialBoundarySameThread() noexcept;
    bool IsEDM116SelectorCurrentSameThread(const NCBlock& block) noexcept;
    bool CommitEDM116ModeSameThread(const NCBlock& block) noexcept;
    bool BuildEDM116CompletionTokenSameThread(unsigned step) noexcept;
    bool AuthorizeEDM116SameThread(const NCBlock& block, int gcode, const std::array<double, 2U>& center) noexcept;
    bool IsEDM116CurrentSameThread(unsigned completed) noexcept;
    bool IsEDM116ReceiptSameThread(const EDM116::MotionFeedback& feedback, unsigned ordinal,
        const EDM114::Feedback& trigger, std::uint64_t completionTick, std::uint64_t completionUs) const noexcept;
    bool RetainEDM116CompletedSameThread(const EDM94::Feedback& guard) noexcept;
    void LogEDM116SameThread(const char* event) const noexcept;
    struct EDM118NCState
    {
        EDM116::Policy requestedPolicy{};
        EDM114::Source requestedSource{}, requestedPrevious{};
        EDM115::Feedback requestSample{};
        EDM118::Feedback feedback{};
        std::uint64_t session = 0ULL, run = 0ULL, cache = 0ULL, armEpoch = 0ULL, ownerGeneration = 0ULL;
        std::uint64_t lastFeedbackTick = 0ULL;
        unsigned polls = 0U, armP = 0U;
        bool requested = false, targetMissed = false, terminalLogged = false, stopPassed = false;
        bool resetInterrupted = false, releasedLogged = false;
    } m_edm118{};
    static_assert(sizeof(EDM118NCState) <= 4096U, "EDM118 bounded retained HOLD evidence; survives cancellation and reset ledger invalidation.");
    bool ServiceEDM118InterruptionSameThread(bool freshPhysical) noexcept;
    void RequestEDM118HoldSameThread(bool targetReached, const char* reason) noexcept;
    void LogEDM118SameThread(const char* event, const char* reason) const noexcept;
    bool BuildEDM115CompletionTokenSameThread(unsigned step) noexcept;
    bool IsEDM115CurrentSameThread(unsigned completed) noexcept;
    bool IsEDM115ReceiptSameThread(const EDM115::MotionFeedback& feedback, unsigned ordinal,
        const EDM114::Feedback& trigger, std::uint64_t completionTick, std::uint64_t completionUs) const noexcept;
    bool RetainEDM115CompletedSameThread(const EDM94::Feedback& guard) noexcept;
    void LogEDM115SameThread(const char* event) const noexcept;
    bool GuardEDM114ArcSameThread(const NCBlock& block) noexcept;
    bool IsEDM114CurrentSameThread(unsigned completed) noexcept;
    bool RetainEDM114CompletedSameThread(const EDM94::Feedback& guard) noexcept;
    void LogEDM114SameThread(const char* event) const noexcept;
    bool WaitEDM114ArcBoundarySameThread();
    bool WaitEDM94BoundaryProofSameThread(int sourceLine);
    bool RunEDM112GeometrySameThread() noexcept;
    bool IsEDM112GeometryCurrentSameThread(bool requireComplete) const noexcept;
    bool BuildEDM110CompletionTokenSameThread(unsigned step) noexcept;
    bool IsEDM110ReceiptSameThread(const EDM110::MotionFeedback& feedback, unsigned step,
        const EDM94::Feedback& guard) const noexcept;
    void LogEDM110ReceiptSameThread(const EDM110::MotionFeedback& feedback) const noexcept;
    bool IsEDM110CompleteSameThread(bool log) noexcept;
    void LogEDM110SameThread(const char* event) const noexcept;
    void InvalidateEDM109CommonPathSameThread(const char* reason) noexcept;
    bool RetainEDM109CompletedSameThread(const EDM94::Feedback& observed) noexcept;
    bool IsEDM109CompleteSameThread() noexcept;
    struct EDM149Confirmation
    {
        std::uint64_t run=0ULL,cache=0ULL,dispatch=0ULL,startRequests=0ULL;
        int armPC=-1;
        unsigned arm=0U;
        bool waiting=false,confirmed=false;
    } m_edm149Confirmation{};
    bool IsEDM149ConfirmationBlockSameThread(const NCParsedBlock& block, int pc) const noexcept;
    void CaptureEDM149ConfirmationSameThread(int pc, NCBlockDispatchId dispatch) noexcept;
    void CommitEDM149ConfirmationResumeSameThread() noexcept;
    bool ConsumeEDM149ConfirmationSameThread(int armPC) noexcept;
    std::uint64_t m_edm94Serial = 0ULL;
    bool IsEDM94TranslationBracketAllowedSameThread(const NCBlock& block) noexcept;
    bool InspectEDM94ProgramSameThread() noexcept;
    bool PreflightEDM94ProgramSameThread(int armPC) noexcept;
    bool GuardEDM94BlockSameThread(const NCBlock& block, int pc, int line);
    bool GuardEDM94FeedSameThread(const NCBlock& block) noexcept;
    WaitConditionFunc StartEDM94SameThread(const NCBlock& block);
    bool WaitEDM94SameThread();
    bool WaitEDM94FeedBoundarySameThread();
    bool WaitEDM95BoundarySameThread(unsigned step);
    bool WaitEDM96InitialSourceSameThread();
    bool ReadEDM96CompletedSegmentsSameThread(unsigned completed) const noexcept;
    void LogEDM96SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM97SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM98SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM99SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM100SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM102SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM104SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    void LogEDM105SameThread(const char* event, const EDM96::Feedback& feedback) const noexcept;
    bool ServiceEDM106PhaseHoldSameThread(const EDM96::Feedback& feedback) noexcept;
    void LogEDM106InterruptionSameThread(const char* event, const char* reason) const noexcept;
    bool IsEDM97TuningCurrentSameThread(const EDM96::Feedback& feedback) const noexcept;
    struct EDM157NCState
    {
        EDM157::Scope scope{};
        EDM157::Feedback feedback{};
        std::uint64_t holdSequence=0ULL, startFloor=0ULL, resumeStartSequence=0ULL;
        std::uint64_t requestTick=0ULL, lastTick=0ULL;
        // EDM223: one operator START may wait for current zero proof; not an RT request.
        std::uint64_t startIntentSequence=0ULL, startIntentTick=0ULL, startIntentUs=0ULL;
        bool startIntentPending=false;
        std::uint64_t compoundCommit=0ULL; // EDM199 immutable NC parent commit.
        std::uint64_t safetyProvenance=0ULL, alarmIntent=0ULL;
        std::uint32_t alarmUpdate=0U;
        int pc=-1;
        bool active=false, resumePending=false, readyLogged=false;
    } m_edm157{};
    std::uint64_t m_edm157HoldSerial=0ULL;
    std::uint64_t m_edm165AutoHoldSession=0ULL;
    std::uint64_t m_edm168AutoHoldResumedSession=0ULL;
    // EDM200 checkpoint belongs to the immutable G76 parent and requested HOLD.
    struct EDM200AutoHoldState
    {
        EDM157::Scope scope{};
        std::uint64_t compoundCommit=0ULL,holdSequence=0ULL,eventIndex=0ULL,resumeStartSequence=0ULL;
        bool queued=false,resumed=false;
    } m_edm200{};
    struct EDM169NCState
    {
        std::uint64_t session=0ULL,requestSequence=0ULL,inputSequence=0ULL,loggedInputSequence=0ULL;
        double voltageV=0.0;
        bool appliedLogged=false;
    } m_edm169{};
    bool IsEDM169ManualScopeCurrentSameThread() const noexcept;
    bool QueueEDM169ManualVoltageSameThread(double voltageV,std::uint64_t inputSequence) noexcept;
    void ServiceEDM169ManualVoltageSameThread(bool feedbackCurrent) noexcept;
    bool IsEDM199G76PauseScopeCurrentSameThread(const EDM157::Scope& scope) noexcept;
    bool IsEDM157ScopeCurrentSameThread(const EDM157::Scope& scope) noexcept;
    bool CaptureEDM157ScopeSameThread(EDM157::Scope& scope) noexcept;
    bool TryHoldEDM157SameThread() noexcept;
    bool TryResumeEDM157SameThread() noexcept;
    bool TryRetainEDM223StartSameThread() noexcept;
    void ServiceEDM223StartIntentSameThread(bool feedbackCurrent) noexcept;
    bool ServiceEDM157SameThread(bool feedbackCurrent);
    void ServiceEDM165AutoFlushHoldSameThread(bool feedbackCurrent);
    void ServiceEDM200AutoFlushHoldSameThread(bool feedbackCurrent);
    void ServiceEDM217AutoNominalHoldSameThread(bool feedbackCurrent);
    void ServiceEDM218AutoCenterFlushHoldSameThread(bool feedbackCurrent);
    bool IsEDM200AutoHoldCheckpointCompleteSameThread() const noexcept;
    bool IsEDM168AutoHoldCheckpointCompleteSameThread() const noexcept;
    void LogEDM157SameThread(const char* event, const char* reason) const noexcept;
    void ServiceEDM94SameThread();
    void CompleteEDM94ProgramEndSameThread(const NCProgramEndGateSnapshot& end,
        MotionExecutionEpoch executionEpoch) noexcept;
    bool IsEDM94CompletionOwnerSameThread(const MotionOwnerLease& owner) const noexcept;
    bool IsEDM94CompletionSelectionCurrentSameThread() const noexcept;
    bool IsEDM94CompletionStartIdentityCurrentSameThread() const noexcept;
    bool HasEDM94CompletionReleaseAcknowledgementSameThread(const EDM94::Feedback& feedback) const noexcept;
    bool ConsumeEDM94CompletionReleaseSameThread(const EDM94::Feedback& feedback) noexcept;
    void CancelEDM94SameThread(const char* reason) noexcept;
    void ResetEDM94SameThread() noexcept;
    void ReleaseEDM94AfterResetSameThread() noexcept;
    void RejectEDM94SameThread(const char* reason, int line);
    void LogEDM94SameThread(const char* event, const char* reason) const noexcept;
    void LogEDM101RecoverySameThread(const char* event, const char* reason) const noexcept;

    // EDM103: NC-thread observations survive bracket/cache replacement. Never
    // read by admission, motion or recovery guards. Counts saturate, not wrap.
    struct EDM103AuditRecord
    {
        std::uint64_t count = 0ULL, sequence = 0ULL, rx = 0ULL;
        std::uint64_t session = 0ULL, run = 0ULL, cache = 0ULL, tick = 0ULL;
        unsigned epoch = 0U, ownerGeneration = 0U, state = 0U, flags = 0U;
    };
    struct EDM103AuditState
    {
        // ARM, manual HOLD, pre-RESET START, pending-release START,
        // normal release, RESET release, LOAD commit, fresh START commit.
        std::array<EDM103AuditRecord, 8U> record{};
        std::uint64_t sequence = 0ULL;
    };
    mutable EDM103AuditState m_edm103Audit{};
    static_assert(sizeof(EDM103AuditState) <= 768U, "EDM103 diagnostic storage is fixed.");
    void ObserveEDM103LifecycleSameThread(const char* event, const char* reason) const noexcept;
    void ObserveEDM103RunSameThread(bool load, unsigned originState) noexcept;
    void LogEDM103AcceptanceSameThread() const noexcept;

    // BX-FEED-BEGIN: fixed startup-owned G01 state, distinct from V1 G00 history.
    MotionFeedLineWorkspace m_pathFeedMotion{};
    std::unique_ptr<MotionEccentricCProducerWorkspace> m_eccentricProducer;
    std::vector<int> m_pathFeedAxes = std::vector<int>(3U, 0);
    std::vector<double> m_pathFeedTargets = std::vector<double>(3U, 0.0);
    std::array<double, 8U> m_pathFeedWCS{}, m_pathFeedCandidate{};
    std::array<bool, 8U> m_pathFeedProgrammed{};
    struct PathFeedState
    {
        CncFeedValueSnapshot capturedFeed{};
        // BASE79J: original literal F; ZC uses Z mm/min, C-only deg/min.
        double eccentricProgrammedFeed = 0.0;
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        MotionFeedbackSequence lastSequence = 0ULL;
        std::uint32_t submitted = 0U, accepted = 0U, started = 0U, done = 0U;
        std::uint32_t rejected = 0U, failed = 0U, code = 0U;
        int sourcePC = -1, sourceLine = 0;
        bool armed = false, pending = false, bound = false, consumerAccepted = false;
        bool consumerStarted = false, completed = false, explicitFeed = false;
        bool invalidatedByGoto = false; // Diagnostic cause only; never a motion permit.
    } m_pathFeed{};
    // BASE-PLANE-5: explicit XYZ G00/G01, Cartesian or G90 plane-polar; no P/Q/extra axes.
    static bool IsPathCoreBasePlaneLinearBlockShapeValid(const NCBlock& block,
        int unitsMode, bool polar = false, int plane = 17) noexcept;
    static bool IsPathCoreFeedBlockShapeValid(const NCBlock& block,
        bool allowMissingFeed = false, int unitsMode = 21, bool polar = false, int plane = 17) noexcept;
    bool IsPathCoreFeedInputOmission(const NCBlock& block) const noexcept;
    bool IsCutterContourEndAllowedSameThread(int sourceLine);
    bool IsPathCoreFeedConfigurationValid() noexcept;
    int OrdinaryFeedReadinessAlarm(bool arc, bool buffered) noexcept;
    void ArmPathCoreFeedSameThread() noexcept;
    void InvalidatePathCoreFeedSameThread(bool byGoto = false) noexcept;
    void ValidatePathCoreFeedSameThread();
    void BeginPathCoreFeedCaptureSameThread(const NCBlock& block,
        NCBlockDispatchId dispatchId) noexcept;
    WaitConditionFunc StartPathCoreFeedSameThread(const NCBlock& block);
    WaitConditionFunc StartPathCoreRotaryFeedSameThread(const NCBlock& block);
    WaitConditionFunc StartPathCoreEccentricCFeedSameThread(const NCBlock& block);
    WaitConditionFunc StartPathCoreZCFeedSameThread(const NCBlock& block);
    WaitConditionFunc StartPathCoreXYZCFeedSameThread(const NCBlock& block);
    bool IsXYZCFeedProfileCurrentSameThread() const noexcept;
    bool IsEccentricCFeedProfileCurrentSameThread() const noexcept;
    bool IsEccentricCFeedReceiptCurrentSameThread() const noexcept;
    bool IsEDM149ZFeedSameThread() const noexcept;
    bool IsEDM149ZFeedBlockSameThread(const NCBlock& block) const noexcept;
    bool IsEDM150XYZFeedSameThread() const noexcept;
    bool IsEDM150XYZFeedBlockSameThread(const NCBlock& block) const noexcept;
    bool IsEDM154SparseFeedSameThread() const noexcept;
    bool IsEDM154SparseFeedBlockSameThread(const NCBlock& block) const noexcept;
    WaitConditionFunc StartPathCoreXYZCUVFeedSameThread(const NCBlock& block);
    bool IsXYZCUVFeedProfileCurrentSameThread() const noexcept;
    void CommitPathCoreFeedCaptureSameThread(NCBlockDispatchId dispatchId,
        const MotionProgramBlockCapture& capture, const NCProgramCommitSnapshot& commit,
        bool committed, bool ledgerFound, const NCBlockLifecycleSnapshot& ledger,
        int sourcePC, int sourceLine);
    void ObservePathCoreFeedFeedbackSameThread(const MotionFeedbackEvent& event,
        bool ledgerAccepted);
    bool CompletePathCoreFeedSameThread();
    void RejectPathCoreFeedSameThread(std::uint32_t code, int alarmCode);
    void FinalizePathCoreFeedSameThread() noexcept;
    void LogPathCoreFeedSameThread(const char* phase) const noexcept;
    void LogPathCoreFeedGeometrySameThread() const noexcept;
    // DG: four immutable mixed receipts; unmarked arcs remain on their original callback.
    struct CncFeedFlight
    {
        MotionFeedLineReceipt receipt{};
        MotionFeedArcReceipt arcReceipt{};
        bool arc = false;
        const MotionExecutionIdentity& Identity() const noexcept
        {
            return arc ? arcReceipt.identity : receipt.identity;
        }
        const MotionOwnerLease& OwnerLease() const noexcept
        {
            return arc ? arcReceipt.ownerLease : receipt.ownerLease;
        }
        std::uint32_t ValidAxisMask() const noexcept
        {
            return arc ? arcReceipt.validAxisMask : receipt.validAxisMask;
        }
        void Invalidate() noexcept { receipt.valid = false; arcReceipt.valid = false; }
        NCBlockDispatchId dispatch = 0ULL;
        std::uint64_t commit = 0ULL;
        MotionFeedbackSequence lastSequence = 0ULL;
        int pc = -1, line = 0;
        bool accepted = false, started = false;
    };
    struct CncFeedQueue
    {
        std::array<CncFeedFlight, 4U> flights{};
        MotionCncPathTail tail{};
        NCBlock candidate{}, nextCandidate{};
        CncFeedValueSnapshot candidateFeed{};
        std::uint64_t run = 0ULL, cache = 0ULL, chain = 0ULL, eventSequence = 0ULL;
        std::uint32_t head = 0U, count = 0U, mask = 0U, peak = 0U;
        std::uint32_t submitted = 0U, accepted = 0U, started = 0U, done = 0U;
        std::uint32_t revoked = 0U, failures = 0U;
        int nextPC = -1, selectedPC = -1;
        bool active = false, selected = false, capacityLogged = false, drainLogged = false;
        bool faulted = false;
        void Clear() noexcept
        {
            // Clear caller-owned storage without a full queue automatic copy.
            for (auto& row : flights)
            {
                row.receipt.Clear(); row.arcReceipt.Clear(); row.arc = false;
                row.dispatch = row.commit = row.lastSequence = 0ULL;
                row.pc = -1; row.line = 0; row.accepted = row.started = false;
            }
            tail.Clear(); candidate = NCBlock{}; nextCandidate = NCBlock{};
            candidateFeed = CncFeedValueSnapshot{};
            run = cache = chain = eventSequence = 0ULL;
            head = count = mask = peak = submitted = accepted = started = done = revoked = failures = 0U;
            nextPC = selectedPC = -1;
            active = selected = capacityLogged = drainLogged = faulted = false;
        }
    } m_cncFeed{};
    // BASE74 keeps one six-axis proof per existing heap-owned receipt row.
    // Its sizeof includes the bounded G90 raw targets and three rotary policies.
    // Four-row capacity stays fixed; geometry owns its separate value-size bound.
    static_assert(sizeof(CncFeedFlight) <= 2248U + sizeof(NCXYZCFeedLineValue) + 8U + sizeof(NCXYZCUVFeedLineValue) + 8U,
        "BASE74 mixed receipt row storage budget changed.");
    static_assert(sizeof(CncFeedQueue) <= 10016U + 4U * (sizeof(NCXYZCFeedLineValue) + 8U + sizeof(NCXYZCUVFeedLineValue) + 8U),
        "BASE74 NC-owned mixed queue storage budget changed.");
    static bool IsCncPathQueuedBlockShapeValid(const NCBlock& block, int unitsMode = 21, bool polar = false) noexcept;
    bool IsCncFeedScopeSameThread() noexcept;
    bool PrepareCncFeedDispatchSameThread(const NCParsedBlock* parsed, int pc);
    bool IsCncFeedSelectedBlockSameThread(const NCBlock& block) const noexcept;
    bool DrainCncFeedSameThread();
    void CommitCncFeedSameThread();
    void CommitCncArcSameThread();
    void ObserveCncFeedFeedbackSameThread(const MotionFeedbackEvent& event, bool ledgerAccepted);
    void ValidateCncFeedSameThread();
    void InvalidateCncFeedSameThread() noexcept;
    void RejectCncFeedSameThread(const char* reason, int line);
    void LogCncFeedSameThread(const char* phase, const CncFeedFlight* row = nullptr) noexcept;
    // BX-FEED-END

    // BY-ARC-BEGIN: fixed NC-owned arc workspace, separate from G01 and G00.
    MotionFeedArcWorkspace m_pathArcMotion{};
    MotionCommand m_pathArcCommand{};
    std::array<double, 2U> m_pathArcCenterOffset{};
    std::array<double, 8U> m_pathArcWCS{}, m_pathArcCandidate{};
    std::array<bool, 8U> m_pathArcProgrammed{};
    struct PathArcState
    {
        CncFeedValueSnapshot capturedFeed{};
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        MotionFeedbackSequence lastSequence = 0ULL;
        std::uint32_t submitted = 0U, accepted = 0U, started = 0U, done = 0U;
        std::uint32_t rejected = 0U, failed = 0U, code = 0U;
        int sourcePC = -1, sourceLine = 0;
        bool armed = false, pending = false, bound = false, consumerAccepted = false;
        bool consumerStarted = false, completed = false, explicitArc = false;
        bool invalidatedByGoto = false; // Diagnostic cause only; never a motion permit.
    } m_pathArc{};
    static bool IsPathCoreArcBlockShapeValid(const NCBlock& block,
        bool allowMissingFeed = false, int unitsMode = 21, bool polar = false, int plane = 17,
        bool allowPlanarPolarRadius = false, bool allowSparsePolarRadius = false) noexcept;
    bool IsPathCoreArcInputOmission(const NCBlock& block) const noexcept;
    bool IsPathCoreArcConfigurationValid() noexcept;
    void ArmPathCoreArcSameThread() noexcept;
    void InvalidatePathCoreArcSameThread(bool byGoto = false) noexcept;
    void ValidatePathCoreArcSameThread();
    void BeginPathCoreArcCaptureSameThread(const NCBlock& block,
        NCBlockDispatchId dispatchId) noexcept;
    WaitConditionFunc StartPathCoreArcSameThread(const NCBlock& block);
    void CommitPathCoreArcCaptureSameThread(NCBlockDispatchId dispatchId,
        const MotionProgramBlockCapture& capture, const NCProgramCommitSnapshot& commit,
        bool committed, bool ledgerFound, const NCBlockLifecycleSnapshot& ledger,
        int sourcePC, int sourceLine);
    void ObservePathCoreArcFeedbackSameThread(const MotionFeedbackEvent& event,
        bool ledgerAccepted);
    bool CompletePathCoreArcSameThread();
    void RejectPathCoreArcSameThread(std::uint32_t code, int alarmCode);
    void FinalizePathCoreArcSameThread() noexcept;
    void LogPathCoreArcSameThread(const char* phase) const noexcept;
    void LogPathCoreArcGeometrySameThread() const noexcept;
    // BY-ARC-END

    // BZ-REPLAY-BEGIN: 16 immutable completed G01/arc rows and one live receipt.
    NCPathCoreRetainedPath m_pathReplayStore{};
    NCPathCoreRetainedGeometry m_pathReplayGeometry{};
    MotionPathCoreRetainedWorkspace m_pathReplayMotion{};
    MotionCommand m_pathReplayCommand{};
    std::array<double, 8U> m_pathReplayPulsePerMM{}, m_pathReplayRotaryModulo{};
    struct PathReplaySource
    {
        MotionExecutionIdentity identity{};
        std::uint64_t dispatch = 0ULL, commit = 0ULL;
        std::uint64_t translationGeneration = 0ULL;
        int sourcePC = -1, sourceLine = 0;
    };
    std::array<PathReplaySource, 16U> m_pathReplaySource{};
    MotionOwnerLease m_pathReplayLease{};
    struct PathReplayState
    {
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        MotionFeedbackSequence lastSequence = 0ULL;
        std::uint32_t submitted = 0U, accepted = 0U, started = 0U, done = 0U;
        std::uint32_t rejected = 0U, failed = 0U, code = 0U;
        std::uint32_t command = 0U, ordinal = 0U;
        int sourcePC = -1, sourceLine = 0;
        double feedMMMin = 0.0;
        double requestedD = 0.0, appliedD = 0.0, startU = 0.0, endU = 0.0;
        bool armed = false, pending = false, bound = false, consumerAccepted = false;
        bool consumerStarted = false, completed = false, reverse = false, explicitReplay = false;
        bool distanceMode = false, capped = false;
    } m_pathReplay{};
    static_assert(sizeof(PathReplaySource) <= 64U, "BZ provenance row storage budget changed.");
    static_assert(sizeof(PathReplayState) <= 144U, "CA live replay state storage budget changed.");
    bool IsPathCoreReplayConfigurationValid() noexcept;
    static bool IsPathCoreReplayBlockShapeValid(const NCBlock& block) noexcept;
    bool IsPathCoreReplayInputOmission(const NCBlock& block) const noexcept;
    void ArmPathCoreReplaySameThread() noexcept;
    void InvalidatePathCoreReplaySameThread() noexcept;
    void ClearPathCoreReplayHistorySameThread() noexcept;
    void ValidatePathCoreReplaySameThread();
    void BeginPathCoreReplayCaptureSameThread(const NCBlock& block, NCBlockDispatchId dispatchId) noexcept;
    void RetainPathCoreFeedSameThread() noexcept;
    void RetainPathCoreArcSameThread() noexcept;
    void AppendPathCoreReplayGeometrySameThread(const MotionExecutionIdentity& identity,
        std::uint32_t validAxisMask, std::uint64_t dispatch, std::uint64_t commit,
        std::uint64_t translationGeneration, int sourcePC, int sourceLine) noexcept;
    WaitConditionFunc StartPathCoreReplaySameThread(const NCBlock& block);
    void CommitPathCoreReplayCaptureSameThread(NCBlockDispatchId dispatchId,
        const MotionProgramBlockCapture& capture, const NCProgramCommitSnapshot& commit,
        bool committed, bool ledgerFound, const NCBlockLifecycleSnapshot& ledger,
        int sourcePC, int sourceLine);
    void ObservePathCoreReplayFeedbackSameThread(const MotionFeedbackEvent& event, bool ledgerAccepted);
    bool CompletePathCoreReplaySameThread();
    void RejectPathCoreReplaySameThread(std::uint32_t code, int alarmCode);
    void FinalizePathCoreReplaySameThread() noexcept;
    void LogPathCoreReplaySameThread(const char* phase) const noexcept;
    void LogPathCoreReplayGeometrySameThread(std::uint32_t ordinal, bool reverse) const noexcept;
    // BZ-REPLAY-END

    // CG-GAP-BEGIN: explicit simulation, fixed NC-owned data; no RT observer.
    void ObserveEDMProcessShadowSameThread(const EDMGapInput::Snapshot& gap) noexcept;
    void LogEDMProcessShadowSameThread() noexcept;
    EDM20::ProcessProfile m_edmProcessProfile{};
    std::array<EDM20::AxisGains, 8> m_edmCncGainBaseline{};
    std::uint64_t m_edmProcessTuningGeneration = 0ULL;
    bool m_edmProcessBootTraceSeen = false;
    EDMProcessShadowSnapshot m_edmProcessShadow{};
    std::array<EDM20::GainResolution, 8> m_edmDischargeGains{}, m_edmFlushGains{};
    EDMGapServo::ShortDetector m_edmIdleShortDetector{}, m_edmMachiningShortDetector{};
    EDMGapServo::ShortResult m_edmIdleShortResult{}, m_edmMachiningShortResult{};
    EDMGapInput::Snapshot m_edmProcessLastGap{};
    EDMGapInput::Snapshot m_edmProcessObservedGap{}; // EDM24: current raw observer input, including invalid identity changes.
    std::uint64_t m_edmProcessLastObservedMs = 0ULL, m_edmProcessLastLogMs = 0ULL;
    std::uint64_t m_edmProcessLastRecipeGeneration = 0ULL;
    std::uint32_t m_edmProcessActiveAxisMask = 0U;
    bool m_edmProcessInstallAttempted = false, m_edmProcessReady = false;
    bool m_edmProcessHaveGap = false, m_edmProcessHaveClock = false;
    bool m_edmProcessNeedFreshSample = true, m_edmProcessLogSeen = false;
    EDMGapInput::Channel m_edmGapChannel{};
    EDM63::ShadowObserver m_edmGapPhysicalShadow{};
    EtherCatMaster* m_edmGapMaster = nullptr;
    std::uint64_t m_edmGapFrequency = 0ULL, m_edmGapLastLogMs = 0ULL;
    EDMGapInput::InputStatus m_edmGapLastLogStatus = EDMGapInput::InputStatus::NotConfigured;
    EDMGap::Band m_edmGapLastLogBand = EDMGap::Band::UNKNOWN;
    bool m_edmGapLogSeen = false;
    EDMGap::Monitor m_gapInput{};
    EDMProcessSimulationTest::Scenario m_edmProcessTest{};
    EDMFeedRetreatSimulationTest::Scenario m_edmFeedRetreatTest{};
    EDMGapAcquisitionSimulationTest::Scenario m_edmAcquisitionTest{};
    EDMVoltageSimulationTest::Scenario m_edmVoltageTest{};
    EDMShortFlushSimulationTest::Scenario m_edmShortFlushTest{};
    EDMAutomaticFlushSimulationTest::Scenario m_edmAutomaticFlushTest{};
    EDMProcessCoordinatorSimulationTest::Scenario m_edmProcessCoordinatorTest{};
    // Catalog vectors are boot-owned heap storage. Declaration order keeps the
    // store alive until all fixed runtime controllers have been destroyed.
    EDMRecipe::CatalogStore m_recipeStore{};
    EDMRecipe::Controller m_recipe{};
    // EDM78: fixed owner-thread scratch; never published or used as RT authority.
    EDMRecipe::Controller m_edmRecipeSequencePreview{};
    // EDM79: one bounded plan per explicit Q2 run; never published to RT.
    struct EDMPhysicalSequencePlanState
    {
        EDM79::Plan plan{};
        std::uint64_t run = 0ULL, cache = 0ULL;
        MotionExecutionEpoch epoch = MOTION_EXECUTION_EPOCH_INVALID;
        MotionOwnerLease lease{};
        int firstPC = -1;
        unsigned next = 0U;
        NCBlockDispatchId dispatch = NC_BLOCK_DISPATCH_ID_INVALID;
        bool legPending = false;
        // EDM80: exact authored terminal marker; request acceptance is not completion.
        int terminalPC = -1;
        NCBlockDispatchId terminalDispatch = NC_BLOCK_DISPATCH_ID_INVALID;
    } m_edmPhysicalSequencePlan{};
    static_assert(sizeof(EDMPhysicalSequencePlanState) <= 5248U, "EDM79 plan is bounded NC-owned storage.");
    void InvalidateEDMPhysicalSequencePlanSameThread() noexcept;
    EDMRecipeSimulationTest::Scenario m_edmRecipeTest{};
    std::uint64_t m_recipeRun = 0ULL, m_recipeCache = 0ULL;
    MotionOwnerLease m_recipeLease{};
    MotionExecutionEpoch m_recipeEpoch = MOTION_EXECUTION_EPOCH_INVALID;
    // m_recipeIdleSelection means logical-only, including across START/P_END;
    // it carries no program edit or motion authorization.
    bool m_recipeHoldSeen = false, m_recipeIdleSelection = false;
    bool m_recipeStartupSelectionAttempted = false;
    bool m_recipeRecoveryDisplayOnly = false; // Emergency in-memory values require validated disk reload.
    struct RecipeSelectionPrepared
    {
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch = MOTION_EXECUTION_EPOCH_INVALID;
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL;
        std::uint32_t id = 0U;
        int line = 0;
        bool table = false, ready = false;
    } m_recipePrepared{};
    std::uint64_t m_recipeControlGeneration = 1ULL;
    bool m_recipeControlExhausted = false;
    struct RecipeEditPrepared
    {
        EDMRecipeEditContext context{};
        EDMRecipeControl::Request request{};
        NCBlockDispatchId dispatch = NC_BLOCK_DISPATCH_ID_INVALID;
        int sourcePC = -1, line = 0;
        bool ready = false;
    } m_recipeEditPrepared{};
    static bool IsEDMRecipeEditRequest(const NCBlock& block) noexcept;
    static bool IsEDMRecipeEditBlockShapeValid(const NCBlock& block) noexcept;
    static bool DecodeEDMRecipeEditBlock(const NCBlock& block, const NCParsedBlock& parsed,
        EDMRecipeControl::Request& request) noexcept;
    bool IsEDMRecipeStoppedAuthorityCurrentSameThread();
    bool IsEDMRecipeIdleAuthorityCurrentSameThread() const noexcept;
    bool IsEDMRecipeHmiEditAllowedSameThread() const noexcept;
    bool AreEDMRecipeAxesDrainedSameThread() const noexcept;
    void InvalidateEDMRecipeEditContextsSameThread() noexcept;
    void FenceEDMRecipeHoldSameThread() noexcept;
    bool PrepareEDMRecipeEditSameThread(const NCBlock& block, int sourcePC, int line, NCBlockDispatchId dispatch);
    bool CommitEDMRecipeEditSameThread(const NCBlock& block);
    void RejectEDMRecipeEditSameThread(int line, const char* reason, EDMRecipe::Error domainError);
    static bool IsEDMRecipeSelectionRequest(const NCBlock& block) noexcept;
    static bool DecodeEDMRecipeSelectionBlock(const NCBlock& block, bool& table, std::uint32_t& id) noexcept;
    bool IsEDMRecipeStoppedSelectionAllowedSameThread(const NCBlock& block);
    bool PrepareEDMRecipeSelectionSameThread(const NCBlock& block, int sourcePC, int line, NCBlockDispatchId dispatch);
    bool CommitEDMRecipeSelectionSameThread(const NCBlock& block);
    void RejectEDMRecipeSelectionSameThread(int line, const char* reason, int alarmCode = 0);
    void ClearEDMRecipeSelectionSameThread() noexcept;
    void RetainEDMRecipeSelectionSameThread() noexcept;
    void ValidateEDMRecipeSelectionSameThread() noexcept;
    static_assert(sizeof(EDMFeedRetreatSimulationTest::Scenario) <= 2048U,
        "EDM02 must remain fixed NC-owned simulation storage.");
    static_assert(sizeof(EDMProcessSimulationTest::Scenario) <= 1024U,
        "EDM01 process simulation must remain fixed NC-owned storage.");
    static_assert(sizeof(EDMShortFlushSimulationTest::Scenario) <= 4096U,
        "EDM22 must remain bounded NC-owned synthetic storage.");
    static_assert(sizeof(EDMAutomaticFlushSimulationTest::Scenario) <= 8192U,
        "EDM23 must remain bounded NC-owned synthetic storage.");
    static_assert(sizeof(EDMProcessCoordinatorSimulationTest::Scenario) <= 16384U,
        "EDM25 must remain bounded NC-owned synthetic storage.");
    struct GapDryRunState
    {
        MotionOwnerLease lease{};
        MotionExecutionEpoch epoch = MOTION_EXECUTION_EPOCH_INVALID;
        EDMGap::Sample sample{};
        std::uint64_t test = 0ULL, run = 0ULL, cache = 0ULL, dispatch = 0ULL;
        std::uint64_t frequency = 0ULL, lastTicks = 0ULL;
        std::uint64_t phaseStartMs = 0ULL, lastServiceMs = 0ULL, sequence = 0ULL;
        std::uint32_t phase = 0U, passedMask = 0U, observations = 0U, phaseSamples = 0U;
        std::uint32_t restarts = 0U, result = 0U; // result: pending / pass / cancelled / fail.
        int sourceLine = 0;
        bool active = false, paused = false;
        bool coordinatedRTTest = false; // G180 P69..P72 Q1..3: fixture/authored no-output RT composition.
        bool cncRetainedRTTest = false; // G180 P67/P68: actual RT callback, private retained path only.
        bool cncRetainedSimulationTest = false; // G180 P65/P66: NC-owned retained CNC geometry suite.
        bool multiAxisSimulationTest = false; // G180 P63/P64: NC-owned virtual six-axis suite.
        bool processTest = false; // G180 P2; P1 retains its existing input test.
        bool feedRetreatTest = false; // G180 P3: continuous virtual consumer session.
        bool adcShadowTest = false; // G180 P4: adapter contract, no machining input.
        bool voltageTest = false; // G180 P5: installed profile, synthetic virtual voltage only.
        bool recipeTest = false; // G180 P6: independent shadow recipe controller.
        bool shortFlushTest = false; // G180 P7: synthetic short/flush state executor.
        bool automaticFlushTest = false; // G180 P8: independent automatic flush cycle fixtures.
        bool liveAutomaticFlushTest = false; // G180 P9: explicit actual COND/GAP shadow session.
        bool processCoordinatorTest = false; // G180 P10: isolated feed/short/flush coordinator.
        bool liveProcessTest = false; // G180 P11: installed COND/GAP virtual coordinator session.
        bool motionBridgeTest = false; // G180 P12: isolated SIM single-Z admission/receipt contract.
        bool physicalRecipeCaptureTest = false; // G180 P53/P54: PHYSICAL shadow, no axis requests.
        bool physicalRecipeWindowTest = false; // P54: ten-second source/calculation/lifecycle window.
        bool physicalServoRTTest = false; // P55: explicit ten-second Motion RT physical consumer only.
        bool runtimeServoTest = false; // G180 P33/P34: RT SIM servo calculation only.
        bool physicalZFixtureTest = false; // G180 P13/P14/P15: fixed local unloaded physical Z profiles.
    } m_gapDryRun{};
    std::uint64_t m_gapDryRunSerial = 0ULL;
    struct EDMMultiAxisSimulationState
    {
        EDM81::SimulationSuite suite{};
        EDM59::Recipe servo{};
        EDM57::Recipe flush{};
        std::uint64_t startedUs = 0ULL, lastClockUs = 0ULL, lastServiceUs = 0ULL;
        std::uint64_t minimumUs = 0ULL, deadlineUs = 0ULL;
        std::uint32_t stalledPolls = 0U;
        unsigned profile = 63U;
        int sourcePC = -1;
    } m_edmMultiAxisSimulation{};
    static_assert(sizeof(EDMMultiAxisSimulationState) <= 32768U,
        "EDM81 detached simulation must remain bounded NC-owned storage.");
    WaitConditionFunc StartEDMMultiAxisSimulationSameThread(const NCBlock& block);
    bool IsEDMMultiAxisSimulationScopeCurrentSameThread() const noexcept;
    bool IsEDMMultiAxisSimulationRecipeCurrentSameThread() const noexcept;
    void EndEDMMultiAxisSimulationSameThread(bool failed, const char* reason) noexcept;
    void ValidateEDMMultiAxisSimulationSameThread();
    bool ProcessEDMMultiAxisSimulationSameThread();
    struct EDMCNCRetainedSimulationState
    {
        EDM82::SimulationSuite suite{};
        EDM59::Recipe servo{};
        EDM57::Recipe flush{};
        std::uint64_t startedUs = 0ULL, lastClockUs = 0ULL, lastServiceUs = 0ULL;
        std::uint64_t minimumUs = 0ULL, deadlineUs = 0ULL;
        std::uint32_t stalledPolls = 0U;
        bool clockStarted = false;
        unsigned profile = 65U;
        int sourcePC = -1;
    } m_edmCNCRetainedSimulation{};
    static_assert(sizeof(EDMCNCRetainedSimulationState) <= 32768U,
        "EDM82 detached simulation must remain bounded NC-owned storage.");
    WaitConditionFunc StartEDMCNCRetainedSimulationSameThread(const NCBlock& block);
    bool IsEDMCNCRetainedSimulationScopeCurrentSameThread() const noexcept;
    bool IsEDMCNCRetainedSimulationRecipeCurrentSameThread() const noexcept;
    void EndEDMCNCRetainedSimulationSameThread(bool failed, const char* reason) noexcept;
    void ValidateEDMCNCRetainedSimulationSameThread();
    bool ProcessEDMCNCRetainedSimulationSameThread();
    // This control outlives GapDryRunState and RESET. A new fixture cannot
    // start before the exact cancelled RT session has acknowledged quiescence.
    struct EDMCNCRetainedRTControlState
    {
        EDM83RT::Request request{};
        EDM83RT::Feedback feedback{};
        EDM59::Recipe servo{};
        EDM57::Recipe flush{};
        std::uint64_t lastTicks = 0ULL, lastClockUs = 0ULL, lastServiceUs = 0ULL;
        std::uint64_t lastFeedbackUs = 0ULL, lastPublication = 0ULL, lastRTTick = 0ULL;
        std::uint64_t completedPublication = 0ULL, completedTick = 0ULL;
        std::uint64_t completedTerminalTick = 0ULL, completedQuiescentTick = 0ULL, completedSteps = 0ULL;
        std::uint64_t completedModelUs = 0ULL, completedCoverage = 0ULL;
        std::uint64_t cancelPublication = 0ULL, cancelTick = 0ULL, cancelUs = 0ULL;
        std::uint64_t deadlineUs = 0ULL;
        std::uint32_t stalledPolls = 0U;
        bool submitted = false, retirePending = false, retired = true;
        bool completionPending = false, retirementWarning = false;
    } m_edmCNCRetainedRT{};
    WaitConditionFunc StartEDMCNCRetainedRTSameThread(const NCBlock& block);
    bool ReadEDMCNCRetainedRTClockSameThread(std::uint64_t& nowUs) noexcept;
    bool IsEDMCNCRetainedRTScopeCurrentSameThread() const noexcept;
    bool IsEDMCNCRetainedRTRecipeCurrentSameThread() const noexcept;
    void LogEDMCNCRetainedRTSameThread(const char* event, const char* reason) noexcept;
    void EndEDMCNCRetainedRTSameThread(bool failed, const char* reason) noexcept;
    void ServiceEDMCNCRetainedRTRetirementSameThread() noexcept;
    void ValidateEDMCNCRetainedRTSameThread();
    bool ProcessEDMCNCRetainedRTSameThread();
    // Persistent manager-owned catalog lives outside per-session reset storage.
    EDM87::Catalog m_edmToolHeadCatalog{};
    bool m_edmToolHeadCatalogAttempted = false, m_edmToolHeadCatalogReady = false;
    struct EDMCoordinatedRTControlState
    {
        // FIX2: explicit non-throwing construction for in-place reset on VS2019.
        EDMCoordinatedRTControlState() noexcept {}
        EDM84RT::Request request{};
        EDM84RT::FixtureWorkspace workspace{}; // Heap-owned NCManager storage, never a local builder copy.
        EDM85NC::Workspace authoredWorkspace{}; // Never materialize the retained path on the NC stack.
        EDM85NC::Result authoredCapture{};
        EDM84RT::Feedback feedback{}, completedFeedback{};
        EDM90::Config acceptedPreviewConfig{};
        bool machinePreviewSeen = false;
        bool trajectoryCancelLogPending = false, trajectoryCancelFailed = false;
        EDM59::Recipe servo{};
        EDM57::Recipe flush{};
        std::uint64_t lastTicks = 0ULL, lastClockUs = 0ULL, lastServiceUs = 0ULL;
        std::uint64_t lastFeedbackUs = 0ULL, lastPublication = 0ULL, lastRTTick = 0ULL;
        std::uint64_t completedPublication = 0ULL, completedTick = 0ULL;
        std::uint64_t completedTerminalTick = 0ULL, completedQuiescentTick = 0ULL, completedSteps = 0ULL;
        std::uint64_t completedModelUs = 0ULL, completedCoverage = 0ULL;
        std::uint64_t cancelPublication = 0ULL, cancelTick = 0ULL, cancelUs = 0ULL;
        std::uint64_t deadlineUs = 0ULL;
        std::uint32_t stalledPolls = 0U;
        unsigned lastLoggedKernelState = (std::numeric_limits<unsigned>::max)();
        unsigned excursionLogCount = 0U;
        bool submitted = false, retirePending = false, retired = true;
        bool completionPending = false, retirementWarning = false;
    } m_edmCoordinatedRT{};
    bool IsEDMCoordinatedRTM30ContinuationSameThread() const noexcept;
    void LogEDMCoordinatedRTStartupStageSameThread(const char* stage) noexcept;
    WaitConditionFunc StartEDMCoordinatedRTSameThread(const NCBlock& block);
    bool ReadEDMCoordinatedRTClockSameThread(std::uint64_t& nowUs) noexcept;
    bool IsEDMCoordinatedRTScopeCurrentSameThread() const noexcept;
    bool IsEDMCoordinatedRTRecipeCurrentSameThread() const noexcept;
    void LogEDMCoordinatedRTSameThread(const char* event, const char* reason) noexcept;
    void EndEDMCoordinatedRTSameThread(bool failed, const char* reason) noexcept;
    void ServiceEDMCoordinatedRTRetirementSameThread() noexcept;
    void ValidateEDMCoordinatedRTSameThread();
    bool ProcessEDMCoordinatedRTSameThread();
    struct EDMPhysicalRecipeCaptureState
    {
        EDM67::CaptureReceipt receipt{};
        std::uint64_t submittedUs = 0ULL, lastClockUs = 0ULL;
        std::uint32_t stalledPolls = 0U;
    } m_edmPhysicalRecipeCapture{};
    static_assert(sizeof(EDMPhysicalRecipeCaptureState) <= 1600U,
        "EDM67 NC-only recipe receipt storage must remain bounded.");
    EDM68::WindowReceipt m_edmPhysicalRecipeWindow{};
    bool ProcessEDMPhysicalRecipeWindowSameThread();
    WaitConditionFunc StartEDMPhysicalRecipeCaptureSameThread(const NCBlock& block);
    bool ProcessEDMPhysicalRecipeCaptureSameThread();
    void ValidateEDMPhysicalRecipeCaptureSameThread();
    void EndEDMPhysicalRecipeCaptureSameThread(bool failed, const char* reason) noexcept;
    struct EDMPhysicalServoRTControlState
    {
        EDM69::Request request{};
        EDM69::Feedback feedback{};
        std::uint64_t submittedUs = 0ULL, lastClockUs = 0ULL, lastFreshUs = 0ULL;
        std::uint64_t terminalPublication = 0ULL, terminalObservedTick = 0ULL;
        std::uint64_t terminalIdentityTick = 0ULL, zeroIdentityTick = 0ULL;
        std::uint64_t retireStartedUs = 0ULL;
        std::uint32_t stalledPolls = 0U, retirePolls = 0U;
        bool issued = false, retirePending = false, retired = false, completed = false;
        bool retireTimeoutReported = false;
    } m_edmPhysicalServoRT{};
    static_assert(sizeof(EDMPhysicalServoRTControlState) <= 2048U,
        "EDM69 physical RT NC control storage must remain bounded.");
    WaitConditionFunc StartEDMPhysicalServoRTSameThread(const NCBlock& block);
    bool IsEDMPhysicalServoScopeCurrentSameThread() const noexcept;
    void ValidateEDMPhysicalServoRTSameThread();
    bool ProcessEDMPhysicalServoRTSameThread();
    void EndEDMPhysicalServoRTSameThread(bool failed, const char* reason) noexcept;
    void ServiceEDMPhysicalServoRetirementSameThread() noexcept;
    struct EDMGapServoRTControlState
    {
        EDM55RT::Scope scope{};
        EDM55RT::Feedback feedback{};
        EDM55RT::Profile profile = EDM55RT::Profile::Normal;
        std::uint64_t startedUs = 0ULL, lastClockUs = 0ULL, lastFreshUs = 0ULL;
        std::uint64_t admissionStartUs = 0ULL, admissionCheckUs = 0ULL;
        std::uint64_t resumeWaitUs = 0ULL, authorityWaitUs = 0ULL;
        std::uint64_t terminalPublication = 0ULL, terminalObservedTick = 0ULL;
        std::uint64_t terminalIdentityTick = 0ULL, zeroIdentityTick = 0ULL;
        std::uint32_t restartCount = 0U, admissionStalledPolls = 0U;
        std::uint32_t stalledPolls = 0U, loggedStage = (std::numeric_limits<std::uint32_t>::max)();
        bool ackLogged = false, retirePending = false, retired = false;
        bool admissionPending = false; // No RT request has been issued for this scope.
    } m_edmGapServoRT{};
    static_assert(sizeof(EDMGapServoRTControlState) <= 1024U,
        "EDM55 NC supervision must remain bounded.");

    // EDM24_FIX1: START may follow this scan's HOLD observer. Admission waits
    // for a new RUN sample, without stepping the retained virtual cycle.
    struct EDMLiveAutomaticFlushResumeState
    {
        EDMGapInput::Snapshot gapFloor{};
        std::uint64_t startMs = 0ULL, lastClockMs = 0ULL;
        std::uint64_t configRevision = 0ULL, recipeGeneration = 0ULL;
        std::uint32_t stalledCalls = 0U;
        bool pending = false;
    } m_edmLiveAutomaticFlushResume{};
    EDMLiveAutomaticFlushResumeState m_edmLiveProcessResume{};
    EDMLiveAutomaticFlushResumeState m_edmLiveProcessReceiptWait{};
    static_assert(sizeof(EDMLiveAutomaticFlushResumeState) <= 512U,
        "EDM24 resume admission must remain fixed bounded storage.");
    EDM24::LiveAutomaticFlushSession m_edmLiveAutomaticFlush{};
    EDM23::RecipeBindingSnapshot m_edmLiveAutomaticFlushBinding{};
    std::uint64_t m_edmLiveAutomaticFlushLogMs = 0ULL, m_edmLiveAutomaticFlushClockMs = 0ULL;
    std::uint64_t m_edmLiveAutomaticFlushLoggedCycles = 0ULL;
    std::uint8_t m_edmLiveAutomaticFlushLoggedState = 255U, m_edmLiveAutomaticFlushLoggedReason = 255U;
    std::uint8_t m_edmLiveAutomaticFlushLoggedCycleState = 255U;
    static_assert(sizeof(EDM24::LiveAutomaticFlushSession) <= 8192U, "EDM24 live shadow storage must remain bounded.");
    EDM26::LiveProcessSession m_edmLiveProcess{};
    EDM46::IntentAdapter m_edmProcessMotionIntent{};
    EDM47::ShadowExecution m_edmProcessExecution{};
    struct EDMRTShadowControlState
    {
        EDM46::Scope scope{};
        EDM47::Packet submitted{};
        EDM48::Feedback feedback{};
        std::uint64_t lastFeedbackMs = 0ULL, lastPollMs = 0ULL, logMs = 0ULL;
        bool observed = false, current = false, cancelled = false, cancelPending = false;
        bool drainSubmitted = false, completedLogged = false;
    };
    EDMRTShadowControlState m_edmRTShadowControl{};
    static_assert(sizeof(EDMRTShadowControlState) <= 2048U,
        "EDM48 NC readback must remain bounded.");
    static_assert(sizeof(EDM47::ShadowExecution) <= 8192U,
        "EDM47 local execution handoff storage must remain bounded.");
    static_assert(sizeof(EDM46::IntentAdapter) <= 2048U,
        "EDM46 intent storage must remain fixed and bounded.");
    EDM26::ProcessRecipeBinding m_edmLiveProcessBinding{};
    std::uint64_t m_edmLiveProcessLogMs = 0ULL, m_edmLiveProcessClockMs = 0ULL;
    std::uint64_t m_edmLiveProcessLoggedCycles = 0ULL;
    std::uint8_t m_edmLiveProcessLoggedState = 255U, m_edmLiveProcessLoggedReason = 255U;
    std::uint8_t m_edmLiveProcessLoggedCycleState = 255U, m_edmLiveProcessLoggedAction = 255U;
    bool m_edmLiveProcessConfigLogPending = false;
    static_assert(sizeof(EDM26::LiveProcessSession) <= 12288U, "EDM26 live process storage must remain bounded.");
    EDMMotionReplaySimulationTest::Scenario m_edmMotionReplay{};
    std::uint64_t m_edmMotionReplayClockMs = 0ULL, m_edmMotionReplayLogMs = 0ULL;
    std::uint64_t m_edmMotionReplayReceiptStartMs = 0ULL, m_edmMotionReplayReceiptClockMs = 0ULL;
    std::uint32_t m_edmMotionReplayReceiptStalledCalls = 0U;
    std::uint8_t m_edmMotionReplayLoggedAction = 255U, m_edmMotionReplayLoggedAdmission = 255U;
    bool m_edmMotionReplayPreflightPending = false, m_edmMotionReplayReceiptPending = false;
    static_assert(sizeof(EDMMotionReplaySimulationTest::Scenario) <= 16384U, "EDM27 SIM bridge storage must remain bounded.");
    static_assert(sizeof(GapDryRunState) + sizeof(EDMGap::Monitor) <= 512U,
        "CG fixed NC storage budget changed.");
    static bool IsGapDryRunBlockShapeValid(const NCBlock& block) noexcept;
    WaitConditionFunc StartGapDryRunSameThread(const NCBlock& block);
    static bool WaitForGapDryRunCallback(NCManager* nc);
    bool ProcessGapDryRunSameThread();
    WaitConditionFunc StartEDMGapServoRTSameThread(const NCBlock& block);
    bool ProcessEDMGapServoRTSameThread();
    void ValidateEDMGapServoRTSameThread();
    bool RestartEDMGapServoRTSameThread(std::uint64_t nowUs);
    bool ReadEDMGapServoClockSameThread(std::uint64_t& nowUs) noexcept;
    bool IsEDMGapServoRunReadySameThread(std::uint64_t* reasonMask = nullptr,
        MotionStopSettleSnapshot* diagnostic = nullptr) const noexcept;
    void LogEDMGapServoAdmissionSameThread(EDM55RT::Profile profile, std::uint64_t mask,
        const MotionStopSettleSnapshot& diagnostic, const char* reason) noexcept;
    void PrepareEDMGapServoAdmissionSameThread(std::uint64_t nowUs);
    bool IsEDMGapServoScopeCurrentSameThread(bool allowHold) const noexcept;
    void PauseEDMGapServoRTSameThread(const char* reason) noexcept;
    void EndEDMGapServoRTSameThread(bool failed, const char* reason) noexcept;
    void ServiceEDMGapServoRetirementSameThread() noexcept;
    void LogEDMGapServoRTSameThread(const char* event, const char* reason) noexcept;

    bool ProcessEDMProcessDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMFeedRetreatDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMAcquisitionDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMVoltageDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMRecipeDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMShortFlushDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMAutomaticFlushDryRunCaseSameThread(std::uint64_t nowMs);
    bool ProcessEDMCoordinatorDryRunCaseSameThread(std::uint64_t nowMs);
    bool IsEDMCoordinatorAuthorityCurrentSameThread() noexcept;
    enum class EDMLiveProcessReceiptStatus : std::uint8_t { Ready, Wait, Invalid };
    enum class EDMZFixturePhase : std::uint8_t
    { PreArm, ArmPending, Positive, Negative, ShortStop, ShortRearm, Origin, FinalStop, Disarm, Receipt, Finished, Cancelled, Retreat, ShortClearWait };
    struct EDMZFixtureState
    {
        EDM28::Scope scope{};
        EDM28::Config config{};
        EDM28::Feedback feedback{};
        EDMZFixturePhase phase = EDMZFixturePhase::PreArm;
        EDMZFixturePhase armNextPhase = EDMZFixturePhase::Positive;
        EDM28::RequestKind pendingKind = EDM28::RequestKind::Arm;
        std::uint64_t requestSequence = 0ULL, pendingSequence = 0ULL;
        std::uint64_t windowStartMs = 0ULL, phaseStartMs = 0ULL, lastClockMs = 0ULL, logMs = 0ULL;
        std::uint64_t lastFreshMs = 0ULL;
        // EDM60-FIX1: observation-only NC logging cost; never a watchdog refresh.
        std::uint64_t lastDynamicLogEndMs = 0ULL, lastDynamicLogDurationMs = 0ULL;
        std::uint64_t publicationFloor = 0ULL, tickFloor = 0ULL, appliedTick = 0ULL;
        std::uint64_t receiptPublication = 0ULL, receiptTick = 0ULL, receiptUs = 0ULL, receiptProof = 0ULL;
        std::uint64_t resetStartMs = 0ULL;
        std::uint64_t resumeStartMs = 0ULL;
        std::uint64_t shortStopProof = 0ULL, shortStopProofTick = 0ULL;
        std::uint64_t shortStopAppliedSequence = 0ULL, shortStopAppliedTick = 0ULL, shortStopAppliedMonotonicUs = 0ULL;
        std::uint64_t shortSourceTest = 0ULL; // P17 immutable injection identity across HOLD windows.
        std::uint64_t endpointProofSequence = 0ULL, endpointAppliedSequence = 0ULL, endpointAppliedTick = 0ULL, endpointAppliedMonotonicUs = 0ULL;
        std::uint64_t terminalStopAppliedSequence = 0ULL, terminalStopAppliedTick = 0ULL, terminalStopAppliedMonotonicUs = 0ULL;
        std::uint8_t endpointProofKind = 0U; // P17: 1 exact Held Stop, 2 exact Retreat Position.
        EDM37::GapShortFixture gapShort{}; // P21 recovery / P22 persistent SIM detector.
        bool gapShortLow = false;
        // P23 owns a fresh finite script after each proved HOLD restart.
        EDM28::Config gapCurveConfig{};
        bool gapCurveProfile = false, curveTerminalHold = false, curvePreArmHold = false;
        bool terminalResumeFloorSet = false; // EDM49: one new source baseline per terminal HOLD.
        std::uint64_t curvePreArmSequence = 0ULL;
        std::uint8_t curveStep = 0U;
        std::uint32_t curvePositions = 0U, curveZeros = 0U;
        std::uint64_t curveLastTick = 0ULL, curveLastUs = 0ULL;
        std::uint64_t curveSequence = 0ULL, curveSourceTick = 0ULL, curveSourceUs = 0ULL;
        std::uint64_t curveBoundaryProof = 0ULL, curveZeroStartUs = 0ULL, curveZeroStartTick = 0ULL;
        double curveVoltage = 60.0, curveSignedMmMin = 0.0, curveTargetMm = 0.0, curveAppliedVoltage = 0.0;

        // P24 keeps the old applied Position and the later change sample distinct.
        bool gapCurveReplanProfile = false, replanLaunchCounted = false;
        std::uint32_t replanInterrupts = 0U, replanReturns = 0U;
        double replanLaunchActual = 0.0, replanLaunchCommand = 0.0, replanLaunchPlanning = 0.0;
        std::uint64_t replanChangeTick = 0ULL, replanChangeUs = 0ULL, replanPriorProof = 0ULL;
        double replanChangeVoltage = 0.0, replanChangeMmMin = 0.0;
        std::uint64_t replanPositionSequence = 0ULL, replanPositionTick = 0ULL, replanPositionUs = 0ULL;
        std::uint64_t replanPositionSourceTick = 0ULL, replanPositionSourceUs = 0ULL;
        double replanPositionVoltage = 0.0, replanPositionMmMin = 0.0, replanPositionTargetMm = 0.0;
        std::uint64_t replanStopSequence = 0ULL, replanStopTick = 0ULL, replanStopUs = 0ULL, replanStopProof = 0ULL;
        // A never-applied first Arm may inherit only this exact retired fault
        // receipt through priority queue cancellation during pre-arm HOLD.
        std::uint64_t replanRetiredFaultSession = 0ULL;
        std::uint64_t replanRetiredFaultDisarmSequence = 0ULL, replanRetiredFaultDisarmTick = 0ULL, replanRetiredFaultDisarmUs = 0ULL;
        std::uint64_t replanRetiredFaultStopSequence = 0ULL, replanRetiredFaultStopTick = 0ULL, replanRetiredFaultStopUs = 0ULL;
        EDM28::Reason replanRetiredFaultReason = EDM28::Reason::None;

        // EDM38: admission and sample identity survive HOLD. Only the detector
        // observation chain is rebuilt once after formal stop/current authority.
        EDM28::Config gapPersistentConfig{};
        bool gapPersistentProfile = false, gapPersistentResumeObserved = false;
        std::uint64_t gapPersistentLastTick = 0ULL, gapPersistentLastUs = 0ULL;
        std::uint64_t gapPersistentEntryUs = 0ULL;
        std::uint64_t gapClearProof = 0ULL, gapClearAppliedSequence = 0ULL, gapClearAppliedTick = 0ULL, gapClearAppliedUs = 0ULL;
        std::uint64_t gapClearPublication = 0ULL, gapClearTick = 0ULL, gapClearUs = 0ULL, gapClearHighUs = 0ULL;
        double gapClearTargetPulse = 0.0;
        bool persistentShortLatched = false; // P17/P22; cleared by a new fully admitted session.
        std::uint8_t operatorWindowQ = 0U; // EDM33: explicit P17 Q2/Q3 only; no-Q behavior stays unchanged.
        bool operatorWindowActive = false, operatorWindowConsumed = false;
        std::uint64_t operatorWindowStartMs = 0ULL, operatorWindowProof = 0ULL;
        std::uint64_t operatorWindowStopSequence = 0ULL, operatorWindowStopTick = 0ULL, operatorWindowStopUs = 0ULL;
        double originPulse = 0.0;
        double shortStopMaxPulse = 0.0; // P16 formal stopped max(actual, command, planning).
        std::uint32_t cycles = 0U, stalledCalls = 0U, resetPolls = 0U;
        std::uint32_t simulatedShortStops = 0U, verifiedShortClears = 0U, verifiedRetreats = 0U;
        bool pending = false, originPinned = false, motionApplied = false, shortDone = false, beginPending = true;
        bool cleanupPending = false, resetPending = false, resetReleased = false, resetBypass = false;
        // EDM45: bounded NC-only cleanup observations; never motion/proof authority.
        std::uint32_t cleanupPolls = 0U, cleanupReadBlocked = 0U, cleanupScopeBlocked = 0U;
        std::uint32_t cleanupWaitStop = 0U, cleanupWaitReceipt = 0U, cleanupSubmitFailed = 0U, cleanupSubmitted = 0U;
        // Last service outcome: 0 none, 1 read, 2 scope, 3 stop, 4 receipt,
        // 5 submit failed, 6 submitted, 7 exact completion.
        std::uint8_t cleanupLastBlock = 0U;
        bool cleanupTimeoutLogged = false;
        // EDM35 FIX1: retire failed fixture intent into a bounded visible alarm.
        bool failureAlarmPending = false;
        std::uint64_t failureStartMs = 0ULL;
        std::uint32_t failurePolls = 0U;
        std::uint8_t failureRtReason = 0U;
        char failureReason[48]{};
    } m_edmZFixture{};
    std::uint64_t m_edmZFixtureSessionSerial = 0ULL;
    // Four retained Config copies include the frozen recipe and P56 physical request.
    static_assert(sizeof(EDMZFixtureState) <= 2976U + 4U * sizeof(EDM59::Recipe) + 4U * sizeof(EDM69::Request) + sizeof(EDM70::Proof), "EDM28/57/58/59 NC fixture and immutable recipe storage remain bounded.");
    WaitConditionFunc StartEDMZFixtureSameThread(const NCBlock& block);
    bool IsEDMZFixtureM30ContinuationSameThread() const noexcept;
    bool ProcessEDMZFixtureSameThread();
    bool ProcessEDMPersistentShortSameThread();
    struct EDMGapShortReplanState
    {
        EDM28::Profile profile = EDM28::Profile::P13Unloaded;
        bool active = false, persistent = false, shortIntent = false, pendingClear = false;
        bool recovering = false, terminalAlarm = false, entryProven = false, clearProven = false;
        bool originStopPending = false, terminalResumeObserved = false;
        std::uint32_t entries = 0U, clears = 0U;
        std::uint64_t lowTick = 0ULL, lowUs = 0ULL, highTick = 0ULL, highUs = 0ULL;
        std::uint64_t entryTick = 0ULL, entryUs = 0ULL, clearTick = 0ULL, clearUs = 0ULL;
    } m_edmGapShortReplan{};
    static_assert(sizeof(EDMGapShortReplanState) <= 512U, "EDM41 NC state must remain bounded.");
    // EDM42 keeps the first Position receipt distinct from subsequent feed receipts.
    struct EDMGapFeedUpdateState
    {
        EDMGapShortReplanState shortState{};
        std::uint32_t updates = 0U, legUpdates = 0U;
        std::uint64_t launchSequence = 0ULL, launchTick = 0ULL, launchUs = 0ULL;
        std::uint64_t launchSourceTick = 0ULL, launchSourceUs = 0ULL;
        std::uint64_t acceptedSequence = 0ULL, acceptedTick = 0ULL, acceptedUs = 0ULL;
        double launchVoltage = 0.0, launchMmMin = 0.0, launchTargetMm = 0.0;
        double acceptedActual = 0.0, acceptedCommand = 0.0, acceptedPlanning = 0.0;
        std::uint64_t acceptedSourceTick = 0ULL, acceptedSourceUs = 0ULL;
        double acceptedVoltage = 0.0, acceptedMmMin = 0.0, acceptedTargetMm = 0.0;
    } m_edmGapFeedUpdate{};
    static_assert(sizeof(EDMGapFeedUpdateState) <= 768U, "EDM42 NC state must remain bounded.");
    struct EDMGapRapidSpeedProof
    {
        std::uint64_t launchSequence = 0ULL, launchTick = 0ULL, launchUs = 0ULL;
        std::uint64_t startTick = 0ULL, startUs = 0ULL, endTick = 0ULL, endUs = 0ULL;
        double startActual = 0.0, startCommand = 0.0, startPlanning = 0.0;
        double endActual = 0.0, endCommand = 0.0, endPlanning = 0.0;
        double actualMmS = 0.0, commandMmS = 0.0, planningMmS = 0.0, cmdMmS = 0.0, pdoMmS = 0.0;
        std::uint32_t samples = 0U;
        bool proven = false;
    };
    // EDM56/57/58 retain the physical shell/origin; each ServoStart sequence is
    // a new RT controller generation. No NC generated speed or position loop.
    struct EDMGapDynamicState
    {
        EDM28::Config frozenConfig{};
        EDM56::Feedback terminal{};
        std::uint64_t admissionStartMs = 0ULL, authorityWaitMs = 0ULL, rtAuthorityWaitMs = 0ULL;
        std::uint64_t validationClockMs = 0ULL;
        std::uint64_t generation = 0ULL, armSequence = 0ULL;
        std::uint64_t startedTick = 0ULL, startedUs = 0ULL;
        std::uint64_t lastSourceTick = 0ULL, lastSourceUs = 0ULL;
        std::uint32_t loggedPhase = (std::numeric_limits<std::uint32_t>::max)(), validationStalled = 0U;
        std::uint32_t loggedFlushPhase = (std::numeric_limits<std::uint32_t>::max)();
        // EDM59 FIX1 DIAG1: NC-only print cadence, never motion/proof authority.
        std::uint64_t originDiagLastEntryUs = 0ULL, originDiagLastLogUs = 0ULL;
        bool loggedFlushBlocked = false;
        bool active = false, admissionPending = false, armIssued = false;
        bool acknowledged = false, terminalObserved = false;
        // EDM77: NC-only opt-in and last successful physical release receipt.
        bool sequenceMode = false;
        bool strictSequenceMode = false; // EDM79 Q2, fits existing NC-only padding.
        std::uint64_t sequenceReceiptPublication = 0ULL, sequenceReceiptTick = 0ULL, sequenceReceiptUs = 0ULL;
    } m_edmGapDynamic{};
    static_assert(sizeof(EDMGapDynamicState) <= 1056U + sizeof(EDM69::Request), "EDM77 NC supervision, frozen recipe and release receipt remain bounded.");
    WaitConditionFunc StartEDMGapDynamicSameThread(const NCBlock& block);
    bool IsEDMPhysicalSequenceBoundarySameThread() noexcept;
    bool IsEDMPhysicalSequenceReleaseCurrentSameThread(NCBlockDispatchId nextDispatch,
        std::uint64_t& receiptAgeUs) noexcept;
    bool ValidateEDMPhysicalSequenceEndSameThread(NCProgramEndCause cause,
        int sourcePC, int sourceLineNumber, NCBlockDispatchId markerDispatchId,
        bool finalCheck) noexcept;
    void CommitEDMPhysicalSequenceEndSameThread() noexcept;
    bool ProcessEDMGapDynamicSameThread();
    void ValidateEDMGapDynamicSameThread();
    void PauseEDMGapDynamicSameThread(const char* reason) noexcept;
    bool IsEDMGapDynamicConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapDynamicRetiredFaultSameThread() const noexcept;
    bool ObserveEDMGapDynamicRetiredFaultSameThread() noexcept;
    bool IsEDMGapDynamicStoppedSameThread() const noexcept;
    bool IsEDMGapDynamicTerminalSameThread() const noexcept;
    EDM49::Result EvaluateEDMGapDynamicCompletionSameThread(EDM49::Stage stage) const noexcept;
    void LogEDMGapDynamicAdmissionSameThread(std::uint64_t mask,
        const MotionStopSettleSnapshot& raw, const char* reason) noexcept;
    void LogEDMGapDynamicSameThread(const char* event, const char* result, const char* reason) noexcept;
    void LogEDMGapFlushSameThread(const char* event) noexcept;
    void LogEDMGapOriginSettleSameThread(const char* event, bool force) noexcept;

    struct EDMGapRapidState
    {
        EDMGapShortReplanState shortState{};
        EDMGapRapidSpeedProof speed{};
        std::uint32_t advanceProofs = 0U, retreatProofs = 0U;
        bool stopSourceRestarted = false;
    } m_edmGapRapid{};
    static_assert(sizeof(EDMGapRapidState) <= 768U, "EDM43 NC state must remain bounded.");
    bool ProcessEDMGapRapidFixtureSameThread();
    bool IsEDMGapRapidConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapRapidRetiredFaultSameThread() const noexcept;
    EDM49::Result EvaluateEDMGapRapidCompletionSameThread(EDM49::Stage stage) const noexcept;
    bool IsEDMGapRapidCompletionProfileSameThread() const noexcept;
    bool IsEDMGapRapidReleasedSameThread() const noexcept;
    void LogEDMGapRapidCompletionSameThread(const char* event, EDM49::Stage stage, const EDM49::Result& result) noexcept;
    bool IsEDMGapRapidTriggerSameThread() const noexcept;
    bool IsEDMGapRapidStoppedSameThread() const noexcept;
    bool IsEDMGapRapidPositionSameThread(bool endpoint) const noexcept;
    void ObserveEDMGapRapidSpeedSameThread() noexcept;
    bool ObserveEDMGapRapidSameThread() noexcept;
    bool RaiseEDMGapRapidAlarmSameThread();
    bool ProcessEDMGapFeedUpdateFixtureSameThread();
    bool IsEDMGapFeedUpdateConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapFeedUpdateRetiredFaultSameThread() const noexcept;
    bool IsEDMGapFeedUpdateReleasedSameThread() const noexcept;
    bool IsEDMGapFeedUpdateTriggerSameThread() const noexcept;
    bool IsEDMGapFeedUpdateStoppedSameThread() const noexcept;
    bool IsEDMGapFeedUpdatePositionSameThread(bool endpoint) const noexcept;
    bool IsEDMGapFeedUpdateEligibleSameThread() const noexcept;
    bool ObserveEDMGapFeedUpdateSameThread() noexcept;
    bool RaiseEDMGapFeedUpdateAlarmSameThread();
    bool ProcessEDMGapShortReplanFixtureSameThread();
    bool IsEDMGapShortReplanConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapShortReplanRetiredFaultSameThread() const noexcept;
    bool IsEDMGapShortReplanReleasedSameThread() const noexcept;
    bool IsEDMGapShortReplanTriggerSameThread() const noexcept;
    bool IsEDMGapShortReplanStoppedSameThread() const noexcept;
    bool ObserveEDMGapShortReplanSameThread() noexcept;
    bool RaiseEDMGapShortReplanAlarmSameThread();
    bool ProcessEDMGapReplanFixtureSameThread();
    bool IsEDMGapReplanConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapReplanRetiredFaultSameThread() const noexcept;
    bool IsEDMGapReplanReleasedSameThread() const noexcept;
    bool IsEDMGapReplanTriggerSameThread() const noexcept;
    bool IsEDMGapReplanStoppedSameThread() const noexcept;
    void LogEDMGapReplanFixtureSameThread(const char* event, const char* result, const char* reason) noexcept;
    struct EDMGapReplanDiagnosticRecord
    {
        char event[17]{}, result[11]{}, reason[41]{};
        EDM28::Scope scope{};
        std::uint64_t evt = 0ULL, test = 0ULL, run = 0ULL, elapsedMs = 0ULL;
        std::uint64_t sampleTick = 0ULL, sampleUs = 0ULL;
        std::uint64_t curveSequence = 0ULL, curveSourceTick = 0ULL, curveSourceUs = 0ULL;
        std::uint64_t zeroTick = 0ULL, zeroUs = 0ULL;
        std::uint64_t positionSequence = 0ULL, positionTick = 0ULL, positionUs = 0ULL;
        std::uint64_t changeTick = 0ULL, changeUs = 0ULL, priorProof = 0ULL;
        std::uint64_t stopSequence = 0ULL, stopTick = 0ULL, stopUs = 0ULL, stopProof = 0ULL;
        std::uint64_t appliedSequence = 0ULL, appliedTick = 0ULL, appliedUs = 0ULL;
        std::uint64_t appliedCurveSequence = 0ULL, appliedCurveTick = 0ULL, appliedCurveUs = 0ULL;
        std::uint64_t rtStopSequence = 0ULL, rtStopTick = 0ULL, rtStopUs = 0ULL;
        std::uint64_t proof = 0ULL, tick = 0ULL, us = 0ULL, publication = 0ULL;
        double originPulse = 0.0, actualPulse = 0.0, simVoltage = 0.0;
        double requestVoltage = 0.0, requestFeed = 0.0, targetMm = 0.0;
        double oldVoltage = 0.0, oldFeed = 0.0, newVoltage = 0.0, newFeed = 0.0;
        double appliedCurveVoltage = 0.0, appliedCurveFeed = 0.0, cmdSpeedMmS = 0.0;
        std::uint32_t phase = 0U, step = 0U, cycles = 0U, launches = 0U;
        std::uint32_t interrupts = 0U, returns = 0U, zeros = 0U, restart = 0U;
        std::uint32_t kind = 0U, state = 0U, gapFault = 0U, rtReason = 0U;
        std::uint32_t stableCycles = 0U, profile = 0U;
        std::uint32_t shortEntries = 0U, shortClears = 0U, shortState = 0U;
        std::uint64_t lowTick = 0ULL, lowUs = 0ULL, highTick = 0ULL, highUs = 0ULL;
        std::uint64_t entryTick = 0ULL, entryUs = 0ULL, clearTick = 0ULL, clearUs = 0ULL;
        std::uint32_t feedUpdates = 0U, legFeedUpdates = 0U;
        std::uint64_t launchSequence = 0ULL, launchTick = 0ULL, launchUs = 0ULL;
        std::uint64_t launchSourceTick = 0ULL, launchSourceUs = 0ULL;
        double launchVoltage = 0.0, launchFeed = 0.0, launchTargetMm = 0.0;
        EDMGapRapidSpeedProof rapid{};
        std::uint32_t advanceSpeedProofs = 0U, retreatSpeedProofs = 0U, zeroDwellMs = 0U;
        double configTargetHalfMm = 0.0, configOuterHalfMm = 0.0, configCapMmS = 0.0;
        double configFeedMmMin = 0.0, configAccelerationSec = 0.0, configDecelerationSec = 0.0;
        bool shortIntent = false, pendingClear = false, terminalAlarm = false;
        bool inhibit = false, targetProven = false, idle = false;
        bool sourceFresh = false, pdoValid = false, contiguous = false, clockValid = false;
        bool frame = false, cap = false, zero = false, fault = false;
        bool stopLatched = false, stopped = false, sameScope = false;
    };
    static_assert(sizeof(EDMGapReplanDiagnosticRecord) <= 1024U,
        "EDM40 diagnostics must remain bounded numeric snapshots.");
    struct EDMGapReplanDiagnosticState
    {
        static constexpr std::uint32_t Capacity = 512U;
        EDMGapReplanDiagnosticRecord records[Capacity]{};
        std::uint64_t captured = 0ULL, enqueued = 0ULL, drained = 0ULL, dropped = 0ULL;
        std::uint64_t coalesced = 0ULL; // EDM44 middle-cycle details; never a lost required snapshot.
        std::uint64_t formatFailures = 0ULL;
        std::uint64_t lastDroppedEvent = 0ULL, lastDroppedTest = 0ULL;
        std::uint64_t drainTick = 0ULL, drainUs = 0ULL;
        std::uint64_t clockFrequency = 0ULL;
        std::uint32_t read = 0U, write = 0U, count = 0U;
        std::uint32_t lastProfile = 0U;
        std::uint8_t part = 0U;
        bool endPending = false, saturated = false;
    };
    // Sole producer/consumer is the NC thread. RESET and a new fixture never
    // clear unread evidence; overflow is reported and grants no control state.
    EDMGapReplanDiagnosticState m_edmGapReplanDiagnostics{};
    bool ProcessEDMGapCurveFixtureSameThread();
    bool IsEDMGapCurveConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapCurvePositionSameThread(bool endpoint) const noexcept;
    bool IsEDMGapCurveReleasedSameThread() const noexcept;

    bool IsEDMGapPersistentConfigValidSameThread(bool requireFrozen) const noexcept;
    bool IsEDMGapPersistentActiveSameThread() const noexcept;
    bool ObserveEDMGapPersistentShortSameThread(bool restart) noexcept;
    bool RearmEDMPersistentShortSameThread(std::uint64_t nowMs, bool restart) noexcept;
    bool ServiceEDMPersistentShortOperatorWindowSameThread(std::uint64_t nowMs, std::uint8_t q) noexcept;
    void LogEDMPersistentShortOperatorWindowSameThread(const char* edge, const char* reason) noexcept;
    bool PrepareEDMPersistentShortAlarmSameThread(bool positionProof) noexcept;
    bool AlarmEDMPersistentShortAtOriginSameThread(bool positionProof) noexcept;
    bool IsEDMZFixtureAuthorityCurrentSameThread(bool allowHeld) noexcept;
    bool ReadEDMZFixtureFeedbackSameThread(bool requireNew) noexcept;
    bool SubmitEDMZFixtureSameThread(EDM28::RequestKind kind, double targetMm = 0.0) noexcept;
    bool RearmEDMZFixtureSameThread(std::uint64_t nowMs, bool restart) noexcept;
    bool IsEDMZFixtureAppliedSameThread(EDM28::RequestKind kind) const noexcept;
    bool IsEDMZFixtureStoppedSameThread() const noexcept;
    bool IsEDMPersistentShortReleasedSameThread() const noexcept;
    void PauseEDMZFixtureSameThread(const char* reason) noexcept;
    void EndEDMZFixtureSameThread(const char* result, const char* reason) noexcept;
    void LogEDMZFixtureSameThread(const char* event, const char* result, const char* reason) noexcept;
    void ServiceEDMZFixtureCleanupSameThread() noexcept;
    void LogEDMZFixtureCleanupSameThread(const char* stage) noexcept;
    void ServiceEDMZFixtureFailureAlarmSameThread() noexcept;
    bool AdmitEDMZFixtureResetSameThread() noexcept;
    bool PollEDMZFixtureResetSameThread() noexcept;
    EDM27::Scope MakeEDMMotionReplayScopeSameThread() const noexcept;
    bool RestartEDMMotionReplaySameThread(std::uint64_t nowMs);
    bool ProcessEDMMotionReplaySameThread(std::uint64_t nowMs);
    EDMLiveProcessReceiptStatus CheckEDMMotionReplayReceiptSameThread(std::uint64_t nowMs) noexcept;
    void EndEDMMotionReplaySameThread(const char* result, const char* reason, std::uint64_t nowMs);
    void LogEDMMotionReplayPreflightSameThread();
    EDM46::Scope MakeEDMProcessIntentScopeSameThread() const noexcept;
    bool StartEDMProcessIntentSameThread(std::uint64_t nowMs) noexcept;
    bool RevokeEDMLiveProcessSameThread(bool drainShadow = false, std::uint64_t nowMs = 0ULL) noexcept;
    void LogEDMProcessExecutionSameThread(const char* event) noexcept;
    bool ReadEDMRTShadowSameThread(std::uint64_t nowMs) noexcept;
    bool SubmitEDMRTShadowSameThread() noexcept;
    void CancelEDMRTShadowSameThread() noexcept;
    void ServiceEDMRTShadowCancelSameThread() noexcept;
    void LogEDMRTShadowSameThread(const char* event) noexcept;
    void LogEDMProcessIntentSameThread(const char* event) noexcept;
    bool RestartEDMLiveProcessSameThread(std::uint64_t nowMs);
    bool ProcessEDMLiveProcessResumeSameThread();
    bool ProcessEDMLiveProcessSameThread(std::uint64_t nowMs);
    EDM26::LiveObservation MakeEDMLiveProcessObservationSameThread(std::uint64_t nowMs) const noexcept;
    EDMLiveProcessReceiptStatus CheckEDMLiveProcessReceiptSameThread(std::uint64_t nowMs) noexcept;
    void EndEDMLiveProcessSameThread(const char* result, const char* reason, std::uint64_t nowMs, std::uint16_t failedField = 0U);
    bool IsEDMShortFlushRunReadySameThread() const noexcept;
    bool RestartEDMLiveAutomaticFlushSameThread(std::uint64_t nowMs);
    bool ProcessEDMLiveAutomaticFlushResumeSameThread();
    bool ProcessEDMLiveAutomaticFlushSameThread(std::uint64_t nowMs);
    EDM24::LiveObservation MakeEDMLiveAutomaticFlushObservationSameThread(std::uint64_t nowMs) const noexcept;
    bool IsEDMLiveAutomaticFlushReceiptCurrentSameThread(std::uint64_t nowMs) const noexcept;
    void EndEDMLiveAutomaticFlushSameThread(const char* result, const char* reason, std::uint64_t nowMs, std::uint16_t failedField = 0U);
    bool RestartGapDryRunSameThread();
    bool ReadGapDryRunClockSameThread(std::uint64_t& nowMs) noexcept;
    void ValidateGapDryRunSameThread();
    void PauseGapDryRunSameThread(const char* reason) noexcept;
    void CancelGapDryRunSameThread(const char* reason, bool preserveCompletedEDM94 = false) noexcept;
    void RejectEDMGapAdmissionSameThread(int alarmCode, int line, const char* reason);
    void RejectGapDryRunSameThread(int alarmCode, int line, const char* reason);
    // CG-GAP-END

    // CH uses operator resume; CI admits one recovery; CK repeats after proven returns.
    struct GapPathSimulationState
    {
        std::uint64_t frequency = 0ULL, lastTicks = 0ULL, lastServiceMs = 0ULL;
        std::uint64_t sequence = 0ULL, holdStartMs = 0ULL, firstServiceMs = 0ULL;
        std::uint64_t returnWatchStartMs = 0ULL, returnGeneration = 0ULL, returnReholdSequence = 0ULL;
        std::uint64_t returnCompletedFence = 0ULL, returnCompletedHold = 0ULL, returnCompletedSBits = 0ULL;
        std::uint64_t returnCompletedRehold = 0ULL;
        std::uint64_t returnWatchPublication = 0ULL, returnWatchSBits = 0ULL;
        std::uint32_t returnWatchOrdinal = 0U;
        std::uint32_t stalledCalls = 0U;
        std::uint8_t returnRoundPhase = 0U;
        bool returnLowTest = false, returnWatchStarted = false, returnLowInjected = false;
        bool returnRehold = false, returnResumeApplied = false;
        bool repeatedReturnLow = false;
        std::uint8_t returnProbeLimit = 1U, returnProbeHoldCount = 0U, returnProbeResumeCount = 0U;
        bool active = false, clockStarted = false, lowInjected = false, held = false;
        bool recoveryInjected = false, normalLogged = false, recoveryLogged = false, ackLogged = false;
        bool automaticResume = false, waitJ5Logged = false, repeating = false;
        bool lowRetreat = false, returnHold = false, repeatedLowRetreat = false;
    } m_gapPath{};
    static_assert(sizeof(GapPathSimulationState) <= 152U,
        "CH through CP simulation must remain fixed NC-owned storage.");
    // CR_FIX2: pending physical admission is RT liveness, never a GAP sample.
    struct GapPathAdmissionState
    {
        std::uint64_t publication = 0ULL, tick = 0ULL, generation = 0ULL;
        std::uint64_t heartbeatMs = 0ULL, sampleOriginMs = 0ULL;
        std::uint64_t obsoletePublication = 0ULL, obsoleteTick = 0ULL;
        std::uint64_t loadedPublication = 0ULL;
        double followingError = 0.0, windowPulse = 0.0;
        std::int32_t blockedAxis = -1;
        bool seen = false, closed = false, sampleClockStarted = false, obsoleteSeen = false, progressSeen = false, readyLogged = false;
    } m_gapAdmission{};
    static_assert(sizeof(GapPathAdmissionState) <= 96U,
        "CR_FIX2 admission supervision must remain fixed NC-owned storage.");
    bool ServiceGapPathAdmissionSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool HasGapPathSourceConsumerAcceptedSameThread() const noexcept;
    void LogGapPathAdmissionSameThread(const char* phase, std::uint64_t nowMs) const noexcept;
    bool ValidateGapPathLoadedPublicationSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    // CQ grants only a bounded next-source admission after actual retained completion.
    struct GapPathSourceWindowState
    {
        MotionExecutionIdentity previousIdentity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, previousDispatch = 0ULL, previousCommit = 0ULL;
        double distanceMM = 0.0, feedMMMin = 0.0, intervalMM = 0.0;
        double completedForwardMM = 0.0; // CS: only completed + retained original window lengths.
        std::uint64_t budgetPublication = 0ULL, budgetFence = 0ULL, budgetRequest = 0ULL;
        std::uint64_t budgetLatestStop = 0ULL, budgetReturnedSBits = 0ULL, budgetGeneration = 0ULL;
        std::uint64_t normalPublication = 0ULL, normalGeneration = 0ULL;
        std::uint64_t seamPublication = 0ULL; // CV: pre-HOLD start-station sample frontier.
        std::uint32_t initialHistoryCount = 0U, sourceIndex = 0U;
        std::uint32_t cycleLimit = 0U, probeLimit = 0U;
        std::uint32_t stationLimit = 0U, completedStations = 0U; // CT: window L, never Motion cycleLimit.
        std::uint16_t sourceLimit = 0U; // K is admitted only in [2, 8].
        bool active = false, budgetProven = false;
        bool allowNormalSources = false, normalSource = false, normalProven = false;
        bool cumulativeStation = false, stationConsumed = false;
        bool repeatedCumulativeStation = false, multipleStationsPerSource = false;
        bool allowSeamStations = false; // CV: exact end belongs to the next source.
        bool tailSupervision = false; // CW: budget retirement does not retire GAP input.
        std::uint8_t tailVoltage = 50U; // P16/P17 SIMULATED tail voltage, 50 or 20 V.
        bool continuousSignal = false; // CX carries input, never prior source authority.
        std::uint8_t sourceGapMs = 0U; // P17-only H150 bounded SIMULATED sample loss.
        bool sampledInput = false; // CZ: independent NC-owned 20 ms acquisition.
        bool queuedInput = false; // DA: ordered three-frame delayed delivery.
        bool recoverQueuedInput = false; // DB: scoped 40 ms consumer pause and ordered recovery.
        std::uint8_t queuedProbeVoltage = 50U; // P21 U50/U20, independent of P18.
        bool pendingLowAcrossSources = false; // CY: one terminal LOW candidate.
        std::uint8_t pendingLowVoltage = 50U; // P18 U50/U20, never a U-axis command.
    } m_gapWindow{};
    static_assert(sizeof(GapPathSourceWindowState) <= 224U,
        "CY source-window configuration must remain fixed NC-owned storage.");
    int ClassifyGapPathStationSameThread(double prefixMM, double lengthMM, double lengthPulse,
        double targetMM) const noexcept;
    bool IsGapPathInitialStationAtSeamSameThread() noexcept;
    double GetGapPathWindowStationMMSameThread() const noexcept;
    bool CountGapPathSourceStationsSameThread(double prefixMM, double lengthMM, double lengthPulse,
        std::uint32_t completedStations, std::uint32_t& planned) const noexcept;
    bool IsGapPathNextStationBeyondSourceSameThread(double prefixMM, double lengthMM,
        double lengthPulse, std::uint32_t completedStations) const noexcept;
    bool IsGapPathSourceWindowScopeValidSameThread(bool bindingCurrentSource = false) noexcept;
    bool CompleteGapPathSourceBudgetSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool CompleteGapPathSourceSameThread(bool line) noexcept;
    bool ValidateGapPathNormalSourceSnapshotSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) const noexcept;
    bool ServiceGapPathNormalSourceSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool CompleteGapPathNormalSourceProofSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void LogGapPathSourceWindowSameThread(const char* phase, const char* reason = "NONE") const noexcept;
    void ClearPathCoreHoldAutomaticStateSameThread(const char* reason) noexcept;
    struct GapPathSignalSessionState
    {
        std::uint64_t run = 0ULL, cache = 0ULL;
        std::uint64_t sourceStartSequence = 0ULL, sourceSampledAtMs = 0ULL;
        std::uint64_t sourceFirstServiceMs = 0ULL, publication = 0ULL, dropStartMs = 0ULL;
        double normalActiveS = 0.0;
        std::uint32_t sourceIndex = 0U, dropTargetSourceIndex = 0U;
        bool active = false, handoffPending = false, sourceClockStarted = false;
        bool sourceSampleSeen = false, dropStarted = false, dropConsumed = false;
    } m_gapSignal{};
    static_assert(sizeof(GapPathSignalSessionState) <= 80U,
        "CX signal session and per-source frontiers must remain bounded.");
    bool StartNextGapPathSignalSourceSameThread() noexcept;
    void LogGapPathSignalSessionSameThread(const char* phase) const noexcept;
    // CZ: one immutable producer cell and two proof copies, all NC-thread owned.
    // No shared-memory ABI, ADC driver or cross-thread synchronization is implied.
    struct GapPathSampleFrame
    {
        EDMGap::Sample sample{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, publication = 0ULL;
        std::uint32_t sourceIndex = 0U;
    };
    struct GapPathSampleInletState
    {
        GapPathSampleFrame frame{}, sealedFrame{}, acceptedFrame{};
        std::uint64_t acquisitionSequence = 0ULL, lastAcquiredMs = 0ULL;
        std::uint64_t sourceFloor = 0ULL, acceptedPublication = 0ULL, freezeStartMs = 0ULL;
        bool active = false, available = false, clockStarted = false;
        bool accepted = false, acquiredLogged = false, cachedLogged = false;
        bool freezeStarted = false, freezeConsumed = false;
    } m_gapInlet{};
    static_assert(sizeof(GapPathSampleInletState) <= 416U,
        "CZ sampled inlet must remain fixed NC-owned storage.");
    bool ValidateGapPathSampleFrameSameThread() const noexcept;
    bool PrepareGapPathSampleAcquisitionSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot,
        std::uint64_t nowMs, bool& acquire, bool acquisitionIntent = true) noexcept;
    bool AcquireGapPathSampleSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot,
        std::uint64_t nowMs, std::int32_t voltageMv) noexcept;
    bool ConsumeGapPathSampleSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot,
        std::uint64_t nowMs, bool freshPublication, bool& accepted) noexcept;
    bool IsGapPathCurrentSampleProvenSameThread() const noexcept;
    void LogGapPathSampleInletSameThread(const char* phase, std::uint64_t nowMs) const noexcept;
    // DA: immutable queued acquisitions; producer and consumer are NC-owned.
    struct GapPathSampleQueueState
    {
        std::array<GapPathSampleFrame, 3U> frames{}, seals{};
        GapPathSampleFrame terminalFrame{}, terminalSeal{};
        std::uint64_t terminalPublication = 0ULL, terminalPublicationSeal = 0ULL, pauseStartMs = 0ULL;
        std::uint32_t head = 0U, count = 0U;
        bool active = false, terminalSealed = false, terminalDrained = false;
        bool consumerPaused = false, pauseConsumed = false;
        bool queuedLogged = false, acceptedLogged = false;
    } m_gapQueue{};
    static_assert(sizeof(GapPathSampleQueueState) <= 1024U,
        "DA sampled FIFO and terminal proof must remain fixed NC-owned storage.");
    bool ValidateGapPathSampleQueueSameThread() const noexcept;
    bool CompleteGapPathSampleQueueSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void LogGapPathSampleQueueSameThread(const char* phase, std::uint64_t nowMs) const noexcept;
    struct GapPathQueueRecoveryState
    {
        GapPathSampleFrame frame{}, sealedFrame{};
        std::uint64_t pauseAcquisitionSequence = 0ULL, pauseAcquisitionSeal = 0ULL;
        std::uint64_t pauseAcceptedSequence = 0ULL, pauseSampleMs = 0ULL, pauseSampleSeal = 0ULL;
        std::uint64_t resumedAtMs = 0ULL, resumedAtSeal = 0ULL;
        std::uint64_t publication = 0ULL, publicationSeal = 0ULL, probeSequence = 0ULL;
        bool active = false, resumed = false, fenceAccepted = false, probeAcquired = false;
    } m_gapRecovery{};
    static_assert(sizeof(GapPathQueueRecoveryState) <= 352U,
        "DB recovery fence must remain fixed NC-owned storage.");
    bool ValidateGapPathQueueRecoverySameThread(bool previousSource = false) const noexcept;
    void LogGapPathQueueRecoverySameThread(const char* phase, std::uint64_t nowMs) const noexcept;
    struct GapPathPendingLowState
    {
        MotionExecutionIdentity originIdentity{};
        std::uint64_t run = 0ULL, cache = 0ULL, originDispatch = 0ULL, originCommit = 0ULL;
        std::uint64_t originGeneration = 0ULL, originPublication = 0ULL;
        std::uint64_t firstSequence = 0ULL, pendingSinceMs = 0ULL;
        std::uint32_t originSourceIndex = 0U, targetSourceIndex = 0U;
        bool active = false, injected = false, carried = false, resolved = false;
    } m_gapPending{};
    static_assert(sizeof(GapPathPendingLowState) <= 112U,
        "CY terminal pending LOW token must remain fixed NC-owned storage.");
    bool IsGapPathPendingLowCarrySameThread() const noexcept;
    bool PrepareGapPathPendingLowSampleSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot,
        std::uint64_t nowMs, std::int32_t& voltageMv) noexcept;
    bool ObserveGapPathPendingLowSampleSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void LogGapPathPendingLowSameThread(const char* phase) const noexcept;

    struct GapPathTailState
    {
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        std::uint64_t generation = 0ULL, fence = 0ULL, request = 0ULL, latestStop = 0ULL;
        std::uint64_t returnedSBits = 0ULL, budgetPublication = 0ULL, publication = 0ULL;
        std::uint64_t sequence = 0ULL, sampleFloor = 0ULL; // CZ tail acquisition floor.
        double activeS = 0.0, lengthPulse = 0.0;
        std::uint32_t historyCount = 0U, cycleLimit = 0U, sourceIndex = 0U;
        std::uint8_t voltage = 50U;
        bool active = false, sampleSeen = false, normalLogged = false, endProven = false;
    } m_gapTail{};
    static_assert(sizeof(GapPathTailState) <= 192U,
        "CW tail supervision must remain fixed NC-owned storage.");
    bool StartGapPathTailSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ValidateGapPathTailScopeSameThread() noexcept;
    bool ValidateGapPathTailSnapshotSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ServiceGapPathTailSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool CompleteGapPathTailProofSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void LogGapPathTailSameThread(const char* phase) const noexcept;
    struct GapServiceDiagnostic
    {
        const char* site = "NOT_SERVICED";
        std::uint64_t nowMs = 0ULL, lastServiceMs = 0ULL, sampledAtMs = 0ULL;
        std::uint64_t sampleSequence = 0ULL, run = 0ULL, dispatch = 0ULL;
        std::uint64_t admissionOriginMs = 0ULL, admissionHeartbeatMs = 0ULL, sourceSampleOriginMs = 0ULL;
        std::uint32_t ageOnlyCalls = 0U;
        bool admissionSeen = false, admissionClosed = false, sourceSampleClockStarted = false;
        EDMGap::Quality quality = EDMGap::Quality::NO_SAMPLE;
        bool present = false, nowValid = false, lastServiceValid = false, publishSample = false;
    } m_gapServiceCurrent{}, m_gapServiceLastFault{};
    std::uint32_t m_gapServiceAgeOnlyCalls = 0U;
    static_assert(2U * sizeof(GapServiceDiagnostic) + sizeof(std::uint32_t) <= 240U,
        "CK service evidence must remain fixed NC-owned storage.");
    void LogGapServiceFaultSameThread() const noexcept;
    bool StartGapPathSimulationSameThread(bool automaticResume = false, bool repeating = false,
        bool lowRetreat = false, bool repeatedLowRetreat = false, bool returnLowTest = false,
        bool repeatedReturnLow = false, std::uint8_t returnProbeLimit = 1U) noexcept;
    // EDM03: opt-in P22 is the existing single-cycle P5 profile plus a
    // simulated GAP decision gate. This state never issues Motion or IO writes.
    struct EDMPathProcessState
    {
        EDMProcessSimulation::Controller controller{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        std::uint64_t translationGeneration = 0ULL, publication = 0ULL;
        std::uint64_t requestGeneration = 0ULL, stopSequence = 0ULL;
        std::uint64_t returnStopSequence = 0ULL, completedFence = 0ULL;
        std::uint64_t heldSBits = 0ULL, returnedSBits = 0ULL;
        bool active = false, started = false, bound = false;
        bool retreatSeen = false, returnSeen = false, returnProven = false;
        // EDM04 retains prior completion separately from the current cycle.
        std::uint64_t previousCompletedFence = 0ULL, previousPublication = 0ULL;
        std::uint64_t previousReturnedSBits = 0ULL, stopPublication = 0ULL, returnStopPublication = 0ULL;
        std::uint64_t returnNormalSequenceFloor = 0ULL, returnNormalTimeFloor = 0ULL;
        std::uint8_t cycleLimit = 1U, cycleIndex = 1U, completedCycles = 0U;
        bool repeated = false;
        // EDM05 has one return-leg probe; the original return request stays intact.
        std::uint64_t probeStopSequence = 0ULL, probeStopPublication = 0ULL;
        std::uint64_t probeNormalSequenceFloor = 0ULL, probeNormalTimeFloor = 0ULL;
        std::uint64_t probeStopSBits = 0ULL, probeResumePublication = 0ULL;
        std::uint32_t probeStopOrdinal = 0U;
        bool returnProbe = false, probeResumeProven = false, probeAdvanceSeen = false;
        // EDM12: a proven endpoint/probe stop owns one non-refreshable wait.
        std::uint64_t recoveryWaitStopSequence = 0ULL, recoveryWaitStartMs = 0ULL;
        std::uint64_t recoveryReturnAppliedSequence = 0ULL, recoveryProbeAppliedSequence = 0ULL;
        std::uint32_t recoveryLimitMs = 0U;
        std::uint8_t recoveryWaitKind = 0U; // 0=inactive, 2=endpoint, 3=return probe.
        // EDM13 bounds NC acceptance of each fresh J5 request, before H begins.
        std::uint64_t stopWaitStartMs = 0ULL, stopWaitNowMs = 0ULL;
        std::uint64_t stopWaitSequence = 0ULL, stopWaitBoundarySequence = 0ULL;
        std::uint32_t stopAckLimitMs = 0U, stopProvenElapsedMs[3]{};
        std::uint8_t stopWaitKind = 0U, stopWaitSource = 0U, stopWaitCycle = 0U, stopProvenMask = 0U;
    } m_edmPathProcess{};
    static_assert(sizeof(EDMPathProcessState) <= 512U,
        "EDM03 must remain fixed NC-owned process/evidence storage.");
    // Bounded source sessions keep every cycle's P24 return-probe proof above.
    // This record carries completion evidence, never a previous resume grant.
    struct EDMSourceSessionState
    {
        MotionExecutionIdentity previousIdentity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, translationGeneration = 0ULL;
        std::uint64_t previousDispatch = 0ULL, previousCommit = 0ULL;
        std::uint64_t previousFence = 0ULL, previousPublication = 0ULL, previousRequestGeneration = 0ULL;
        double distanceMM = 0.0, feedMMMin = 0.0, intervalMM = 0.0;
        std::uint32_t initialHistoryCount = 0U;
        std::uint8_t sourceIndex = 1U, sourceLimit = 2U, completedSources = 0U;
        bool configured = false, active = false;
        std::uint8_t cyclesPerSource = 1U;
        std::uint32_t recoveryLimitMs = 0U; // P26=0; P27 immutable H seconds.
        std::uint32_t stopAckLimitMs = 0U; // P28 immutable J milliseconds; earlier profiles=0.
    } m_edmSourceSession{};
    static_assert(sizeof(EDMSourceSessionState) <= 160U,
        "EDM08 source session must remain bounded NC-owned storage.");
    enum class EDMDeferredDiagnosticKind : std::uint8_t
    {
        SESSION_ARMED, SOURCE_FRESH, STOP_PROVEN, RETURN_STOP_PROVEN,
        RETURN_LOW_STOP_PROVEN, RESUME_APPLIED, RETURN_LOW_RESUME_PROVEN,
        RETURN_LOW_ADVANCE_PROVEN, CYCLE_PASS, REARMED_FRESH_NORMAL,
        TAIL_NORMAL_PROVEN, SOURCE_PASS, SUMMARY_PASS, SUMMARY_FAIL, SUMMARY_CANCELLED
    };
    struct EDMDeferredDiagnosticRecord
    {
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t evt = 0ULL, run = 0ULL, dispatch = 0ULL, cache = 0ULL, commit = 0ULL;
        std::uint64_t translationGeneration = 0ULL, requestGeneration = 0ULL;
        std::uint64_t serviceMs = 0ULL, sampleMs = 0ULL, sampleSequence = 0ULL;
        std::uint64_t stop = 0ULL, returnStop = 0ULL, probeStop = 0ULL;
        std::uint64_t jStop = 0ULL, jStartMs = 0ULL, jNowMs = 0ULL;
        std::uint64_t hStop = 0ULL, hStartMs = 0ULL, applied2 = 0ULL, applied3 = 0ULL;
        std::uint64_t previousFence = 0ULL, fence = 0ULL, heldS = 0ULL, returnedS = 0ULL;
        std::uint64_t publication = 0ULL, tailPublication = 0ULL;
        std::uint32_t stopAckLimitMs = 0U, recoveryLimitMs = 0U, ackMs[3]{}, retained = 0U;
        EDMDeferredDiagnosticKind kind = EDMDeferredDiagnosticKind::SESSION_ARMED;
        std::uint8_t source = 0U, completed = 0U, limit = 0U;
        std::uint8_t cycle = 0U, completedCycles = 0U, cyclesPerSource = 0U;
        std::uint8_t jKind = 0U, jMask = 0U, hKind = 0U, flags = 0U;
    };
    static_assert(sizeof(EDMDeferredDiagnosticRecord) <= 384U,
        "EDM deferred diagnostics must remain fixed numeric records.");
    struct EDMDeferredDiagnosticState
    {
        static constexpr std::uint32_t Capacity = 1024U;
        EDMDeferredDiagnosticRecord records[Capacity]{};
        std::uint64_t captureSequence = 0ULL, enqueued = 0ULL, drained = 0ULL, dropped = 0ULL;
        std::uint64_t lastDroppedSequence = 0ULL, lastDroppedRun = 0ULL;
        std::uint32_t read = 0U, write = 0U, count = 0U;
        bool endPending = false, serialSaturated = false;
        std::uint8_t diagPart = 0U; // FIX3: retain the front record through all four output parts.
    };
    // Sole producer and consumer are the NC thread. RESET/new-run never clear
    // this FIFO: captured identities stay attached to unread older evidence.
    mutable EDMDeferredDiagnosticState m_edmDiagnostics{};
    void CaptureEDMDiagnosticSameThread(EDMDeferredDiagnosticKind kind) const noexcept;
    bool IsEDMSourceSessionScopeValidSameThread() const noexcept;
    bool IsEDMSourceReturnProofValidSameThread() const noexcept;
    bool CompleteEDMSourceSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool StartNextEDMSourceSameThread() noexcept;
    void FinishEDMSourceSessionSameThread(const char* reason, bool failed) noexcept;
    bool ServiceEDMPathProcessSameThread() noexcept;
    bool ArmEDMRecoveryWaitSameThread(std::uint8_t kind) noexcept;
    bool ValidateEDMRecoveryWaitSameThread() noexcept;
    bool CompleteEDMRecoveryWaitSameThread() noexcept;
    bool ReadEDMStopClockSameThread(std::uint64_t& nowMs) noexcept;
    bool ArmEDMStopWaitSameThread(std::uint8_t kind, std::uint64_t requestOriginMs) noexcept;
    bool ValidateEDMStopWaitSameThread() noexcept;
    bool CompleteEDMStopWaitSameThread(std::uint8_t kind, std::uint64_t exactStop) noexcept;
    bool IsEDMPathProcessSignalSameThread(bool normal) const noexcept;
    bool ObserveEDMPathProcessMotionSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ObserveEDMReturnProbeMotionSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ObserveEDMRepeatedPathProcessMotionSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool RearmEDMPathProcessCycleSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void FinishEDMPathProcessSameThread(const char* reason, bool failed = false) noexcept;
    void LogEDMPathProcessSameThread(const char* phase) const noexcept;
    bool IsGapPathAutomaticResumeSignalSameThread() const noexcept;
    bool IsGapPathAutomaticNormalSameThread() const noexcept;
    bool ValidateGapPathAutomaticResumeSameThread() noexcept;
    bool ServiceGapPathSimulationSameThread(double activeS, bool publishSample = true,
        const char* site = "AUTOMATIC", bool returningSample = false,
        const MotionPathCoreHoldExcursionSnapshot* pendingAdmission = nullptr,
        const MotionPathCoreHoldExcursionSnapshot* sourcePublication = nullptr) noexcept;
    bool ServiceGapPathSimulationImplSameThread(double activeS, bool publishSample,
        const char* site, bool returningSample,
        const MotionPathCoreHoldExcursionSnapshot* pendingAdmission,
        const MotionPathCoreHoldExcursionSnapshot* sourcePublication) noexcept;
    bool ValidateGapPathRepeatedReturnLowSnapshotSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ValidateGapPathReturnLowSnapshotSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    bool ProcessGapPathReturnLowHoldSameThread(const MotionPathCoreHoldExcursionSnapshot& snapshot) noexcept;
    void RejectGapPathSimulationSameThread(const char* reason,
        const MotionPathCoreHoldExcursionSnapshot* observed = nullptr) noexcept;
    void LogGapPathSimulationSameThread(const char* phase) const noexcept;

    // CB-HOLD-BEGIN: bounded opt-in excursions inside the next original source.
    struct PathHoldState
    {
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, cache = 0ULL, dispatch = 0ULL, commit = 0ULL;
        std::uint64_t candidateDispatch = 0ULL, observedTransition = 0ULL, observedSeamCount = 0ULL;
        MotionNCSettleRequestSequence requestedHoldSequence = MOTION_NC_SETTLE_REQUEST_SEQUENCE_INVALID;
        double distanceMM = 0.0, feedMMMin = 0.0;
        double automaticIntervalMM = 0.0, automaticIntervalPulse = 0.0, automaticNextS = 0.0;
        std::uint64_t automaticObservedReturns = 0ULL, automaticBoundarySequence = 0ULL;
        MotionNCSettleRequestSequence automaticSettleSequence = MOTION_NC_SETTLE_REQUEST_SEQUENCE_INVALID;
        bool automaticEnabled = false, automaticHoldOwned = false, automaticAdmissionOwned = false;
        int sourcePC = -1, sourceLine = 0;
        std::uint32_t code = 0U, cycleLimit = 1U;
        bool armed = false, bound = false, requested = false, blocked = false;
        bool explicitControl = false, startCommitted = false, crossSegment = false;
        // CL endpoint authorization survives revocation of automatic GAP control.
        bool requireReturnAuthorization = false, returnHoldRequested = false;
        std::uint64_t returnHoldRetreatCount = 0ULL;
    } m_pathHold{};
    // CD: NC-owned immutable handoff scratch. No large automatic view copies.
    MotionPathCoreHoldExcursionView m_pathHoldView{};
    bool PreparePathCoreHoldHistorySameThread(
        NCBlockDispatchId dispatchCeiling = NC_BLOCK_DISPATCH_ID_INVALID) noexcept;
    bool BuildPathCoreHoldViewSameThread(bool line) noexcept;
    // CB FIX1: NC-thread-only last fault survives revocation and rolling logs.
    // Diagnostic storage only; never authorizes Motion or restores a source.
    struct PathHoldLastFault
    {
        MotionPathCoreHoldExcursionSnapshot snapshot{};
        MotionExecutionIdentity identity{};
        MotionOwnerLease lease{};
        std::uint64_t run = 0ULL, dispatch = 0ULL;
        std::uint32_t code = 0U, origin = 0U, repeatCalls = 0U;
        int alarmCode = 0, sourcePC = -1, sourceLine = 0;
        bool present = false, rtValid = false, identityMatch = false, leaseMatch = false;
    } m_pathHoldLastFault{};
    static_assert(sizeof(PathHoldLastFault) <= 368U,
        "CB last-fault diagnostics must remain fixed and bounded.");
    static bool IsPathCoreHoldBlockShapeValid(const NCBlock& block) noexcept;
    bool IsPathCoreHoldInputOmission(const NCBlock& block) const noexcept;
    WaitConditionFunc StartPathCoreHoldSameThread(const NCBlock& block);
    void BeginPathCoreHoldCaptureSameThread(const NCBlock& block,
        NCBlockDispatchId dispatchId) noexcept;
    void CommitPathCoreHoldCaptureSameThread(NCBlockDispatchId dispatchId);
    void InvalidatePathCoreHoldSameThread(bool cancelMotion = true) noexcept;
    void FeedHoldInternal();
    void CancelPathCoreHoldAutomaticSameThread(const char* reason) noexcept;
    bool ProcessPathCoreHoldAutomaticSameThread() noexcept;
    bool ProcessPathCoreReturnWaitSameThread() noexcept;
    void LogPathCoreHoldAutomaticSameThread(const char* phase) const noexcept;
    void ObservePathCoreHoldSameThread(bool bindingCurrentSource = false);
    bool PreparePathCoreHoldResumeSameThread(bool gateControlled) noexcept;
    bool CommitPathCoreHoldResumeSameThread() noexcept;
    void RejectPathCoreHoldSameThread(std::uint32_t code, int alarmCode,
        const MotionPathCoreHoldExcursionSnapshot* observed = nullptr);
    void CapturePathCoreHoldFaultSameThread(std::uint32_t code, int alarmCode,
        std::uint32_t origin, const MotionPathCoreHoldExcursionSnapshot* observed = nullptr) noexcept;
    void LogPathCoreHoldLastFaultSameThread() const noexcept;
    void LogPathCoreHoldSameThread(const char* phase) const noexcept;
    // CB-HOLD-END


    // L.2AO: borrowed D/F pairs end before the downstream J->AF/readback chain.
    void ObservePathCoreCommittedLinkAndSegmentSameThread() noexcept;
    void ObservePathCoreLinkedSegmentRunBoundarySameThread() noexcept;
    // L.2AN: reference-only D geometry observation with its own frame.
    void ObservePathCoreAcceptedGeometrySameThread(
        const NCOrdinaryG00InflightRegistrationProof& proof,
        const NCPreparedHeadCutoverContext& context) noexcept;
    // L.2AQ: one reviewed mapping for AI/AJ; borrowed view, not current proof.
    NCPathCoreFrontierOwnersSameThread BorrowPathCoreFrontierOwnersSameThread() const noexcept;
    // L.2AN: scoped six-owner view, independent of the readback output frame.
    void SamplePathCoreCurrentFrontierSameThread() noexcept;
    // Isolated noinline implementation: one bounded 112-byte CALLER output,
    // disjoint from the manager as AJ requires. No source snapshot is made.
    void ProbePathCoreLastSampleReadbackSameThread() noexcept;
};
