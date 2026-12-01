#include "NCManager.h"
#include "EDMProcessTuningCodec.h"
#include "EDMAutomaticFlushRecipe.h"
#include "EDMSpecialGapGainBinding.h"
#include "EDMRuntimeLogPolicy.h"
#include "EDMManualGapZConfig.h"
#include "AlarmManager.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <windows.h>
#include <rtapi.h>

// EDM20: NC owner (nominal 10 ms) shadow preview. This translation unit has
// no Motion submission, axis/PDO/pulse write, allocation or file operation.
// EDM280 additionally publishes validated short-protection configuration to the
// independent RT monitor. Shadow preview never supplies its live input state.
// NC RUN does not imply electrical discharge is active. Both threshold
// scenarios are observed explicitly; neither authorizes a physical output.
namespace
{
    using ShadowReason = NCManager::EDMProcessShadowReason;


    bool SameManualGapZAxisGains382(const EDM20::AxisGainProfiles& a,
        const EDM20::AxisGainProfiles& b) noexcept
    {
        for(unsigned axis=0U;axis<8U;++axis){
            const EDM20::AxisGainProfile* left[]={&a.discharge[axis],&a.flush[axis]};
            const EDM20::AxisGainProfile* right[]={&b.discharge[axis],&b.flush[axis]};
            for(unsigned bank=0U;bank<2U;++bank)
                if(left[bank]->inheritCnc!=right[bank]->inheritCnc||
                   left[bank]->custom.Kp!=right[bank]->custom.Kp||left[bank]->custom.Ki!=right[bank]->custom.Ki||
                   left[bank]->custom.Kd!=right[bank]->custom.Kd||left[bank]->custom.Kvff!=right[bank]->custom.Kvff)return false;
        }
        return true;
    }

    bool SameCollisionThresholds(const EDMGapServo::Profile& a,
        const EDMGapServo::Profile& b) noexcept
    {
        return a.shortIdleV == b.shortIdleV &&
            a.shortHysteresisV == b.shortHysteresisV &&
            a.shortEnterMs == b.shortEnterMs && a.shortExitMs == b.shortExitMs;
    }

    void LogCollisionConfiguration(const EDMGapServo::Profile& profile) noexcept
    {
        char line[481]{};
        const int count = std::snprintf(line, sizeof(line),
            "[EDM280] event=SHORT_CONFIG source=PHYSICAL revision=%u thresholdV=%.9g hysteresisV=%.9g enterMs=%u exitMs=%u S=207 manualBypassC=20 manualBypassS=202 forcedProtection=1 independentG80=1\n",
            static_cast<unsigned>(profile.revision), profile.shortIdleV,
            profile.shortHysteresisV, static_cast<unsigned>(profile.shortEnterMs),
            static_cast<unsigned>(profile.shortExitMs));
        if (count >= 0 && static_cast<std::size_t>(count) < sizeof(line))
            RtPrintf("%s", line);
        else RtPrintf("%s", "[EDM280] event=SHORT_CONFIG_LOG_INVALID\n");
    }

    const char* EDM20ReasonName(ShadowReason value) noexcept
    {
        switch (value)
        {
        case ShadowReason::ConfigUnavailable: return "CONFIG_UNAVAILABLE";
        case ShadowReason::Closing: return "CLOSING";
        case ShadowReason::ClockInvalid: return "CLOCK_INVALID";
        case ShadowReason::GapInvalid: return "GAP_INVALID";
        case ShadowReason::RecoveryDisplay: return "RECOVERY_DISPLAY";
        case ShadowReason::RecipeUnavailable: return "RECIPE_UNAVAILABLE";
        case ShadowReason::MachineProfileMismatch: return "MACHINE_PROFILE_MISMATCH";
        case ShadowReason::SemanticUnitMismatch: return "SEMANTIC_UNIT_MISMATCH";
        case ShadowReason::Alarm: return "ALARM";
        case ShadowReason::Reset: return "RESET";
        case ShadowReason::Hold: return "HOLD";
        case ShadowReason::NotReady: return "NOT_READY";
        case ShadowReason::AwaitFreshSample: return "AWAIT_FRESH_SAMPLE";
        case ShadowReason::SampleIdentity: return "SAMPLE_IDENTITY";
        case ShadowReason::CurveInvalid: return "CURVE_INVALID";
        case ShadowReason::Ready: return "READY";
        }
        return "UNKNOWN";
    }

    const char* EDM20ShortName(EDMGapServo::ShortState value) noexcept
    {
        switch (value)
        {
        case EDMGapServo::ShortState::Clear: return "CLEAR";
        case EDMGapServo::ShortState::Entering: return "ENTERING";
        case EDMGapServo::ShortState::Active: return "ACTIVE";
        case EDMGapServo::ShortState::Exiting: return "EXITING";
        case EDMGapServo::ShortState::Invalid: return "INVALID";
        }
        return "UNKNOWN";
    }

    const EDMRecipe::FieldDefinition* EDM20SemanticField(const EDMRecipe::Catalog& catalog,
        const char* semantic, const char* unit) noexcept
    {
        for (const auto& field : catalog.fields)
        {
            if (std::strcmp(field.semanticKey, semantic) != 0) continue;
            return field.enabled && field.unitConfirmed && std::strcmp(field.unit, unit) == 0 ?
                &field : nullptr;
        }
        return nullptr;
    }

    bool EDM20SameSource(const EDMGapInput::Snapshot& a, const EDMGapInput::Snapshot& b) noexcept
    {
        if (a.configuredSource != b.configuredSource || a.gap.source != b.gap.source ||
            a.profileRevision != b.profileRevision) return false;
        // The synthetic stream is independent of all physical ADC diagnostics.
        if (a.configuredSource == EDMGap::Source::SIMULATED) return true;
        return a.adIndex == b.adIndex && a.deviceId == b.deviceId && a.channelId == b.channelId &&
            a.pdoOffset == b.pdoOffset && a.calibrationRevision == b.calibrationRevision;
    }

    bool EDM20SameSample(const EDMGapInput::Snapshot& a, const EDMGapInput::Snapshot& b) noexcept
    {
        return a.sampleSequence == b.sampleSequence && a.sampledAtMs == b.sampledAtMs &&
            a.voltageMv == b.voltageMv &&
            (a.configuredSource == EDMGap::Source::SIMULATED || a.rawCode == b.rawCode);
    }

    void EDM20PrintShadowLine(const char (&buffer)[512], int length) noexcept
    {
        // RTSS RtPrintf does not support floating-point conversions and limits
        // one output to 512 characters. CRT snprintf formats into a fixed local
        // buffer first; only the resulting string crosses the RtPrintf boundary.
        if (length < 0 || static_cast<std::size_t>(length) >= sizeof(buffer))
        {
            RtPrintf("[EDM20] event=SHADOW_FORMAT_ERROR logger=FIX2 physicalPermit=0 discharge=0\n");
            return;
        }
        RtPrintf("%s", buffer);
    }

    // Read-only binding of the selected COND. This does not arm an automatic
    // machining cycle: NC RUN alone is not electrical machining permission.
    void EDM23LogAutomaticRecipe(const EDMRecipe::Controller& recipe,
        std::uint32_t profileId, std::uint32_t configRevision) noexcept
    {
        const EDM23::RecipeBindingSnapshot binding = EDM23::BindRecipe(recipe, profileId);
        char line[512]{};
        const int length = std::snprintf(line, sizeof(line),
            "[EDM23] event=LIVE_RECIPE result=%s reason=%.40s field=%u config=%u COND=%u E=%u generation=%llu E5ms=%llu E6mm=%.9g E7pct=%.9g E21cycles=%u E22x=%.9g automaticActive=0 mode=SHADOW_ONLY motion=0 physicalPermit=0 discharge=0\n",
            binding.ready ? "READY" : "BLOCKED", EDM23::RecipeBindingErrorName(binding.error),
            static_cast<unsigned>(binding.failedFieldId), static_cast<unsigned>(configRevision),
            static_cast<unsigned>(binding.tableId), static_cast<unsigned>(binding.eCode),
            static_cast<unsigned long long>(binding.generation), static_cast<unsigned long long>(binding.workTimeMs),
            binding.jumpHeightMm, binding.speedOverridePercent,
            static_cast<unsigned>(binding.deepFlushCycleInterval), binding.deepFlushHeightMultiplier);
        if (length < 0 || static_cast<std::size_t>(length) >= sizeof(line))
            RtPrintf("[EDM23] event=LIVE_RECIPE result=BLOCKED reason=LOG_FORMAT automaticActive=0 physicalPermit=0 discharge=0\n");
        else RtPrintf("%s", line);
    }

    bool EDM21CriticalGate(ShadowReason reason) noexcept
    {
        return reason == ShadowReason::Hold || reason == ShadowReason::Reset ||
            reason == ShadowReason::Alarm || reason == ShadowReason::Closing;
    }

    void EDM21LogShadowGateTransition(const NCManager::EDMProcessShadowSnapshot& previous,
        const NCManager::EDMProcessShadowSnapshot& next) noexcept
    {
        // Critical transitions can be shorter than the regular 1-second
        // snapshot interval. Observe the already computed result only; this
        // diagnostic neither changes the gate nor controls a physical output.
        if (previous.reason == next.reason ||
            (!EDM21CriticalGate(previous.reason) && !EDM21CriticalGate(next.reason))) return;
        char line[512]{};
        const int count = std::snprintf(line, sizeof(line),
            "[EDM21] event=SHADOW_GATE prev=%s next=%s seq=%llu observedMs=%llu config=%u COND=%u E=%u curvePreviewZero=%u machiningPreviewZero=%u physicalPermit=0 discharge=0\n",
            EDM20ReasonName(previous.reason), EDM20ReasonName(next.reason),
            static_cast<unsigned long long>(next.sampleSequence),
            static_cast<unsigned long long>(next.observedAtMs),
            static_cast<unsigned>(next.configRevision), static_cast<unsigned>(next.tableId),
            static_cast<unsigned>(next.eCode), next.previewSpeedMmPerMin == 0.0 ? 1U : 0U,
            next.machiningScenarioSpeedMmPerMin == 0.0 ? 1U : 0U);
        if (count >= 0 && static_cast<std::size_t>(count) < sizeof(line)) RtPrintf("%s", line);
        else RtPrintf("[EDM21] event=SHADOW_GATE_FORMAT_ERROR physicalPermit=0 discharge=0\n");
    }
}

bool NCManager::InstallEDMProcessProfileBeforeStart(const EDM20::ProcessProfile& profile,
    const AxisContext* axes, std::size_t axisCount, ProcessInstallFailure* failure) noexcept
{
    if (failure) *failure = ProcessInstallFailure{};
    const auto reject = [&](int code, int axis = -1) {
        if (failure) { failure->code = code; failure->axis = axis; }
        return false;
    };
    // Startup only: failed/repeated installation cannot leave an old protection
    // configuration live. An unconfigured RT monitor blocks protected motion.
    m_motion.ConfigureCollisionProtection(profile.servo, false);
    if (m_edmProcessInstallAttempted)
    {
        m_edmProcessReady = false;
        m_edmProcessShadow = EDMProcessShadowSnapshot{};
        return reject(AlarmManager::EDM_CFG_INSTALL_REPEAT);
    }
    m_edmProcessInstallAttempted = true;
    if (!EDM20::ValidateProcessProfile(profile)) return reject(AlarmManager::EDM_CFG_INSTALL_PROFILE);
    if (!axes || !axisCount) return reject(AlarmManager::EDM_CFG_INSTALL_AXES);
    if (axisCount > EDM20::AxisGainSlotCount) return reject(AlarmManager::EDM_CFG_INSTALL_AXIS_COUNT);
    std::array<EDM20::GainResolution, 8> discharge{}, flush{};
    std::uint32_t installedAxisMask=0U;
    for (std::size_t axis = 0U; axis < axisCount; ++axis)
    {
        if(!axes[axis].isExist)continue;
        installedAxisMask|=1U<<static_cast<unsigned>(axis);
        EDM20::AxisGains cnc{};
        cnc.Kp = axes[axis].Pid_G00.Kp; cnc.Ki = axes[axis].Pid_G00.Ki;
        cnc.Kd = axes[axis].Pid_G00.Kd; cnc.Kvff = axes[axis].Pid_G00.Kvff;
        m_edmCncGainBaseline[axis] = cnc;
        discharge[axis] = EDM20::ResolveAxisGains(profile.axisGains, EDM20::GainBank::Discharge, axis, cnc);
        flush[axis] = EDM20::ResolveAxisGains(profile.axisGains, EDM20::GainBank::Flush, axis, cnc);
        if (discharge[axis].status != EDM20::GainResolveStatus::Ready)
            return reject(AlarmManager::EDM_CFG_DISCHARGE_GAIN,static_cast<int>(axis));
        if (flush[axis].status != EDM20::GainResolveStatus::Ready)
            return reject(AlarmManager::EDM_CFG_FLUSH_GAIN,static_cast<int>(axis));
    }
    // EDM382 freezes the normally resolved INI/CNC banks once at startup.
    // No gain is applied until the RT owner enters this physical-only parent.
    if(EDM382::Current().enabled&&
       !m_motion.ConfigureManualGapZAxisGainsBeforeStart(discharge,flush,installedAxisMask))return reject(AlarmManager::EDM_CFG_INSTALL_GAIN_BANK);
    if (!m_motion.ConfigureCollisionProtection(profile.servo, true)) return reject(AlarmManager::EDM_CFG_INSTALL_COLLISION);
    m_edmProcessProfile = profile;
    m_edmDischargeGains = discharge; m_edmFlushGains = flush;
    m_edmProcessActiveAxisMask = installedAxisMask;
    m_edmProcessTuningGeneration = 1ULL;
    LogCollisionConfiguration(profile.servo);
    m_edmProcessReady = true;
    return true;
}

void NCManager::ReadEDMProcessShadowSnapshotSameThread(EDMProcessShadowSnapshot& output) const noexcept
{
    output = m_edmProcessShadow;
}

void NCManager::ObserveEDMProcessShadowSameThread(const EDMGapInput::Snapshot& gap) noexcept
{
    // EDM24 keeps this scan's raw observation separate from the validated
    // high-water cache. Even invalid/source-changed observations must reach
    // the live shadow session without replaying the previous valid identity.
    m_edmProcessObservedGap = gap;
    const bool firstObservation = !m_edmProcessBootTraceSeen;
    if (firstObservation) { m_edmProcessBootTraceSeen = true; RtPrintf("[EDM20_FIX1][BOOT] phase=SHADOW_FIRST_ENTER\n"); }
    EDMProcessShadowSnapshot next{};
    next.profileReady = m_edmProcessReady;
    next.configRevision = m_edmProcessReady ? m_edmProcessProfile.revision : 0U;
    next.machineProfileId = m_edmProcessReady ? m_edmProcessProfile.machineProfileId : 0U;
    next.activeAxisMask = m_edmProcessReady ? m_edmProcessActiveAxisMask : 0U;
    next.dischargeGains = m_edmDischargeGains; next.flushGains = m_edmFlushGains;
    next.observedAtMs = gap.observedAtMs; next.sampleSequence = gap.sampleSequence;
    next.source = gap.configuredSource;
    const EDMRecipe::Summary summary = m_recipe.Current();
    next.tableId = summary.tableId; next.eCode = summary.eCode;
    next.recipeGeneration = summary.generation;
    const EDMRecipe::Catalog* catalog = m_recipe.GetCatalog();
    const auto specialGain = EDMSpecialGapGainBinding::Capture(m_recipe, m_edmProcessProfile.machineProfileId);
    auto effectiveServo = m_edmProcessProfile.servo;
    const bool gainReady = EDMSpecialGapGainBinding::Apply(specialGain, effectiveServo);
    const bool clockValid = gap.ownerClockValid &&
        (!m_edmProcessHaveClock || gap.observedAtMs >= m_edmProcessLastObservedMs);
    if (clockValid)
    {
        m_edmProcessHaveClock = true;
        m_edmProcessLastObservedMs = gap.observedAtMs;
    }
    const bool live = gap.configValid && gap.liveVoltageValid && gap.ageKnown &&
        gap.sampleSequence != 0ULL && gap.sampledAtMs <= gap.observedAtMs &&
        gap.ageMs == gap.observedAtMs - gap.sampledAtMs && gap.ageMs <= gap.maxAgeMs &&
        gap.gap.quality == EDMGap::Quality::VALID && gap.gap.source == gap.configuredSource &&
        gap.gap.sequence == gap.sampleSequence && gap.gap.sampledAtMs == gap.sampledAtMs &&
        gap.gap.voltageMv == gap.voltageMv &&
        (gap.configuredSource == EDMGap::Source::SIMULATED ||
            (gap.configuredSource == EDMGap::Source::PHYSICAL && gap.calibrationConfirmed &&
                gap.inputStatus == EDMGapInput::InputStatus::Valid));
    next.reason = ShadowReason::Ready;
    if (!m_edmProcessReady) next.reason = ShadowReason::ConfigUnavailable;
    else if (Close_System_Com_flag) next.reason = ShadowReason::Closing;
    else if (!clockValid) next.reason = ShadowReason::ClockInvalid;
    else if (!live) next.reason = ShadowReason::GapInvalid;
    else if (m_recipeRecoveryDisplayOnly) next.reason = ShadowReason::RecoveryDisplay;
    else if (catalog == nullptr || !m_recipe.Ready() || !summary.rowSelected ||
        !summary.tableSelected || summary.generation == 0ULL || catalog->schemaVersion != 2U ||
        catalog->mode != EDMRecipe::Mode::ShadowOnly) next.reason = ShadowReason::RecipeUnavailable;
    else if (catalog->profileId != m_edmProcessProfile.machineProfileId)
        next.reason = ShadowReason::MachineProfileMismatch;
    else
    {
        const EDMRecipe::FieldDefinition* servo = EDM20SemanticField(*catalog, "MachiningServoOverride", "%");
        const EDMRecipe::FieldDefinition* reference = EDM20SemanticField(*catalog, "GapVoltageSetpoint", "V");
        EDMRecipe::ParameterSnapshot servoValue{}, referenceValue{};
        if (servo == nullptr || reference == nullptr ||
            !m_recipe.ReadField(servo->id, servoValue) || !servoValue.configured ||
            !m_recipe.ReadField(reference->id, referenceValue) || !referenceValue.configured ||
            servoValue.actualValue < servo->minimum || servoValue.actualValue > servo->maximum ||
            referenceValue.actualValue < reference->minimum || referenceValue.actualValue > reference->maximum)
            next.reason = ShadowReason::SemanticUnitMismatch;
        else
        {
            next.recipeReady = true;
            next.voltageV = static_cast<double>(gap.voltageMv) / 1000.0;
            next.referenceV = static_cast<double>(referenceValue.actualValue) / EDMRecipe::Scale;
            next.overridePercent = static_cast<double>(servoValue.actualValue) / EDMRecipe::Scale;
            if (!gainReady || next.referenceV < 0.0 || next.referenceV > 1000.0)
                next.reason = ShadowReason::CurveInvalid;
            else
            {
                next.curve = EDMGapServo::Evaluate(effectiveServo,
                    next.voltageV, next.referenceV, next.overridePercent);
                if (!next.curve.valid) next.reason = ShadowReason::CurveInvalid;
            }
        }
    }

    if (next.reason == ShadowReason::Ready)
    {
        if (AlarmManager::GetInstance().HasAlarm() || m_state == NCState::ALARM || m_edmState == EDMState::ALARM)
            next.reason = ShadowReason::Alarm;
        else if (m_state == NCState::RESET_STATE || m_resetContinuationPhase != ResetContinuationPhase::IDLE ||
            m_resetSafetyOutputHoldActive) next.reason = ShadowReason::Reset;
        else if (m_state == NCState::HOLD || m_edmState == EDMState::HOLD) next.reason = ShadowReason::Hold;
        else if (m_state == NCState::NOT_READY || m_edmState == EDMState::NOT_READY ||
            !m_externalReadyInterlock) next.reason = ShadowReason::NotReady;
    }

    const bool sourceChanged = !m_edmProcessHaveGap || !EDM20SameSource(gap, m_edmProcessLastGap);
    const bool recipeChanged = m_edmProcessLastRecipeGeneration != summary.generation;
    if ((firstObservation || recipeChanged) && m_edmProcessReady)
    {
        // RTSS RtPrintf receives text only; the CRT formats all numeric values.
        char gainLine[512]{};
        const int gainLength = std::snprintf(gainLine, sizeof(gainLine),
            "[EDM368] event=GAP_GAIN_PREVIEW_CONFIG ready=%u source=%s E=%u generation=%llu reason=%s field=%u P1=%.6f P2=%.6f P3=%.6f N1=%.6f N2=%.6f N3=%.6f discharge=0\n",
            gainReady ? 1U : 0U, !gainReady ? "UNAVAILABLE" : specialGain.enabled ? "E_SPECIAL" : "PARAMETER_FILE", unsigned(summary.eCode),
            static_cast<unsigned long long>(summary.generation), EDMSpecialGapGainBinding::ReasonName(specialGain.reason),
            unsigned(specialGain.failedFieldId), effectiveServo.positiveGain[0], effectiveServo.positiveGain[1],
            effectiveServo.positiveGain[2], effectiveServo.negativeGain[0], effectiveServo.negativeGain[1], effectiveServo.negativeGain[2]);
        if (gainLength >= 0 && static_cast<std::size_t>(gainLength) < sizeof(gainLine))
            RtPrintf("%s", gainLine);
        else RtPrintf("[EDM368] event=GAP_GAIN_PREVIEW_FORMAT_ERROR ready=0 discharge=0\n");
    }
    const bool serviceGap = !sourceChanged && m_edmProcessHaveGap &&
        ((gap.sampledAtMs > m_edmProcessLastGap.sampledAtMs &&
            gap.sampledAtMs - m_edmProcessLastGap.sampledAtMs > gap.maxAgeMs) ||
            (gap.observedAtMs > m_edmProcessLastGap.observedAtMs &&
                gap.observedAtMs - m_edmProcessLastGap.observedAtMs > gap.maxAgeMs));
    if (next.reason == ShadowReason::Ready && serviceGap)
        next.reason = ShadowReason::AwaitFreshSample;
    if (next.reason != ShadowReason::Ready || sourceChanged || recipeChanged)
    {
        m_edmIdleShortDetector.Reset(); m_edmMachiningShortDetector.Reset();
        m_edmIdleShortResult = EDMGapServo::ShortResult{};
        m_edmMachiningShortResult = EDMGapServo::ShortResult{};
        m_edmProcessNeedFreshSample = true;
    }

    if (next.reason == ShadowReason::Ready)
    {
        const bool duplicate = !sourceChanged && gap.sampleSequence == m_edmProcessLastGap.sampleSequence;
        const bool sequenceBad = !sourceChanged &&
            (gap.sampleSequence < m_edmProcessLastGap.sampleSequence ||
                (duplicate && !EDM20SameSample(gap, m_edmProcessLastGap)) ||
                gap.sampledAtMs < m_edmProcessLastGap.sampledAtMs);
        if (sequenceBad)
        {
            next.reason = ShadowReason::SampleIdentity;
            m_edmIdleShortDetector.Reset(); m_edmMachiningShortDetector.Reset();
            m_edmIdleShortResult = EDMGapServo::ShortResult{};
            m_edmMachiningShortResult = EDMGapServo::ShortResult{};
            m_edmProcessNeedFreshSample = true;
        }
        else if (duplicate && m_edmProcessNeedFreshSample)
            next.reason = ShadowReason::AwaitFreshSample;
        else
        {
            if (!duplicate)
            {
                EDMGapServo::Sample sample{};
                sample.valid = true; sample.voltage = next.voltageV;
                // Dwell is sample time, never a repeatedly advancing polling clock.
                sample.nowMs = gap.sampledAtMs; sample.sequence = gap.sampleSequence;
                m_edmIdleShortResult = m_edmIdleShortDetector.Step(m_edmProcessProfile.servo, sample, false);
                m_edmMachiningShortResult = m_edmMachiningShortDetector.Step(m_edmProcessProfile.servo, sample, true);
                m_edmProcessNeedFreshSample = false;
            }
            next.idleShort = m_edmIdleShortResult;
            next.machiningShort = m_edmMachiningShortResult;
            if (!next.idleShort.valid || !next.machiningShort.valid)
                next.reason = ShadowReason::SampleIdentity;
            else
            {
                next.previewAvailable = true;
                next.previewSpeedMmPerMin = next.curve.limitedSpeedMmPerMin;
                next.machiningScenarioSpeedMmPerMin = next.previewSpeedMmPerMin;
                if (next.machiningShort.shortActive)
                {
                    next.shortRetreatPreview = EDMGapServo::EvaluateShortRetreat(m_edmProcessProfile.servo, next.curve);
                    if (next.shortRetreatPreview.valid)
                        next.machiningScenarioSpeedMmPerMin = next.shortRetreatPreview.signedSpeedMmPerMin;
                    else
                    {
                        next.reason = ShadowReason::CurveInvalid;
                        next.previewAvailable = false;
                        next.previewSpeedMmPerMin = next.machiningScenarioSpeedMmPerMin = 0.0;
                    }
                }
                else if (next.machiningShort.feedInhibited && next.machiningScenarioSpeedMmPerMin > 0.0)
                    next.machiningScenarioSpeedMmPerMin = 0.0;
            }
        }
    }
    // Do not lower the within-source high-water after a contradictory sample.
    const bool mayAdvanceFloor = sourceChanged ? (live && clockValid) :
        (gap.sampleSequence >= m_edmProcessLastGap.sampleSequence &&
            gap.sampledAtMs >= m_edmProcessLastGap.sampledAtMs);
    if (next.reason != ShadowReason::SampleIdentity && mayAdvanceFloor)
    {
        m_edmProcessLastGap = gap;
        m_edmProcessHaveGap = true;
    }
    m_edmProcessLastRecipeGeneration = summary.generation;
    EDM21LogShadowGateTransition(m_edmProcessShadow, next);
    m_edmProcessShadow = next;
    if (firstObservation) RtPrintf("[EDM20_FIX1][BOOT] phase=SHADOW_FIRST_EXIT reason=%u\n", static_cast<unsigned>(next.reason));
    const auto& logConfig = EDMRuntimeLogPolicy::Current();
    if (logConfig.ProcessPreview &&
        !IsEDMZFixtureDiagnosticQuietSameThread() && !IsEDM173DiagnosticQuietSameThread() &&
        (!m_edmProcessLogSeen || (next.observedAtMs >= m_edmProcessLastLogMs &&
            next.observedAtMs - m_edmProcessLastLogMs >=
                static_cast<std::uint64_t>(logConfig.DetailIntervalSec) * 1000ULL)))
        EDM23LogAutomaticRecipe(m_recipe, next.machineProfileId, next.configRevision);
    LogEDMProcessShadowSameThread();
}

void NCManager::LogEDMProcessShadowSameThread() noexcept
{
    if (IsEDMZFixtureDiagnosticQuietSameThread() || IsEDM173DiagnosticQuietSameThread()) return;
    const EDMProcessShadowSnapshot& s = m_edmProcessShadow;
    const auto& logConfig = EDMRuntimeLogPolicy::Current();
    if (m_edmProcessLogSeen && (s.observedAtMs < m_edmProcessLastLogMs ||
        s.observedAtMs - m_edmProcessLastLogMs <
            static_cast<std::uint64_t>(logConfig.DetailIntervalSec) * 1000ULL)) return;
    if (logConfig.ProcessPreview)
    {
    // Three independently bounded records retain the same observation identity.
    // Nine significant digits keep even extreme finite doubles compact; CRT
    // also represents nonfinite diagnostic values without unbounded expansion.
    char line[512]{};
    int length = std::snprintf(line, sizeof(line),
        "[EDM20] event=SHADOW part=STATE logger=FIX2 mode=SHADOW_ONLY cadence=NC_10MS source=%.16s config=%u machine=%u COND=%u E=%u generation=%llu seq=%llu reason=%.32s gainAxisMask=%02X gainApplied=0 machiningActive=0 physicalPermit=0 discharge=0\n",
        EDMGap::SourceName(s.source), static_cast<unsigned>(s.configRevision),
        static_cast<unsigned>(s.machineProfileId), static_cast<unsigned>(s.tableId),
        static_cast<unsigned>(s.eCode), static_cast<unsigned long long>(s.recipeGeneration),
        static_cast<unsigned long long>(s.sampleSequence), EDM20ReasonName(s.reason),
        static_cast<unsigned>(s.activeAxisMask));
    EDM20PrintShadowLine(line, length);
    length = std::snprintf(line, sizeof(line),
        "[EDM20] event=SHADOW part=CURVE logger=FIX2 config=%u generation=%llu seq=%llu V=%.9g refV=%.9g E8=%.9g errorV=%.9g rawMmMin=%.9g limitedMmMin=%.9g\n",
        static_cast<unsigned>(s.configRevision), static_cast<unsigned long long>(s.recipeGeneration),
        static_cast<unsigned long long>(s.sampleSequence), s.voltageV, s.referenceV,
        s.overridePercent, s.curve.errorV, s.curve.rawSpeedMmPerMin, s.curve.limitedSpeedMmPerMin);
    EDM20PrintShadowLine(line, length);
    length = std::snprintf(line, sizeof(line),
        "[EDM20] event=SHADOW part=PREVIEW logger=FIX2 config=%u generation=%llu seq=%llu curvePreviewMmMin=%.9g machiningScenarioMmMin=%.9g idleShort=%.16s machiningShort=%.16s shortRetreatMmMin=%.9g segment=%u saturated=%u limitsConfirmed=%u\n",
        static_cast<unsigned>(s.configRevision), static_cast<unsigned long long>(s.recipeGeneration),
        static_cast<unsigned long long>(s.sampleSequence), s.previewSpeedMmPerMin,
        s.machiningScenarioSpeedMmPerMin, EDM20ShortName(s.idleShort.state), EDM20ShortName(s.machiningShort.state),
        s.shortRetreatPreview.signedSpeedMmPerMin, static_cast<unsigned>(s.curve.segment),
        s.curve.saturated ? 1U : 0U, s.curve.limitsConfirmed ? 1U : 0U);
    EDM20PrintShadowLine(line, length);
    }
    m_edmProcessLogSeen = true;
    m_edmProcessLastLogMs = s.observedAtMs;
}

void NCManager::ReadEDMProcessTuningSameThread(EDMProcessTuningContext& context,
    EDMProcessTuningValues& values) const noexcept
{
    context = EDMProcessTuningContext{}; values = EDMProcessTuningValues{};
    if (!m_edmProcessReady) return;
    context.Generation = m_edmProcessTuningGeneration;
    context.ProfileRevision = m_edmProcessProfile.revision;
    context.MachineProfileId = m_edmProcessProfile.machineProfileId;
    context.SchemaVersion = m_edmProcessProfile.schemaVersion;
    context.ActiveAxisMask = m_edmProcessActiveAxisMask;
    context.Flags = EDM_PROCESS_TUNING_READY;
    context.LiveEditableMask=EDM_PROCESS_TUNING_EDIT_CURVE|EDM_PROCESS_TUNING_EDIT_FLUSH_SPEEDS;
    const auto& parent=*m_g76Sphere;
    const bool liveScope=parent.active&&parent.submitted&&parent.bound&&!parent.gapShadowRevoked&&
        parent.gapBinding.ready&&((parent.sourceG>=1&&parent.sourceG<=3)||parent.sourceG==76)&&
        !parent.feedback.terminal;
    const auto owner=m_motion.GetMotionOwnerLease().owner;
    const bool busyOperation=parent.active||parent.staged||
        (owner!=MotionOwner::NONE&&owner!=MotionOwner::IDLE_HOLD);
    if(liveScope){
        context.ActiveParentSession=parent.session;
        context.LiveStatusFlags=EDM_PROCESS_TUNING_LIVE_ACTIVE;
        const bool specialGain=parent.liveRecipeBinding.ready?parent.liveRecipeBinding.specialGain.enabled:
            parent.gapBinding.specialGain.enabled;
        if(specialGain)context.LiveStatusFlags|=EDM_PROCESS_TUNING_LIVE_SPECIAL_E_GAIN;
        const auto& feedback=parent.feedback;
        if(feedback.session==parent.session&&feedback.identity.epoch==parent.identity.epoch&&
           feedback.identity.segmentId==parent.identity.segmentId&&
           feedback.identity.sourceBlockId==parent.identity.sourceBlockId&&
           feedback.identity.source==parent.identity.source&&feedback.owner.Matches(parent.owner)){
            context.RtCurveGeneration=feedback.liveCurveTuningGeneration;
            context.RtFlushGeneration=feedback.liveFlushTuningGeneration;
        }
        if(context.RtCurveGeneration<context.Generation)context.LiveStatusFlags|=EDM_PROCESS_TUNING_LIVE_CURVE_PENDING;
        if(context.RtFlushGeneration<context.Generation)context.LiveStatusFlags|=EDM_PROCESS_TUNING_LIVE_FLUSH_PENDING;
    }
    if (!Close_System_Com_flag && m_edmProcessTuningGeneration != UINT64_MAX &&
        m_edmProcessProfile.revision != UINT32_MAX&&(!busyOperation||liveScope))
        context.Flags |= EDM_PROCESS_TUNING_CAN_APPLY;
    EDMProcessTuning::Encode(m_edmProcessProfile, values);
}

EDMProcessTuningStatus NCManager::ApplyEDMProcessTuningSameThread(
    const EDMProcessTuningRequest& request) noexcept
{
    if (!EDMProcessTuning::Canonical(request)) return EDMProcessTuningStatus::InvalidCommand;
    if (!m_edmProcessReady) return EDMProcessTuningStatus::Unavailable;
    if (Close_System_Com_flag || m_edmProcessTuningGeneration == UINT64_MAX ||
        m_edmProcessProfile.revision == UINT32_MAX) return EDMProcessTuningStatus::NotAllowed;
    if (request.ExpectedGeneration != m_edmProcessTuningGeneration) return EDMProcessTuningStatus::Stale;
    EDM20::ProcessProfile candidate{};
    if (!EDMProcessTuning::DecodeSelected(request, m_edmProcessProfile, candidate))
        return EDMProcessTuningStatus::DomainRejected;
    // Physical parent gains are immutable boot banks. Do not acknowledge a
    // changed HMI profile while RT would still hold its previous bank. Other
    // process values and exact no-op gain submissions retain normal tuning.
    if(EDM382::Current().enabled&&
       !SameManualGapZAxisGains382(candidate.axisGains,m_edmProcessProfile.axisGains)){
        RtPrintf("[EDM382] event=TUNING_REJECT reason=PHYSICAL_AXIS_GAIN_RESTART_REQUIRED generation=%llu applied=0 source=EDMDischargeAxisGain.ini_EDMFlushAxisGain.ini\n",
            static_cast<unsigned long long>(m_edmProcessTuningGeneration));
        return EDMProcessTuningStatus::NotAllowed;
    }
    const auto owner=m_motion.GetMotionOwnerLease().owner;
    auto& parent=*m_g76Sphere;
    const bool busyOperation=parent.active||parent.staged||
        (owner!=MotionOwner::NONE&&owner!=MotionOwner::IDLE_HOLD);
    // Running machining accepts only the explicitly scoped curve/speed
    // subset. All other edits reject before changing a generation or profile.
    if(busyOperation&&!NCG76SphereGapBinding::OnlyLiveProcessChanges(m_edmProcessProfile,candidate))
        return EDMProcessTuningStatus::NotAllowed;
    const bool collisionThresholdsChanged =
        !SameCollisionThresholds(candidate.servo, m_edmProcessProfile.servo);
    if (collisionThresholdsChanged) {
        // Threshold changes apply only between operations. Unrelated live
        // tuning does not reset the RT detector or invalidate dwell evidence.
        const MotionOwner owner = m_motion.GetMotionOwnerLease().owner;
        if (owner != MotionOwner::NONE && owner != MotionOwner::IDLE_HOLD)
            return EDMProcessTuningStatus::NotAllowed;
    }
    std::array<EDM20::GainResolution, 8> discharge{}, flush{};
    for (std::size_t axis = 0U; axis < 8U; ++axis) {
        if ((m_edmProcessActiveAxisMask & (1U << axis)) == 0U) continue;
        discharge[axis] = EDM20::ResolveAxisGains(candidate.axisGains, EDM20::GainBank::Discharge, axis, m_edmCncGainBaseline[axis]);
        flush[axis] = EDM20::ResolveAxisGains(candidate.axisGains, EDM20::GainBank::Flush, axis, m_edmCncGainBaseline[axis]);
        if (discharge[axis].status != EDM20::GainResolveStatus::Ready ||
            flush[axis].status != EDM20::GainResolveStatus::Ready) return EDMProcessTuningStatus::DomainRejected;
    }
    // Validate the entire candidate and the frozen physical envelope before
    // the NC commit. RT receives only its independently scoped sidecar later.
    candidate.revision = m_edmProcessProfile.revision + 1U;
    candidate.servo.revision = candidate.revision;
    const auto generation=m_edmProcessTuningGeneration+1ULL;
    NCG76SphereGapProcess::Config liveConfig{};
    if(busyOperation&&!PrepareG76SphereLiveTuningSameThread(candidate,generation,liveConfig))
        return EDMProcessTuningStatus::NotAllowed;
    // Protection changes publish before the idle commit. Running curve/feed
    // changes remain scoped requests until their separate RT receipts arrive.
    if (collisionThresholdsChanged &&
        !m_motion.ConfigureCollisionProtection(candidate.servo, true))
        return EDMProcessTuningStatus::NotAllowed;
    m_edmProcessProfile = candidate;
    if (collisionThresholdsChanged) LogCollisionConfiguration(candidate.servo);
    m_edmDischargeGains = discharge; m_edmFlushGains = flush;
    m_edmProcessTuningGeneration=generation;
    if(busyOperation){
        AcceptG76SphereLiveRecipeSameThread(parent.liveRecipePreparedBinding,parent.liveOrbitPreparedBinding,
            candidate,generation,liveConfig);
        RtPrintf("[EDM386-PROCESS-LIVE] event=QUEUED session=%llu generation=%llu curve=NEXT_RT flush=NEXT_FLUSH_BOUNDARY discharge=0\n",
            static_cast<unsigned long long>(parent.session),static_cast<unsigned long long>(generation));
    }
    // Curve-only tuning must not reset any dwell or short-state history.
    // Physical protection has its own RT detector; this covers NC previews.
    if(!busyOperation){
        m_edmIdleShortDetector.Reset(); m_edmMachiningShortDetector.Reset();
        m_edmIdleShortResult = EDMGapServo::ShortResult{};
        m_edmMachiningShortResult = EDMGapServo::ShortResult{};
    }
    m_edmProcessNeedFreshSample = true;
    m_edmProcessShadow = EDMProcessShadowSnapshot{};
    return EDMProcessTuningStatus::Success;
}
