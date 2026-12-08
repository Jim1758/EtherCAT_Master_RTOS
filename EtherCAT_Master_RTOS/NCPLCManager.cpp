#include "NCPLCManager.h"
#include "NCManager.h"
#include "MotionCore.h"
#include "PLCManager.h"
#include "NCPLCMap.h"
#include "AlarmManager.h"
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include "EDMShortCircuitProtection.h"
#include <windows.h> // Explicit Windows SDK types before RTX SDK declarations.
#include <rtapi.h> // BASE65 START_DIAG1: supervisory diagnostics only.

namespace {
// NC thread only. RTSS receives one bounded string, no floating-point varargs.
void PrintCollisionDiagnostic(const char* format, ...) noexcept {
    char line[481]{};
    va_list args;va_start(args,format);
    const int count=std::vsnprintf(line,sizeof(line),format,args);
    va_end(args);
    if(count<0 || static_cast<unsigned>(count)>=sizeof(line)) {
        RtPrintf("%s","[SHORT] build=EDM280 event=LOG_FORMAT_FAILURE dataValid=0\n");
        return;
    }
    RtPrintf("%s",line);
}

// DR200 is a signed 32-bit counter. A wrap is one count in the same direction.
std::int32_t ManualMpgDelta(std::int32_t current, std::int32_t previous) noexcept
{
    std::int64_t delta = static_cast<std::int64_t>(current) - previous;
    if (delta > 2147483647LL) delta -= 4294967296LL;
    else if (delta < -2147483648LL) delta += 4294967296LL;
    return static_cast<std::int32_t>(delta);
}
}

// =========================================================
// Constructor
// =========================================================
NCPLCManager::NCPLCManager(NCManager& nc, MotionCore& motion, PLCManager& plc)
    : m_nc(nc), m_motion(motion), m_plc(plc)
{
    // Fail-safe startup: PLC C20 defaults OFF; the first scan samples its actual level.
    m_edmProtectionBypass=false;
    m_motion.SetManualShortBypass(false);
    m_plc.Set_S(NCPLC::S::EDM_PROTECTION_BYPASS_ACTIVE,false);
    m_lastMPGCount = static_cast<int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT)); // MPG DR200 baseline. Avoid a startup jump if DR200 is already non-zero.
}

// ============================================================================
// Stage NC-0.1F - Manual Motion Owner / Axis Command Mailbox Helpers
// ============================================================================
MotionCommandSource NCPLCManager::GetManualCommandSource() const noexcept
{
    return ResolveMotionCommandSourceForOwner(m_manualMotionLease.owner);
}

bool NCPLCManager::QueueManualStop(
    int axisIndex, double decelerationTime) noexcept
{
    return m_motion.SubmitAxisStopMove(
        axisIndex, decelerationTime, GetManualCommandSource(),
        m_manualMotionLease);
}

bool NCPLCManager::QueueManualVelocity(
    int axisIndex, double velocity, double accelerationTime) noexcept
{
    if(m_manualShortGateActive)return false; // Producer gate; RT repeats the live source check.
    return m_motion.SubmitAxisVelocityMove(
        axisIndex, velocity, accelerationTime, GetManualCommandSource(),
        m_manualMotionLease);
}

bool NCPLCManager::QueueManualMPG(
    int axisIndex, double targetPosition, double maximumVelocity,
    double accelerationTime, double decelerationTime) noexcept
{
    if(m_manualShortGateActive)return false; // Producer gate; RT repeats the live source check.
    return m_motion.SubmitAxisMPGMove(
        axisIndex, targetPosition, maximumVelocity, accelerationTime,
        decelerationTime, GetManualCommandSource(), m_manualMotionLease);
}

bool NCPLCManager::QueueManualMove(
    int axisIndex, double targetPosition, double targetVelocity,
    double accelerationTime, double decelerationTime,
    bool useShortestPath) noexcept
{
    if(m_manualShortGateActive)return false; // Producer gate; RT repeats the live source check.
    return m_motion.SubmitAxisMoveToPosition(
        axisIndex, targetPosition, targetVelocity, accelerationTime,
        decelerationTime, useShortestPath, GetManualCommandSource(),
        m_manualMotionLease);
}

bool NCPLCManager::HasActiveManualAxis() const noexcept
{
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        if (m_jogActive[i]) return true;
    }
    return false;
}

void NCPLCManager::ReleaseManualMotionOwnerIfStopped() noexcept
{
    if (m_manualMoveMode != ManualMoveMode::NONE ||
        HasActiveManualAxis())
    {
        return;
    }

    if (m_manualMotionLease.IsValid())
    {
        m_motion.ReleaseMotionOwner(m_manualMotionLease);
    }
    m_manualMotionLease = MotionOwnerLease{};
}

// =========================================================
// Main Cyclic Process
// =========================================================
void NCPLCManager::Process()
{
    // Single control-side consumer for RT mailbox results.
    m_motion.ProcessAxisCommandResults();
    UpdateCollisionProtectionSameThread(); // C20 and physical status stay current on safety early returns.

    ProcessSafetyInputs(); // 1. Safety First

    // =====================================================
    // 2. Active Safety Input Gate
    // C5 Emergency, C140~147 Axis Protection
    // 只要這些 Level Safety Input 還存在，後面的 Start / Reset / JOG / HOME / AUX 全部禁止。
    // Hard Limit C180/C190 不放在這裡，因為之後需要允許反方向 Recovery。
    // =====================================================
    bool safetyInputActive = m_plc.Get_C(NCPLC::C::EMERGENCY_STOP);

    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        const bool axisProtect = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::AXIS_PROTECT_STOP_BASE, i));
        if (axisProtect)
        {
            safetyInputActive = true;
            break;
        }
    }

    // Observe the physical START level even when command dispatch is blocked.
    const bool diagnosticStartLevel = m_plc.Get_C(NCPLC::C::CYCLE_START);
    if (diagnosticStartLevel != m_startDiagnosticLevel)
    {
        m_startDiagnosticLevel = diagnosticStartLevel;
        RtPrintf("[PLC-START-DIAG] LEVEL C12=%u C11=%u safety=%u previousC12=%u nc=%d\n",
            diagnosticStartLevel ? 1U : 0U, m_plc.Get_C(NCPLC::C::SERVO_READY) ? 1U : 0U,
            safetyInputActive ? 1U : 0U, m_prevCycleStart ? 1U : 0U, static_cast<int>(m_nc.GetState()));
    }
    if (safetyInputActive)
    {
        m_prevCycleStart = diagnosticStartLevel;
        m_cycleStartRearmRequired = true;
        ProcessHmiHandJog(true);
        if (!ProcessG213ManualInputs(true))
        {
            // The normal manual input handler is skipped by the safety gate.
            m_lastMPGCount = static_cast<std::int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT));
        }
        SyncNCStateToPLC();
        return;
    }

    // 3. PLC -> NC
    ProcessGlobalInputs();
    ProcessHomeInputs();
    ProcessHmiHandJog(false);
    ProcessManualInputs();
    ProcessAuxiliaryHandshake();

    // 4. NC -> PLC
    SyncNCStateToPLC();
}

// =========================================================
// Global PLC Inputs
// =========================================================
void NCPLCManager::ProcessGlobalInputs()
{
    m_servoReady = m_plc.Get_C(NCPLC::C::SERVO_READY); // C11 - Servo / Machine Ready (Level Signal)
    m_nc.SetExternalReadyInterlock(m_servoReady);

    const bool reset = m_plc.Get_C(NCPLC::C::RESET);
    const bool controlledStop = m_plc.Get_C(NCPLC::C::CONTROLLED_STOP);
    if (reset && !m_prevReset)
    {
        m_nc.Reset();
    }
    else if (!reset && controlledStop && !m_prevControlledStop)
    {
        m_nc.FeedHold();
    }
    m_prevReset = reset;
    m_prevControlledStop = controlledStop;

    // Apply panel selections before evaluating a START from this PLC scan.
    m_nc.SetSingleBlockEnabled(m_plc.Get_C(NCPLC::C::SINGLE_BLOCK));
    m_nc.SetOptionalStopEnabled(m_plc.Get_C(NCPLC::C::OPTIONAL_STOP));
    m_nc.SetBlockSkipEnabled(m_plc.Get_C(NCPLC::C::BLOCK_SKIP));
    m_nc.SetPositioningDryRunRequested(m_plc.Get_C(NCPLC::C::POSITIONING_DRY_RUN));

    // =====================================================
    // C12 - Cycle Start (Rising Edge)
    // Cycle Start 必須確認：1. C11 Servo Ready 2. 沒有任何 Hard Limit 3. 不在任何 Manual Move Mode 4. 沒有 JOG Axis 還在動作
    // =====================================================
    const bool cycleStart = m_plc.Get_C(NCPLC::C::CYCLE_START);
    // Following an interlock, START must first be seen released on a normal scan.
    if (!cycleStart)
    {
        m_cycleStartRearmRequired = false;
    }

    const bool startEdge = cycleStart && !m_prevCycleStart;
    const bool startInhibited = m_cycleStartRearmRequired || reset || controlledStop;
    if (startEdge && startInhibited)
    {
        RtPrintf("[PLC-START-DIAG] EDGE result=DISCARDED rearm=%u reset=%u hold=%u\n",
            m_cycleStartRearmRequired ? 1U : 0U, reset ? 1U : 0U, controlledStop ? 1U : 0U);
    }
    else if (startEdge)
    {
        // =================================================
        // HOME Resume Gate
        //
        // 一般 Cycle Start：任何 Hard Limit 都禁止。
        //
        // LIMIT_ONLY / LIMIT_INDEX HOME 暫停時：
        // 預期方向 Limit 可能仍然 ON，必須允許 C12 Resume，
        // 讓軸繼續 Backoff 離開 Limit。
        // =================================================

        const bool homingResume =
            m_nc.Homing.IsActive() &&
            (m_nc.Homing.IsPaused() ||
                m_nc.Homing.IsHoldDecelerating());


        bool hardLimitActive =
            false;

        for (int i = 0;
            i < NCPLC::AXIS_COUNT;
            ++i)
        {
            const bool positiveLimit =
                m_plc.Get_C(
                    NCPLC::C::AxisPoint(
                        NCPLC::C::POSITIVE_LIMIT_BASE,
                        i));

            const bool negativeLimit =
                m_plc.Get_C(
                    NCPLC::C::AxisPoint(
                        NCPLC::C::NEGATIVE_LIMIT_BASE,
                        i));


            const bool expectedPositive =
                homingResume &&
                m_nc.Homing.IsExpectedPositiveHardLimit(i);

            const bool expectedNegative =
                homingResume &&
                m_nc.Homing.IsExpectedNegativeHardLimit(i);


            if ((positiveLimit &&
                !expectedPositive) ||
                (negativeLimit &&
                    !expectedNegative))
            {
                hardLimitActive =
                    true;

                break;
            }
        }

        // Manual Move Mode Check: 直接讀 PLC Raw Mode，不依賴上一 Scan 的 m_manualMoveMode，因為 ProcessGlobalInputs() 比 ProcessManualInputs() 先執行。
        const bool continuousJogMode = m_plc.Get_C(NCPLC::C::JOG_MODE);
        const bool fineJogMode = m_plc.Get_C(NCPLC::C::FINE_JOG_MODE);
        const bool inchJogMode = m_plc.Get_C(NCPLC::C::INCH_JOG_MODE);
        const bool mpgMode = m_plc.Get_C(NCPLC::C::MPG_MODE);
        const bool manualMoveModeActive = continuousJogMode || fineJogMode || inchJogMode || mpgMode;

        // JOG Motion Ownership Check: 即使 C19 已經 OFF，軸可能還在 JOG_dec_time 減速。此時不能 Start 自動程式。
        bool jogAxisActive = false;
        for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
        {
            if (m_jogActive[i])
            {
                jogAxisActive = true;
                break;
            }
        }

        const bool noHomeOwnershipConflict =
            !m_nc.Homing.IsActive() ||
            homingResume;


        const bool cycleStartAllowed =
            m_servoReady &&
            !hardLimitActive &&
            !manualMoveModeActive &&
            !jogAxisActive &&
            noHomeOwnershipConflict;
        RtPrintf("[PLC-START-DIAG] EDGE result=%s servo=%u limit=%u manual=%u jog=%u homeOK=%u nc=%d\n",
            cycleStartAllowed ? "DISPATCH" : "BLOCKED", m_servoReady ? 1U : 0U,
            hardLimitActive ? 1U : 0U, manualMoveModeActive ? 1U : 0U,
            jogAxisActive ? 1U : 0U, noHomeOwnershipConflict ? 1U : 0U, static_cast<int>(m_nc.GetState()));
        if (cycleStartAllowed)
        {
            m_nc.CycleStart();
            m_nc.PrintProgramStartDiagnostic();
        }
    }
    m_prevCycleStart = cycleStart;

    const bool servoFaultReset = m_plc.Get_C(NCPLC::C::SERVO_FAULT_RESET); // C14 - Servo Fault Reset (Rising Edge) 不使用 ResetAllFaults() 避免清除 Group Command Queue。
    if (servoFaultReset && !m_prevServoFaultReset)
    {
        if (m_nc.GetState() != NCState::RUN) // RUN 中禁止 Servo Fault Reset
        {
            for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
            {
                AxisContext& axis = m_motion.GetAxisContext(i);
                if (!axis.isExist) continue;

                const bool needsReset = axis.isFault || axis.isLagAlarm || axis.state == MotionState::MotionState_ERROR || axis.state == MotionState::MotionState_ESTOP;
                if (!needsReset) continue;

                m_motion.RequestAxisFaultReset(i);
            }
        }
    }
    m_prevServoFaultReset = servoFaultReset;
}

// =========================================================
// Safety Inputs
// =========================================================
void NCPLCManager::ProcessSafetyInputs()
{
    const bool emergencyStop = m_plc.Get_C(NCPLC::C::EMERGENCY_STOP); // C5 - Emergency Stop (Level Sensitive Stop, Alarm only Rising Edge)
    if (emergencyStop)
    {
        m_motion.RequestEmergencyStopAllAxes(); // 每 Scan 維持全軸停止
        m_nc.ChangeState(NCState::ALARM);

        if (!m_prevEmergencyStop) // Alarm 只建立一次
        {
            AlarmManager::GetInstance().Trigger(AlarmManager::EMG_STOP);
        }
    }
    m_prevEmergencyStop = emergencyStop;

    bool axisProtectionActive = false; // C140 ~ C147 Axis Protection (Level Sensitive Stop, Rising Edge Alarm)
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        const bool axisProtect = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::AXIS_PROTECT_STOP_BASE, i));
        if (axisProtect)
        {
            axisProtectionActive = true;
            if (!m_prevAxisProtect[i])
            {
                AxisContext& axis = m_motion.GetAxisContext(i);
                const int alarmAxisIndex = axis.isExist ? axis.axisIndex : i;
                AlarmManager::GetInstance().Trigger(AlarmManager::MANUAL_AXIS_PROTECT, 0, alarmAxisIndex);
            }
        }
        m_prevAxisProtect[i] = axisProtect;
    }

    if (axisProtectionActive) // C140~147 持續 ON，就持續維持全機 Emergency Stop。
    {
        m_motion.RequestEmergencyStopAllAxes();
        m_nc.ChangeState(NCState::ALARM);
    }

    // =====================================================
    // C180 ~ C187 (+OT), C190 ~ C197 (-OT)
    // Hard Limit 只在 Rising Edge: 1. Trigger Alarm 2. Emergency Stop All Axes 3. NC -> ALARM
    // 持續 ON 不重新 Emergency Stop，因為之後 Manual Recovery 必須允許朝離開 Limit 的方向移動。
    // =====================================================
    bool hardLimitTriggered = false;
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        AxisContext& axis = m_motion.GetAxisContext(i);
        const int alarmAxisIndex = axis.isExist ? axis.axisIndex : i;

        const bool positiveLimit = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::POSITIVE_LIMIT_BASE, i)); // +OT
        const bool negativeLimit = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::NEGATIVE_LIMIT_BASE, i)); // -OT

        axis.hardLimitPositive = positiveLimit;
        axis.hardLimitNegative = negativeLimit;

        // =====================================================
        // G81 HOME Expected Hard Limit
        //
        // 一般情況：
        //
        //     +OT / -OT Rising Edge
        //         -> 3002 HARD_LIMIT
        //         -> Emergency Stop
        //
        // LIMIT_INDEX / LIMIT_ONLY 尋原點時：
        //
        // 只有「正在 HOME 的軸」
        // +
        // 「正確 HomeDirection」
        // +
        // 「允許接觸 Hard Limit 的 HomeState」
        //
        // 才能把該方向 Hard Limit 視為正常 HOME Event。
        //
        // 相反方向 Hard Limit：永遠 Alarm。
        // +OT / -OT 同時 ON：永遠異常。
        // =====================================================

        const bool bothHardLimits =
            positiveLimit &&
            negativeLimit;

        const bool expectedPositiveHomeLimit =
            !bothHardLimits &&
            m_nc.Homing.IsExpectedPositiveHardLimit(i);

        const bool expectedNegativeHomeLimit =
            !bothHardLimits &&
            m_nc.Homing.IsExpectedNegativeHardLimit(i);

        const bool positiveLimitRising =
            positiveLimit &&
            !m_prevPositiveLimit[i];

        const bool negativeLimitRising =
            negativeLimit &&
            !m_prevNegativeLimit[i];

        const bool axisHoming =
            m_nc.Homing.IsAxisHoming(i);

        // HOME 中正負極限同時 ON，使用專用 HOME Alarm，
        // 避免同一 Scan 重複建立兩筆一般 HARD_LIMIT。
        if (bothHardLimits &&
            (positiveLimitRising || negativeLimitRising))
        {
            AlarmManager::GetInstance().Trigger(
                axisHoming
                ? AlarmManager::HOME_BOTH_LIMITS
                : AlarmManager::HARD_LIMIT,
                0,
                alarmAxisIndex);

            hardLimitTriggered = true;
        }
        else
        {
            if (positiveLimitRising &&
                !expectedPositiveHomeLimit)
            {
                AlarmManager::GetInstance().Trigger(
                    axisHoming
                    ? AlarmManager::HOME_OPPOSITE_LIMIT
                    : AlarmManager::HARD_LIMIT,
                    0,
                    alarmAxisIndex);

                hardLimitTriggered = true;
            }

            if (negativeLimitRising &&
                !expectedNegativeHomeLimit)
            {
                AlarmManager::GetInstance().Trigger(
                    axisHoming
                    ? AlarmManager::HOME_OPPOSITE_LIMIT
                    : AlarmManager::HARD_LIMIT,
                    0,
                    alarmAxisIndex);

                hardLimitTriggered = true;
            }
        }
        // =====================================================
        // Final Travel Direction Block State
        //
        // Physical +OT / -OT 永遠有效。
        // Software Limit 只有 CoordinateManager 判定 Active 時生效。
        //
        // 這兩個欄位只代表「該方向目前能不能再繼續走」，
        // 不代表 Alarm。
        // =====================================================

        axis.positiveTravelBlocked =
            axis.hardLimitPositive ||
            !m_nc.GetCoordSys().CanMoveSoftwarePositive(axis);

        axis.negativeTravelBlocked =
            axis.hardLimitNegative ||
            !m_nc.GetCoordSys().CanMoveSoftwareNegative(axis);

        m_prevPositiveLimit[i] = positiveLimit; // Edge Memory
        m_prevNegativeLimit[i] = negativeLimit;
    }

    if (hardLimitTriggered) // 本 Scan 有新的 Hard Limit
    {
        m_motion.RequestEmergencyStopAllAxes();
        m_nc.ChangeState(NCState::ALARM);
    }
}

// =========================================================
// Manual Inputs
// =========================================================
void NCPLCManager::UpdateHmiManualShortRelease(bool plcBypass) noexcept
{
    const auto state = m_nc.GetState();
    const auto owner = m_motion.GetMotionOwnerLease().owner;
    bool permitted = !plcBypass && m_collisionValid && m_collisionShortActive &&
        m_nc.GetMode() == NCOperationMode::MANUAL &&
        (state == NCState::READY || state == NCState::IDLE) &&
        (owner == MotionOwner::NONE || owner == MotionOwner::IDLE_HOLD ||
         owner == MotionOwner::JOG || owner == MotionOwner::MPG) &&
        m_plc.Get_C(NCPLC::C::SERVO_READY) && !m_plc.Get_C(NCPLC::C::EMERGENCY_STOP) &&
        !m_plc.Get_C(NCPLC::C::RESET) && !m_plc.Get_C(NCPLC::C::CONTROLLED_STOP) &&
        !m_nc.Homing.IsActive() && !AlarmManager::GetInstance().HasAlarm();
    if (permitted) {
        for (int i = 0; i < NCPLC::AXIS_COUNT; ++i) {
            const auto& axis = m_motion.GetAxisContext(i);
            if (m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::AXIS_PROTECT_STOP_BASE, i)) ||
                (axis.isExist && (axis.isFault || axis.isLagAlarm ||
                 axis.state == MotionState::MotionState_ERROR || axis.state == MotionState::MotionState_ESTOP))) {
                permitted = false;
                break;
            }
        }
    }
    // Same RTX QPC domain as the independent 250 us expiry check.
    static std::uint64_t frequency = 0;
    LARGE_INTEGER counter{};
    if (permitted && !frequency) {
        LARGE_INTEGER value{};
        if (RtQueryPerformanceFrequency(&value) && value.QuadPart > 0)
            frequency = static_cast<std::uint64_t>(value.QuadPart);
    }
    const bool clockValid = permitted && frequency && RtQueryPerformanceCounter(&counter) && counter.QuadPart > 0;
    const auto now = clockValid ? static_cast<std::uint64_t>(counter.QuadPart) : 0ULL;
    const auto action = m_plc.PollHmiShortRelease(now, frequency, clockValid);
    if (action == EDMManualShortRelease::Action::Cancel) {
        m_motion.CancelHmiManualShortRelease();
        return;
    }
    if (action != EDMManualShortRelease::Action::Arm || HasActiveManualAxis()) return;
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i) {
        const auto& axis = m_motion.GetAxisContext(i);
        if ((axis.isExist && axis.state != MotionState::MotionState_IDLE) ||
            m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE, i)) ||
            m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE, i))) return;
    }
    if (m_plc.Get_C(NCPLC::C::MPG_MODE) &&
        static_cast<std::int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT)) != m_lastMPGCount) return;
    m_motion.ArmHmiManualShortRelease(now, frequency);
}

void NCPLCManager::UpdateCollisionProtectionSameThread() noexcept
{
    const bool previousValid=m_collisionValid,previousShort=m_collisionShortActive;
    const bool previousBypass=m_edmProtectionBypass;
    const auto previousStopSequence=m_collisionManualStopSequence;
    const bool plcBypass = m_plc.Get_C(NCPLC::C::EDM_PROTECTION_BYPASS);
    m_motion.SetManualShortBypass(plcBypass);
    EDMShortCircuitProtection::Snapshot observed{};
    const bool ready=m_motion.ReadCollisionProtection(observed);
    m_collisionValid=ready&&observed.valid;
    if(ready){
        // The RT snapshot retains its accepted short level through invalid input.
        m_collisionShortActive=observed.shortActive;
        m_collisionSequence=observed.sequence;
        m_collisionManualStopSequence=observed.manualStopSequence;
    }
    UpdateHmiManualShortRelease(plcBypass);
    const bool hmiActive = m_motion.HmiManualShortReleaseActive();
    if (m_hmiManualShortWasActive && !hmiActive) m_manualShortRearm.releaseRequired = true;
    m_hmiManualShortWasActive = hmiActive;
    m_edmProtectionBypass = plcBypass || hmiActive;
    // A busy/missing read invalidates admission but never clears accepted S207.
    m_plc.Set_S(NCPLC::S::SHORT_ACTIVE,m_collisionShortActive);
    m_plc.Set_S(NCPLC::S::EDM_PROTECTION_BYPASS_ACTIVE,m_edmProtectionBypass);
    if(!m_collisionLogInitialized||previousValid!=m_collisionValid||
       previousShort!=m_collisionShortActive||previousBypass!=m_edmProtectionBypass||
       previousStopSequence!=m_collisionManualStopSequence){
        m_collisionLogInitialized=true;
        PrintCollisionDiagnostic("[SHORT] build=EDM280 event=SHORT_STATE valid=%u short=%u bypass=%u S207=%u S202=%u sequence=%llu manualStopSequence=%llu source=PHYSICAL\n",
            m_collisionValid?1U:0U,m_collisionShortActive?1U:0U,m_edmProtectionBypass?1U:0U,
            m_collisionShortActive?1U:0U,m_edmProtectionBypass?1U:0U,
            static_cast<unsigned long long>(m_collisionSequence),static_cast<unsigned long long>(m_collisionManualStopSequence));
    }
}

bool NCPLCManager::ApplyManualCollisionGateSameThread(bool mpgInputSelected) noexcept
{
    const auto currentMPG=static_cast<int32_t>(m_plc.GetMemory("DR",NCPLC::DR::MPG_ENCODER_COUNT));
    bool directionsReleased=true,stopped=true;
    const bool ownsManual=m_manualMotionLease.IsValid()&&
        (m_manualMotionLease.owner==MotionOwner::JOG||m_manualMotionLease.owner==MotionOwner::MPG)&&
        m_motion.IsMotionOwnerLeaseCurrent(m_manualMotionLease);
    std::uint32_t activeMask=0U;
    for(int i=0;i<NCPLC::AXIS_COUNT;++i){
        if(m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE,i))||
           m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE,i)))directionsReleased=false;
        const auto& axis=m_motion.GetAxisContext(i);
        if(axis.state==MotionState::MotionState_IDLE){
            m_jogActive[i]=false;m_manualShortStopQueued[i]=false;
        }else if(m_jogActive[i]||(ownsManual&&axis.isExist&&
            (axis.state==MotionState::MotionState_VELOCITY||axis.state==MotionState::MotionState_MOVING||
             axis.state==MotionState::MotionState_MPG||axis.state==MotionState::MotionState_STOPPING))){
            stopped=false;activeMask|=1U<<static_cast<unsigned>(i);
        }
    }
    const bool newStop=m_collisionManualStopSequence!=m_manualObservedStopSequence;
    m_manualObservedStopSequence=m_collisionManualStopSequence;
    // C20 only bypasses valid short contact. Invalid physical source is never bypassed.
    const bool blocked=!m_collisionValid||(m_collisionShortActive&&!m_edmProtectionBypass);
    const bool previousGate=m_manualShortGateActive;
    const bool mpgQuiet=!mpgInputSelected||currentMPG==m_lastMPGCount;
    const auto retireStoppedManualLease=[&]() noexcept {
        if(!directionsReleased||!mpgQuiet||!stopped)return false;
        if(m_manualMotionLease.IsValid()){
            if(m_motion.IsMotionOwnerLeaseCurrent(m_manualMotionLease)&&
               !m_motion.ReleaseMotionOwner(m_manualMotionLease))return false;
            m_manualMotionLease=MotionOwnerLease{};
        }
        return true;
    };
    m_manualShortGateActive=m_manualShortRearm.Update(blocked,newStop,directionsReleased,mpgQuiet,stopped);
    // RT holds a tripped owner generation even after contact clears/bypass turns ON.
    // An incident first observed already clear still retires its old manual lease.
    if(!m_manualShortGateActive&&(newStop||previousGate)&&!retireStoppedManualLease()){
        m_manualShortRearm.releaseRequired=true;m_manualShortGateActive=true;
    }
    if(!m_manualShortGateActive){
        if(previousGate){
            for(bool& queued:m_manualShortStopQueued)queued=false;
            m_manualShortLoggedStopMask=0U;
            PrintCollisionDiagnostic("[SHORT] build=EDM280 event=MANUAL_SHORT_REARM valid=%u short=%u bypass=%u sequence=%llu manualStopSequence=%llu directionsReleased=1 stopped=1\n",
                m_collisionValid?1U:0U,m_collisionShortActive?1U:0U,m_edmProtectionBypass?1U:0U,
                static_cast<unsigned long long>(m_collisionSequence),static_cast<unsigned long long>(m_collisionManualStopSequence));
        }
        return false;
    }
    m_manualMoveMode=ManualMoveMode::NONE;
    std::uint32_t queuedMask=0U;
    for(int i=0;i<NCPLC::AXIS_COUNT;++i){
        const bool positive=m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE,i));
        const bool negative=m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE,i));
        m_prevJogPositive[i]=positive;m_prevJogNegative[i]=negative;
        m_jogPositive[i]=m_jogNegative[i]=false;
        auto& axis=m_motion.GetAxisContext(i);
        if(!ownsManual||!axis.isExist||m_manualShortStopQueued[i])continue;
        if(axis.state==MotionState::MotionState_STOPPING){m_manualShortStopQueued[i]=true;continue;}
        if(axis.state!=MotionState::MotionState_VELOCITY&&axis.state!=MotionState::MotionState_MOVING&&
           axis.state!=MotionState::MotionState_MPG)continue;
        const double deceleration=axis.state==MotionState::MotionState_MOVING?axis.INCH_dec_time:axis.JOG_dec_time;
        if(QueueManualStop(i,deceleration)){
            m_manualShortStopQueued[i]=true;m_jogActive[i]=true;
            queuedMask|=1U<<static_cast<unsigned>(i);
        }
    }
    m_lastMPGCount=currentMPG; // Consume blocked handwheel counts; never replay them after clear/bypass.
    if(!previousGate||(queuedMask&~m_manualShortLoggedStopMask)!=0U){
        m_manualShortLoggedStopMask|=queuedMask;
        PrintCollisionDiagnostic("[SHORT] build=EDM280 event=MANUAL_SHORT_STOP valid=%u short=%u bypass=%u sequence=%llu manualStopSequence=%llu activeMask=%u queuedMask=%u noAlarm=1\n",
            m_collisionValid?1U:0U,m_collisionShortActive?1U:0U,m_edmProtectionBypass?1U:0U,
            static_cast<unsigned long long>(m_collisionSequence),static_cast<unsigned long long>(m_collisionManualStopSequence),
            activeMask,queuedMask);
    }
    if(directionsReleased&&mpgQuiet&&stopped)(void)retireStoppedManualLease();
    return true;
}

bool NCPLCManager::ProcessG213ManualInputs(bool safetyBlocked) noexcept
{
    std::uint64_t session = 0U;
    unsigned lockedAxis = 0U;
    bool gapStable = false, simulation = false;
    const bool active = m_nc.GetG213ManualScope(session, lockedAxis, gapStable, simulation);
    if (!active && m_g213ManualSession == 0U && !m_g213ManualReleaseRequired) return false;

    const auto count = static_cast<std::int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT));
    const auto delta = ManualMpgDelta(count, m_lastMPGCount);
    m_lastMPGCount = count;
    bool neutral = delta == 0;
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        m_prevJogPositive[i] = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE, i));
        m_prevJogNegative[i] = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE, i));
        neutral = neutral && !m_prevJogPositive[i] && !m_prevJogNegative[i];
        m_jogPositive[i] = m_jogNegative[i] = false;
    }
    m_manualMoveMode = ManualMoveMode::NONE;
    if (!active)
    {
        // Consume held inputs through handoff. A fresh press is required to
        // start ordinary manual motion after a G213 stop or fault.
        m_g213ManualSession = 0U;
        m_g213ManualInputMode = ManualMoveMode::NONE;
        m_g213MpgAxis = -1;
        m_g213MpgMultiplier = 0U;
        m_g213ManualReleaseRequired = safetyBlocked || !neutral;
        return true;
    }

    const bool jog = m_plc.Get_C(NCPLC::C::JOG_MODE);
    const bool fineJog = m_plc.Get_C(NCPLC::C::FINE_JOG_MODE);
    const bool inch = m_plc.Get_C(NCPLC::C::INCH_JOG_MODE);
    const bool mpg = m_plc.Get_C(NCPLC::C::MPG_MODE);
    const bool modeValid = !inch && (static_cast<unsigned>(jog) + fineJog + mpg) <= 1U;
    const auto mode = !modeValid ? ManualMoveMode::NONE : jog ? ManualMoveMode::CONTINUOUS_JOG :
        fineJog ? ManualMoveMode::FINE_JOG : mpg ? ManualMoveMode::MPG : ManualMoveMode::NONE;

    if (m_manualMotionLease.IsValid() && !m_motion.IsMotionOwnerLeaseCurrent(m_manualMotionLease))
        m_manualMotionLease = MotionOwnerLease{};
    if (!m_manualMotionLease.IsValid())
        for (auto& moving : m_jogActive) moving = false;

    const bool controlAllowed = !safetyBlocked && m_servoReady &&
        m_nc.GetMode() == NCOperationMode::MDI && m_nc.GetState() == NCState::RUN &&
        !m_nc.Homing.IsActive() && !AlarmManager::GetInstance().HasAlarm() &&
        !m_manualMotionLease.IsValid() && !m_nc.GetCoordSys().IsManualFrameEnabled() &&
        !m_plc.Get_C(NCPLC::C::CONTROLLED_STOP) && !m_plc.Get_C(NCPLC::C::RESET) &&
        (simulation || m_collisionValid) && !m_collisionShortActive && lockedAxis < 3U;
    bool selectionChanged = session != m_g213ManualSession || mode != m_g213ManualInputMode;
    m_g213ManualSession = session;
    m_g213ManualInputMode = mode;

    int mpgAxis = -1;
    unsigned multiplier = 0U, axisSelections = 0U, multiplierSelections = 0U;
    if (mode == ManualMoveMode::MPG)
    {
        for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
            if (m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::MPG_AXIS_SELECT_BASE, i)))
            {
                mpgAxis = i;
                ++axisSelections;
            }
        constexpr int points[] = {NCPLC::C::MPG_MULTIPLIER_X1, NCPLC::C::MPG_MULTIPLIER_X10,
            NCPLC::C::MPG_MULTIPLIER_X100, NCPLC::C::MPG_MULTIPLIER_X1000};
        constexpr unsigned scales[] = {1U, 10U, 100U, 1000U};
        for (unsigned i = 0U; i < 4U; ++i)
            if (m_plc.Get_C(points[i]))
            {
                multiplier = scales[i];
                ++multiplierSelections;
            }
        if (axisSelections != 1U || multiplierSelections != 1U)
        {
            mpgAxis = -1;
            multiplier = 0U;
        }
        selectionChanged = selectionChanged || mpgAxis != m_g213MpgAxis || multiplier != m_g213MpgMultiplier;
    }
    m_g213MpgAxis = mpgAxis;
    m_g213MpgMultiplier = multiplier;

    const bool mayRearm = controlAllowed && modeValid && gapStable;
    if (!mayRearm || selectionChanged) m_g213ManualReleaseRequired = true;
    if (mayRearm && neutral) m_g213ManualReleaseRequired = false;
    bool manualValid = mayRearm && !selectionChanged && !m_g213ManualReleaseRequired;
    G80::Point6 jogVelocity{}, mpgStep{};
    const auto driveReady = [&](unsigned i, bool positive) noexcept {
        const auto& axis = m_motion.GetAxisContext(static_cast<int>(i));
        return axis.isExist && axis.axisType == AxisType::LINEAR && axis.isServoOn &&
            !axis.isFault && !axis.isLagAlarm && axis.state == MotionState::MotionState_INTERPOLATING &&
            !axis.hardLimitPositive && !axis.hardLimitNegative &&
            !(positive ? axis.positiveTravelBlocked : axis.negativeTravelBlocked) &&
            m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(axis) == 0U;
    };
    if (manualValid && mode == ManualMoveMode::MPG)
    {
        manualValid = mpgAxis >= 0 && mpgAxis < 3 && static_cast<unsigned>(mpgAxis) != lockedAxis;
        if (manualValid && delta != 0)
        {
            const auto& axis = m_motion.GetAxisContext(mpgAxis);
            const double step = static_cast<double>(delta) * axis.MPG_BASE_DISTANCE * multiplier;
            manualValid = driveReady(mpgAxis, delta > 0) && std::isfinite(step) && axis.MPG_BASE_DISTANCE > 0.0 &&
                std::isfinite(axis.MPG_MAX_PPS) && axis.MPG_MAX_PPS > 0.0;
            if (manualValid) mpgStep[mpgAxis] = step;
        }
    }
    else if (manualValid && (mode == ManualMoveMode::CONTINUOUS_JOG || mode == ManualMoveMode::FINE_JOG))
    {
        const double speedPercent = m_plc.GetMemory("R", NCPLC::R::JOG_SPEED_PERCENT);
        const double percent = std::isfinite(speedPercent) ?
            (std::min)(100.0, (std::max)(0.0, std::trunc(speedPercent))) : 0.0;
        const bool f1 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0001);
        const bool f10 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0010);
        const bool f100 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0100);
        const bool f1000 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_1000);
        manualValid = jog || (static_cast<unsigned>(f1) + f10 + f100 + f1000) == 1U;
        for (unsigned i = 0U; manualValid && i < 3U; ++i)
        {
            const bool positive = m_prevJogPositive[i], negative = m_prevJogNegative[i];
            if (i == lockedAxis || (!positive && !negative)) continue;
            const auto& axis = m_motion.GetAxisContext(static_cast<int>(i));
            manualValid = positive != negative && driveReady(i, positive) &&
                std::isfinite(axis.resolution_PPR) && axis.resolution_PPR > 0.0 &&
                std::isfinite(axis.finalLead) && axis.finalLead > 0.0 &&
                std::isfinite(axis.maxVel_PPS) && axis.maxVel_PPS > 0.0;
            if (!manualValid) break;
            const double requestedPPS = jog ? axis.JOG_MAX_PPS * (percent / 100.0) :
                f1 ? axis.FINE_JOG_0001_PPS : f10 ? axis.FINE_JOG_0010_PPS :
                f100 ? axis.FINE_JOG_0100_PPS : axis.FINE_JOG_1000_PPS;
            if (!std::isfinite(requestedPPS) || requestedPPS <= 0.0) continue;
            const double velocity = (std::min)(requestedPPS, axis.maxVel_PPS) / (axis.resolution_PPR / axis.finalLead);
            if (std::isfinite(velocity)) jogVelocity[i] = positive ? velocity : -velocity;
        }
    }
    else manualValid = false;
    if (!manualValid)
    {
        // Terminate a pending RT handwheel target on invalid or changed
        // selections. Return to neutral before accepting new input.
        jogVelocity = {};
        mpgStep = {};
        if (!neutral) m_g213ManualReleaseRequired = true;
    }
    (void)m_nc.SubmitG213ManualIntent(session, jogVelocity, mpgStep, manualValid,
        neutral && controlAllowed && modeValid);
    return true;
}

bool NCPLCManager::HmiHandJogAxisAllowed(int index, int direction, bool starting) noexcept
{
    if (index < 0 || index >= NCPLC::AXIS_COUNT || (direction != -1 && direction != 1))
        return false;
    const auto& axis = m_motion.GetAxisContext(index);
    if (!axis.isExist || !axis.isServoOn || axis.isFault || axis.isLagAlarm ||
        (axis.state != MotionState::MotionState_IDLE &&
         (starting || axis.state != MotionState::MotionState_VELOCITY)) ||
        m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(axis) != 0U)
        return false;
    if (axis.hardLimitPositive && axis.hardLimitNegative) return false;
    return !(direction > 0 ? axis.positiveTravelBlocked : axis.negativeTravelBlocked) &&
        std::isfinite(axis.JOG_acc_time) && axis.JOG_acc_time > 0.0 &&
        std::isfinite(axis.JOG_dec_time) && axis.JOG_dec_time > 0.0;
}

void NCPLCManager::ServiceHmiHandJogStop() noexcept
{
    if (!m_hmiHandJog.IsStopping()) return;
    // Discard physical handwheel counts collected during virtual deceleration.
    m_lastMPGCount = static_cast<std::int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT));
    const int index = m_hmiHandJog.Axis();
    const auto state = m_motion.GetAxisContext(index).state;
    if (!m_motion.IsMotionOwnerLeaseCurrent(m_hmiHandJogOwner))
    {
        // A reset/alarm or a different native owner has taken authority.
        // The virtual input is neutral. Do not send STOP under the new owner.
        if (state != MotionState::MotionState_IDLE && state != MotionState::MotionState_ERROR &&
            state != MotionState::MotionState_ESTOP)
            return;
    }
    else
    {
        if (m_hmiHandJogStopSequence != MOTION_AXIS_COMMAND_SEQUENCE_INVALID)
        {
            MotionAxisCommandResult result{};
            if (!m_motion.TryGetAxisCommandResult(m_hmiHandJogStopSequence, result))
            {
                // A lost result (for example a full result mailbox) cannot
                // unfreeze the source. Retry the owned stop after the command
                // queue drains and the prior receipt has had time to arrive.
                if (++m_hmiHandJogStopScans < 8U || m_motion.GetAxisCommandMailboxDepth() != 0U)
                    return;
                m_hmiHandJogStopSequence = MOTION_AXIS_COMMAND_SEQUENCE_INVALID;
            }
            else if (result.resultType != MotionAxisCommandResultType::APPLIED ||
                     result.owner != m_hmiHandJogOwner.owner ||
                     result.ownerGeneration != m_hmiHandJogOwner.generation)
            {
                m_hmiHandJogStopSequence = MOTION_AXIS_COMMAND_SEQUENCE_INVALID;
            }
            else if (state != MotionState::MotionState_IDLE)
            {
                return;
            }
            else if (!m_motion.ReleaseMotionOwner(m_hmiHandJogOwner))
            {
                return;
            }
        }

        if (m_hmiHandJogStopSequence == MOTION_AXIS_COMMAND_SEQUENCE_INVALID)
        {
            const double deceleration = m_hmiHandJogDeceleration;
            if (m_motion.SubmitAxisStopMove(index, deceleration, MotionCommandSource::JOG,
                m_hmiHandJogOwner, &m_hmiHandJogStopSequence))
                m_hmiHandJogStopScans = 0U;
            return;
        }
    }

    m_hmiHandJog.CompleteStop();
    if (m_manualMotionLease.Matches(m_hmiHandJogOwner)) m_manualMotionLease = MotionOwnerLease{};
    m_hmiHandJogOwner = MotionOwnerLease{};
    m_hmiHandJogStopSequence = MOTION_AXIS_COMMAND_SEQUENCE_INVALID;
}

void NCPLCManager::ProcessHmiHandJog(bool safetyBlocked) noexcept
{
    using namespace HmiHandJog;
    const bool priorityBlocked = TakePriorityBlock();
    auto* page = Get();
    if (!page)
    {
        m_hmiHandJog.Revoke();
        ServiceHmiHandJogStop();
        return;
    }

    static std::uint64_t frequency = 0U;
    if (!frequency)
    {
        LARGE_INTEGER hz{};
        if (RtQueryPerformanceFrequency(&hz) && hz.QuadPart > 0 &&
            static_cast<std::uint64_t>(hz.QuadPart) <= (std::numeric_limits<std::uint64_t>::max)() / 1000U)
            frequency = static_cast<std::uint64_t>(hz.QuadPart);
    }
    LARGE_INTEGER counter{};
    std::uint64_t now = 0U;
    if (frequency && RtQueryPerformanceCounter(&counter) && counter.QuadPart > 0)
    {
        const auto ticks = static_cast<std::uint64_t>(counter.QuadPart);
        if (ticks <= (std::numeric_limits<std::uint64_t>::max)() / 1000U)
            now = ticks * 1000U / frequency;
    }
    if (now < m_hmiHandJogLastClockMs) now = 0U;
    if (now) m_hmiHandJogLastClockMs = now;

    const auto mode = m_nc.GetMode();
    const auto state = m_nc.GetState();
    const auto epoch = m_motion.GetCurrentExecutionEpoch();
    const bool jog = m_plc.Get_C(NCPLC::C::JOG_MODE);
    const bool fine = m_plc.Get_C(NCPLC::C::FINE_JOG_MODE);
    const double speed = m_plc.GetMemory("R", NCPLC::R::JOG_SPEED_PERCENT);
    constexpr int fineSpeed[] = { NCPLC::C::FINE_JOG_SPEED_0001, NCPLC::C::FINE_JOG_SPEED_0010,
        NCPLC::C::FINE_JOG_SPEED_0100, NCPLC::C::FINE_JOG_SPEED_1000 };
    unsigned fineMask = 0U;
    for (unsigned n = 0U; n < 4U; ++n)
        if (m_plc.Get_C(fineSpeed[n])) fineMask |= 1U << n;
    const int speedSetting = jog && std::isfinite(speed) && speed >= 1.0 && speed <= 100.0
        ? static_cast<int>(speed) : fine && fineMask && !(fineMask & (fineMask - 1U)) ? 100 + static_cast<int>(fineMask) : 0;

    bool ready = now && !priorityBlocked && !safetyBlocked && !m_nc.Close_System_Com_flag &&
        (mode == NCOperationMode::MANUAL || mode == NCOperationMode::MDI) &&
        (state == NCState::IDLE || state == NCState::READY) &&
        epoch != MOTION_EXECUTION_EPOCH_INVALID && m_servoReady && !m_nc.Homing.IsActive() &&
        !AlarmManager::GetInstance().HasAlarm() && !m_motion.HasPendingSafetyOrRecoveryRequests() &&
        m_collisionValid && !m_collisionShortActive && !m_edmProtectionBypass &&
        !m_manualShortGateActive && !m_motion.HmiManualShortReleaseActive() &&
        !m_nc.GetCoordSys().IsManualFrameEnabled() && jog != fine && speedSetting &&
        !m_plc.Get_C(NCPLC::C::INCH_JOG_MODE) && !m_plc.Get_C(NCPLC::C::MPG_MODE) &&
        !m_plc.Get_C(NCPLC::C::CONTROLLED_STOP) && !m_plc.Get_C(NCPLC::C::EMERGENCY_STOP) &&
        !m_plc.Get_C(NCPLC::C::RESET) && !m_plc.Get_C(NCPLC::C::CYCLE_START) &&
        !m_plc.Get_C(NCPLC::C::HOME_ALL);
    bool axesIdle = true;
    bool hasEligibleAxis = false;
    for (int i = 0; ready && i < NCPLC::AXIS_COUNT; ++i)
    {
        if (m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE, i)) ||
            m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE, i)) ||
            m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::HOME_REQUEST_BASE, i)))
        {
            ready = false;
            break;
        }
        const auto& axis = m_motion.GetAxisContext(i);
        if (!axis.isExist) continue;
        axesIdle = axesIdle && !m_jogActive[i] && !m_prevJogPositive[i] && !m_prevJogNegative[i] &&
            axis.state == MotionState::MotionState_IDLE;
        hasEligibleAxis = hasEligibleAxis ||
            HmiHandJogAxisAllowed(i, -1, true) || HmiHandJogAxisAllowed(i, 1, true);
        if (!axis.isServoOn || axis.isFault || axis.isLagAlarm) ready = false;
    }

    const bool stillInScope = ready && page->boot == m_hmiHandJogBoot && epoch == m_hmiHandJogEpoch &&
        static_cast<int>(mode) == m_hmiHandJogNcMode && speedSetting == m_hmiHandJogSpeedSetting &&
        jog == m_hmiHandJogContinuous && m_motion.IsMotionOwnerLeaseCurrent(m_hmiHandJogOwner) &&
        HmiHandJogAxisAllowed(m_hmiHandJog.Axis(), m_hmiHandJog.Direction(), false);
    m_hmiHandJog.Tick(now, stillInScope);
    ServiceHmiHandJogStop();

    const auto owner = m_motion.GetMotionOwnerLease();
    const bool canBegin = ready && axesIdle && hasEligibleAxis && !m_hmiHandJog.IsActive() &&
        !m_hmiHandJog.IsStopping() && m_motion.GetAxisCommandMailboxDepth() == 0U &&
        (owner.owner == MotionOwner::NONE || owner.owner == MotionOwner::IDLE_HOLD ||
         (owner.owner == MotionOwner::JOG && owner.Matches(m_manualMotionLease)));

    auto* const commandState = reinterpret_cast<volatile LONG*>(&page->commandState);
    const bool pending = InterlockedCompareExchange(commandState, 0, 0) == static_cast<LONG>(Ready);
    Request request{};
    auto result = Result::Rejected;
    if (pending)
    {
        // A single client publishes state last. A native receipt and clearing
        // the mailbox never attest that a drive is moving or stationary.
        request = page->command;
        const Kind kind = page->commandKind;
        if (m_hmiHandJog.Fresh(now, page->boot, request))
        {
            if (kind == Kind::Begin && canBegin && m_hmiHandJog.CanStart(request) &&
                HmiHandJogAxisAllowed(request.axis, request.direction, true) &&
                m_motion.TryAcquireMotionOwner(MotionOwner::JOG, m_hmiHandJogOwner))
            {
                m_manualMotionLease = m_hmiHandJogOwner;
                m_hmiHandJogBoot = request.boot;
                m_hmiHandJogEpoch = epoch;
                m_hmiHandJogNcMode = static_cast<int>(mode);
                m_hmiHandJogSpeedSetting = speedSetting;
                m_hmiHandJogContinuous = jog;
                m_hmiHandJogDeceleration = m_motion.GetAxisContext(request.axis).JOG_dec_time;
                m_hmiHandJog.Start(request);
                result = Result::Accepted;
            }
            else if (kind == Kind::Renew && stillInScope && m_hmiHandJog.Renew(request))
                result = Result::Accepted;
            else if (kind == Kind::Stop && m_hmiHandJog.Stop(request))
            {
                ServiceHmiHandJogStop();
                result = Result::Accepted;
            }
        }

    }

    const auto capability = m_hmiHandJog.IsActive() ? Active : m_hmiHandJog.IsStopping() ? Stopping
        : canBegin ? CanBegin : 0U;
    InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->capabilities), static_cast<LONG>(capability));
    InterlockedExchange64(reinterpret_cast<volatile LONG64*>(&page->clockMs), static_cast<LONG64>(now));
    if (now && page->boot)
        InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->magic), static_cast<LONG>(Magic));
    if (pending)
    {
        InterlockedExchange64(reinterpret_cast<volatile LONG64*>(&page->acknowledgementToken),
            static_cast<LONG64>(request.token));
        InterlockedExchange(reinterpret_cast<volatile LONG*>(&page->disposition), static_cast<LONG>(result));
        InterlockedExchange64(reinterpret_cast<volatile LONG64*>(&page->acknowledgementSequence),
            static_cast<LONG64>(request.sequence));
        InterlockedExchange(commandState, 0);
    }
}

void NCPLCManager::ProcessManualInputs()
{
    if (ProcessG213ManualInputs(false))
    {
        m_hmiHandJog.Revoke();
        ServiceHmiHandJogStop();
        return;
    }
    if (m_hmiHandJog.IsStopping()) return;
    const bool virtualDirection = m_hmiHandJog.IsActive();

    // =========================================================
    // Manual Move Mode (四種模式必須 One-Hot)
    // C19=Normal Continuous JOG, C23=Fine Continuous JOG, C24=INCH JOG, C21=MPG
    // =========================================================
    const bool continuousJogMode = m_plc.Get_C(NCPLC::C::JOG_MODE);
    const bool fineJogMode = m_plc.Get_C(NCPLC::C::FINE_JOG_MODE);
    const bool inchJogMode = m_plc.Get_C(NCPLC::C::INCH_JOG_MODE);
    const bool mpgMode = m_plc.Get_C(NCPLC::C::MPG_MODE);
    const int activeModeCount = (continuousJogMode ? 1 : 0) + (fineJogMode ? 1 : 0) + (inchJogMode ? 1 : 0) + (mpgMode ? 1 : 0);

    if (activeModeCount == 1)
    {
        if (continuousJogMode)      m_manualMoveMode = ManualMoveMode::CONTINUOUS_JOG;
        else if (fineJogMode)       m_manualMoveMode = ManualMoveMode::FINE_JOG;
        else if (inchJogMode)       m_manualMoveMode = ManualMoveMode::INCH_JOG;
        else                        m_manualMoveMode = ManualMoveMode::MPG;
    }
    else
    {
        m_manualMoveMode = ManualMoveMode::NONE;
    }

    // =========================================================
    // Manual Permission Gate
    // 只允許 NC Mode: MANUAL/MDI, NC State: IDLE/READY, C11 Servo Ready, No Alarm
    // =========================================================
    const NCOperationMode ncMode = m_nc.GetMode();
    const NCState ncState = m_nc.GetState();
    const bool operationModeAllowed = ncMode == NCOperationMode::MANUAL || ncMode == NCOperationMode::MDI;
    const bool ncStateAllowed = ncState == NCState::IDLE || ncState == NCState::READY;
    const bool alarmActive = AlarmManager::GetInstance().HasAlarm();

    if (!operationModeAllowed || !ncStateAllowed || !m_servoReady || alarmActive || m_nc.Homing.IsActive())
    {
        m_manualMoveMode = ManualMoveMode::NONE;
    }



    if (virtualDirection && m_manualMoveMode != (m_hmiHandJogContinuous
        ? ManualMoveMode::CONTINUOUS_JOG : ManualMoveMode::FINE_JOG))
    {
        m_hmiHandJog.Revoke();
        ServiceHmiHandJogStop();
        return;
    }

    if (m_manualMotionLease.IsValid() &&
        !m_motion.IsMotionOwnerLeaseCurrent(m_manualMotionLease))
    {
        m_manualMotionLease = MotionOwnerLease{};
    }
    if(ApplyManualCollisionGateSameThread(mpgMode))return;

    MotionOwner requestedManualOwner = MotionOwner::NONE;
    if (m_manualMoveMode == ManualMoveMode::MPG)
    {
        requestedManualOwner = MotionOwner::MPG;
    }
    else if (m_manualMoveMode != ManualMoveMode::NONE)
    {
        requestedManualOwner = MotionOwner::JOG;
    }


    // JOG <-> MPG is a real ownership transfer. Stop the old mode first;
    // release occurs only after every owned axis reaches IDLE.
    if (m_manualMotionLease.IsValid() &&
        m_manualMotionLease.owner != requestedManualOwner)
    {
        m_manualMoveMode = ManualMoveMode::NONE;
    }
    else if (requestedManualOwner != MotionOwner::NONE &&
        !m_manualMotionLease.IsValid())
    {
        if (!m_motion.TryAcquireMotionOwner(
            requestedManualOwner, m_manualMotionLease))
        {
            m_manualMoveMode = ManualMoveMode::NONE;
        }
    }

    int jogSpeedPercent = static_cast<int>(m_plc.GetMemory("R", NCPLC::R::JOG_SPEED_PERCENT)); // R200 Continuous JOG Speed % (0 ~ 100)
    if (jogSpeedPercent < 0) jogSpeedPercent = 0;
    if (jogSpeedPercent > 100) jogSpeedPercent = 100;
    m_jogSpeedPercent = static_cast<double>(jogSpeedPercent);

    // Fine JOG Speed Select (必須 One-Hot)
    const bool fineJog0001 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0001);
    const bool fineJog0010 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0010);
    const bool fineJog0100 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_0100);
    const bool fineJog1000 = m_plc.Get_C(NCPLC::C::FINE_JOG_SPEED_1000);
    const int fineJogSpeedSelectCount = (fineJog0001 ? 1 : 0) + (fineJog0010 ? 1 : 0) + (fineJog0100 ? 1 : 0) + (fineJog1000 ? 1 : 0);
    if (virtualDirection)
    {
        const int observedSetting = m_hmiHandJogContinuous ? jogSpeedPercent
            : 100 + (fineJog0001 ? 1 : 0) + (fineJog0010 ? 2 : 0) +
              (fineJog0100 ? 4 : 0) + (fineJog1000 ? 8 : 0);
        if (observedSetting != m_hmiHandJogSpeedSetting)
        {
            m_hmiHandJog.Revoke();
            ServiceHmiHandJogStop();
            return;
        }
    }


    int inchLevel = static_cast<int>(m_plc.GetMemory("R", NCPLC::R::INCH_DISTANCE_LEVEL)); // R201 INCH Distance Level (0~3)
    if (inchLevel < 0) inchLevel = 0;
    if (inchLevel > 3) inchLevel = 3;
    m_inchDistanceLevel = inchLevel; // R201 只負責選擇 INCH Distance Level。真正距離由每一軸 AxisContext 的 INCH 參數決定。

    // =========================================================
    // Manual Frame - Continuous / Fine JOG
    // CoordinateManager owns: Enabled, Yaw, Pitch, Roll
    // NCPLCManager only creates a Manual XYZ vector and asks CoordinateManager to transform it into Machine XYZ.
    // IMPORTANT: Vector rotation is done in physical units, NOT directly in Pulse space.
    // =========================================================
    const bool manualFrameVelocityMode = m_nc.GetCoordSys().IsManualFrameEnabled() && (m_manualMoveMode == ManualMoveMode::CONTINUOUS_JOG || m_manualMoveMode == ManualMoveMode::FINE_JOG);
    bool manualFrameXYZHasCommand = false;
    bool manualFrameXYZValid = true;
    bool manualFrameXYZGroupStop = false;
    double manualFrameTargetVelocityPPS[3] = { 0.0, 0.0, 0.0 };

    auto GetFineJogPPS = [&](const AxisContext& axis) -> double // Fine JOG PPS Helper
    {
        if (fineJogSpeedSelectCount != 1) return 0.0;
        if (fineJog0001) return axis.FINE_JOG_0001_PPS;
        if (fineJog0010) return axis.FINE_JOG_0010_PPS;
        if (fineJog0100) return axis.FINE_JOG_0100_PPS;
        if (fineJog1000) return axis.FINE_JOG_1000_PPS;
        return 0.0;
    };

    if (manualFrameVelocityMode)
    {
        double manualVector[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // 1. Build Manual XYZ Direction Vector (C120/C130)
        bool logicalAxisActive[3] = { false, false, false };
        bool directionConflict = false;

        for (int logicalAxis = 0; logicalAxis < 3; ++logicalAxis)
        {
            const bool positive = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE, logicalAxis));
            const bool negative = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE, logicalAxis));

            if (positive && negative) // + / - 同時 ON
            {
                directionConflict = true;
                continue;
            }

            if (positive)
            {
                manualVector[logicalAxis] = 1.0;
                logicalAxisActive[logicalAxis] = true;
            }
            else if (negative)
            {
                manualVector[logicalAxis] = -1.0;
                logicalAxisActive[logicalAxis] = true;
            }
        }

        if (directionConflict)
        {
            manualFrameXYZValid = false;
        }

        const double manualMagnitude = std::sqrt(manualVector[0] * manualVector[0] + manualVector[1] * manualVector[1] + manualVector[2] * manualVector[2]); // 2. Normalize Manual XYZ Vector
        constexpr double VECTOR_EPSILON = 1.0e-12;

        if (manualMagnitude > VECTOR_EPSILON)
        {
            manualFrameXYZHasCommand = true;
            manualVector[0] /= manualMagnitude;
            manualVector[1] /= manualMagnitude;
            manualVector[2] /= manualMagnitude;

            double machineVector[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // 3. Manual Frame -> Machine Frame
            m_nc.GetCoordSys().TransformManualVector(manualVector, machineVector);

            for (int machineAxis = 0; machineAxis < 3; ++machineAxis) // 消除 sin/cos 造成的極小浮點殘值。
            {
                if (std::abs(machineVector[machineAxis]) < VECTOR_EPSILON)
                {
                    machineVector[machineAxis] = 0.0;
                }
            }

            double baseSpeedUnitPerSec = 0.0; // 4. Determine Manual Base Speed (Pulse/sec -> Unit/sec)
            bool baseSpeedInitialized = false;

            for (int logicalAxis = 0; logicalAxis < 3; ++logicalAxis)
            {
                if (!logicalAxisActive[logicalAxis]) continue;

                AxisContext& logicalContext = m_motion.GetAxisContext(logicalAxis);
                if (!logicalContext.isExist || logicalContext.resolution_PPR <= 0.0 || logicalContext.finalLead <= 0.0)
                {
                    manualFrameXYZValid = false;
                    break;
                }

                const double pulsePerUnit = logicalContext.resolution_PPR / logicalContext.finalLead;
                double logicalPPS = 0.0;

                if (m_manualMoveMode == ManualMoveMode::CONTINUOUS_JOG)
                {
                    logicalPPS = logicalContext.JOG_MAX_PPS * (m_jogSpeedPercent / 100.0);
                }
                else
                {
                    logicalPPS = GetFineJogPPS(logicalContext);
                }

                if (logicalPPS <= 0.0)
                {
                    manualFrameXYZValid = false;
                    break;
                }

                if (logicalContext.maxVel_PPS > 0.0 && logicalPPS > logicalContext.maxVel_PPS)
                {
                    logicalPPS = logicalContext.maxVel_PPS;
                }

                const double logicalSpeedUnit = logicalPPS / pulsePerUnit;
                if (!baseSpeedInitialized || logicalSpeedUnit < baseSpeedUnitPerSec)
                {
                    baseSpeedUnitPerSec = logicalSpeedUnit;
                    baseSpeedInitialized = true;
                }
            }

            if (!baseSpeedInitialized || baseSpeedUnitPerSec <= 0.0)
            {
                manualFrameXYZValid = false;
            }

            // 5. Physical XYZ Validation + Speed Limit (旋轉後必須看真正 Machine Axis: Servo, Fault, +/-OT, JOG Speed, Max Vel)
            if (manualFrameXYZValid)
            {
                for (int machineAxis = 0; machineAxis < 3; ++machineAxis)
                {
                    const double component = machineVector[machineAxis];
                    if (std::abs(component) < VECTOR_EPSILON) continue;

                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    const bool axisFault = physicalAxis.isFault || physicalAxis.isLagAlarm || physicalAxis.state == MotionState::MotionState_ERROR || physicalAxis.state == MotionState::MotionState_ESTOP;

                    if (!physicalAxis.isExist || !physicalAxis.isServoOn || axisFault || physicalAxis.resolution_PPR <= 0.0 || physicalAxis.finalLead <= 0.0)
                    {
                        manualFrameXYZValid = false;
                        break;
                    }

                    // =====================================================
                    // Final Travel Direction Block
                    //
                    // Manual Frame 經過旋轉後，必須看真正的
                    // Physical Machine Axis Direction。
                    //
                    // positiveTravelBlocked / negativeTravelBlocked
                    // 已經整合 Physical Hard Limit + Software Limit。
                    // =====================================================

                    if (component > 0.0 &&
                        physicalAxis.positiveTravelBlocked)
                    {
                        manualFrameXYZValid = false;
                        break;
                    }

                    if (component < 0.0 &&
                        physicalAxis.negativeTravelBlocked)
                    {
                        manualFrameXYZValid = false;
                        break;
                    }

                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead; // Physical Axis Speed Capacity
                    double physicalLimitPPS = 0.0;

                    if (m_manualMoveMode == ManualMoveMode::CONTINUOUS_JOG)
                    {
                        physicalLimitPPS = physicalAxis.JOG_MAX_PPS * (m_jogSpeedPercent / 100.0);
                    }
                    else
                    {
                        physicalLimitPPS = GetFineJogPPS(physicalAxis);
                    }

                    if (physicalLimitPPS <= 0.0)
                    {
                        manualFrameXYZValid = false;
                        break;
                    }

                    if (physicalAxis.maxVel_PPS > 0.0 && physicalLimitPPS > physicalAxis.maxVel_PPS)
                    {
                        physicalLimitPPS = physicalAxis.maxVel_PPS;
                    }

                    const double physicalLimitUnit = physicalLimitPPS / pulsePerUnit;
                    const double allowedBaseSpeed = physicalLimitUnit / std::abs(component); // base <= AxisLimit / component

                    if (allowedBaseSpeed < baseSpeedUnitPerSec)
                    {
                        baseSpeedUnitPerSec = allowedBaseSpeed;
                    }
                }
            }

            // 6. Build Physical Axis Target PPS
            if (manualFrameXYZValid && baseSpeedUnitPerSec > 0.0)
            {
                for (int machineAxis = 0; machineAxis < 3; ++machineAxis)
                {
                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    if (physicalAxis.resolution_PPR <= 0.0 || physicalAxis.finalLead <= 0.0)
                    {
                        manualFrameXYZValid = false;
                        break;
                    }
                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead;
                    manualFrameTargetVelocityPPS[machineAxis] = baseSpeedUnitPerSec * machineVector[machineAxis] * pulsePerUnit;
                }
            }

            // 7. Coordinated Direction Change (任一 XYZ 需要反向，整組先停)
            if (manualFrameXYZValid)
            {
                for (int machineAxis = 0; machineAxis < 3; ++machineAxis)
                {
                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    const double targetVelocity = manualFrameTargetVelocityPPS[machineAxis];
                    const bool needsMotion = std::abs(targetVelocity) > 0.01;

                    if (needsMotion)
                    {
                        if (physicalAxis.state != MotionState::MotionState_IDLE && physicalAxis.state != MotionState::MotionState_VELOCITY) // Manual Frame 不能搶其他 Motion。
                        {
                            manualFrameXYZValid = false;
                            break;
                        }

                        if (physicalAxis.state == MotionState::MotionState_VELOCITY)
                        {
                            if (!m_jogActive[machineAxis]) // 只有我們持有的 Manual JOG 才允許更新 Velocity。
                            {
                                manualFrameXYZValid = false;
                                break;
                            }
                            const bool reversing = (physicalAxis.currentCmdVel > 0.0 && targetVelocity < 0.0) || (physicalAxis.currentCmdVel < 0.0 && targetVelocity > 0.0);
                            if (reversing)
                            {
                                manualFrameXYZGroupStop = true;
                            }
                        }
                    }
                    else
                    {
                        if (m_jogActive[machineAxis] && physicalAxis.state == MotionState::MotionState_VELOCITY) // 原本是旋轉向量的一部分，新向量現在變成 0，也先整組停再重建方向。
                        {
                            manualFrameXYZGroupStop = true;
                        }
                    }
                }
            }
        }
    }

    // =========================================================
    // MPG Input Decode
    // C210~217=Axis Select, C220~223=Multiplier, DR200=Accumulated Handwheel Count
    // =========================================================
    int mpgSelectedAxis = -1;
    int mpgAxisSelectCount = 0;

    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        const bool selected = m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::MPG_AXIS_SELECT_BASE, i));
        if (selected)
        {
            ++mpgAxisSelectCount;
            mpgSelectedAxis = i;
        }
    }

    const bool mpgX1 = m_plc.Get_C(NCPLC::C::MPG_MULTIPLIER_X1);
    const bool mpgX10 = m_plc.Get_C(NCPLC::C::MPG_MULTIPLIER_X10);
    const bool mpgX100 = m_plc.Get_C(NCPLC::C::MPG_MULTIPLIER_X100);
    const bool mpgX1000 = m_plc.Get_C(NCPLC::C::MPG_MULTIPLIER_X1000);
    const int mpgMultiplierSelectCount = (mpgX1 ? 1 : 0) + (mpgX10 ? 1 : 0) + (mpgX100 ? 1 : 0) + (mpgX1000 ? 1 : 0);

    double mpgMultiplier = 1.0;
    if (mpgX10) mpgMultiplier = 10.0;
    else if (mpgX100) mpgMultiplier = 100.0;
    else if (mpgX1000) mpgMultiplier = 1000.0;

    const int32_t currentMPGCount = static_cast<int32_t>(m_plc.GetMemory("DR", NCPLC::DR::MPG_ENCODER_COUNT));
    std::int32_t mpgDeltaCount = ManualMpgDelta(currentMPGCount, m_lastMPGCount);

    m_lastMPGCount = currentMPGCount; // Always consume the current counter value.

    const bool mpgCommandValid = m_manualMoveMode == ManualMoveMode::MPG && mpgAxisSelectCount == 1 && mpgMultiplierSelectCount == 1;
    if (!mpgCommandValid)
    {
        mpgDeltaCount = 0; // Invalid selection must not queue movement for later.
    }

    // =========================================================
    // Axis Manual Motion
    // =========================================================
    for (int i = 0; i < NCPLC::AXIS_COUNT; ++i)
    {
        AxisContext& axis = m_motion.GetAxisContext(i);

        const bool rawPositive = virtualDirection
            ? (m_hmiHandJog.Axis() == i && m_hmiHandJog.Direction() > 0)
            : m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_POSITIVE_BASE, i));
        const bool rawNegative = virtualDirection
            ? (m_hmiHandJog.Axis() == i && m_hmiHandJog.Direction() < 0)
            : m_plc.Get_C(NCPLC::C::AxisPoint(NCPLC::C::JOG_NEGATIVE_BASE, i)); // Raw Direction: - : C130 ~ C137

        const bool positiveRising = rawPositive && !m_prevJogPositive[i]; // Rising Edge (INCH 使用)
        const bool negativeRising = rawNegative && !m_prevJogNegative[i];

        m_prevJogPositive[i] = rawPositive; // Edge Memory (必須每 Scan 都更新)
        m_prevJogNegative[i] = rawNegative;

        m_jogPositive[i] = false; // Default Valid Direction
        m_jogNegative[i] = false;

        // Manual Motion Ownership Release (真正 IDLE 後才釋放 ownership)
        if (m_jogActive[i] && axis.state == MotionState::MotionState_IDLE)
        {
            m_jogActive[i] = false;
        }

        if (!axis.isExist) // Axis Existence
        {
            m_jogActive[i] = false;
            continue;
        }

        const bool axisFault = axis.isFault || axis.isLagAlarm || axis.state == MotionState::MotionState_ERROR || axis.state == MotionState::MotionState_ESTOP; // Axis Fault Gate
        if (axisFault)
        {
            m_jogActive[i] = false;
            continue;
        }

        if (!axis.isServoOn) // Servo On Gate
        {
            if (m_jogActive[i])
            {
                if (axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                else if (axis.state == MotionState::MotionState_MOVING) QueueManualStop(i, axis.INCH_dec_time);
                else if (axis.state == MotionState::MotionState_MPG) QueueManualStop(i, axis.JOG_dec_time);
            }
            continue;
        }

        // Mode Change Stop: Continuous JOG 還沒停完，卻切到其他 Manual Mode：先停止。
        const bool velocityJogModeActive = m_manualMoveMode == ManualMoveMode::CONTINUOUS_JOG || m_manualMoveMode == ManualMoveMode::FINE_JOG;
        if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY && !velocityJogModeActive)
        {
            QueueManualStop(i, axis.JOG_dec_time);
            continue;
        }

        // INCH 還在 P2P，卻切離 INCH Mode：做 Controlled Stop。
        if (m_jogActive[i] && axis.state == MotionState::MotionState_MOVING && m_manualMoveMode != ManualMoveMode::INCH_JOG)
        {
            QueueManualStop(i, axis.INCH_dec_time);
            continue;
        }

        // MPG Mode Change Stop
        if (m_jogActive[i] && axis.state == MotionState::MotionState_MPG && m_manualMoveMode != ManualMoveMode::MPG)
        {
            QueueManualStop(i, axis.JOG_dec_time);
            continue;
        }

        if (m_manualMoveMode == ManualMoveMode::NONE) // Manual Mode NONE
        {
            continue;
        }

        // =====================================================
        // MPG / Manual Pulse Generator
        // =====================================================
        if (m_manualMoveMode == ManualMoveMode::MPG)
        {
            // Manual Frame MPG 只處理 XYZ
            const bool manualFrameMPG = m_nc.GetCoordSys().IsManualFrameEnabled() && mpgCommandValid && mpgSelectedAxis >= 0 && mpgSelectedAxis < 3;
            if (manualFrameMPG)
            {
                if (i >= 3) // 其他實體軸如果之前還停留在 MPG，先 Controlled Stop。
                {
                    if (axis.state == MotionState::MotionState_MPG)
                    {
                        QueueManualStop(i, axis.JOG_dec_time);
                        m_jogActive[i] = true;
                    }
                    continue;
                }

                if (i != mpgSelectedAxis) continue; // 整組 XYZ 只執行一次。以目前 MPG Selected Logical Axis 當作 Group Executor。

                auto StopManualFrameMPGXYZ = [&]() // Helper: Stop all XYZ MPG axes
                {
                    for (int machineAxis = 0; machineAxis < 3; ++machineAxis)
                    {
                        AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                        if (physicalAxis.state == MotionState::MotionState_MPG)
                        {
                            QueueManualStop(machineAxis, physicalAxis.JOG_dec_time);
                            m_jogActive[machineAxis] = true;
                        }
                    }
                };

                if (mpgDeltaCount == 0) continue; // No New Count 不呼叫 MPGMove。已經是 MPG State 的軸會繼續追之前 finalTargetPos。

                AxisContext& logicalAxis = axis; // Logical Manual Axis Parameters
                if (logicalAxis.MPG_BASE_DISTANCE <= 0.0 || logicalAxis.MPG_MAX_PPS <= 0.0 || logicalAxis.resolution_PPR <= 0.0 || logicalAxis.finalLead <= 0.0)
                {
                    StopManualFrameMPGXYZ();
                    continue;
                }

                const double logicalPulsePerUnit = logicalAxis.resolution_PPR / logicalAxis.finalLead;
                double manualVector[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // Manual Unit Direction
                manualVector[mpgSelectedAxis] = 1.0;

                double machineDirection[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // Manual Frame -> Machine Frame
                m_nc.GetCoordSys().TransformManualVector(manualVector, machineDirection);

                constexpr double MPG_VECTOR_EPSILON = 1.0e-10;
                for (int machineAxis = 0; machineAxis < 3; ++machineAxis) // 清掉旋轉矩陣的微小浮點殘值
                {
                    if (std::abs(machineDirection[machineAxis]) < MPG_VECTOR_EPSILON)
                    {
                        machineDirection[machineAxis] = 0.0;
                    }
                }

                const double deltaDistance = static_cast<double>(mpgDeltaCount) * logicalAxis.MPG_BASE_DISTANCE * mpgMultiplier; // DR200 Count -> Logical Distance
                if (std::abs(deltaDistance) <= MPG_VECTOR_EPSILON) continue;

                double logicalMaxPPS = logicalAxis.MPG_MAX_PPS; // Logical MPG Max Path Speed
                if (logicalAxis.maxVel_PPS > 0.0 && logicalMaxPPS > logicalAxis.maxVel_PPS) logicalMaxPPS = logicalAxis.maxVel_PPS;
                double pathMaxUnitPerSec = logicalMaxPPS / logicalPulsePerUnit;

                if (pathMaxUnitPerSec <= 0.0)
                {
                    StopManualFrameMPGXYZ();
                    continue;
                }

                double groupAccTime = logicalAxis.JOG_acc_time; // Group Acc / Dec (所有 XYZ 使用同一組時間)
                double groupDecTime = logicalAxis.JOG_dec_time;
                if (groupAccTime < 0.001) groupAccTime = 0.2;
                if (groupDecTime < 0.001) groupDecTime = groupAccTime;
                bool groupValid = true;
                bool softwareTargetRejected = false;

                for (int machineAxis = 0; machineAxis < 3; ++machineAxis) // Validate Physical Machine XYZ (Limit 要依照旋轉後實際方向判斷)
                {
                    const double component = machineDirection[machineAxis];
                    if (std::abs(component) <= MPG_VECTOR_EPSILON) continue;

                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    const bool physicalFault = physicalAxis.isFault || physicalAxis.isLagAlarm || physicalAxis.state == MotionState::MotionState_ERROR || physicalAxis.state == MotionState::MotionState_ESTOP;

                    if (!physicalAxis.isExist || !physicalAxis.isServoOn || physicalFault || physicalAxis.resolution_PPR <= 0.0 || physicalAxis.finalLead <= 0.0 || physicalAxis.MPG_MAX_PPS <= 0.0)
                    {
                        groupValid = false;
                        break;
                    }

                    if (physicalAxis.state != MotionState::MotionState_IDLE && physicalAxis.state != MotionState::MotionState_MPG)
                    {
                        groupValid = false;
                        break;
                    }

                    const double physicalDeltaUnit = deltaDistance * component; // Rotated Physical Delta
                    if (physicalAxis.hardLimitPositive &&
                        physicalAxis.hardLimitNegative)
                    {
                        groupValid = false;
                        break;
                    }

                    if (physicalDeltaUnit > 0.0 &&
                        physicalAxis.positiveTravelBlocked)
                    {
                        groupValid = false;

                        if (!physicalAxis.hardLimitPositive)
                        {
                            softwareTargetRejected = true;
                        }

                        break;
                    }

                    if (physicalDeltaUnit < 0.0 &&
                        physicalAxis.negativeTravelBlocked)
                    {
                        groupValid = false;

                        if (!physicalAxis.hardLimitNegative)
                        {
                            softwareTargetRejected = true;
                        }

                        break;
                    }

                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead; // Physical Axis MPG Speed Capacity
                    const double deltaPulse = physicalDeltaUnit * pulsePerUnit;
                    const double baseTarget = (physicalAxis.state == MotionState::MotionState_MPG) ? physicalAxis.finalTargetPos : physicalAxis.currentCmdPos;
                    const double targetPosition = baseTarget + deltaPulse;
                    const double targetMCS = targetPosition / pulsePerUnit;

                    const bool targetWithinSoftwareLimit = m_nc.GetCoordSys().IsTargetWithinSoftwareTravelLimit(physicalAxis, targetMCS);
                    const bool travelConfigurationValid = m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(physicalAxis) == 0U;
                    const bool positiveSoftwareLimitActive = physicalAxis.travelLimit1PositiveActive || physicalAxis.travelLimit2PositiveActive || physicalAxis.travelLimit3PositiveActive;
                    const bool negativeSoftwareLimitActive = physicalAxis.travelLimit1NegativeActive || physicalAxis.travelLimit2NegativeActive || physicalAxis.travelLimit3NegativeActive;
                    const bool recoveringFromPositiveLimit = travelConfigurationValid && positiveSoftwareLimitActive && physicalDeltaUnit < 0.0;
                    const bool recoveringFromNegativeLimit = travelConfigurationValid && negativeSoftwareLimitActive && physicalDeltaUnit > 0.0;

                    if (!targetWithinSoftwareLimit && !recoveringFromPositiveLimit && !recoveringFromNegativeLimit)
                    {
                        groupValid = false;
                        softwareTargetRejected = true;
                        break;
                    }

                    double physicalMaxPPS = physicalAxis.MPG_MAX_PPS;
                    if (physicalAxis.maxVel_PPS > 0.0 && physicalMaxPPS > physicalAxis.maxVel_PPS) physicalMaxPPS = physicalAxis.maxVel_PPS;
                    const double physicalMaxUnitPerSec = physicalMaxPPS / pulsePerUnit;
                    const double allowedPathSpeed = physicalMaxUnitPerSec / std::abs(component);

                    if (allowedPathSpeed < pathMaxUnitPerSec)
                    {
                        pathMaxUnitPerSec = allowedPathSpeed;
                    }

                    double physicalAccTime = physicalAxis.JOG_acc_time; // Group Acc / Dec 取參與軸較慢的時間
                    double physicalDecTime = physicalAxis.JOG_dec_time;
                    if (physicalAccTime < 0.001) physicalAccTime = 0.2;
                    if (physicalDecTime < 0.001) physicalDecTime = physicalAccTime;
                    if (physicalAccTime > groupAccTime) groupAccTime = physicalAccTime;
                    if (physicalDecTime > groupDecTime) groupDecTime = physicalDecTime;
                }

                if (!groupValid || pathMaxUnitPerSec <= 0.0)
                {
                    if (!softwareTargetRejected) StopManualFrameMPGXYZ();
                    continue;
                }

                for (int machineAxis = 0; machineAxis < 3; ++machineAxis) // Execute Physical XYZ MPG
                {
                    const double component = machineDirection[machineAxis];
                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);

                    if (std::abs(component) <= MPG_VECTOR_EPSILON) // 此軸不參與目前旋轉方向
                    {
                        if (physicalAxis.state == MotionState::MotionState_MPG)
                        {
                            QueueManualStop(machineAxis, physicalAxis.JOG_dec_time);
                            m_jogActive[machineAxis] = true;
                        }
                        continue;
                    }

                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead;
                    const double physicalDeltaUnit = deltaDistance * component;
                    const double deltaPulse = physicalDeltaUnit * pulsePerUnit;
                    if (std::abs(deltaPulse) <= MPG_VECTOR_EPSILON) continue;

                    const double baseTarget = (physicalAxis.state == MotionState::MotionState_MPG) ? physicalAxis.finalTargetPos : physicalAxis.currentCmdPos; // Dynamic Target Accumulation
                    const double targetPosition = baseTarget + deltaPulse;

                    double physicalMPGMaxPPS = pathMaxUnitPerSec * std::abs(component) * pulsePerUnit; // Physical Axis Max PPS
                    if (physicalAxis.MPG_MAX_PPS > 0.0 && physicalMPGMaxPPS > physicalAxis.MPG_MAX_PPS) physicalMPGMaxPPS = physicalAxis.MPG_MAX_PPS;
                    if (physicalAxis.maxVel_PPS > 0.0 && physicalMPGMaxPPS > physicalAxis.maxVel_PPS) physicalMPGMaxPPS = physicalAxis.maxVel_PPS;
                    if (physicalMPGMaxPPS <= 0.0) continue;

                    QueueManualMPG(machineAxis, targetPosition, physicalMPGMaxPPS, groupAccTime, groupDecTime); // MPG Motion
                    if (physicalAxis.state == MotionState::MotionState_MPG) m_jogActive[machineAxis] = true;
                }
                continue;
            }

            // Original MPG: 以下情況全部走原本行為 (Manual Frame OFF 或 A/B/C/U/V)
            if (!mpgCommandValid || i != mpgSelectedAxis) // Invalid selector or this is not selected axis.
            {
                if (axis.state == MotionState::MotionState_MPG)
                {
                    QueueManualStop(i, axis.JOG_dec_time);
                    m_jogActive[i] = true;
                }
                continue;
            }

            if (axis.state != MotionState::MotionState_IDLE && axis.state != MotionState::MotionState_MPG) continue; // MPG cannot steal another Motion owner.
            if (mpgDeltaCount == 0) continue; // No new handwheel count

            const bool blockedPositive =
                mpgDeltaCount > 0 &&
                axis.positiveTravelBlocked;

            const bool blockedNegative =
                mpgDeltaCount < 0 &&
                axis.negativeTravelBlocked;

            if (axis.hardLimitPositive &&
                axis.hardLimitNegative)
            {
                if (axis.state == MotionState::MotionState_MPG)
                {
                    QueueManualStop(i, axis.JOG_dec_time);
                    m_jogActive[i] = true;
                }

                continue;
            }

            if (blockedPositive || blockedNegative)
            {
                const bool blockedByPhysicalLimit =
                    (blockedPositive && axis.hardLimitPositive) ||
                    (blockedNegative && axis.hardLimitNegative);

                if (blockedByPhysicalLimit &&
                    axis.state == MotionState::MotionState_MPG)
                {
                    QueueManualStop(i, axis.JOG_dec_time);
                    m_jogActive[i] = true;
                }

                continue;
            }

            if (axis.MPG_BASE_DISTANCE <= 0.0 || axis.MPG_MAX_PPS <= 0.0 || axis.resolution_PPR <= 0.0 || axis.finalLead <= 0.0) continue; // Axis Parameters

            const double pulsePerUnit = axis.resolution_PPR / axis.finalLead;
            const double deltaDistance = static_cast<double>(mpgDeltaCount) * axis.MPG_BASE_DISTANCE * mpgMultiplier;
            const double deltaPulse = deltaDistance * pulsePerUnit;
            if (deltaPulse == 0.0) continue;

            const double baseTarget = (axis.state == MotionState::MotionState_MPG) ? axis.finalTargetPos : axis.currentCmdPos; // Dynamic Absolute Target
            const double targetPosition = baseTarget + deltaPulse;
            const double targetMCS = targetPosition / pulsePerUnit;

            const bool targetWithinSoftwareLimit = m_nc.GetCoordSys().IsTargetWithinSoftwareTravelLimit(axis, targetMCS);
            const bool travelConfigurationValid = m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(axis) == 0U;
            const bool positiveSoftwareLimitActive = axis.travelLimit1PositiveActive || axis.travelLimit2PositiveActive || axis.travelLimit3PositiveActive;
            const bool negativeSoftwareLimitActive = axis.travelLimit1NegativeActive || axis.travelLimit2NegativeActive || axis.travelLimit3NegativeActive;
            const bool recoveringFromPositiveLimit = travelConfigurationValid && positiveSoftwareLimitActive && deltaDistance < 0.0;
            const bool recoveringFromNegativeLimit = travelConfigurationValid && negativeSoftwareLimitActive && deltaDistance > 0.0;

            if (!targetWithinSoftwareLimit && !recoveringFromPositiveLimit && !recoveringFromNegativeLimit)
            {
                continue;
            }

            QueueManualMPG(i, targetPosition, axis.MPG_MAX_PPS, axis.JOG_acc_time, axis.JOG_dec_time); // Original MPG MotionCore
            if (axis.state == MotionState::MotionState_MPG) m_jogActive[i] = true;

            continue;
        }

        // =====================================================
        // Manual Frame - Normal / Fine JOG XYZ
        // =====================================================
        if (manualFrameVelocityMode && i < 3)
        {
            if (!manualFrameXYZHasCommand || !manualFrameXYZValid || manualFrameXYZGroupStop) // No command / Invalid / Coordinated Stop
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            const double targetVelocity = manualFrameTargetVelocityPPS[i];
            if (std::abs(targetVelocity) <= 0.01) // This physical axis does not participate in the rotated vector.
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            if (axis.state == MotionState::MotionState_STOPPING) continue; // STOPPING must finish first.
            if (axis.state != MotionState::MotionState_IDLE && axis.state != MotionState::MotionState_VELOCITY) continue; // Do not steal P2P / Interpolation / MPG.

            QueueManualVelocity(i, targetVelocity, axis.JOG_acc_time); // Execute physical machine-axis velocity.
            m_jogActive[i] = true;
            continue;
        }

        // =====================================================
        // Direction Conflict: + / - 同時 ON 不允許移動。
        // =====================================================
        if (rawPositive && rawNegative)
        {
            if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
            continue;
        }

        // =====================================================
 // Physical Hard Limit
 //
 // +OT / -OT
 //
 // Physical Limit 永遠有效。
 // =====================================================

        // =====================================================
        // Final Travel Direction Block
        //
        // axis.positiveTravelBlocked / negativeTravelBlocked
        // 已經整合：
        //
        // 1. Physical +OT / -OT
        // 2. Software Travel Limit 1 / 2 / 3
        //
        // 這裡只需要套用 Operator Direction。
        // =====================================================

        const bool allowPositive =
            rawPositive &&
            !axis.positiveTravelBlocked;

        const bool allowNegative =
            rawNegative &&
            !axis.negativeTravelBlocked;


        // =====================================================
        // Physical +OT 與 -OT 同時 ON
        //
        // 這屬於異常 Hardware Input State。
        //
        // Software Limit 不使用這個判斷，
        // 因為 Software + / - Block 理論上可能因 Parameter
        // 設定問題而另外處理。
        // =====================================================

        if (axis.hardLimitPositive &&
            axis.hardLimitNegative)
        {
            if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY)
            {
                QueueManualStop(i, axis.JOG_dec_time);
            }

            continue;
        }

        m_jogPositive[i] = allowPositive;
        m_jogNegative[i] = allowNegative;

        // =====================================================
        // 1. CONTINUOUS JOG
        // =====================================================
        if (m_manualMoveMode == ManualMoveMode::CONTINUOUS_JOG)
        {
            if (!allowPositive && !allowNegative) // 沒有方向
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            if (axis.JOG_MAX_PPS <= 0.0) continue; // 基本 JOG 速度

            double jogVelocity = axis.JOG_MAX_PPS * (m_jogSpeedPercent / 100.0);
            if (axis.maxVel_PPS > 0.0 && jogVelocity > axis.maxVel_PPS) jogVelocity = axis.maxVel_PPS; // Clamp Axis Maximum

            if (jogVelocity <= 0.0) // R200 = 0
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            double targetVelocity = 0.0; // Direction
            if (allowPositive) targetVelocity = jogVelocity;
            else if (allowNegative) targetVelocity = -jogVelocity;

            if (axis.state == MotionState::MotionState_STOPPING) continue; // STOPPING 一定等真正停到 IDLE
            if (axis.state == MotionState::MotionState_MOVING || axis.state == MotionState::MotionState_INTERPOLATING) continue; // P2P / Interpolation 正在使用 Axis

            if (axis.state == MotionState::MotionState_VELOCITY) // Direction Reversal
            {
                const bool reversing = (axis.currentCmdVel > 0.0 && targetVelocity < 0.0) || (axis.currentCmdVel < 0.0 && targetVelocity > 0.0);
                if (reversing)
                {
                    QueueManualStop(i, axis.JOG_dec_time);
                    continue;
                }
            }

            QueueManualVelocity(i, targetVelocity, axis.JOG_acc_time); // Velocity Move
            m_jogActive[i] = true;
            continue;
        }

        // =====================================================
        // 2. FINE CONTINUOUS JOG
        // =====================================================
        if (m_manualMoveMode == ManualMoveMode::FINE_JOG)
        {
            if (!allowPositive && !allowNegative)
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            if (fineJogSpeedSelectCount != 1) // Fine Speed Selector 必須 One-Hot。
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            double fineJogVelocity = 0.0;
            if (fineJog0001) fineJogVelocity = axis.FINE_JOG_0001_PPS;
            else if (fineJog0010) fineJogVelocity = axis.FINE_JOG_0010_PPS;
            else if (fineJog0100) fineJogVelocity = axis.FINE_JOG_0100_PPS;
            else if (fineJog1000) fineJogVelocity = axis.FINE_JOG_1000_PPS;

            if (fineJogVelocity <= 0.0)
            {
                if (m_jogActive[i] && axis.state == MotionState::MotionState_VELOCITY) QueueManualStop(i, axis.JOG_dec_time);
                continue;
            }

            if (axis.maxVel_PPS > 0.0 && fineJogVelocity > axis.maxVel_PPS) fineJogVelocity = axis.maxVel_PPS;

            double targetVelocity = 0.0;
            if (allowPositive) targetVelocity = fineJogVelocity;
            else if (allowNegative) targetVelocity = -fineJogVelocity;

            if (axis.state == MotionState::MotionState_STOPPING) continue;
            if (axis.state == MotionState::MotionState_MOVING || axis.state == MotionState::MotionState_INTERPOLATING) continue;

            if (axis.state == MotionState::MotionState_VELOCITY) // 反向時先停到 IDLE，再反向。
            {
                const bool reversing = (axis.currentCmdVel > 0.0 && targetVelocity < 0.0) || (axis.currentCmdVel < 0.0 && targetVelocity > 0.0);
                if (reversing)
                {
                    QueueManualStop(i, axis.JOG_dec_time);
                    continue;
                }
            }

            QueueManualVelocity(i, targetVelocity, axis.JOG_acc_time); // Fine JOG 與 Normal JOG 共用加減速。C200~C203 切換時可直接更新 targetVelocity。
            m_jogActive[i] = true;
            continue;
        }

        // =====================================================
        // 3. INCH JOG
        // =====================================================
        if (m_manualMoveMode == ManualMoveMode::INCH_JOG)
        {
            // A. Manual Frame XYZ INCH
            if (m_nc.GetCoordSys().IsManualFrameEnabled() && i < 3)
            {
                if (axis.state != MotionState::MotionState_IDLE) continue; // 一次 INCH 必須從完全停止開始

                double inchDistance = 0.0; // Logical Axis INCH Distance
                switch (m_inchDistanceLevel)
                {
                case 0: inchDistance = axis.INCH_0001_DISTANCE; break;
                case 1: inchDistance = axis.INCH_0010_DISTANCE; break;
                case 2: inchDistance = axis.INCH_0100_DISTANCE; break;
                case 3: inchDistance = axis.INCH_1000_DISTANCE; break;
                default: inchDistance = axis.INCH_0001_DISTANCE; break;
                }
                if (inchDistance <= 0.0) continue;

                const bool inchPositive = positiveRising; // Rising Edge: INCH 一次按壓只動一次。
                const bool inchNegative = negativeRising;
                if (!inchPositive && !inchNegative) continue;
                if (inchPositive && inchNegative) continue;

                double manualVector[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // Manual Distance Vector (INCH 是距離，不做 Normalize)
                manualVector[i] = inchPositive ? inchDistance : -inchDistance;

                double machineVector[8] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // Manual Frame -> Machine Frame
                m_nc.GetCoordSys().TransformManualVector(manualVector, machineVector);

                constexpr double INCH_VECTOR_EPSILON = 1.0e-10;
                const double pathDistance = std::sqrt(machineVector[0] * machineVector[0] + machineVector[1] * machineVector[1] + machineVector[2] * machineVector[2]); // Rotated Path Length
                if (pathDistance <= INCH_VECTOR_EPSILON) continue;

                if (axis.resolution_PPR <= 0.0 || axis.finalLead <= 0.0 || axis.INCH_JOG_PPS <= 0.0) continue; // Logical Axis Speed
                const double logicalPulsePerUnit = axis.resolution_PPR / axis.finalLead;
                double pathSpeedUnitPerSec = axis.INCH_JOG_PPS / logicalPulsePerUnit;

                if (axis.maxVel_PPS > 0.0)
                {
                    const double logicalMaxUnitPerSec = axis.maxVel_PPS / logicalPulsePerUnit;
                    if (pathSpeedUnitPerSec > logicalMaxUnitPerSec) pathSpeedUnitPerSec = logicalMaxUnitPerSec;
                }
                if (pathSpeedUnitPerSec <= 0.0) continue;

                bool groupValid = true; // Validate Physical XYZ Group
                double groupAccTime = 0.001;
                double groupDecTime = 0.001;

                for (int machineAxis = 0; machineAxis < 3; ++machineAxis)
                {
                    const double deltaUnit = machineVector[machineAxis];
                    if (std::abs(deltaUnit) <= INCH_VECTOR_EPSILON) continue;

                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    const bool physicalAxisFault = physicalAxis.isFault || physicalAxis.isLagAlarm || physicalAxis.state == MotionState::MotionState_ERROR || physicalAxis.state == MotionState::MotionState_ESTOP;

                    if (!physicalAxis.isExist || !physicalAxis.isServoOn || physicalAxisFault || physicalAxis.state != MotionState::MotionState_IDLE) // Axis / Servo / Motion Ownership
                    {
                        groupValid = false;
                        break;
                    }
                    if (physicalAxis.resolution_PPR <= 0.0 || physicalAxis.finalLead <= 0.0 || physicalAxis.INCH_JOG_PPS <= 0.0)
                    {
                        groupValid = false;
                        break;
                    }

                    if (physicalAxis.hardLimitPositive &&
                        physicalAxis.hardLimitNegative)
                    {
                        groupValid = false;
                        break;
                    }

                    if (deltaUnit > 0.0 &&
                        physicalAxis.positiveTravelBlocked)
                    {
                        groupValid = false;
                        break;
                    }

                    if (deltaUnit < 0.0 &&
                        physicalAxis.negativeTravelBlocked)
                    {
                        groupValid = false;
                        break;
                    }

                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead; // Physical Axis Speed Capacity
                    const double deltaPulse = deltaUnit * pulsePerUnit;
                    const double targetPosition = physicalAxis.currentActPos + deltaPulse;
                    const double targetMCS = targetPosition / pulsePerUnit;

                    const bool targetWithinSoftwareLimit = m_nc.GetCoordSys().IsTargetWithinSoftwareTravelLimit(physicalAxis, targetMCS);
                    const bool travelConfigurationValid = m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(physicalAxis) == 0U;
                    const bool positiveSoftwareLimitActive = physicalAxis.travelLimit1PositiveActive || physicalAxis.travelLimit2PositiveActive || physicalAxis.travelLimit3PositiveActive;
                    const bool negativeSoftwareLimitActive = physicalAxis.travelLimit1NegativeActive || physicalAxis.travelLimit2NegativeActive || physicalAxis.travelLimit3NegativeActive;
                    const bool recoveringFromPositiveLimit = travelConfigurationValid && positiveSoftwareLimitActive && deltaUnit < 0.0;
                    const bool recoveringFromNegativeLimit = travelConfigurationValid && negativeSoftwareLimitActive && deltaUnit > 0.0;

                    if (!targetWithinSoftwareLimit && !recoveringFromPositiveLimit && !recoveringFromNegativeLimit)
                    {
                        groupValid = false;
                        break;
                    }

                    double physicalMaxPPS = physicalAxis.INCH_JOG_PPS;
                    if (physicalAxis.maxVel_PPS > 0.0 && physicalMaxPPS > physicalAxis.maxVel_PPS) physicalMaxPPS = physicalAxis.maxVel_PPS;

                    const double physicalMaxUnitPerSec = physicalMaxPPS / pulsePerUnit;
                    const double directionComponent = std::abs(deltaUnit) / pathDistance;

                    if (directionComponent > INCH_VECTOR_EPSILON)
                    {
                        const double allowedPathSpeed = physicalMaxUnitPerSec / directionComponent;
                        if (allowedPathSpeed < pathSpeedUnitPerSec) pathSpeedUnitPerSec = allowedPathSpeed;
                    }

                    double axisAccTime = physicalAxis.INCH_acc_time; // Group Acc / Dec (所有參與 XYZ 使用相同時間)
                    double axisDecTime = physicalAxis.INCH_dec_time;
                    if (axisAccTime < 0.001) axisAccTime = 0.2;
                    if (axisDecTime < 0.001) axisDecTime = axisAccTime;
                    if (axisAccTime > groupAccTime) groupAccTime = axisAccTime;
                    if (axisDecTime > groupDecTime) groupDecTime = axisDecTime;
                }

                if (!groupValid || pathSpeedUnitPerSec <= 0.0) continue;

                for (int machineAxis = 0; machineAxis < 3; ++machineAxis) // Execute Rotated XYZ INCH
                {
                    const double deltaUnit = machineVector[machineAxis];
                    if (std::abs(deltaUnit) <= INCH_VECTOR_EPSILON) continue;

                    AxisContext& physicalAxis = m_motion.GetAxisContext(machineAxis);
                    const double pulsePerUnit = physicalAxis.resolution_PPR / physicalAxis.finalLead;
                    const double deltaPulse = deltaUnit * pulsePerUnit;
                    const double targetPosition = physicalAxis.currentActPos + deltaPulse;

                    const double directionComponent = std::abs(deltaUnit) / pathDistance;
                    double axisVelocity = pathSpeedUnitPerSec * directionComponent * pulsePerUnit;

                    if (axisVelocity <= 0.0) continue;
                    if (physicalAxis.maxVel_PPS > 0.0 && axisVelocity > physicalAxis.maxVel_PPS) axisVelocity = physicalAxis.maxVel_PPS;

                    QueueManualMove(machineAxis, targetPosition, axisVelocity, groupAccTime, groupDecTime, false); // XYZ 是 Linear Axis，不需要 Rotary Shortest Path 處理。
                    m_jogActive[machineAxis] = true;
                }

                continue; // 已完成 Manual Frame XYZ INCH。絕對不可再往下執行舊單軸 INCH。
            }

            // B. Original INCH (Manual Frame OFF 或 A/B/C/U/V)
            if (axis.state != MotionState::MotionState_IDLE) continue; // INCH 只能從完全停止開始

            double inchDistance = 0.0; // R201 -> 每軸自己的 INCH Distance Parameter
            switch (m_inchDistanceLevel)
            {
            case 0: inchDistance = axis.INCH_0001_DISTANCE; break;
            case 1: inchDistance = axis.INCH_0010_DISTANCE; break;
            case 2: inchDistance = axis.INCH_0100_DISTANCE; break;
            case 3: inchDistance = axis.INCH_1000_DISTANCE; break;
            default: inchDistance = axis.INCH_0001_DISTANCE; break;
            }

            if (inchDistance <= 0.0) continue;

            // =====================================================
     // INCH Direction Permission
     //
     // allowPositive / allowNegative 前面已經整合：
     //
     // 1. Physical +OT / -OT
     // 2. Software Travel Limit 1 / 2 / 3
     //
     // 所以 INCH 直接沿用相同 Direction Permission。
     // =====================================================

            const bool inchPositive = positiveRising && allowPositive;
            const bool inchNegative = negativeRising && allowNegative;

            if (!inchPositive && !inchNegative)
            {
                continue;
            }

            if (inchPositive && inchNegative)
            {
                continue;
            }


            // =====================================================
            // Mechanical Conversion
            // =====================================================

            if (axis.resolution_PPR <= 0.0 || axis.finalLead <= 0.0)
            {
                continue;
            }

            const double pulsePerUnit = axis.resolution_PPR / axis.finalLead;
            const double inchDistancePulse = inchDistance * pulsePerUnit;

            if (inchDistancePulse <= 0.0)
            {
                continue;
            }


            // =====================================================
            // Calculate Relative INCH Target
            //
            // MotionCore Position:
            //     Pulse
            // =====================================================

            double targetPosition = axis.currentActPos;

            if (inchPositive)
            {
                targetPosition += inchDistancePulse;
            }
            else
            {
                targetPosition -= inchDistancePulse;
            }


            // =====================================================
            // Software Travel Limit Target Pre-Check
            //
            // CoordinateManager 的 Target Check 使用：
            //
            // Linear Axis:
            //     mm
            //
            // Rotary Axis:
            //     degree
            //
            // 所以把 Pulse Target 轉回 Machine Unit。
            //
            // 例如：
            //
            // Current X = 99.999
            // INCH     = +0.010
            // Limit    = +100.000
            //
            // Target   = 100.009
            //
            // => Reject
            //
            // 不讓 MotionCore 收到這一筆 MoveToPosition。
            // =====================================================

            const double targetMCS = targetPosition / pulsePerUnit;
            const bool targetWithinSoftwareLimit = m_nc.GetCoordSys().IsTargetWithinSoftwareTravelLimit(axis, targetMCS);
            const bool travelConfigurationValid = m_nc.GetCoordSys().GetInvalidSoftwareTravelLimitMask(axis) == 0U;
            const bool positiveSoftwareLimitActive = axis.travelLimit1PositiveActive || axis.travelLimit2PositiveActive || axis.travelLimit3PositiveActive;
            const bool negativeSoftwareLimitActive = axis.travelLimit1NegativeActive || axis.travelLimit2NegativeActive || axis.travelLimit3NegativeActive;
            const bool recoveringFromPositiveLimit = travelConfigurationValid && positiveSoftwareLimitActive && inchNegative;
            const bool recoveringFromNegativeLimit = travelConfigurationValid && negativeSoftwareLimitActive && inchPositive;

            if (!targetWithinSoftwareLimit && !recoveringFromPositiveLimit && !recoveringFromNegativeLimit)
            {
                continue;
            }


            // =====================================================
            // INCH Speed
            // =====================================================

            double inchVelocity = axis.INCH_JOG_PPS;

            if (inchVelocity <= 0.0) continue;
            if (axis.maxVel_PPS > 0.0 && inchVelocity > axis.maxVel_PPS) inchVelocity = axis.maxVel_PPS;

            double inchAccTime = axis.INCH_acc_time; // INCH Acc / Dec
            double inchDecTime = axis.INCH_dec_time;
            if (inchAccTime < 0.001) inchAccTime = 0.2;
            if (inchDecTime < 0.001) inchDecTime = inchAccTime;

            QueueManualMove(
                i, targetPosition, inchVelocity, inchAccTime, inchDecTime,
                axis.axisType == AxisType::ROTARY ? false : axis.useShortestPath);
            m_jogActive[i] = true;
            continue;
        }
    }

    ReleaseManualMotionOwnerIfStopped();
}

// =========================================================
// Home Inputs
// =========================================================
void NCPLCManager::ProcessHomeInputs()
{
    // =====================================================
    // 1. HOME Request Input Decode
    //
    // C15：
    //     HOME_ALL
    //
    // C150~157：
    //     Axis 0~7 單軸 HOME Request
    //
    // 所有輸入都只接受 OFF -> ON Rising Edge。
    //
    // 同一個 Scan 若有多個單軸 HOME Request，
    // 會合併成同一個 axisMask，一次送給 HomingManager。
    //
    // PLC / Panel HOME 預設使用：
    //
    // P0 = SIMULTANEOUS
    //
    // P1 = BY_ORDER
    // 之後由 G81 P1 或未來專用 PLC Mode 再提供。
    // =====================================================

    const bool homeAll =
        m_plc.Get_C(
            NCPLC::C::HOME_ALL);

    const bool homeAllRising =
        homeAll &&
        !m_prevHomeAll;

    m_prevHomeAll =
        homeAll;


    uint8_t axisHomeRequestMask =
        0;

    for (int i = 0;
        i < NCPLC::AXIS_COUNT;
        ++i)
    {
        const bool homeRequest =
            m_plc.Get_C(
                NCPLC::C::AxisPoint(
                    NCPLC::C::HOME_REQUEST_BASE,
                    i));

        const bool homeRequestRising =
            homeRequest &&
            !m_prevHomeRequest[i];

        m_prevHomeRequest[i] =
            homeRequest;


        if (homeRequestRising)
        {
            axisHomeRequestMask |=
                static_cast<uint8_t>(
                    1u << i);
        }
    }


    // =====================================================
    // 2. PLC / Panel HOME Permission Gate
    //
    // 這裡只限制 PLC 面板入口。
    //
    // 未來 G81 是 NC Program Command，
    // 會直接從 GCode Handler 呼叫 HomingManager，
    // 不受這個 Manual Panel Gate 限制。
    //
    // PLC HOME 允許：
    //
    // Mode：
    //     MANUAL
    //     MDI
    //
    // State：
    //     IDLE
    //     READY
    //
    // 並且：
    //
    // Servo Ready
    // No Alarm
    // HomingManager 目前沒有正在執行其他 HOME
    // =====================================================

    const NCOperationMode ncMode =
        m_nc.GetMode();

    const NCState ncState =
        m_nc.GetState();

    const bool operationModeAllowed =
        ncMode == NCOperationMode::MANUAL ||
        ncMode == NCOperationMode::MDI;

    const bool ncStateAllowed =
        ncState == NCState::IDLE ||
        ncState == NCState::READY;

    const bool alarmActive =
        AlarmManager::GetInstance().HasAlarm();

    const bool panelHomeAllowed =
        operationModeAllowed &&
        ncStateAllowed &&
        m_servoReady &&
        !alarmActive &&
        !m_nc.Homing.IsActive();


    // =====================================================
    // 3. Build HomeRequest
    //
    // HOME_ALL Rising：
    //
    //     axisMask = 0
    //
    // HomingManager 會自動選取：
    //
    //     axis.isExist
    //     &&
    //     axis.home.enabled
    //
    // 單軸 / 多軸 Rising：
    //
    //     axisMask = 對應 Bit Mask
    //
    // 若 HOME_ALL 與單軸 Request 同 Scan 發生，
    // HOME_ALL 優先。
    // =====================================================

    if (panelHomeAllowed)
    {
        if (homeAllRising)
        {
            HomeRequest request{};

            request.axisMask =
                0;

            request.sequenceMode =
                HomeSequenceMode::SIMULTANEOUS;

            const bool started = m_nc.Homing.Start(request);
            if (!started)
            {
                const HomeErrorReason reason = m_nc.Homing.GetLastError();
                const int alarmCode = (reason == HomeErrorReason::SERVO_NOT_READY || reason == HomeErrorReason::MOTION_BUSY || reason == HomeErrorReason::SERVO_FAULT || reason == HomeErrorReason::MOTION_FAULT)
                    ? AlarmManager::HOME_MOTION_FAULT : AlarmManager::HOME_INVALID_CONFIG;
                if (!AlarmManager::GetInstance().HasAlarm())
                    AlarmManager::GetInstance().Trigger(alarmCode, 0, m_nc.Homing.GetLastErrorAxis());
                m_motion.RequestEmergencyStopAllAxes();
                m_nc.ChangeState(NCState::ALARM);
            }
        }
        else if (axisHomeRequestMask != 0)
        {
            HomeRequest request{};

            request.axisMask =
                axisHomeRequestMask;

            request.sequenceMode =
                HomeSequenceMode::SIMULTANEOUS;

            const bool started = m_nc.Homing.Start(request);
            if (!started)
            {
                const HomeErrorReason reason = m_nc.Homing.GetLastError();
                const int alarmCode = (reason == HomeErrorReason::SERVO_NOT_READY || reason == HomeErrorReason::MOTION_BUSY || reason == HomeErrorReason::SERVO_FAULT || reason == HomeErrorReason::MOTION_FAULT)
                    ? AlarmManager::HOME_MOTION_FAULT : AlarmManager::HOME_INVALID_CONFIG;
                if (!AlarmManager::GetInstance().HasAlarm())
                    AlarmManager::GetInstance().Trigger(alarmCode, 0, m_nc.Homing.GetLastErrorAxis());
                m_motion.RequestEmergencyStopAllAxes();
                m_nc.ChangeState(NCState::ALARM);
            }
        }
    }


    // =====================================================
    // 4. G81 HOME State Machine Cyclic Process
    //
    // NCPLCManager::Process() 目前由系統 10ms 週期呼叫，
    // 因此 HomingManager 使用 0.010 秒更新 Runtime Timer。
    //
    // HomingManager::Process() 會執行完整 HOME 狀態機；
    // 實機測試前必須先使用低速與單軸參數驗證。
    // =====================================================

    constexpr double HOME_PROCESS_CYCLE_SEC =
        0.010;

    m_nc.Homing.Process(
        HOME_PROCESS_CYCLE_SEC);
}

// =========================================================
// Auxiliary Handshake
// =========================================================
void NCPLCManager::ProcessAuxiliaryHandshake()
{
    // Future: NC -> PLC (S30 AUX_REQUEST), PLC -> NC (C10 AUX_FIN)
    // Data: R100 M, R101 S, R102 T, R103 Valid Mask
}

// =========================================================
// NC -> PLC Status
// =========================================================
void NCPLCManager::SyncNCStateToPLC()
{
    // Also executes on the PLC safety early-return path, before NC ProcessTask.
    m_plc.SetPositioningDryRunStatus(m_nc.IsPositioningDryRunActive());
    m_plc.Set_S(NCPLC::S::G80_ACTIVE,m_nc.IsG80ActiveSameThread());
    m_plc.Set_S(NCPLC::S::SHORT_ACTIVE,m_collisionShortActive);
    m_plc.Set_S(NCPLC::S::EDM_PROTECTION_BYPASS_ACTIVE,m_edmProtectionBypass);
}