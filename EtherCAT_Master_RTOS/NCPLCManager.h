#pragma once
#include "NCPLCMap.h"
#include "MotionExecutionContract.h"
#include "HmiHandJogWire.h"
#include <cstdint>

class NCManager;
class MotionCore;
class PLCManager;

// =========================================================
// Manual Move Mode (NCPLCManager 支援的手動運動模式。四種模式必須互斥，同一個 Scan 只能有一種有效)
// =========================================================
enum class ManualMoveMode
{
    NONE = 0,                   // 無任何手動運動模式
    CONTINUOUS_JOG = 1,         // C19: Normal Continuous JOG 一般連續寸動
    FINE_JOG = 2,               // C23: Fine Continuous JOG 精細連續寸動
    INCH_JOG = 3,               // C24: INCH JOG 固定距離寸動
    INCREMENTAL_JOG = INCH_JOG, // 舊名稱暫時相容: 舊 Incremental JOG 名稱，對應 INCH_JOG
    MPG = 4                     // C21: MPG 手輪模式 (Manual Pulse Generator)
};

// =========================================================
// NCPLCManager: PLC <-> NC Semantic Layer
// 負責 PLC 與 NC/Motion 之間的語意轉換 (如 C19 -> Continuous JOG Mode)。不直接處理 G-Code 或插補運算。
// =========================================================
class NCPLCManager
{
public:
    NCPLCManager(NCManager& nc, MotionCore& motion, PLCManager& plc); // Constructor (NCManager: 狀態/模式控制, MotionCore: 實際軸運動, PLCManager: PLC存取)

    void Process(); // Main Cyclic Process: 每個 NC Scan 呼叫一次 (Safety -> Global -> Manual -> HOME -> Aux -> NC Status -> PLC)

private:
    // PLC -> NC (將 PLC Input/Register 狀態轉換成 NCManager/MotionCore 的實際控制行為)
    void ProcessGlobalInputs();       // 處理 Start / Reset / Servo Ready 等全域輸入
    void ProcessSafetyInputs();       // 處理 Emergency / Protection / Hard Limit
    void ProcessManualInputs();       // 處理 JOG / Fine JOG / INCH / MPG
    bool ProcessG213ManualInputs(bool safetyBlocked) noexcept;
    void ProcessHmiHandJog(bool safetyBlocked) noexcept;
    void ServiceHmiHandJogStop() noexcept;
    bool HmiHandJogAxisAllowed(int index, int direction, bool starting) noexcept;
    void ProcessHomeInputs();         // 處理 HOME Sensor / HOME Request
    void ProcessAuxiliaryHandshake(); // 處理 M / S / T Auxiliary Handshake

    // NC -> PLC 
    void UpdateCollisionProtectionSameThread() noexcept;
    void UpdateHmiManualShortRelease(bool plcBypass) noexcept;
    bool m_hmiManualShortWasActive = false;
    bool ApplyManualCollisionGateSameThread(bool mpgInputSelected) noexcept;
    void SyncNCStateToPLC();          // 將 NC / Motion 目前狀態同步回 PLC S Point。

    // Stage NC-0.1F manual ownership and mailbox helpers.
    MotionCommandSource GetManualCommandSource() const noexcept;
    bool QueueManualStop(int axisIndex, double decelerationTime) noexcept;
    bool QueueManualVelocity(
        int axisIndex, double velocity, double accelerationTime) noexcept;
    bool QueueManualMPG(
        int axisIndex, double targetPosition, double maximumVelocity,
        double accelerationTime, double decelerationTime) noexcept;
    bool QueueManualMove(
        int axisIndex, double targetPosition, double targetVelocity,
        double accelerationTime, double decelerationTime,
        bool useShortestPath) noexcept;
    bool HasActiveManualAxis() const noexcept;
    void ReleaseManualMotionOwnerIfStopped() noexcept;

private:
    // References (NCPLCManager 不擁有這些物件，僅保存 Reference 並呼叫其功能)
    NCManager& m_nc;                  // NC 核心管理器
    MotionCore& m_motion;             // Motion 運動核心
    PLCManager& m_plc;                // PLC Runtime / Memory 管理器

    // Global State
    // BASE65 START_DIAG1: independent observation; never used for C12 dispatch.
    bool m_startDiagnosticLevel = false;
    bool m_servoReady = false;          // C11 Servo / Machine Ready 狀態
    bool m_edmProtectionBypass = false; // C20 EDM Protection Bypass 狀態

    // EDM280: source status is independent of the manual-only bypass.
    bool m_collisionValid = false, m_collisionShortActive = false;
    bool m_collisionLogInitialized = false;
    std::uint64_t m_collisionSequence = 0ULL, m_collisionManualStopSequence = 0ULL;
    std::uint64_t m_manualObservedStopSequence = 0ULL;
    bool m_manualShortGateActive = false;
    std::uint32_t m_manualShortLoggedStopMask = 0U;
    bool m_manualShortStopQueued[NCPLC::AXIS_COUNT] = {};
    struct ManualShortRearm {
        bool releaseRequired = false;
        bool Update(bool blocked, bool newStopIncident, bool directionsReleased,
            bool mpgQuiet, bool stopped) noexcept {
            if(blocked || newStopIncident) releaseRequired = true;
            if(releaseRequired && directionsReleased && mpgQuiet && stopped)
                releaseRequired = false;
            return blocked || releaseRequired;
        }
    } m_manualShortRearm{};

    // Global Input Edge Memory (保存上一個 Scan 的狀態，用來判斷 false->true 的 Rising Edge，避免重複執行)
    bool m_prevCycleStart = false;      // C12 Cycle Start 前一 Scan 狀態
    bool m_cycleStartRearmRequired = false; // Require a released START after an interlock.
    bool m_prevReset = false;           // C13 NC Reset 前一 Scan 狀態
    bool m_prevServoFaultReset = false; // C14 Servo Fault Reset 前一 Scan 狀態
    bool m_prevControlledStop = false;  // C4 Controlled Stop 前一 Scan 狀態
    bool m_prevEmergencyStop = false;   // C5 Emergency Stop 前一 Scan 狀態

    // =========================================================
    // HOME Request Edge Memory
    //
    // C15：
    //     HOME_ALL
    //
    // C150~157：
    //     Axis 0~7 單軸 HOME Request
    //
    // 只在 OFF -> ON Rising Edge 建立一次 HomeRequest，
    // 避免 PLC Contact 持續 ON 時每個 Scan 重複啟動 G81 HOME。
    // =========================================================

    bool m_prevHomeAll = false;

    bool m_prevHomeRequest[NCPLC::AXIS_COUNT] =
    {
        false, false, false, false,
        false, false, false, false
    };

    // Safety Edge Memory (主要用來讓 Alarm 只在 Rising Edge 建立一次)
    bool m_prevAxisProtect[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // C140~147 Axis Protection 前一 Scan 狀態
    bool m_prevPositiveLimit[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // C180~187 Positive Hard Limit 前一 Scan 狀態
    bool m_prevNegativeLimit[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // C190~197 Negative Hard Limit 前一 Scan 狀態

    MotionOwnerLease m_manualMotionLease{}; // JOG / MPG generation lease

    ManualMoveMode m_manualMoveMode = ManualMoveMode::NONE; // 目前有效的 Manual Move Mode (C19, C23, C24, C21)

    double m_jogSpeedPercent = 0.0;     // R200 JOG Speed Percent (0 ~ 100)
    int m_inchDistanceLevel = 0;        // R201 INCH Distance Level (0 ~ 3)
    double m_inchDistance = 0.001;      // INCH 移動距離

    // Axis Direction (保存經過 Safety / Hard Limit 判斷之後，目前真正允許的移動方向)
    bool m_jogPositive[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // 各軸目前允許的正方向 JOG 狀態 (C120~127)
    bool m_jogNegative[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // 各軸目前允許的負方向 JOG 狀態 (C130~137)

    // Direction Edge Memory (保存 C120~137 上一個 Scan 原始狀態。用於 Continuous 的方向切換，或 INCH 的 Rising Edge)
    bool m_prevJogPositive[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // C120~127 前一 Scan 狀態
    bool m_prevJogNegative[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // C130~137 前一 Scan 狀態

    // Continuous JOG Ownership (true: 目前仍擁有該軸 Manual Motion 控制權，放開按鍵後停到 IDLE 才釋放，避免被搶控制權)
    bool m_jogActive[NCPLC::AXIS_COUNT] = { false, false, false, false, false, false, false, false }; // 各軸 Manual Motion Ownership

    int m_lastMPGCount = 0;             // 上一個 Scan 的 DR200 累積 Count (用來取得本 Scan 的 MPG Delta Count)

    HmiHandJog::Lease m_hmiHandJog{};
    MotionOwnerLease m_hmiHandJogOwner{};
    MotionExecutionEpoch m_hmiHandJogEpoch = MOTION_EXECUTION_EPOCH_INVALID;
    std::uint64_t m_hmiHandJogBoot = 0U, m_hmiHandJogLastClockMs = 0U, m_hmiHandJogStopSequence = 0U;
    unsigned m_hmiHandJogStopScans = 0U;
    int m_hmiHandJogNcMode = -1, m_hmiHandJogSpeedSetting = 0;
    bool m_hmiHandJogContinuous = false;
    double m_hmiHandJogDeceleration = 0.0;

    std::uint64_t m_g213ManualSession = 0U;
    ManualMoveMode m_g213ManualInputMode = ManualMoveMode::NONE;
    int m_g213MpgAxis = -1;
    unsigned m_g213MpgMultiplier = 0U;
    bool m_g213ManualReleaseRequired = false;

    // Temporary Compatibility 
    double m_incrementDistance = 0.001; // Incremental JOG Distance
};