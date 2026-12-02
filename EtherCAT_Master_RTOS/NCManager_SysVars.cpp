// ==========================================================
// 檔案：NCManager_SysVars.cpp
// 功能：處理 NCManager 的系統變數 ($ 變數) 更新邏輯
// ==========================================================

#include "NCManager.h"
#include <windows.h>
#include <rtapi.h>
#include "CoordinateManager.h"
#include "MotionCore.h"
#include "MacroEngine.h"
#include "NCEccentricCPath.h" // Frozen signed rotated H, identical to the path kernel.
#include <limits>

// 🌟 注意這裡：只要掛上 NCManager::，它就還是 NCManager 的一部分！
void NCManager::UpdateSystemVariables()
{
   
    // 🌟 新增：取得目前的顯示單位倍率 (公制=1.0, 英制=1/25.4)
    // RESET may clean live modes before the frozen display frame is retired.
    const bool displayFrozen = CoordSys.IsTranslationRunFrozen();
    auto& display=m_ncDispatchScratch->displayTranslation;
    if(displayFrozen)CoordSys.CopyTranslationSnapshot(display);
    else display=NCTranslationSnapshot{};
    const bool displayInch = displayFrozen ? display.unitsMode == 20 : CoordSys.isInchMode;
    const double unitScale = displayInch ? (1.0 / 25.4) : 1.0;
    double axisUnitScale[8] = {};
    for (int axis = 0; axis < 8; ++axis)
        axisUnitScale[axis] = (displayFrozen ? display.axisIdentity.nativeUnit[axis] == 2U :
            (m_motion.GetAxisContext(axis).axisType == AxisType::ROTARY ||
             m_motion.GetAxisContext(axis).axisType == AxisType::ROTARY_CONTINUOUS)) ? 1.0 : unitScale;

    // =========================================================
    // 1. 軸啟用狀態 ($30 ~ $37)
    // =========================================================
    for (int i = 0; i < 8; i++) {
        const bool isExist = displayFrozen ? display.axisIdentity.exists[i] == 1U :
            m_motion.GetAxisContext(i).isExist;
        MacroSys.SetSysVar(30 + i, isExist ? 1.0 : 0.0);
    }

    // =========================================================
    // 2. 模式與代碼狀態 ($40 ~ $47)
    // =========================================================
    MacroSys.SetSysVar(40, (double)CoordSys.GetCurrentWCSGCode());
    MacroSys.SetSysVar(41, (double)CoordSys.currentHCode);
    MacroSys.SetSysVar(42, (double)CoordSys.currentDCode);
    MacroSys.SetSysVar(43, (double)CoordSys.currentWCode);
    MacroSys.SetSysVar(44, (double)CoordSys.activePlane);
    MacroSys.SetSysVar(45, CoordSys.isAbsoluteMode ? 90.0 : 91.0);
    MacroSys.SetSysVar(46, (double)CoordSys.toolLengthMode); // 43, 44, 或 49
    MacroSys.SetSysVar(47, (double)CoordSys.toolRadiusMode); // 41, 42, 或 40
    MacroSys.SetSysVar(48, (double)CoordSys.currentTCode);        // 🌟 新增：目前 T 碼 (刀號)
    MacroSys.SetSysVar(49, (double)CoordSys.currentWorkpieceNum);  // 🌟 新增：獨立工件號

    // =========================================================
    // 3. 理想工作座標 ($100 ~ $107) 與 理想機械座標 ($110 ~ $117)
    // =========================================================
    double cmdWCS[8] = { 0.0 };
    CoordSys.GetCommandedWCS(cmdWCS); // 取得包含所有補償後的純理論 WCS

    for (int i = 0; i < 8; i++) {
        MacroSys.SetSysVar(100 + i, cmdWCS[i] * axisUnitScale[i]);         // $100~$107
        MacroSys.SetSysVar(110 + i, CoordSys.commandedMCS[i] * axisUnitScale[i]);  // $110~$117
    }

    // =========================================================
    // 4. 無額外補償的原始工作座標 ($120 ~ $127)
    // 算式：Commanded MCS - EXT - G54 Table
    // =========================================================
    for (int i = 0; i < 8; i++) {
        double rawWCS = CoordSys.commandedMCS[i]
            - (displayFrozen ? display.extOffsetMM[i] : CoordSys.extOffset[i])
            - (displayFrozen ? display.wcsOffsetMM[i] : CoordSys.m_WCSTable[CoordSys.currentWCSIndex][i]);
        // 🌟 修改：乘上 unitScale
        MacroSys.SetSysVar(120 + i, rawWCS * axisUnitScale[i]);
    }

    // =========================================================
    // 5. 刀長補償實際值 ($130 ~ $137) 與 刀徑半徑 ($138)
    // =========================================================
    double cAngleMCS = CoordSys.GetEccentricCommandAngleMCS();
    const bool eccentricDisplay = displayFrozen && display.axisIdentity.eccentricEnabled == 1U &&
        display.toolLengthMode != 49;
    std::array<double, 3U> frozenRotatedH{};
    unsigned frozenRole = 8U;
    const bool eccentricDisplayValid = !eccentricDisplay ||
        (NCEccentricCDetail::Scope(display) && NCEccentricCDetail::Role(display, frozenRole) &&
            frozenRole == 3U && display.axisIdentity.address[3] == 'C' &&
            NCEccentricCDetail::Offset(display, cAngleMCS, frozenRotatedH));
    for (int i = 0; i < 8; i++) {
        const double activeToolLen = eccentricDisplay ?
            (eccentricDisplayValid ? (i < 3 ? frozenRotatedH[static_cast<unsigned>(i)] : 0.0) :
                (std::numeric_limits<double>::quiet_NaN)()) :
            (displayFrozen ? NCTranslationToolOffsetMM(display, i) :
                CoordSys.GetActiveToolOffset(i, cAngleMCS));
        MacroSys.SetSysVar(130 + i, activeToolLen * axisUnitScale[i]);
    }
    const double activeToolRad = displayFrozen ? display.cutterRadiusMM : CoordSys.GetActiveToolRadius();
    MacroSys.SetSysVar(138, activeToolRad * unitScale); // 🌟 修改

    // =========================================================
    // 6. G68 旋轉參數 ($150 ~ $153)
    // =========================================================
    if (displayFrozen)
    {
        // Report the frame used by commanded/actual inverse coordinates.
        // Interpreter modal group $16 retains its existing RESET semantics.
        if (display.rotationPlane == 17)
        {
            MacroSys.SetSysVar(150, display.rotationCenterMM[0] * unitScale);
            MacroSys.SetSysVar(151, display.rotationCenterMM[1] * unitScale);
            MacroSys.SetSysVar(152, 0.0);
        }
        else
        {
            // BASE-PLANE-3: the snapshot owns canonical UV, but $150..152
            // remain physical X/Y/Z centre readback, including during RESET.
            NCArcPlaneAxes plane{};
            double center[3] = {};
            if (TryGetNCArcPlaneAxes(display.rotationPlane, plane))
            {
                center[plane.u] = display.rotationCenterMM[0];
                center[plane.v] = display.rotationCenterMM[1];
            }
            else
                for (unsigned axis = 0U; axis < 3U; ++axis)
                    center[axis] = (std::numeric_limits<double>::quiet_NaN)();
            for (unsigned axis = 0U; axis < 3U; ++axis)
                MacroSys.SetSysVar(150 + axis, center[axis] * unitScale);
        }
        MacroSys.SetSysVar(153, display.rotationAngleDeg);
    }
    else
    {
        MacroSys.SetSysVar(150, CoordSys.g68CenterWCS[0] * unitScale);
        MacroSys.SetSysVar(151, CoordSys.g68CenterWCS[1] * unitScale);
        MacroSys.SetSysVar(152, CoordSys.g68CenterWCS[2] * unitScale);
        MacroSys.SetSysVar(153, CoordSys.isG68Active ? CoordSys.g68Angle : 0.0);
    }

    // =========================================================
    // 7. G168 旋轉參數 ($160 ~ $165)
    // =========================================================
    double workCenterX = CoordSys.rotationCenterMCS[0];
    double workCenterY = CoordSys.rotationCenterMCS[1];
    double workCenterZ = CoordSys.rotationCenterMCS[2];
    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    if (displayFrozen)
    {
        // The displayed frame stays on the same source while RESET cleans
        // live modes. The frozen G168 centre is canonical active-plane (u,v),
        // so publish it back into physical XYZ system-variable slots.
        workCenterX = workCenterY = workCenterZ = 0.0;
        NCArcPlaneAxes plane{};
        if (TryGetNCArcPlaneAxes(display.rotationPlane, plane))
        {
            double* center[3] = { &workCenterX, &workCenterY, &workCenterZ };
            *center[plane.u] = display.workRotationCenterMM[0];
            *center[plane.v] = display.workRotationCenterMM[1];
        }
        else
            workCenterX = workCenterY = workCenterZ =
                (std::numeric_limits<double>::quiet_NaN)();
        yaw = display.workOffset[CoordinateManager::WO_ANGLE_XY_YAW];
        pitch = display.workOffset[CoordinateManager::WO_ANGLE_XZ_PITCH];
        roll = display.workOffset[CoordinateManager::WO_ANGLE_YZ_ROLL];
    }
    else if (CoordSys.isWorkpieceRotationActive && CoordSys.currentWCode > 0 && CoordSys.currentWCode <= CoordSys.m_WorkOffset.size()) {
        int wIdx = CoordSys.currentWCode - 1;
        yaw = CoordSys.m_WorkOffset[wIdx][CoordinateManager::WO_ANGLE_XY_YAW];
        pitch = CoordSys.m_WorkOffset[wIdx][CoordinateManager::WO_ANGLE_XZ_PITCH];
        roll = CoordSys.m_WorkOffset[wIdx][CoordinateManager::WO_ANGLE_YZ_ROLL];
    }
    MacroSys.SetSysVar(160, workCenterX * unitScale);
    MacroSys.SetSysVar(161, workCenterY * unitScale);
    MacroSys.SetSysVar(162, workCenterZ * unitScale);
    MacroSys.SetSysVar(163, yaw);
    MacroSys.SetSysVar(164, pitch);
    MacroSys.SetSysVar(165, roll);

    // =========================================================
    // 8. G51 縮放倍率 ($166)
    // =========================================================
    // Keep this parameter on the same immutable frame as WCS during RESET.
    const double displayScale = displayFrozen ? display.scalingFactor :
        (CoordSys.isScalingActive ? CoordSys.scaleFactor : 1.0);
    MacroSys.SetSysVar(166, displayScale);

    // =========================================================
    // 9. 座標系底層表格數值 ($180 ~ $197)
    // =========================================================
    for (int i = 0; i < 8; i++) {
        // EXT 外部偏移 ($180 ~ $187)
        MacroSys.SetSysVar(180 + i, CoordSys.extOffset[i]);

        // 當前使用的工作座標系表格數值 ($190 ~ $197)
        MacroSys.SetSysVar(190 + i, CoordSys.m_WCSTable[CoordSys.currentWCSIndex][i]);
    }
}
void NCManager::UpdateMacroProcessValuesSameThread(const EDMGapInput::Snapshot& gap)
{
    using namespace NCMacroProcess;
    Values values;
    auto& state=*m_g76Sphere;
    auto& report=state.macroObserver;
    const auto ncState=m_state.load(std::memory_order_acquire);
    const bool active=state.active&&state.submitted&&(ncState==NCState::RUN||ncState==NCState::HOLD);
    Axes axes{};
    const bool haveAxes=m_motion.ReadMacroAxesAndRequestNext(axes);
    const bool matching=active&&m_motion.ReadG76SphereFeedback(report)&&report.started&&!report.terminal&&
        report.session!=0&&report.session==state.session&&report.cycle.session==state.session&&
        report.identity.IsAssigned()&&report.identity.Matches(state.identity)&&
        report.identity.source==state.identity.source&&report.identity.sourceBlockId==state.identity.sourceBlockId&&
        report.owner.Matches(state.owner);
    // Timestamp after acquiring both immutable images. No comparison against
    // the earlier acquisition time of a different, independently sampled AD.
    LARGE_INTEGER counter{},frequency{};
    if (!state.macroFrequency && RtQueryPerformanceFrequency(&frequency) && frequency.QuadPart>0)
        state.macroFrequency=static_cast<std::uint64_t>(frequency.QuadPart);
    std::uint64_t nowUs=0;
    const bool clock=RtQueryPerformanceCounter(&counter)&&
        EDMAnalogInput::Publisher::QpcMicroseconds(counter.QuadPart,state.macroFrequency,nowUs);
    const auto nowMs=nowUs/1000ULL;
    if (haveAxes) values.SetAxes(axes,nowMs,clock,[this](const double* m,const double* u,double* w){
        CoordSys.GetWCSFromActualSample(m,u,w);
    });
    if (!active) {
        values.at(1018)=static_cast<unsigned>(gap.configuredSource);
        if (gap.sampleSequence) values.at(1019)=static_cast<double>(gap.sampleSequence);
        const bool age=clock&&gap.ownerClockValid&&gap.ageKnown&&gap.sampleSequence&&nowMs>=gap.sampledAtMs;
        if(age) values.at(1003)=static_cast<double>(nowMs-gap.sampledAtMs);
        const bool live=age&&nowMs-gap.sampledAtMs<=gap.maxAgeMs&&gap.configValid&&gap.liveVoltageValid&&
            gap.inputStatus==EDMGapInput::InputStatus::Valid&&gap.gap.quality==EDMGap::Quality::VALID&&
            gap.configuredSource==gap.gap.source&&(gap.gap.source==EDMGap::Source::SIMULATED||
                (gap.gap.source==EDMGap::Source::PHYSICAL&&gap.calibrationConfirmed));
        if(live) {values.at(1001)=gap.voltageMv/1000.0;values.at(1002)=1.0;}
    }
    std::uint64_t frameAgeMs=0;
    // The encoder receipt and machining receipt share the RT PDO tick domain.
    // An independently dated, recent encoder frame bounds the age
    // of a later machining tick without expanding the RT channel.
    if (matching&&haveAxes&&clock&&axes.tick&&report.cycle.tick>=axes.tick&&
        Values::Age(nowMs,axes.capturedUs,frameAgeMs)&&frameAgeMs<=50U) {
        const auto& c=report.cycle;
        const auto& p=report.processShadow;
        values.at(1007)=state.request.retreatMode;
        values.at(1008)=static_cast<unsigned>(c.phase);
        values.at(1011)=static_cast<double>(c.flushCount)+static_cast<double>(c.finishForcedCompletedCount);
        values.at(1015)=state.sourceG;
        values.at(1016)=static_cast<double>(state.session);
        values.at(1017)=static_cast<double>(c.tick);
        values.at(1044)=state.line;
        if(state.sourceG==76){
            values.at(1045)=state.sourceP;
            values.at(1012)=c.orbitRequiredPasses;
            if(c.orbitRequiredPasses) {
                values.at(1013)=c.orbitQualifiedPasses;
                if(c.orbitCompletionActive&&c.orbitPercentAvailable)
                    values.at(1014)=static_cast<double>(c.orbitPercentScaled)/NCG76OrbitCompletion::PercentScale;
            }
        }
        if(p.enabled&&p.session==state.session&&p.tick==c.tick&&!report.transportPaused) {
            const bool physical=state.request.physicalZManual;
            values.at(1018)=static_cast<unsigned>(physical?EDMGap::Source::PHYSICAL:EDMGap::Source::SIMULATED);
            if(p.sourceSequence) values.at(1019)=static_cast<double>(p.sourceSequence);
            const bool known=p.sourceSequence&&p.sourceCapturedAtUs&&nowUs>=p.sourceCapturedAtUs;
            const auto ageUs=known?nowUs-p.sourceCapturedAtUs:0;
            if(known) values.at(1003)=static_cast<double>(ageUs)/1000.0;
            if(p.valid&&!p.terminal&&p.reason==NCG76SphereGapProcess::Reason::None){
                values.at(1006)=report.macroAppliedE;
                if(std::isfinite(p.referenceV))values.at(1004)=p.referenceV;
                if(p.workTimeUs) {
                    values.at(1009)=static_cast<double>((std::min)(p.intervalWorkUs,p.workTimeUs))/1000000.0;
                    values.at(1010)=static_cast<double>(p.workTimeUs)/1000000.0;
                }
                // Observer already authenticated the PDO and sample at this RT
                // tick. Disallow additionally aged snapshots at the NC reader.
                if(known&&ageUs<=NCG76SphereGapProcess::MaximumSourceAgeUs&&
                    std::isfinite(p.voltageV)){
                    values.at(1001)=p.voltageV;
                    values.at(1002)=1.0;
                    values.at(1005)=report.macroGainRegion;
                }
            }
        }
    }
    for (int i=First;i<=1045;++i)
        if (IsMapped(i)) MacroSys.SetSysVar(i,values.at(i));
    PublishCompletedMacroReceiptSameThread();
}

void NCManager::PublishCompletedMacroReceiptSameThread()
{
    const auto& s=*m_g76Sphere;
    const auto ncState=m_state.load(std::memory_order_acquire);
    const bool complete=(ncState==NCState::RUN||ncState==NCState::HOLD)&&s.completed&&
        s.endpointCommitted&&s.macroTerminalStatus&&s.run&&s.run==m_pathCoreLiveBookkeeping.currentRunToken&&
        s.cache&&s.cache==GetBaseProgramCache().GetGeneration();
    const auto unknown=NCMacroProcess::Unavailable();
    const auto& c=s.feedback.cycle;
    MacroSys.SetSysVar(1046,complete?s.line:unknown);
    MacroSys.SetSysVar(1047,complete?s.sourceG:unknown);
    MacroSys.SetSysVar(1048,complete?static_cast<double>(c.flushCount)+static_cast<double>(c.finishForcedCompletedCount):unknown);
    MacroSys.SetSysVar(1049,complete&&s.sourceG==76&&c.orbitRequiredPasses?static_cast<double>(c.orbitQualifiedPasses):unknown);
    MacroSys.SetSysVar(1050,complete?static_cast<double>(s.macroTerminalStatus):0.0);
}
