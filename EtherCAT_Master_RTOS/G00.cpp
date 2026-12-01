#include "GMCodeHandlers.h"
#include <vector>
#include "AlarmManager.h" 
#include "MotionCore.h"
#include <windows.h>
#include <rtapi.h>

namespace GCodeHandlers
{
    // ==========================================================
    // 🌟 狀態檢查邏輯 (NC 系統會每一 Tick 持續呼叫它)
    // ==========================================================
    static bool CheckMotionDone(NCManager* nc)
    {
        // 🌟 1. 【新增攔截】如果系統處於 Hold (暫停) 狀態，強迫等待！
          // 假設你在 NCManager 中新增了一個 bool m_isFeedHold 的狀態
        if (nc->IsFeedHoldActive()) {
            return false; // 告訴 NC 系統：別動，繼續等！
        }

        // 2. 正常的結束判斷
        if (nc->GetMotion().IsGroupDone()) {
            return true;  // 走完了，通知 NC 系統可以執行下一行
        }

        return false;
    }

    // ==========================================================
    // 🌟 指令下達邏輯 (讀到 G00 當下只會執行一次)
    // ==========================================================
    WaitConditionFunc Handle_G00(const NCBlock& block, NCManager* nc)
    {
        // Never let an unsupported legacy/MDI route consume radius/angle words.
        // A modal-only rapid is still a no-motion setting before first freeze.
        int polarAlarm = 0;
        if (nc->CoordSys.isPolarCoordinateActive)
        {
            if (nc->GetMode() != NCOperationMode::MEMORY) polarAlarm = AlarmManager::NC_RAPID_POLAR_CONTEXT;
            else if (!nc->CoordSys.IsTranslationRunBound()) polarAlarm = AlarmManager::NC_RAPID_POLAR_UNBOUND;
        }
        if (polarAlarm)
        {
            AlarmManager::GetInstance().Trigger(polarAlarm);
            nc->ChangeState(NCState::ALARM);
            return [](NCManager*) { return true; };
        }
        nc->MacroSys.SetVar('$', 1, 0);//設定群組1變數


        // 🌟 1. 判斷公英制倍率 (G20英制 = 25.4, G21公制 = 1.0)
        // 因為底層引擎一律吃 mm，所以讀到英制數值要放大 25.4 倍轉回 mm
        double unitScale = nc->CoordSys.isInchMode ? 25.4 : 1.0;

        // 1. 準備空陣列給 CoordinateManager
        bool axisProgrammed[8] = { false };
        double axisTarget[8] = { 0.0 };
        bool hasAnyAxis = false;

        // 🌟 2. 直接走訪機台定義的 8 個軸，動態抓取字母與座標
        for (int i = 0; i < 8; i++)
        {
            char axisLetter = nc->m_axisNames[i]; // 拿出設定檔定義的字母 (如 'X', 'Y', 'Z')

            // 防呆：如果這個軸未啟用 (空白字元) 則跳過
            if (axisLetter == ' ' || axisLetter == '\0' || axisLetter == 'N') continue;

            // 利用 NCBlock API 抓取數值
            if (block.has(axisLetter))
            {
                if (!nc->m_motion.GetAxisContext(i).isExist)
                {
                    AlarmManager::GetInstance().Trigger(AlarmManager::axis_is_not_enabledr, 0, i);
                    return [](NCManager*) { return true; };
                }


                // 🌟 取得對應軸的屬性，旋轉軸(度數)絕對不套用英制轉換！
                AxisType type = nc->m_motion.GetAxisContext(i).axisType;
                double axisScale = (type == AxisType::ROTARY || type == AxisType::ROTARY_CONTINUOUS) ? 1.0 : unitScale;

                // Endpoint angle only: G17 Y, G18 X, G19 Z. IJK/table
                // parameters are owned elsewhere and remain native lengths.
                if (IsNCPolarAngleAxis(nc->CoordSys.isPolarCoordinateActive,
                    nc->CoordSys.activePlane, static_cast<unsigned>(i)))
                    axisScale = 1.0;

                axisProgrammed[i] = true;

                // 🌟 關鍵：將 G 碼讀到的數值 (可能為 inch) 乘上 axisScale，轉回底層標準的 mm
                axisTarget[i] = block.val(axisLetter) * axisScale;

                hasAnyAxis = true;
            }
        }

        // 3. 防呆：如果這行 G00 沒有帶任何有效軸座標
        if (!hasAnyAxis) {
            return [](NCManager*) { return true; }; // 瞬間通過，不浪費時間
        }
        if (nc->CoordSys.isPolarCoordinateActive && !nc->CoordSys.IsTranslationRunFrozen())
        {
            AlarmManager::GetInstance().Trigger(AlarmManager::NC_RAPID_POLAR_FRAME);
            nc->ChangeState(NCState::ALARM);
            return [](NCManager*) { return true; };
        }

        // =========================================================
             // 🌟 【神級修復】：在轉換 "前"，強迫綁定 XYZ，並補齊未下達的 WCS 座標！
             // =========================================================
        bool isG168Active = nc->CoordSys.isWorkpieceRotationActive;
        bool isG68Active = nc->CoordSys.isG68Active;
        bool isG16Active = nc->CoordSys.isPolarCoordinateActive; // 👈 新增 G16 狀態

        bool moveXYZ = axisProgrammed[0] || axisProgrammed[1] || axisProgrammed[2];

        // 🌟 條件加入 isG16Active
        const bool fixedPlanarRotation = nc->CoordSys.IsTranslationRunFrozen() &&
            NCTranslationHasPlanarRotation(nc->CoordSys.GetTranslationSnapshot());
        const bool requirePlanarBaselineMatch = nc->CoordSys.activePlane == 17 && (fixedPlanarRotation || isG16Active) &&
            (axisProgrammed[0] != axisProgrammed[1]);
        const unsigned rawXYMask = (axisProgrammed[0] ? 1U : 0U) |
            (axisProgrammed[1] ? 2U : 0U);
        // Fixed rotation completes only sparse XY. Z-only native XY stays untouched.
        // BASE-PLANE-6: a fixed new-plane WORK selection is native XYZ
        // translation only. Do not expand absent axes through the legacy
        // 3D-rotation round trip; the canonical completion below owns the
        // actual selected plane, including its untouched normal-axis bits.
        if (!(nc->CoordSys.IsTranslationRunFrozen() && nc->CoordSys.activePlane != 17) &&
            !isG16Active && !fixedPlanarRotation && !(nc->CoordSys.IsTranslationRunFrozen() && !nc->CoordSys.isAbsoluteMode) &&
            (isG168Active || isG68Active) && moveXYZ)
        {
            double currentWCS[8] = { 0.0 };
            // =========================================================
             // 🌟 終極修復：絕對不能吃 Actual！改吃 Commanded 理論座標！
             // =========================================================
            nc->CoordSys.GetCommandedWCS(currentWCS);

            for (int i = 0; i < 3; i++) {
                if (!axisProgrammed[i]) {
                    axisProgrammed[i] = true;
                    axisTarget[i] = currentWCS[i];
                }
            }
        }

        if (!nc->CoordSys.CompleteFixedPlanarEndpoint(axisTarget, axisProgrammed))
        {
            AlarmManager::GetInstance().Trigger(AlarmManager::NC_RAPID_ENDPOINT);
            nc->ChangeState(NCState::ALARM);
            return [](NCManager*) { return true; };
        }
        if (requirePlanarBaselineMatch)
            RtPrintf("[ROTATION][SPARSE_XY] g=0 rawXYMask=%u effectiveXYMask=3 beforeSubmit=1\n", rawXYMask);

        if (nc->CoordSys.IsTranslationRunFrozen() && !nc->CoordSys.isAbsoluteMode)
            RtPrintf("[INCREMENTAL][TARGET] g=0 rawMask=%u effectiveMask=%u beforeSubmit=1\n",
                rawXYMask | (axisProgrammed[2] ? 4U : 0U),
                (axisProgrammed[0] ? 1U : 0U) | (axisProgrammed[1] ? 2U : 0U) |
                    (axisProgrammed[2] ? 4U : 0U));

        // =========================================================
        // 🌟 4. 座標轉換 (WCS -> MCS)
        // 旋轉下的 X/Y 已補齊，未指定的其他軸保留原生位置。
        // =========================================================
        double targetMCS[8] = { 0.0 };
        // K.6.2 preview only: commandedMCS remains unchanged until the
        // matching Motion command has been accepted by the ingress queue.
        nc->CoordSys.Preview_WCS_to_MCS(
            axisTarget,
            axisProgrammed,
            targetMCS);




        // =========================================================
        // Software Travel Limit - G00 Target Pre-Check
        //
        // 此時 targetMCS 已經完成所有座標轉換，
        // 所以這裡檢查的是最終 Machine Coordinate。
        //
        // 任一軸 Target 超過 Software Travel Limit：
        //
        // 1. 不送入 MotionCore
        // 2. Trigger OVER_TRAVEL
        // 3. NC 進入 ALARM
        //
        // Travel Limit 1：
        //     travelLimit1Enable && G22
        //
        // Travel Limit 2：
        //     travelLimit2Enable
        //
        // Travel Limit 3：
        //     travelLimit3Enable
        // =========================================================

        for (int i = 0; i < 8; i++)
        {
            if (!axisProgrammed[i])
            {
                continue;
            }

            AxisContext& axis = nc->m_motion.GetAxisContext(i);

            // BASE-PLANE-2 neutral straight geometry has no interior extrema:
            // both endpoints bound the entire selected-axis path. Motion proves
            // this same commanded native start against its sampled pulse basis.
            const bool targetWithinSoftwareLimit = nc->CoordSys.IsTargetWithinSoftwareTravelLimit(axis, targetMCS[i]) &&
                (nc->CoordSys.activePlane == 17 ||
                    nc->CoordSys.IsTargetWithinSoftwareTravelLimit(axis, nc->CoordSys.commandedMCS[i]));

            if (!targetWithinSoftwareLimit)
            {
                AlarmManager::GetInstance().Trigger(nc->CoordSys.GetSoftwareTravelLimitAlarmCode(axis, AlarmManager::PROGRAMMED_OVER_TRAVEL), 0, axis.axisIndex);

                nc->ChangeState(NCState::ALARM);

                return [](NCManager*)
                {
                    return true;
                };
            }
        }

        // =========================================================
        // 🌟 5. 打包派單給 MotionCore
        // =========================================================
        std::vector<int> activeAxes;
        std::vector<double> targetPos;

        for (int i = 0; i < 8; i++)
        {
            if (axisProgrammed[i])
            {
                activeAxes.push_back(i);
                targetPos.push_back(targetMCS[i]); // 這裡拿到的 Y 軸，就會是完美旋轉後的 7.0711 了！
            }
        }


        // =========================================================
        // 🌟 【新增邏輯】讀取 G00 的專屬倍率
        // =========================================================
        double rapidOverrideCandidate =
            nc->GetMotion().G00_overrideRatio;

        // 檢查有沒有下達 F 參數 (例如 G00 X100 F20)
        if (block.has('F'))
        {
            double f_val = block.val('F');
            rapidOverrideCandidate = f_val / 100.0;
        }
        else
        {
            // 💡 實務擴充建議：
            // 如果這行沒有寫 F，就去讀取人機介面上的「G00 旋鈕」變數
            // rapidOverride = nc->GetGlobalRapidOverride(); 
        }

        // 6. 下達移動命令！(底層會自動套用 G00 的快速定位 PID 與速度)

        // A literal immediate G80 can own one rapid/seek compound parent.
        // Declining lookahead leaves the ordinary rapid and next row intact.
        bool g80Handled=false;
        if(nc->TryStartG80ApproachSameThread(block,targetMCS,axisProgrammed,
            rapidOverrideCandidate,g80Handled))return nullptr;
        if(g80Handled)return [](NCManager*){return true;};

        const bool continuousPath =
            block.has('P') && block.val('P') == 1.0;
        const bool readAheadExactStop =
            !continuousPath &&
            nc->ConsumeOrdinaryG00ReadAheadMotionAuthorization();
        const auto entryEpoch = nc->GetMotion().GetCurrentExecutionEpoch();
        const auto entryMappingSequence = nc->GetMotion().MappingAlarmSequenceAtDispatch();
        bool motionAccepted = false;

        if (continuousPath)
        {
            motionAccepted =
                nc->GetMotion().TryG00MoveTransactionalTail(
                    activeAxes,
                    targetPos,
                    BufferMode::BUFFERED,
                    MotionCommandPathMode::CONTINUOUS,
                    rapidOverrideCandidate,
                    nc->CoordSys.commandedMCS);//連續路徑
        }
        else if (readAheadExactStop)
        {
            // NC-0.2K.7.1: controlled ordinary G00 read-ahead keeps the
            // existing execution Epoch and queue ordering, but preserves a
            // command-local exact-stop boundary for this segment.
            motionAccepted =
                nc->GetMotion().TryG00MoveTransactionalTail(
                    activeAxes,
                    targetPos,
                    BufferMode::BUFFERED,
                    MotionCommandPathMode::EXACT_STOP,
                    rapidOverrideCandidate,
                    nc->CoordSys.commandedMCS,
                    nc->GetPathCoreCommandedReceiptWorkspaceSameThread(),
                    requirePlanarBaselineMatch);
        }
        else
        {
            motionAccepted =
                nc->GetMotion().TryG00MoveTransactionalTail(
                    activeAxes,
                    targetPos,
                    BufferMode::ABORTING,
                    MotionCommandPathMode::EXACT_STOP,
                    rapidOverrideCandidate,
                    nc->CoordSys.commandedMCS,
                    nc->GetPathCoreCommandedReceiptWorkspaceSameThread(),
                    requirePlanarBaselineMatch);//不連續
        }

        // K.6.2: an ingress rejection is a failed NC dispatch.  Never let a
        // P1 block return nullptr (or an ordinary block wait for a command
        // that does not exist), because either path could commit the PC past
        // an unaccepted G00.  Queue-full already materializes 3019; all other
        // producer-side integrity rejections are contained by 3021.
        if (!motionAccepted)
        {
            if (!AlarmManager::GetInstance().HasAlarm())
            {
                int axis = -1;
                int alarm = nc->GetMotion().ResolveNewNCMappingAlarm(entryEpoch, entryMappingSequence, axis);
                if (alarm == AlarmManager::MOTION_GROUP_MAPPING_INTEGRITY) alarm = AlarmManager::GROUP_RAPID_COMMIT;
                AlarmManager::GetInstance().Trigger(alarm, 0, axis);
            }

            nc->ChangeState(NCState::ALARM);
            return [](NCManager*) { return true; };
        }

        if (continuousPath || readAheadExactStop)
        {
            // 🔓 解開第二道鎖：
            // 回傳 nullptr 代表「不要等我走完，大腦請立刻去讀下一行！」
            // 這個 G00 包裹會乖乖排在倉庫裡，第二個 G00 也會馬上被送進來排隊。
            return nullptr;
        }



        // 7. 回傳檢查函式，交給 NC 系統去輪詢 (Polling)
        return CheckMotionDone;
    }

} // end namespace
