#include "EtherCatMaster.h"
#include "EtherCatMaster_DC_Internal.h"
#include "GlobalConfig.h"
#include <windows.h>
#include <rtapi.h>
#include <rtssapi.h>
#include <stdio.h>





//PLC 中斷作業----------------------------------------------------------
void RTAPI GlobalTimerHandler_PLC(void* nContext)
{
    CoreTimerCallbackContext* timerContext =
        static_cast<CoreTimerCallbackContext*>(nContext);
    if (timerContext == nullptr) return;
    CoreTimerCallbackScope callbackScope(timerContext->Gate);
    if (!callbackScope) return;
    EtherCatMaster* pMaster = static_cast<EtherCatMaster*>(timerContext->Owner);

    if (pMaster == nullptr)
    {
        return;
    }


    // =========================================================
    // PLC Cycle
    //
    // 注意：
    //
    // PLC Handler 不直接碰 EtherCAT IO Map。
    //
    // EtherCAT Physical I/O：
    // 由 250us PDO Handler 統一管理。
    //
    // PLC Handler：
    // 只負責 Shadow Buffer <-> PLC Logic。
    // =========================================================


    // =========================================================
    // 1. Shadow Input -> PLC Virtual I/O
    // =========================================================

    // Input transfer is part of the PLC-owned scan and its NC snapshot.


    // =========================================================
    // 2. PLC Logic
    // =========================================================

    if (g_PLC != nullptr)
    {
        g_PLC->RunHardwareScan(1,pMaster->m_Plc);
    }


    // =========================================================
    // 3. PLC Virtual Output -> Shadow Output
    //
    // 注意：
    //
    // 這裡只更新 Shadow Output。
    //
    // 不要在 PLC Handler FlushOutputs。
    //
    // 下一次 PDO 250us Cycle 開始時，
    // PDO Handler 會統一 FlushOutputs。
    // =========================================================

    // Output staging is completed inside RunHardwareScan under the scan lock.


    pMaster->tickCount_PLC++;

    //跑馬燈測試----------------------------------------


    if (pMaster->tickCount_PLC % 30 == 0)//50
    {
       // pMaster->m_Plc.Update_Debug();
    }
}

