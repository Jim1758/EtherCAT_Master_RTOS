#pragma once
#include "NCMacroProcessValues.h"
#include <vector>
#include <cstdint>
#include <string>
#include <map>
#include <iostream>



// 預設最大呼叫層數
constexpr int MAX_MACRO_DEPTH = 8;
constexpr int MAX_LOCAL_VARS = 100;    // 區域變數 #1~#100
constexpr int MAX_GLOBAL_VARS = 1000;  // 全域變數 @1~@1000
constexpr int MAX_SYS_VARS = 1000;     // 系統變數 $1~$1000

namespace MacroVariableRules
{
    constexpr int G80ResultFirst = 701;
    constexpr int G80ResultLast = 899;
    // TUNE17: result, comparison and live telemetry mirrors are published only through SetSysVar.
    constexpr int TuningResultFirst = 901;
    constexpr int TuningResultLast = 999;
    inline bool IsReadOnlySystemIndex(int index) noexcept
    {
        return NCMacroProcess::IsMapped(index) || (index >= 1 && index <= 4) || (index >= 6 && index <= 8) ||
            index == 11 || index == 14 || index == 16 || index == 17 ||
            (index >= 30 && index <= 37) || (index >= 40 && index <= 49) ||
            (index >= 100 && index <= 107) || (index >= 110 && index <= 117) ||
            (index >= 120 && index <= 127) || (index >= 130 && index <= 138) ||
            (index >= 150 && index <= 153) || (index >= 160 && index <= 166) ||
            (index >= 180 && index <= 187) || (index >= 190 && index <= 197) ||
            (index >= G80ResultFirst && index <= G80ResultLast) ||
            (index >= TuningResultFirst && index <= TuningResultLast);
    }

    inline bool IsValidIndex(char prefix, int index) noexcept
    {
        if (prefix == '#')
        {
            return index >= 1 && index <= MAX_LOCAL_VARS;
        }
        if (prefix == '@')
        {
            return index >= 1 && index <= MAX_GLOBAL_VARS;
        }
        if (prefix == '$')
        {
            return (index >= 1 && index <= MAX_SYS_VARS) || NCMacroProcess::IsMapped(index);
        }
        return false;
    }

    inline bool IsWritableIndex(char prefix, int index) noexcept
    {
        return IsValidIndex(prefix, index) &&
            !(prefix == '$' && IsReadOnlySystemIndex(index));
    }
}

class MacroEngine {
public:
    MacroEngine();
    const double MACRO_NULL = 999999999.0;
    // ==========================================
    // 1. 變數存取 API (支援 #, @, $)
    // ==========================================
    double GetVar(char prefix, int index);
    void SetVar(char prefix, int index, double value);

    // ==========================================
    // 2. 巨集呼叫堆疊管理 (G65 / M98)
    // ==========================================
    bool PushCallStack(); // 進入下一層 (例如進入 G65 P1000)
    bool PopCallStack();  // 退出當前層 (M99 返回)
    std::uint64_t CurrentFrameRevision() const noexcept { return m_frameRevision; }
    bool SetCurrentLocalIfFrame(int depth, std::uint64_t revision, int index, double value) noexcept {
        if (!revision || depth != m_callDepth || revision != m_frameRevision ||
            !MacroVariableRules::IsValidIndex('#', index)) return false;
        m_localStack[m_callDepth][index] = value;
        return true;
    }
    int GetCurrentDepth() const { return m_callDepth; }

    // ==========================================
    // 3. 系統變數綁定 (供 NCManager 更新用)
    // ==========================================
    // 例如：NCManager 每一圈把目前的機械座標寫入 $100~$107
    void SetSysVar(int index, double value) {
        if (MacroVariableRules::IsValidIndex('$', index)) m_sysVars[index] = value;
    }
    void Reset(); // 新增：系統重置時，清空堆疊與區域變數

    // Commit a prepared local reset without allocating or changing @ / $.
    void SwapLocalState(MacroEngine& prepared) noexcept
    {
        AdvanceFrameRevision();
        prepared.AdvanceFrameRevision();
        m_localStack.swap(prepared.m_localStack);
        const int previousDepth = m_callDepth;
        m_callDepth = prepared.m_callDepth;
        prepared.m_callDepth = previousDepth;
    }

    // ==========================================
    // 🌟 新增：提供給 HMI_Bridge 進行全廣播複製的底層記憶體指標
    // ==========================================
    const double* GetGlobalVarsArray() const;
    const double* GetSysVarsArray() const;
    const double* GetLocalVarsArray(int depth) const;


    void InitializeSystemDefaults();//初始化系統 $變數
private:
    // --- 記憶體區塊 ---

    // 區域變數堆疊：二維陣列。第一維是層級(0~8)，第二維是變數(#1~#100)
    std::vector<std::vector<double>> m_localStack;
    std::uint64_t m_frameRevision = 0U;
    void AdvanceFrameRevision() noexcept { if (++m_frameRevision == 0U) ++m_frameRevision; }
    int m_callDepth = 0; // 目前深度 (0 = 主程式)

    // 全域變數 (@1~@1000)
    std::vector<double> m_globalVars;

    // 系統變數 ($)
    std::vector<double> m_sysVars;

    // 定義「空值」(Null/Vacant)。
    // 根據 CNC 規範，未初始化的變數是「空值」，它在加法中視為 0，但在某些運算中有特殊意義。
    // 我們可以用極大值來代表 NULL

};
