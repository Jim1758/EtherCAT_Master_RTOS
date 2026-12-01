#pragma once
#include "AlarmManager.h"
#include "CoordinateManager.h"
#include "NC_Types.h"
#include <cmath>

// These diagnostics are consulted only on an already rejected program block.
namespace NCProgramControlAlarm
{
inline int ToolLength(int g,const NCBlock& b,int fallback) noexcept
{
    if(g!=49&&!b.has('H'))return AlarmManager::NCP_H_REQUIRED;
    const double h=b.val('H');
    if(b.has('H')&&(!std::isfinite(h)||h<0.0||h>100.0||std::floor(h)!=h))return AlarmManager::NCP_H_RANGE;
    if(g==49&&b.has('H')&&h!=0.0)return AlarmManager::NCP_H_CANCEL;
    return fallback;
}
inline int Work(int g,const NCBlock& b,int fallback) noexcept
{
    if(g==168&&!b.has('W'))return AlarmManager::NCP_W_REQUIRED;
    if(g==169&&b.has('W')&&b.val('W')!=0.0)return AlarmManager::NCP_W_CANCEL;
    const double w=b.val('W');
    if(g==168&&(!std::isfinite(w)||w<1.0||w>100.0||std::floor(w)!=w))return AlarmManager::NCP_W_RANGE;
    return fallback;
}
inline int Cutter(int g,const NCBlock& b) noexcept
{
    if(g==40&&b.has('D'))return AlarmManager::NCP_D_CANCEL;
    if(g==41||g==42){
        if(!b.has('D'))return AlarmManager::NCP_D_REQUIRED;
        const double d=b.val('D');
        if(!std::isfinite(d)||d<1.0||d>100.0||std::floor(d)!=d)return AlarmManager::NCP_D_RANGE;
    }
    return AlarmManager::NCP_D_SELECT;
}
inline bool TableRow(const NCBlock& b,std::size_t size) noexcept
{
    const double p=b.val('P');
    return std::isfinite(p)&&p>=1.0&&p<=100.0&&p<=static_cast<double>(size)&&std::floor(p)==p;
}
inline int RadiusTable(const NCBlock& b,const CoordinateManager& c) noexcept
{
    if(b.val('L')!=12.0)return AlarmManager::NCP_R_TABLE_MODE;
    if(!b.has('P')||!b.has('R'))return AlarmManager::NCP_R_TABLE_FIELDS;
    if(c.toolRadiusMode!=40)return AlarmManager::NCP_R_TABLE_ACTIVE;
    if(c.IsTranslationRunFrozen())return AlarmManager::NCP_R_TABLE_FROZEN;
    if(!TableRow(b,c.m_ToolRadius.size()))return AlarmManager::NCP_R_TABLE_ROW;
    const double r=c.ToInternalUnit(b.val('R'),false);
    if(!std::isfinite(r)||r<0.0)return AlarmManager::NCP_R_TABLE_VALUE;
    return AlarmManager::NCP_R_TABLE_SHAPE;
}
inline int ToolTable(const NCBlock& b,const CoordinateManager& c) noexcept
{
    if(!b.has('P'))return AlarmManager::NCP_TOOL_TABLE_P;
    if(c.IsTranslationRunFrozen())return AlarmManager::NCP_TOOL_TABLE_FROZEN;
    if(!TableRow(b,c.m_ToolOffset.size()))return AlarmManager::NCP_TOOL_TABLE_ROW;
    return AlarmManager::NCP_TOOL_TABLE_INPUT;
}
inline int WorkTable(const NCBlock& b,const CoordinateManager& c) noexcept
{
    if(!b.has('P'))return AlarmManager::NCP_WORK_TABLE_P;
    if(!TableRow(b,c.m_WorkOffset.size()))return AlarmManager::NCP_WORK_TABLE_ROW;
    return AlarmManager::NCP_WORK_TABLE_INPUT;
}
inline int Affine(int g,const NCBlock& b,bool bound) noexcept
{
    if(g==50)return AlarmManager::NCP_SCALE_CANCEL;
    if(g==150)return AlarmManager::NCP_MIRROR_CANCEL;
    if(g==151)return !b.has('X')&&!b.has('Y')&&!b.has('Z')?AlarmManager::NCP_MIRROR_AXES:AlarmManager::NCP_MIRROR_SHAPE;
    if(g!=51)return AlarmManager::NCP_AFFINE_SCOPE;
    if(b.has('P')&&(!std::isfinite(b.val('P'))||b.val('P')<=0.0))return AlarmManager::NCP_SCALE_FACTOR;
    if(bound&&(!b.has('P')||!b.has('X')||!b.has('Y')||!b.has('Z')))return AlarmManager::NCP_SCALE_PIVOT;
    return AlarmManager::NCP_SCALE_SHAPE;
}
inline int Rotation(const NCBlock& b,bool selects68) noexcept
{
    if(selects68&&!b.has('R'))return AlarmManager::NCP_ROT_ANGLE_MISSING;
    if(selects68&&!std::isfinite(b.val('R')))return AlarmManager::NCP_ROT_ANGLE_INVALID;
    return AlarmManager::NCP_ROT_SHAPE;
}
}
