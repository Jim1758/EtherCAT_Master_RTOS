#pragma once
#include "AlarmManager.h"
#include "MotionG76OrbitReceipt.h"

inline int G76GeometryGateAlarm(MotionG76AdmissionGate gate, int fallback) noexcept
{
    switch (gate) {
    case MotionG76AdmissionGate::PLAN_INPUT: return AlarmManager::GROUP_ORBIT_GATE_PLAN_INPUT;
    case MotionG76AdmissionGate::AXIS_MAPPING: return AlarmManager::GROUP_ORBIT_GATE_AXIS_MAPPING;
    case MotionG76AdmissionGate::AXIS_SCALE: return AlarmManager::GROUP_ORBIT_GATE_AXIS_SCALE;
    case MotionG76AdmissionGate::AXIS_DYNAMICS: return AlarmManager::GROUP_ORBIT_GATE_AXIS_DYNAMICS;
    case MotionG76AdmissionGate::TRAVEL_CONFIG: return AlarmManager::GROUP_ORBIT_GATE_TRAVEL_CONFIG;
    case MotionG76AdmissionGate::TRAVEL_START: return AlarmManager::GROUP_ORBIT_GATE_TRAVEL_START;
    case MotionG76AdmissionGate::TRAVEL_ENDPOINT: return AlarmManager::GROUP_ORBIT_GATE_TRAVEL_ENDPOINT;
    case MotionG76AdmissionGate::POINT_CONVERSION: return AlarmManager::GROUP_ORBIT_GATE_POINT_CONVERSION;
    case MotionG76AdmissionGate::POINT_DYNAMICS: return AlarmManager::GROUP_ORBIT_GATE_POINT_DYNAMICS;
    case MotionG76AdmissionGate::LINE_STAGE: return AlarmManager::GROUP_ORBIT_GATE_LINE_STAGE;
    default: return fallback;
    }
}

inline int G76ReceiptIntegrityAlarm(bool callSucceeded, bool commandAccepted,
                                    MotionG76AdmissionGate gate, int fallback) noexcept
{
    if (!callSucceeded && commandAccepted) {
        if (gate == MotionG76AdmissionGate::CAPTURE_BIND) return AlarmManager::GROUP_POST_ACCEPT_CAPTURE;
        if (gate == MotionG76AdmissionGate::POST_ACCEPT_TUPLE) return AlarmManager::GROUP_POST_COMMIT_STALE;
    }
    return !callSucceeded && !commandAccepted ? G76GeometryGateAlarm(gate, fallback) : fallback;
}
