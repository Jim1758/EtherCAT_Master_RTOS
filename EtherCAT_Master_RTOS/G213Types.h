#pragma once

#include <array>
#include <cstdint>

namespace G213
{
using Point = std::array<double, 6U>;

struct Options
{
    bool enabled = false;
    unsigned axis = 0U;
    std::uint32_t axisMask = 0U; // Resolved from installed XYZ before the RT request is published.
    int sign = 0;
    // Native mm, mm/s, volts, and mm/s per volt. Durations use 250 us ticks.
    double seekSpeed = 0.0, jogSpeed = 0.0, mpgStepLimit = 0.0;
    double seekDistance = 0.0, followDistance = 0.0, retreatDistance = 0.0;
    double targetV = 0.0, engageMinV = 0.0, engageMaxV = 0.0, stableBandV = 0.0, shortV = 0.0;
    double positiveGain = 0.0, negativeGain = 0.0;
    unsigned engageSamples = 0U, stableSamples = 0U, powerWaitTicks = 0U;
    unsigned seekTicks = 0U, lossTicks = 0U, totalTicks = 0U;
    unsigned voltageFilterTicks = 0U;
};

struct Intent
{
    std::uint64_t session = 0U, tick = 0U, sequence = 0U;
    bool permit = false, powerOn = false, powerOff = false, finish = false;
    bool manualValid = false, manualNeutral = false;
    Point jog{}, mpg{}; // Native velocities and one-shot increments.
};

enum class Stage : std::uint32_t { Idle, WaitingPermit, WaitingPower, Approach, Gap, PowerOff, Retreat, Complete, Fault };

struct Status
{
    Stage stage = Stage::Idle;
    bool requestPower = false, stable = false, canSetOrigin = false;
    Point stableMCS{};
    double filteredV = 0.0;
    std::uint64_t tick = 0U;
};

using Feedback = Status;
}
