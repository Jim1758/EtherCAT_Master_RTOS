#pragma once

#include "EDMGapServo.h"
#include "EDMFlushPlan.h"
#include "EDMAxisGainProfiles.h"
#include "EDME5WorkTimer386.h"
#include "EtherCatPdoSafetyStopDebounce.h"
#include <cmath>
#include <cstdint>

namespace EDM20
{
    // Schema 2 intentionally has no mode that authorizes physical output.
    enum class ProcessMode : std::uint32_t { ShadowOnly = 0U };

    // An eighth consecutive invalid exchange belongs to the master safety stop.
    constexpr std::uint32_t MaximumMissedPdoCycles = EtherCatPdoSafetyStopDebounce::ConsecutiveInvalidCycles - 1U;
    constexpr std::uint32_t DefaultMaxMissedPdoCycles = 3U;
    static_assert(DefaultMaxMissedPdoCycles <= MaximumMissedPdoCycles, "EDM receive tolerance exceeds the master limit");

    struct ProcessProfile
    {
        std::uint32_t schemaVersion = 2U;
        std::uint32_t revision = 1U;
        std::uint32_t machineProfileId = 1U;
        ProcessMode mode = ProcessMode::ShadowOnly;
        EDMGapServo::Profile servo{};
        // EDM339: selected only by an admitted orbit machining role. Keeping
        // this separate leaves the ordinary cutting/short-retreat curve intact.
        double orbitScaleMmPerVoltMin = 0.010;
        FlushProfile flush{};
        // EDM386: independent E5 interval qualification; not the E9 servo target.
        EDM386E5::Profile e5WorkTimer{};
        // Qualified short at the exhausted retreat boundary. Zero disables
        // this timeout; older schema-2 files receive the 3 s default.
        std::uint32_t shortRetreatBoundaryTimeoutMs = 3000U;
        std::uint32_t maxMissedPdoCycles = DefaultMaxMissedPdoCycles;
        AxisGainProfiles axisGains{};
        // Distance along the programmed machining axis between P04/P05/P07 layers (mm).
        double vectorAxialLayerStepMm = 0.05;
    };

    inline bool ValidateProcessProfile(const ProcessProfile& profile) noexcept
    {
        return profile.schemaVersion == 2U && profile.revision > 0U &&
            profile.machineProfileId > 0U && profile.mode == ProcessMode::ShadowOnly &&
            profile.servo.revision == profile.revision &&
            EDMGapServo::ValidateProfile(profile.servo) &&
            std::isfinite(profile.orbitScaleMmPerVoltMin) && profile.orbitScaleMmPerVoltMin >= 0.001 &&
            ValidateFlushProfile(profile.flush) && EDM386E5::Valid(profile.e5WorkTimer) &&
            profile.shortRetreatBoundaryTimeoutMs <= 600000U &&
            profile.maxMissedPdoCycles <= MaximumMissedPdoCycles &&
            std::isfinite(profile.vectorAxialLayerStepMm) && profile.vectorAxialLayerStepMm > 0.0 &&
            ValidateAxisGainProfiles(profile.axisGains);
    }
}
