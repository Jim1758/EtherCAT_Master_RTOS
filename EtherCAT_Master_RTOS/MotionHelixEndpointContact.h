#pragma once

#include "EDMShortCircuitProtection.h"

#include <cmath>
#include <cstdint>

namespace MotionHelixEndpointContact
{
struct Key
{
    std::uint64_t epoch = 0, segment = 0, owner = 0;
    std::uint64_t configuration = 0, source = 0, revision = 0;

    bool IsValid() const noexcept
    {
        return epoch && segment && owner && configuration && source && revision;
    }

    bool Matches(const Key& other) const noexcept
    {
        return epoch == other.epoch && segment == other.segment && owner == other.owner &&
            configuration == other.configuration && source == other.source && revision == other.revision;
    }
};

// Called only on the RT owner. As soon as all axes reach the terminal
// position, use the ADC sequence known in that pass as a baseline. A later,
// clear ADC sample is required before the next positioning block can start.
class Guard
{
public:
    bool Ready(const Key& key, std::uint64_t tick,
        const EDMShortCircuitProtection::Snapshot& sample, double thresholdV,
        bool atEndpoint) noexcept
    {
        // The detector can still retain a valid clear level while a new low
        // sample is accumulating enter dwell. That sample cannot finish G34.
        if (!atEndpoint || !key.IsValid() || !tick || !sample.valid || sample.shortActive ||
            sample.blocked || !sample.sequence ||
            !std::isfinite(thresholdV) || thresholdV < 0.0 ||
            !std::isfinite(sample.voltageV) || sample.voltageV <= thresholdV)
        {
            Reset();
            return false;
        }

        if (!key_.Matches(key))
        {
            key_ = key;
            endpointTick_ = lastTick_ = tick;
            endpointSequence_ = lastSequence_ = sample.sequence;
            return false;
        }
        if (tick < lastTick_ || sample.sequence < lastSequence_ ||
            (tick == lastTick_ && sample.sequence != lastSequence_))
            return false;

        lastTick_ = tick;
        lastSequence_ = sample.sequence;
        return tick > endpointTick_ && sample.sequence > endpointSequence_;
    }

    void Reset() noexcept { *this = Guard{}; }

private:
    Key key_{};
    std::uint64_t endpointTick_ = 0, endpointSequence_ = 0;
    std::uint64_t lastTick_ = 0, lastSequence_ = 0;
};
}
