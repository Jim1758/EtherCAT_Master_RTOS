#pragma once

#include "G213Types.h"
#include "G80Cycle.h"
#include <algorithm>
#include <cmath>

namespace G213
{
inline constexpr std::uint64_t HeartbeatTicks() noexcept { return 400U; }

inline bool Positive(double value) noexcept { return std::isfinite(value) && value > 0.0; }

inline bool ValidOptions(const Options& options) noexcept
{
    return options.enabled && options.axis < 3U && (options.sign == -1 || options.sign == 1) &&
        (options.axisMask & ~7U) == 0U && (options.axisMask == 0U || (options.axisMask & (1U << options.axis)) != 0U) &&
        Positive(options.seekSpeed) && Positive(options.jogSpeed) && Positive(options.mpgStepLimit) &&
        Positive(options.seekDistance) && Positive(options.followDistance) && Positive(options.retreatDistance) &&
        std::isfinite(options.shortV) && options.shortV >= 0.0 &&
        std::isfinite(options.engageMinV) && options.engageMinV > options.shortV &&
        std::isfinite(options.engageMaxV) && options.engageMaxV > options.engageMinV &&
        Positive(options.targetV) && Positive(options.stableBandV) &&
        options.targetV - options.stableBandV >= options.engageMinV &&
        options.targetV + options.stableBandV <= options.engageMaxV &&
        Positive(options.positiveGain) && Positive(options.negativeGain) &&
        options.engageSamples != 0U && options.engageSamples <= G80::MaximumStableSamples &&
        options.stableSamples != 0U && options.stableSamples <= G80::MaximumStableSamples &&
        options.voltageFilterTicks <= G80::MaximumStableSamples &&
        options.powerWaitTicks != 0U && options.seekTicks != 0U && options.lossTicks != 0U &&
        options.totalTicks >= options.powerWaitTicks && options.totalTicks >= options.seekTicks &&
        options.totalTicks >= options.lossTicks;
}

inline double OpenVoltage(const Options& options) noexcept
{
    return options.engageMaxV + (std::max)(1.0, options.stableBandV);
}

class Cycle
{
public:
    bool Begin(const G80::Request& request, const Options& options, const G80::Input& input) noexcept
    {
        if (output_.active) return false;
        Reset();
        options_ = options;
        request_ = request;
        output_.commandMCS = request.startMCS;
        feedback_.session = request.session;
        status_.tick = feedback_.tick = input.tick;
        if (!ValidOptions(options) || options.axisMask == 0U || !request.session || request.inputSource > 1U ||
            !input.tick || !input.sourceSequence || !input.pdoValid || !input.sourceValid ||
            !std::isfinite(input.voltageV) || input.cancel || input.hold ||
            !Positive(request.config.settleWindowMm) || !InTravel(input.actualMCS) || !InTravel(request.startMCS)) {
            Abort(input, G80::Fault::InvalidRequest);
            return false;
        }
        for (unsigned axis = 0; axis < 3U; ++axis) {
            if ((options.axisMask & (1U << axis)) == 0U) continue;
            if (!Positive(request.velocityCapsNative[axis]) || !Positive(request.accelerationCapsNative[axis]) ||
                !Positive(request.decelerationCapsNative[axis])) {
                Abort(input, G80::Fault::InvalidRequest);
                return false;
            }
        }
        const double endpoint = request.startMCS[options.axis] + options.sign * options.seekDistance;
        if (!CoordinateAllowed(options.axis, endpoint)) {
            Abort(input, G80::Fault::TravelLimit);
            return false;
        }
        initialTick_ = stageTick_ = input.tick;
        lastSequence_ = input.sourceSequence;
        lastNowUs_ = input.nowUs;
        output_.active = true;
        Enter(Stage::WaitingPermit, G80::Phase::InitialRelease, input.tick);
        return true;
    }

    G80::Output Step(const G80::Input& input, const Intent& intent) noexcept
    {
        if (!output_.active && !output_.complete) return output_;
        if (input.cancel || input.hold) return Abort(input);
        if (!input.pdoValid) return Abort(input, G80::Fault::PdoLost);
        if (!input.sourceValid || !std::isfinite(input.voltageV)) return Abort(input, G80::Fault::SourceLost);
        if (input.tick <= status_.tick || input.nowUs < lastNowUs_) return Abort(input, G80::Fault::NonMonotonicTick);
        if (input.sourceSequence <= lastSequence_) return Abort(input, G80::Fault::SourceSequenceRegression);
        if (!InTravel(input.actualMCS)) return Abort(input, G80::Fault::TravelLimit);
        if (input.tick - initialTick_ >= options_.totalTicks) return Abort(input, G80::Fault::CycleTimeout);
        status_.tick = feedback_.tick = input.tick;
        lastSequence_ = input.sourceSequence;
        lastNowUs_ = input.nowUs;
        status_.stable = status_.canSetOrigin = false;
        status_.stableMCS = {};

        const bool simulation = request_.inputSource == 1U;
        const bool current = intent.session == request_.session && intent.sequence && intent.tick &&
            intent.tick <= input.tick && input.tick - intent.tick <= HeartbeatTicks() && intent.sequence >= lastIntent_;
        const bool newIntent = current && intent.sequence > lastIntent_;
        if (newIntent) lastIntent_ = intent.sequence;

        // The shared motion lane still waits for a zero-output receipt and
        // physical settling after completion. Keep proving the OFF and
        // ownership gates until that lane retires the session.
        if (output_.complete) {
            if (!current || !intent.permit || (!simulation && (intent.powerOn || !intent.powerOff)))
                return Abort(input, G80::Fault::SourceLost);
            return output_;
        }

        if (status_.stage == Stage::WaitingPermit) {
            if (input.tick - stageTick_ >= options_.powerWaitTicks) return Abort(input, G80::Fault::CycleTimeout);
            if (!current || !intent.permit) return output_;
            if (!simulation && (intent.powerOn || !intent.powerOff)) return output_;
            if (intent.finish) { Finish(input); return output_; }
            Enter(simulation ? Stage::Approach : Stage::WaitingPower,
                simulation ? G80::Phase::SlowSeek : G80::Phase::InitialRelease, input.tick);
            status_.requestPower = !simulation;
            return output_;
        }
        if (!current || !intent.permit || (!simulation && intent.powerOn && intent.powerOff))
            return Abort(input, G80::Fault::SourceLost);

        if (status_.stage == Stage::WaitingPower) {
            if (intent.finish) StartPowerOff(input.tick);
            else if (intent.powerOn) Enter(Stage::Approach, G80::Phase::SlowSeek, input.tick);
            else if (input.tick - stageTick_ >= options_.powerWaitTicks) return Abort(input, G80::Fault::CycleTimeout);
        }
        if (status_.stage == Stage::Approach || status_.stage == Stage::Gap) {
            if (!simulation && (!intent.powerOn || intent.powerOff)) return Abort(input, G80::Fault::SourceLost);
            if (input.voltageV <= options_.shortV) return Abort(input, G80::Fault::ApproachContact);
            if (!voltageInitialized_) {
                status_.filteredV=input.voltageV;
                voltageInitialized_=true;
            } else {
                const double alpha=1.0/(1.0+static_cast<double>(options_.voltageFilterTicks));
                status_.filteredV+=alpha*(input.voltageV-status_.filteredV);
            }
            if (intent.finish) StartPowerOff(input.tick);
        }
        if (status_.stage == Stage::Approach) return Approach(input);
        if (status_.stage == Stage::Gap) return Follow(input, intent, newIntent);
        if (status_.stage == Stage::PowerOff) return VerifyPowerOff(input, simulation || (intent.powerOff && !intent.powerOn));
        if (status_.stage == Stage::Retreat) {
            if (!simulation && (!intent.powerOff || intent.powerOn)) return Abort(input, G80::Fault::SourceLost);
            return Retreat(input);
        }
        return output_;
    }

    G80::Output Abort(const G80::Input& input, G80::Fault fault = G80::Fault::Cancelled) noexcept
    {
        Enter(Stage::Fault, G80::Phase::Fault, input.tick);
        status_.tick = feedback_.tick = input.tick;
        status_.requestPower = status_.stable = status_.canSetOrigin = false;
        status_.stableMCS = {};
        feedback_.fault = fault;
        feedback_.held = input.hold;
        output_.velocityNative = {};
        output_.active = output_.complete = false;
        output_.stopped = output_.faulted = output_.emergencyStopRequired = true;
        return output_;
    }

    double SimulationVoltage(const Point& actual) const noexcept
    {
        if (status_.stage != Stage::Approach && status_.stage != Stage::Gap) return OpenVoltage(options_);
        const double position = options_.sign * (actual[options_.axis] - request_.startMCS[options_.axis]);
        const double surface = 0.5 * options_.seekDistance;
        if (status_.stage == Stage::Approach) return position >= surface ? options_.targetV : OpenVoltage(options_);
        const double slope = (options_.engageMaxV - options_.engageMinV) / options_.followDistance;
        return options_.targetV + slope * (surface - position);
    }

    const G80::Output& Command() const noexcept { return output_; }
    const G80::Feedback& Current() const noexcept { return feedback_; }
    const Status& Spark() const noexcept { return status_; }
    void Reset() noexcept { *this = Cycle{}; }

private:
    void Enter(Stage stage, G80::Phase phase, std::uint64_t tick) noexcept
    {
        status_.stage = stage;
        feedback_.phase = phase;
        stageTick_ = tick;
    }

    bool CoordinateAllowed(unsigned axis, double value) const noexcept
    {
        if (!std::isfinite(value)) return false;
        if ((request_.travelMask & (1U << axis)) == 0U) return true;
        return std::isfinite(request_.travelMin[axis]) && std::isfinite(request_.travelMax[axis]) &&
            value >= request_.travelMin[axis] && value <= request_.travelMax[axis];
    }

    bool InTravel(const Point& position) const noexcept
    {
        for (unsigned axis = 0U; axis < position.size(); ++axis)
            if (!CoordinateAllowed(axis, position[axis])) return false;
        return true;
    }

    bool Stopped() const noexcept
    {
        for (double speed : output_.velocityNative) if (speed != 0.0) return false;
        return true;
    }

    bool SettledAt(const G80::Input& input, unsigned axis) const noexcept
    {
        return std::fabs(input.actualMCS[axis] - output_.commandMCS[axis]) <= request_.config.settleWindowMm;
    }

    // Compute the signed speed toward a finite endpoint, allowing one full
    // 250 us braking sample before the continuous stopping distance.
    double TargetSpeed(unsigned axis, double remaining, double cap) const noexcept
    {
        const double dec = request_.decelerationCapsNative[axis];
        const double reserve = dec * G80::SampleSeconds;
        const double allowed = std::sqrt(reserve * reserve + 2.0 * dec * std::fabs(remaining)) - reserve;
        return std::copysign((std::min)(cap, allowed), remaining);
    }

    bool Move(unsigned axis, double requested, double lower, double upper) noexcept
    {
        if ((request_.travelMask & (1U << axis)) != 0U) {
            lower = (std::max)(lower, request_.travelMin[axis]);
            upper = (std::min)(upper, request_.travelMax[axis]);
        }
        const double from = output_.commandMCS[axis];
        if (!std::isfinite(requested) || lower > upper || from < lower || from > upper) return false;
        const double cap = request_.velocityCapsNative[axis];
        const double target = requested == 0.0 ? 0.0 :
            TargetSpeed(axis, requested > 0.0 ? upper - from : lower - from, (std::min)(cap, std::fabs(requested)));
        const double previous = output_.velocityNative[axis];
        const double directionTarget = previous * target < 0.0 ? 0.0 : target;
        const double rate = std::fabs(directionTarget) > std::fabs(previous) ?
            request_.accelerationCapsNative[axis] : request_.decelerationCapsNative[axis];
        const double step = rate * G80::SampleSeconds;
        const double speed = previous < directionTarget ? (std::min)(previous + step, directionTarget) :
            (std::max)(previous - step, directionTarget);
        const double next = (std::max)(lower, (std::min)(upper, from + speed * G80::SampleSeconds));
        if (!CoordinateAllowed(axis, next) || !std::isfinite(speed)) return false;
        output_.commandMCS[axis] = next;
        output_.velocityNative[axis] = next == from ? 0.0 : (next - from) / G80::SampleSeconds;
        output_.stopped = Stopped();
        return true;
    }

    G80::Output Approach(const G80::Input& input) noexcept
    {
        const unsigned axis = options_.axis;
        const double start = request_.startMCS[axis];
        const double endpoint = start + options_.sign * options_.seekDistance;
        if (input.tick - stageTick_ >= options_.seekTicks) return Abort(input, G80::Fault::CycleTimeout);
        const double actualProgress = options_.sign * (input.actualMCS[axis] - start);
        if (actualProgress > options_.seekDistance + request_.config.settleWindowMm)
            return Abort(input, G80::Fault::SearchDistanceExceeded);
        const bool engaged = status_.filteredV >= options_.engageMinV && status_.filteredV <= options_.engageMaxV;
        const bool rawInBand = input.voltageV >= options_.engageMinV && input.voltageV <= options_.engageMaxV;
        if (engaged) {
            if (engageCount_ == 0U) firstEngage_ = input.actualMCS;
            if (engageCount_ < options_.engageSamples) ++engageCount_;
        } else engageCount_ = 0U;
        if (engageCount_ >= options_.engageSamples) {
            feedback_.contact = true;
            feedback_.lastContactMCS = firstEngage_;
            followAnchor_ = output_.commandMCS[axis];
            Enter(Stage::Gap, G80::Phase::ContactSettle, input.tick);
        } else if (!engaged && options_.sign * (endpoint - output_.commandMCS[axis]) <=
            (std::min)(request_.config.settleWindowMm, options_.seekDistance * 0.01) && output_.stopped) {
            return Abort(input, G80::Fault::SearchDistanceExceeded);
        }
        if (!Move(axis, engaged || rawInBand ? 0.0 : options_.sign * options_.seekSpeed,
            (std::min)(start, endpoint), (std::max)(start, endpoint))) return Abort(input, G80::Fault::TravelLimit);
        return output_;
    }

    bool Neutral(const Intent& intent, bool newIntent) const noexcept
    {
        if (!intent.manualNeutral) return false;
        for (unsigned axis = 0; axis < intent.jog.size(); ++axis)
            if (intent.jog[axis] != 0.0 || (newIntent && intent.mpg[axis] != 0.0)) return false;
        return true;
    }

    G80::Output Follow(const G80::Input& input, const Intent& intent, bool newIntent) noexcept
    {
        const unsigned axis = options_.axis;
        const double error = status_.filteredV - options_.targetV;
        if (std::fabs(error) <= options_.stableBandV) {
            if (stableCount_ < options_.stableSamples) ++stableCount_;
        } else {
            stableCount_ = 0U;
            manualArmed_ = false;
        }
        if (!intent.manualValid) manualArmed_ = false;
        status_.stable = stableCount_ >= options_.stableSamples;
        const bool validGap = status_.filteredV >= options_.engageMinV && status_.filteredV <= options_.engageMaxV;
        if (validGap) lossCount_ = 0U;
        else if (++lossCount_ >= options_.lossTicks) return Abort(input, G80::Fault::SearchDistanceExceeded);
        if (status_.stable && intent.manualValid && Neutral(intent, newIntent)) manualArmed_ = true;

        const double lower = followAnchor_ - options_.followDistance;
        const double upper = followAnchor_ + options_.followDistance;
        if (input.actualMCS[axis] < lower - request_.config.settleWindowMm ||
            input.actualMCS[axis] > upper + request_.config.settleWindowMm)
            return Abort(input, G80::Fault::SearchDistanceExceeded);
        const double seekLimit = (std::min)(options_.seekSpeed, request_.velocityCapsNative[axis]);
        const double gain = error >= 0.0 ? options_.positiveGain : options_.negativeGain;
        const double boundedError = std::copysign((std::min)(std::fabs(error), seekLimit / gain), error);
        const double follow = std::fabs(error) <= options_.stableBandV * 0.25 ? 0.0 : options_.sign * boundedError * gain;
        if (!Move(axis, follow, lower, upper)) return Abort(input, G80::Fault::TravelLimit);

        bool handStopped = true;
        for (unsigned i = 0U; i < 3U; ++i) {
            if (i == axis || (options_.axisMask & (1U << i)) == 0U) continue;
            const double handLower = request_.startMCS[i] - options_.seekDistance;
            const double handUpper = request_.startMCS[i] + options_.seekDistance;
            const double from = output_.commandMCS[i];
            double hand = 0.0;
            if (status_.stable && manualArmed_) {
                const double jog = intent.jog[i];
                const double increment = newIntent ? intent.mpg[i] : 0.0;
                if (!std::isfinite(jog) || !std::isfinite(increment) || std::fabs(increment) > options_.mpgStepLimit)
                    return Abort(input, G80::Fault::InvalidRequest);
                if (jog != 0.0) {
                    hand = std::copysign((std::min)(std::fabs(jog), options_.jogSpeed), jog);
                    mpgPending_[i] = false;
                } else {
                    if (increment != 0.0) {
                        mpgTarget_[i] = (mpgPending_[i] ? mpgTarget_[i] : from) + increment;
                        if (mpgTarget_[i] < handLower || mpgTarget_[i] > handUpper || !CoordinateAllowed(i, mpgTarget_[i]))
                            return Abort(input, G80::Fault::TravelLimit);
                        mpgPending_[i] = true;
                    }
                    if (mpgPending_[i]) {
                        const double remaining = mpgTarget_[i] - from;
                        if (std::fabs(remaining) <= 1.0e-9 && output_.velocityNative[i] == 0.0) mpgPending_[i] = false;
                        else hand = TargetSpeed(i, remaining, options_.jogSpeed);
                    }
                }
            } else mpgPending_[i] = false;
            if (!Move(i, hand, handLower, handUpper)) return Abort(input, G80::Fault::TravelLimit);
            handStopped = handStopped && !mpgPending_[i] && output_.velocityNative[i] == 0.0 && SettledAt(input, i);
        }
        status_.canSetOrigin = status_.stable && handStopped && SettledAt(input, axis) &&
            output_.velocityNative[axis] == 0.0 && Neutral(intent, newIntent);
        if (status_.canSetOrigin) status_.stableMCS = input.actualMCS;
        return output_;
    }

    void StartPowerOff(std::uint64_t tick) noexcept
    {
        status_.requestPower = false;
        retreatRequested_ = feedback_.contact || output_.commandMCS[options_.axis] != request_.startMCS[options_.axis];
        powerOffFrom_ = status_.stage;
        Enter(Stage::PowerOff, G80::Phase::ContactBrake, tick);
    }

    G80::Output VerifyPowerOff(const G80::Input& input, bool poweredOff) noexcept
    {
        if (input.tick - stageTick_ >= options_.powerWaitTicks) return Abort(input, G80::Fault::ReleaseTimeout);
        bool settled = true;
        for (unsigned axis = 0U; axis < 3U; ++axis) {
            if ((options_.axisMask & (1U << axis)) == 0U) continue;
            const double start = request_.startMCS[axis];
            double lower = start - options_.seekDistance, upper = start + options_.seekDistance;
            if (axis == options_.axis) {
                if (powerOffFrom_ == Stage::Gap) {
                    lower = followAnchor_ - options_.followDistance;
                    upper = followAnchor_ + options_.followDistance;
                } else if (options_.sign > 0) lower = start;
                else upper = start;
            }
            if (!Move(axis, 0.0, lower, upper)) return Abort(input, G80::Fault::TravelLimit);
            settled = settled && SettledAt(input, axis);
        }
        if (poweredOff && output_.stopped && settled) {
            if (!retreatRequested_) {
                Finish(input);
                return output_;
            }
            retreatFrom_ = output_.commandMCS[options_.axis];
            retreatTo_ = retreatFrom_ - options_.sign * options_.retreatDistance;
            if (!CoordinateAllowed(options_.axis, retreatTo_)) return Abort(input, G80::Fault::TravelLimit);
            Enter(Stage::Retreat, G80::Phase::Retreat, input.tick);
        }
        return output_;
    }

    G80::Output Retreat(const G80::Input& input) noexcept
    {
        const unsigned axis = options_.axis;
        if (!Move(axis, -options_.sign * options_.seekSpeed, (std::min)(retreatFrom_, retreatTo_),
            (std::max)(retreatFrom_, retreatTo_))) return Abort(input, G80::Fault::TravelLimit);
        if (std::fabs(output_.commandMCS[axis] - retreatTo_) <= 1.0e-9 && output_.stopped && SettledAt(input, axis)) Finish(input);
        return output_;
    }

    void Finish(const G80::Input& input) noexcept
    {
        Enter(Stage::Complete, G80::Phase::Complete, input.tick);
        output_.active = false;
        output_.complete = true;
    }

    Options options_{};
    G80::Request request_{};
    Status status_{};
    G80::Output output_{};
    G80::Feedback feedback_{};
    Point firstEngage_{}, mpgTarget_{};
    std::array<bool, 3U> mpgPending_{};
    std::uint64_t initialTick_ = 0U, stageTick_ = 0U, lastSequence_ = 0U, lastNowUs_ = 0U, lastIntent_ = 0U;
    unsigned engageCount_ = 0U, stableCount_ = 0U, lossCount_ = 0U;
    double followAnchor_ = 0.0, retreatFrom_ = 0.0, retreatTo_ = 0.0;
    Stage powerOffFrom_ = Stage::Idle;
    bool manualArmed_ = false, retreatRequested_ = false, voltageInitialized_ = false;
};
}
