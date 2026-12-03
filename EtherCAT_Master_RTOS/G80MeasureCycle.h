#pragma once

#include "G80GrooveCycle.h"
#include "G80MeasureGeometry.h"
#include "G80MeasureReference.h"
#include "G80MeasureTypes.h"
#include "G80TwoHolePlan.h"
#include "G80HeightPlan.h"
#include "G80ElectrodeRemeasure.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace G80Measure
{
// One motion lease owns the entire measurement. Intermediate child results
// stay private, including when a later move pauses, faults, or is cancelled.
class Cycle
{
public:
    bool Begin(const G80::Request& request, const NCTranslationSnapshot& frame,
        const G80::Input& input) noexcept
    {
        if (Command().active) return false;
        result_ = {};
        enabled_ = Enabled(request.measure.kind);
        if (!enabled_) return ordinary_.Begin(request, frame, input);

        request_ = request;
        frame_ = frame;
        aggregate_ = {};
        feedback_ = {};
        output_ = {};
        output_.commandMCS = request.startMCS;
        feedback_.session = request.session;
        feedback_.tick = input.tick;
        feedback_.targetCount = request.config.slowTouches;
        hitCount_ = legIndex_ = planIndex_ = 0U;
        lastTick_ = input.tick;
        lastSequence_ = input.sourceSequence;
        lastTime_ = input.nowUs;
        if (input.cancel) return Fault(G80::Fault::Cancelled);
        if (!request.session || request.groove.enabled || request.positioningOnly || request.hasApproach ||
            !request.measure.axisMask || (request.measure.axisMask & ~0x0FU) != 0U ||
            !std::isfinite(request.measure.tool.slowAllowance) || request.measure.tool.slowAllowance <= 0.0 ||
            !InTravel(request.startMCS) || !InTravel(input.actualMCS)) return Fault(G80::Fault::InvalidRequest);
        if (!MakePlan(CurrentPlan()) || !CurrentPlan().count) return Fault(planFault_);
        return StartNext(input);
    }

    G80::Output Step(const G80::Input& input) noexcept
    {
        if (!enabled_) return ordinary_.Step(input);
        // The caller still needs a physical send/settle receipt. Until then
        // keep verifying fresh, released input even after the final move.
        if (output_.complete) {
            feedback_.tick = input.tick;
            feedback_.held = input.hold;
            const auto fault = CheckInput(input);
            if (fault != G80::Fault::None) Fault(fault, true);
            else if (input.cancel) Fault(G80::Fault::Cancelled);
            else if (!InTravel(input.actualMCS)) Fault(G80::Fault::TravelLimit, true);
            else if (input.voltageV < request_.config.contactVoltageV) Fault(G80::Fault::ApproachContact);
            else result_.parkMCS = input.actualMCS;
            RememberInput(input);
            return output_;
        }
        if (!output_.active) return output_;

        output_ = child_.Step(input);
        feedback_ = child_.Current();
        HidePrivateStatistics();
        RememberInput(input);
        if (output_.faulted || feedback_.fault != G80::Fault::None || !output_.complete) return output_;
        if (input.cancel || input.hold || !output_.stopped) {
            Fault(input.cancel ? G80::Fault::Cancelled : G80::Fault::InvalidRequest);
            return output_;
        }
        if (CurrentPlan().legs[legIndex_].probe && !RecordProbe()) return output_;
        ++legIndex_;
        StartNext(input);
        return output_;
    }

    void Reset() noexcept
    {
        ordinary_.Reset();
        child_.Reset();
        enabled_ = false;
        result_ = {};
    }

    const G80::Feedback& Current() const noexcept { return enabled_ ? feedback_ : ordinary_.Current(); }
    const G80::Output& Command() const noexcept { return enabled_ ? output_ : ordinary_.Command(); }
    const Result& Measurement() const noexcept { return result_; }

    bool SimulationVoltage(const Point& actual, double& voltage) const noexcept
    {
        if (!enabled_ || !Geometry::Finite(actual)) return false;
        const double threshold = request_.config.contactVoltageV;
        const double release = threshold + request_.config.releaseHysteresisV;
        const double open = release + (std::max)(1.0, threshold * 0.1);
        if (!(threshold > 0.0) || !std::isfinite(open) || !(open > release)) return false;
        voltage = open;
        if (!output_.active || legIndex_ >= CurrentPlan().count) return true;
        const auto& leg = CurrentPlan().legs[legIndex_];
        if (!leg.probe) return true;
        // Each simulation probe has an immutable nominal contact plane. The
        // source follows measured XYZ in that plane, including contact brake
        // and retreat; a rapid approaching it early receives the same low.
        if (leg.contact == leg.end) return false;
        const double at = Geometry::Project(actual, leg.contact, leg.direction);
        if (!std::isfinite(at)) return false;
        if (at >= 0.0) voltage = threshold * 0.5;
        return true;
    }

private:
    Plan& CurrentPlan() noexcept { return plans_[planIndex_]; }
    const Plan& CurrentPlan() const noexcept { return plans_[planIndex_]; }

    bool Fault(G80::Fault fault, bool emergency = false) noexcept
    {
        feedback_.phase = G80::Phase::Fault;
        feedback_.fault = fault;
        HidePrivateStatistics();
        result_ = {};
        output_.active = output_.complete = false;
        output_.stopped = output_.faulted = true;
        output_.emergencyStopRequired = emergency;
        output_.velocityNative.fill(0.0);
        return false;
    }

    bool InTravel(const Point& point) const noexcept
    {
        if (!Geometry::Finite(point)) return false;
        for (unsigned i = 0U; i < point.size(); ++i)
            if ((request_.travelMask & (1U << i)) &&
                (point[i] < request_.travelMin[i] || point[i] > request_.travelMax[i])) return false;
        return true;
    }

    G80::Fault CheckInput(const G80::Input& input) noexcept
    {
        if (!input.pdoValid) return G80::Fault::PdoLost;
        if (!input.sourceValid || !Geometry::Finite(input.actualMCS) || !std::isfinite(input.voltageV) ||
            input.sourceSequence == lastSequence_) return G80::Fault::SourceLost;
        if (input.tick <= lastTick_ || input.nowUs < lastTime_) {
            feedback_.clockRegressed = input.tick > lastTick_ && input.nowUs < lastTime_;
            return G80::Fault::NonMonotonicTick;
        }
        return input.sourceSequence < lastSequence_ ? G80::Fault::SourceSequenceRegression : G80::Fault::None;
    }

    void RememberInput(const G80::Input& input) noexcept
    {
        lastTick_ = input.tick;
        lastSequence_ = input.sourceSequence;
        lastTime_ = input.nowUs;
    }

    void HidePrivateStatistics() noexcept
    {
        feedback_.statisticsValid = false;
        feedback_.targetCount = request_.config.slowTouches;
        feedback_.meanMCS.fill(0.0);
        feedback_.meanCommandedMCS.fill(0.0);
        feedback_.meanAbsDeviation.fill(0.0);
        feedback_.maxDeviation.fill(0.0);
        feedback_.spread.fill(0.0);
        feedback_.linearMeanError = feedback_.rotaryMeanError = 0.0;
        feedback_.linearMaxDeviation = feedback_.rotaryMaxDeviation = 0.0;
    }

    bool MakePlan(Plan& plan, const Point* alternateHits = nullptr) noexcept
    {
        planFault_ = G80::Fault::InvalidRequest;
        plan.Clear();
        const Point* hits = alternateHits ? alternateHits : hits_.data();
        const auto kind = request_.measure.kind;
        bool built = false;
        switch (kind) {
        case Kind::Reference: case Kind::Electrode:
            built = BuildReferencePlan(request_, frame_, hits, hitCount_, plan);
            break;
        case Kind::TwoHole: built = BuildTwoHolePlan(request_, frame_, hits, hitCount_, plan); break;
        case Kind::Height: built = BuildHeightPlan(request_, frame_, hits, hitCount_, plan); break;
        case Kind::ElectrodeRemeasure:
            built = BuildElectrodeRemeasurePlan(request_, frame_, hits, hitCount_, plan);
            break;
        default: built = BuildGeometryPlan(request_, frame_, hits, hitCount_, plan); break;
        }
        if (!built || plan.count > plan.legs.size()) return false;

        auto from = request_.startMCS;
        std::size_t probes = 0U;
        for (std::size_t i = 0U; i < plan.count; ++i) {
            const auto& leg = plan.legs[i];
            if (!InTravel(leg.end) || (leg.probe && !InTravel(leg.contact))) {
                planFault_ = G80::Fault::TravelLimit;
                return false;
            }
            if (!AdmissibleLeg(leg, from)) return false;
            from = leg.end;
            if (leg.probe) ++probes;
        }
        if (probes < hitCount_ || probes > MaxHits) return false;
        if (plan.result.valid && (probes != hitCount_ || plan.result.kind != kind ||
            !Geometry::Finite(plan.result.centerMCS) || !Geometry::Finite(plan.result.offset) ||
            !std::isfinite(plan.result.sizeU) || !std::isfinite(plan.result.sizeV) ||
            !std::isfinite(plan.result.angleDeg) || !std::isfinite(plan.result.errorMm))) return false;
        return true;
    }

    bool AdmissibleLeg(const Leg& leg, const Point& from) const noexcept
    {
        unsigned moves = 0U, seeks = 0U;
        for (unsigned i = 0U; i < leg.end.size(); ++i) {
            if (leg.end[i] != from[i]) moves |= 1U << i;
            if (leg.direction[i] != 0.0) seeks |= 1U << i;
        }
        if (((moves | seeks) & ~request_.measure.axisMask) != 0U ||
            ((moves & 8U) && ((moves & 7U) || leg.probe))) return false;
        if (!leg.probe) return seeks == 0U;
        if (!Geometry::Finite(leg.direction) || !(seeks & 7U) || (seeks & ~7U)) return false;
        for (unsigned i = 3U; i < leg.end.size(); ++i)
            if (leg.end[i] != leg.contact[i]) return false;
        if (leg.end == leg.contact) return request_.inputSource == 0U;
        const double norm = std::sqrt(Geometry::Dot(leg.direction, leg.direction));
        if (!std::isfinite(norm) || norm <= 1.0e-12) return false;
        const double distance = Geometry::Project(leg.contact, leg.end, leg.direction) / norm;
        if (!std::isfinite(distance) || distance <= 0.0) return false;
        const double limit = request_.config.maxSearchMm;
        return std::isfinite(limit) && distance < limit;
    }

    bool StartNext(const G80::Input& input) noexcept
    {
        const auto& plan = CurrentPlan();
        while (legIndex_ < plan.count) {
            const auto& leg = plan.legs[legIndex_];
            if (!AdmissibleLeg(leg, output_.commandMCS)) return Fault(G80::Fault::InvalidRequest);
            if (!leg.probe && leg.end == output_.commandMCS) {
                ++legIndex_;
                continue;
            }
            sub_ = request_;
            sub_.measure = {};
            sub_.startMCS = output_.commandMCS;
            sub_.approachEndMCS = leg.end;
            sub_.hasApproach = leg.end != sub_.startMCS;
            sub_.positioningOnly = !leg.probe;
            sub_.guardRetreatRecontact = leg.probe;
            sub_.direction = leg.direction;
            sub_.finalRetreat = leg.probe;
            sub_.fastFirst = false;
            if (leg.probe && leg.end != leg.contact) {
                const double norm = std::sqrt(Geometry::Dot(leg.direction, leg.direction));
                const double distance = Geometry::Project(leg.contact, leg.end, leg.direction) / norm;
                // Estimate constrains travel but leaves room for normal setup
                // error and the physical slow-touch stopping distance.
                const double guardedSearch = distance + 2.0 * request_.measure.tool.slowAllowance;
                sub_.config.maxSearchMm = (std::min)(sub_.config.maxSearchMm, guardedSearch);
            }
            const bool accepted = child_.Begin(sub_, input);
            feedback_ = child_.Current();
            output_ = child_.Command();
            HidePrivateStatistics();
            if (!accepted) return Fault(feedback_.fault == G80::Fault::None ?
                G80::Fault::InvalidRequest : feedback_.fault, output_.emergencyStopRequired);
            return true;
        }
        return Seal(input);
    }

    bool RecordProbe() noexcept
    {
        const auto& child = child_.Current();
        if (!child.statisticsValid || child.slowCount != request_.config.slowTouches || hitCount_ >= hits_.size() ||
            !Geometry::Finite(child.meanMCS) || !Geometry::Finite(child.meanCommandedMCS))
            return Fault(G80::Fault::InvalidRequest);
        hits_[hitCount_] = child.meanMCS;
        commandedHits_[hitCount_] = child.meanCommandedMCS;
        ++hitCount_;
        Accumulate(child);

        auto& candidate = plans_[planIndex_ ^ 1U];
        if (!MakePlan(candidate)) return Fault(planFault_);
        if (candidate.count <= legIndex_) return Fault(G80::Fault::InvalidRequest);
        const auto& previous = CurrentPlan();
        for (std::size_t i = 0U; i <= legIndex_; ++i) {
            const auto& a = previous.legs[i];
            const auto& b = candidate.legs[i];
            if (a.probe != b.probe || a.direction != b.direction || a.contact != b.contact || a.end != b.end)
                return Fault(G80::Fault::InvalidRequest);
        }
        planIndex_ ^= 1U;
        return true;
    }

    void Accumulate(const G80::Feedback& hit) noexcept
    {
        aggregate_.linearMeanError = (std::max)(aggregate_.linearMeanError, hit.linearMeanError);
        aggregate_.rotaryMeanError = (std::max)(aggregate_.rotaryMeanError, hit.rotaryMeanError);
        aggregate_.linearMaxDeviation = (std::max)(aggregate_.linearMaxDeviation, hit.linearMaxDeviation);
        aggregate_.rotaryMaxDeviation = (std::max)(aggregate_.rotaryMaxDeviation, hit.rotaryMaxDeviation);
        for (unsigned i = 0U; i < 6U; ++i) {
            aggregate_.meanAbsDeviation[i] = (std::max)(aggregate_.meanAbsDeviation[i], hit.meanAbsDeviation[i]);
            aggregate_.maxDeviation[i] = (std::max)(aggregate_.maxDeviation[i], hit.maxDeviation[i]);
            aggregate_.spread[i] = (std::max)(aggregate_.spread[i], hit.spread[i]);
        }
    }

    bool Seal(const G80::Input& input) noexcept
    {
        const auto& final = CurrentPlan().result;
        if (!hitCount_ || !final.valid || !InTravel(input.actualMCS) ||
            !(input.voltageV > request_.config.contactVoltageV + request_.config.releaseHysteresisV))
            return Fault(G80::Fault::InvalidRequest);
        result_ = final;
        result_.parkMCS = input.actualMCS;
        result_.touchCount = static_cast<unsigned>(hitCount_);
        feedback_ = aggregate_;
        feedback_.session = request_.session;
        feedback_.tick = input.tick;
        feedback_.slowCount = feedback_.targetCount = request_.config.slowTouches;
        feedback_.phase = G80::Phase::Complete;
        feedback_.statisticsValid = true;
        feedback_.meanMCS = result_.centerMCS;
        feedback_.lastContactMCS = hits_[hitCount_ - 1U];
        feedback_.lastCommandedContactMCS = commandedHits_[hitCount_ - 1U];
        auto& commanded = plans_[planIndex_ ^ 1U];
        // Commanded/actual mean views are derived independently. An unusable
        // commanded view cannot invalidate the physical measurement geometry.
        if (MakePlan(commanded, commandedHits_.data()) && commanded.result.valid)
            feedback_.meanCommandedMCS = commanded.result.centerMCS;
        else feedback_.meanCommandedMCS.fill(std::numeric_limits<double>::quiet_NaN());
        output_.active = false;
        output_.complete = output_.stopped = true;
        output_.velocityNative.fill(0.0);
        return true;
    }

    G80Groove::Cycle ordinary_{};
    G80::Cycle child_{};
    G80::Request request_{}, sub_{};
    NCTranslationSnapshot frame_{};
    std::array<Plan, 2> plans_{};
    std::array<Point, MaxHits> hits_{}, commandedHits_{};
    G80::Feedback feedback_{}, aggregate_{};
    G80::Output output_{};
    Result result_{};
    std::size_t planIndex_ = 0U, legIndex_ = 0U, hitCount_ = 0U;
    std::uint64_t lastTick_ = 0U, lastSequence_ = 0U, lastTime_ = 0U;
    G80::Fault planFault_ = G80::Fault::None;
    bool enabled_ = false;
};
}
