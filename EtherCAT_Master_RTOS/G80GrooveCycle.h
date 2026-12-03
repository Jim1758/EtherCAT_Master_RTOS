#pragma once
#include "G80Cycle.h"
#include "G80GrooveGeometry.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace G80Groove
{
enum class Stage : unsigned {
    Idle, Depth, NegativeProbe, ReturnSeed, Lift, Index, Lower, PositiveProbe, Center, Complete, Fault
};

// One NC/RT parent owns both contacts and every intervening move. Only the
// normal single-edge child can count a touch; a positioning child treats a
// low voltage as a collision even while settling at its destination.
class Cycle {
public:
    bool Begin(const G80::Request& request,const NCTranslationSnapshot& frame,
               const G80::Input& input) noexcept {
        if (Command().active) return false;
        groove_ = request.groove.enabled;
        if (!groove_) return child_.Begin(request,input);
        request_ = request;
        frame_ = frame;
        first_ = G80::Feedback{};
        second_ = G80::Feedback{};
        feedback_ = G80::Feedback{};
        output_ = G80::Output{};
        output_.commandMCS = request.startMCS;
        feedback_.session = request.session;
        feedback_.targetCount = request.config.slowTouches;
        feedback_.tick = input.tick;
        stage_ = Stage::Depth;
        if (input.cancel) return Fail(G80::Fault::Cancelled);
        if (!Prepare()) return Fail(planFault_);
        return StartStage(input);
    }

    G80::Output Step(const G80::Input& input) noexcept {
        if (!groove_) return child_.Step(input);
        if (!output_.active) return output_;
        output_ = child_.Step(input);
        feedback_ = child_.Current();
        // Intermediate child results are private, including complete, valid
        // statistics on wall one. The NC writer must see only a paired result.
        feedback_.statisticsValid = false;
        feedback_.meanMCS.fill(0.0);
        feedback_.meanCommandedMCS.fill(0.0);
        feedback_.meanAbsDeviation.fill(0.0);
        feedback_.maxDeviation.fill(0.0);
        feedback_.spread.fill(0.0);
        feedback_.linearMeanError=feedback_.rotaryMeanError=0.0;
        feedback_.linearMaxDeviation=feedback_.rotaryMaxDeviation=0.0;
        feedback_.targetCount = request_.config.slowTouches;
        if (output_.faulted || feedback_.fault != G80::Fault::None) {
            if (!output_.active) stage_ = Stage::Fault;
            return output_;
        }
        if (!output_.complete) return output_;
        if (input.hold || input.cancel || !output_.stopped || !FinishStage()) {
            Fail(G80::Fault::InvalidRequest);
            return output_;
        }
        if (stage_ != Stage::Complete) StartStage(input);
        return output_;
    }

    const G80::Feedback& Current() const noexcept { return groove_ ? feedback_ : child_.Current(); }
    const G80::Output& Command() const noexcept { return groove_ ? output_ : child_.Command(); }
    Stage CurrentStage() const noexcept { return groove_ ? stage_ : Stage::Idle; }
    void Reset() noexcept {
        child_.Reset();
        groove_ = false;
        stage_ = Stage::Idle;
    }

private:
    static bool Finite(const G80::Point6& point) noexcept {
        for (double value : point) if (!std::isfinite(value)) return false;
        return true;
    }
    static double Projection(const G80::Point6& point,const G80::Point6& base,
                             const G80::Point6& direction) noexcept {
        double result = 0.0;
        for (unsigned axis=0;axis<3;++axis) result += (point[axis]-base[axis])*direction[axis];
        return result;
    }
    bool InTravel(const G80::Point6& point) const noexcept {
        if (!Finite(point)) return false;
        for (unsigned axis=0;axis<G80::AxisCount;++axis)
            if ((request_.travelMask&(1U<<axis)) &&
                (point[axis]<request_.travelMin[axis] || point[axis]>request_.travelMax[axis])) return false;
        return true;
    }
    bool Fail(G80::Fault fault) noexcept {
        feedback_.phase = G80::Phase::Fault;
        feedback_.fault = fault;
        feedback_.statisticsValid = feedback_.grooveMeasured = feedback_.grooveIndexed = false;
        output_.active = output_.complete = false;
        output_.stopped = output_.faulted = true;
        output_.velocityNative.fill(0.0);
        stage_ = Stage::Fault;
        return false;
    }
    G80::Point6 SeedFor(bool indexed) const noexcept {
        auto point = seed_;
        if (indexed && index_) point[3] = finalC_;
        return point;
    }
    G80::Point6 ApproachFor(bool positive) const noexcept {
        auto point = SeedFor(positive);
        const double reach = positive ? positiveReach_ : negativeReach_;
        const double distance = (std::max)(0.0, request_.groove.nominalWidth*0.5-reach-request_.groove.slowAllowance);
        for (unsigned i=0;i<3;++i) point[i] += (positive ? distance : -distance)*direction_[i];
        return point;
    }
    bool Prepare() noexcept {
        planFault_ = G80::Fault::InvalidRequest;
        const auto& o = request_.groove;
        if (!Finite(request_.startMCS) || request_.hasApproach || request_.positioningOnly ||
            !std::isfinite(o.depth) || o.depth<0.0 || !std::isfinite(o.indexClearance) || o.indexClearance<0.0 ||
            !std::isfinite(o.nominalWidth) || o.nominalWidth<0.0 ||
            !std::isfinite(o.slowAllowance) || o.slowAllowance<0.0) return false;
        seed_ = request_.startMCS;
        seed_[2] -= o.depth;
        if ((o.depth>0.0 && (!frame_.axisIdentity.exists[2] || seed_[2]==request_.startMCS[2])) ||
            !Finite(seed_)) return false;
        double units=0.0;
        if (!Direction(frame_,seed_,o.axis,o.mechanical,direction_,units)) return false;
        index_ = o.sameSide && HasElectrodeC(frame_.axisIdentity) && IsLateralDirection(direction_);
        finalC_ = seed_[3];
        if (index_) {
            // Work with the unwrapped mechanical coordinate, including when
            // only the negative half-turn fits the installed stroke.
            const auto canIndex=[this](double signedAngle) noexcept {
                const double end=seed_[3]+signedAngle;
                return std::isfinite(end) &&
                    std::abs((end-seed_[3])-signedAngle)<=32.0*180.0*std::numeric_limits<double>::epsilon() &&
                    (!(request_.travelMask&(1U<<3)) ||
                     (end>=request_.travelMin[3] && end<=request_.travelMax[3]));
            };
            if (canIndex(180.0)) finalC_+=180.0;
            else if (canIndex(-180.0)) finalC_-=180.0;
            else { planFault_=G80::Fault::TravelLimit; return false; }
        }
        // The coaxial sweep proof excludes a rotating eccentric-H offset.
        if (index_ && frame_.axisIdentity.eccentricEnabled && frame_.toolLengthMode!=49) return false;
        lift_ = index_ ? (o.indexClearance>0.0 ? o.indexClearance : o.depth) : 0.0;
        if (lift_>0.0 && (!frame_.axisIdentity.exists[2] || seed_[2]+lift_==seed_[2])) return false;
        for (unsigned axis=0;axis<G80::AxisCount;++axis) {
            const bool positions=direction_[axis]!=0.0 || (axis==2 && (o.depth>0.0 || lift_>0.0)) ||
                                 (axis==3 && index_);
            if (positions && (!std::isfinite(request_.rapidVelocityNative[axis]) ||
                              request_.rapidVelocityNative[axis]<=0.0)) return false;
        }
        if (!Reach(o,direction_,seed_[3],negativeReach_) || !Reach(o,direction_,finalC_,positiveReach_))
            return false;
        if (o.nominalWidth>0.0 && o.nominalWidth*0.5<=(std::max)(negativeReach_,positiveReach_)) return false;
        inPlaneSweep_ = 0.0;
        if (index_ && lift_==0.0) {
            if (!Sweep(o,direction_,seed_[3],finalC_,inPlaneSweep_)) return false;
            // R is only an estimate. An unmeasured opposite wall cannot
            // authorize a larger rotating footprint in the groove.
            if (o.toolMode==RectangularElectrode) {
                // Only projected support enters this proof. A very tall tool
                // must not give a horizontal sweep a larger error allowance.
                const double roundoff=(std::min)(1.0e-10,
                    64.0*std::numeric_limits<double>::epsilon()*negativeReach_);
                if (o.nominalWidth<=0.0 || inPlaneSweep_-negativeReach_>roundoff) return false;
            } else {
                // A sphere or a cylinder coaxial with C has constant support
                // throughout this turn, including at intermediate angles.
                inPlaneSweep_=(std::max)(negativeReach_,positiveReach_);
            }
            if (o.nominalWidth>0.0 && inPlaneSweep_>=o.nominalWidth*0.5) return false;
        }
        auto raised = SeedFor(false);
        raised[2] += lift_;
        auto rotated = raised;
        rotated[3] = finalC_;
        planFault_ = G80::Fault::TravelLimit;
        return InTravel(request_.startMCS) && InTravel(seed_) && InTravel(raised) && InTravel(rotated) &&
            InTravel(SeedFor(true)) && InTravel(ApproachFor(false)) && InTravel(ApproachFor(true));
    }

    bool FinishStage() noexcept {
        if (stage_==Stage::NegativeProbe || stage_==Stage::PositiveProbe) {
            const auto& result=child_.Current();
            if (!result.statisticsValid || result.slowCount != request_.config.slowTouches) return false;
            const bool positive=stage_==Stage::PositiveProbe;
            const double along = Projection(result.meanMCS,seed_,direction_);
            if (!std::isfinite(along) || (positive ? along<=0.0 : along>=0.0)) return false;
            if (!positive) {
                first_=result;
                if (index_ && lift_==0.0 && !(negativeReach_-along>inPlaneSweep_)) return false;
            } else {
                second_=result;
                const auto anchor=SeedFor(true);
                if (!Solve(frame_,anchor,request_.groove.axis,request_.groove.mechanical,
                           first_.meanMCS,second_.meanMCS,negativeReach_,positiveReach_,measured_) ||
                    !Solve(frame_,anchor,request_.groove.axis,request_.groove.mechanical,
                           first_.meanCommandedMCS,second_.meanCommandedMCS,negativeReach_,positiveReach_,commanded_) ||
                    !InTravel(measured_.centerMCS)) return false;
            }
        }
        AdvanceStage();
        return true;
    }

    void AdvanceStage() noexcept {
        switch (stage_) {
        case Stage::Depth: stage_=Stage::NegativeProbe; break;
        case Stage::NegativeProbe: stage_=Stage::ReturnSeed; break;
        case Stage::ReturnSeed: stage_=index_?Stage::Lift:Stage::PositiveProbe; break;
        case Stage::Lift: stage_=Stage::Index; break;
        case Stage::Index: stage_=Stage::Lower; break;
        case Stage::Lower: stage_=Stage::PositiveProbe; break;
        case Stage::PositiveProbe: stage_=Stage::Center; break;
        case Stage::Center: PublishPair(); break;
        default: break;
        }
    }
    G80::Point6 PositionTarget() const noexcept {
        if (stage_==Stage::Center) return measured_.centerMCS;
        auto point=SeedFor(stage_==Stage::Index || stage_==Stage::Lower);
        if (stage_==Stage::Lift || stage_==Stage::Index) point[2]+=lift_;
        return point;
    }
    bool StartStage(const G80::Input& input) noexcept {
        // A zero-length guarded move cannot be disguised as a search. Skip
        // only stages whose canonical native endpoint is already the command.
        for (;;) {
            const bool probing=stage_==Stage::NegativeProbe || stage_==Stage::PositiveProbe;
            sub_=request_;
            sub_.groove.enabled=false;
            sub_.startMCS=output_.commandMCS;
            sub_.positioningOnly=!probing;
            sub_.guardRetreatRecontact=probing;
            if (probing) {
                const bool positive=stage_==Stage::PositiveProbe;
                for (unsigned axis=0;axis<G80::AxisCount;++axis)
                    sub_.direction[axis]=positive?direction_[axis]:-direction_[axis];
                sub_.approachEndMCS=ApproachFor(positive);
                sub_.hasApproach=sub_.startMCS!=sub_.approachEndMCS;
                sub_.fastFirst=request_.fastFirst && request_.groove.nominalWidth>0.0;
                sub_.finalRetreat=true;
            } else {
                sub_.hasApproach=true;
                sub_.approachEndMCS=PositionTarget();
                sub_.direction.fill(0.0);
                if (sub_.startMCS==sub_.approachEndMCS) {
                    AdvanceStage();
                    if (stage_==Stage::Complete) return true;
                    continue;
                }
            }
            const bool accepted=child_.Begin(sub_,input);
            feedback_=child_.Current();
            output_=child_.Command();
            feedback_.targetCount=request_.config.slowTouches;
            if (!accepted) return Fail(feedback_.fault==G80::Fault::None ?
                                       G80::Fault::InvalidRequest : feedback_.fault);
            return true;
        }
    }
    void PublishPair() noexcept {
        stage_=Stage::Complete;
        feedback_=second_;
        feedback_.tick=child_.Current().tick;
        feedback_.phase=G80::Phase::Complete;
        feedback_.grooveMeasured=true;
        feedback_.grooveIndexed=index_;
        feedback_.grooveNegativeTouchMCS=first_.meanMCS;
        feedback_.groovePositiveTouchMCS=second_.meanMCS;
        feedback_.grooveWidthMm=measured_.widthMm;
        feedback_.grooveBallDiameterMm=request_.groove.toolMode==Ball?request_.groove.ballDiameter:0.0;
        feedback_.meanMCS=measured_.centerMCS;
        feedback_.meanCommandedMCS=commanded_.centerMCS;
        // Never dilute a wall's excessive scatter by averaging it with the
        // opposite wall. The two independent touch sets both passed their
        // configured count and tolerance before the center was commanded.
        feedback_.linearMeanError=(std::max)(first_.linearMeanError,second_.linearMeanError);
        feedback_.rotaryMeanError=(std::max)(first_.rotaryMeanError,second_.rotaryMeanError);
        feedback_.linearMaxDeviation=(std::max)(first_.linearMaxDeviation,second_.linearMaxDeviation);
        feedback_.rotaryMaxDeviation=(std::max)(first_.rotaryMaxDeviation,second_.rotaryMaxDeviation);
        for (unsigned axis=0;axis<G80::AxisCount;++axis) {
            feedback_.meanAbsDeviation[axis]=(std::max)(first_.meanAbsDeviation[axis],second_.meanAbsDeviation[axis]);
            feedback_.maxDeviation[axis]=(std::max)(first_.maxDeviation[axis],second_.maxDeviation[axis]);
            feedback_.spread[axis]=(std::max)(first_.spread[axis],second_.spread[axis]);
        }
        output_.active=false;
        output_.complete=output_.stopped=true;
        output_.velocityNative.fill(0.0);
    }

    G80::Cycle child_{};
    G80::Request request_{},sub_{};
    NCTranslationSnapshot frame_{};
    G80::Point6 seed_{},direction_{};
    G80::Feedback feedback_{},first_{},second_{};
    G80::Output output_{};
    Result measured_{},commanded_{};
    Stage stage_=Stage::Idle;
    G80::Fault planFault_=G80::Fault::None;
    bool groove_=false,index_=false;
    double negativeReach_=0.0,positiveReach_=0.0,inPlaneSweep_=0.0,finalC_=0.0,lift_=0.0;
};
}
