#pragma once
// Included after Cycle. Two clocks belong to this unfinished native parent;
// neither a countdown nor an additional pass can commit its endpoint.
namespace NCG76SphereCycle
{
inline void Cycle::RefreshOrbitCompletionFeedback() noexcept
{
    auto& f=feedback_;auto& o=orbitInspection_;
    f.orbitRequiredPasses=request_.orbitInspectionRounds;
    f.orbitTargetPercentScaled=LiveOrbitThresholdScaled();
    f.orbitRetryLimit=LiveOrbitRetryLimit();
    if(!request_.orbitInspectionRounds){
        f.orbitQualifiedPasses=0U;f.orbitAttemptCount=0ULL;f.orbitPercentScaled=0U;
        f.orbitCompletionState=0U;f.orbitPercentAvailable=f.orbitCompletionActive=false;
        f.orbitEvaluation=NCG76OrbitCompletion::AttemptEvidence{};f.orbitRetryLimit=0U;return;
    }
    if(o.state==NCG76OrbitCompletion::State::Disabled)o.state=NCG76OrbitCompletion::State::Armed;
    f.orbitQualifiedPasses=o.qualifiedPasses;f.orbitAttemptCount=o.attempts;
    f.orbitPercentScaled=o.percent;f.orbitCompletionState=static_cast<std::uint8_t>(o.state);
    f.orbitPercentAvailable=o.percentAvailable;f.orbitCompletionActive=o.active;
    f.orbitEvaluation=o.evaluation;
}

inline void Cycle::ObserveOrbitCompletion(const Input& input,bool holdEdge) noexcept
{
    auto& o=orbitInspection_;
    if(!o.active||o.awaitingCenter)return;
    const auto phase=feedback_.phase;
    const bool history=feedback_.gapHistoryActive&&
        (phase==Phase::GapHistory||(phase==Phase::GapHistorySettle&&settleAction_==SettleAction::RestoreGapHistory));
    const Phase nominal=history?previousPhase_:feedback_.nominalPhase;
    const unsigned layer=history?previousLayer_:feedback_.layerIndex;
    const bool descendingSpiral=request_.ballTopDown&&request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral;
    if(descendingSpiral&&nominal!=Phase::ReturnCenter){o.lastStationValid=false;return;}
    if(radialWork_.mode&&(history||nominal!=Phase::ContourFinish||
       !radialWork_.Cutting(nominal,layer))){
        o.lastStationValid=false;return;
    }
    if(history&&previousInspectionLap_&&o.circleOpen&&
       (nominal==Phase::Orbit||nominal==Phase::ContourFinish)){
        // This rollback is on the preceding, already scored lap, before
        // station zero of the new lap. Neither the reverse nor its retrace
        // samples the new lap; resume observing at its own seam.
        o.lastStationValid=false;return;
    }
    if(history&&(nominal==Phase::Orbit||nominal==Phase::ContourFinish)&&
       (!o.circleOpen||(nominal==Phase::Orbit&&layer!=feedback_.layerIndex))){
        // A closed circle's bitmap may already have been reused. Preserve the
        // admitted history motion, but never retain unscored old good credit.
        o.attemptInvalid=true;o.percent=0U;o.percentAvailable=true;o.lastStationValid=false;
        RefreshOrbitCompletionFeedback();return;
    }
    if(!o.circleOpen)return;
    const bool work=descendingSpiral||nominal==Phase::Orbit||nominal==Phase::ContourFinish;
    const bool retained=phase==nominal||phase==Phase::Settle||history;
    if(!work||!retained||holdEdge||input.hold||feedback_.holdActive||feedback_.flushActive||recovery_.active){
        o.lastStationValid=false;return;
    }
    double station=0.0;
    if(radialWork_.mode){
        station=leg_.position;
    }else if(NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)){
        const bool contour=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour;
        const unsigned pieceIndex=contour?layer:leg_.boundaryPiece;
        const unsigned ring=contour?0U:layer;
        NCG76SphereRuntimeGeometry::BoundaryPiece piece{},next{};
        if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(request_.geometry,ring,pieceIndex,piece)||
           !Detail::Positive(leg_.length)||leg_.position<0.0||leg_.position>leg_.length)
        {Fail(Fault::Numeric);return;}
        double end=NCG76SphereRuntimeGeometry::QuadrantPathLength(request_.geometry,ring);
        if(pieceIndex+1U<NCG76SphereRuntimeGeometry::QuadrantPieceCount(request_.geometry)){
            if(!NCG76SphereRuntimeGeometry::QuadrantPieceAt(request_.geometry,ring,pieceIndex+1U,next))
            {Fail(Fault::Numeric);return;}
            end=next.prefix;
        }
        // Separately rounded prefix and geometric length need not add to the
        // next canonical station. Map the acknowledged physical fraction into
        // that exact span; endpoint identities close without fictitious gaps.
        station=leg_.position==0.0?piece.prefix:leg_.position==leg_.length?end:
            piece.prefix+(end-piece.prefix)*(leg_.position/leg_.length);
    }else{
        double prefix=0.0;
        if(nominal==Phase::ContourFinish){
            Point8 a{},b{},center{};double length=0.0;
            if(!NCG76OrbitContour::FinishLegAt(request_.geometry,layer,a,b,center,length,prefix))
            {Fail(Fault::Numeric);return;}
        }
        station=prefix+leg_.position;
    }
    using NCG76OrbitCompletion::LossBit;
    using NCG76OrbitCompletion::LossReason;
    NCG76OrbitCompletion::LossMask reasons=history?LossBit(LossReason::History):0U;
    const bool captureFirst=!o.diagnostic.firstLoss.available;
    if(!(leg_.speed>=0.0))reasons|=LossBit(LossReason::Reverse);
    if(o.physicalVoltageRule){
        const bool valid=input.gapValid&&std::isfinite(input.gapVoltageV)&&o.voltageThresholdValid;
        if(!valid)reasons|=LossBit(LossReason::GapInvalid);
        else if(input.gapVoltageV<=o.voltageThresholdV)reasons|=LossBit(LossReason::VoltageNotOpen);
        if(input.qualifiedShort)reasons|=LossBit(LossReason::QualifiedShort);
        // LAG is an independent observation, not a loss of electrical clearance.
        auto& diagnostic=o.diagnostic;
        const auto& axes=request_.geometry.frame.translation.axisIdentity;
        for(unsigned axis=0U;axis<6U;++axis)if(axes.exists[axis]){
            const bool rotary=axes.nativeUnit[axis]!=1U;
            const double tolerance=rotary?request_.rotaryToleranceDeg:request_.positionToleranceMm;
            const double error=std::fabs(input.actualMCS[axis]-output_.commandMCS[axis]);
            if(error>tolerance){
                ++diagnostic.lagObservedTicks;
                auto& lag=diagnostic.firstLag;
                if(!lag.tick){
                    lag.tick=input.tick;lag.circle=radialWork_.mode?o.radialSpoke:o.closedCircles;lag.bin=o.physicalCoverage.StationBin(station);
                    lag.axis=static_cast<std::uint8_t>(axis);lag.axisAddress=axes.address[axis];lag.rotary=rotary;
                    lag.axisError=error;lag.axisTolerance=tolerance;
                }
                break;
            }
        }
        const double freshStart=(std::max)(o.lastStation,o.physicalCoverage.Frontier());
        if(o.lastStationValid&&station>freshStart&&(reasons&LossBit(LossReason::VoltageNotOpen))&&
           !diagnostic.firstLow.available){
            auto& low=diagnostic.firstLow;
            low.available=true;low.tick=input.tick;low.circle=radialWork_.mode?o.radialSpoke:o.closedCircles;
            low.bin=o.physicalCoverage.StationBin(freshStart);low.voltageV=input.gapVoltageV;
        }
        if(!o.physicalCoverage.Observe(o.lastStationValid,o.lastStation,station,reasons,diagnostic))
        {Fail(Fault::Numeric);return;}
    }else{
        if(!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))reasons|=LossBit(LossReason::GapInvalid);
        else if(input.signedGapSpeedMmMin<=0.0)reasons|=LossBit(LossReason::DemandNonPositive);
        if((!reasons||captureFirst)&&!AtCommand(input.actualMCS))reasons|=LossBit(LossReason::Tracking);
        if(o.lastStationValid){
            if(!o.coverage.ObserveReasons(o.lastStation,station,reasons,&o.diagnostic,input.signedGapSpeedMmMin)){Fail(Fault::Numeric);return;}
        }else if(reasons&&!o.coverage.ObserveReasons(station,station,reasons,&o.diagnostic,input.signedGapSpeedMmMin)){Fail(Fault::Numeric);return;}
    }
    auto& first=o.diagnostic.firstLoss;
    if(captureFirst&&first.available){
        first.tick=input.tick;first.circle=radialWork_.mode?o.radialSpoke:o.closedCircles;
        first.gapValid=input.gapValid&&std::isfinite(input.gapVoltageV)&&std::isfinite(input.signedGapSpeedMmMin);
        if(first.gapValid){first.voltageV=input.gapVoltageV;first.demandMmMin=input.signedGapSpeedMmMin;}
        if(first.reasons&LossBit(LossReason::Tracking)){
            const auto& identity=request_.geometry.frame.translation.axisIdentity;
            for(unsigned axis=0U;axis<6U;++axis)if(identity.exists[axis]){
                const bool rotary=identity.nativeUnit[axis]!=1U;
                const double tolerance=rotary?request_.rotaryToleranceDeg:request_.positionToleranceMm;
                const double error=std::fabs(input.actualMCS[axis]-output_.commandMCS[axis]);
                if(error>tolerance){
                    first.axis=static_cast<std::uint8_t>(axis);first.rotary=rotary;
                    first.axisError=error;first.axisTolerance=tolerance;break;
                }
            }
        }
    }
    const bool sphericalSpiral=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral;
    if(sphericalSpiral)sphericalZones_.Observe(o.lastStation,station,o.lastStationValid,reasons==0U);
    o.lastStation=station;o.lastStationValid=true;
    o.percent=o.attemptInvalid?0U:sphericalSpiral?sphericalZones_.MinimumPercent():
        o.QualifiedPercent(o.qualifiedLength+o.CurrentQualifiedLength());
    o.percentAvailable=true;o.state=NCG76OrbitCompletion::State::Inspecting;
    RefreshOrbitCompletionFeedback();
}

inline void Cycle::FinishOrbitInspectionCircle() noexcept
{
    auto& o=orbitInspection_;
    if(!o.active||!o.circleOpen||!std::isfinite(o.CurrentQualifiedLength())){Fail(Fault::Numeric);return;}
    if(o.physicalVoltageRule)o.physicalCoverage.Finish(o.diagnostic);
    else o.coverage.FinishDiagnostics(o.diagnostic);
    if(radialWork_.mode){
        if(!Detail::Positive(leg_.length)||o.radialSpoke>=12U||
           (o.diagnostic.radialVisited&(1U<<o.radialSpoke))){Fail(Fault::Numeric);return;}
        const auto score=o.physicalVoltageRule?
            NCG76OrbitCompletion::PhysicalPercent(o.CurrentQualifiedLength(),leg_.length):
            NCG76OrbitCompletion::Percent(o.CurrentQualifiedLength(),leg_.length);
        o.diagnostic.radialVisited|=static_cast<std::uint16_t>(1U<<o.radialSpoke);
        if(score<LiveOrbitThresholdScaled())
            o.diagnostic.radialFailed|=static_cast<std::uint16_t>(1U<<o.radialSpoke);
        o.diagnostic.regionHundredthPercent[o.radialSpoke]=static_cast<std::uint16_t>(
            score/(NCG76OrbitCompletion::PercentScale/100U));
        o.minimumSpokePercent=(std::min)(o.minimumSpokePercent,score);
    }
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        o.diagnostic.sphericalZones=true;
        for(unsigned zone=0U;zone<4U;++zone)
            o.diagnostic.regionHundredthPercent[zone]=static_cast<std::uint16_t>(
                sphericalZones_.Percent(request_.ballTopDown?3U-zone:zone)/(NCG76OrbitCompletion::PercentScale/100U));
    }
    o.qualifiedLength+=o.CurrentQualifiedLength();++o.closedCircles;
    o.circleOpen=false;o.lastStationValid=false;
    o.percent=o.attemptInvalid?0U:request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral?
        sphericalZones_.MinimumPercent():o.QualifiedPercent(o.qualifiedLength);
    o.percentAvailable=true;RefreshOrbitCompletionFeedback();
}

// Initial growth and every later sweep meet at this same admitted rim point.
inline bool Cycle::StartJoinedBottomLap(const Input& input) noexcept
{
    const auto& g=request_.geometry;
    const bool sides=NCG76OrbitContour::IsStraightSideContour(g);
    const auto phase=feedback_.nominalPhase;
    const bool priorLap=phase==Phase::Orbit||(phase==Phase::ContourFinish&&
        feedback_.layerIndex+1U==NCG76OrbitContour::FinishLegCount(g));
    const bool growth=phase==Phase::ContourNominal&&feedback_.layerIndex+2U==NCG76OrbitContour::NominalLegCountFor(g);
    Point8 seam{};Point3 tangent{},curvature{};
    if(!NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)||(!growth&&!priorLap)||
       !Detail::Positive(leg_.length)||leg_.position!=leg_.length||leg_.speed!=0.0||
       !(sides?NCG76OrbitContour::FinishVertexAt(g,0U,seam):
               NCG76SphereRuntimeGeometry::CircleAt(g,0U,0.0,seam,tangent,curvature))||
       output_.commandMCS!=leg_.end||leg_.end!=seam||!AtCommand(input.actualMCS))
    {Fail(Fault::Numeric);return false;}
    previousInspectionLap_=priorLap&&previousLegValid_;
    feedback_.layerIndex=0U;feedback_.gapHistoryActive=false;
    return StartNominal(sides?Phase::ContourFinish:Phase::Orbit);
}

inline bool Cycle::BeginOrbitInspectionSweep(const Input& input,bool atPerimeter) noexcept
{
    auto& o=orbitInspection_;
    const bool contour=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour;
    if(!request_.orbitInspectionRounds||!gap_.enabled){Fail(Fault::InvalidRequest);return false;}
    const bool sphericalSpiral=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral;
    if(sphericalSpiral){
        if(atPerimeter||output_.commandMCS!=request_.geometry.endMCS||leg_.speed!=0.0||
           !AtCommand(input.actualMCS)){Fail(Fault::Numeric);return false;}
        if(!sphericalZones_.Begin(request_.geometry.sphericalSpiral,request_.ballTopDown)){Fail(Fault::Numeric);return false;}
        o.expectedLength=ContinuousCurveLength(request_.geometry,0U);o.expectedCircles=1U;
    }else if(contour){
        if(NCG76OrbitContour::IsStraightSideContour(request_.geometry))o.expectedLength=NCG76OrbitContour::FinishLength(request_.geometry);
        else{
            NCG76SphereRuntimeGeometry::Layer layer{};
            if(!NCG76SphereRuntimeGeometry::LayerAt(request_.geometry,0U,layer)){Fail(Fault::Numeric);return false;}
            o.expectedLength=layer.arcLengthMm;
        }
        if(radialWork_.mode){
            o.expectedCircles=radialWork_.directions;
            o.expectedLength=0.0;
            for(unsigned i=0U;i<NCG76OrbitContour::FinishLegCount(request_.geometry);++i){
                if(!radialWork_.Cutting(Phase::ContourFinish,i))continue;
                Point8 a{},b{},hub{};double length=0.0,prefix=0.0;
                if(!NCG76OrbitContour::FinishLegAt(request_.geometry,i,a,b,hub,length,prefix)){
                    Fail(Fault::Numeric);return false;
                }
                o.expectedLength+=length;
            }
            o.minimumSpokePercent=NCG76OrbitCompletion::FullPercent;
        }else o.expectedCircles=1U;
    }
    if(!std::isfinite(o.expectedLength)||o.expectedLength<=0.0||
       (!sphericalSpiral&&!contour&&o.expectedCircles!=request_.geometry.circleLayerCount))
    {Fail(Fault::Numeric);return false;}
    o.active=true;o.attemptInvalid=false;o.percent=0U;o.percentAvailable=false;o.qualifiedLength=0.0;o.closedCircles=0U;o.lastStationValid=false;o.circleOpen=false;
    o.physicalVoltageRule=request_.physicalZManual;
    o.voltageThresholdValid=o.physicalVoltageRule&&input.gapValid&&std::isfinite(input.gapReferenceV)&&
        input.gapReferenceV>=15.0&&input.gapReferenceV<=200.0;
    o.voltageThresholdV=o.voltageThresholdValid?input.gapReferenceV:0.0;
    o.diagnostic=NCG76OrbitCompletion::SweepDiagnostic{};
    o.diagnostic.physicalVoltageRule=o.physicalVoltageRule;
    o.diagnostic.voltageThresholdValid=o.voltageThresholdValid;
    o.diagnostic.voltageThresholdV=o.voltageThresholdV;
    if(o.state!=NCG76OrbitCompletion::State::Retry)o.state=NCG76OrbitCompletion::State::Inspecting;
    if(sphericalSpiral){
        // For top-down finishing the outbound stroke opens the path. The return stroke
        // starts a fresh inspection ledger only after proven arrival at the rim.
        if(!request_.ballTopDown){
            if(!o.BeginCoverage(o.expectedLength)){Fail(Fault::Numeric);return false;}
            o.circleOpen=true;
        }
        feedback_.layerIndex=0U;feedback_.gapHistoryActive=false;
        return StartNominal(Phase::Orbit);
    }
    if(NCG76OrbitContour::IsBallRadial(request_.geometry)){
        // Every pair closes at the same programmed hub. An inward stroke is
        // never a machining predecessor of a fresh outward ray.
        if(atPerimeter||leg_.speed!=0.0||leg_.position!=leg_.length||
           output_.commandMCS!=request_.geometry.endMCS||!AtCommand(input.actualMCS)){Fail(Fault::Numeric);return false;}
        previousLegValid_=previousInspectionLap_=false;
        feedback_.layerIndex=0U;feedback_.gapHistoryActive=false;
        return StartNominal(Phase::ContourFinish);
    }
    if(contour&&!radialWork_.mode&&NCG76OrbitContour::IsStraightSideContour(request_.geometry)){
        if(!o.BeginCoverage(o.expectedLength)){Fail(Fault::Numeric);return false;}o.circleOpen=true;
    }
    if(atPerimeter){
        if(NCG76SphereRuntimeGeometry::HasJoinedBottomContour(request_.geometry))return StartJoinedBottomLap(input);
        if(!leg_.circle||feedback_.nominalPhase!=Phase::Orbit||feedback_.layerIndex!=0U||
           leg_.position!=leg_.length||leg_.speed!=0.0||leg_.end!=leg_.start||
           output_.commandMCS!=leg_.end||!AtCommand(input.actualMCS))
        {Fail(Fault::Numeric);return false;}
        // NextNominal retained the physically completed ring for negative GAP.
        previousInspectionLap_=previousLegValid_;
        feedback_.gapHistoryActive=false;
        return StartNominal(Phase::Orbit);
    }
    previousInspectionLap_=false;
    // Same canonical center-return identity as the H sweep. It is bound only
    // after exact endpoint/length/tangent equality, never by an approximate seam.
    if(NCG76SphereRuntimeGeometry::HasJoinedBottomContour(request_.geometry)){
        // The old sweep has already made its final radial return. Only a live
        // criteria edit can reopen it here. Reverse that very radial to the seam.
        Point8 rim{};Point3 tangent{},curvature{};
        const auto& g=request_.geometry;
        if(feedback_.nominalPhase!=Phase::ReturnCenter||leg_.circle||leg_.speed!=0.0||
           leg_.position!=leg_.length||output_.commandMCS!=g.endMCS||leg_.end!=g.endMCS||
           !AtCommand(input.actualMCS)||
           !(NCG76OrbitContour::IsStraightSideContour(g)?NCG76OrbitContour::FinishVertexAt(g,0U,rim):
                NCG76SphereRuntimeGeometry::CircleAt(g,0U,0.0,rim,tangent,curvature))||leg_.start!=rim)
        {Fail(Fault::Numeric);return false;}
        previousLegValid_=false;
    }else if(contour){
        Point8 begin{},end{},center{};double length=0.0,prefix=0.0;Point3 direction{};
        bool canonical=NCG76OrbitContour::NominalLegAt(request_.geometry,Detail::NominalWorkEndIndex(request_.geometry),begin,end,center,length,prefix)&&
            std::memcmp(begin.data(),leg_.start.data(),sizeof(Point8))==0&&
            std::memcmp(end.data(),leg_.end.data(),sizeof(Point8))==0&&
            std::memcmp(&length,&leg_.length,sizeof(double))==0;
        if(canonical){
            for(unsigned a=0U;a<3U;++a)direction[a]=(end[a]-begin[a])/length;
            canonical=std::memcmp(direction.data(),leg_.direction.data(),sizeof(Point3))==0;
        }
        previousLegValid_=canonical;
        if(canonical){previousLeg_=leg_;previousPhase_=Phase::ContourNominal;previousLayer_=Detail::NominalWorkEndIndex(request_.geometry);}
    }else previousLegValid_=false;
    feedback_.layerIndex=0U;feedback_.gapHistoryActive=false;
    return StartNominal(contour?Phase::CircleEntry:Phase::InitialRetreat);
}

inline void Cycle::CaptureOrbitSweepDiagnostic(const Input& input,bool atPerimeter,bool accepted) noexcept
{
    auto& o=orbitInspection_;
    auto& record=o.diagnostic;
    record.session=request_.session;record.tick=input.tick;record.attempt=o.attempts+1ULL;
    record.atPerimeter=atPerimeter;
    record.sequence=lastOrbitSweepDiagnostic_.sequence+1ULL;
    record.percentScaled=o.percent;record.targetScaled=LiveOrbitThresholdScaled();
    record.accepted=accepted;record.invalidatedByHistory=o.attemptInvalid;
    record.circles=o.closedCircles;record.requiredPasses=request_.orbitInspectionRounds;
    record.qualifiedPasses=accepted?o.qualifiedPasses+1U:0U;record.retryLimit=LiveOrbitRetryLimit();
    record.expectedMm=o.expectedLength;
    const double rawQualified=(std::min)(o.qualifiedLength,o.expectedLength);
    record.qualifiedMm=o.attemptInvalid?0.0:rawQualified;
    record.historyDiscardedMm=o.attemptInvalid?rawQualified:0.0;
    record.fullCircle=o.closedCircles==1U&&!NCG76SphereRuntimeGeometry::QuadrantRestricted(request_.geometry)&&
        NCG76OrbitContour::IsCircleContour(request_.geometry);
    const unsigned unseen=static_cast<unsigned>(NCG76OrbitCompletion::LossReason::Unobserved);
    double markedLength=0.0;
    for(unsigned r=0U;r<NCG76OrbitCompletion::LossReasonCount;++r){
        markedLength+=record.lossMm[r];record.lossSectors|=record.reasonSectors[r];
    }
    if(!o.physicalVoltageRule&&record.reasonSectors[unseen])
        record.lossMm[unseen]=(std::max)(0.0,o.expectedLength-rawQualified-markedLength);
    lastOrbitSweepDiagnostic_=record;
}

inline void Cycle::CompleteOrbitInspectionSweep(const Input& input,bool atPerimeter) noexcept
{
    auto& o=orbitInspection_;
    if(!o.active||o.circleOpen||o.closedCircles!=o.expectedCircles||
       !std::isfinite(o.qualifiedLength)||o.qualifiedLength<0.0||
       o.attempts==(std::numeric_limits<std::uint64_t>::max)())
    {Fail(Fault::Numeric);return;}
    if(!o.awaitingCenter){
        o.percent=o.attemptInvalid?0U:
            request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral?sphericalZones_.MinimumPercent():
            radialWork_.mode?o.minimumSpokePercent:o.QualifiedPercent(o.qualifiedLength);
        o.percentAvailable=true;
    }
    // Threshold and retry changes queue while this sweep is active. Keep its
    // frozen score in the execution ledger; the diagnostics have no authority.
    const bool accepted=o.percent>=LiveOrbitThresholdScaled();
    const unsigned qualifiedAfter=accepted?o.qualifiedPasses+1U:0U;
    const bool passed=qualifiedAfter==request_.orbitInspectionRounds;
    const bool exhausted=!accepted&&LiveOrbitRetryLimit()&&o.failedSweeps>=LiveOrbitRetryLimit();
    if(!o.awaitingCenter)CaptureOrbitSweepDiagnostic(input,atPerimeter,accepted);
    if(atPerimeter&&!pendingLiveOrbitCriteria_&&(passed||exhausted)){
        // Keep public completion evidence owned by the existing physical
        // center proof. D, HOLD, E5 and a pending recipe edit can intervene.
        o.awaitingCenter=true;feedback_.layerIndex=0U;
        (void)StartNominal(Phase::ReturnCenter);return;
    }
    o.awaitingCenter=false;
    const auto qualifiedBefore=o.qualifiedPasses;
    o.qualifiedPasses=qualifiedAfter;
    ++o.attempts;if(!accepted)++o.failedSweeps;
    o.evaluation.failedAttempts=o.failedSweeps;
    o.evaluation.lastPercentScaled=o.percent;o.evaluation.lastQualifiedBefore=qualifiedBefore;
    o.evaluation.peakQualified=(std::max)(o.evaluation.peakQualified,o.qualifiedPasses);
    o.evaluation.lastAvailable=true;o.evaluation.lastAccepted=accepted;
    // The complete old sweep is scored under its original criterion. A
    // pending E16/E29 edit then begins a new local evidence epoch instead of
    // retroactively reclassifying that score or inheriting its retry debt.
    if(pendingLiveOrbitCriteria_&&!machiningTime_.totalExpired&&!feedback_.timeLimitReached){
        o.active=false;
        if(!ApplyPendingLiveOrbitCriteria()){Fail(Fault::Numeric);return;}
        (void)BeginOrbitInspectionSweep(input,atPerimeter);return;
    }
    if(o.qualifiedPasses==request_.orbitInspectionRounds){
        o.active=false;o.state=NCG76OrbitCompletion::State::Passed;
        output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
        leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();return;
    }
    // The same complete-sweep physical center proof used by Passed already
    // precedes this hook. A rejected process may finish its NC motion parent
    // here without claiming L passed, a D goal, or a runtime fault.
    if(!accepted&&LiveOrbitRetryLimit()&&o.failedSweeps>LiveOrbitRetryLimit()){
        o.active=false;o.state=NCG76OrbitCompletion::State::RetryExhausted;
        output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
        leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();return;
    }
    o.state=accepted?NCG76OrbitCompletion::State::Inspecting:NCG76OrbitCompletion::State::Retry;
    (void)BeginOrbitInspectionSweep(input,atPerimeter);
}

inline void Cycle::RefreshMachiningTimeFeedback() noexcept
{
    using namespace NCMachiningTime;
    if(!request_.totalLimitUs&&!request_.additionalUs){
        if(request_.orbitInspectionRounds)feedback_.timePhase=static_cast<std::uint8_t>(
            feedback_.phase==Phase::Fault?TimePhase::Fault:feedback_.phase==Phase::Complete?TimePhase::Completed:
            orbitInspection_.active?TimePhase::Verification:TimePhase::Machining);
        return;
    }
    feedback_.totalLimitUs=request_.totalLimitUs;
    feedback_.totalElapsedUs=machiningTime_.totalElapsedUs;
    feedback_.additionalUs=request_.additionalUs;
    feedback_.additionalElapsedUs=machiningTime_.additionalElapsedUs;
    const bool fault=feedback_.phase==Phase::Fault;
    const bool complete=feedback_.phase==Phase::Complete;
    const auto state=[](TimerState value) noexcept {return static_cast<std::uint8_t>(value);};
    const auto pause=[](PauseReason value) noexcept {return static_cast<std::uint8_t>(value);};
    if(request_.totalLimitUs){
        const auto reason=machiningTime_.totalExpired?PauseReason::None:
            fault?PauseReason::Fault:complete?PauseReason::None:machiningTime_.totalPause;
        feedback_.totalPauseReason=pause(reason);
        feedback_.totalTimerState=state(machiningTime_.totalExpired?TimerState::Completed:
            complete?TimerState::Completed:fault||reason!=PauseReason::None?TimerState::Paused:TimerState::Running);
    }
    if(request_.additionalUs){
        const auto reason=machiningTime_.additionalSatisfied?PauseReason::None:
            fault||machiningTime_.totalExpired?PauseReason::Fault:
            !machiningTime_.additionalStarted?PauseReason::Waiting:machiningTime_.additionalPause;
        feedback_.additionalPauseReason=pause(reason);
        feedback_.additionalTimerState=state(machiningTime_.additionalSatisfied?TimerState::Completed:
            machiningTime_.totalExpired?TimerState::Paused:
            fault?TimerState::Paused:
            !machiningTime_.additionalStarted?TimerState::Waiting:
            reason!=PauseReason::None?TimerState::Paused:TimerState::Running);
    }
    const auto phase=fault?TimePhase::Fault:complete?TimePhase::Completed:
        machiningTime_.totalExpired?TimePhase::TimedFinishing:
        (feedback_.finishActive||orbitInspection_.active)?TimePhase::Verification:
        machiningTime_.additionalStarted?(machiningTime_.additionalSatisfied?TimePhase::Finishing:TimePhase::Additional):
        TimePhase::Machining;
    feedback_.timePhase=static_cast<std::uint8_t>(phase);
}

// EDM359: D is a normal completion condition. Keep the active analytic leg
// through braking; a returned flush/history checkpoint precedes G76's center.
inline void Cycle::BeginTimeLimitStop(const Input& input) noexcept
{
    // An issued wash must first drain or supply a real GAP handoff receipt.
    if(feedback_.flushActive)return;
    if(leg_.speed!=0.0)(void)StartBrake(Phase::TimeLimitBrake);
    else StartSettle(Phase::TimeLimitSettle,SettleAction::TimedStop,input);
}
inline void Cycle::ContinueTimedStop(const Input& input) noexcept
{
    if(!machiningTime_.totalExpired||!request_.totalLimitUs||
       machiningTime_.totalElapsedUs!=request_.totalLimitUs||leg_.speed!=0.0||
       !AtCommand(input.actualMCS)||feedback_.flushActive||feedback_.holdActive)
    {Fail(Fault::Numeric);return;}
    if(returnGapWork_.active){
        double position=0.0,speed=0.0,acceleration=0.0;
        if(!ProjectReturnLeg(returnGapWork_.pathLeg,position,speed,acceleration)||speed!=0.0||
           !InsideTravel(output_.commandMCS)){Fail(Fault::TravelLimit);return;}
        if(feedback_.gapHistoryActive||machiningTime_.historyReturn){
            // Only same-parent contour history can own a return-work stroke.
            // Preserve the parked forward cursor until braking and settlement are
            // proven. The terminal stroke is bound to the historical checkpoint
            // that actually issued the wash. At equilibrium GAP need not advance.
            if(!machiningTime_.historyReturn||!SameParentHistoryFlushAvailable(savedLeg_)||savedPhase_!=previousPhase_||
               returnGapAwaitingSend_||returnGapWork_.washing||!returnGapHandoffCount_||
               !input.physicalSettled||!input.zeroFinalSend||input.zeroSendTick!=input.tick-1ULL)
            {Fail(Fault::Numeric);return;}
            feedback_.nominalPhase=previousPhase_;feedback_.layerIndex=previousLayer_;
            feedback_.gapHistoryActive=machiningTime_.historyReturn=false;
        }
        // D stops on the already-admitted return path, not an invented
        // nominal endpoint. Keep its canonical/return evidence for the adapter.
        machiningTime_.endpoint=output_.commandMCS;machiningTime_.endpointReady=true;
        CompleteTimed(input);return;
    }
    if(machiningTime_.historyReturn){
        // A GAP excursion may be on a prior completed circle/primitive. Walk
        // its exact remaining analytic path to the current parent's start;
        // never use a chord or complete this parent on its predecessor.
        if(!feedback_.gapHistoryActive||leg_.end!=historyNominalLeg_.start||
           historyNominalLeg_.position!=0.0||leg_.position<0.0||leg_.position>leg_.length)
        {Fail(Fault::Numeric);return;}
        if(leg_.position==leg_.length){
            StartSettle(Phase::TimeLimitSettle,SettleAction::TimedHistoryRestored,input);return;
        }
        if(!StartProfile(leg_)){Fail(Fault::Numeric);return;}
        feedback_.phase=Phase::TimedHistoryReturn;RefreshOutput();return;
    }
    if(feedback_.gapHistoryActive){Fail(Fault::Numeric);return;}
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        const Phase nominal=feedback_.nominalPhase;
        feedback_.nominalProgressMm=leg_.position;feedback_.nominalLengthMm=leg_.length;
        if(nominal==Phase::InitialDepth&&!leg_.growth){
            // An interrupted axial approach has not earned a move to the pole.
            machiningTime_.endpoint=output_.commandMCS;machiningTime_.endpointReady=true;
            CompleteTimed(input);return;
        }
        if((nominal!=Phase::Orbit&&nominal!=Phase::ReturnCenter)||!leg_.growth){Fail(Fault::Numeric);return;}
        const double stopped=GrowthFractionAt(leg_,leg_.position);
        machiningTime_.endpoint=request_.geometry.endMCS;machiningTime_.endpointReady=true;
        if(stopped==0.0){CompleteTimed(input);return;}
        // Both outward machining and inward positioning refer to the same
        // arc-length coordinate. Retrace only the portion between here and the pole.
        (void)StartSphericalStroke(Phase::TimedReturnCenter,stopped,0.0,
            NominalLegFeed(request_,request_.returnFeedMmMin));return;
    }
    if(NCG76OrbitContour::IsBallMeridian(request_.geometry)&&leg_.growth){
        const auto nominal=feedback_.nominalPhase;
        const unsigned layer=feedback_.layerIndex;
        const bool finish=nominal==Phase::ContourFinish;
        unsigned ray=0U;bool outward=false;
        if((!finish&&nominal!=Phase::ContourNominal)||leg_.growthLayer!=(finish?layer+1U:layer)||
           !(finish?NCG76OrbitContour::RadialFinishStroke(request_.geometry,layer,ray,outward):
                    NCG76OrbitContour::RadialNominalStroke(request_.geometry,layer,ray,outward))){Fail(Fault::Numeric);return;}
        const double stopped=GrowthFractionAt(leg_,leg_.position),hub=outward?0.0:1.0;
        machiningTime_.endpoint=request_.geometry.endMCS;machiningTime_.endpointReady=true;
        if(stopped==hub){CompleteTimed(input);return;}
        (void)StartSphericalStroke(Phase::TimedReturnCenter,stopped,hub,
            NominalLegFeed(request_,request_.returnFeedMmMin),leg_.growthLayer);return;
    }
    Point8 endpoint=output_.commandMCS;
    const bool contour=request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour;
    const bool g76=contour||request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Sphere;
    if(radialWork_.mode){
        const bool finish=feedback_.nominalPhase==Phase::ContourFinish;
        if(finish||feedback_.nominalPhase==Phase::ContourNominal){
            if(finish||!radialWork_.AxialNominal(feedback_.layerIndex)){
                if(!NCG76OrbitContour::RadialHub(request_.geometry,finish,feedback_.layerIndex,endpoint))
                {Fail(Fault::Numeric);return;}
            }
        }else if((feedback_.nominalPhase==Phase::ReturnCenter||feedback_.nominalPhase==Phase::CircleEntry)&&
                 !radialWork_.Taper()){
            // A live inspection edit can reopen the outline along its last
            // hub-to-tip ray. D retracts on that ray to its physical hub.
            endpoint=request_.geometry.endMCS;
        }
    }else if(contour&&feedback_.nominalPhase==Phase::ContourNominal){
        if(!(leg_.length>0.0)||!NCG76OrbitContour::NominalCenterAt(request_.geometry,
            feedback_.layerIndex,leg_.position/leg_.length,endpoint))
        {Fail(Fault::Numeric);return;}
    }else if(g76&&(feedback_.nominalPhase==Phase::CircleEntry||feedback_.nominalPhase==Phase::Orbit||
        feedback_.nominalPhase==Phase::ContourFinish||feedback_.nominalPhase==Phase::ReturnCenter))endpoint=leg_.center;
    if(!Detail::Finite(endpoint)||!InsideTravel(endpoint)) {Fail(Fault::TravelLimit);return;}
    for(unsigned axis=0U;axis<8U;++axis){
        if(endpoint[axis]<request_.geometry.boundsMinMCS[axis]||endpoint[axis]>request_.geometry.boundsMaxMCS[axis]||
           (axis>=3U&&request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Line&&
            std::memcmp(&endpoint[axis],&request_.geometry.startMCS[axis],sizeof(double))!=0))
        {Fail(Fault::TravelLimit);return;}
    }
    machiningTime_.endpoint=endpoint;machiningTime_.endpointReady=true;
    if(endpoint==output_.commandMCS){
        // Numeric identity can still differ in an XYZ signed-zero bit. This
        // canonicalization has zero physical displacement and preserves the
        // already-validated fixed rotary bits for the published endpoint proof.
        output_.commandMCS=endpoint;CompleteTimed(input);return;
    }
    (void)StartLine(endpoint,Phase::TimedReturnCenter,request_.returnFeedMmMin);
}
inline void Cycle::CompleteTimed(const Input& input) noexcept
{
    if(!machiningTime_.totalExpired||!machiningTime_.endpointReady||!request_.totalLimitUs||
       machiningTime_.totalElapsedUs!=request_.totalLimitUs||leg_.speed!=0.0||
       output_.commandMCS!=machiningTime_.endpoint||!AtCommand(input.actualMCS)||
       !input.physicalSettled||!input.zeroFinalSend||input.zeroSendTick>=input.tick||
       input.tick-input.zeroSendTick!=1ULL||feedback_.holdActive||feedback_.flushActive||feedback_.gapHistoryActive)
    {Fail(Fault::Numeric);return;}
    feedback_.timedCompletion=true;feedback_.phase=Phase::Complete;
    leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();
}

inline bool Cycle::UpdateMachiningTime(const Input& input,std::uint64_t deltaUs,bool holdEdge) noexcept
{
    using namespace NCMachiningTime;
    if(!request_.totalLimitUs&&!request_.additionalUs)return true;
    if(machiningTime_.totalExpired){RefreshMachiningTimeFeedback();return true;}
    const bool held=holdEdge||input.hold||feedback_.holdActive||recovery_.active;
    const bool returning=feedback_.phase==Phase::ResumeToCenter||feedback_.phase==Phase::ResumeToAnchor||
        feedback_.holdRecoveryPhase==6U||feedback_.holdRecoveryPhase==7U||feedback_.holdRecoveryPhase==8U;
    machiningTime_.totalPause=held?(returning?PauseReason::Returning:PauseReason::Hold):PauseReason::None;
    if(request_.totalLimitUs&&!held){
        const auto remaining=request_.totalLimitUs-machiningTime_.totalElapsedUs;
        machiningTime_.totalElapsedUs+=deltaUs<remaining?deltaUs:remaining;
        if(machiningTime_.totalElapsedUs==request_.totalLimitUs){
            machiningTime_.totalExpired=true;machiningTime_.additionalPause=PauseReason::Fault;
            feedback_.timeLimitReached=true;
            // Preserve actual completed work; time completion never invents
            // additional H time, a passed L attempt or forced-finish credit.
            if(request_.orbitInspectionRounds){
                orbitInspection_.active=orbitInspection_.percentAvailable=false;
                orbitInspection_.percent=0U;orbitInspection_.circleOpen=orbitInspection_.lastStationValid=false;
                orbitInspection_.state=NCG76OrbitCompletion::State::StoppedByTime;
            }
            if(feedback_.finishRequiredCount){feedback_.finishActive=false;
                feedback_.finishPhase=static_cast<std::uint8_t>(FinishPhase::StoppedByTime);}
            const bool history=feedback_.gapHistoryActive&&
                (feedback_.flushActive||returnGapWork_.active||feedback_.phase==Phase::GapHistory||
                 (feedback_.phase==Phase::GapHistorySettle&&settleAction_==SettleAction::RestoreGapHistory));
            machiningTime_.historyReturn=history;
            if(feedback_.gapHistoryActive&&!history)feedback_.gapHistoryActive=false;
            BeginTimeLimitStop(input);RefreshMachiningTimeFeedback();return !output_.faulted;
        }
    }
    if(request_.additionalUs&&machiningTime_.additionalStarted&&!machiningTime_.additionalSatisfied){
        PauseReason reason=PauseReason::None;
        const bool endpoint=leg_.position==leg_.length&&leg_.length>0.0&&leg_.speed==0.0;
        const bool endpointProof=endpoint&&input.physicalSettled&&input.zeroFinalSend&&
            input.zeroSendTick<input.tick&&input.tick-input.zeroSendTick==1ULL&&AtCommand(input.actualMCS);
        const bool finishing=!request_.ballTopDown||request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::SphericalSpiral||
            feedback_.nominalPhase==Phase::ReturnCenter;
        const bool work=finishing&&(MachiningWorkPhase(feedback_.phase)||
            (feedback_.phase==Phase::Settle&&MachiningWorkPhase(feedback_.nominalPhase)));
        const bool moving=MachiningWorkPhase(feedback_.phase)&&leg_.speed>=0.0&&
            leg_.position<leg_.length&&AtCommand(input.actualMCS);
        if(held)reason=returning?PauseReason::Returning:PauseReason::Hold;
        else if(feedback_.flushActive)reason=PauseReason::Flush;
        else if(feedback_.gapHistoryActive||!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin)||
            input.signedGapSpeedMmMin<=0.0||leg_.speed<0.0)reason=PauseReason::Gap;
        else if(!work)reason=PauseReason::Returning;
        else if(!moving&&!endpointProof)reason=PauseReason::Qualification;
        machiningTime_.additionalPause=reason;
        if(reason==PauseReason::None){
            // One fresh GAP/encoder sample qualifies at most one interpolation
            // interval, even if its PDO callback arrived late. D uses wall time.
            const auto qualifiedUs=(std::min)(deltaUs,request_.maximumTickUs);
            const auto remaining=request_.additionalUs-machiningTime_.additionalElapsedUs;
            machiningTime_.additionalElapsedUs+=(std::min)(qualifiedUs,remaining);
            machiningTime_.additionalSatisfied=machiningTime_.additionalElapsedUs==request_.additionalUs;
        }
    }
    RefreshMachiningTimeFeedback();return true;
}

inline bool Cycle::HandleAdditionalEndpoint(const Input& input) noexcept
{
    if(!request_.additionalUs)return false;
    if(!gap_.enabled||!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))
    {Fail(Fault::SourceLost);return true;}
    if(!AtCommand(input.actualMCS)||leg_.speed!=0.0||leg_.position!=leg_.length||
       output_.commandMCS!=request_.geometry.endMCS)
    {Fail(Fault::Numeric);return true;}
    // A new physical endpoint proof precedes this hook. A negative GAP
    // returns to the unchanged scalar leg, even after the H clock is full.
    if(input.signedGapSpeedMmMin<=0.0){
        machiningTime_.additionalPause=NCMachiningTime::PauseReason::Gap;
        feedback_.phase=feedback_.nominalPhase;RefreshOutput();return true;
    }
    if(machiningTime_.additionalSatisfied)return false;
    machiningTime_.additionalStarted=true;
    machiningTime_.additionalPause=NCMachiningTime::PauseReason::Qualification;
    feedback_.phase=feedback_.nominalPhase;RefreshOutput();return true;
}

inline void Cycle::CompleteSphereWithAdditional(const Input& input) noexcept
{
    if((!request_.additionalUs&&!request_.orbitInspectionRounds)||request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::Sphere||
       feedback_.completedLayers!=request_.geometry.circleLayerCount||leg_.speed!=0.0||
       leg_.position!=leg_.length||output_.commandMCS!=request_.geometry.endMCS||!AtCommand(input.actualMCS))
    {Fail(Fault::Numeric);return;}
    if(!gap_.enabled||!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))
    {Fail(Fault::SourceLost);return;}
    if(input.signedGapSpeedMmMin<=0.0){
        // The zero-radius terminus cannot be credited as an extra circle.
        // Hold its qualified reference until a new positive physical dwell.
        machiningTime_.additionalPause=NCMachiningTime::PauseReason::Gap;
        StartSettle(Phase::Settle,SettleAction::TimeCheck,input);return;
    }
    if(orbitInspection_.active){CompleteOrbitInspectionSweep(input);return;}
    if(!request_.additionalUs||(machiningTime_.additionalStarted&&machiningTime_.additionalSatisfied)){
        if(request_.orbitInspectionRounds){(void)BeginOrbitInspectionSweep(input);return;}
        output_.commandMCS=request_.geometry.endMCS;feedback_.phase=Phase::Complete;
        leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();return;
    }
    // One H clock per parent. An additional pass reuses the admitted layer
    // geometry, centerline return and circles, without replaying initial depth
    // or any NC/G/M/E side effect. Even a short H completes this whole pass.
    machiningTime_.additionalStarted=true;machiningTime_.additionalSweeping=true;
    machiningTime_.additionalPause=NCMachiningTime::PauseReason::Returning;
    feedback_.layerIndex=0U;previousLegValid_=false;feedback_.gapHistoryActive=false;
    (void)StartNominal(Phase::InitialRetreat);
}
// The native grow/depth command is never replayed for H. Each extra pass
// traverses only the admitted final-center entry, full closed contour and return.
inline void Cycle::CompleteContourWithAdditional(const Input& input) noexcept
{
    const bool ball=NCG76OrbitContour::IsBallRadial(request_.geometry);
    const bool ballFinish=ball&&feedback_.nominalPhase==Phase::ContourFinish&&
        feedback_.layerIndex+1U==NCG76OrbitContour::FinishLegCount(request_.geometry);
    if((!request_.additionalUs&&!request_.orbitInspectionRounds)||request_.geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
       !NCG76OrbitContour::FinishEnabled(request_.geometry)||leg_.speed!=0.0||
       leg_.position!=leg_.length||output_.commandMCS!=request_.geometry.endMCS||!AtCommand(input.actualMCS)||
       (feedback_.nominalPhase==Phase::ContourNominal?feedback_.layerIndex!=Detail::NominalWorkEndIndex(request_.geometry):
            !ballFinish&&(feedback_.nominalPhase!=Phase::ReturnCenter||feedback_.layerIndex!=0U)))
    {Fail(Fault::Numeric);return;}
    if(!gap_.enabled||!input.gapValid||!std::isfinite(input.signedGapSpeedMmMin))
    {Fail(Fault::SourceLost);return;}
    if(input.signedGapSpeedMmMin<=0.0){
        machiningTime_.additionalPause=NCMachiningTime::PauseReason::Gap;
        StartSettle(Phase::Settle,SettleAction::TimeCheck,input);return;
    }
    if(orbitInspection_.active){CompleteOrbitInspectionSweep(input);return;}
    if(!request_.additionalUs||(machiningTime_.additionalStarted&&machiningTime_.additionalSatisfied)){
        if(request_.orbitInspectionRounds){(void)BeginOrbitInspectionSweep(input);return;}
        feedback_.phase=Phase::Complete;leg_.speed=leg_.accelerationNow=0.0;RefreshOutput();return;
    }
    machiningTime_.additionalStarted=true;machiningTime_.additionalSweeping=true;
    machiningTime_.additionalPause=NCMachiningTime::PauseReason::Qualification;
    if(ball){
        previousLegValid_=false;feedback_.gapHistoryActive=false;feedback_.layerIndex=0U;
        (void)StartNominal(Phase::ContourFinish);return;
    }
    // Each completed H center-return is the same physical line as the
    // final native leg. Give it that earlier canonical identity only after bit-exact
    // endpoint, length and tangent proof. A history HOLD then has no wrapped
    // station and cannot turn a completed contour into a return chord.
    Point8 begin{},end{},center{};double length=0.0,prefix=0.0;Point3 direction{};
    bool canonical=NCG76OrbitContour::NominalLegAt(request_.geometry,Detail::NominalWorkEndIndex(request_.geometry),begin,end,center,length,prefix)&&
        std::memcmp(begin.data(),leg_.start.data(),sizeof(Point8))==0&&
        std::memcmp(end.data(),leg_.end.data(),sizeof(Point8))==0&&
        std::memcmp(&length,&leg_.length,sizeof(double))==0;
    if(canonical){
        for(unsigned a=0U;a<3U;++a)direction[a]=(end[a]-begin[a])/length;
        canonical=std::memcmp(direction.data(),leg_.direction.data(),sizeof(Point3))==0;
    }
    previousLegValid_=canonical;
    if(canonical){previousLeg_=leg_;previousPhase_=Phase::ContourNominal;previousLayer_=Detail::NominalWorkEndIndex(request_.geometry);}
    feedback_.layerIndex=0U;feedback_.gapHistoryActive=false;
    (void)StartNominal(Phase::CircleEntry);
}
}
