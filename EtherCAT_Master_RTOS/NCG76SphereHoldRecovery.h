#pragma once
// Included after Cycle's implementation. All state is persistent and bounded;
// the immutable history belongs to the current RT parent, never old authority.
namespace NCG76SphereCycle
{
inline bool Cycle::RecoveryTotal(const NCG76SphereCycle::Geometry& g,double& total) const noexcept
{
    NCG76SphereRetreat::Span span{};
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::SphericalSpiral){
        if(!NCG76SphereRetreat::GetSpan(g,NCG76SphereRetreat::Stage::ReturnCenter,0U,span))return false;
        total=span.end;return true;
    }
    if(g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour)return NCG76SphereRetreat::ContourTotal(g,total);
    const bool sphere=g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere;
    if(!NCG76SphereRetreat::GetSpan(g,sphere?NCG76SphereRetreat::Stage::AdvanceCenter:
        NCG76SphereRetreat::Stage::InitialDepth,sphere?g.circleLayerCount-1U:0U,span))return false;
    total=span.end;return std::isfinite(total)&&total>=0.0;
}
inline const NCG76SphereCycle::Geometry& Cycle::RecoveryGeometry(unsigned ordinal) const noexcept
{return ordinal==recovery_.historyCount?request_.geometry:recovery_.history[ordinal];}
// A stopped interior scalar can round onto a canonical station endpoint.
// Exact coordinate aliases may retain that endpoint station. A distinct point
// may use only a proved conservative station floor; the saved leg, scalar
// progress and physical command remain unchanged in either case.
inline bool ResolveStoppedRecoveryStation(const Geometry& geometry,NCG76SphereRetreat::Stage stage,
    unsigned layer,double progress,double length,double speed,const Point8& anchor,double& station,
    unsigned pieceIndex=NCG76SphereRetreat::NoPiece) noexcept
{
    if(!Detail::Positive(length)||!std::isfinite(progress)||progress<0.0||progress>length||
       !std::isfinite(speed)||speed!=0.0||!Detail::Finite(anchor))return false;
    const double fraction=progress/length;
    if(!(fraction>0.0&&fraction<1.0))return false;
    NCG76SphereRetreat::Span span{};
    if(!NCG76SphereRetreat::GetSpan(geometry,stage,layer,span,pieceIndex))return false;
    const double rounded=span.start+(span.end-span.start)*fraction;
    const bool atStart=rounded==span.start,atEnd=rounded==span.end;
    if(!atStart&&!atEnd)return false;
    const double residual=atStart?progress:length-progress;
    const double endpointStation=atStart?span.start:span.end;
    const double interiorStation=std::nextafter(endpointStation,atStart?
        std::numeric_limits<double>::infinity():-std::numeric_limits<double>::infinity());
    const double stationUlp=std::fabs(interiorStation-endpointStation);
    const double budget=geometry.arithmeticErrorBoundMm;
    if(!Detail::Positive(budget)||budget>NCG76SphereRuntimeGeometry::MaximumArithmeticErrorMm||
       !Detail::Positive(stationUlp)||!std::isfinite(residual)||residual<0.0||
       residual>(std::min)(budget,stationUlp))return false;
    Point8 endpoint{},interior{},center{};
    if(!NCG76SphereRetreat::Evaluate(geometry,span,atStart?0.0:1.0,endpoint,center)||
       !NCG76SphereRetreat::Evaluate(geometry,span,fraction,interior,center))return false;
    if(std::memcmp(endpoint.data(),interior.data(),sizeof(Point8))==0&&
       std::memcmp(endpoint.data(),anchor.data(),sizeof(Point8))==0)
    {station=endpointStation;return true;}
    // There is no preceding canonical distance at an aliased start. Only an
    // end can lend its strictly interior floor to a distinct physical point.
    if(!atEnd||!(interiorStation>span.start&&interiorStation<span.end))return false;
    const double infinity=std::numeric_limits<double>::infinity();
    const bool boundedCurve=(NCG76OrbitContour::HasGrowingPolygon(geometry)||NCG76OrbitContour::IsBallMeridian(geometry))&&
        NCG76SphereRetreat::IsContourCurve(geometry,stage,layer);
    double floor=0.0,mappedResidualUpper=0.0;
    if(!NCG76SphereRetreat::ConservativeEndStation(span,length,residual,boundedCurve,floor,mappedResidualUpper)||
       (boundedCurve&&span.end-floor>budget))return false;
    Point8 projected{};
    if(!NCG76SphereRetreat::Evaluate(geometry,span,
        NCG76SphereRetreat::Fraction(span,floor),projected,center))return false;
    // Scalar ordering is proved at the representable floor. Native coordinate
    // reconstruction has its own already-admitted arithmetic error budget;
    // a station ULP is not a bound on three separately rounded XYZ axes.
    const double projectionBudget=budget;
    double projection=0.0;
    bool mixedNativeLine=false;
    if(geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line)
        for(unsigned axis=3U;axis<6U;++axis)
            mixedNativeLine=mixedNativeLine||geometry.endMCS[axis]!=geometry.startMCS[axis];
    for(const Point8* candidate:{&endpoint,&interior,&projected}){
        if(mixedNativeLine){
            // EDM384: a line station is a millimetre metric over configured
            // linear axes. Its C/U/V components may be millimetres or degrees;
            // compare their own native arithmetic bounds, never a mixed norm.
            const auto& identity=geometry.frame.translation.axisIdentity;
            if(!Detail::Positive(geometry.travelMm))return false;
            for(unsigned axis=0U;axis<8U;++axis){
                const double delta=axis<6U?geometry.endMCS[axis]-geometry.startMCS[axis]:0.0;
                if(axis>=6U||!identity.exists[axis]||delta==0.0){
                    if(std::memcmp(&(*candidate)[axis],&anchor[axis],sizeof(double))!=0)return false;
                    continue;
                }
                const double ratio=std::fabs(delta/geometry.travelMm);
                const double nativeError=NCG76SphereRuntimeGeometry::NativeAxisErrorBound(geometry,axis);
                const double error=std::fabs((*candidate)[axis]-anchor[axis]);
                if(!Detail::Positive(ratio)||!std::isfinite(nativeError)||nativeError<0.0||!std::isfinite(error))return false;
                const double nativeSpan=std::nextafter(projectionBudget*ratio,infinity);
                const double nativeBudget=std::nextafter(nativeSpan+nativeError,infinity);
                if(!std::isfinite(nativeBudget)||error>nativeBudget)return false;
                // Only the part beyond independent native-coordinate rounding
                // consumes the scalar station budget. Upper-round before adding
                // the mapped residual so ordering cannot gain extra distance.
                const double excess=error>nativeError?(error-nativeError)/ratio:0.0;
                const double upper=excess==0.0?0.0:std::nextafter(std::nextafter(excess,infinity),infinity);
                if(!std::isfinite(upper)||upper>projectionBudget)return false;
                projection=(std::max)(projection,upper);
            }
        }else{
            if(std::memcmp(candidate->data()+3U,anchor.data()+3U,5U*sizeof(double))!=0)return false;
            Point3 error{};for(unsigned axis=0U;axis<3U;++axis)error[axis]=(*candidate)[axis]-anchor[axis];
            if(!Detail::Finite(error))return false;
            const double norm=Detail::Norm(error);
            const double upper=norm==0.0?0.0:std::nextafter(std::nextafter(norm,infinity),infinity);
            if(!std::isfinite(upper)||upper>projectionBudget)return false;
            projection=(std::max)(projection,upper);
        }
    }
    const double combinedUpper=std::nextafter(projection+mappedResidualUpper,infinity);
    if(!std::isfinite(combinedUpper)||combinedUpper>budget)return false;
    station=floor;return true;
}
inline bool Cycle::RecoveryStation(Phase phase,unsigned layer,const Leg& leg,double& station) const noexcept
{
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&request_.geometry.travelMm==0.0)
    {station=0.0;return true;}
    if(!Detail::IsNominal(phase)||!Detail::Positive(leg.length))return false;
    const auto stage=RecoveryNominalStage(phase);
    const unsigned piece=phase==Phase::Orbit?leg.boundaryPiece:NCG76SphereRetreat::NoPiece;
    if(NCG76SphereRetreat::Station(request_.geometry,stage,layer,leg.position/leg.length,station,piece))return true;
    if(feedback_.gapHistoryActive)return false;
    const Point8& anchor=(feedback_.flushCheckpointSaved||returnGapWork_.active)?savedAnchor_:output_.commandMCS;
    return ResolveStoppedRecoveryStation(request_.geometry,stage,layer,
        leg.position,leg.length,leg.speed,anchor,station,piece);
}
inline bool Cycle::ConfigureHoldRecovery(const NCHoldRecovery::Config& config,std::uint32_t declaredCount,
    const NCG76SphereCycle::Geometry* completedOldestFirst,std::uint32_t completedCount) noexcept
{
    if(declaredCount>15U||completedCount>15U||(completedCount&&!completedOldestFirst))return false;
    if(completedCount&&NCG76SphereRuntimeGeometry::Detail::Overlap(this,sizeof(*this),
        completedOldestFirst,sizeof(*completedOldestFirst)*completedCount))return false;
    for(unsigned i=0U;i<completedCount;++i)
        if(!NCG76SphereRuntimeGeometry::Valid(completedOldestFirst[i]))return false;
    if(!ConfigureHoldRecoveryAdmitted(config,declaredCount,completedOldestFirst,completedCount))return false;
    // Standalone admission has only its supplied travel envelope. Production
    // Motion uses the private admitted entry and supplies independent installed
    // inspection bounds through its separate private setter.
    (void)ConfigureInspectionTravel(request_.travelMin,request_.travelMax,request_.travelMask&7U);
    return true;
}
inline bool Cycle::ConfigureHoldRecoveryAdmitted(const NCHoldRecovery::Config& config,std::uint32_t declaredCount,
    const NCG76SphereCycle::Geometry* completedOldestFirst,std::uint32_t completedCount) noexcept
{
    if(!initialized_||!output_.active||recovery_.enabled||feedback_.holdActive||declaredCount>15U||
       completedCount>15U||(completedCount&&!completedOldestFirst)||feedback_.phase!=Phase::Settle||leg_.position!=0.0||leg_.speed!=0.0)
        return false;
    if(!NCHoldRecovery::Valid(config))return false;
    if(completedCount&&NCG76SphereRuntimeGeometry::Detail::Overlap(this,sizeof(*this),
        completedOldestFirst,sizeof(*completedOldestFirst)*completedCount))return false;
    for(unsigned i=0U;i<completedCount;++i){
        const auto& g=completedOldestFirst[i];double total=0.0;
        if(!g.valid||g.version!=NCG76SphereRuntimeGeometry::Version||!RecoveryTotal(g,total)||
           !SameNCTranslationSnapshot(g.frame.translation,request_.geometry.frame.translation))return false;
        const auto& next=i+1U==completedCount?request_.geometry:completedOldestFirst[i+1U];
        if(std::memcmp(g.endMCS.data(),next.startMCS.data(),sizeof(Point8))!=0)return false;
        for(unsigned a=0U;a<8U;++a){
            if(a>=3U){
                const bool owned=a<6U&&request_.geometry.frame.translation.axisIdentity.exists[a]&&
                    !(request_.concurrentSpindleMask&(1U<<a));
                if(!owned&&(g.startMCS[a]!=request_.geometry.startMCS[a]||
                           g.endMCS[a]!=request_.geometry.startMCS[a]))return false;
                // Curves keep their own rotary posture. A preceding coordinated
                // line may have brought the electrode to a different posture.
                if(g.kind!=NCG76SphereRuntimeGeometry::Kind::Line&&g.startMCS[a]!=g.endMCS[a])return false;
            }
            if((request_.travelMask&(1U<<a))&&(g.boundsMinMCS[a]<request_.travelMin[a]||g.boundsMaxMCS[a]>request_.travelMax[a]))return false;
        }
    }
    recovery_.retreatConfigured=true;recovery_.config=config;recovery_.history=completedOldestFirst;recovery_.historyCount=completedCount;
    recovery_.enabled=true;feedback_.holdRecoveryEnabled=true;feedback_.holdRecoveryPhase=1U;
    feedback_.holdDeclaredCount=declaredCount;feedback_.holdAvailableCount=completedCount;
    feedback_.holdEffectiveCount=(std::min)(declaredCount,completedCount);
    recovery_.targetOrdinal=completedCount-feedback_.holdEffectiveCount;
    feedback_.inspectionTraceValid=true;
    recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
    return true;
}
// A non-line parent normally parks every auxiliary axis at its entry value.
// Adopt another value only from this session's admitted HOLD/GAP history.
inline bool Cycle::AdmitsAuxiliaryReplayOutput(unsigned axis,double* nativeError) const noexcept
{
    if(axis<3U||axis>=6U||!initialized_||!output_.active||output_.faulted||
       feedback_.fault!=Fault::None||feedback_.session!=request_.session||
       !request_.geometry.frame.translation.axisIdentity.exists[axis]||
       (request_.concurrentSpindleMask&(1U<<axis)))return false;
    using S=RecoveryStage;
    const auto& r=recovery_;
    const NCG76SphereCycle::Geometry* history=nullptr;
    bool atRetreatAnchor=false;
    const Leg* sourceLeg=&leg_;
    if(r.active&&r.captured&&r.history&&r.ordinal>=r.targetOrdinal&&r.ordinal<r.historyCount){
        const auto& parent=r.history[r.ordinal];
        if(r.evaluationGeometry==&parent)history=&parent;
        else if(!r.evaluationGeometry&&r.ordinal==r.targetOrdinal&&r.retreatAnchor==parent.startMCS){
            // Inspection and requalification can continue at a historical pose.
            // These legs only move XYZ; the parked rotary value must be exact.
            const auto stage=(r.stage==S::Paused||r.stage==S::PauseSettle||r.stage==S::PauseBraking)?
                r.pausedStage:r.stage;
            if(stage==S::Held||stage==S::HeldRequalify||stage==S::Jog||stage==S::JogStopping||
               stage==S::JogSettle||stage==S::JogReturn){history=&parent;atRetreatAnchor=true;}
        }
    }
    // A timed wash may borrow a completed parent with a different C/U/V
    // posture. Only its actual leg, or its verified parked HOLD point, owns it.
    if(!history){
        const auto* borrowed=BorrowedFlushGeometry();
        if(borrowed&&(!r.active||!r.captured||r.evaluationGeometry==borrowed))history=borrowed;
        else if(borrowed&&r.active&&r.captured&&feedback_.holdRoute==HoldRoute::CapturedPoint&&
                output_.commandMCS[axis]==r.processPoint[axis]&&
                output_.velocityNative[axis]==0.0&&output_.accelerationNative[axis]==0.0){
            history=borrowed;sourceLeg=&r.sourceLeg;
        }
    }
    if(!history&&previousPrimitiveLegActive_&&feedback_.gapHistoryActive&&
       (!r.evaluationGeometry||r.evaluationGeometry==&previousPrimitive_))history=&previousPrimitive_;
    if(!history)return false;
    const double bound=NCG76SphereRuntimeGeometry::NativeAxisErrorBound(*history,axis);
    if(!std::isfinite(bound)||bound<0.0)return false;
    const double position=output_.commandMCS[axis],velocity=output_.velocityNative[axis];
    const double acceleration=output_.accelerationNative[axis];
    if(atRetreatAnchor||history->startMCS[axis]==history->endMCS[axis]){
        if(position!=history->startMCS[axis]||velocity!=0.0||acceleration!=0.0)return false;
    }else{
        if(history->kind!=NCG76SphereRuntimeGeometry::Kind::Line||sourceLeg->circle||
           !Detail::Positive(sourceLeg->length)||!std::isfinite(sourceLeg->position)||
           sourceLeg->position<0.0||sourceLeg->position>sourceLeg->length)return false;
        const double low=history->boundsMinMCS[axis], high=history->boundsMaxMCS[axis];
        if(sourceLeg->start[axis]<low-bound||sourceLeg->start[axis]>high+bound||
           sourceLeg->end[axis]<low-bound||sourceLeg->end[axis]>high+bound)return false;
        const double ratio=(sourceLeg->end[axis]-sourceLeg->start[axis])/sourceLeg->length;
        const double expected=sourceLeg->position==0.0?sourceLeg->start[axis]:sourceLeg->position==sourceLeg->length?
            sourceLeg->end[axis]:sourceLeg->start[axis]+sourceLeg->position*ratio;
        if(position!=expected||velocity!=ratio*sourceLeg->speed||acceleration!=ratio*sourceLeg->accelerationNow)return false;
    }
    if(nativeError)*nativeError=bound;
    return true;
}
inline bool Cycle::ConfigureInspectionTravel(const Point8& minimum,const Point8& maximum,std::uint32_t mask) noexcept
{
    if(!recovery_.enabled||recovery_.active)return false;
    recovery_.inspectionTravelReady=false;
    if(mask!=7U)return false;
    for(unsigned a=0U;a<3U;++a)
        if(!std::isfinite(minimum[a])||!std::isfinite(maximum[a])||minimum[a]>=maximum[a]||
           !std::isfinite(maximum[a]-minimum[a]))return false;
    recovery_.inspectionMinimum=minimum;recovery_.inspectionMaximum=maximum;
    recovery_.inspectionTravelReady=true;return true;
}
inline bool Cycle::InspectionTravelAvailable() const noexcept
{
    if(!recovery_.enabled||!recovery_.inspectionTravelReady)return false;
    for(unsigned a=0U;a<3U;++a)
        if(!std::isfinite(output_.commandMCS[a])||output_.commandMCS[a]<recovery_.inspectionMinimum[a]||
           output_.commandMCS[a]>recovery_.inspectionMaximum[a])return false;
    return true;
}
inline bool Cycle::IsInspectionTravelActive() const noexcept
{
    if(!recovery_.active||!recovery_.inspectionTravelReady)return false;
    using S=RecoveryStage;const auto stage=recovery_.stage;
    return stage==S::Jog||stage==S::JogStopping||stage==S::JogSettle||stage==S::JogReturn||
        (stage==S::Held&&recovery_.inspectionCount>0U)||
        ((stage==S::PauseBraking||stage==S::PauseSettle||stage==S::Paused)&&recovery_.pausedStage==S::JogReturn);
}
inline void Cycle::RefreshRecoveryFeedback() noexcept
{
    feedback_.holdRecoveryEnabled=recovery_.enabled;
    feedback_.holdRecoveryPaused=IsHoldRecoveryPaused();
    feedback_.inspectionTraceCount=recovery_.inspectionCount;
    if(output_.faulted||feedback_.fault!=Fault::None){feedback_.holdRecoveryPhase=10U;return;}
    if(!recovery_.active){feedback_.holdRecoveryPhase=1U;feedback_.inspectionJogActive=false;return;}
    if(recovery_.captured){
        feedback_.nominalProgressMm=recovery_.sourceFeedback.nominalProgressMm;
        feedback_.nominalLengthMm=recovery_.sourceFeedback.nominalLengthMm;
        feedback_.nominalPieceIndex=recovery_.sourceFeedback.nominalPieceIndex;
        feedback_.previousParentHistoryActive=recovery_.sourceFeedback.previousParentHistoryActive;
        feedback_.previousParentProgressMm=recovery_.sourceFeedback.previousParentProgressMm;
        feedback_.previousParentLengthMm=recovery_.sourceFeedback.previousParentLengthMm;
    }else if(!feedback_.flushCheckpointSaved&&!feedback_.gapHistoryActive&&!returnGapWork_.active){
        feedback_.nominalProgressMm=leg_.position;feedback_.nominalLengthMm=leg_.length;
    }
    feedback_.holdActive=true;feedback_.gapApplied=false;
    using S=RecoveryStage;
    const auto stage=recovery_.stage;
    feedback_.inspectionJogActive=stage==S::Jog||stage==S::JogStopping||stage==S::JogSettle;
    feedback_.holdRecoveryPhase=stage==S::Capture||stage==S::HeldRequalify?2U:
        stage==S::Held||stage==S::Paused||stage==S::PauseSettle?4U:
        stage==S::Jog||stage==S::JogStopping||stage==S::JogSettle?5U:
        stage==S::JogReturn?6U:stage==S::Forward?7U:
        stage==S::BridgeInLines||stage==S::BridgeInPath||stage==S::Restore?8U:
        stage==S::PauseBraking?2U:3U;
}
inline bool Cycle::StartRecoveryLine(const Point8& end,bool returning,Phase phase) noexcept
{
    if(!InsideTravel(end)){Fail(Fault::TravelLimit);return false;}
    recovery_.trackingWaitSeconds=0.0;
    const auto& c=recovery_.config;
    const bool jog=recovery_.stage==RecoveryStage::JogReturn;
    const double feed=jog?c.jogRecoveryFeedMmMin:returning?c.resumeFeedMmMin:c.retreatFeedMmMin;
    const double acc=jog?c.jogAccelSeconds:returning?c.resumeAccelSeconds:c.retreatAccelSeconds;
    const double dec=jog?c.jogDecelSeconds:returning?c.resumeDecelSeconds:c.retreatDecelSeconds;
    Leg next{};
    if(!InitializeLine(end,next))return false;
    next.speedLimit=(std::min)(feed/60.0,request_.velocityCapMmS);
    next.acceleration=(std::min)(request_.accelerationMmS2,next.speedLimit/acc);
    next.deceleration=(std::min)(request_.decelerationMmS2,next.speedLimit/dec);
    if(!Detail::Positive(next.speedLimit)||!LimitNativeLine(next)||!StartProfile(next)){Fail(Fault::Numeric);return false;}
    leg_=next;recovery_.evaluationGeometry=nullptr;feedback_.phase=phase;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
}
inline bool LocateHoldSpan(const Geometry& g,const NCG76BallFlushRoute::Route* ballRoute,
    const NCG76CenterB2Route::Route* centerRoute,double station,bool reverse,
    NCG76SphereRetreat::Span& nominal,NCG76SphereRetreat::Span& local) noexcept
{
    if(centerRoute)return NCG76CenterB2Route::SpanAt(g,*centerRoute,station,reverse,nominal,local);
    if(ballRoute)return NCG76BallFlushRoute::SpanAt(g,*ballRoute,station,reverse,nominal,local);
    if(!NCG76SphereRetreat::Locate(g,station,reverse,nominal))return false;
    local=nominal;return true;
}
inline const NCG76CenterB2Route::Route* Cycle::ActiveCenterHoldRoute(const NCG76SphereCycle::Geometry& g) const noexcept
{
    if(&g!=&request_.geometry)return nullptr;
    if(centerHoldRouteBound_)return &centerHoldRoute_;
    return IssuedCenterB2Wash()?&centerB2Route_:nullptr;
}
inline double HoldNominalFraction(const NCG76CenterB2Route::Route* centerRoute,
    const NCG76SphereRetreat::Span& nominal,const NCG76SphereRetreat::Span& local,double station) noexcept
{
    // P50's current-layer center may be only partway down the original entry.
    return centerRoute?NCG76CenterB2Route::NominalFraction(*centerRoute,nominal,local,station):
        NCG76SphereRetreat::Fraction(local,station);
}
inline bool IsPhysicalB2PrimitiveArc(const Request& request,const Geometry& geometry) noexcept
{
    return request.physicalZManual&&request.retreatMode==2U&&
        geometry.kind==NCG76SphereRuntimeGeometry::Kind::Arc;
}
inline double PhysicalB2ArcTrackingWindowMm(const NCHoldRecovery::Config& config,double positionTolerance) noexcept
{
    return (std::min)(NCHoldRecovery::EffectiveTrackingWindowMm(config,positionTolerance),positionTolerance);
}
inline bool Cycle::StartRecoveryPath(const NCG76SphereCycle::Geometry& g,double fromStation,double toStation,bool returning) noexcept
{
    using namespace NCG76SphereRetreat;
    if(fromStation==toStation)return false;
    recovery_.trackingWaitSeconds=0.0;
    const bool reverse=toStation<fromStation;
    // Borrowed radial blocks retain only the centerline. Their old spokes
    // are outside this issued wash and cannot become a HOLD/START shortcut.
    if(recovery_.borrowedFlushSource&&NCG76SphereRetreat::UsesRadialClearance(g)){
        Point8 end{};
        if(!PreviousFlushPoint(g,toStation,end)){Fail(Fault::Numeric);return false;}
        if(returning&&recovery_.ordinal==recovery_.sourceOrdinal&&toStation==recovery_.nominalStation)
            end=recovery_.processPoint;
        recovery_.legStartStation=fromStation;recovery_.legEndStation=toStation;
        const bool ok=StartRecoveryLine(end,returning);recovery_.evaluationGeometry=&g;return ok;
    }
    // A ball wash retains only the approached hub and its selected arm.
    // Other completed NC parents keep their own full history coordinates.
    Span span{},local{};
    const auto* ballRoute=(BallHubWash() && &g==&request_.geometry)?&ballHoldRoute_:nullptr;
    const auto* centerRoute=ActiveCenterHoldRoute(g);
    if(!LocateHoldSpan(g,ballRoute,centerRoute,fromStation,reverse,span,local)){Fail(Fault::Numeric);return false;}
    const double finish=reverse?(std::max)(toStation,local.start):(std::min)(toStation,local.end);
    const double from=HoldNominalFraction(centerRoute,span,local,fromStation);
    const double to=HoldNominalFraction(centerRoute,span,local,finish);
    Point8 end{},center{};
    if(!Evaluate(g,span,to,end,center)||!(reverse?finish<fromStation:finish>fromStation)){Fail(Fault::Numeric);return false;}
    if(centerRoute&&(finish==centerRoute->lead||
       (centerRoute->spiral&&centerRoute->reverseRing&&finish==centerRoute->lead+centerRoute->spoke))&&
       !NCG76CenterB2Route::PointAt(g,*centerRoute,finish,end)){
        Fail(Fault::Numeric);return false;
    }
    if(recovery_.stage==RecoveryStage::Forward&&recovery_.ordinal==recovery_.sourceOrdinal&&finish==recovery_.nominalStation)
        end=recovery_.nominalAnchor;
    if(recovery_.stage==RecoveryStage::BridgeOutPath&&finish==recovery_.bridgeEndStation)end=recovery_.nominalAnchor;
    if(recovery_.stage==RecoveryStage::BridgeInPath&&finish==recovery_.bridgeStartStation)end=recovery_.processPoint;
    recovery_.legStartStation=fromStation;recovery_.legEndStation=finish;
    double angleStart=0.0,angleEnd=0.0,radius=0.0;unsigned circleLayer=0U;
    double curveFrom=0.0,curveTo=0.0;
    const bool growthCurve=ContinuousCurveRange(g,span,from,to,curveFrom,curveTo);
    if(!growthCurve&&!ArcParameters(g,span,angleStart,angleEnd,radius,circleLayer)){
        const bool ok=StartRecoveryLine(end,returning);recovery_.evaluationGeometry=&g;return ok;
    }
    const auto& c=recovery_.config;
    const double feed=returning?c.resumeFeedMmMin:c.retreatFeedMmMin;
    const double acc=returning?c.resumeAccelSeconds:c.retreatAccelSeconds;
    const double dec=returning?c.resumeDecelSeconds:c.retreatDecelSeconds;
    Leg next{};
    if(growthCurve){
        if(!InitializeGrowth(next,g,CurveLayer(g,span.stage,span.layer),curveFrom,curveTo,end)){Fail(Fault::Numeric);return false;}
    }else{
        next.circle=true;next.circleLayer=circleLayer;next.boundaryPiece=span.pieceIndex;
        next.start=output_.commandMCS;next.end=end;next.center=center;
        next.circleStartAngle=angleStart+from*(angleEnd-angleStart);
        next.circleEndAngle=angleStart+to*(angleEnd-angleStart);next.length=std::fabs(to-from)*span.length;
    }
    double budget=0.5*(std::min)(request_.accelerationMmS2,request_.decelerationMmS2);
    if(feedback_.holdRoute==HoldRoute::RetainedProcessPath&&
       (IsPhysicalOrbit(request_)||IsPhysicalB2PrimitiveArc(request_,g))){
        // On a small arc the configured HOLD ramps must accommodate both
        // the change in path speed and the change in tangent direction.
        const double configuredSpeed=(std::min)(feed/60.0,request_.velocityCapMmS);
        budget=(std::min)(budget,0.5*configuredSpeed/(std::max)(acc,dec));
    }
    double curvatureSpeed=0.0;
    if(growthCurve){
        const bool polygon=next.polygonGrowth.length>0.0;
        const double curvature=polygon?next.polygonGrowth.curvatureBound:ContinuousCurveCurvatureBound(g,next.growthLayer);
        if(!std::isfinite(curvature)||curvature<0.0||(!polygon&&curvature==0.0)){
            Fail(Fault::Numeric);return false;
        }
        curvatureSpeed=curvature>0.0?std::sqrt(budget)/std::sqrt(curvature):request_.velocityCapMmS;
    }else curvatureSpeed=Detail::ArcCurvatureSpeed(g,radius,budget);
    next.speedLimit=(std::min)((std::min)(feed/60.0,request_.velocityCapMmS),curvatureSpeed);
    next.acceleration=(std::min)(budget,next.speedLimit/acc);next.deceleration=(std::min)(budget,next.speedLimit/dec);
    if(!InsideTravel(end)||!Detail::Positive(next.length)||!Detail::Positive(next.speedLimit)||!LimitNativeLine(next,&g)||!StartProfile(next)){Fail(Fault::Numeric);return false;}
    leg_=next;recovery_.evaluationGeometry=&g;feedback_.phase=Phase::RecoveryMove;
    output_.velocityNative.fill(0.0);output_.accelerationNative.fill(0.0);RefreshOutput();return true;
}
inline bool UsesPoleB2Hold(const Request& r) noexcept
{
    return r.retreatMode==2U&&NCG76CenterB2Route::SupportsBallArm(r.geometry);
}
inline bool UsesStoppedHoldCapture(const Request& r) noexcept
{
    return IsPhysicalOrbit(r)||NCG76SphereRetreat::BallHubWash(r.geometry,r.retreatMode)||
        NCG76SphereRetreat::LayeredSphereWash(r.geometry,r.retreatMode)||UsesPoleB2Hold(r);
}
inline bool Cycle::BeginRecoveryHold(const Input& input) noexcept
{
    const bool captureStoppedPath=UsesStoppedHoldCapture(request_);
    if(!captureStoppedPath&&feedback_.phase==Phase::GapHistorySettle&&settleAction_==SettleAction::EnterGapHistory){
        feedback_.gapHistoryActive=false;feedback_.phase=feedback_.nominalPhase;
    }
    if(!(Detail::IsNominal(feedback_.phase)||feedback_.phase==Phase::ReturnGapMachining||feedback_.phase==Phase::Settle||feedback_.phase==Phase::FlushBrake||
         feedback_.phase==Phase::FlushSettle||Detail::IsFlushMotionPhase(feedback_.phase)||
         feedback_.phase==Phase::GapHistory||feedback_.phase==Phase::GapHistorySettle||
         (captureStoppedPath&&machiningTime_.totalExpired&&(feedback_.phase==Phase::TimeLimitBrake||
          feedback_.phase==Phase::TimeLimitSettle||feedback_.phase==Phase::TimedHistoryReturn||
          feedback_.phase==Phase::TimedReturnCenter))))return false;
    feedback_.holdRoute=HoldRoute::Unselected;
    centerHoldRouteBound_=false;
    recovery_.active=true;recovery_.captured=false;recovery_.stage=RecoveryStage::Capture;
    recovery_.sourceOrdinal=recovery_.historyCount;recovery_.borrowedFlushSource=false;
    recovery_.rewindToHeldAnchor=false;
    recovery_.sourcePhase=feedback_.phase;recovery_.sourceAction=settleAction_;
    recovery_.sourceFeedback=feedback_;recovery_.inspectionCount=0U;
    feedback_.holdSequence=input.holdSequence;feedback_.holdActive=true;feedback_.inspectionTraceValid=true;
    if(leg_.speed!=0.0){recovery_.brakingCapture=true;return StartBrake(Phase::RecoveryBrake);}
    return CaptureRecoveryStop(input);
}
inline bool Cycle::PhysicalStoppedStation(double& station,bool contourApproachOnly) noexcept
{
    using namespace NCG76SphereRetreat;
    const auto& g=request_.geometry;
    const auto phase=recovery_.sourcePhase;
    const auto action=recovery_.sourceAction;
    const bool washCapture=feedback_.flushActive&&!feedback_.flushCheckpointSaved&&
        (phase==Phase::FlushBrake||(phase==Phase::FlushSettle&&action==SettleAction::CaptureFlush));
    // A pending send is not a wash completion. HOLD can still use a proved
    // B2 return span. RestoreRecoveryCheckpoint rearms its fresh-send floor.
    const bool b2Return=returnGapWork_.b2RootAnchor>0.0&&returnGapWork_.active&&
        returnGapWork_.returnPhase==Phase::FlushPathReturn;
    if(machiningTime_.totalExpired||(returnGapAwaitingSend_&&!b2Return)||previousPrimitiveLegActive_)return false;
    if(contourApproachOnly&&(g.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
        returnGapWork_.active||(feedback_.flushActive&&!washCapture)||feedback_.flushCheckpointSaved))return false;
    const bool pathSettle=phase==Phase::FlushSettle&&(action==SettleAction::NextFlushLeg||
        action==SettleAction::RestoreAfterFlush||action==SettleAction::ReturnGapPrevious);
    const bool pathStroke=phase==Phase::FlushPathRetreat||phase==Phase::FlushPathReturn||pathSettle;
    if(BallHubWash()&&(feedback_.flushCheckpointSaved||returnGapWork_.active))
        ballHoldRoute_=ballFlushRoute_;
    if(feedback_.flushCheckpointSaved&&b2Return&&returnGapWork_.b2WashActive){
        // This rewash may already have crossed the preceding return span.
        // Its current path leg owns the live station after braking.
        if(!feedback_.flushActive||!returnGapWork_.washing||!pathStroke)return false;
        station=feedback_.flushPathStationMm;
    }else if(returnGapWork_.active){
        // A local GAP wash can reverse the current leg. Project the stopped
        // point onto its original B2 return span, rather than rewinding from
        // the saved machining anchor (which can be ahead of the electrode).
        const auto& path=returnGapWork_.pathLeg;
        const bool localWash=returnGapWork_.washing&&feedback_.flushActive&&(washCapture||
            (feedback_.flushCheckpointSaved&&(phase==Phase::FlushLift||phase==Phase::FlushReturn||
            (phase==Phase::FlushSettle&&action==SettleAction::NextFlushLeg))));
        const bool work=!returnGapWork_.washing&&(phase==Phase::ReturnGapMachining||
            (phase==Phase::FlushSettle&&(action==SettleAction::ReturnGapContinue||action==SettleAction::ReturnGapPrevious)));
        if((!work&&!localWash)||returnGapWork_.returnPhase!=Phase::FlushPathReturn||!Detail::Positive(path.length))return false;
        double progress=0.0,speed=0.0,acceleration=0.0;
        if(!ProjectReturnLeg(path,progress,speed,acceleration))return false;
        station=progress==path.length?flushPathLegEnd_:
            flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*(progress/path.length);
    }else if(feedback_.flushCheckpointSaved){
        // A dwell on a center-based wash has no retained B2 path station.
        if(EffectiveFlushRouteMode()!=2U||!feedback_.flushActive||!pathStroke)return false;
        station=feedback_.flushPathStationMm;
    }else{
        // EnterGapHistory still owns the current nominal leg until its stopped
        // dwell completes. After that transition the physical leg is the
        // preceding span, including its actual quadrant piece when present.
        const bool enteringHistory=phase==Phase::GapHistorySettle&&action==SettleAction::EnterGapHistory;
        const bool history=feedback_.gapHistoryActive&&!enteringHistory;
        if(feedback_.gapHistoryActive){
            const bool knownWash=washCapture&&EffectiveFlushRouteMode()==2U&&SameParentHistoryFlushAvailable(leg_);
            if(!previousLegValid_||!(phase==Phase::GapHistory||enteringHistory||knownWash||
               (phase==Phase::GapHistorySettle&&action==SettleAction::RestoreGapHistory)))return false;
        }else{
            const bool nominalSettle=phase==Phase::Settle&&(action==SettleAction::BeginNominal||
                action==SettleAction::NextNominal||action==SettleAction::TimeCheck);
            if(!(phase==feedback_.nominalPhase||nominalSettle||washCapture))return false;
        }
        const auto nominal=history?previousPhase_:feedback_.nominalPhase;
        const auto layer=history?previousLayer_:feedback_.layerIndex;
        if(contourApproachOnly&&(nominal!=Phase::ContourNominal||layer>=Detail::NominalWorkEndIndex(g)))return false;
        // Freeze the branch from the stopped nominal leg, including its ray
        // identity at a common pole or antipode. An issued wash already owns
        // its own route and reaches this point through the branches above.
        const bool poleB2=UsesPoleB2Hold(request_);
        if(poleB2||(g.kind==NCG76SphereRuntimeGeometry::Kind::Sphere&&
           (request_.retreatMode==2U||LayeredSphereWash()))){
            const auto piece=nominal==Phase::Orbit?leg_.boundaryPiece:NoPiece;
            Point8 mapped{};
            centerHoldRouteBound_=NCG76CenterB2Route::Bind(g,RecoveryNominalStage(nominal),layer,piece,
                leg_.position,leg_.length,centerHoldRoute_,station,feedback_.completedLayers>layer)&&
                NCG76CenterB2Route::PointAt(g,centerHoldRoute_,station,mapped)&&
                NCG76OrbitContour::Detail::SameFixed(mapped,recovery_.processPoint)&&
                NCG76OrbitContour::Detail::Distance(mapped,recovery_.processPoint)<=g.arithmeticErrorBoundMm;
            if(centerHoldRouteBound_)return true;
            // On the initial axial lead the native span is the whole visited
            // prefix. A surface stroke needs an identified branch to rewind.
            if(poleB2&&nominal!=Phase::InitialDepth&&
               !(nominal==Phase::ContourNominal&&layer==0U))return false;
        }
        if(BallHubWash()){
            bool axial=false,outward=false;
            if(!NCG76BallFlushRoute::Bind(g,RecoveryNominalStage(nominal),layer,ballHoldRoute_,axial,outward)||
               !NCG76BallFlushRoute::Cursor(ballHoldRoute_,axial,outward,leg_.position,leg_.length,station))return false;
        }else if(!RecoveryStation(nominal,layer,leg_,station)){
            if(!history||EffectiveFlushRouteMode()!=2U||!SameParentHistoryFlushAvailable(leg_)||
               !ResolveStoppedRecoveryStation(g,RecoveryNominalStage(nominal),layer,leg_.position,leg_.length,
                   leg_.speed,recovery_.processPoint,station,nominal==Phase::Orbit?leg_.boundaryPiece:NoPiece))return false;
        }
    }
    // The reverse walker must start on the very branch that the stopped
    // command occupies. An XYZ crossing alone never selects a path station.
    if(station==0.0)return recovery_.processPoint==g.startMCS;
    Span span{};Point8 mapped{},center{};
    if(const auto* centerRoute=ActiveCenterHoldRoute(g)){
        if(!NCG76CenterB2Route::PointAt(g,*centerRoute,station,mapped))return false;
    }else if(BallHubWash()){
        if(!NCG76BallFlushRoute::PointAt(g,ballHoldRoute_,station,mapped))return false;
    }else if(!Locate(g,station,true,span)||station<span.start||station>span.end||
             !Evaluate(g,span,Fraction(span,station),mapped,center))return false;
    if(!NCG76OrbitContour::Detail::SameFixed(mapped,recovery_.processPoint))return false;
    Point3 delta{};
    for(unsigned a=0U;a<3U;++a)delta[a]=mapped[a]-recovery_.processPoint[a];
    return Detail::Finite(delta)&&Detail::Norm(delta)<=g.arithmeticErrorBoundMm;
}
inline bool Cycle::PrepareHoldOnCenterReturn() noexcept
{
    const bool flat=NCG76OrbitContour::IsZeroDepthExpansion(request_.geometry);
    const auto mode=flat?EffectiveFlushRouteMode():request_.retreatMode;
    const bool tangent=flat&&mode==0U;
    const auto phase=recovery_.sourcePhase;
    if((!tangent&&mode!=3U&&mode!=4U)||machiningTime_.totalExpired||
       recovery_.targetOrdinal!=recovery_.historyCount||returnGapAwaitingSend_||
       !returnGapWork_.active||returnGapWork_.washing||feedback_.flushActive||feedback_.flushCheckpointSaved||
       !(phase==Phase::ReturnGapMachining||
         (phase==Phase::FlushSettle&&recovery_.sourceAction==SettleAction::ReturnGapContinue)))return false;

    const auto& path=returnGapWork_.pathLeg;
    const auto& point=recovery_.processPoint;
    const auto& fixed=request_.geometry.startMCS;
    const bool fromCenter=returnGapWork_.returnPhase==Phase::FlushFromCenter;
    const bool knownLeg=fromCenter?!tangent&&path.start==flushWaypoint_&&path.end==savedAnchor_:
        returnGapWork_.returnPhase==Phase::FlushReturn&&path.start==flushTop_&&
        path.end==(tangent?savedAnchor_:flushWaypoint_);
    if(!knownLeg||path.circle||leg_.start!=path.start||leg_.end!=path.end||leg_.speed!=0.0||
       !NCG76OrbitContour::Detail::SameFixed(point,fixed)||!NCG76OrbitContour::Detail::SameFixed(path.start,fixed)||
       !NCG76OrbitContour::Detail::SameFixed(flushTop_,fixed)||
       !InsideTravel(point)||!InsideTravel(path.start)||!InsideTravel(flushTop_))return false;
    double position=0.0,speed=0.0,acceleration=0.0;
    if(point!=path.start&&point!=path.end&&
       (!ProjectReturnLeg(path,position,speed,acceleration)||speed!=0.0))return false;

    // Reverse the proved prefix of the active return, then the previous
    // centerline leg. Both lead to the same clearance point already visited.
    if(point!=path.start)recovery_.bridgePoints[recovery_.bridgeCount++]=path.start;
    if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=flushTop_)
        recovery_.bridgePoints[recovery_.bridgeCount++]=flushTop_;
    recovery_.nominalStation=0.0;
    recovery_.retreatAnchor=flushTop_;
    return true;
}
// Verify the stopped native point against a specific admitted straight leg.
// Its endpoints retain the identity supplied by the caller.
inline bool OnStoppedLineSegment(const Point8& a,const Point8& b,const Point8& p,double budget) noexcept
{
    if(!NCG76OrbitContour::Detail::SameFixed(a,p)||!NCG76OrbitContour::Detail::SameFixed(b,p)||
       !Detail::Finite(p)||!Detail::Positive(budget))return false;
    if(p==a||p==b)return true;
    Point3 displacement{},direction{};
    for(unsigned i=0U;i<3U;++i){direction[i]=b[i]-a[i];displacement[i]=p[i]-a[i];}
    const double length=Detail::Norm(direction);
    if(!Detail::Positive(length))return false;
    for(double& v:direction)v/=length;
    const double along=NCG76SphereRuntimeGeometry::Detail::Dot(displacement,direction);
    if(!std::isfinite(along)||along< -budget||along>length+budget)return false;
    for(unsigned i=0U;i<3U;++i)displacement[i]-=direction[i]*along;
    return Detail::Norm(displacement)<=budget;
}
inline bool Cycle::PrepareHoldOnIssuedFlush() noexcept
{
    const unsigned mode=EffectiveFlushRouteMode();
    const bool tangent=mode==0U&&NCG76OrbitContour::IsZeroDepthExpansion(request_.geometry);
    if((!tangent&&mode!=3U&&mode!=4U)||recovery_.targetOrdinal!=recovery_.historyCount||
       returnGapWork_.active||returnGapAwaitingSend_||
       !feedback_.flushActive||!feedback_.flushCheckpointSaved||
       feedback_.flushOrigin!=static_cast<std::uint8_t>(FlushOrigin::Periodic)||
       leg_.circle||leg_.speed!=0.0||!Detail::Positive(leg_.length))return false;
    // An issued wash can come from a parked GAP predecessor in this contour.
    // Require the same history proof used to seal the original wash route.
    if(feedback_.gapHistoryActive&&
       (savedPhase_!=previousPhase_||!SameParentHistoryFlushAvailable(savedLeg_)))return false;

    // Match the issued leg in NextFlushLeg, including a stopped dwell at its
    // endpoint. Equal waypoints are coalesced by the normal flush planner.
    constexpr Phase phases[]={Phase::FlushToCenter,Phase::FlushLift,Phase::FlushReturn,Phase::FlushFromCenter};
    const Point8* points[]={&savedAnchor_,&flushWaypoint_,&flushTop_,&flushWaypoint_,&savedAnchor_};
    const auto index=flushRouteIndex_;
    if(index>=(tangent?2U:4U))return false;
    const Phase issuedPhase=tangent?(index==0U?Phase::FlushLift:Phase::FlushReturn):phases[index];
    const Point8& issuedStart=tangent?(index==0U?savedAnchor_:flushTop_):*points[index];
    const Point8& issuedEnd=tangent?(index==0U?flushTop_:savedAnchor_):*points[index+1U];
    const auto& point=recovery_.processPoint;
    const auto phase=recovery_.sourcePhase;
    const bool atDwell=phase==Phase::FlushSettle&&recovery_.sourceAction==SettleAction::NextFlushLeg&&
        point==leg_.end&&leg_.position==leg_.length;
    const auto budget=request_.geometry.arithmeticErrorBoundMm;
    if((phase!=issuedPhase&&!atDwell)||leg_.start!=issuedStart||leg_.end!=issuedEnd||
       !OnStoppedLineSegment(leg_.start,leg_.end,point,budget)||
       !InsideTravel(point)||(!tangent&&!InsideTravel(flushWaypoint_))||!InsideTravel(flushTop_))return false;

    // Finish or reverse the stopped leg toward the already planned clearance.
    // START reverses these same bridge segments before restoring the checkpoint.
    if(!tangent&&(index==0U||index==3U)&&point!=flushWaypoint_)
        recovery_.bridgePoints[recovery_.bridgeCount++]=flushWaypoint_;
    if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=flushTop_)
        recovery_.bridgePoints[recovery_.bridgeCount++]=flushTop_;
    recovery_.nominalStation=0.0;
    recovery_.retreatAnchor=flushTop_;
    return true;
}
// A live completion edit may reopen a joined outline after its final return.
// Match the actual reversed terminal line, without adding a fictitious entry
// station to the normal bottom loop.
inline bool Cycle::IsStoppedJoinedReentry() const noexcept
{
    const auto& g=request_.geometry;
    if(!NCG76SphereRuntimeGeometry::HasJoinedBottomContour(g)||machiningTime_.totalExpired||
       feedback_.flushActive||feedback_.flushCheckpointSaved||returnGapWork_.active||returnGapAwaitingSend_||
       feedback_.gapHistoryActive||previousPrimitiveLegActive_||feedback_.nominalPhase!=Phase::CircleEntry||
       !(recovery_.sourcePhase==Phase::CircleEntry||(recovery_.sourcePhase==Phase::Settle&&
           recovery_.sourceAction==SettleAction::NextNominal))||
       leg_.circle||leg_.speed!=0.0||!Detail::Positive(leg_.length)||
       !std::isfinite(leg_.position)||leg_.position<0.0||leg_.position>leg_.length)return false;
    Point8 rim{},center{},unused{};
    double length=0.0,prefix=0.0;
    const unsigned last=Detail::NominalWorkEndIndex(g);
    return NCG76OrbitContour::NominalLegAt(g,last,rim,center,unused,length,prefix)&&
        center==g.endMCS&&leg_.start==center&&leg_.end==rim&&
        OnStoppedLineSegment(center,rim,recovery_.processPoint,g.arithmeticErrorBoundMm);
}
inline bool Cycle::PrepareRadialHoldRoute() noexcept
{
    using namespace NCG76SphereRetreat;
    const auto& g=request_.geometry;
    const auto& point=recovery_.processPoint;
    Point8 hub{};
    double station=0.0;
    if(PhysicalStoppedStation(station,false)){
        if(station==0.0)hub=g.startMCS;
        else{
            Span span{};
            if(!Locate(g,station,true,span)||
               !RadialClearanceHub(g,span.stage,span.layer,Fraction(span,station),point,hub))return false;
        }
    }else if(IsStoppedJoinedReentry()){
        if(!RadialClearanceHub(g,Stage::CircleEntry,0U,leg_.position/leg_.length,point,hub))return false;
    }else if(EffectiveFlushRouteMode()>=3U&&(feedback_.flushCheckpointSaved||returnGapWork_.active)&&
       !leg_.circle&&savedCenter_==flushWaypoint_&&leg_.speed==0.0){
        // Nested E5 washes remain inside one already issued branch or one axis leg.
        const double budget=g.arithmeticErrorBoundMm;
        const auto sameLeg=[&](const Point8& a,const Point8& b) noexcept {
            return OnStoppedLineSegment(a,b,leg_.start,budget)&&OnStoppedLineSegment(a,b,leg_.end,budget)&&
                OnStoppedLineSegment(leg_.start,leg_.end,point,budget);
        };
        if(sameLeg(savedCenter_,flushTop_)){
            // A high E6 can carry the electrode beyond the block entry. Keep
            // that clearance on HOLD instead of feeding back toward the entry.
            if(!OnStoppedLineSegment(g.startMCS,savedCenter_,point,budget))return false;
            hub=point;
        }
        else if(sameLeg(savedCenter_,savedAnchor_))hub=savedCenter_;
        else return false;
    }else return false;
    if(!InsideTravel(point)||!InsideTravel(hub)||!InsideTravel(g.startMCS))return false;
    // Each admitted radial hub is reached on the centerline before any of its
    // rays are issued. At an axial cut the point itself lies on that prefix.
    if(point!=hub)recovery_.bridgePoints[recovery_.bridgeCount++]=hub;
    if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=g.startMCS)
        recovery_.bridgePoints[recovery_.bridgeCount++]=g.startMCS;
    recovery_.nominalStation=0.0;
    recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
    feedback_.holdRoute=HoldRoute::RetainedProcessPath;
    return true;
}
inline void Cycle::PreparePhysicalOrbitHoldRoute() noexcept
{
    const auto& geometry=request_.geometry;
    const auto& start=geometry.startMCS;
    const auto& end=geometry.endMCS;
    const auto& point=recovery_.processPoint;
    const auto& source=geometry.orbit.source;
    const double budget=geometry.arithmeticErrorBoundMm;
    // Keep the stopped position unless the traversed path or taper is proved.
    feedback_.holdRoute=HoldRoute::CapturedPoint;
    recovery_.retreatAnchor=point;
    // After D the cycle owns a single drain/exit path, even if an issued
    // radial wash still has a known hub. Pause that leg at the stopped point;
    // a fresh START restores the same leg before completing the timed exit.
    if(!recovery_.retreatConfigured||machiningTime_.totalExpired)return;
    if(BallHubWash()||IssuedCenterB2Wash()||LayeredSphereWash()||UsesPoleB2Hold(request_)){
        if(PhysicalStoppedStation(recovery_.nominalStation,false)){
            recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
            feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        }
        return;
    }
    const bool flat=NCG76OrbitContour::IsZeroDepthExpansion(geometry);
    if(NCG76SphereRetreat::UsesRadialClearance(geometry)){
        if(flat&&(PrepareHoldOnIssuedFlush()||PrepareHoldOnCenterReturn()))
            feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        else (void)PrepareRadialHoldRoute();
        return;
    }
    const bool originalPathMode=request_.retreatMode==2U||flat;
    // Reuse the stopped station of a proven contour instead of inferring an
    // unvisited move to its center.
    if(PhysicalStoppedStation(recovery_.nominalStation,!originalPathMode)){
        recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
        feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        return;
    }
    if(originalPathMode&&IsStoppedJoinedReentry()){
        // Reverse the active entry to the previous terminal center, then
        // rewind that completed path. START replays the same two portions.
        if(!RecoveryTotal(geometry,recovery_.nominalStation))return;
        if(point!=end)recovery_.bridgePoints[recovery_.bridgeCount++]=end;
        recovery_.nominalAnchor=end;
        recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
        feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        return;
    }
    if(PrepareHoldOnIssuedFlush()||PrepareHoldOnCenterReturn()){
        feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        return;
    }
    if(originalPathMode||
       geometry.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour||
       recovery_.targetOrdinal!=recovery_.historyCount||
       !NCG76OrbitContour::IsAngleTaperContour(geometry)||
       feedback_.flushActive||feedback_.flushCheckpointSaved||returnGapWork_.active||
       returnGapAwaitingSend_||feedback_.gapHistoryActive||previousPrimitiveLegActive_||
       !(Detail::IsNominal(recovery_.sourcePhase)||(recovery_.sourcePhase==Phase::Settle&&
         (recovery_.sourceAction==SettleAction::BeginNominal||recovery_.sourceAction==SettleAction::NextNominal)))||
       !Detail::Positive(budget)||
       !NCG76OrbitContour::Detail::SameFixed(start,end)||
       !NCG76OrbitContour::Detail::SameFixed(point,start)||
       !InsideTravel(start)||!InsideTravel(point))return;
    Point8 coneStart=start;
    if(NCG76OrbitContour::HasTaperLead(geometry)&&
       !NCG76OrbitContour::EndpointAt(geometry,1U,coneStart))return;
    if(NCG76OrbitContour::ModeP(geometry)!=11U){
        // A straight side at full depth and its apex define one face of the
        // programmed pyramid. Reuse the admitted rotated MCS side; a J-mask
        // connector through the center is not a side of that face.
        if(feedback_.nominalPhase!=Phase::ContourFinish||leg_.circle||
           !OnStoppedLineSegment(start,end,coneStart,budget)||!InsideTravel(coneStart))return;
        if(NCG76SphereRuntimeGeometry::QuadrantRestricted(geometry)){
            NCG76QuadrantGeometry::Piece piece{};
            if(!NCG76QuadrantGeometry::PieceAtKnown(NCG76OrbitContour::ModeP(geometry),
                source.polygonSides,source.shapeAngleDeg,geometry.quadrantMask,feedback_.layerIndex,
                geometry.arcCenterMCS[0],piece)||!piece.perimeter)return;
        }
        Point8 sideStart{},sideEnd{},center{};
        double length=0.0,prefix=0.0;
        if(!NCG76OrbitContour::FinishLegAt(geometry,feedback_.layerIndex,sideStart,sideEnd,
               center,length,prefix)||center!=end||leg_.start!=sideStart||leg_.end!=sideEnd||
           !OnStoppedLineSegment(sideStart,sideEnd,point,budget))return;
        recovery_.bridgePoints[recovery_.bridgeCount++]=coneStart;
    }else{
        // Verify the cone in its frozen native frame, including a tilted or
        // mirrored axis. The radial displacement must belong to that cone.
        Point3 axis{},radial{},fromConeToEnd{},fromStartToPoint{};
        if(!NCG76OrbitContour::CenterFlushAxis(geometry,axis)||
           !OnStoppedLineSegment(start,end,coneStart,budget)||!InsideTravel(coneStart))return;
        for(unsigned a=0U;a<3U;++a){
            radial[a]=point[a]-coneStart[a];
            fromConeToEnd[a]=end[a]-coneStart[a];
            fromStartToPoint[a]=point[a]-start[a];
        }
        using NCG76SphereRuntimeGeometry::Detail::Dot;
        const double grow=Dot(fromConeToEnd,axis);
        const double depth=Dot(radial,axis);
        const double depthFromStart=Dot(fromStartToPoint,axis);
        for(unsigned a=0U;a<3U;++a)radial[a]-=axis[a]*depth;
        const double radius=Detail::Norm(radial);
        if(!Detail::Positive(grow)||!std::isfinite(radius)||!std::isfinite(depth)||
           !std::isfinite(depthFromStart)||radius>geometry.radiusMm+budget||
           depthFromStart< -budget||depth>grow+budget)return;
        if(radius>budget){
            const double expectedDepth=radius*(grow/geometry.radiusMm);
            // Only a point on the programmed taper can join its apex.
            if(!Detail::Positive(expectedDepth)||depth<=0.0||std::fabs(depth-expectedDepth)>budget)return;
            recovery_.bridgePoints[recovery_.bridgeCount++]=coneStart;
        }else if(depth>budget)return; // Keep only the axial lead above the apex.
    }
    if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=start)
        recovery_.bridgePoints[recovery_.bridgeCount++]=start;
    // The bridge replaces the current parent's reverse/forward contour.
    // Its exact stopped endpoint is restored only after fresh START.
    recovery_.nominalStation=0.0;
    recovery_.retreatAnchor=start;
    feedback_.holdRoute=HoldRoute::TaperCenterline;
}
inline bool Cycle::CaptureRecoveryStop(const Input& input) noexcept
{
    using S=RecoveryStage;
    const auto sourcePhase=recovery_.sourcePhase;
    if(!BorrowedFlushGeometry()&&feedback_.flushCheckpointSaved&&EffectiveFlushRouteMode()==2U&&
       (sourcePhase==Phase::FlushPathRetreat||sourcePhase==Phase::FlushPathReturn)){
        feedback_.flushPathStationMm=leg_.position==leg_.length?flushPathLegEnd_:
            flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*(leg_.length==0.0?1.0:leg_.position/leg_.length);
    }
    feedback_.phase=sourcePhase;RefreshOutput();
    recovery_.sourceLeg=leg_;recovery_.sourceFeedback=feedback_;recovery_.sourceFeedback.phase=sourcePhase;
    recovery_.processPoint=output_.commandMCS;recovery_.nominalAnchor=output_.commandMCS;
    recovery_.bridgeGeometry=nullptr;recovery_.bridgeCount=1U;recovery_.bridgePoints[0]=output_.commandMCS;
    if(const auto* borrowed=BorrowedFlushGeometry()){
        // This leg is already on a previous parent's issued clearance path.
        // Its ordinal and local station survive a full HOLD/START cycle.
        if(!feedback_.flushActive||!feedback_.flushCheckpointSaved||!Detail::Positive(leg_.length)||
           leg_.speed!=0.0||!std::isfinite(leg_.position)||leg_.position<0.0||leg_.position>leg_.length||
           previousFlush_.ordinal>=recovery_.historyCount||&RecoveryGeometry(previousFlush_.ordinal)!=borrowed)
        {Fail(Fault::HoldCapture);return false;}
        const double fraction=leg_.position/leg_.length;
        const double station=leg_.position==leg_.length?previousFlush_.end:
            previousFlush_.start+(previousFlush_.end-previousFlush_.start)*fraction;
        Point8 mapped{};
        if(!PreviousFlushPoint(*borrowed,station,mapped)){Fail(Fault::HoldCapture);return false;}
        for(unsigned axis=0U;axis<8U;++axis){
            const double bound=axis<6U?NCG76SphereRuntimeGeometry::NativeAxisErrorBound(*borrowed,axis):0.0;
            if(!std::isfinite(bound)||std::fabs(mapped[axis]-output_.commandMCS[axis])>
                bound+(axis<3U?borrowed->arithmeticErrorBoundMm:0.0)){Fail(Fault::HoldCapture);return false;}
        }
        recovery_.borrowedFlushSource=true;recovery_.sourceOrdinal=previousFlush_.ordinal;
        recovery_.nominalStation=station;recovery_.retreatAnchor=recovery_.processPoint;
        feedback_.holdRoute=HoldRoute::CapturedPoint;
        if(!machiningTime_.totalExpired&&recovery_.retreatConfigured&&recovery_.targetOrdinal<=recovery_.sourceOrdinal){
            recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
            feedback_.holdRoute=HoldRoute::RetainedProcessPath;
        }
        recovery_.captured=true;recovery_.brakingCapture=false;recovery_.stage=S::Capture;
        StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);
        return !output_.faulted;
    }
    if(UsesStoppedHoldCapture(request_)){
        PreparePhysicalOrbitHoldRoute();
        recovery_.captured=true;recovery_.brakingCapture=false;recovery_.stage=S::Capture;
        StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);
        return !output_.faulted;
    }
    feedback_.holdRoute=HoldRoute::RetainedProcessPath;
    Phase nominalPhase=feedback_.nominalPhase;const Leg* nominal=&leg_;
    if(returnGapWork_.active){nominal=&savedLeg_;nominalPhase=savedPhase_;}
    else if(feedback_.gapHistoryActive)nominal=&historyNominalLeg_;
    else if(feedback_.flushCheckpointSaved)nominal=&savedLeg_;
    if(!RecoveryStation(nominalPhase,feedback_.layerIndex,*nominal,recovery_.nominalStation)){Fail(Fault::Numeric);return false;}
    NCG76SphereRetreat::Span nominalSpan{};Point8 center{};
    if(request_.geometry.kind==NCG76SphereRuntimeGeometry::Kind::Line&&request_.geometry.travelMm==0.0)
        recovery_.nominalAnchor=request_.geometry.startMCS;
    else{
        const auto stage=RecoveryNominalStage(nominalPhase);
        if(!NCG76SphereRetreat::GetSpan(request_.geometry,stage,feedback_.layerIndex,nominalSpan,
            nominalPhase==Phase::Orbit?nominal->boundaryPiece:NCG76SphereRetreat::NoPiece)||
           !NCG76SphereRetreat::Evaluate(request_.geometry,nominalSpan,nominal->position/nominal->length,recovery_.nominalAnchor,center))
        {Fail(Fault::Numeric);return false;}
    }
    if(feedback_.flushCheckpointSaved||returnGapWork_.active)recovery_.nominalAnchor=savedAnchor_;
    else if(!feedback_.gapHistoryActive)recovery_.nominalAnchor=recovery_.processPoint;
    if(returnGapWork_.active){
        if(returnGapWork_.returnPhase==Phase::FlushPathReturn){
            double p=0.0,v=0.0,a=0.0;
            if(!ProjectReturnLeg(returnGapWork_.pathLeg,p,v,a)){Fail(Fault::Numeric);return false;}
            recovery_.bridgeGeometry=&request_.geometry;
            recovery_.bridgeStartStation=flushPathLegStart_+(flushPathLegEnd_-flushPathLegStart_)*(p/returnGapWork_.pathLeg.length);
            recovery_.bridgeEndStation=recovery_.nominalStation;
        }else{
            // Every bridge point is on the original bounded return route.
            // Inner washes only visit a prefix of this same current leg.
            const auto& corner=returnGapWork_.pathLeg.end;
            if(corner!=recovery_.processPoint&&corner!=recovery_.nominalAnchor)
                recovery_.bridgePoints[recovery_.bridgeCount++]=corner;
            if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=recovery_.nominalAnchor)
                recovery_.bridgePoints[recovery_.bridgeCount++]=recovery_.nominalAnchor;
        }
    }else if(feedback_.gapHistoryActive){
        recovery_.bridgeGeometry=previousPrimitiveLegActive_?&previousPrimitive_:&request_.geometry;
        if(previousPrimitiveLegActive_){
            recovery_.bridgeStartStation=leg_.position;recovery_.bridgeEndStation=previousPrimitive_.travelMm;
        }else{
            const auto stage=RecoveryNominalStage(previousPhase_);
            if(!NCG76SphereRetreat::Station(request_.geometry,stage,previousLayer_,leg_.position/leg_.length,
                recovery_.bridgeStartStation,previousPhase_==Phase::Orbit?leg_.boundaryPiece:NCG76SphereRetreat::NoPiece))
            {Fail(Fault::Numeric);return false;}
            recovery_.bridgeEndStation=recovery_.nominalStation;
        }
    }else if(feedback_.flushActive&&feedback_.flushCheckpointSaved&&EffectiveFlushRouteMode()==2U){
        recovery_.bridgeGeometry=&request_.geometry;recovery_.bridgeStartStation=feedback_.flushPathStationMm;
        recovery_.bridgeEndStation=feedback_.flushAnchorStationMm;
    }else if(feedback_.flushActive&&feedback_.flushCheckpointSaved){
        const bool side=EffectiveFlushRouteMode()>=3U&&
            (sourcePhase==Phase::FlushLift||sourcePhase==Phase::FlushReturn||
             (sourcePhase==Phase::FlushSettle&&(flushRouteIndex_==1U)));
        if(side&&output_.commandMCS!=flushWaypoint_)recovery_.bridgePoints[recovery_.bridgeCount++]=flushWaypoint_;
        if(recovery_.bridgePoints[recovery_.bridgeCount-1U]!=recovery_.nominalAnchor)
            recovery_.bridgePoints[recovery_.bridgeCount++]=recovery_.nominalAnchor;
    }
    recovery_.captured=true;recovery_.brakingCapture=false;
    recovery_.ordinal=recovery_.sourceOrdinal;recovery_.pathStation=recovery_.nominalStation;
    recovery_.retreatAnchor=RecoveryGeometry(recovery_.targetOrdinal).startMCS;
    recovery_.stage=S::Capture;StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);return !output_.faulted;
}
inline void Cycle::DriveRecoveryPath(const Input& input,bool returning) noexcept
{
    using S=RecoveryStage;
    // Zero-length parents remain counted, but require no invented physical leg.
    for(unsigned hops=0U;hops<17U;++hops){
        const auto& g=RecoveryGeometry(recovery_.ordinal);double total=0.0;
        // The active parent returns only to the stopped station. Read the
        // complete path length solely for an intervening historical parent.
        if(returning&&recovery_.ordinal!=recovery_.sourceOrdinal&&
           !(recovery_.borrowedFlushSource?PreviousFlushTotal(g,total):RecoveryTotal(g,total))){Fail(Fault::Numeric);return;}
        const double target=returning&&recovery_.ordinal==recovery_.sourceOrdinal?recovery_.nominalStation:returning?total:0.0;
        if(recovery_.pathStation!=target){
            (void)StartRecoveryPath(g,recovery_.pathStation,target,returning);return;
        }
        if(!returning){
            if(recovery_.ordinal==recovery_.targetOrdinal){
                if(output_.commandMCS!=recovery_.retreatAnchor){Fail(Fault::Numeric);return;}
                recovery_.evaluationGeometry=nullptr;recovery_.stage=S::Held;
                recovery_.rewindToHeldAnchor=false;
                feedback_.phase=Phase::HeldAtStart;heldStartFloor_=input.startSequence;RefreshOutput();return;
            }
            --recovery_.ordinal;
            const auto& previous=RecoveryGeometry(recovery_.ordinal);
            if(!(recovery_.borrowedFlushSource?PreviousFlushTotal(previous,recovery_.pathStation):
                RecoveryTotal(previous,recovery_.pathStation))){Fail(Fault::Numeric);return;}
        }else{
            if(recovery_.ordinal==recovery_.sourceOrdinal){
                if(recovery_.bridgeGeometry&&recovery_.bridgeStartStation!=recovery_.bridgeEndStation){
                    recovery_.stage=S::BridgeInPath;recovery_.pathStation=recovery_.bridgeEndStation;
                    (void)StartRecoveryPath(*recovery_.bridgeGeometry,recovery_.pathStation,recovery_.bridgeStartStation,true);return;
                }
                if(recovery_.bridgeCount>1U){
                    recovery_.stage=S::BridgeInLines;recovery_.bridgeIndex=recovery_.bridgeCount-1U;
                    (void)StartRecoveryLine(recovery_.bridgePoints[recovery_.bridgeIndex-1U],true);return;
                }
                RestoreRecoveryCheckpoint(input);return;
            }
            ++recovery_.ordinal;recovery_.pathStation=0.0;
        }
    }
    Fail(Fault::Numeric);
}
inline void Cycle::RestoreRecoveryCheckpoint(const Input& input) noexcept
{
    if(output_.commandMCS!=recovery_.processPoint){Fail(Fault::Numeric);return;}
    const auto hold=feedback_.holdSequence,resume=feedback_.resumeSequence,tick=feedback_.tick;
    const auto route=feedback_.holdRoute;
    const auto requalifications=feedback_.heldRequalificationSequence;
    feedback_=recovery_.sourceFeedback;feedback_.holdSequence=hold;feedback_.resumeSequence=resume;feedback_.tick=tick;
    feedback_.holdRoute=route;
    if(UsesStoppedHoldCapture(request_)){
        feedback_.heldRequalificationSequence=requalifications;
        if(returnGapAwaitingSend_)returnGapHandoffTick_=input.tick;
    }
    leg_=recovery_.sourceLeg;leg_.speed=leg_.accelerationNow=0.0;
    recovery_.active=false;recovery_.stage=RecoveryStage::None;recovery_.evaluationGeometry=nullptr;
    feedback_.holdActive=false;feedback_.held=false;feedback_.gapApplied=false;feedback_.inspectionJogActive=false;
    if(Detail::IsSettling(recovery_.sourcePhase)){
        StartSettle(recovery_.sourcePhase,recovery_.sourceAction,input);return;
    }
    if(recovery_.sourcePhase==Phase::TimeLimitBrake&&machiningTime_.totalExpired){
        StartSettle(Phase::TimeLimitSettle,SettleAction::TimedStop,input);return;
    }
    if(recovery_.sourcePhase==Phase::FlushBrake){
        StartSettle(Phase::FlushSettle,SettleAction::CaptureFlush,input);return;
    }
    if(!StartProfile(leg_)){Fail(Fault::Numeric);return;}
    feedback_.phase=recovery_.sourcePhase;
    if(Detail::IsFlushMotionPhase(feedback_.phase)&&!ConfigureFlushProfile(feedback_.phase))return;
    RefreshOutput();
}
inline bool Cycle::RewindRecoveryReturn(const Input& input) noexcept
{
    using S=RecoveryStage;
    if(!recovery_.rewindToHeldAnchor||machiningTime_.totalExpired||leg_.speed!=0.0)return false;

    const auto& point=output_.commandMCS;
    if(recovery_.pausedStage==S::BridgeInLines){
        const auto index=recovery_.bridgeIndex;
        if(index==0U||index>=recovery_.bridgeCount||leg_.circle||
           leg_.start!=recovery_.bridgePoints[index]||leg_.end!=recovery_.bridgePoints[index-1U]||
           !OnStoppedLineSegment(leg_.start,leg_.end,point,request_.geometry.arithmeticErrorBoundMm))return false;
        // The reverse remainder leads to this already traversed waypoint.
        // BridgeOutLines then visits the rest of the original retreat corners.
        recovery_.stage=S::BridgeOutLines;
        if(point==recovery_.bridgePoints[index])ContinueRecovery(input);
        else (void)StartRecoveryLine(recovery_.bridgePoints[index],false);
        return true;
    }

    // Rewind the stopped station of the exact inherited span. A new line to
    // the held anchor could skip corners or cut across a B2 arc.
    using namespace NCG76SphereRetreat;
    if(recovery_.pausedStage!=S::Forward||recovery_.ordinal<recovery_.targetOrdinal||
       recovery_.ordinal>recovery_.historyCount||!Detail::Positive(leg_.length)||
       !std::isfinite(leg_.position)||leg_.position<0.0||leg_.position>leg_.length)return false;
    const auto& g=RecoveryGeometry(recovery_.ordinal);
    const double from=recovery_.legStartStation,to=recovery_.legEndStation;
    const bool radialAxis=recovery_.borrowedFlushSource&&NCG76SphereRetreat::UsesRadialClearance(g);
    Span span{},local{};
    if(recovery_.evaluationGeometry!=&g||!std::isfinite(from)||!std::isfinite(to)||!(from<to))return false;
    const auto* ballRoute=(BallHubWash() && &g==&request_.geometry)?&ballHoldRoute_:nullptr;
    const auto* centerRoute=ActiveCenterHoldRoute(g);
    if(!radialAxis&&(!LocateHoldSpan(g,ballRoute,centerRoute,from,false,span,local)||to>local.end))return false;
    const double stopped=leg_.position==leg_.length?to:from+(to-from)*(leg_.position/leg_.length);
    if(!std::isfinite(stopped)||stopped<from||stopped>to||
       (stopped==from&&point!=leg_.start)||(stopped==to&&point!=leg_.end))return false;
    Point8 mapped{},center{};
    if(!(radialAxis?PreviousFlushPoint(g,stopped,mapped):
         Evaluate(g,span,HoldNominalFraction(centerRoute,span,local,stopped),mapped,center)))return false;
    Point3 error{};
    for(unsigned axis=0U;axis<3U;++axis)error[axis]=mapped[axis]-point[axis];
    if(!Detail::Finite(error)||Detail::Norm(error)>g.arithmeticErrorBoundMm)return false;
    for(unsigned axis=3U;axis<8U;++axis)
        if(std::fabs(mapped[axis]-point[axis])>NCG76SphereRuntimeGeometry::NativeAxisErrorBound(g,axis))return false;
    recovery_.pathStation=stopped;
    recovery_.stage=S::Retreat;
    DriveRecoveryPath(input,false);
    return true;
}
inline void Cycle::ContinueRecovery(const Input& input) noexcept
{
    using S=RecoveryStage;
    switch(recovery_.stage){
    case S::Capture:
        if(feedback_.holdRoute==HoldRoute::CapturedPoint){
            recovery_.stage=S::Held;feedback_.phase=Phase::HeldAtCapturedPoint;
            heldStartFloor_=input.startSequence;RefreshOutput();return;
        }
        if(recovery_.bridgeGeometry&&recovery_.bridgeStartStation!=recovery_.bridgeEndStation){
            recovery_.stage=S::BridgeOutPath;recovery_.pathStation=recovery_.bridgeStartStation;
            (void)StartRecoveryPath(*recovery_.bridgeGeometry,recovery_.pathStation,recovery_.bridgeEndStation,false);return;
        }
        if(recovery_.bridgeCount>1U){
            recovery_.stage=S::BridgeOutLines;recovery_.bridgeIndex=1U;
            (void)StartRecoveryLine(recovery_.bridgePoints[1U],false);return;
        }
        recovery_.stage=S::Retreat;recovery_.ordinal=recovery_.sourceOrdinal;recovery_.pathStation=recovery_.nominalStation;
        DriveRecoveryPath(input,false);return;
    case S::BridgeOutPath:
        recovery_.pathStation=recovery_.legEndStation;
        if(recovery_.pathStation!=recovery_.bridgeEndStation){
            (void)StartRecoveryPath(*recovery_.bridgeGeometry,recovery_.pathStation,recovery_.bridgeEndStation,false);return;
        }
        recovery_.stage=S::Retreat;recovery_.ordinal=recovery_.sourceOrdinal;recovery_.pathStation=recovery_.nominalStation;
        DriveRecoveryPath(input,false);return;
    case S::BridgeOutLines:
        if(++recovery_.bridgeIndex<recovery_.bridgeCount){(void)StartRecoveryLine(recovery_.bridgePoints[recovery_.bridgeIndex],false);return;}
        recovery_.stage=S::Retreat;recovery_.ordinal=recovery_.sourceOrdinal;recovery_.pathStation=recovery_.nominalStation;
        DriveRecoveryPath(input,false);return;
    case S::Retreat:case S::Forward:
        recovery_.pathStation=recovery_.legEndStation;DriveRecoveryPath(input,recovery_.stage==S::Forward);return;
    case S::BridgeInPath:
        recovery_.pathStation=recovery_.legEndStation;
        if(recovery_.pathStation!=recovery_.bridgeStartStation){
            (void)StartRecoveryPath(*recovery_.bridgeGeometry,recovery_.pathStation,recovery_.bridgeStartStation,true);return;
        }
        RestoreRecoveryCheckpoint(input);return;
    case S::BridgeInLines:
        if(--recovery_.bridgeIndex>0U){(void)StartRecoveryLine(recovery_.bridgePoints[recovery_.bridgeIndex-1U],true);return;}
        RestoreRecoveryCheckpoint(input);return;
    case S::HeldRequalify:case S::JogSettle:
        recovery_.stage=S::Held;recovery_.evaluationGeometry=nullptr;
        feedback_.phase=feedback_.holdRoute==HoldRoute::CapturedPoint?Phase::HeldAtCapturedPoint:Phase::HeldAtStart;
        heldStartFloor_=input.startSequence;RefreshOutput();return;
    case S::JogReturn:
        if(--recovery_.inspectionIndex>0U){
            const auto& next=recovery_.inspectionIndex==1U?recovery_.retreatAnchor:recovery_.inspectionPoints[recovery_.inspectionIndex-2U];
            (void)StartRecoveryLine(next,true,Phase::InspectionJogReturn);return;
        }
        recovery_.inspectionCount=0U;recovery_.stage=S::Forward;recovery_.ordinal=recovery_.targetOrdinal;recovery_.pathStation=0.0;
        DriveRecoveryPath(input,true);return;
    case S::PauseSettle:
        if(RewindRecoveryReturn(input))return;
        recovery_.rewindToHeldAnchor=false;
        recovery_.stage=S::Paused;
        feedback_.phase=IsPhysicalOrbit(request_)?Phase::HeldAtCapturedPoint:Phase::HeldAtStart;
        heldStartFloor_=input.startSequence;RefreshOutput();return;
    default:Fail(Fault::Numeric);return;
    }
}
inline bool Cycle::CanInspectionJog() const noexcept
{
    return recovery_.enabled&&recovery_.active&&recovery_.stage==RecoveryStage::Held&&InspectionTravelAvailable()&&
        feedback_.held&&feedback_.phase==Phase::HeldAtStart&&output_.stopped&&output_.zeroDemand&&
        feedback_.inspectionTraceValid&&recovery_.inspectionCount<recovery_.inspectionPoints.size();
}
inline bool Cycle::BeginInspectionJog(unsigned axis,double signedVelocityMmMin) noexcept
{
    if(!CanInspectionJog()||axis>=3U||!std::isfinite(signedVelocityMmMin)||signedVelocityMmMin==0.0)return false;
    const double end=signedVelocityMmMin>0.0?recovery_.inspectionMaximum[axis]:recovery_.inspectionMinimum[axis];
    if(!std::isfinite(end))return false;
    const double distance=std::fabs(end-output_.commandMCS[axis]);if(!Detail::Positive(distance))return false;
    Leg next{};next.start=next.end=output_.commandMCS;next.end[axis]=end;next.length=distance;
    next.direction[axis]=signedVelocityMmMin>0.0?1.0:-1.0;
    next.speedLimit=(std::min)(std::fabs(signedVelocityMmMin)/60.0,request_.velocityCapMmS);
    next.acceleration=(std::min)(request_.accelerationMmS2,next.speedLimit/recovery_.config.jogAccelSeconds);
    next.deceleration=(std::min)(request_.decelerationMmS2,next.speedLimit/recovery_.config.jogDecelSeconds);
    if(!Detail::Positive(next.speedLimit)||!Detail::Positive(next.acceleration)||!Detail::Positive(next.deceleration)||
       !LimitNativeLine(next))return false;
    recovery_.jogStart=output_.commandMCS;recovery_.inspectionFeed=next.speedLimit*60.0;
    recovery_.jogStop=false;recovery_.evaluationGeometry=nullptr;recovery_.stage=RecoveryStage::Jog;
    leg_=next;feedback_.phase=Phase::InspectionJog;RefreshOutput();return true;
}
inline bool Cycle::EndInspectionJog() noexcept
{
    if(!recovery_.enabled||!recovery_.active)return false;
    if(recovery_.stage==RecoveryStage::JogStopping||recovery_.stage==RecoveryStage::JogSettle)return true;
    if(recovery_.stage!=RecoveryStage::Jog)return false;
    recovery_.jogStop=true;recovery_.stage=RecoveryStage::JogStopping;feedback_.phase=Phase::InspectionJogBrake;RefreshOutput();return true;
}
inline void Cycle::StepRecoveryMove(const Input& input,double dt) noexcept
{
    // These lines join the captured machining point, swing origin and axis
    // start. Both directions must follow encoder feedback right up to the corner.
    const bool bridgeLines=recovery_.stage==RecoveryStage::BridgeOutLines||recovery_.stage==RecoveryStage::BridgeInLines;
    const bool retainedPath=feedback_.holdRoute==HoldRoute::RetainedProcessPath&&
        (recovery_.evaluationGeometry||bridgeLines);
    const bool taperBridge=feedback_.holdRoute==HoldRoute::TaperCenterline&&bridgeLines;
    const bool nativeArc=retainedPath&&leg_.circle&&recovery_.evaluationGeometry&&
        IsPhysicalB2PrimitiveArc(request_,*recovery_.evaluationGeometry);
    const bool pace=feedback_.phase==Phase::RecoveryMove&&
        (nativeArc||(IsPhysicalOrbit(request_)&&(retainedPath||taperBridge)));
    bool finished=false;
    if(pace){
        // A large general HOLD window can exceed the radius of a small arc.
        const double trackingWindow=nativeArc?PhysicalB2ArcTrackingWindowMm(recovery_.config,request_.positionToleranceMm):
            NCHoldRecovery::EffectiveTrackingWindowMm(recovery_.config,request_.positionToleranceMm);
        double maximumError=0.0;
        if(nativeArc){
            Point3 error{};
            for(unsigned axis=0U;axis<3U;++axis)error[axis]=output_.commandMCS[axis]-input.actualMCS[axis];
            maximumError=Detail::Norm(error);
        }else{
            for(unsigned axis=0U;axis<3U;++axis)
                maximumError=(std::max)(maximumError,std::fabs(output_.commandMCS[axis]-input.actualMCS[axis]));
        }
        const double room=trackingWindow-maximumError;
        const double deceleration=leg_.deceleration;
        const double longestTick=static_cast<double>(request_.maximumTickUs)*1.e-6;
        const double linearTerm=0.5*deceleration*(dt+longestTick);
        const double c=deceleration*(2.0*room-dt*leg_.speed);
        if(!std::isfinite(c)||!Detail::Positive(linearTerm)){Fail(Fault::Numeric);return;}
        // Reserve one complete trapezoidal step and the distance to stop
        // from its final speed. Reserve the last braking half-step at the
        // longest admitted tick: it can be longer than this callback.
        double target=0.0;
        if(c>0.0&&room>LegCoordinateError())
            target=c/(std::sqrt(linearTerm*linearTerm+c)+linearTerm);
        // The minimum measurable progress over a timeout may be smaller than
        // the position window when the operator requests a very slow ramp or feed.
        const double timeout=request_.settleTimeoutSeconds;
        const double ramp=(std::min)(leg_.acceleration,leg_.deceleration);
        const double reachableSpeed=(std::min)(leg_.speedLimit,ramp*timeout);
        const double progress=(std::min)(trackingWindow,
            reachableSpeed*(timeout-0.5*reachableSpeed/ramp));
        const double progressSpeed=progress/timeout;
        const double idealC=deceleration*(2.0*trackingWindow-dt*leg_.speed);
        const bool tooSlow=target<progressSpeed&&idealC>=progressSpeed*(progressSpeed+2.0*linearTerm);
        if(tooSlow&&recovery_.trackingWaitSeconds==0.0)recovery_.trackingWaitStation=leg_.position;
        // Reacquiring the inner half-window clears an earlier wait even at a
        // deliberate microfeed. Counts dithering at its outer edge cannot.
        if((tooSlow||recovery_.trackingWaitSeconds>0.0)&&maximumError>0.5*trackingWindow&&
           target<leg_.speedLimit&&leg_.position-recovery_.trackingWaitStation<progress){
            // A few counts of noise can free a tiny positive feed without
            // delivering useful progress. Keep timing through those samples.
            recovery_.trackingWaitSeconds+=dt;
            if(recovery_.trackingWaitSeconds>timeout){Fail(Fault::SettleTimeout);return;}
        }else recovery_.trackingWaitSeconds=0.0;
        const double trackingLimit=target;
        double approachLimit=-1.0;
        if(nativeArc||taperBridge||(retainedPath&&request_.retreatMode!=2U)){
            // Approach a change in direction or the saved machining point at
            // a speed that covers the remaining distance in at least one
            // physical settle window. The finite final band lets the ordinary
            // endpoint profile reach the exact target and prove standstill.
            const double arrivalSeconds=(std::max)(0.05,request_.minimumSettleSeconds);
            const double distance=(std::max)(request_.positionToleranceMm,leg_.length-leg_.position);
            approachLimit=distance/arrivalSeconds;
            target=(std::min)(target,approachLimit);
        }
        const double selected=(std::min)(leg_.speedLimit,target);
        recovery_.pace={input.tick,maximumError,trackingLimit,approachLimit,selected};
        if(!AdvanceGap(dt,60.0*selected,finished,true,false)){Fail(Fault::Numeric);return;}
    }else if(!AdvanceLeg(dt,false,finished)){Fail(Fault::Numeric);return;}
    if(finished)StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);
    RefreshOutput();
}
inline bool Cycle::RequalifyLateHeldClock(const Input& input) noexcept
{
    using S=RecoveryStage;
    if(!input.heldClockRequalificationAllowed||!input.physicalSettled||!input.zeroFinalSend||
       input.zeroSendTick!=lastTick_||input.physicalSequence<=lastPhysical_||input.physicalSequence-lastPhysical_!=1ULL||
       input.holdSequence!=lastHold_||input.startSequence<lastStart_||
       !IsPhysicalOrbit(request_)||!recovery_.active||!feedback_.holdActive||!feedback_.held||
       !IsHeldPhase(feedback_.phase)||!output_.stopped||!output_.zeroDemand||
       (recovery_.stage!=S::Held&&recovery_.stage!=S::Paused)||
       !InsideTravel(input.actualMCS)||!AtCommand(input.actualMCS)||
       feedback_.heldRequalificationSequence==(std::numeric_limits<std::uint64_t>::max)()||
       !Detail::IsBoundedHeldClockDelay(input.nowUs-lastNowUs_,request_.maximumTickUs)||
       !CanRemainTransportPaused(input.nowUs))return false;

    // This elapsed time counts against the watchdog only. No interpolation,
    // GAP work or START from the delayed sample may move the electrode.
    elapsed_+=static_cast<double>(input.nowUs-lastNowUs_)*1e-6;
    lastTick_=input.tick;lastNowUs_=input.nowUs;lastPhysical_=input.physicalSequence;
    lastStart_=input.startSequence;lastHoldLevel_=input.hold;
    heldStartFloor_=(std::max)(heldStartFloor_,input.startSequence);
    ++feedback_.heldRequalificationSequence;
    recovery_.stage=recovery_.stage==S::Paused?S::PauseSettle:S::HeldRequalify;
    StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);
    return true;
}
inline void Cycle::StepRecovery(const Input& input,double dt,double elapsedDt,bool holdEdge) noexcept
{
    using S=RecoveryStage;
    // A latched inspection interlock may keep the HOLD level high after the
    // initial edge. Consume every START seen behind that fence; releasing the
    // interlock cannot promote an already queued button into a fresh START.
    if(input.hold)heldStartFloor_=(std::max)(heldStartFloor_,input.startSequence);
    if(holdEdge){
        const bool operatorHold=input.holdSequence>feedback_.holdSequence;
        recovery_.trackingWaitSeconds=0.0;
        feedback_.holdSequence=input.holdSequence;heldStartFloor_=input.startSequence;
        // A level-only interlock still pauses motion. Additional operator
        // HOLDs while rewinding keep the same target instead of pausing again.
        if(!operatorHold)recovery_.rewindToHeldAnchor=false;
        if(!recovery_.rewindToHeldAnchor){
            const auto stage=recovery_.stage;
            const bool moving=feedback_.phase==Phase::RecoveryMove||feedback_.phase==Phase::InspectionJogReturn;
            const bool settling=feedback_.phase==Phase::RecoverySettle&&stage!=S::Capture&&
                stage!=S::JogSettle&&stage!=S::HeldRequalify&&stage!=S::PauseSettle;
            if(stage==S::Jog||stage==S::JogStopping)(void)EndInspectionJog();
            else if(moving||settling){
                recovery_.rewindToHeldAnchor=operatorHold&&UsesStoppedHoldCapture(request_)&&!machiningTime_.totalExpired&&
                    (stage==S::Forward||stage==S::BridgeInLines);
                recovery_.pausedStage=stage;
                recovery_.pausedMovePhase=stage==S::JogReturn?Phase::InspectionJogReturn:Phase::RecoveryMove;
                if(moving&&leg_.speed!=0.0){
                    recovery_.stage=S::PauseBraking;(void)StartBrake(Phase::RecoveryBrake);return;
                }
                recovery_.pausedMoveLeg=leg_;recovery_.stage=S::PauseSettle;
                StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);return;
            }
        }
    }
    if(feedback_.phase==Phase::RecoveryBrake){
        bool finished=false;if(!AdvanceLeg(dt,true,finished)){Fail(Fault::Numeric);return;}
        if(finished){
            if(recovery_.stage==S::Capture){(void)CaptureRecoveryStop(input);return;}
            if(recovery_.stage==S::PauseBraking){
                recovery_.pausedMoveLeg=leg_;recovery_.stage=S::PauseSettle;
                StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);return;
            }
            Fail(Fault::Numeric);return;
        }
        RefreshOutput();return;
    }
    if(feedback_.phase==Phase::RecoverySettle){if(Settled(input,dt,elapsedDt))ContinueRecovery(input);RefreshOutput();return;}
    if(recovery_.stage==S::Jog||recovery_.stage==S::JogStopping){
        // An early START is consumed; it can never queue an inspection return.
        heldStartFloor_=(std::max)(heldStartFloor_,input.startSequence);
        bool finished=false;
        if(!AdvanceGap(dt,recovery_.stage==S::Jog?recovery_.inspectionFeed:0.0,finished)){Fail(Fault::Numeric);return;}
        if((recovery_.stage==S::JogStopping&&leg_.speed==0.0)||finished){
            if(output_.commandMCS!=recovery_.jogStart){
                if(recovery_.inspectionCount>=recovery_.inspectionPoints.size()){feedback_.inspectionTraceValid=false;Fail(Fault::Numeric);return;}
                recovery_.inspectionPoints[recovery_.inspectionCount++]=output_.commandMCS;
            }
            recovery_.stage=S::JogSettle;StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);return;
        }
        RefreshOutput();return;
    }
    if(IsHeldPhase(feedback_.phase)){
        if(!AtCommand(input.actualMCS)){
            if(feedback_.heldRequalificationSequence==(std::numeric_limits<std::uint64_t>::max)()){Fail(Fault::Numeric);return;}
            ++feedback_.heldRequalificationSequence;
            if(recovery_.stage==S::Paused)recovery_.stage=S::PauseSettle;
            else if(IsPhysicalOrbit(request_)&&!recovery_.inspectionCount)recovery_.stage=S::HeldRequalify;
            else recovery_.stage=S::JogSettle;
            StartSettle(Phase::RecoverySettle,SettleAction::RecoveryContinue,input);return;
        }
        if(!input.hold&&input.startSequence>heldStartFloor_){
            feedback_.resumeSequence=input.startSequence;
            if(recovery_.stage==S::Paused){
                recovery_.stage=recovery_.pausedStage;leg_=recovery_.pausedMoveLeg;
                if(!StartProfile(leg_)){Fail(Fault::Numeric);return;}
                feedback_.phase=recovery_.pausedMovePhase;RefreshOutput();return;
            }
            if(recovery_.stage!=S::Held){Fail(Fault::Numeric);return;}
            if(feedback_.holdRoute==HoldRoute::CapturedPoint){RestoreRecoveryCheckpoint(input);return;}
            if(recovery_.inspectionCount){
                recovery_.stage=S::JogReturn;recovery_.inspectionIndex=recovery_.inspectionCount;
                const auto& end=recovery_.inspectionIndex==1U?recovery_.retreatAnchor:recovery_.inspectionPoints[recovery_.inspectionIndex-2U];
                (void)StartRecoveryLine(end,true,Phase::InspectionJogReturn);return;
            }
            recovery_.stage=S::Forward;recovery_.ordinal=recovery_.targetOrdinal;recovery_.pathStation=0.0;
            DriveRecoveryPath(input,true);return;
        }
        RefreshOutput();return;
    }
    if(feedback_.phase==Phase::RecoveryMove||feedback_.phase==Phase::InspectionJogReturn){
        StepRecoveryMove(input,dt);return;
    }
    Fail(Fault::Numeric);
}
} // namespace NCG76SphereCycle
