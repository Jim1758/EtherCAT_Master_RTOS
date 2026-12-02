// Included inside NCG76OrbitContour. This is admission/revalidation work.
// The number of layers does not determine the amount of validation work.
inline bool DeriveRadial(Geometry& g,double depth,unsigned mask,const char** reason) noexcept
{
    const auto reject=[reason](const char* text) noexcept {
        if(reason)*reason=text;
        return false;
    };
    const bool zeroDepth=IsZeroDepthExpansion(g);
    if(!std::isfinite(depth)||(zeroDepth?depth!=0.0:depth<=0.0)||!NCG76QuadrantGeometry::ValidMask(mask))
        return reject("RADIAL_DEPTH");
    const unsigned slots=Radial::DirectionSlots(g);
    if(slots<3U||slots>12U)return reject("RADIAL_DIRECTIONS");
    unsigned arms=0U;
    g.arcDirection=0;
    for(unsigned i=0;i<slots;++i){
        if(Radial::Selects(g,i,mask)){g.arcDirection|=1U<<i;++arms;}
    }
    if(!arms)return reject("RADIAL_QUADRANT_NO_DIRECTION");
    g.quadrantMask=static_cast<std::uint8_t>(mask);
    g.arcNormal={{depth,1.0,static_cast<double>(arms)}};
    if(NCG76Mode::IsFixedRadius(g.orbit.contourMode)){
        const double step=g.layerStepMm*g.frame.nativeScale;
        if(!(step>0.0)||!std::isfinite(step))return reject("RADIAL_LAYER_STEP");
        const double ratio=depth/step, nearest=std::round(ratio);
        // A transformed endpoint at the last full step can differ by an ulp.
        // A genuinely shorter final layer is retained and precision-checked.
        const double tolerance=32.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,ratio);
        const double layers=nearest>=1.0&&std::fabs(ratio-nearest)<=tolerance?nearest:std::ceil(ratio);
        const unsigned maxLayers=((std::numeric_limits<unsigned>::max)()-10U)/(2U*arms+1U);
        if(!std::isfinite(layers)||layers<1.0||layers>=maxLayers)return reject("RADIAL_LAYER_INDEX_RANGE");
        g.arcNormal[1]=layers;
    }
    const double lead=Radial::Lead(g);
    g.arcSweepRad=Radial::Taper(g)?std::hypot((1.0-lead)*depth,g.radiusMm):g.radiusMm;
    const unsigned count=Radial::Count(g);
    if(!count)return reject("RADIAL_LAYER_INDEX_RANGE");
    g.travelMm=g.orbit.nominalLengthMm=RadialNominalStation(g,count);
    if(!(g.travelMm>0.0)||!std::isfinite(g.travelMm))return reject("RADIAL_LENGTH");
    g.orbit.valid=true;g.orbit.version=Version;
    g.valid=true;g.version=NCG76SphereRuntimeGeometry::Version;
    const unsigned stride=NominalCoarseStride(g);
    for(unsigned i=0;i<g.orbit.coarsePrefix.size();++i){
        const auto first=static_cast<std::uint64_t>(i)*stride;
        g.orbit.coarsePrefix[i]=first<count?RadialNominalStation(g,static_cast<unsigned>(first)):g.travelMm;
    }

    // All parallel layers are translations of one path. Check the first and
    // final groups (including a partial final axial step). The axial centers
    // between them interpolate monotonically inside the same signed bounds.
    const unsigned group=zeroDepth||Radial::Taper(g)?count:2U*arms+1U;
    const auto& source=g.orbit.source;
    Point3 delta{};
    if(!zeroDepth)for(unsigned a=0U;a<3U;++a)delta[a]=source.end[a]-source.start[a];
    const double programDepth=std::hypot(std::hypot(delta[0],delta[1]),delta[2]);
    NCG76::Detail::OrbitBasis programBasis{};
    if((!zeroDepth&&!(programDepth>0.0))||
       !NCG76::Detail::BuildOrbitBasis(source,zeroDepth?source.end:delta,programBasis))
        return reject("RADIAL_PROGRAM_BASIS");
    const auto matchesProgramVertex=[&](unsigned index,const Point8& native) noexcept {
        unsigned ray=0U;bool outward=false;
        const bool tip=RadialNominalStroke(g,index,ray,outward)&&outward;
        double fraction=1.0;
        if(Radial::Taper(g)){
            if(!tip&&index!=count-1U)fraction=lead;
        }else if(NCG76Mode::IsFixedRadius(g.orbit.contourMode)){
            const unsigned layer=index/group+1U;
            if(layer<Radial::Layers(g))fraction=(layer*g.layerStepMm)/programDepth;
        }
        Point3 program=zeroDepth?source.start:source.end;
        if(fraction!=1.0)
            for(unsigned a=0;a<3;++a)program[a]=source.start[a]+delta[a]*fraction;
        if(tip){
            double x=0.0,y=0.0;
            if(!Radial::UnitOffset(g,ray,x,y))return false;
            const auto offset=NCG76::Detail::OrbitOffset({{source.radiusMm*x,source.radiusMm*y,0.0}},
                source.shapeAngleDeg,programBasis);
            for(unsigned a=0;a<3;++a)program[a]+=offset[a];
        }
        Point8 mapped{};
        return NCG76SphereCoordinates::MapPoint(g.frame,program,mapped)==NCG76SphereCoordinates::Status::Ok&&
            NCG76SphereCoordinates::Detail::WithinError({{native[0],native[1],native[2]}},{{mapped[0],mapped[1],mapped[2]}});
    };
    double minLength=g.radiusMm;
    for(unsigned pass=0;pass<(group<count?2U:1U);++pass){
        const unsigned first=pass?count-group:0U;
        for(unsigned j=0U;j<group;++j){
            const unsigned i=first+j;
            Point8 start{},end{};
            if(!Radial::Vertex(g,i,start)||!Radial::Vertex(g,i+1U,end)||
               !Detail::Within(g,start)||!Detail::Within(g,end))return reject("RADIAL_VERTEX_BOUNDS");
            if(!matchesProgramVertex(i,end))return reject("RADIAL_VERTEX_MAPPING");
            const double distance=Detail::Distance(start,end);
            const double length=RadialNominalStation(g,i+1U)-RadialNominalStation(g,i);
            if(!(distance>0.0)||!std::isfinite(distance)||!(length>0.0)||
               std::fabs(length-distance)>2.0*g.coordinateErrorBoundMm+
                   8.0*std::numeric_limits<double>::epsilon()*g.travelMm)
                return reject("RADIAL_LEG_PRECISION");
            minLength=(std::min)(minLength,(std::min)(distance,length));
        }
    }
    if(g.coordinateErrorBoundMm>minLength/64.0||
       std::nextafter(g.travelMm,std::numeric_limits<double>::infinity())-g.travelMm>minLength/128.0)
        return reject("RADIAL_MINIMUM_FEATURE");
    if(g.orbit.finishEnabled){
        // The positive center entry/return is either the last planar spoke
        // or the taper's central line from its junction to the target center.
        if(!(FinishEntryLength(g)>0.0)||!(FinishLength(g)>0.0))return reject("RADIAL_FINISH_PRECISION");
        for(unsigned i=0;i<2U*arms;++i){
            Point8 a{},b{};
            if(!Radial::FinishVertex(g,i,a)||!Radial::FinishVertex(g,i+1U,b)||
               !Detail::Within(g,a)||!Detail::Within(g,b)||
               std::fabs(Detail::Distance(a,b)-g.arcSweepRad)>2.0*g.coordinateErrorBoundMm)
                return reject("RADIAL_FINISH_PRECISION");
        }
    }
    return true;
}
