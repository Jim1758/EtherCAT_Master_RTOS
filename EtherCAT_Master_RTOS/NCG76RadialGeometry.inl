// Included inside NCG76OrbitContour after the native Geometry definition.
// For a radial orbit the arc-only slots carry the axial length, axial layer count,
// number of selected rays, selected-ray bit mask, and one complete outward length.
// They are validated by reconstructing geometry from the frozen source.
inline bool IsRadial(const Geometry& g) noexcept
{
    return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour && (NCG76Mode::IsVector(g.orbit.contourMode)||IsBallRadial(g));
}
inline unsigned RadialDirectionCount(const Geometry& g) noexcept
{
    if (!IsRadial(g) || !(g.arcNormal[2]>=1.0 && g.arcNormal[2]<=12.0)) return 0U;
    return static_cast<unsigned>(g.arcNormal[2]);
}
namespace Radial
{
inline unsigned DirectionSlots(const Geometry& g) noexcept
{ return (IsBallRadial(g)||NCG76Mode::IsPolygon(g.orbit.contourMode))?g.orbit.source.polygonSides:4U; }
inline bool Taper(const Geometry& g) noexcept { return NCG76Mode::IsTaper(g.orbit.contourMode); }
inline double Lead(const Geometry& g) noexcept
{ return Taper(g)&&g.orbit.taperMode==1U?g.orbit.source.TaperLeadFraction():0.0; }
inline unsigned Layers(const Geometry& g) noexcept
{
    if (!(g.arcNormal[1]>=1.0 && g.arcNormal[1]<static_cast<double>((std::numeric_limits<unsigned>::max)())))return 0U;
    return static_cast<unsigned>(g.arcNormal[1]);
}
inline unsigned Count(const Geometry& g) noexcept
{
    const unsigned arms=RadialDirectionCount(g);
    if(!arms)return 0U;
    if(IsZeroDepthExpansion(g))return 2U*arms;
    if(Taper(g))return (Lead(g)>0.0?1U:0U)+2U*arms+1U;
    const unsigned layers=Layers(g),perLayer=2U*arms+1U;
    return layers<((std::numeric_limits<unsigned>::max)()-2U)/perLayer?layers*perLayer:0U;
}
inline bool Selects(const Geometry& g,unsigned ray,unsigned mask) noexcept
{
    // Do the quadrant test on the angle, so an exact shared axis is accepted
    // by either adjacent quadrant and an inexact sine cannot duplicate it.
    const unsigned slots=DirectionSlots(g);
    const double base=g.orbit.source.shapeAngleDeg+(g.orbit.contourMode%10U==5U?45.0:0.0);
    const double quarter=90.0*slots;
    double a=std::fmod(base*slots+360.0*ray,4.0*quarter);
    if(a<0.0)a+=4.0*quarter;
    if (a==4.0*quarter) a=0.0;
    const unsigned q=static_cast<unsigned>(a/quarter);
    if(q>=4U)return false;
    const unsigned hit=(1U<<q)|((a==quarter*q)?(1U<<((q+3U)%4U)):0U);
    return (mask&hit)!=0U;
}
inline bool PhysicalSpoke(const Geometry& g,unsigned selected,unsigned& spoke) noexcept
{
    for(unsigned i=0;i<DirectionSlots(g);++i){
        if((static_cast<unsigned>(g.arcDirection)&(1U<<i))==0U)continue;
        if(!selected){spoke=i;return true;}
        --selected;
    }
    return false;
}
inline double LayerDepth(const Geometry& g,unsigned completed) noexcept
{
    if(!completed)return 0.0;
    if(completed>=Layers(g))return g.arcNormal[0];
    return (completed*g.layerStepMm)*g.frame.nativeScale;
}
inline Point8 Center(const Geometry& g,double depthFraction) noexcept
{
    if(depthFraction==1.0)return g.endMCS;
    Point8 p=g.startMCS;
    if(depthFraction!=0.0)for(unsigned a=0;a<3;++a)p[a]+=(g.endMCS[a]-p[a])*depthFraction;
    return p;
}
inline bool UnitOffset(const Geometry& g,unsigned spoke,double& x,double& y) noexcept
{
    if(!NCG76Mode::PolygonVertex(DirectionSlots(g),spoke,x,y))return false;
    if(g.orbit.contourMode%10U==5U){
        constexpr double half=0.707106781186547524400844362104849039;
        const double rotated=(x-y)*half;y=(x+y)*half;x=rotated;
    }
    return true;
}
inline bool Tip(const Geometry& g,unsigned ordinal,Point8& p) noexcept
{
    if(IsBallRadial(g))return BallRadial::Tip(g,ordinal,p);
    unsigned spoke=0U;
    double x=0.0,y=0.0;
    if(!PhysicalSpoke(g,ordinal,spoke)||!UnitOffset(g,spoke,x,y))return false;
    for(unsigned a=0;a<3;++a)p[a]+=g.radiusMm*(x*g.u[a]+y*g.v[a]);
    return true;
}
inline bool Vertex(const Geometry& g,unsigned vertex,Point8& p) noexcept
{
    const unsigned arms=RadialDirectionCount(g),count=Count(g);
    if(!count||vertex>count)return false;
    if(!vertex){p=g.startMCS;return true;}
    if(vertex==count){p=g.endMCS;return true;}
    if(IsZeroDepthExpansion(g)){
        p=g.startMCS;
        return !(vertex%2U)||Tip(g,vertex/2U,p);
    }
    if(Taper(g)){
        const double lead=Lead(g);
        const unsigned v=vertex-(lead>0.0?1U:0U);
        if(!(v%2U)){p=Center(g,lead);return true;}
        p=g.endMCS;return Tip(g,v/2U,p);
    }
    const unsigned perLayer=2U*arms+1U;
    const unsigned layer=(vertex-1U)/perLayer+1U,phase=(vertex-1U)%perLayer;
    p=Center(g,LayerDepth(g,layer)/g.arcNormal[0]);
    return !(phase%2U)||Tip(g,phase/2U,p);
}
inline bool FinishVertex(const Geometry& g,unsigned vertex,Point8& p) noexcept
{
    const unsigned n=RadialDirectionCount(g);
    if(!n||vertex>2U*n)return false;
    if(IsBallRadial(g)){p=g.endMCS;return !(vertex%2U)||BallRadial::Tip(g,vertex/2U,p);}
    if(Taper(g)){
        if(!(vertex%2U)){p=Center(g,Lead(g));return true;}
        p=g.endMCS;return Tip(g,vertex/2U,p);
    }
    p=g.endMCS;
    return (vertex%2U)||Tip(g,vertex?vertex/2U-1U:n-1U,p);
}
}
inline double RadialNominalStation(const Geometry& g,unsigned vertex) noexcept
{
    const unsigned n=RadialDirectionCount(g);
    if(!n||vertex>Radial::Count(g))return 0.0;
    const double depth=g.arcNormal[0],arm=g.arcSweepRad;
    if(IsZeroDepthExpansion(g))return vertex*arm;
    if(Radial::Taper(g)){
        if(!vertex)return 0.0;
        const double lead=Radial::Lead(g);
        const unsigned v=vertex-(lead>0.0?1U:0U);
        return v>2U*n?depth+2U*n*arm:lead*depth+v*arm;
    }
    if(!vertex)return 0.0;
    const unsigned group=2U*n+1U;
    const unsigned layer=(vertex-1U)/group+1U,phase=(vertex-1U)%group;
    return Radial::LayerDepth(g,layer)+(static_cast<double>(layer-1U)*(2U*n)+phase)*arm;
}
inline double RadialFinishStation(const Geometry& g,unsigned vertex) noexcept
{ return vertex*g.arcSweepRad; }
inline bool RadialNominalStroke(const Geometry& g,unsigned index,unsigned& spoke,bool& outward) noexcept
{
    const unsigned n=RadialDirectionCount(g);
    if(!n||index>=Radial::Count(g))return false;
    if(IsZeroDepthExpansion(g)){
        outward=(index%2U)==0U;
        return Radial::PhysicalSpoke(g,index/2U,spoke);
    }
    if(Radial::Taper(g)){
        const unsigned lead=Radial::Lead(g)>0.0?1U:0U;
        if(index<lead||index>=lead+2U*n)return false;
        const unsigned stage=index-lead;outward=(stage%2U)==0U;
        return Radial::PhysicalSpoke(g,stage/2U,spoke);
    }
    const unsigned stage=index%(2U*n+1U);
    if(!stage)return false;
    outward=(stage%2U)!=0U;
    return Radial::PhysicalSpoke(g,(stage-1U)/2U,spoke);
}
inline bool RadialFinishStroke(const Geometry& g,unsigned index,unsigned& spoke,bool& outward) noexcept
{
    const unsigned n=RadialDirectionCount(g);
    if(!n||index>=2U*n)return false;
    if(IsBallRadial(g))return BallRadial::Stroke(g,true,index,spoke,outward);
    if(Radial::Taper(g)){
        outward=(index%2U)==0U;
        return Radial::PhysicalSpoke(g,index/2U,spoke);
    }
    outward=(index%2U)!=0U;
    return Radial::PhysicalSpoke(g,index?(index-1U)/2U:n-1U,spoke);
}
inline bool RadialHub(const Geometry& g,bool finish,unsigned index,Point8& p) noexcept
{
    bool outward=false;unsigned ray=0U;
    if(finish){
        if(!RadialFinishStroke(g,index,ray,outward))return false;
        p=Radial::Center(g,Radial::Taper(g)?Radial::Lead(g):1.0);return true;
    }
    if(!RadialNominalStroke(g,index,ray,outward))return false;
    return Radial::Vertex(g,outward?index:index+1U,p);
}
