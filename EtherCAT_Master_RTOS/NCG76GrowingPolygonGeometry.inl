// Included in NCG76OrbitContour. One native quadratic per uninterrupted
// authored polygon side. Gaps between selected quadrants retain their
// original two straight moves via the center at a fixed depth and radius.
inline bool HasGrowingPolygon(const Geometry& g) noexcept
{
    if(g.kind!=NCG76SphereRuntimeGeometry::Kind::OrbitContour)return false;
    return NCG76QuadrantGeometry::IsGrowingPolygon(g.orbit.contourMode);
}
struct PolygonGrowthCurve
{
    NCG76QuadraticPath::Path metric{};
    Point8 begin{};
    Point3 end{},centerBegin{},centerEnd{};
    double length=0.0,curvatureBound=0.0;
};
namespace GrowingPolygon {
using Piece=NCG76QuadrantGeometry::Piece;
inline unsigned First(const Geometry& g) noexcept
{
    return Detail::HasExpansionApproach(g)||
        (g.orbit.taperMode==1U&&g.orbit.source.TaperLeadFraction()>0.0)?1U:0U;
}
inline unsigned Pieces(const Geometry& g) noexcept
{
    if(g.quadrantMask!=15U)return NCG76SphereRuntimeGeometry::QuadrantPieceCount(g);
    return NCG76Mode::IsPolygon(g.orbit.contourMode)?g.orbit.source.polygonSides:4U;
}
inline unsigned Count(const Geometry& g) noexcept {return First(g)+Pieces(g)+1U;}
inline unsigned Stride(const Geometry& g) noexcept {return (Count(g)+6U)/7U;}
inline bool PieceAt(const Geometry& g,unsigned index,Piece& p) noexcept
{
    p=Piece{};
    if(index>=Pieces(g))return false;
    const unsigned mode=g.orbit.contourMode,sides=g.orbit.source.polygonSides;
    if(g.quadrantMask!=15U)return NCG76QuadrantGeometry::PieceAtKnown(mode,sides,g.orbit.source.shapeAngleDeg,
        g.quadrantMask,index,g.arcCenterMCS[0],p);
    const unsigned n=Pieces(g);
    const unsigned k0=NCG76Mode::PolygonCornerSample(n,index),k1=NCG76Mode::PolygonCornerSample(n,index+1U);
    p.perimeter=true;p.progressBegin=k0/24.0;p.progressEnd=k1/24.0;
    return NCG76Mode::UnitBoundary(mode,k0,p.begin.x,p.begin.y,sides)&&
        NCG76Mode::UnitBoundary(mode,k1,p.end.x,p.end.y,sides);
}
inline bool CurveLeg(const Geometry& g,unsigned layer) noexcept
{
    const unsigned first=First(g);
    if(layer<first||layer>=first+Pieces(g))return false;
    if(g.quadrantMask==15U)return true;
    Piece p{};
    return PieceAt(g,layer-first,p)&&p.perimeter;
}
inline double CenterFraction(const Geometry& g,double t) noexcept
{
    if(NCG76Mode::IsHoleExpansion(g.orbit.contourMode)||t==1.0)return 1.0;
    const double lead=g.orbit.taperMode==1U?g.orbit.source.TaperLeadFraction():0.0;
    return lead+(1.0-lead)*t;
}
inline void Pose(const Geometry& g,double progress,const NCG76QuadrantGeometry::Point& uv,Point8& point,Point8& center) noexcept
{
    const double z=CenterFraction(g,progress);
    center=g.startMCS;
    for(unsigned a=0U;a<3U;++a)
        center[a]=z==0.0?g.orbit.centerStartMCS[a]:z==1.0?g.orbit.centerEndMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*z;
    point=center;
    if(progress==0.0||(uv.x==0.0&&uv.y==0.0))return;
    for(unsigned a=0U;a<3U;++a)point[a]+=g.radiusMm*progress*(g.u[a]*uv.x+g.v[a]*uv.y);
}
inline bool Vertex(const Geometry& g,unsigned vertex,Point8& point,Point8& center) noexcept
{
    const unsigned first=First(g),count=Count(g);
    if(vertex>count)return false;
    if(!vertex){point=center=g.startMCS;return true;}
    if(vertex==count){point=center=g.endMCS;return true;}
    if(vertex==first){
        Pose(g,0.0,{},point,center);
        if(g.quadrantMask==15U)return Detail::NativeVertex(g,vertex,point);
        return true;
    }
    const unsigned side=vertex-first-1U;
    Piece p{};
    if(!PieceAt(g,side,p))return false;
    Pose(g,p.progressEnd,p.end,point,center);
    if(g.quadrantMask==15U)
        return Detail::NativeVertex(g,first+NCG76Mode::PolygonCornerSample(Pieces(g),side+1U),point);
    return true;
}
inline bool Build(const Geometry& g,const Piece& side,PolygonGrowthCurve& curve) noexcept
{
    if(!side.perimeter||!(side.progressEnd>side.progressBegin))return false;
    const double t0=side.progressBegin,t1=side.progressEnd,dt=t1-t0;
    Point8 end{},c0{},c1{};
    Pose(g,t0,side.begin,curve.begin,c0);
    Pose(g,t1,side.end,end,c1);
    const double dz=NCG76Mode::IsHoleExpansion(g.orbit.contourMode)?0.0:
        dt*(g.orbit.taperMode==1U?1.0-g.orbit.source.TaperLeadFraction():1.0);
    const double dr=g.radiusMm*dt,r0=g.radiusMm*t0;
    Point3 b{},c{};
    for(unsigned a=0;a<3U;++a){
        curve.end[a]=end[a];curve.centerBegin[a]=c0[a];curve.centerEnd[a]=c1[a];
        const double local=g.u[a]*side.begin.x+g.v[a]*side.begin.y;
        const double delta=g.u[a]*(side.end.x-side.begin.x)+g.v[a]*(side.end.y-side.begin.y);
        b[a]=(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*dz+dr*local+r0*delta;
        c[a]=dr*delta;
    }
    if(!NCG76QuadraticPath::Build(b,c,curve.metric))return false;
    curve.length=curve.metric.length;
    curve.curvatureBound=curve.metric.maxCurvature;
    return std::isfinite(curve.curvatureBound)&&curve.curvatureBound>=0.0;
}
inline double SpanLength(const Geometry& g,unsigned layer) noexcept
{
    const unsigned first=First(g);
    if(layer>=Count(g))return 0.0;
    if(layer>=first&&layer<first+Pieces(g)){
        Piece p{};
        if(!PieceAt(g,layer-first,p))return 0.0;
        if(p.perimeter){PolygonGrowthCurve curve{};return Build(g,p,curve)?curve.length:0.0;}
        Point8 a{},b{},center{};
        Pose(g,p.progressBegin,p.begin,a,center);Pose(g,p.progressEnd,p.end,b,center);
        return Detail::Distance(a,b);
    }
    Point8 a{},b{},center{};
    return Vertex(g,layer,a,center)&&Vertex(g,layer+1U,b,center)?Detail::Distance(a,b):0.0;
}
inline bool Derive(Geometry& g,double& minimum) noexcept
{
    const unsigned count=Count(g),stride=Stride(g);
    if(!Pieces(g)||!stride||count>stride*g.orbit.coarsePrefix.size())return false;
    double sum=0.0;
    for(unsigned layer=0U;layer<count;++layer){
        if(layer%stride==0U)g.orbit.coarsePrefix[layer/stride]=sum;
        const double length=SpanLength(g,layer);
        if(!NCG76SphereRuntimeGeometry::Detail::Positive(length)||!(sum+length>sum)||!std::isfinite(sum+length))return false;
        minimum=(std::min)(minimum,length);
        sum+=length;
    }
    for(unsigned slot=(count+stride-1U)/stride;slot<g.orbit.coarsePrefix.size();++slot)g.orbit.coarsePrefix[slot]=sum;
    g.orbit.nominalLengthMm=g.travelMm=sum;
    return true;
}
}
inline double GrowingPolygonStation(const Geometry& g,unsigned vertex) noexcept
{
    const unsigned count=GrowingPolygon::Count(g),stride=GrowingPolygon::Stride(g);
    if(vertex>=count)return vertex==count?g.orbit.nominalLengthMm:-1.0;
    const unsigned block=vertex/stride;
    double station=g.orbit.coarsePrefix[block];
    for(unsigned i=block*stride;i<vertex;++i)station+=GrowingPolygon::SpanLength(g,i);
    return station;
}
inline bool BuildPolygonGrowthCurve(const Geometry& g,unsigned layer,PolygonGrowthCurve& curve) noexcept
{
    const unsigned first=GrowingPolygon::First(g);
    if(!HasGrowingPolygon(g)||layer<first)return false;
    GrowingPolygon::Piece p{};
    if(!GrowingPolygon::PieceAt(g,layer-first,p)||!GrowingPolygon::Build(g,p,curve))return false;
    // Explicit endpoint spelling is shared by forward, retained and previous-
    // parent routes. The hidden fixed axes keep the exact accepted values.
    if(g.quadrantMask==15U){
        const unsigned n=GrowingPolygon::Pieces(g),side=layer-first;
        Point8 end{};
        if(!Detail::NativeVertex(g,first+NCG76Mode::PolygonCornerSample(n,side),curve.begin)||
           !Detail::NativeVertex(g,first+NCG76Mode::PolygonCornerSample(n,side+1U),end))return false;
        for(unsigned a=0;a<3U;++a)curve.end[a]=end[a];
    }
    return true;
}
inline bool EvaluatePolygonGrowthCurve(const PolygonGrowthCurve& curve,double fraction,Point8& point,
    Point8& center,Point3& tangent,Point3& curvature) noexcept
{
    if(!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    const double u=NCG76QuadraticPath::Parameter(curve.metric,fraction);
    Point3 offset{};if(!NCG76QuadraticPath::Evaluate(curve.metric,u,offset,tangent,curvature))return false;
    point=center=curve.begin;
    for(unsigned a=0;a<3U;++a){
        point[a]=fraction==0.0?curve.begin[a]:fraction==1.0?curve.end[a]:curve.begin[a]+offset[a];
        center[a]=fraction==0.0?curve.centerBegin[a]:fraction==1.0?curve.centerEnd[a]:
            curve.centerBegin[a]+(curve.centerEnd[a]-curve.centerBegin[a])*u;
    }
    return NCG76SphereRuntimeGeometry::Detail::Finite(point)&&NCG76SphereRuntimeGeometry::Detail::Finite(center);
}
inline bool EvaluatePolygonGrowthCurve(const PolygonGrowthCurve& curve,double fraction,Point8& point,
    Point3& tangent,Point3& curvature) noexcept
{
    Point8 center{};
    return EvaluatePolygonGrowthCurve(curve,fraction,point,center,tangent,curvature);
}
