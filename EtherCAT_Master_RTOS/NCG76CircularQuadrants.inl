// Included in NCG76OrbitContour::Detail. A clipped circle follows one
// connected run, or two separate quarter circles joined through the centre.
// These are exactly the projected runs in the quadrant boundary tour.
namespace CircularQuadrants {
struct Layout {unsigned first,quarters;bool split;};
inline Layout Tour(const Geometry& g) noexcept
{
    constexpr Layout masks[15]={
        {0,0,false},{0,1,false},{1,1,false},{0,2,false},
        {2,1,false},{0,2,true}, {1,2,false},{0,3,false},
        {3,1,false},{3,2,false},{1,2,true}, {3,3,false},
        {2,2,false},{2,3,false},{1,3,false}
    };
    return g.quadrantMask<15U?masks[g.quadrantMask]:masks[0];
}
inline bool Supports(const Geometry& g) noexcept
{
    return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&
        g.quadrantMask>0U&&g.quadrantMask<15U&&
        (g.orbit.contourMode==21U||((g.orbit.contourMode==0U||g.orbit.contourMode==1U)&&
            NCG76SphereRuntimeGeometry::Detail::Basis(g)));
}
inline bool Enabled(const Geometry& g) noexcept
{
    return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&g.quadrantMask>0U&&g.quadrantMask<15U&&
        (g.orbit.contourMode==0U||g.orbit.contourMode==1U||g.orbit.contourMode==21U)&&g.arcNormal[0]>0.0;
}
inline unsigned Count(const Geometry& g) noexcept
{return SpiralIndex(g)+(Tour(g).split?5U:2U);}
inline bool CurveLayer(const Geometry& g,unsigned layer) noexcept
{
    const unsigned first=SpiralIndex(g);
    return layer==first||(Tour(g).split&&layer==first+3U);
}
inline double Sweep(const Layout& tour) noexcept
{return (0.5*NCG76SphereRuntimeGeometry::Pi)*tour.quarters;}
inline void Center(const Geometry& g,double progress,Point8& center) noexcept
{
    const double lead=SpiralLeadFraction(g);
    const double z=lead+(1.0-lead)*progress;
    center=g.startMCS;
    for(unsigned a=0U;a<3U;++a)
        center[a]=z==1.0?g.orbit.centerEndMCS[a]:z==0.0?g.orbit.centerStartMCS[a]:
            g.orbit.centerStartMCS[a]+(g.orbit.centerEndMCS[a]-g.orbit.centerStartMCS[a])*z;
}
inline NCG76QuadrantGeometry::Point Cardinal(unsigned quarter) noexcept
{
    constexpr NCG76QuadrantGeometry::Point cardinal[4]={{1.,0.},{0.,1.},{-1.,0.},{0.,-1.}};
    return cardinal[quarter%4U];
}
inline bool Vertex(const Geometry& g,unsigned vertex,Point8& point,Point8& center) noexcept
{
    const auto tour=Tour(g);const unsigned first=SpiralIndex(g),count=Count(g);
    if(vertex>count)return false;
    if(!vertex){point=center=g.startMCS;return true;}
    if(vertex==count){point=center=g.endMCS;return true;}
    const unsigned step=vertex-first;
    const double progress=step==0U?0.0:(tour.split&&step<4U)?0.5:1.0;
    Center(g,progress,center);point=center;
    const double radius=g.radiusMm*(g.orbit.contourMode==1U?1.0:progress);
    if(radius==0.0||(tour.split&&step==2U))return true;
    const unsigned shift=!tour.split?(step==0U?0U:tour.quarters):
        (step==0U?0U:step==1U?1U:step==3U?2U:3U);
    const auto radial=Cardinal(tour.first+shift);
    for(unsigned a=0U;a<3U;++a)point[a]+=radius*(g.u[a]*radial.x+g.v[a]*radial.y);
    return NCG76SphereRuntimeGeometry::Detail::Finite(point);
}
// arcNormal holds A, omega*R/A and the native station at half growth.
// The seven coarsePrefix slots hold all vertex stations of any clipped circle.
inline bool Derive(Geometry& g,double& minimum) noexcept
{
    const auto tour=Tour(g);const unsigned first=SpiralIndex(g),count=Count(g);
    const double axial=NCG76SphereRuntimeGeometry::Detail::Norm({{g.endMCS[0]-g.startMCS[0],
        g.endMCS[1]-g.startMCS[1],g.endMCS[2]-g.startMCS[2]}})*(1.0-SpiralLeadFraction(g));
    const double angular=Sweep(tour)*g.radiusMm;
    const bool fixed=g.orbit.contourMode==1U;
    const double a=std::hypot(axial,fixed?angular:g.radiusMm),ratio=angular/a;
    const double half=fixed?a*.5:SpiralDistance(.5,a,ratio);
    const double full=fixed?a:SpiralDistance(1.,a,ratio);
    g.arcNormal={{a,ratio,half}};
    if(!NCG76SphereRuntimeGeometry::Detail::Positive(full)||count>=g.orbit.coarsePrefix.size())return false;
    Point8 previous=g.startMCS,point{},center{};
    double total=0.0;g.orbit.coarsePrefix[0]=0.0;
    for(unsigned layer=0;layer<count;++layer){
        if(!Vertex(g,layer+1U,point,center))return false;
        for(unsigned i=0;i<3U;++i)
            if(point[i]<g.boundsMinMCS[i]||point[i]>g.boundsMaxMCS[i])return false;
        double length=0.0;
        if(CurveLayer(g,layer))length=!tour.split?full:layer==first?half:full-half;
        else length=std::hypot(std::hypot(point[0]-previous[0],point[1]-previous[1]),point[2]-previous[2]);
        if(!NCG76SphereRuntimeGeometry::Detail::Positive(length)||!std::isfinite(total+length)||!(total+length>total))return false;
        minimum=(std::min)(minimum,length);
        total+=length;g.orbit.coarsePrefix[layer+1U]=total;previous=point;
    }
    for(unsigned i=count+1U;i<g.orbit.coarsePrefix.size();++i)g.orbit.coarsePrefix[i]=total;
    g.travelMm=g.orbit.nominalLengthMm=total;
    return true;
}
inline double CurvatureLimit(const Geometry& g) noexcept
{
    const double w=Sweep(Tour(g)),a=g.arcNormal[0],k=g.radiusMm/a;
    const double margin=1.0+16.0*NCG76SphereRuntimeGeometry::OrthonormalTolerance;
    if(g.orbit.contourMode==1U)return margin*g.radiusMm*(w/a)*(w/a);
    const double u2=(std::min)(w*w,(std::max)(0.0,1.0/(k*k)-8.0));
    return margin*(w*k/a)*std::sqrt(4.0+u2)/(1.0+k*k*u2);
}
inline bool At(const Geometry& g,unsigned layer,double fraction,Point8& point,
    Point8& center,Point3& tangent,Point3& curvature) noexcept
{
    namespace N=NCG76SphereRuntimeGeometry::Detail;
    if(!std::isfinite(fraction)||fraction<0.0||fraction>1.0||!CurveLayer(g,layer))return false;
    const auto tour=Tour(g);const unsigned first=SpiralIndex(g);
    const bool second=layer!=first,fixed=g.orbit.contourMode==1U;
    const double begin=second?.5:0.,end=tour.split&&!second?.5:1.,width=end-begin;
    const double a=g.arcNormal[0],ratio=g.arcNormal[1],w=Sweep(tour);
    double t=fraction==1.0?end:begin+width*fraction;
    if(!fixed&&fraction>0.0&&fraction<1.0){
        // Invert against the absolute primitive; its derivative is >= A
        // everywhere. For the second arc its start is a stored integral
        // value, avoiding a subtractive residual evaluated near the midpoint.
        const double start=second?g.arcNormal[2]:0.0;
        const double stop=tour.split&&!second?g.arcNormal[2]:SpiralDistance(1.0,a,ratio);
        const double target=start+(stop-start)*fraction;
        for(unsigned i=0;i<8U;++i){
            const double residual=SpiralDistance(t,a,ratio)-target;
            if(std::fabs(residual)<=8.0*std::numeric_limits<double>::epsilon()*target)break;
            const double x=t*ratio;
            t=(std::max)(begin,(std::min)(end,t-residual/(a*std::sqrt(1.0+x*x))));
        }
    }
    const unsigned startQuarter=tour.first+(second?2U:0U);
    const double theta=(0.5*NCG76SphereRuntimeGeometry::Pi)*startQuarter+w*(t-begin);
    const auto uv=t==begin?Cardinal(startQuarter):t==end?Cardinal(startQuarter+(tour.split?1U:tour.quarters)):
        NCG76QuadrantGeometry::Point{std::cos(theta),std::sin(theta)};
    Center(g,t,center);point=center;
    const double r=g.radiusMm*(fixed?1.0:t),dr=fixed?0.0:g.radiusMm;
    const double dz=1.0-SpiralLeadFraction(g);
    Point3 d1{},d2{};
    for(unsigned i=0;i<3U;++i){
        const double radial=g.u[i]*uv.x+g.v[i]*uv.y;
        const double angular=g.v[i]*uv.x-g.u[i]*uv.y;
        point[i]+=r*radial;
        d1[i]=(g.endMCS[i]-g.startMCS[i])*dz+dr*radial+r*w*angular;
        d2[i]=2.0*dr*w*angular-r*w*w*radial;
    }
    if((fraction==0.0||fraction==1.0)&&!Vertex(g,layer+(fraction==1.0?1U:0U),point,center))return false;
    const double speed=N::Norm(d1);
    if(!N::Positive(speed))return false;
    for(unsigned i=0;i<3U;++i)tangent[i]=d1[i]/speed;
    const double along=N::Dot(tangent,d2);
    for(unsigned i=0;i<3U;++i)curvature[i]=(d2[i]-along*tangent[i])/(speed*speed);
    return N::Finite(point)&&N::Finite(center)&&N::Finite(curvature)&&N::Finite(tangent);
}
}
