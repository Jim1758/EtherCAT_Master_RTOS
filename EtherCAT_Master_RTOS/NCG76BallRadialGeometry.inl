// Included within NCG76OrbitContour. The programmed target is the hub for
// all nominal, inspection and restart strokes; auxiliary axes remain frozen.
inline bool IsBallRadial(const Geometry& g) noexcept
{return g.kind==NCG76SphereRuntimeGeometry::Kind::OrbitContour&&(g.orbit.contourMode==52U||g.orbit.contourMode==54U);}
inline bool IsBallMeridian(const Geometry& g) noexcept
{return IsBallRadial(g)&&g.orbit.contourMode==52U;}
namespace BallRadial {
inline bool Stroke(const Geometry& g,bool finish,unsigned index,unsigned& ray,bool& outward) noexcept
{
    const unsigned q=g.orbit.source.polygonSides;
    if(q<4U||q>12U||(!finish&&!index))return false;
    const unsigned step=finish?index:index-1U;
    if(step>=2U*q)return false;
    ray=step/2U;outward=(step%2U)==0U;return true;
}
inline bool Meridian(const Geometry& g,unsigned ray,Point3& side) noexcept
{
    double x=0.0,y=0.0;
    if(!NCG76Mode::PolygonVertex(g.orbit.source.polygonSides,ray,x,y))return false;
    for(unsigned i=0U;i<3U;++i)side[i]=g.u[i]*x+g.v[i]*y;
    return true;
}
inline void Polar(double theta,double& sn,double& cs,double& shift) noexcept
{
    const double pi=NCG76SphereRuntimeGeometry::Pi;
    if(theta==0.0){sn=0.0;cs=1.0;shift=0.0;return;}
    if(theta==0.5*pi){sn=1.0;cs=0.0;shift=-1.0;return;}
    if(theta==pi){sn=0.0;cs=-1.0;shift=-2.0;return;}
    const double half=std::sin(0.5*theta);
    sn=std::sin(theta);cs=std::cos(theta);shift=-2.0*half*half;
}
// Equal spacing in spherical cap area; the boundary direction and +axis are
// included, and the full-sphere option contains the exact opposite pole.
inline bool RayDirection(const Geometry& g,unsigned ray,Point3& direction) noexcept
{
    const unsigned q=g.orbit.source.polygonSides;
    if(q<4U||q>12U||ray>=q)return false;
    if(ray==0U){direction=g.axis;return true;}
    const double a=g.arcCenterMCS[0];
    double radial=0.0,axial=0.0;
    if(ray+1U==q){double shift=0.0;Polar(a,radial,axial,shift);}
    else{
        const double half=std::sin(0.5*a);
        const double h=half*std::sqrt(static_cast<double>(ray)/(q-1U));
        axial=1.0-2.0*h*h;radial=2.0*h*std::sqrt((1.0-h)*(1.0+h));
    }
    constexpr double goldenAngle=2.399963229728653322231555506633614;
    const double phase=goldenAngle*ray,c=std::cos(phase),s=std::sin(phase);
    for(unsigned i=0U;i<3U;++i)direction[i]=axial*g.axis[i]+radial*(g.u[i]*c+g.v[i]*s);
    return true;
}
inline bool At(const Geometry& g,unsigned ray,double fraction,bool outward,Point8& point,
    Point3& tangent,Point3& curvature) noexcept
{
    if(!std::isfinite(fraction)||fraction<0.0||fraction>1.0)return false;
    point=g.endMCS;curvature={{0.0,0.0,0.0}};
    if(IsBallMeridian(g)){
        Point3 side{};
        if(!Meridian(g,ray,side))return false;
        const double theta=g.arcCenterMCS[0]*fraction;
        double sn=0.0,cs=0.0,shift=0.0;Polar(theta,sn,cs,shift);
        for(unsigned i=0U;i<3U;++i){
            if(fraction!=0.0)point[i]+=g.radiusMm*(shift*g.axis[i]+sn*side[i]);
            tangent[i]=cs*side[i]-sn*g.axis[i];
            curvature[i]=-(cs*g.axis[i]+sn*side[i])/g.radiusMm;
        }
    }else{
        if(!RayDirection(g,ray,tangent))return false;
        if(fraction!=0.0)for(unsigned i=0U;i<3U;++i)point[i]+=(g.radiusMm*fraction)*tangent[i];
    }
    if(!outward)for(auto& value:tangent)value=-value;
    return NCG76SphereRuntimeGeometry::Detail::Finite(point)&&NCG76SphereRuntimeGeometry::Detail::Finite(tangent)&&
        NCG76SphereRuntimeGeometry::Detail::Finite(curvature);
}
inline bool Tip(const Geometry& g,unsigned ray,Point8& tip) noexcept
{
    Point3 t{},k{};return At(g,ray,1.0,true,tip,t,k);
}
inline bool Bounds(Geometry& g,double& feature) noexcept
{
    namespace N=NCG76SphereRuntimeGeometry;
    const unsigned q=g.orbit.source.polygonSides;
    const double cap=g.arcCenterMCS[0];
    feature=(std::min)({g.arcNormal[0],g.radiusMm,g.arcSweepRad});
    g.boundsMinMCS=g.boundsMaxMCS=g.startMCS;
    for(unsigned i=0U;i<3U;++i){
        g.boundsMinMCS[i]=(std::min)(g.startMCS[i],g.endMCS[i]);
        g.boundsMaxMCS[i]=(std::max)(g.startMCS[i],g.endMCS[i]);
    }
    // Tip separation for P54, or separation between adjacent meridians at
    // their widest traversed latitude. At A180 meridians share the antipode.
    Point3 previous[12]{};
    for(unsigned ray=0U;ray<q;++ray){
        Point8 tip{};if(!Tip(g,ray,tip))return false;
        Point3 side{};
        if(IsBallMeridian(g)){if(!Meridian(g,ray,side))return false;}
        else{
            if(!RayDirection(g,ray,previous[ray]))return false;
            for(unsigned j=0U;j<ray;++j){
                Point3 difference{};for(unsigned i=0U;i<3U;++i)difference[i]=previous[ray][i]-previous[j][i];
                feature=(std::min)(feature,g.radiusMm*N::Detail::Norm(difference));
            }
        }
        for(unsigned i=0U;i<3U;++i){
            g.boundsMinMCS[i]=(std::min)(g.boundsMinMCS[i],tip[i]);g.boundsMaxMCS[i]=(std::max)(g.boundsMaxMCS[i],tip[i]);
            if(!IsBallMeridian(g))continue;
            double extremum=std::atan2(side[i],g.axis[i]);
            if(extremum<0.0)extremum+=N::Pi;
            if(extremum<=0.0||extremum>=cap)continue;
            double sn=0.0,cs=0.0,shift=0.0;Polar(extremum,sn,cs,shift);
            const double value=g.endMCS[i]+g.radiusMm*(shift*g.axis[i]+sn*side[i]);
            g.boundsMinMCS[i]=(std::min)(g.boundsMinMCS[i],value);g.boundsMaxMCS[i]=(std::max)(g.boundsMaxMCS[i],value);
        }
    }
    if(IsBallMeridian(g))feature=(std::min)(feature,2.0*g.radiusMm*std::sin((std::min)(0.5*N::Pi,cap))*std::sin(N::Pi/q));
    return N::Detail::Positive(feature)&&N::Detail::Finite(g.boundsMinMCS)&&N::Detail::Finite(g.boundsMaxMCS);
}
}
inline bool BallStrokeAt(const Geometry& g,bool finish,unsigned layer,double fraction,Point8& point,Point8& hub,
    Point3& tangent,Point3& curvature) noexcept
{
    unsigned ray=0U;bool outward=false;
    if(!g.valid||!IsBallRadial(g)||!std::isfinite(fraction)||fraction<0.0||fraction>1.0||
       !BallRadial::Stroke(g,finish,layer,ray,outward))return false;
    hub=g.endMCS;
    return BallRadial::At(g,ray,outward?fraction:1.0-fraction,outward,point,tangent,curvature);
}
