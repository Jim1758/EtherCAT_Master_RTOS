#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>

namespace NCG76P51
{
using Point3=std::array<double,3>;
using Point8=std::array<double,8>;
constexpr double Pi=3.141592653589793238462643383279502884;
constexpr double Tau=2.0*Pi;
constexpr unsigned MaximumTurns=4096U;

// Station increases from the programmed pole to the rim and through one
// complete additional rim circle. All source dimensions are native mm.
struct Curve {
    double radiusMm=0.0,polarAngleDeg=0.0,maxPitchMm=0.0;
    double angularStep=0.0,polarAngleRad=0.0,rimRadiusMm=0.0;
    double growthLengthMm=0.0,totalLengthMm=0.0,curvatureBound=0.0;
    unsigned turns=0U,coreSpans=0U;
    // Core turn breakpoints 0, 1/4, 1, 4, ... up to 4095 plus four
    // subintervals covering the smoothly closing final growth turn.
    std::array<double,13> prefix{};
};
static_assert(sizeof(Curve)<=192,"P51 fixed RT geometry budget");
inline double Length(const Curve& c) noexcept {return c.totalLengthMm;}
inline double GrowthLength(const Curve& c) noexcept {return c.growthLengthMm;}
inline double CurvatureBound(const Curve& c) noexcept {return c.curvatureBound;}
inline bool Same(const Curve& a,const Curve& b) noexcept
{
    return a.radiusMm==b.radiusMm&&a.polarAngleDeg==b.polarAngleDeg&&
        a.maxPitchMm==b.maxPitchMm&&a.angularStep==b.angularStep&&a.polarAngleRad==b.polarAngleRad&&
        a.rimRadiusMm==b.rimRadiusMm&&a.growthLengthMm==b.growthLengthMm&&
        a.totalLengthMm==b.totalLengthMm&&a.curvatureBound==b.curvatureBound&&
        a.turns==b.turns&&a.coreSpans==b.coreSpans&&a.prefix==b.prefix;
}
namespace Detail {
inline bool Positive(double v) noexcept {return v>0.0&&std::isfinite(v);}
inline double Norm(double a,double b) noexcept {return std::hypot(a,b);}
inline double Break(const Curve& c,unsigned index) noexcept
{
    if(index==0U)return 0.0;
    const double core=static_cast<double>(c.turns-1U);
    if(index<c.coreSpans)return std::ldexp(0.25,2*static_cast<int>(index-1U));
    return core+0.25*static_cast<double>(index-c.coreSpans);
}
// q is unwrapped azimuth in turns. At the final turn, ease its
// meridional derivative from beta to zero with zero second derivative at
// both joins. The time parameter is regular at the pole and at the rim.
inline void Polar(const Curve& c,double q,double& angle,double& first,double& second) noexcept
{
    const double core=static_cast<double>(c.turns-1U);
    if(q<=core){angle=c.angularStep*q;first=c.angularStep;second=0.0;return;}
    const double x=q-core,h=1.0-x,h2=h*h;
    // Evaluate with the nearer endpoint as origin: for one growth turn the
    // start is the pole itself and tiny positive motions must stay resolvable.
    angle=x<=0.5?c.angularStep*(core+x-x*x*x*(1.0-0.5*x)):
        c.polarAngleRad-c.angularStep*h2*h*(1.0-0.5*h);
    first=c.angularStep*h2*(3.0-2.0*h);
    second=-6.0*c.angularStep*h*(1.0-h);
}
inline double Metric(const Curve& c,double q) noexcept
{
    double theta=0.0,m=0.0,d=0.0;
    Polar(c,q,theta,m,d);
    return c.radiusMm*Norm(m,Tau*std::sin(theta));
}
// 16-point Gauss-Legendre on one admitted subinterval. The logarithmically
// spaced intervals resolve the high turn-count curve near its pole without
// a turn-sized lookup table. No integration over preceding turns per tick.
inline double Integral(const Curve& c,double a,double b) noexcept
{
    constexpr std::array<double,8> x{{.09501250983763744,.2816035507792589,
        .4580167776572274,.6178762444026438,.7554044083550030,.8656312023878318,
        .9445750230732326,.9894009349916499}};
    constexpr std::array<double,8> w{{.1894506104550685,.1826034150449236,
        .1691565193950025,.1495959888165767,.1246289712555339,.0951585116824928,
        .06225352393864789,.02715245941175409}};
    const double half=(b-a)*0.5,mid=a+half;
    double result=0.0;
    for(unsigned j=0;j<x.size();++j)
        result+=w[j]*(Metric(c,mid-half*x[j])+Metric(c,mid+half*x[j]));
    return result*half;
}
inline bool Invert(const Curve& c,double station,double& q) noexcept
{
    const unsigned spans=c.coreSpans+4U;
    if(c.turns==0U||c.turns>MaximumTurns||spans>=c.prefix.size())return false;
    const auto end=c.prefix.begin()+spans+1U;
    const auto upper=std::lower_bound(c.prefix.begin(),end,station);
    if(upper==end)return false;
    const unsigned i=static_cast<unsigned>(upper-c.prefix.begin());
    if(*upper==station){q=Break(c,i);return true;}
    if(i==0U)return false;
    const double a=Break(c,i-1U),b=Break(c,i);
    const double local=station-c.prefix[i-1U],width=c.prefix[i]-c.prefix[i-1U];
    double lo=a,hi=b;
    q=a+(b-a)*(local/width);
    for(unsigned iter=0U;iter<12U;++iter){
        const double metric=Metric(c,q);
        if(!Positive(metric))return false;
        const double error=Integral(c,a,q)-local;
        if(!std::isfinite(error))return false;
        const double increment=error/metric;
        const double candidate=q-increment;
        if(candidate==q||std::fabs(error)<=8.0*std::numeric_limits<double>::epsilon()*local)return true;
        if(error<0.0)lo=q;else hi=q;
        const double next=(candidate>lo&&candidate<hi)?candidate:lo+(hi-lo)*0.5;
        if(next==lo||next==hi){q=next;return true;} // No representable interior parameter.
        q=next;
    }
    return false;
}
inline bool Source(double radius,double angleDegrees,double maxPitch) noexcept
{return Positive(radius)&&Positive(angleDegrees)&&angleDegrees<=90.0&&Positive(maxPitch);}
}
inline bool Build(double radiusMm,double polarAngleDeg,double maxPitchMm,Curve& output) noexcept
{
    output=Curve{};
    if(!Detail::Source(radiusMm,polarAngleDeg,maxPitchMm))return false;
    Curve c{};
    c.radiusMm=radiusMm;c.polarAngleDeg=polarAngleDeg;c.maxPitchMm=maxPitchMm;
    c.polarAngleRad=polarAngleDeg*(Pi/180.0);
    const double requested=radiusMm*c.polarAngleRad/maxPitchMm;
    if(!Detail::Positive(requested)||requested+0.5>MaximumTurns)return false;
    c.turns=static_cast<unsigned>(std::ceil(requested+0.5));
    c.angularStep=c.polarAngleRad/(static_cast<double>(c.turns)-0.5);
    c.rimRadiusMm=radiusMm*std::sin(c.polarAngleRad);
    if(!Detail::Positive(c.angularStep)||!Detail::Positive(c.rimRadiusMm))return false;
    const double core=static_cast<double>(c.turns-1U);
    for(double hi=.25;core>0.0;hi*=4.0){
        ++c.coreSpans;
        if(hi>=core)break;
    }
    const unsigned spans=c.coreSpans+4U;
    if(spans>=c.prefix.size())return false;
    for(unsigned i=1U;i<=spans;++i){
        const double a=Detail::Break(c,i-1U),b=Detail::Break(c,i);
        c.prefix[i]=c.prefix[i-1U]+Detail::Integral(c,a,b);
        if(!std::isfinite(c.prefix[i])||!(c.prefix[i]>c.prefix[i-1U]))return false;
    }
    c.growthLengthMm=c.prefix[spans];
    c.totalLengthMm=c.growthLengthMm+Tau*c.rimRadiusMm;
    if(!std::isfinite(c.totalLengthMm)||!(c.totalLengthMm>c.growthLengthMm))return false;
    // The normal curvature of every surface stroke is 1/R. For
    // q'=1 turn, M=hypot(theta',2*pi*sin(theta)); the geodesic curvature
    // satisfies R*|kg| <= 2*(2*pi)/M+|theta''|/M^2.
    const double m=c.angularStep;
    const double tailStart=m*core;
    const double halfTail=tailStart+m*.40625;
    const double minTail=(std::max)(Tau*std::sin(tailStart),
        (std::min)(.5*m,Tau*std::sin(halfTail)));
    if(!Detail::Positive(minTail))return false;
    const double kCore=2.0*Tau/m;
    const double kTail=2.0*Tau/minTail+(1.5*m/minTail)/minTail;
    const double sphere=Detail::Norm(1.0,(std::max)(kCore,kTail))/radiusMm;
    c.curvatureBound=(std::max)(sphere,1.0/c.rimRadiusMm)*(1.0+1.e-11);
    if(!Detail::Positive(c.curvatureBound))return false;
    output=c;return true;
}
// Admission / inspection setup. The argument is a fraction of the cap's
// polar angle, so these stations partition meridional depth, not path length.
inline double StationAtPolarFraction(const Curve& c,double polarFraction) noexcept
{
    if(!std::isfinite(polarFraction)||polarFraction<0.0||polarFraction>1.0||
       !c.turns||c.turns>MaximumTurns||!Detail::Positive(c.growthLengthMm))return -1.0;
    if(polarFraction==0.0)return 0.0;
    if(polarFraction==1.0)return c.growthLengthMm;
    const unsigned spans=c.coreSpans+4U;
    if(spans>=c.prefix.size()||!Detail::Positive(c.angularStep))return -1.0;
    const double theta=polarFraction*c.polarAngleRad;
    const double core=static_cast<double>(c.turns-1U);
    double q=theta/c.angularStep;
    if(theta>core*c.angularStep){
        double lo=core,hi=static_cast<double>(c.turns);
        for(unsigned j=0U;j<55U;++j){
            q=lo+(hi-lo)*.5;
            if(q==lo||q==hi)break;
            double angle=0.0,m=0.0,d=0.0;
            Detail::Polar(c,q,angle,m,d);
            if(angle==theta)break;
            if(angle<theta)lo=q;else hi=q;
        }
    }
    for(unsigned j=1U;j<=spans;++j){
        const double end=Detail::Break(c,j);
        if(q>end)continue;
        return q==end?c.prefix[j]:c.prefix[j-1U]+Detail::Integral(c,Detail::Break(c,j-1U),q);
    }
    return -1.0;
}
// Exact mathematical endpoint conventions at the pole and the closed rim
// are shared by the nominal, repeated-rim and inverse-path consumers.
inline bool At(const Curve& c,const Point8& pole,const Point3& axis,const Point3& u,const Point3& v,
    double station,Point8& point,Point3& tangent,Point3& curvature) noexcept
{
    if(!std::isfinite(station)||station<0.0||station>c.totalLengthMm||!c.turns||
       !Detail::Positive(c.growthLengthMm)||!Detail::Positive(c.rimRadiusMm))return false;
    Point8 p=pole;Point3 t{},k{};
    double theta=c.polarAngleRad,m=0.0,d=0.0,az=0.0;
    const bool rim=station>=c.growthLengthMm;
    if(!rim){
        double q=0.0;
        if(!Detail::Invert(c,station,q))return false;
        Detail::Polar(c,q,theta,m,d);
        az=Tau*std::remainder(q,1.0);
    }else if(station!=c.totalLengthMm){
        az=std::remainder((station-c.growthLengthMm)/c.rimRadiusMm,Tau);
    }
    const double sn=std::sin(theta),cs=theta==Pi/2.0?0.0:std::cos(theta);
    const double half=std::sin(theta*.5);
    const double axial=cs==0.0?-1.0:-2.0*half*half;
    const double azSin=std::sin(az),azCos=std::cos(az);
    const double angular=Tau*sn;
    const double speed=Detail::Norm(m,angular);
    if(!Detail::Positive(speed))return false;
    const double mer=m/speed,circ=angular/speed;
    // Unit tangent = mer * e_theta + circ * e_phi. On a sphere its
    // curvature has normal component -1/R and signed geodesic component
    // multiplied by (-circ * e_theta + mer * e_phi).
    const double kg=rim?0.0:((Tau*cs*(1.0+mer*mer))/speed-(d/speed)*(circ/speed))/c.radiusMm;
    for(unsigned j=0U;j<3U;++j){
        const double ur=u[j]*azCos+v[j]*azSin,ua=v[j]*azCos-u[j]*azSin;
        const double normal=axis[j]*cs+ur*sn,em=ur*cs-axis[j]*sn;
        if(station!=0.0)p[j]+=c.radiusMm*(axis[j]*axial+ur*sn);
        t[j]=rim?ua:mer*em+circ*ua;
        k[j]=rim?-ur/c.rimRadiusMm:-normal/c.radiusMm+kg*(mer*ua-circ*em);
        if(!std::isfinite(p[j])||!std::isfinite(t[j])||!std::isfinite(k[j]))return false;
    }
    point=p;tangent=t;curvature=k;return true;
}
inline bool Bounds(const Curve& c,const Point8& pole,const Point3& axis,const Point3& u,const Point3& v,
    Point8& low,Point8& high) noexcept
{
    if(!c.turns||!Detail::Positive(c.rimRadiusMm))return false;
    Point8 lo=pole,hi=pole;
    const double half=std::sin(.5*c.polarAngleRad);
    const double oneMinusCos=2.0*half*half;
    const double sn=std::sin(c.polarAngleRad);
    const double cs=c.polarAngleRad==Pi/2.0?0.0:std::cos(c.polarAngleRad);
    // Support of the whole cap in one axis. The maximum over azimuth is
    // a*(cos(theta)-1)+b*sin(theta). Its extremum is at the rim or at
    // tan(theta)=b/a. The rationalized interior formula also works near zero.
    const auto support=[&](double a,double b) noexcept {
        if(a>0.0&&b*cs<=a*sn)return (b/(Detail::Norm(a,b)+a))*b;
        return (std::max)(0.0,b*sn-a*oneMinusCos);
    };
    for(unsigned j=0;j<3U;++j){
        const double b=Detail::Norm(u[j],v[j]);
        const double error=16.0*std::numeric_limits<double>::epsilon()*c.radiusMm*
            (std::fabs(axis[j])*oneMinusCos+b*sn);
        lo[j]=std::nextafter((pole[j]-c.radiusMm*support(-axis[j],b))-error,-std::numeric_limits<double>::infinity());
        hi[j]=std::nextafter((pole[j]+c.radiusMm*support(axis[j],b))+error,std::numeric_limits<double>::infinity());
        if(!std::isfinite(lo[j])||!std::isfinite(hi[j]))return false;
    }
    low=lo;high=hi;return true;
}
}
