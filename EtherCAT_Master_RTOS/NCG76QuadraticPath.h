#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

// P(u) = start + B*u + C*u^2. The stationary-coordinate origin is supplied by
// the caller so that small displacements are independent of table position.
namespace NCG76QuadraticPath {
using Vec3=std::array<double,3>;
struct Path {
    Vec3 velocity{},rate{},normal{};
    double scale=0.0,delta=0.0,along=0.0,altitude=0.0;
    double startSpeed=0.0,endSpeed=0.0,area=0.0,unitLength=0.0;
    double length=0.0,maxCurvature=0.0;
};
namespace Detail {
inline double Norm(const Vec3& v) noexcept
{return std::hypot(std::hypot(v[0],v[1]),v[2]);}
inline double Dot(const Vec3& a,const Vec3& b) noexcept
{return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double DifferenceOfProducts(double a,double b,double c,double d) noexcept
{
    const double cd=c*d;
    return std::fma(a,b,-cd)+std::fma(-c,d,cd);
}
inline Vec3 Cross(const Vec3& a,const Vec3& b) noexcept
{return {{DifferenceOfProducts(a[1],b[2],a[2],b[1]),
          DifferenceOfProducts(a[2],b[0],a[0],b[2]),
          DifferenceOfProducts(a[0],b[1],a[1],b[0])}};}
inline double HyperbolicAngle(double x,double h) noexcept
{
    const double ratio=x/h;
    if(std::isfinite(ratio))return std::asinh(ratio);
    return std::copysign(std::log(std::fabs(x))-std::log(h)+0.69314718055994530942,x);
}
// With x parallel to P'' and h the perpendicular speed, the integrand is
// hypot(x,h). The divided difference avoids subtracting two close primitives
// when a clip is short or P'' approaches zero.
inline double Station(const Path& p,double u) noexcept
{
    if(!u)return 0.0;
    if(!p.area)return u*(p.startSpeed+0.5*u*(p.endSpeed-p.startSpeed));
    const double dx=p.delta*u,x=std::fma(p.delta,u,p.along);
    const double sum=p.startSpeed+std::hypot(x,p.altitude);
    const double q=(p.along+x)/sum,r=dx/sum;
    double mean=0.25*sum*(1.0+q*q);
    if(r<0.02){
        const double z=r*r;
        const double factor=1.0+z*(1.0/3.0+z*(1.0/5.0+z*(1.0/7.0+z/9.0)));
        mean+=(p.altitude/sum)*p.altitude*factor;
    }else if(r<0.6){
        mean+=(p.altitude/sum)*p.altitude*(std::log1p(2.0*r/(1.0-r))/(2.0*r));
    }else{
        const double angle=HyperbolicAngle(x,p.altitude)-HyperbolicAngle(p.along,p.altitude);
        mean+=0.5*(p.altitude/dx)*p.altitude*angle;
    }
    return u*mean;
}
inline double Curvature(const Path& p,double speed) noexcept
{return ((p.area/speed)/speed)/speed/p.scale;}
}
inline bool Build(const Vec3& b,const Vec3& c,Path& output) noexcept
{
    Path p{};
    for(unsigned i=0U;i<3U;++i){
        if(!std::isfinite(b[i])||!std::isfinite(c[i]))return false;
        p.scale=(std::max)(p.scale,(std::max)(std::fabs(b[i]),std::fabs(c[i])));
    }
    if(!p.scale)return false;
    // A binary scale preserves nearly parallel polynomial coefficients.
    int exponent=0;
    (void)std::frexp(p.scale,&exponent);
    p.scale=std::ldexp(1.0,exponent-1);
    Vec3 end{};
    for(unsigned i=0U;i<3U;++i){
        p.velocity[i]=b[i]/p.scale;p.rate[i]=2.0*(c[i]/p.scale);
        end[i]=p.velocity[i]+p.rate[i];
    }
    p.startSpeed=Detail::Norm(p.velocity);p.endSpeed=Detail::Norm(end);
    p.delta=Detail::Norm(p.rate);
    // Compute the native curvature from the supplied polynomial coefficients,
    // including the component perpendicular to a nearly straight side.
    const Vec3 cross=Detail::Cross(p.velocity,p.rate);
    p.area=Detail::Norm(cross);
    if(p.area){
        Vec3 direction{};
        for(unsigned i=0U;i<3U;++i){
            p.normal[i]=cross[i]/p.area;direction[i]=p.rate[i]/p.delta;
        }
        p.along=Detail::Dot(p.velocity,direction);p.altitude=p.area/p.delta;
        const double endAlong=Detail::Dot(end,direction);
        const double minimum=p.along>=0.0?p.startSpeed:endAlong<=0.0?p.endSpeed:p.altitude;
        if(!(minimum>0.0)||!(p.altitude>0.0))return false;
        p.maxCurvature=Detail::Curvature(p,minimum)*(1.0+64.0*std::numeric_limits<double>::epsilon());
        if(!(p.maxCurvature>0.0)||!std::isfinite(p.maxCurvature))return false;
    }else if(Detail::Dot(p.velocity,end)<0.0){
        // A zero derivative inside a straight interval turns the motion back.
        // A physical reversal needs two stop-delimited legs.
        return false;
    }
    p.unitLength=Detail::Station(p,1.0);
    p.length=p.scale*p.unitLength;
    if(!(p.length>0.0)||!std::isfinite(p.length))return false;
    output=p;
    return true;
}
inline double Distance(const Path& p,double u) noexcept
{
    if(!(u>=0.0&&u<=1.0)||!(p.length>0.0))return std::numeric_limits<double>::quiet_NaN();
    return u==1.0?p.length:p.scale*Detail::Station(p,u);
}
inline double Parameter(const Path& p,double fraction) noexcept
{
    if(!(fraction>=0.0&&fraction<=1.0)||!(p.length>0.0))return std::numeric_limits<double>::quiet_NaN();
    if(fraction==0.0||fraction==1.0)return fraction;
    const double v=std::sqrt((1.0-fraction)*p.startSpeed*p.startSpeed+fraction*p.endSpeed*p.endSpeed);
    double u=fraction*((p.startSpeed+p.endSpeed)/(p.startSpeed+v));
    if(!p.area)return u;
    const double target=fraction*p.unitLength;
    const double tolerance=8.0*std::numeric_limits<double>::epsilon()*target;
    double lo=0.0,hi=1.0;
    // Positive speed gives a unique inverse. A bracket protects the Newton
    // step close to a turn, with a fixed bisection limit for RT execution.
    for(unsigned i=0U;i<64U;++i){
        const double error=Detail::Station(p,u)-target;
        if(std::fabs(error)<=tolerance)return u;
        if(error<0.0)lo=u;else hi=u;
        const double mid=lo+0.5*(hi-lo);
        if(mid==lo||mid==hi)return u;
        if(i<12U){
            const double speed=std::hypot(std::fma(p.delta,u,p.along),p.altitude);
            const double next=u-error/speed;
            if(next==u)return u;
            if(next>lo&&next<hi){u=next;continue;}
        }
        u=mid;
    }
    return u;
}
inline bool Evaluate(const Path& p,double u,Vec3& offset,Vec3& tangent,Vec3& curvature) noexcept
{
    if(!(u>=0.0&&u<=1.0)||!(p.length>0.0))return false;
    Vec3 velocity{};
    for(unsigned i=0U;i<3U;++i){
        velocity[i]=std::fma(u,p.rate[i],p.velocity[i]);
        offset[i]=p.scale*(u*std::fma(0.5*u,p.rate[i],p.velocity[i]));
        if(!std::isfinite(offset[i]))return false;
    }
    double speed=Detail::Norm(velocity);
    if(!speed&&!p.area){
        // u^2 and the symmetric end case have a well-defined one-sided
        // unit tangent when parametrized by distance.
        velocity=p.rate;
        if(u==1.0)for(double& component:velocity)component=-component;
        speed=p.delta;
    }
    if(!(speed>0.0))return false;
    for(unsigned i=0U;i<3U;++i)tangent[i]=velocity[i]/speed;
    curvature={{0.0,0.0,0.0}};
    if(p.area){
        const double magnitude=Detail::Curvature(p,speed);
        const Vec3 inward=Detail::Cross(p.normal,tangent);
        for(unsigned i=0U;i<3U;++i){
            curvature[i]=magnitude*inward[i];
            if(!std::isfinite(curvature[i]))return false;
        }
    }
    return true;
}
}
