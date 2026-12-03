#pragma once
#include "NCG76OscillationMode.h"
#include "NCG76OrbitPlan.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

// Bounded, allocation-free local-plane clipping. The contour is rotated by K
// before its pieces are intersected with the fixed U/V quadrant half-planes.
// The open tour joins disconnected boundary runs only through the center.
// No absolute machine coordinate or per-axis velocity is clipped here.
namespace NCG76QuadrantGeometry
{
constexpr unsigned FullMask=15U,MaximumPieces=24U,MaximumSamples=52U;
constexpr double Pi=3.141592653589793238462643383279502884;
struct Point { double x=0.0,y=0.0; };
struct Piece
{
    Point begin{},end{};
    double length=0.0,prefix=0.0,startAngle=0.0,endAngle=0.0;
    double progressBegin=0.0,progressEnd=0.0;
    bool circle=false,perimeter=false;
};
struct Summary { unsigned count=0U,samples=0U;double length=0.0,perimeter=0.0; };
inline bool ValidMask(unsigned mask) noexcept {return mask>0U&&mask<=FullMask;}
inline bool IsGrowingPolygon(unsigned mode) noexcept
{return mode==12U||mode==13U||mode==16U||mode==22U||mode==23U||mode==26U;}
inline bool SamePoint(const Point& a,const Point& b) noexcept {return a.x==b.x&&a.y==b.y;}
inline double Distance(const Point& a,const Point& b) noexcept {return std::hypot(b.x-a.x,b.y-a.y);}
inline unsigned Quadrant(const Point& p) noexcept
{return p.y>=0.0?(p.x>=0.0?0U:1U):(p.x<0.0?2U:3U);}
inline bool Allowed(unsigned mask,const Point& p) noexcept
{
    if(!ValidMask(mask)||!std::isfinite(p.x)||!std::isfinite(p.y))return false;
    // Axes belong to the closure of either adjacent selected quadrant.
    if(p.x==0.0&&p.y==0.0)return true;
    if(p.x==0.0)return p.y>0.0?(mask&3U)!=0U:(mask&12U)!=0U;
    if(p.y==0.0)return p.x>0.0?(mask&9U)!=0U:(mask&6U)!=0U;
    return (mask&(1U<<Quadrant(p)))!=0U;
}
inline Point CirclePoint(double angle) noexcept
{
    if(angle>2.0*Pi)angle-=2.0*Pi;
    if(angle==0.0||angle==2.0*Pi)return {1.0,0.0};
    if(angle==Pi*.5)return {0.0,1.0};
    if(angle==Pi)return {-1.0,0.0};
    if(angle==Pi*1.5)return {0.0,-1.0};
    return {std::cos(angle),std::sin(angle)};
}
inline bool ShapeVertex(unsigned mode,unsigned sides,unsigned vertex,double k,Point& point) noexcept
{
    double x=0.0,y=0.0;
    if(NCG76Mode::IsPolygon(mode)){
        if(!NCG76Mode::PolygonVertex(sides,vertex,x,y))return false;
    }else if(!NCG76Mode::UnitBoundary(mode,vertex*6U,x,y))return false;
    const auto rotated=NCG76::Detail::RotateOrbit({{x,y,0.0}},k);
    point={rotated[0],rotated[1]};return std::isfinite(point.x)&&std::isfinite(point.y);
}
inline Point Interpolate(const Point& a,const Point& b,double t) noexcept
{return t==0.0?a:t==1.0?b:Point{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t};}

// If a selected run crosses vertex zero, start traversal in the omitted
// quadrant just before that run. Otherwise the seam splits one connected
// perimeter and boundary() would insert an artificial trip through center.
struct TourStart { unsigned edge=0U,splitQuadrant=4U; };
inline TourStart StartOfTour(unsigned mode,unsigned sides,double k,unsigned mask) noexcept
{
    if(mask==FullMask)return {};
    const unsigned shape=NCG76Mode::CanonicalContourMode(mode);
    // A clipped circle has fixed U/V quadrants. Polygons retain their K-rotated vertices.
    double seam=shape==11U?0.0:k+(shape==12U?45.0:0.0);
    if(seam<0.0)seam+=360.0;
    if(seam>=360.0)seam=0.0;
    const unsigned after=static_cast<unsigned>(seam/90.0);
    const unsigned before=seam==90.0*after?(after+3U)%4U:after;
    if(!(mask&(1U<<before))||!(mask&(1U<<after)))return {};
    unsigned entry=before;
    for(unsigned steps=0U;steps<3U&&(mask&(1U<<((entry+3U)%4U)));++steps)
        entry=(entry+3U)%4U;
    if(shape==11U)return {entry,4U};

    // Using the midpoint of the preceding omitted quadrant keeps the cut
    // away from shared edges. A regular outline has equally spaced vertices.
    const unsigned omitted=(entry+3U)%4U;
    const unsigned count=NCG76Mode::IsPolygon(mode)?sides:4U;
    double delta=90.0*omitted+45.0-seam;
    if(delta<0.0)delta+=360.0;
    const double slot=delta*(count/360.0);
    const unsigned slotIndex=static_cast<unsigned>(slot);
    const unsigned lower=slotIndex%count;
    const double beforeCut=(slot-slotIndex)*(360.0/count);
    if(beforeCut<=45.0)return {lower,4U};
    if(360.0/count-beforeCut<=45.0)return {(lower+1U)%count,4U};
    // A triangle can cross the entire omitted quadrant on one side. Emit
    // the portion after the cut first and postpone its other portion to the end.
    return {lower,omitted};
}

template<class Visitor> inline bool Visit(unsigned mode,unsigned sides,double k,unsigned mask,Visitor&& visitor,Summary& summary) noexcept
{
    summary=Summary{};
    if(!ValidMask(mask)||!NCG76Mode::IsRecognized(mode)||!NCG76::ValidShapeAngle(k)||
       (NCG76Mode::IsPolygon(mode)?!NCG76Mode::ValidPolygonSides(sides):sides!=0U))return false;
    bool have=false;Point previous{};double progress=0.0;
    double cosine=1.0,sine=0.0;
    if(k==90.0){cosine=0.0;sine=1.0;}else if(k== -90.0){cosine=0.0;sine=-1.0;}
    else if(k==180.0||k== -180.0){cosine=-1.0;sine=0.0;}
    else if(k!=0.0){const double radians=k*(Pi/180.0);cosine=std::cos(radians);sine=std::sin(radians);}
    const auto vertex=[&](unsigned index,Point& point) noexcept {
        double x=0.0,y=0.0;
        const bool ok=NCG76Mode::IsPolygon(mode)?NCG76Mode::PolygonVertex(sides,index,x,y):
            NCG76Mode::UnitBoundary(mode,index*6U,x,y);
        if(!ok)return false;
        point={x*cosine-y*sine,x*sine+y*cosine};return true;
    };
    const auto emit=[&](Piece p) noexcept {
        if(!std::isfinite(p.length)||p.length<=0.0||summary.count>=MaximumPieces)return false;
        p.prefix=summary.length;p.progressBegin=progress;
        if(p.perimeter)progress+=p.length;
        p.progressEnd=progress;
        ++summary.count;summary.length+=p.length;
        return std::isfinite(summary.length)&&visitor(p,summary.count-1U);
    };
    const auto boundary=[&](Piece p) noexcept {
        if(have&&!SamePoint(previous,p.begin)){
            const double gap=Distance(previous,p.begin);
            if(gap>128.0*std::numeric_limits<double>::epsilon()){
                Piece inward{};inward.begin=previous;inward.end={0.0,0.0};inward.length=Distance(inward.begin,inward.end);
                Piece outward{};outward.begin={0.0,0.0};outward.end=p.begin;outward.length=Distance(outward.begin,outward.end);
                if(!emit(inward)||!emit(outward))return false;
            }else p.begin=previous;
        }
        if(!emit(p))return false;
        previous=p.end;have=true;return true;
    };
    const TourStart tour=StartOfTour(mode,sides,k,mask);
    if(NCG76Mode::CanonicalContourMode(mode)==11U){
        for(unsigned offset=0U;offset<4U;++offset){
            const unsigned begin=(tour.edge+offset)%4U;
            if(!(mask&(1U<<begin)))continue;
            unsigned end=begin+1U;
            // An uninterrupted circular run can cross +U. Keep its angle
            // increasing across that seam for braking, reverse and replay.
            while(offset+1U<4U&&(mask&(1U<<(end%4U)))){++offset;++end;}
            Piece p{};p.startAngle=static_cast<double>(begin)*(Pi*.5);p.endAngle=static_cast<double>(end)*(Pi*.5);
            p.begin=CirclePoint(p.startAngle);p.end=CirclePoint(p.endAngle);
            p.length=p.endAngle-p.startAngle;p.circle=p.perimeter=true;
            if(!boundary(p))return false;
        }
    }else{
        const unsigned count=NCG76Mode::IsPolygon(mode)?sides:4U;
        const bool split=tour.splitQuadrant<4U;
        Point previousVertex{};if(!vertex(tour.edge,previousVertex))return false;
        for(unsigned offset=0U;offset<count+(split?1U:0U);++offset){
            unsigned edge=tour.edge+offset;
            if(edge>=count)edge-=count;
            Point a=previousVertex,b{};if(!vertex(edge+1U,b))return false;previousVertex=b;
            double cuts[4]={0.0,1.0,0.0,0.0};unsigned n=2U;
            const double dx=b.x-a.x,dy=b.y-a.y;
            const double tx=dx!=0.0?-a.x/dx:-1.0,ty=dy!=0.0?-a.y/dy:-1.0;
            if(tx>0.0&&tx<1.0)cuts[n++]=tx;
            if(ty>0.0&&ty<1.0)cuts[n++]=ty;
            for(unsigned i=1U;i<n;++i)for(unsigned j=i;j>0U&&cuts[j]<cuts[j-1U];--j)std::swap(cuts[j],cuts[j-1U]);
            Piece edgePiece{};
            for(unsigned i=1U;i<n;++i){
                const double lo=cuts[i-1U],hi=cuts[i];if(!(hi>lo))continue;
                const Point mid=Interpolate(a,b,lo+(hi-lo)*.5);
                if(!Allowed(mask,mid))continue;
                if(split&&(offset==0U||offset==count)){
                    const bool positiveX=tour.splitQuadrant==0U||tour.splitQuadrant==3U;
                    const bool positiveY=tour.splitQuadrant<2U;
                    const double cross=(positiveX?mid.y:-mid.y)-(positiveY?mid.x:-mid.x);
                    if((offset==0U)!=(cross>=0.0))continue;
                }
                Piece p{};p.begin=Interpolate(a,b,lo);p.end=Interpolate(a,b,hi);
                if(lo==tx)p.begin.x=0.0;if(hi==tx)p.end.x=0.0;
                if(lo==ty)p.begin.y=0.0;if(hi==ty)p.end.y=0.0;
                p.length=Distance(p.begin,p.end);p.perimeter=true;
                // A rotated cardinal endpoint can have a trig-sized residue;
                // true zero-length clips are coalesced, never normalized.
                if(p.length<=128.0*std::numeric_limits<double>::epsilon())continue;
                if(!NCG76Mode::HasFixedStraightSides(mode)&&!IsGrowingPolygon(mode)){
                    if(!boundary(p))return false;
                    continue;
                }
                // A quadrant line inside one selected side changes neither
                // its fixed perimeter nor the quadratic traced while growing.
                // The next authored corner starts a new edgePiece.
                if(edgePiece.length>0.0&&SamePoint(edgePiece.end,p.begin)){
                    edgePiece.end=p.end;edgePiece.length=Distance(edgePiece.begin,p.end);
                }else{
                    if(edgePiece.length>0.0&&!boundary(edgePiece))return false;
                    edgePiece=p;
                }
            }
            if(edgePiece.length>0.0&&!boundary(edgePiece))return false;
        }
    }
    summary.perimeter=progress;
    return have&&summary.count>0U&&std::isfinite(progress)&&progress>0.0;
}
inline unsigned Subdivisions(unsigned mode,const Piece& p,double perimeter) noexcept
{
    if(!p.perimeter||NCG76Mode::HasFixedStraightSides(mode))return 1U;
    const double ratio=24.0*(p.length/perimeter);
    const double rounded=std::ceil(ratio-32.0*std::numeric_limits<double>::epsilon()*(std::max)(1.0,ratio));
    return rounded>0.0?static_cast<unsigned>(rounded):1U;
}
inline bool Describe(unsigned mode,unsigned sides,double k,unsigned mask,Summary& summary) noexcept
{
    Summary s{};if(!Visit(mode,sides,k,mask,[](const Piece&,unsigned) noexcept {return true;},s))return false;
    unsigned samples=0U;Summary check{};
    if(!Visit(mode,sides,k,mask,[&](const Piece& p,unsigned) noexcept {
        samples+=Subdivisions(mode,p,s.perimeter);return samples<=MaximumSamples;
    },check))return false;
    s.samples=samples;summary=s;return true;
}
// Fast views borrow the immutable admission-derived perimeter. Their visitor
// stops at the requested piece/sample; no path array or repeated summary is
// constructed on the RT callback. Valid() rederives every cache field.
inline bool PieceAtKnown(unsigned mode,unsigned sides,double k,unsigned mask,unsigned index,double perimeter,Piece& output) noexcept
{
    output=Piece{};if(!std::isfinite(perimeter)||perimeter<=0.0)return false;
    bool found=false;Summary s{};
    (void)Visit(mode,sides,k,mask,[&](const Piece& p,unsigned i) noexcept {
        if(i==index){output=p;found=true;return false;}return true;
    },s);
    if(!found)return false;
    output.progressBegin/=perimeter;output.progressEnd/=perimeter;
    if(output.progressEnd>1.0&&output.progressEnd<1.0+1.e-14)output.progressEnd=1.0;
    return true;
}
inline bool SampleAtKnown(unsigned mode,unsigned sides,double k,unsigned mask,unsigned index,double perimeter,
    unsigned sampleCount,Point& point,double& progress) noexcept
{
    point=Point{};progress=0.0;if(!std::isfinite(perimeter)||perimeter<=0.0||index>sampleCount)return false;
    bool found=false;unsigned current=0U;Summary check{};
    (void)Visit(mode,sides,k,mask,[&](const Piece& p,unsigned pieceIndex) noexcept {
        const unsigned n=Subdivisions(mode,p,perimeter);
        if(index==0U&&pieceIndex==0U){point=p.begin;progress=0.0;found=true;return false;}
        if(index>current&&index<=current+n){
            const unsigned step=index-current;const double f=static_cast<double>(step)/static_cast<double>(n);
            point=step==n?p.end:p.circle?CirclePoint(p.startAngle+(p.endAngle-p.startAngle)*f):Interpolate(p.begin,p.end,f);
            const double along=step==n?p.progressEnd:p.progressBegin+(p.progressEnd-p.progressBegin)*f;
            progress=index==sampleCount?1.0:along/perimeter;found=true;return false;
        }
        current+=n;return current<=MaximumSamples;
    },check);
    return found&&std::isfinite(progress)&&progress>=0.0&&progress<=1.0&&Allowed(mask,point);
}
inline bool PieceAt(unsigned mode,unsigned sides,double k,unsigned mask,unsigned index,Piece& output,Summary* metadata=nullptr) noexcept
{
    output=Piece{};bool found=false;Summary s{};
    if(!Visit(mode,sides,k,mask,[&](const Piece& p,unsigned i) noexcept {if(i==index){output=p;found=true;}return true;},s)||!found)return false;
    output.progressBegin/=s.perimeter;output.progressEnd/=s.perimeter;
    if(output.progressEnd>1.0&&output.progressEnd<1.0+1.e-14)output.progressEnd=1.0;
    if(metadata)*metadata=s;return true;
}
inline bool SampleAt(unsigned mode,unsigned sides,double k,unsigned mask,unsigned index,Point& point,double& progress,unsigned* count=nullptr) noexcept
{
    point=Point{};progress=0.0;Summary s{};
    if(!Visit(mode,sides,k,mask,[](const Piece&,unsigned) noexcept {return true;},s))return false;
    bool found=false;unsigned current=0U;Summary check{};
    if(!Visit(mode,sides,k,mask,[&](const Piece& p,unsigned pieceIndex) noexcept {
        const unsigned n=Subdivisions(mode,p,s.perimeter);
        if(index==0U&&pieceIndex==0U){point=p.begin;progress=0.0;found=true;}
        if(index>current&&index<=current+n){
            const unsigned step=index-current;const double f=static_cast<double>(step)/static_cast<double>(n);
            point=step==n?p.end:p.circle?CirclePoint(p.startAngle+(p.endAngle-p.startAngle)*f):Interpolate(p.begin,p.end,f);
            const double along=step==n?p.progressEnd:p.progressBegin+(p.progressEnd-p.progressBegin)*f;
            progress=along/s.perimeter;found=true;
        }
        current+=n;return current<=MaximumSamples;
    },check)||!found)return false;
    if(index==current)progress=1.0;
    if(count)*count=current;
    return std::isfinite(progress)&&progress>=0.0&&progress<=1.0&&Allowed(mask,point);
}
}
