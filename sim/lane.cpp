#include "site.hpp"
#include "soil.hpp"
#include <mutex>
namespace pg::builder {
bool Bay::acceptsCover()const{
    return shape<Shape::Bed&&(soil::loose(Surface(left))||soil::loose(Surface(right)));
}
bool Bay::valid()const{
    if(shape>=Shape::Count||left>=int(Surface::Count)||right>=int(Surface::Count)||jet>2*winds)return false;
    if(cover&&(!(cover&7)||(cover&7)>maxCover||!acceptsCover()))return false;
    if(shape==Shape::Flat)return level==0;
    return level&&abs(int(level))<=levels&&(level>0||directional());
}
bool Track::valid()const{
    if(!enabled)return *this==Track{};
    if(enabled!=(objects?2u:1u))return false;
    for(auto& b:bays)if(!b.valid())return false;
    return true;
}
namespace {
double window(double x,double a,double b,double fade){
    return smooth(a,a+fade,x)*smooth(-b,-b+fade,-x);
}
double wave(double u){return .5-.5*std::cos(u*2*pi);}
// A loose layer always follows the soil triangulation, even on a
// washboard. Cache the exact samples, shared by both halves, the active
// lane and an independent hard-surface replay. These are geometry only.
constexpr int stride=soil::cols+1;
struct Samples {
    std::once_flag ready;
    double z[stride*(soil::rows+1)];
};
template<class F> double sample(Samples& s,double x,double y,F value){
    std::call_once(s.ready,[&](){
        for(int j=0;j<=soil::rows;j++)for(int i=0;i<=soil::cols;i++)s.z[j*stride+i]=value(i,j);
    });
    return soil::onGrid(x,y,[&](int i,int j){return s.z[j*stride+i];});
}
}
// All modules return to a level apron at the four edges. Even at full
// height the side of a jump needs a longer taper than a rumble strip.
double Bay::thickness(double x,double y)const{
    if(!cover)return rise(x,y);
    auto l=soil::loose(Surface(left)),r=soil::loose(Surface(right));
    if((!l&&!r)||!(cover&7)||(cover&7)>maxCover)return 0.;
    const double height=layerMM()*.001;
    static Samples layer[3][maxCover]{};
    return sample(layer[l==r?0:l?1:2][(cover&7)-1],x,y,[&](int i,int j){
        double v=j*soil::pitch-half;
        double side=l==r?1.:smooth(0.,.70,l?v:-v);
        return height*window(i*soil::pitch,0.,length,1.75)*smooth(0.,.68,half-abs(v))*side;
    });
}
double Bay::rise(double x,double y)const{
    if(!cover)return core(x,y);
    // Keep the clean profile and the moving surface on the same pair of
    // triangles per cell. Hard comparisons use the identical samples.
    if(shape>=Shape::Bed||abs(int(level))>levels)return 0.;
    static Samples rock[int(Shape::Bed)][2*levels+1]{};
    return sample(rock[int(shape)][levels+level],x,y,[&](int i,int j){
        return core(i*soil::pitch,j*soil::pitch-half);
    })+thickness(x,y);
}
double Bay::core(double x,double y)const{
    double h=peak();
    if(h==0.||x<=0.||x>=length||abs(y)>=half)return 0.;
    if(level<0)y=-y;
    double v=0.;
    switch(shape){
    case Shape::Bed:
    case Shape::Firm:
        return soil::onGrid(x,y,[&](int i,int j){
            return h*window(i*soil::pitch,0.,length,1.75)*smooth(0.,.50,half-abs(j*soil::pitch-half));
        });
    case Shape::Roll:
        v=wave(x/length);
        break;
    case Shape::Launch:
        // A long accelerating rise and a quick fall away. Blend the tip
        // over half a metre to keep the launch normal continuous.
        if(x<11.)v=(x*x)/(11.*11.5);
        else if(x<11.5)v=1.-sq(11.5-x)/(.5*11.5);
        else v=1.-smooth(11.5,15.5,x);
        break;
    case Shape::SpeedBumps:
        v=wave(x/4.)*wave(x/4.);
        break;
    case Shape::Wash:
        v=wave(x/.8)*window(x,0.,length,1.2);
        break;
    case Shape::Step:
        v=smooth(3.,3.55,x)*(1.-smooth(11.,14.,x));
        break;
    case Shape::OneSide:
        v=window(y,.09,1.69,.36)*window(x,1.,15.,1.)*wave((x-1.)/3.5);
        break;
    case Shape::Twist:{
        double l=wave(x/4.);
        v=window(x,.2,15.8,1.2)*mix(1.-l,l,smooth(-.62,.62,y));
        break;
    }
    case Shape::Bank:
        v=window(x,0.,16.,3.7)*sat((y+2.35)/4.7);
        break;
    case Shape::Ruts:{
        double centerline=.79+.11*std::sin(x*.94);
        double offset=abs(abs(y)-centerline);
        v=window(x,.2,15.8,1.3)*smooth(.14,.57,offset);
        break;
    }
    case Shape::Diagonal:
        v=window(x+y*.68,4.,12.,.67);
        break;
    case Shape::Rock:{
        // Four staggered ledges with a different footprint for each side.
        double l=smooth(-.45,.45,y);
        double u=x+.79*l;
        double a=window(u,1.1,3.8,.59)*mix(.25,1.,l);
        double b=window(u,4.35,7.37,.78)*mix(1.,.51,l);
        double c=window(u,8.2,11.45,.66)*mix(.56,.87,l);
        double d=window(u,11.78,15.46,.75)*mix(.89,.22,l);
        v=max({a,b,c,d})*(.935+.065*std::sin(x*4.15+y*2.83));
        break;
    }
    default:return 0.;
    }
    return h*v*smooth(0.,max(.44,h*1.35),half-abs(y));
}
} // namespace pg::builder
