#include "kick.hpp"
#include <bit>
#include "weather.hpp"
namespace pg::kick {
Phase Stroke::phase(int mm,double now)const{
    if(!strokes||now<when)return {};
    // Quintic carriage trajectory with zero velocity and acceleration
    // at both ends. The cylinder returns slowly once the tires have left.
    bool home=returning>0.&&now>=returning;
    double period=home?reset:strike;
    double t=sat((now-(home?returning:when))/period);
    double s=t*t*t*(10.+t*(-15.+6.*t));
    double v=30.*sq(t)*sq(1.-t)/period;
    double distance=.001*mm;
    return {distance*(home?1.-s:s),distance*(home?-v:v)};
}
void Bank::contact(int id,int wheel,double normal,double along,double now){
    if(normal<100.)return;
    auto& q=slides[id];uint32_t flag=1u<<id;
    if(!(active&flag)){
        // A genuine rear contact closes the switch. Flying over the
        // plate, driving past it or parking the front tires cannot fire it.
        if(wheel<2||abs(along)<1.2)return;
        q={now,now,0.,0.,0.,0.,q.strokes+1,0};
        active|=flag;used|=flag;
    }
    q.last=now;
    q.tires|=1u<<wheel;
}
void Bank::advance(double now){
    for(auto bits=active;bits;bits&=bits-1){
        int i=std::countr_zero(bits);
        auto& q=slides[i];
        if(now-q.last<clear)continue;
        if(!q.returning){
            if(now-q.when>=strike+hold)q.returning=now;
        }else if(now-q.returning>=reset)active&=~(1u<<i);
    }
}
bool Bank::supports(V p,double radius,double now)const{
    if(!active||abs(p.y-builder::center)>width+radius)return false;
    for(auto bits=active;bits;bits&=bits-1){
        int i=std::countr_zero(bits);
        double x=p.x-(builder::begin+i*builder::length);
        if(x>=entry-radius&&x<exit+radius&&slides[i].phase(1,now).speed!=0.)return true;
    }
    return false;
}
Surface Bank::pavement(const Road& road,V p,double now)const{
    int i=active?slot(road.track,p):-1;
    if(i<0||!(active&(1u<<i)))return surfaceAt(road,p);
    auto slide=read(road.track,i,now);
    auto s=road.track.bays[i].material(p.y-builder::center-slide.offset);
    return road.weather==Weather::Clear?s:weather::apply(road.weather,s,p,false).type;
}
bool Bank::valid(const Road& r,double clock)const{
    if(used>=(1u<<builder::count)||(active&~used))return false;
    for(int i=0;i<builder::count;i++){
        auto& q=slides[i];
        if(!(used&(1u<<i))){if(q!=Stroke{})return false;continue;}
        if(!r.track.enabled||r.track.bays[i].shape!=builder::Shape::Kick)return false;
        if(!q.strokes||q.strokes>1000000||q.tires>15||!(q.tires&12u))return false;
        if(!(q.when>0.&&q.when<=q.last&&q.last<=clock))return false;
        if(q.returning!=0.&&!(q.returning>=q.when+strike+hold-1.e-7&&q.returning<=clock))return false;
        if(!(active&(1u<<i))&&!(q.returning>0.&&clock-q.returning>=reset-1.e-7))return false;
        if((active&(1u<<i))&&clock-q.last>clear+1.e-7&&
           (q.returning?clock-q.returning>reset+1.e-7:clock-q.when>strike+hold+1.e-7))return false;
        if(!(abs(q.front)<1.e8&&abs(q.rear)<1.e8&&abs(q.work)<1.e9))return false;
    }
    return true;
}
} // namespace pg::kick
