#include "rollers.hpp"
#include <bit>
namespace pg::rollers {
void Bank::advance(double h,const builder::Track& track){
    for(auto bits=active;bits;bits&=bits-1){
        int id=std::countr_zero(bits);
        auto& r=rotors[id];
        const double m=mass(track,id);
        if(!h&&!r.pending){
            if(!r.speed)active&=~(1u<<id);
            continue;
        }
        double spun=r.speed+r.pending/m;
        // Midpoint work of the summed impulse, then dry bearing drag
        // and a small viscous term. Drag alone cannot reverse a belt.
        r.contact+=r.pending*(r.speed+spun)*.5;
        r.pending=0.;
        double next=h?std::copysign(max(0.,abs(spun)*m-9.*h)/(m+1.6*h),spun):spun;
        if(next==0.){next=0.;active&=~(1u<<id);}
        r.loss+=.5*m*(spun-next)*(spun+next);
        r.travel+=h*.5*(r.speed+next);
        if(abs(spun)>abs(r.peak))r.peak=spun;
        r.speed=next;
    }
}
Reading::Reading(const Bank& bank,int bay){
    uint32_t bits=bank.used;
    if(bay>=0&&bay<builder::count)bits&=15u<<(4*bay);
    for(;bits;bits&=bits-1){
        int id=std::countr_zero(bits);
        const auto& r=bank.rotors[id];
        work+=r.contact;loss+=r.loss;
        peak=max(peak,abs(r.peak)*3.6);
        if(abs(speed[id%4])<3.6*abs(r.speed))speed[id%4]=-3.6*r.speed;
    }
}
bool Bank::supports(V p,double radius)const{
    if(!active)return false;
    for(auto bits=active;bits;bits&=bits-1){
        int id=std::countr_zero(bits);
        double x=p.x-builder::begin-(id/4+.5)*builder::length;
        if(id&2)x=-x;
        double y=(p.y-builder::center)*(id&1?-1.:1.);
        if(x>=inset-radius&&x<=inset+halfLength+radius&&y>=inner-radius&&y<=outer+radius)return true;
    }
    return false;
}
bool Bank::valid(const Road& road,double now)const{
    if(active&~used)return false;
    for(int id=0;id<positions;++id){
        const auto& r=rotors[id];
        if(!(used&(1u<<id))){
            if(r!=Rotor{})return false;
            continue;
        }
        auto& track=road.track;
        if(!(track.enabled&&(mask(track.bays[id/4])&(1<<(id%4)))))return false;
        if(r.pending!=0.||bool(active&(1u<<id))!=(r.speed!=0.))return false;
        if(!(abs(r.speed)<=abs(r.peak)&&abs(r.peak)<=550.&&abs(r.travel)<=abs(r.peak)*now+1.e-5&&
             r.loss>=0.&&r.loss<1.e12&&abs(r.contact)<1.e12))return false;
        if(!(abs(r.contact-r.energy(mass(track,id))-r.loss)<1.e-5+1.e-9*(abs(r.contact)+r.loss)))return false;
    }
    return true;
}
} // namespace pg::rollers
