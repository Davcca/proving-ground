#pragma once
#include "draw.hpp"
#include "pace.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "weather.hpp"
namespace pg::art::passview {
inline alpine::Reading read(const Car& car){
    auto f=car.frame();
    if(f.p.y<alpine::apron||!passOpen(car.spec.road.layout))return {};
    auto r=alpine::pass().read(f.p,f.r.a);
    if(hasTrail(car.spec.road.layout)&&timber::bounds(f.p.x,f.p.y)){
        auto b=timber::road().read(f.p,f.r.a);
        if(b.trail&&b.fix.s>4.5&&b.fix.gap<r.fix.gap)return b;
    }
    return r;
}
// Approximate the space needed to slow for the turning circle. Use
// the underlying road, not the instantaneous slip of a spinning tire.
// Advisory only. The driver retains full control at all times.
inline bool slowForSummit(const Car& car,const alpine::Reading& r){
    if(r.down||r.turn||r.warning||r.next>600.||r.fix.gap>16.)return false;
    auto& a=car.state;
    auto v=car.speed();
    if(v<9.)return false;
    auto sky=car.spec.road.weather;
    double mu=material(weather::apply(sky,r.trail?Surface::Gravel:Surface::Dry,a.body.p).type).friction;
    if(sky==Weather::Downpour)mu*=.78;
    double fade=0.;
    for(auto& wheel:a.wheels)fade+=wheel.brake.fade()*.25;
    double brake=max(.4,5.25*min(mu,1.-fade));
    return r.next<26.+v*.72+(sq(v)-36.)/(2.*brake);
}
inline std::string word(const pace::Call& c){
    if(c.note.type==pace::Type::Grade)
        return ui::fmt("%s %.0f%%",c.note.grade>0.?"Climb":"Descent",abs(c.note.grade)*100.);
    return c.name();
}
inline std::string range(double d){
    return d>1.?ui::fmt("%.0f m",5.*std::ceil(d/5.)):"Now";
}
inline std::string action(const pace::Sheet& s){
    if(!s.slowing)return "Target pace";
    if(s.urgent())return "Brake now";
    if(s.brakeIn<10.)return ui::fmt("Brake in %.0f m",std::ceil(s.brakeIn));
    return ui::fmt("Brake in %.0f m",max(5.,5.*std::round(s.brakeIn/5.)));
}
inline const pace::Call* coaching(const pace::Sheet& s){
    if(s.slowing)return &s.reason;
    for(int i=0;i<s.count;i++)if(s.next[i].kmh)return &s.next[i];
    return nullptr;
}
inline double rotor(const Car& car){
    double hot=0.;
    for(auto& wheel:car.state.wheels)hot=max(hot,wheel.brake.rotor);
    return hot;
}
// Heading up. Paint only the visible arcs and leave a margin around the
// car marker. The summit road doubles back several times in one window.
inline void roads(const alpine::Fix& fix,V center,V at,double yaw,double scale,V extent,double ahead,bool circle,bool trail,bool junction){
    using namespace ui;
    auto& road=alpine::pass();
    auto rot=rz(yaw-pi*.5);
    auto point=[&](V world){
        auto v=world-at;
        return rot*V{v.x,-v.y}*scale+Y*ahead;
    };
    auto inside=[&](V b,double rim){
        if(circle)return norm2(b)<sq(extent.x-rim);
        return abs(b.x)<extent.x-rim&&abs(b.y)<extent.y-rim;
    };
    std::vector<V> path;
    auto draw=[&](bool dirt,double along,double reach){
        auto atRoad=[&](double s){return dirt?timber::road().at(s):road.at(s);};
        double width=clamp(scale*(dirt?7.:9.),7.,circle?13.:19.);
        auto emit=[&]{
            if(path.size()>1){
                ui::stroke(path,0x9cbbb8,width+2.6,.79);
                ui::stroke(path,dirt?0x846045:0x354752,width,.98);
                ui::stroke(path,0xf2da9b,1.35,.93);
            }
            path.clear();
        };
        double low=max(0.,along-reach),high=min(dirt?timber::road().length():road.length(),along+reach);
        for(double s=low;s<=high+5.;s+=5.){
            V b=point(atRoad(min(high,s)).at);
            if(inside(b,width*.5+3.))path.push_back(b+center);
            else if(!path.empty())emit();
        }
        emit();
        for(double line:{dirt?timber::lead:alpine::lowLine,dirt?timber::road().finish():road.topLine()}){
            if(line<low||line>high)continue;
            auto p=atRoad(line);
            auto spot=point(p.at);
            if(!inside(spot,15.))continue;
            V side=left(p.dir)*(11./scale);
            ui::stroke({point(p.at+side)+center,point(p.at-side)+center},white,3.);
        }
    };
    // Mark the approach from both sides of the fork, including the
    // paved exit for someone who has just finished the return stage.
    if(junction){
        auto fork=timber::road().at(0.).at;
        double reach=(norm(extent)+abs(ahead)+10.)/scale;
        if(norm2((at-fork).flat())<sq(reach+30.))
            draw(!trail,trail?fork.y-alpine::apron:0.,2.*reach+120.);
    }
    draw(trail,fix.s,960.);
}
} // namespace pg::art::passview
