#pragma once
#include "lane_driver.hpp"
namespace pg::soil::demo {
namespace b=builder;
inline b::Plan sample(Surface left,Surface right,int depth=8,int speed=24){
    b::Plan m;
    m.kmh=speed;m.kit=b::Kit::Raised;
    m.track=b::layout({b::tile(b::Shape::Bed,depth,left,right),
                       b::tile(b::Shape::Bed,depth,left,right),
                       b::tile(b::Shape::Bed,depth,left,right),{}, {}, {}, {}, {}});
    return m;
}
inline Driver controls(const Game& g,double setpoint){
    Driver u;u.analog=true;
    auto& a=g.car.state;
    auto forward=a.body.r.a;
    double v=g.car.speed();
    double y=a.body.p.y-b::center;
    double error=setpoint/3.6-v;
    u.power=sat(.115+.56*error+1.12*forward.z);
    u.brake=sat(-.28*error-.17);
    u.steer=-clamp(.19*y+1.38*angle(forward)+.23*a.w.z,-.5,.5);
    return u;
}
struct TrackData {
    int steps=0,on=0,lift=0,limit=0;
    double load=0,side=0,power=0,peakSpin=0;
    double front=0,rear=0,resist0=0,resist2=0,vmin=1.e6;
    double start=0,finish=0;
    int a=0,bands=0;
    void read(Game& g){
        auto& car=g.car;
        auto& state=car.state;
        auto x=state.body.p.x;
        steps++;
        if(x<b::begin-2.85)return;
        if(!on)start=state.clock;
        on++;
        finish=state.clock;
        power+=state.inputs.power;
        side=max(side,abs(state.body.p.y-b::center));vmin=min(vmin,car.speed()*3.6);
        for(int i=0;i<4;i++){
            auto& w=state.wheels[i];
            if(w.load<60.)lift++;
            load=max(load,w.load);
            if(w.load>=60.)peakSpin=max(peakSpin,abs(w.omega*w.re-w.surfaceSpeed));
            if(!soil::bed(car.spec.road,w.contact)||w.load<60.)continue;
            double m=std::fmod(w.contact.x-b::begin,b::length);
            if(m<2.||m>b::length-2.)continue;
            auto& t=state.soil.tires[i];
            if(i<2){a++;front+=t.depth;resist0+=t.loss;}
            else{bands++;rear+=t.depth;resist2+=t.loss;}
        }
    }
    double frontMM()const{return a?1000.*front/a:0.;}
    double rearMM()const{return bands?1000.*rear/bands:0.;}
};
inline TrackData run(Game& g,int speed,int bays=3,int limit=14000){
    TrackData data;
    for(int i=0;i<limit&&g.car.frame().p.x<b::begin+bays*b::length+1.;i++){
        g.tick(controls(g,speed));
        data.read(g);
        if(data.side>4.5||g.loc!=Location::Custom)break;
    }
    return data;
}
} // namespace pg::soil::demo
