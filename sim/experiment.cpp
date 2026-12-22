#include "experiment.hpp"
namespace pg {
Trial strikeTest(const Strike& s){
    Setup cfg;
    cfg.road.layout=s.side==1?Fixture::LeftStrike:Fixture::RightStrike;
    cfg.road.curbHeight=s.height;cfg.road.curbAngle=s.slope;cfg.road.curbX=12;
    if(!s.driver)cfg.load.driver=0;
    Car c(cfg);c.place({},0,s.speed);
    Controls coast;coast.gear=0;
    while(c.frame().p.x<6 && c.state.clock<4)c.step(coast,s.step);
    Trial trial{c,c,c};trial.intact.spec.road.layout=Fixture::Level;
    int corner=s.side==1?0:1;
    for(int k=0;k<int(6/s.step);k++){
        trial.damaged.step(coast,s.step);
        trial.intact.step(coast,s.step);
        auto& w=trial.damaged.state.wheels[corner];
        trial.peakLoad=max(trial.peakLoad,w.load);
        trial.minPressure=min(trial.minPressure,w.tire.kPa);
        trial.peakLinkN=max(trial.peakLinkN,w.damage.peak);
        if(trial.damaged.frame().p.x>21+.5*s.speed)break;
    }
    return trial;
}
Car matchCar(const Trial& t,Match which,V rear,bool siteRoad){
    bool damaged=which==Match::Damage||which==Match::Repaired||which==Match::HotDamage;
    const auto& src=damaged?t.damaged:t.intact;
    Setup setup=src.spec;setup.road.layout=siteRoad?Fixture::Site:Fixture::Level;
    Car car(setup);car.place(rear,0,60./3.6);
    auto& a=car.state;
    a.shell=src.state.shell;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];auto& r=src.state.wheels[i];
        if(which==Match::HotDamage||which==Match::HotIntact){
            auto& rubber=r.tire;
            w.tire=rubber;
            for(auto& b:w.tire.band)b.sx=b.sy=0;
            w.brake.rotor=r.brake.rotor;w.brake.pad=r.brake.pad;w.damperC=r.damperC;
        }
        w.damage=r.damage;
        w.damage.compliance=w.damage.complianceV={};
        if(which==Match::Repaired&&i<2)w.damage.tie=0;
        w.angle=geometry(w,i,0).yaw;
    }
    return car;
}
Pull pull(Car car,int side,double dt,bool brake){
    Pull out{};V initial=car.frame().p;
    int corner=side>0?0:1;
    out.toe=-side*geometry(car.state.wheels[corner],corner,0).yaw/deg;
    double avg=0,t=0;
    for(int n=0;n<10/dt;n++){
        Controls u;u.gear=0;
        if(brake&&car.frame().p.x-initial.x>31)u.brake=.32;
        car.step(u,dt);t+=dt;avg+=car.state.w.z*dt;
        if(n%int(std::round(.02/dt))==0)out.path.push_back(car.frame().p);
        if(car.state.distance>=50)break;
    }
    out.offset=car.frame().p.y-initial.y;out.yaw=car.state.w.z/deg;
    out.torque=car.state.rack.torque;out.meanYaw=avg/(t*deg);
    out.steer=car.state.rack.travel*spec::handLock/(deg*spec::rackLimit);
    return out;
}
PoseSample sample(const Car& c){
    PoseSample p{c.frame()};p.velocity=c.speed();
    for(int i=0;i<4;i++){
        auto& w=c.state.wheels[i];p.travel[i]=w.q-w.kit.lift();p.spin[i]=w.phase;p.angle[i]=w.angle;p.camber[i]=w.camber;
    }
    return p;
}
PoseSample blend(const PoseSample& a,const PoseSample& b,double t){
    PoseSample s{interpolate(a.pose,b.pose,t)};
    s.velocity=mix(a.velocity,b.velocity,t);
    for(int i=0;i<4;i++){
        s.travel[i]=mix(a.travel[i],b.travel[i],t);s.spin[i]=a.spin[i]+t*wrap(b.spin[i]-a.spin[i]);
        s.angle[i]=mix(a.angle[i],b.angle[i],t);s.camber[i]=mix(a.camber[i],b.camber[i],t);
    }
    return s;
}
}
