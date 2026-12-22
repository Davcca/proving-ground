#include "telemetry.hpp"
#include "gust.hpp"
#include "interventions.hpp"
namespace pg::telemetry {
namespace {
Values channels(double a,double b,double c,double d){
    return {float(a),float(b),float(c),float(d)};
}
}
ContactWater::ContactWater(const Corner& w){
    if(w.detached)return;
    const auto& t=w.tire;
    tread=1000.*min({t.band[0].depth,t.band[1].depth,t.band[2].depth});
    if(w.load<1.)return;
    double gas=clamp(t.kPa/290,0.,1.65);
    for(auto& b:t.band)if(b.load>.01){
        double share=b.load/w.load;
        film+=b.waterMM()*share;
        loss+=76.5*b.hydro(abs(w.surfaceSpeed),gas,w.compound)*share;
    }
}
int DeckPoint::plate(const tilt::Bank& bank,const Corner& w,double load){
    if(!bank.touched||w.load<load||w.detached||!tilt::bounds(w.contact,.25))return -1;
    tilt::Contact c;
    if(!bank.query(w.contact,.052,c)||!c.face||c.gap>w.contact.z+.002||
       !(bank.touched&(1u<<c.plate)))return -1;
    return c.plate;
}
DeckPoint::DeckPoint(const tilt::Bank& bank,const Corner& w):id(plate(bank,w)){
    if(id<0)return;
    const auto& d=tilt::decks[id];
    degrees=bank.angle(id)/deg;
    speed=bank.velocity(id,w.contact).z;
    kNm=bank.at[id].moment*d.direction*.001;
}
void wind(Point& p,const State& a,const Setup& c,V massCenter){
    const auto w=gust::measure(a,c,massCenter);
    auto vector=[](V d){return channels(d.x,d.y,d.z,norm(d));};
    p.group[Flow]=channels(w.command,w.front,w.rear,w.mean);
    p.group[WindForce]=vector(w.force*.001);
    p.group[WindMoment]=vector(w.moment);
}
Point measure(const State& a){
    Point out;
    auto& p=out.group;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        p[Brakes][i]=float(w.brake.rotor);
        p[Skin][i]=float(w.tire.hottest());
        p[Inflation][i]=float(w.tire.kPa);
        p[FlatSpots][i]=float(w.tire.flatSpot()*1.e6);
        if(w.detached)continue;
        if(a.bridges.touched){
            DeckPoint point(a.bridges,w);
            p[DeckPitch][i]=float(point.degrees);
            p[DeckTorque][i]=float(point.kNm);
            p[FloorSpeed][i]=float(point.speed);
        }
        auto& t=a.soil.tires[i];
        p[Rut][i]=t.depth*1000.f;
        p[Packing][i]=t.packing*100.f;
        p[Rolling][i]=t.loss*100.f;
        ContactWater water(w);
        p[Film][i]=float(water.film);p[Hydro][i]=float(water.loss);p[Tread][i]=float(water.tread);
        p[Heading][i]=float(w.angle/deg);
        p[Camber][i]=float(w.camber/deg);
        p[Toe][i]=float(staticToe(w,i));
        p[Travel][i]=float(1000.*w.q);
        p[Load][i]=float(.001*w.load);
        p[WheelDrive][i]=float(w.drive);
        if(w.load<1.)continue;
        // Match tireContact's denominator. omega has already advanced
        // since this tick's forces, so deriving slip from it is inaccurate.
        p[Spin][i]=float(w.slip*max(1.25,abs(w.surfaceSpeed)));
        p[Scrub][i]=float(w.sideSpeed);
        if(w.grip>1.)p[Grip][i]=float(100.*sat(std::sqrt(w.fx*w.fx+w.fy*w.fy)/w.grip));
    }
    const auto& u=a.inputs;
    const auto& e=a.ev;
    auto& f=e.motor[0];auto& r=e.motor[1];
    p[Input]=channels(u.power*100.,u.brake*100.,u.steer*100.,a.rack.travel*100./spec::rackLimit);
    const DriveInterventions actuators(a);
    p[Aids]=channels(100.*actuators.cut,100.*actuators.relief,100.*e.stability,actuators.regenLimited?100.:0.);
    p[Power]=channels(e.dc*.001,f.electric*.001,r.electric*.001,(f.mechanical+r.mechanical)*.001);
    auto road=[&](int i){
        const auto& w=a.wheels[i];
        return w.detached||w.load<1.?0.:w.surfaceSpeed*spec::axleRatio/max(.05,w.re);
    };
    p[Shaft]=channels(f.shaft*spec::rpm,r.shaft*spec::rpm,
        (road(0)+road(1))*.5*spec::rpm,(road(2)+road(3))*.5*spec::rpm);
    p[FrontMotor]=channels(f.requested,f.permitted,f.torque,f.loadNm);
    p[RearMotor]=channels(r.requested,r.permitted,r.torque,r.loadNm);
    p[Temperature]=channels(e.pack,f.temp,r.temp,e.coolant);
    V seat=a.seatG/gravity;
    p[Seat]=channels(seat.x,seat.y,seat.z,norm(seat));
    double front=p[Load][0]+p[Load][1],rear=p[Load][2]+p[Load][3];
    p[Strike]=channels(.001*a.shell.contact,front,rear,front+rear);
    const auto& impact=a.shell.impactFrame;
    if(a.driven.count||MarkerLoads::fixture(impact.episodeObject)){
        for(int i=0;i<a.driven.count;++i){
            auto kind=MarkerType(a.driven.kinds[i]);
            int j=kind==MarkerType::Ball?0:kind==MarkerType::Barrel?1:2;
            p[Squeeze][j]=max(p[Squeeze][j],a.driven.faces[i].depth*1000.f);
        }
        if(MarkerLoads::fixture(impact.episodeObject))p[Squeeze][3]=float(impact.peakDisplacement*1000.);
    }
    for(auto bits=a.drums.used;bits;bits&=bits-1){
        int id=std::countr_zero(bits),corner=id%4;
        const auto& r=a.drums.rotors[id];
        float v=float(-3.6*r.speed);
        if(abs(v)>abs(p[BeltSpeed][corner]))p[BeltSpeed][corner]=v;
        p[BeltEnergy][corner]+=float(.001*r.contact);
    }
    if(a.bundles.touched){
        const bundles::Reading q(a.bundles);
        p[StackTravel]=channels(1000.*q.lower,1000.*q.middle,1000.*q.upper,1000.*q.shear);
        p[StackWork]=channels(.001*q.work,.001*q.stored,.001*q.damping,.001*q.stops);
    }
    return out;
}
} // namespace pg::telemetry

