#include "replay.hpp"
#include "crash.hpp"

namespace pg {
std::array<double,SetupEdit::Count> SetupEdit::read(const Setup& s){
    auto& l=s.load;
    return {s.coldKPa,s.initialSOC,s.packC,l.passenger,l.ballast,s.road.air,s.road.wind.y,
            double(s.road.weather),double(l.worn),double(l.tires.front),double(l.tires.rear),
            double(l.kit.type),double(l.kit.trim),double(l.drive.motors()),double(l.drive.clutches())};
}
bool SetupEdit::valid()const{
    auto range=[&](double lo,double hi){return value>=lo&&value<=hi;};
    auto index=[&](int count){return range(0,count-1)&&value==int(value);};
    switch(field){
    case Pressure:return range(175,360);
    case Charge:return range(0,1);
    case Pack:return range(-20,56);
    case Passenger:return range(0,120);
    case Ballast:return range(0,180);
    case Air:return range(-20,45);
    case Wind:return range(-20,20);
    case Sky:return index(int(Weather::Count));
    case Wear:return index(66);
    case FrontTire:case RearTire:return index(TireSet::count);
    case Springs:return index(int(Package::Count));
    case Trim:return range(-20,20)&&std::fmod(value,5.)==0.;
    case Drive:return index(int(Motors::Count));
    case Differential:return index(int(Clutches::Count));
    default:return false;
    }
}
void SetupEdit::apply(Car& c)const{
    auto& s=c.spec;auto& a=c.state;auto& l=s.load;
    switch(field){
    case Pressure:
        s.coldKPa=value;
        for(auto& w:a.wheels){
            // Set the cold fill without cooling a hot tire or sealing a leak.
            auto& t=w.tire;
            t.mass=gasMass(value,s.road.air,tireVolume(spec::curbN/spec::tireK));
            t.kPa=pressure(t.mass,t.gas,tireVolume(w.compression));
        }
        break;
    case Charge:a.ev.soc=s.initialSOC=value;break;
    case Pack:a.ev.pack=s.packC=value;break;
    case Passenger:case Ballast:
        (field==Passenger?l.passenger:l.ballast)=value;
        resetMass(c);
        break;
    case Air:s.road.air=s.road.pavement=value;break;
    case Wind:s.road.wind.y=value;break;
    case Sky:s.road.weather=Weather(int(value));break;
    case Wear:{
        double before=l.tread();
        l.worn=uint8_t(value);
        double change=l.tread()-before;
        a.body.p+=a.body.r.c*change;
        for(auto& w:a.wheels){
            w.rad+=change;w.re+=change;
            for(auto& b:w.tire.band)b.depth=l.tread();
        }
        break;
    }
    case FrontTire:case RearTire:
        (field==FrontTire?l.tires.front:l.tires.rear)=Compound(int(value));
        for(int i=0;i<4;i++)a.wheels[i].compound=l.tires.wheel(i);
        break;
    case Springs:case Trim:{
        double before=l.kit.lift();
        if(field==Springs)l.kit.type=Package(int(value));
        else l.kit.trim=int8_t(value);
        // Keep the hubs planted. The subframe datum moves down by the
        // same distance the shell rises. Preserve travel and damper rates.
        a.body.p+=a.body.r.c*(l.kit.lift()-before);
        for(int i=0;i<4;i++){
            auto& w=a.wheels[i];w.kit=l.kit;
            if(w.detached)continue;
            auto g=geometry(w,i,a.rack.travel);
            w.angle=g.yaw;w.camber=g.camber;
            w.spring=springForce(c,i,w.damperW,w.stop);
        }
        break;
    }
    case Drive:
        l.drive.set(Motors(int(value)));
        for(int j=0;j<2;j++)if(!l.drive.powered(j)){
            auto& m=a.ev.motor[j];
            m.requested=m.permitted=m.torque=m.electric=m.mechanical=0.;
        }
        break;
    case Differential:l.drive.set(Clutches(int(value)));break;
    case Count:break;
    }
}
} // namespace pg
