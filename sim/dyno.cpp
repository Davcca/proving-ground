#include "dyno.hpp"
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace pg::dyno {
bool Setup::valid()const{
    return mode>=Mode::Sweep&&mode<Mode::Count&&motors<Motors::Count&&speed>=40&&speed<=200&&mass>=608&&mass<=5000&&
        grade>=0&&grade<=20&&charge>=5&&charge<=100&&pack>=-20&&pack<=50;
}
void Stand::attach(const Car& car,const Setup& cfg){
    *this={};mass=cfg.mass;
    grade=cfg.grade;
    target=cfg.mode==Mode::Hold?0.:cfg.speed/3.6;
    auto body=car.frame();
    for(int i=0;i<4;i++){
        auto& tie=ties[i];
        tie.at={front(i)?3.52:-.76,side(i)*.624,.235};
        tie.anchor={rollerStart+(front(i)?5.32:-2.56),builder::center+side(i)*2.02,.083};
        tie.rest=norm(body*tie.at-tie.anchor)-.0075;
    }
}
void Stand::restrain(Car& car,BodyLoad& loads){
    auto& a=car.state;
    auto& pose=a.body;
    // transmit evaluates shaft work at the start of the substep. Pair
    // motor torque with that angular speed, before rotor acceleration.
    for(int j=0;j<2;j++)shaftOmega[j]=a.ev.motor[j].shaft;
    // The chassis is free to pitch, roll, yaw and heave. Each tie is
    // tension-only. Apply its force at the actual body attachment.
    for(auto& tie:ties){
        V lever=tie.at-car.sprung.center;
        V offset=tie.anchor-(pose*lever);
        double length=norm(offset);
        V along=unit(offset);
        double rate=dot(along,a.v+pose.r*cross(a.w,lever));
        tie.tension=length<=tie.rest?0.:max(0.,260000.*(length-tie.rest)-8500.*rate);
        loads.add(pose.r.inv(along*tie.tension),lever);
    }
    // A speed feed from the linked drums enables the ordinary vehicle
    // governor, ABS, lift-off regeneration and speed-related cooling.
    // The tire patches themselves use the moving contact plane.
    a.pathSpeed=dot(a.v,pose.r.a)+speed;
}
void Stand::integrate(Car& car,double h){
    auto& a=car.state;auto& bank=a.drums;
    shaftJ+=h*(a.ev.motor[0].mechanical+a.ev.motor[1].mechanical);
    returnedJ+=h*max(0.,-a.ev.dc);
    for(auto& wheel:a.wheels)slipJ+=h*wheel.slipPower;
    double force[2]{};
    for(int i=0;i<4;i++)force[i/2]-=bank.rotors[i].pending;
    double j=force[0]+force[1],free=speed+j/mass;
    impulse+=j;
    // Positive speed means the surface runs towards the rear. The
    // instantaneous power includes acceleration of the drum inertia.
    double mid=.5*(speed+free);
    energy+=mid*j;
    for(int i=0;i<2;++i)axleJ[i]+=force[i]*mid;
    // Passive simulated road load plus the eddy brake at the set speed.
    // Even at zero speed neither can drive a drum in the other direction.
    double drag=36.+6.4*abs(free)+.303*free*free;
    double slope=grade*.01;
    drag+=mass*gravity*slope/std::sqrt(1.+slope*slope);
    double coast=approach(free,0.,h*drag/mass);
    double end=target>0.?clamp(coast,-target,target):coast;
    resistance+=.5*mass*(free-coast)*(free+coast);
    absorbed+=.5*mass*(coast-end)*(coast+end);
    double dx=.5*h*(speed+end);
    speed=end;travel+=dx;
    if(j||end||bank.used){
        bank.used=15;bank.active=end?15:0;
        for(int i=0;i<4;i++){
            // All four belts share a rigid shaft. Keep the same signed
            // surface travel as the free rig for replay-independent art.
            auto& r=bank.rotors[i];
            r.travel=-travel;r.speed=-speed;r.pending=0.;
            if(abs(speed)>abs(r.peak))r.peak=-speed;
            r.loss=(resistance+absorbed)*rollers::heavy/mass;
            r.contact=r.loss+r.energy(rollers::heavy);
        }
    }
}
void Run::reset(Car& car,const pg::Setup& base,const Setup& cfg){
    if(!cfg.valid())throw std::invalid_argument("Invalid dynamometer setup");
    auto s=base;
    s.road.track={};
    s.road.track.enabled=1;
    s.road.track.bays[0]={builder::Shape::Rollers,rollers::ballast,0,0};
    s.road.weather=Weather::Clear;
    s.road.wind={};s.carrier={};
    s.initialSOC=cfg.charge*.01;s.packC=cfg.pack;
    s.load.drive.set(cfg.motors);
    s.load.study=Study::None;
    car=Car(s);
    car.place({rollerStart,builder::center,0.},0.);
    setup=cfg;stage=Stage::Ready;stats={};since=settled=0;sum={};
    samples.clear();samples.reserve(limit);crossing.clear();crossing.reserve(300);
    rig.attach(car,cfg);
}
int Run::gradeAt(int tick)const{
    if(setup.mode!=Mode::Hold)return setup.grade;
    static constexpr int grades[]={0,9,3,14,0};
    return grades[clamp(tick/sectionTicks,0,sections-1)];
}
int Run::targetAt(int tick)const{
    if(setup.mode!=Mode::Hold)return setup.speed;
    static constexpr int speeds[]={80,80,65,65,90};
    return speeds[clamp(tick/sectionTicks,0,sections-1)];
}
bool Run::step(Car& car,double accelerator,double brake){
    if(done())return false;
    int tick=ticks();
    auto mode=setup.mode;
    auto change=[&](Stage s){stage=s;since=tick;};
    if(stage==Stage::Ready)change(mode==Mode::Sweep?Stage::Pull:Stage::Manual);
    int lapse=tick-since;
    int progress=holdAt();
    int target=targetAt(progress);
    rig.grade=gradeAt(progress);
    if(mode==Mode::Sweep){
        if(stage==Stage::Pull&&rig.speed*3.6>=setup.speed-.01){
            stats.limitAt=tick;change(Stage::Hold);
        }else if(stage==Stage::Pull&&lapse>=20*500)change(Stage::Lift);
        else if(stage==Stage::Hold&&lapse>=1500)change(Stage::Lift);
        else if(stage==Stage::Lift&&lapse>=1250)change(Stage::Brake);
        else if(stage==Stage::Brake&&((lapse>=300&&settled>=100)||lapse>=35*500)){
            change(Stage::Finish);return false;
        }
        accelerator=stage==Stage::Pull||stage==Stage::Hold?1.:0.;
        brake=stage==Stage::Brake?1.:0.;
    }
    Controls u{};u.gear=1;
    u.flags=Controls::Raw|Controls::NoESC;
    if(!setup.traction)u.flags|=Controls::NoTC;
    if(!setup.abs)u.flags|=Controls::NoABS;
    if(!setup.regen)u.flags|=Controls::Coast;
    u.power=sat(accelerator);u.brake=sat(brake);
    const auto work=rig.axleJ;
    auto dc=[&]{
        const auto& e=car.state.ev;
        return e.usedJ-e.recoveredJ-e.heatJ;
    };
    double dc0=dc(),shaft0=rig.shaftJ,slip0=rig.slipJ;
    const auto before=rig.impulse;
    const auto load=rig.resistance+rig.absorbed;
    car.step(u,spec::tick,ShaftControl::Governed,&rig);
    auto& a=car.state;auto& ev=a.ev;
    // advanceBody publishes world speed. Keep the sensor on belt-relative
    // speed between ticks too, including the pedal and sound callbacks.
    a.pathSpeed=dot(a.v,a.body.r.a)+rig.speed;
    if(stage==Stage::Brake){
        // Tension released at the first zero crossing can turn the drums
        // backwards. Let that energy dissipate before ending the reading.
        if(abs(rig.speed)<.025&&abs(a.pathSpeed)<.035)++settled;
        else settled=0;
    }
    Sample s;
    s.clock=a.clock;s.kmh=3.6*rig.speed;s.power=u.power;s.brake=u.brake;
    s.demand=target;s.grade=rig.grade;s.travel=rig.travel;
    s.stored=.001*rig.kinetic();s.loss=.001*(rig.resistance+rig.absorbed);
    s.pack=(dc()-dc0)*(.001/spec::tick);
    s.shaft=(rig.shaftJ-shaft0)*(.001/spec::tick);
    s.tireLoss=(rig.slipJ-slip0)*(.001/spec::tick);
    s.amps=ev.current;s.voltage=ev.volt;
    s.cell=ev.pack;s.charge=100.*ev.soc;s.abs=ev.antilock;s.traction=ev.traction;
    s.pull=(rig.impulse-before)/spec::tick;
    s.load=(rig.resistance+rig.absorbed-load)*(.001/spec::tick);
    for(int i=0;i<2;++i){
        auto& m=ev.motor[i];
        s.axle[i]=(rig.axleJ[i]-work[i])*(.001/spec::tick);
        s.motor[i]=m.mechanical*.001;
        s.rpm[i]=rig.shaftOmega[i]*spec::rpm;s.heat[i]=m.temp;s.torque[i]=m.torque;s.contact+=s.axle[i];
    }
    for(int i=0;i<4;++i){
        auto& w=a.wheels[i];
        s.restraint=max(s.restraint,rig.ties[i].tension);
        s.disc=max(s.disc,w.brake.rotor);
        s.slip=max(s.slip,abs(w.omega*w.re-w.surfaceSpeed));
        s.grip=max(s.grip,w.grip);
    }
    stats.net+=s.pack*spec::tick;
    stats.returned=rig.returnedJ*.001;
    stats.shaft+=s.shaft*spec::tick;
    stats.tireHeat+=s.tireLoss*spec::tick;
    stats.peakSpeed=max(stats.peakSpeed,s.kmh);
    if(stats.first100<0&&s.kmh>=100.-1.e-6)stats.first100=tick+1;
    auto peak=[&](int i,double Sample::*field,double& mean,int& at){
        sum[i]+=s.*field;
        if(tick>=window)sum[i]-=samples[tick-window].*field;
        mean=sum[i]/min(window,tick+1);
        // Require a complete 100 ms window for any published peak.
        if(tick>=window-1){
            auto better=[&](int addr){
                if(addr<0)return true;
                switch(i){
                    case 0:return mean>samples[addr].packMean;
                    case 1:return mean>samples[addr].shaftMean;
                    case 2:return mean>samples[addr].contactMean;
                    default:return mean>samples[addr].forceMean;
                }
            };
            if(better(at))at=tick;
        }
    };
    peak(0,&Sample::pack,s.packMean,stats.topPack);
    peak(1,&Sample::shaft,s.shaftMean,stats.topShaft);
    peak(2,&Sample::contact,s.contactMean,stats.topWheel);
    peak(3,&Sample::pull,s.forceMean,stats.topForce);
    samples.push_back(s);
    if(!tick)crossing.push_back(0);
    while(crossed()<320&&s.kmh+1.e-6>=crossed()+1)crossing.push_back(tick);
    if(mode==Mode::Hold){
        if(stats.limitAt<0){
            if(s.kmh>=78.||ticks()>=10*500){stats.limitAt=ticks();change(Stage::Hold);}
        }else{
            if(abs(s.kmh-target)<=2.){
                ++stats.inBand;stats.longest=max(stats.longest,++stats.streak);
            }else{++stats.miss;stats.streak=0;}
            if(holdAt()==holdTicks)change(Stage::Finish);
        }
    }
    if(ticks()>=limit)change(Stage::Finish);
    if(!car.healthy()||s.restraint>60000.||a.ev.cut>0.)change(Stage::Stopped);
    return true;
}
bool Run::csv(const std::filesystem::path& dest)const{
    namespace fs=std::filesystem;
    if(samples.empty()||dest.empty())return false;
    auto tmp=dest;tmp+=".part";
    std::error_code e;
    if(fs::exists(dest,e)||e||fs::exists(tmp,e)||e)return false;
    std::ofstream out(tmp,std::ios::out|std::ios::binary);
    if(!out)return false;
    out.imbue(std::locale::classic());
    out<<"time_s,belt_kmh,accelerator,brake,dc_kW,shaft_kW,belt_kW,pull_N,load_kW,"
          "front_belt_kW,rear_belt_kW,front_motor_instant_kW,rear_motor_instant_kW,front_rpm,rear_rpm,"
          "front_C,rear_C,volts,amps,battery_C,soc_pct,max_disc_C,max_slip_mps,max_grip,"
          "abs,traction,dc_100ms_kW,shaft_100ms_kW,belt_100ms_kW,pull_100ms_N,max_tie_N,"
          "grade_pct,target_kmh,travel_m,inertia_kJ,loss_kJ,slip_kW,front_Nm,rear_Nm,mass_kg,motors,tc_on,abs_on,regen_on\n";
    out<<std::setprecision(10);
    for(const auto& s:samples){
        out<<s.clock;
        for(double x:{s.kmh,s.power,s.brake,s.pack,s.shaft,s.contact,s.pull,s.load,
            s.axle[0],s.axle[1],s.motor[0],s.motor[1],s.rpm[0],s.rpm[1],s.heat[0],s.heat[1],
            s.voltage,s.amps,s.cell,s.charge,s.disc,s.slip,s.grip,s.abs,s.traction,
            s.packMean,s.shaftMean,s.contactMean,s.forceMean,s.restraint,s.grade,
            s.demand,s.travel,s.stored,s.loss,s.tireLoss,s.torque[0],s.torque[1]})out<<','<<x;
        out<<','<<setup.mass<<','<<DriveKit::name(setup.motors)<<','<<setup.traction
           <<','<<setup.abs<<','<<setup.regen<<'\n';
    }
    out.close();
    // Publish only a finished file. Hard-link creation fails atomically if
    // another session has already published the same recording.
    if(out)fs::create_hard_link(tmp,dest,e);
    bool ok=out&&!e;
    fs::remove(tmp,e);
    return ok;
}
} // namespace pg::dyno
