#include "model.hpp"
namespace pg {
using namespace spec;
namespace {
constexpr double gearEfficiency=.976;
constexpr double motorI(int j){return j==0?.034:.047;}
constexpr double peakTorque(int j){return j==0?239:326;}
constexpr double peakPower(int j){return j==0?158000:208000;}
double sense(State& a,double v,double amplitude){
    if(!(a.inputs.flags&Controls::SensorNoise))return v;
    a.random=hash32(a.random+1);
    return v+amplitude*(double(a.random)/2147483648.-1);
}
double electricalEfficiency(int j,double speed,double load){
    double t=sat(abs(load)/peakTorque(j));
    return clamp((j?.963:.946)-.079*sq(t-.59)-.13*sq(max(0.,1-abs(speed)/380))-.018*sq(speed/1650),.75,.97);
}
}
void rackStep(Car& car,double dt){
    auto& a=car.state;auto& r=a.rack;
    double v=abs(a.pathSpeed);
    double force=0;
    for(int i=0;i<2;i++){
        auto& w=a.wheels[i];
        if(!w.detached)force+=w.steerTorque/geometry(w,i,r.travel).arm;
    }
    r.tieForce=relax(r.tieForce,clamp(force,-17500.,17500.),95,dt);
    r.torque=r.tieForce*rackLimit/handLock;
    r.assist=clamp(car.spec.steeringAssist*(.89-.45*smooth(0,39,v)),0.,.95);
    // Closed-loop EPS position demand, finite rack stiffness and damping.
    double leftStop=rackEnd(a.wheels[0]);
    double rightStop=rackEnd(a.wheels[1]);
    double target=clamp(a.inputs.steer*rackLimit,-rightStop,leftStop);
    double err=target-r.travel;
    // A stick requests a position. A driver holding that position
    // reacts the measured road torque at the handwheel. Leave the tie
    // loads, kick, suspension geometry and rack travel rate intact.
    bool position=(a.inputs.flags&Controls::Raw)||abs(a.inputs.steer)>=1.;
    double aid=mix(.055,.175,1-r.assist);
    double drive=err*296000+(position?0.:aid*r.tieForce-16*std::tanh(200*r.rate));
    if(position&&abs(a.inputs.steer)>=1.&&err*a.inputs.steer>=0.)
        drive+=a.inputs.steer*425.; // seat the rack against the stop
    double inertia=31,damp=5460;
    r.rate=clamp((r.rate+dt*drive/inertia)/(1+dt*damp/inertia),-.244,.244);
    r.travel=clamp(r.travel+r.rate*dt,-rightStop,leftStop);
    if(position&&((r.travel-target)*err>0.||(abs(r.travel-target)<1.e-7&&abs(r.rate)<1.e-5))){
        r.travel=target;r.rate=0.;
    }
    if((r.travel>=leftStop&&r.rate>0)||(r.travel<=-rightStop&&r.rate<0))r.rate=0;
    r.kick=relax(r.kick,clamp(r.torque*(1-r.assist),-11.,11.),33,dt);
}
void supervise(Car& car,double dt,ShaftControl shafts){
    auto& a=car.state;auto& ev=a.ev;auto u=a.inputs;
    const double vx=a.pathSpeed,v=abs(vx);
    double mass=car.sprung.kg+4*wheelMass;
    ev.filteredYaw=relax(ev.filteredYaw,sense(a,a.w.z,.005),52,dt);
    ev.filteredX=relax(ev.filteredX,a.seatG.x,29,dt);
    ev.filteredY=relax(ev.filteredY,a.seatG.y,29,dt);
    if(ev.cut>0)ev.secondary=max(0.,ev.secondary-dt);
    double pedal=ev.cut?0:u.power;
    double brake=max(u.brake,ev.secondary>0?.83:0.);
    if(brake>.03)pedal*=1-smooth(.03,.22,brake);
    bool autom=u.gear && u.enabled(Controls::NoHold);
    ev.holdTime=(v<.22 && pedal<.015)?ev.holdTime+dt:0;
    if(!autom||pedal>.022||v>1.0)ev.hold=0;
    else if(ev.holdTime>.085||(v<.07&&brake>.08)||(a.clock<.002&&v<.035))ev.hold=1;
    double antiYaw=0,yawRelease=0;
    double steering=.5*(a.wheels[0].angle+a.wheels[1].angle);
    double desired=std::tan(steering)*vx/(base+.0027*sq(vx));
    double maxYaw=9.6/max(3.,v);
    double yawError=clamp(desired,-maxYaw,maxYaw)-ev.filteredYaw;
    double rearSlide=(a.latSpeed-1.42*ev.filteredYaw)/max(4.,v);
    if(v>6&&u.enabled(Controls::NoESC)&&vx>0){
        double err=yawError+1.6*rearSlide;
        // A saturated caliper cannot produce additional yaw. Release the
        // opposite tire instead and leave capacity for lateral force.
        if(brake>.08)yawRelease=clamp(7.7*yawError+5.4*rearSlide,-1.,1.);
        antiYaw=clamp(sign(err)*max(0.,abs(err)-.122)*2.65,-1.,1.);
    }
    ev.stability=max(abs(antiYaw),abs(yawRelease));
    ev.traction=ev.antilock=0;
    double axleSlip[2]{},regenSlip[2]{};
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];auto& b=w.brake;
        ev.wheelSense[i]=relax(ev.wheelSense[i],sense(a,w.omega,.05),135,dt);
        double speed=w.surfaceSpeed;
        double slip=(ev.wheelSense[i]*w.re-speed)/max(2.4,abs(speed));
        double spin=slip*u.gear;
        double lock=-slip*sign(speed);
        if(!w.detached){
            axleSlip[i/2]=max(axleSlip[i/2],spin);
            regenSlip[i/2]=max(regenSlip[i/2],lock);
        }
        bool active=v>2 && u.enabled(Controls::NoABS)&&lock>.131;
        b.absScale=clamp(b.absScale+dt*(active?-18.-38*sat(lock-.13):(lock<.083||v<2?5.:0.)),.035,1.);
        if(!u.enabled(Controls::NoABS))b.absScale=1;
        b.esc=0;
        if(side(i)==sign(antiYaw) && front(i)==(antiYaw*ev.filteredYaw<=0))b.esc=abs(antiYaw)*.47;
        if(u.enabled(Controls::NoTC)&&spin>.15&&pedal>.1&&car.spec.load.drive.powered(i/2))b.esc+=.21*sat((spin-.15)*3.1);
        ev.antilock=max(ev.antilock,1-b.absScale);
    }
    // One pack power budget at its terminals. Reserve room for electrical losses.
    double voc=312+91*ev.soc-6*sq(1-ev.soc),resistance=.043+.069*smooth(17,-16,ev.pack);
    double cold=.42+.58*smooth(-19,18,ev.pack);
    double warm=1-.86*smooth(52,73,ev.pack);
    double amp=1010*cold*warm*smooth(.0,.10,ev.soc)*(1-.59*ev.cut);
    double accept=255*smooth(-7,21,ev.pack)*smooth(1.,.906,ev.soc)*warm;
    ev.dischargeLimit=max(0.,amp*(voc-resistance*amp)-520);
    ev.chargeLimit=accept*(voc+accept*resistance);
    double chill=u.flags&Controls::Chill?.62:1;
    double speedGate=u.gear>0?smooth(56.4,55.2,v):smooth(10.3,9.3,v);
    double positive=pedal*chill*speedGate*car.spec.power*(1-.54*ev.stability);
    double lift=u.enabled(Controls::Coast)?1-smooth(.005,.145,pedal):0;
    if(!u.gear || vx*u.gear<0 || ev.cut)lift=0;
    double slowing=lift*mass*1.86*min(1.,v/1.26);
    // The overlap in the pedal map is one signed road force request.
    // Cancel it before torque distribution or pack limits. Otherwise
    // "missing" regen includes torque the driver just asked to release,
    // so the discs can do work against both motors at a steady pedal.
    if(shafts==ShaftControl::Governed&&positive>0.&&slowing>0.){
        double capacity=0.;
        for(int j=0;j<2;j++)if(car.spec.load.drive.powered(j))capacity+=peakTorque(j);
        double full=capacity*axleRatio/radius;
        double force=positive*full-slowing;
        positive=full>0.?max(0.,force)/full:0.;
        slowing=max(0.,-force);
    }
    double regenDemand=slowing*radius/axleRatio;
    ev.regenDemand=slowing;
    double axlePower=0,accepted=0;
    for(int j=0;j<2;j++){
        auto& m=ev.motor[j];
        double speed=abs(m.shaft);
        double temp=min(1-.83*smooth(131,177,m.temp),1-.76*smooth(98,135,m.inverter));
        double slip=slowing>0?regenSlip[j]:axleSlip[j];
        bool powered=car.spec.load.drive.powered(j);
        bool active=powered&&(slowing>0?u.enabled(Controls::NoABS):u.enabled(Controls::NoTC));
        double target=slowing>0?.089:.118;
        if(active && slip>target)m.tc=max(.03,m.tc-dt*(4+24*sat(2.1*(slip-target))));
        else if(slip<target*.84||!active)m.tc=min(1.,m.tc+dt*2.9);
        if(!active)m.tc=1;
        if(slowing==0 && pedal>.01)ev.traction=max(ev.traction,1-m.tc);
        if(slowing>0)ev.antilock=max(ev.antilock,1-m.tc);
        bool shaftBroken=!j&&car.spec.load.rearDriveOnly();
        for(int i:{j*2,j*2+1})shaftBroken|=a.wheels[i].damage.shaft>=1||a.wheels[i].detached;
        double drive=positive*peakTorque(j);
        double regen=regenDemand*(j==0?.38:.62)*smooth(.18,1.35,v);
        m.requested=powered?(drive-regen)*u.gear:0.;
        if(!powered)m.torque=0.;
        double ceiling=min(peakTorque(j),peakPower(j)/max(1.,speed))*temp;
        double requested=m.requested;
        if(ev.cut||shaftBroken||ev.soc<=0||!u.gear)requested=0;
        // Road speed is a poor motor-speed estimate on ice or in flight.
        // Taper only motoring torque, separately for each shaft. Let tire
        // loads, drag and regen slow a back-driven unit. Never clip omega.
        if(shafts!=ShaftControl::LegacyReplay&&requested*m.shaft>0.&&speed>motorTaper)
            ceiling*=smooth(motorCut,motorTaper,speed);
        m.permitted=clamp(requested,-ceiling,ceiling)*m.tc;
        m.efficiency=electricalEfficiency(j,speed,m.permitted);
        double w=m.permitted*m.shaft;
        axlePower+=w>0?w/m.efficiency:w*m.efficiency;
    }
    double allocation=axlePower>=0?min(1.,ev.dischargeLimit/max(1.,axlePower)):min(1.,ev.chargeLimit/max(1.,-axlePower));
    ev.derate=min(cold*warm,min(1.,ev.dischargeLimit/310000));
    for(auto& m:ev.motor){
        m.permitted*=mix(1.,allocation,smooth(1.,5.,abs(m.shaft)));
        double k=(abs(m.permitted)<abs(m.torque)?82.:39.);
        m.torque=relax(m.torque,m.permitted,k,dt);
        if(ev.cut||ev.soc<=0)m.torque=0;
        accepted+=max(0.,-m.torque*u.gear)*axleRatio/radius;
    }
    ev.regen=accepted;
    // Replace missing regenerative deceleration with friction as the pack fills.
    ev.compensate=max(0.,slowing-accepted);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];auto& b=w.brake;
        double cap=front(i)?2720:1750;
        double fraction=front(i)?.30:.20;
        double braking=brake*(front(i)?1.:.96)+ev.compensate*radius*fraction/cap;
        if(lift>.98 && v<.43)braking+=.10*smooth(.43,.06,v);
        if(ev.hold)braking=max(.46,braking);
        if(side(i)*yawRelease<0)braking*=1-.96*abs(yawRelease);
        if(u.enabled(Controls::NoABS)&&v>2.2&&w.load>100){
            double upper=(w.grip*w.re*1.065+min(0.,w.drive*sign(vx)))/cap;
            braking=min(braking,max(.025,upper));
        }
        b.requested=max(!front(i)?u.park:0.,sat(braking+b.esc)*b.absScale);
        if(!front(i)&&u.park>.1)b.requested=max(b.requested,u.park);
        b.pressure=approach(b.pressure,b.requested,dt*(b.pressure>b.requested?24:11));
        double hot=b.fade();
        b.actual=cap*b.pressure*(1-hot)*(1-.275*b.wet);
    }
}
void transmit(Car& car,double dt){
    auto& a=car.state;auto& ev=a.ev;
    double speed=abs(a.pathSpeed);
    const double air=car.spec.road.air;
    auto& core=a.shell.cooler;
    core.drain(dt,ev.coolant,air,!ev.cut);
    double flow=core.circulation();
    double cooling=0,dc=0,draw=0,regen=0;
    // Correct the delayed pair jointly against instantaneous charge acceptance.
    for(auto& m:ev.motor){
        double p=m.shaft*m.torque;
        if(p>0)draw+=p/m.efficiency;else regen-=p*m.efficiency;
    }
    for(int j=0;j<2;j++){
        auto& m=ev.motor[j];auto& a0=a.wheels[j*2];auto& a1=a.wheels[j*2+1];
        bool failed=(!j&&car.spec.load.rearDriveOnly())||a0.detached||a1.detached||a0.damage.shaft>=1||a1.damage.shaft>=1;
        double power=m.shaft*m.torque;
        m.torque*=power>=0?min(1.,ev.dischargeLimit/max(1.,draw)):mix(1.,min(1.,(ev.chargeLimit+draw)/max(1.,regen)),smooth(1.,5.,abs(m.shaft)));
        if(failed)m.torque=0;
        // Open differential. The difference mode transmits no net torque.
        double mean=.5*(a0.omega+a1.omega);
        double relative=m.shaft/axleRatio-mean;
        double stiffness=j?35800:31100;
        double deviation=sign(m.lash)*max(0.,abs(m.lash)-.0018);
        double transmitted=failed?0:clamp(stiffness*deviation+relative*268,-5600.,5600.);
        m.lash=failed?0:clamp(m.lash+relative*dt,-.18,.18);
        m.diffSpeed=.5*(a0.omega-a1.omega);
        m.axleTorque=transmitted;
        m.loadNm=(transmitted/axleRatio)*(transmitted*m.shaft>0?1/gearEfficiency:gearEfficiency);
        double drag=.00053*m.shaft+.54*std::tanh(m.shaft*.025);
        m.mechanical=m.torque*m.shaft;
        double copper=sq(m.torque/peakTorque(j))*(j?2900:3200);
        m.electric=(m.mechanical>0?m.mechanical/m.efficiency:m.mechanical*m.efficiency*smooth(1.,5.,abs(m.shaft)))+copper;
        m.loss=m.electric-m.mechanical;
        dc+=m.electric;
        m.shaft+=dt*(m.torque-m.loadNm-drag)/motorI(j);
        a0.drive=a1.drive=transmitted*.5;
        double oilHeat=abs(m.loadNm*m.shaft)*(1-gearEfficiency)+drag*m.shaft;
        double motorOut=(m.temp-ev.coolant)*208*flow;
        double invOut=(m.inverter-ev.coolant)*136*flow;
        double oilOut=(m.oil-ev.coolant)*82*flow;
        m.temp+=dt*(m.loss*.76-motorOut)/(j?49200:41700);
        m.inverter+=dt*(m.loss*.24-invOut)/8900;
        m.oil+=dt*(oilHeat-oilOut)/16800;
        cooling+=motorOut+invOut+oilOut;
    }
    double demand=core.jammed?0.:smooth(27,42,ev.coolant);
    double fan=350*demand,aux=403+fan;
    dc+=aux;
    double voc=312+91*ev.soc-6*sq(1-ev.soc),R=.043+.069*smooth(17,-16,ev.pack);
    ev.current=2*dc/(voc+sqrt(max(0.,sq(voc)-4*R*dc)));
    ev.volt=voc-ev.current*R;ev.dc=dc;
    double heat=sq(ev.current)*R;
    double energy=dt*(dc+heat);
    ev.usedJ+=max(0.,energy);ev.recoveredJ+=max(0.,-energy);
    ev.soc=sat(ev.soc-energy/capacity);
    double out=(ev.pack-ev.coolant)*330*flow;
    ev.heatJ+=dt*heat;
    ev.pack+=dt*(heat-out)/431000;
    ev.cooling=(ev.coolant-air)*core.rejection(speed,demand);
    ev.coolant+=dt*(cooling+out-ev.cooling)/core.capacity();
}
void equalize(Car& car,const std::array<HubLoad,4>& hubs,double dt){
    auto& a=car.state;
    auto kit=car.spec.load.drive;
    for(int axle=0;axle<2;axle++){
        if(!kit.fitted(axle))continue;
        int i=2*axle;
        auto& m=a.ev.motor[axle];
        auto& l=a.wheels[i];
        auto& r=a.wheels[i+1];
        if(l.detached||r.detached||l.damage.shaft>=1.||r.damage.shaft>=1.)continue;
        double cap=Clutch::capacity(axle,m.axleTorque,.5*(l.omega+r.omega),m.oil);
        // Predict the same impulses rotateWheel applies below. Solve for
        // a single signed internal impulse, then include it in both drives
        // so spin, hub reactions, friction heat and brake locking agree.
        auto free=[&](int k){
            const auto& w=a.wheels[k];
            return w.omega+(hubs[k].spinTorque+w.drive)*dt/wheelI;
        };
        auto brakes=[&](const Corner& w){
            return dt*(w.brake.actual+(w.damage.drag+w.damage.rub))/wheelI;
        };
        double uL=free(i),uR=free(i+1),bL=brakes(l),bR=brakes(r);
        double bound=cap*dt/wheelI;
        double q=Clutch::exchange(uL,uR,bL,bR,bound);
        if(q==0.)continue;
        double torque=q*wheelI/dt;
        l.drive-=torque;r.drive+=torque;
        double after=approach(uL-q,0.,bL)-approach(uR+q,0.,bR);
        m.oil+=Clutch::heat(l.omega-r.omega,after,q,bound,wheelI)/16800.;
    }
}
void rotateWheel(Car& car,int i,const Kinematics& g,HubLoad& h,double dt){
    auto& a=car.state;auto& w=a.wheels[i];auto& d=w.damage;
    double old=w.omega;
    double free=old+(h.spinTorque+w.drive)*dt/wheelI;
    double rub=d.drag+d.rub;
    double resisting=w.brake.actual+rub;
    w.omega=approach(free,0.,dt*resisting/wheelI);
    w.phase=wrap(w.phase+w.omega*dt);
    double friction=abs(w.omega-free)*wheelI/dt;
    w.brake.frictionW=friction*w.brake.actual/max(.001,resisting)*abs((old+w.omega)*.5);
    w.tire.rollingW+=friction*rub/max(.001,resisting)*abs((old+w.omega)*.5);
    V axis=rz(g.yaw)*rx(-side(i)*g.camber)*Y;
    // The torque stored in wheel spin isn't simultaneously available to pitch the chassis.
    h.moment-=axis*(wheelI*(w.omega-old)/dt)+cross(a.w+Z*w.steerV,axis*(wheelI*old));
}
}
