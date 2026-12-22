#include "crash.hpp"
#include "setupfile.hpp"
#include "distribution.hpp"
#include <cassert>
#include <cstddef>
namespace pg {
using namespace spec;
Mass ledger(const Load& l){
    // Dimensions and positions in the rear-axle datum. Rectangular second moments.
    using namespace layout;
    Mass m;
    auto add=[&](Lump b){
        m.center+=b.kg*b.c;m.kg+=b.kg;
        m.inertia=m.inertia+parallel(b.c,b.kg)+
            diagonal({sq(b.size.y)+sq(b.size.z),sq(b.size.x)+sq(b.size.z),sq(b.size.x)+sq(b.size.y)})*(b.kg/12);
    };
    // Balance the distributed shell centroid to the 50/50 road proxy.
    // For the instrumented launches remove the front drive mass on the two
    // RWD cars, then balance against VEHCG (measured from the front axle).
    bool rear=l.rearDriveOnly();
    double tare=l.study==Study::Wall?1827.:l.study==Study::Mobile?1748.:rear?1749.:curbMass;
    double shell=368+(tare-curbMass)+(rear?88.:0.);
    double moment=0;
    for(auto b:hardware){
        if(rear&&b.kg==88)continue;
        moment+=(b.c.x-mid)*b.kg;
    }
    if(instrumented(l.study)){
        double fromFront=l.study==Study::Pole?1.565:l.study==Study::Wall?1.468:1.586;
        moment+=(l.driver+l.passenger)*(1.635-mid)+l.ballast*(l.cargo.x-mid);
        moment-=(tare+l.driver+l.passenger+l.ballast)*(mid-fromFront);
    }
    for(auto b:hardware){
        if(rear&&b.kg==88)continue;
        if(b.kg==368){b.kg=shell;b.c.x-=moment/b.kg;}
        add(b);
    }
    assert(m.kg+4*wheelMass==tare);
    add({l.driver,{1.635,.367,.788},{.52,.438,.89}});
    add({l.passenger,{1.635,-.367,.788},{.52,.438,.89}});
    add({l.ballast,l.cargo,{.56,.63,.36}});
    m.center=m.center/m.kg;
    m.inertia=m.inertia-parallel(m.center,m.kg);m.inverse=m.inertia.inverse();
    return m;
}
namespace {
constexpr double preload=curbN-wheelMass*gravity;
constexpr double rate(int i){return front(i)?38300:35200;}
constexpr double ratio(int i){return front(i)?.828:.786;}
constexpr double bar(int i){return front(i)?12200:7750;}
constexpr double staticRoll(int i){return front(i)?-.30*deg:-.90*deg;}
constexpr double toeIn(int i){return front(i)?.06*deg:.18*deg;}
}
Kinematics geometry(const Corner& wheel,int i,double rack) {
    // Instantaneous lower-link arc plus upper virtual link. Solve the tie rod
    // length at the upright with its ACTUAL rack end, including damaged length.
    double q=clamp(wheel.q,-.158,.165),s=side(i);
    const auto& d=wheel.damage;
    double L=front(i)?.426:.448,H=front(i)?-.011:-.008;
    double l=sqrt(sq(L)+sq(H)-sq(q+H)),y=l-L,dy=-(q+H)/l;
    double uL=front(i)?.318:.375, uH=front(i)?.111:.08;
    double u=sqrt(sq(uL)+sq(uH)-sq(q+uH))-uL;
    double dx=front(i)?-.061:.067;
    V baseHub=wheel.datum(i);
    V pos=baseHub+V{dx*q,s*y,wheel.q}+d.mount+d.compliance;
    double cam=staticRoll(i)+(u-y)/(front(i)?.347:.375)*.32+d.camber;
    // The rack travels right on a left turn. Tie arms trail both kingpins.
    V king=pos+V{0,-s*.042,-.018};
    V arm={front(i)?-.143:-.156,-s*(front(i)?.043:.028),0};
    // Equivalent tie-rod spans inferred from the unladen and two-seat
    // alignment bands plus open-loop tracking. See reports/alignment.md.
    // The alternate subframes match the tie link swing to the lower arm.
    // Lateral span ~ L*(1+dx²). Nominal height cancels the linear term
    // of the length change with travel. Damage and rack stroke still act.
    V home=baseHub+(wheel.kit.type==Package::Road?
        V{-.140,-s*(front(i)?.517:.300),front(i)?-.0174:-.01862}:
        V{-.140,-s*(front(i)?.5126:.520),front(i)?-.00682:-.01020});
    V inner=home+V{0,front(i)?-rack:0,0}+d.mount*.23;
    V neutral=baseHub+V{0,-s*.042,-.018}+arm-home;
    double length=norm(neutral)+d.tie;
    V offset=king-inner;
    // a cos(delta) + b sin(delta) = target. Select the root near zero.
    double a=dot(offset,arm),b=dot(offset,left(arm));
    double target=.5*(sq(length)-norm2(offset)-norm2(arm));
    double denom=sq(a)+sq(b);
    double root=sqrt(max(0.,denom-sq(target)))*sign(b);
    double delta=std::atan2(b*target-a*root,a*target+b*root);
    delta=clamp(delta-s*toeIn(i),front(i)?-.823:-.48,front(i)?.823:.48);
    if(front(i))cam-=s*5.7*deg*sin(delta);
    V outer=king+rz(delta)*arm;
    double radius=abs(dot(unit(outer-inner),left(outer-king)));
    return {pos,{dx,s*dy,1},{0,-s*(1+sq(dy))/l,0},cam,delta,max(.057,radius),king,inner,outer};
}
double staticToe(const Corner& wheel,int i){
    // Isolate permanent alignment from suspension travel, tire loads,
    // steering input and elastic compliance. Use the same geometry solver.
    if(!wheel.damage.tie&&wheel.damage.mount==V{})return toeIn(i)/deg;
    Corner settled=wheel;settled.q=0;settled.damage.compliance={};
    return -side(i)*geometry(settled,i,0).yaw/deg;
}
double springForce(const Car& car,int i,double &loss,double &stop){
    const auto& w=car.state.wheels[i];auto& l=w.damage;
    const double mr=ratio(i), shaftV=w.dq*mr,stroke=mr*w.q;
    auto tune=w.kit.tune();
    double compression=max(0.,w.q-tune.stop),extension=max(0.,-w.q-.079);
    double stiffness=rate(i)/sq(mr)*car.spec.stiffness*tune.coils;
    double spring=preload+stiffness*stroke*mr*(1+.043*sq(w.q/.059));
    double antiRoll=car.state.wheels[i^1].detached?0:bar(i)*tune.bar*(w.q-car.state.wheels[i^1].q);
    stop= sq(compression)*(2.6e6+4e7*compression)-sq(extension)*(3.1e6+5e7*extension);
    double lowSpeed=(shaftV<0?5820:3640)*(front(i)?1:.94);
    double viscous=(lowSpeed*(.36+.64/(1+abs(shaftV)*2.1)))*shaftV*mr;
    viscous*=tune.damping*car.spec.damping*(1-.45*smooth(95,180,w.damperC))*(1-.87*l.damper);
    double bush=23*std::tanh(w.dq*50)+w.dq*(240+min(.045,compression+extension)*98000);
    loss=(viscous+bush)*w.dq;
    return spring*(1-.35*l.arm)+viscous+bush+antiRoll+stop;
}
uint64_t digest(const void* ptr,size_t n,uint64_t hash){
    auto p=static_cast<const unsigned char*>(ptr);
    for(size_t i=0;i<n;i++)hash=(hash^p[i])*1099511628211ull;
    return hash;
}
uint64_t Car::hash()const{
    // Retain original digests while every marker is in its home position.
    // Once anything moves, the digest includes the whole extra state.
    auto setup=spec;
    if(setup.road.contactLaw==1)setup.road.contactLaw=0;
    // The survey generation alone doesn't change the car. A toppled drum
    // changes the marker state and is hashed just like a displaced cone.
    if(onSite(setup.road))setup.road.layout=adjustable(setup.road)?Fixture::TracksideCurb:
        curbFree(setup.road)?Fixture::TracksideFree:Fixture::Trackside;
    static_assert(offsetof(State,markers)==555248);
    static_assert(offsetof(State,bridges)==596408);
    auto bytes=state.drums.used?sizeof(state):state.shuttles.used?shuttleState:state.posts.count?postState:state.driven.count?drivenState:state.bundles.touched?stackState:soil::uses(spec.road.track)?soilState:state.bridges.touched?fixedState:
               state.markers.count?offsetof(State,bridges):offsetof(State,markers);
    return digest(&state,bytes,wire::Configuration(setup).hash());
}
Car::Car(const Setup& config):spec(config),sprung(ledger(config.load)){place({0,0,0},0);}
void Car::station(Location loc,bool flying){
    auto &m=start(loc);
    place(m.p,m.yaw,flying?m.flying:0);
}
void Car::place(V rear,double yaw,double v){
    sprung=ledger(spec.load);massMask=0;
    state=State{};
    auto& a=state;
    configureUnits(a.shell.impactFrame,spec.load);
    a.random=spec.seed;
    V ray=heading(yaw),up=roadNormal(spec.road,rear);
    M R=ortho(reject(ray,up),cross(up,ray));
    double frontLoad=sprung.kg*gravity*sprung.center.x/base;
    double sag[4]{};
    auto tune=spec.load.kit.tune();
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        w.kit=spec.load.kit;
        w.compound=spec.load.tires.wheel(i);
        double axle=front(i)?frontLoad:sprung.kg*gravity-frontLoad;
        double share=.5+side(i)*sprung.center.y/track;
        double supported=dot(up,Z)*axle*share;
        w.q=(supported-preload)/(rate(i)*spec.stiffness*tune.coils+abs(share-.5)*bar(i)*tune.bar);
        double t=spec.road.air;
        auto& tire=w.tire;
        tire.kPa=spec.coldKPa;
        tire.carcass=tire.gas=tire.rimC=w.brake.rotor=w.brake.pad=w.damperC=t;
        for(auto& b:tire.band){b.skin=t;b.depth=spec.load.tread();}
        tire.mass=gasMass(tire.kPa,t,tireVolume(curbN/tireK));
        w.load=supported+wheelMass*gravity*dot(up,Z);
        w.compression=w.lastComp=w.load/(tireK*std::pow(tire.kPa/290,.61));
        w.rad=radius-spec.load.lostRubber();
        w.re=w.rad-.37*w.compression;
        w.omega=w.axleSpeed=v/w.re;
        sag[i]=w.q+w.compression-curbN/tireK;
        auto geom=geometry(w,i,0);w.angle=geom.yaw;w.camber=geom.camber;
        a.ev.wheelSense[i]=w.omega;
    }
    double frontSag=.5*(sag[0]+sag[1]),rearSag=.5*(sag[2]+sag[3]);
    double roll=.5*(sag[1]+sag[3]-sag[0]-sag[2])/track;
    rear.z+=elevation(spec.road,rear);
    a.body.r=R*ry((frontSag-rearSag)/base)*rx(roll);
    a.body.p=rear-up*rearSag+a.body.r*sprung.center;
    if(spec.load.kit.height())a.body.p+=a.body.r.c*spec.load.kit.lift();
    if(spec.load.worn)a.body.p-=up*spec.load.lostRubber();
    a.v=R.a*v;a.pathSpeed=v;
    a.ev.soc=spec.initialSOC;a.ev.pack=spec.packC;a.ev.coolant=spec.road.air;
    for(int j=0;j<2;j++){
        auto& m=a.ev.motor[j];m.temp=m.inverter=m.oil=spec.road.air;
        m.shaft=a.wheels[j*2].omega*axleRatio;
    }
    for(int i=0;i<4;i++)a.wheels[i].contact=hub(i)-up*(a.wheels[i].rad-a.wheels[i].compression);
}
V Car::hub(int i)const{
    const auto& w=state.wheels[i];
    if(w.detached)return w.freePos;
    return frame()*geometry(w,i,state.rack.travel).point;
}
V Car::hubVelocity(int i)const{
    const auto& w=state.wheels[i];if(w.detached)return w.freeVel;
    auto g=geometry(w,i,state.rack.travel);
    return state.v+state.body.r*(cross(state.w,g.point-sprung.center)+g.tangent*w.dq+w.damage.complianceV);
}
Metrics Car::metrics()const{
    Metrics m;const auto& a=state;
    m.mass=sprung.kg;m.center=a.body.p*m.mass;m.momentum=a.v*m.mass;
    m.angular=cross(a.body.p,m.momentum)+a.body.r*(sprung.inertia*a.w);
    m.kinetic=.5*(m.mass*norm2(a.v)+dot(a.w,sprung.inertia*a.w));
    for(int i=0;i<4;i++){
        auto &w=a.wheels[i];V p=hub(i),v=hubVelocity(i);
        m.mass+=wheelMass;m.center+=p*wheelMass;m.momentum+=v*wheelMass;
        V axis=w.detached?w.freeAxis:a.body.r*rz(w.angle)*rx(-side(i)*w.camber)*Y;
        m.angular+=cross(p,v*wheelMass)+axis*(wheelI*w.omega);
        m.kinetic+=.5*wheelMass*norm2(v);m.spin+=.5*wheelI*sq(w.omega);
        if(w.detached){
            m.angular+=w.tumble*wheelIt;
            m.spin+=.5*wheelIt*norm2(w.tumble);
        }
    }
    const auto& f=a.shell.impactFrame;
    if(f.moving)for(int i=1;i<panelCount;i++)if(f.moves(Panel(i))){
        auto& p=f.parts[i];double mass=panelMass(Panel(i));
        m.mass+=mass;m.center+=p.pose.p*mass;m.momentum+=p.v*mass;
        m.angular+=cross(p.pose.p,p.v*mass)+p.momentum;
        m.kinetic+=.5*(mass*norm2(p.v)+dot(p.spin(),p.momentum));
    }
    m.potential=m.center.z*gravity;m.center=m.center/m.mass;
    return m;
}
// Project each wheel's mass onto the two constrained directions. The slider
// degree of freedom is eliminated, then recovered from its own force balance.
// This gives a symmetric 6x6 system solved with a 3x3 Schur complement.
void Car::advanceBody(std::array<HubLoad,4>& hubs,BodyLoad loads,double dt){
    auto& a=state;
    const M R=a.body.r;
    const V g=R.inv(-gravity*Z);
    M A=M{}*sprung.kg,B=M{}*0,D=sprung.inertia;
    V f=loads.f+g*sprung.kg,m=loads.m-cross(a.w,sprung.inertia*a.w);
    for(int i=0;i<4;i++){
        if(a.wheels[i].detached)continue;
        auto& h=hubs[i];V t=h.tangent;
        M P=M{}-outer(t,t)*(1/norm2(t)),J=skew(h.r);
        M mass=P*wheelMass;
        A=A+mass;B=B-mass*J;D=D-J*mass*J;
        h.force+=wheelMass*g;
        V rhs=P*(h.force-wheelMass*h.bias)+t*(h.suspension/norm2(t));
        f+=rhs;m+=cross(h.r,rhs)+h.moment;
    }
    M Ai=A.inverse(),bt=B.transpose()*Ai;
    V alpha=(D-bt*B).inverse()*(m-bt*f);
    V accel=Ai*(f-B*alpha);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];if(w.detached)continue;
        auto& h=hubs[i];V t=h.tangent;
        V fixed=accel+cross(alpha,h.r)+h.bias;
        double ddq=(dot(t,h.force-wheelMass*fixed)-h.suspension)/(wheelMass*norm2(t));
        w.armForce=h.force-wheelMass*(fixed+t*ddq);
        w.dq+=ddq*dt; w.q+=w.dq*dt;
        if(abs(w.q)>.165){w.q=std::copysign(.165,w.q);if(w.q*w.dq>0)w.dq*=-.12;}
    }
    a.angular=alpha;a.accel=R*accel;
    V seat{1.635,.367,1.128};V r=seat-sprung.center;
    a.seatG=accel-g+cross(alpha,r)+cross(a.w,cross(a.w,r));
    a.v+=a.accel*dt;a.body.p+=a.v*dt;
    a.w+=alpha*dt;
    M next=R*rotation(a.w*dt);a.body.r=ortho(next.a,next.b);
    a.pathSpeed=dot(a.v,a.body.r.a);a.latSpeed=dot(a.v,a.body.r.b);
    a.distance+=norm(a.v)*dt;
}
bool Car::healthy()const{
    if(!spec.load.kit.valid()||!spec.load.validTread()||!spec.load.tires.valid()||!spec.load.drive.valid()||
       (spec.load.study!=Study::None&&(spec.load.drive.bits||spec.load.tires!=TireSet{}))||!spec.road.validDamping()||spec.road.weather>=Weather::Count)return false;
    for(int i=0;i<4;i++){
        auto& wheel=state.wheels[i];
        auto& t=wheel.tire;
        if(!(t.mass>=0&&t.mass<10.&&t.leak>=0&&t.leak<=1.&&std::isfinite(t.carcass+t.gas+t.rimC)))return false;
        for(auto& b:t.band)if(!(b.depth>=0&&b.depth<.1&&std::isfinite(b.skin)))return false;
        if(wheel.kit!=spec.load.kit||wheel.detached>1||wheel.compound!=spec.load.tires.wheel(i))return false;
    }
    if(state.markers.count&&!state.markers.valid(spec.road))return false;
    if(state.posts.count&&!state.posts.valid(spec.road,true))return false;
    if(!spec.road.validObjects()||(state.driven.count&&!state.driven.valid(spec.road)))return false;
    if(state.bundles.touched&&!state.bundles.valid(spec.road))return false;
    if(state.bridges.touched&&!state.bridges.valid(spec.road))return false;
    if(!state.shell.transfer.valid()||!state.shell.wall.valid()||!state.shell.pole.valid()||!state.shell.cooler.valid()||
       !std::isfinite(state.ev.coolant+state.ev.cooling+state.roadWork)||
       !(norm2(state.shell.groundImpulse)<1.e24&&norm2(state.shell.fixtureImpulse())<1.e24))return false;
    auto& m=state.lighting;
    if(!(m.start>=0.&&m.start<=state.clock&&!(m.signal&~Controls::Hazards)&&m.armed<=1&&m.beam<=Lighting::High))return false;
    if(!(norm2(state.v)<1e5 && norm2(state.w)<1e5 && norm2(state.body.p)<1e14 && abs(dot(state.body.r.a,cross(state.body.r.b,state.body.r.c))-1)<1e-8))return false;
    for(auto& w:state.wheels)if(!(abs(w.q)<.2 && abs(w.dq)<300 && abs(w.omega)<5000 && w.load>=0&&w.tire.kPa>=0&&w.tire.kPa<2500))return false;
    for(auto& w:state.wheels){
        auto& t=w.transfer;
        if(!w.form.valid()||!(t.impulse>=0.&&t.impulse<1.e11&&t.peak>=0.&&t.peak<1.e10&&
           t.contact>=0.&&t.contact<1.e10&&t.farthest>=0.&&t.farthest<1.&&t.loss>=0.&&t.loss<1.e11&&
           norm2(t.vector)<1.e23&&norm2(t.firstMoment)<1.e25&&t.external>=0.&&t.external<1.e11&&
           abs(t.work)<1.e11&&t.underLoad>=0&&t.underLoad<=int(frameDef().patch.size())&&
           t.nearest>=-1&&t.nearest<int(frameDef().patch.size())))return false;
        for(double q:t.zones)if(!(q>=0.&&q<1.e11))return false;
    }
    for(auto& w:state.wheels)if(w.detached&&!(norm2(w.freePos)<1.e14&&norm2(w.freeVel)<1.e6&&
        norm2(w.tumble)<1.e6&&abs(norm2(w.freeAxis)-1.)<1.e-6&&abs(norm2(w.freeFront)-1.)<1.e-6&&
        abs(dot(w.freeAxis,w.freeFront))<1.e-6&&abs(dot(w.freeAxis,w.tumble))<1.e-6))return false;
    if(!validFrame(state.shell.impactFrame)||(state.trolley.enabled()&&!state.trolley.healthy()))return false;
    return state.ev.soc>=0 && state.ev.soc<=1 && std::isfinite(state.ev.dc) && state.clock>=0 && state.clock<1.e8;
}
}
