#include "launch.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
int main(int argc,char** argv){
    namespace fs=std::filesystem;
    fs::path dir=argc>1?argv[1]:"runs/separation";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Wheel separation\n\n"<<std::fixed<<std::setprecision(7);
    int issues=0;
    auto check=[&](bool ok,const char* text){
        out<<"- "<<(ok?"PASS":"FAIL")<<"  "<<text<<"\n";
        if(!ok){std::cerr<<text<<"\n";issues++;}
    };
    {
        // A wheel with a bent upright can be struck by its rebounding
        // liner. The closing speed alone does not demonstrate pull-out.
        Car car;
        auto& link=car.state.wheels[0].damage;
        link.buckle=.133;link.tie=-.046;link.broken=1.;
        HubLoad h{};
        h.obstacle={-3000.,5900.,0.};h.closing=4.05;
        damageWheel(car,0,h.obstacle,h,.00025);
        bool held=!h.release;
        h.obstacle={-220000.,31000.,0.};
        damageWheel(car,0,h.obstacle,h,.00025);
        check(held&&h.release,"A fast light touch on a bent upright leaves the wheel captive. A fresh overload at the same speed pulls it out.");
    }
    auto& pole=site().objects[2];
    V axis=rz(.14)*rx(.062)*Y;
    double r=spec::radius;
    double error=0,lever=0;
    bool found=true;
    for(int k=0;k<36;++k){
        // Put a tyre in contact at a known common tangent. This includes
        // case shoulders, near-parallel sidewalls, camber and both ends.
        V n=heading(.014+k*pi/18.);
        V arm=tyreSupport(axis,r,n);
        V center=pole.center+n*(pole.half.x-.009)-arm;
        auto h=wheelHit(center,axis,r,pole);
        found&=abs(h.gap+.009)<5.e-8;
        lever=max(lever,norm(h.arm-arm));
        for(V d:{X,Y,Z}){
            double b=wheelHit(center+d*1.e-6,axis,r,pole).gap;
            double a=wheelHit(center-d*1.e-6,axis,r,pole).gap;
            error=max(error,abs(dot(n,d)-(b-a)/2.e-6));
        }
    }
    out<<"Largest shoulder tangent derivative error = "<<error<<". Largest contact arm error, mm = "<<1000*lever<<".\n\n";
    check(found&&error<2.e-6&&lever<1.e-5,"The curved tyre meets a pole at its common tangent over a full revolution.");
    for(auto which:{ImpactCase::Side,ImpactCase::Passenger}){
        Car car;Launch{which,2.,-1.70}.position(car);
        auto energy=[&](){auto g=car.metrics();return g.kinetic+g.spin+g.potential;};
        double before=energy(),start=0,peak=0;
        for(int k=0;k<250;k++){
            car.step(Launch::neutral);
            if(!start&&car.state.shell.contact>0.)start=car.state.clock;
            peak=max(peak,energy()-before);
        }
        out<<Launch{which}.title()<<", 2 km/h rear shoulder aim. First contact at "<<start*1000
           <<" ms, gross energy change at 500 ms = "<<energy()-before<<" J.\n\n";
        check(start>.045&&start<.15&&peak<5.&&energy()<before,"The slow side launch starts clear of the pole and loses mechanical energy.");
    }
    Setup cfg;cfg.road.layout=Fixture::Level;
    Car c(cfg);
    c.place({},0,0);
    releaseWheel(c,0);
    auto& w=c.state.wheels[0];
    w.freePos={8.,0.,12.};w.freeVel={4.,2.,-2.};w.omega=57.;
    w.freeAxis=Y;w.freeFront=X;w.tumble={6.,0.,13.};
    auto momentum=[&]{return w.freeAxis*(w.omega*spec::wheelI)+w.tumble*spec::wheelIt;};
    auto energy=[&]{return .5*(spec::wheelMass*norm2(w.freeVel)+spec::wheelI*sq(w.omega)+
                         spec::wheelIt*norm2(w.tumble))+spec::wheelMass*w.freePos.z*gravity;};
    auto l=momentum();double e=energy();
    BodyLoad b{};
    for(int k=0;k<1000;k++)freeWheel(c,0,b,.001);
    check(norm(momentum()-l)<1e-8&&abs(energy()-e)<1.e-7&&norm2(w.freeAxis-Y)>.008,
        "An unsupported, spinning wheel precesses while conserving angular momentum and energy in flight.");
    w.freePos={9,1,1.3};w.freeVel={0,0,-1};w.tumble={};w.omega=12;w.freeAxis=Z;w.freeFront=X;
    double initial=energy(),positive=0;
    for(int k=0;k<3200;k++){
        double e=energy();
        freeWheel(c,0,b,.001);
        positive+=max(0.,energy()-e);
    }
    out<<"\nFlat wheel centre height after 3.2 s, m = "<<w.freePos.z<<". Positive integration drift, J = "<<positive<<".\n\n";
    check(abs(w.freePos.z-.5*spec::section)<1.e-5&&norm(w.freeVel)<.002&&abs(w.omega)<.01&&positive<initial*.015,
        "A dropped wheel rests on its sidewall at half its section width and spins down.");
    w.freePos={8,0,spec::radius};w.freeAxis=Y;w.freeVel={6.,0.,0.};w.omega=6./spec::radius;
    for(int k=0;k<1000;k++)freeWheel(c,0,b,.001);
    check(w.freeVel.x>5.5&&w.freeVel.x<6.&&abs(w.omega*w.rad-w.freeVel.x)<.01&&abs(w.freePos.z-w.rad)<.001,
        "An upright free wheel rolls and loses speed gradually on level ground.");
    // Create a closing contact at the back wall of the wheelhouse. No tyre
    // contact with the road. The opposite impulse must enter the chassis.
    w.freeVel={-6.,0,0};w.omega=0;w.freePos=c.frame()*V{2.69,.759,.459};
    w.tumble={};b={};
    V m0=w.freeVel*spec::wheelMass;
    auto centroid=c.state.body.p;
    auto spin=[&]{return momentum()+cross(w.freePos-centroid,w.freeVel*spec::wheelMass);};
    V L0=spin();
    double e0=energy();
    std::array<HubLoad,4> hubs{};
    constexpr double dt=.00025;
    auto& shell=c.state.shell.impactFrame;
    for(int k=0;k<50&&norm2(b.f)<1e-4;k++){
        impactStep(c,b,hubs,{},dt);
        if(norm2(b.f)<1e-4){
            freeWheel(c,0,b,dt);
            L0=spin();m0=w.freeVel*spec::wheelMass;
        }
    }
    V impulse=c.state.body.r*b.f*dt,dp=w.freeVel*spec::wheelMass-m0;
    V torque=c.state.body.r*b.m*dt;
    double shift=0.;
    for(auto& p:shell.point)shift=max(shift,norm(p.displacement));
    double total=0.;
    for(double value:w.transfer.zones)total+=value;
    out<<"\nLoose wheel into wheelhouse. Body impulse "<<norm(impulse)<<" Ns, change in wheel energy "
       <<energy()-e0<<" J, largest patch deflection on the first step "<<shift*1000<<" mm.\n\n";
    check(c.healthy()&&validFrame(shell,true)&&shell.awake&&!shell.hit()&&shift>1e-7&&w.transfer.underLoad>0,
          "A free wheel can wake and deform the wheelhouse without an external panel strike.");
    check(norm(impulse)>1.&&norm(impulse+dp)<1.e-6&&norm(torque+spin()-L0)<1.e-6&&
          norm(dp-w.transfer.vector)<1.e-6&&abs(total-w.transfer.impulse)<1.e-7&&abs(energy()-e0-w.transfer.work)<1.e-6,
        "The shared contact conserves linear and angular momentum and records the change in wheel energy.");
    for(auto test:{Launch{ImpactCase::HeadOn,65,.68},Launch{ImpactCase::Corner,95,0.}}){
        test.position(c);
        auto& a=c.state;
        bool sane=true;
        double release=0,tilt=0;
        auto initial=c.metrics();
        Car copy;
        for(int k=0;k<431;k++){
            c.step(Launch::neutral);
            if(k==143)copy=c;else if(k>143)copy.step(Launch::neutral);
            sane&=c.healthy();
            if(!sane)break;
            if(w.detached){
                if(!release)release=a.clock;
                tilt=max(tilt,abs(w.freeAxis.z));
            }
        }
        auto end=c.metrics();
        out<<"\n"<<test.title()<<" at "<<test.kmh<<" km/h, FL release at "<<release*1000<<" ms from launch, peak absolute tilt "
           <<std::asin(min(1.,tilt))/deg<<"°, final energy fraction "
           <<(end.kinetic+end.potential+end.spin)/(initial.kinetic+initial.potential+initial.spin)<<".\n\n";
        check(sane&&w.detached&&!a.wheels[1].detached&&release>.083&&tilt>.08&&a==copy.state&&
            initial.kinetic+initial.potential+initial.spin>end.kinetic+end.potential+end.spin,
            "Severe asymmetric impact separates the struck wheel. Resuming the tumbling state is deterministic.");
    }
    Launch{ImpactCase::Side,32,0}.position(c);
    for(int k=0;k<200;k++)c.step(Launch::neutral);
    auto& hit=c.state.shell.impactFrame;
    check(!hit.housings[0].released&&!hit.housings[1].released,"Both mirror mounts stay intact after the central side-pole test.");
    for(double speed:{50.,120.}){
        Launch{ImpactCase::Corner,speed,.6}.position(c);
        Car copy;
        bool sane=true;
        for(int k=0;k<850;k++){
            c.step(Launch::neutral);
            if(k==145)copy=c;else if(k>145)copy.step(Launch::neutral);
            if(!c.healthy()){sane=false;break;}
        }
        auto& m=hit.housings[0];
        bool disconnected=true;
        for(int i:frameDef().housings[0]){
            disconnected&=hit.shed[i]&&!hit.point[i].contact;
            for(int k:frameDef().adjacency[i])disconnected&=hit.failure[k]==255;
        }
        out<<"\nGlancing wall at "<<speed<<" km/h, left housing released "<<1000*m.released
           <<" ms from launch, height after settling "<<1000*m.frame.p.z<<" mm.\n\n";
        check(sane&&disconnected&&m.released>.09&&m.released<.28&&!hit.housings[1].released&&m.rest>=.23&&
              m.frame.p.z>.035&&m.frame.p.z<.125&&hit.peakDisplacement<.5&&c.state==copy.state,
              "The clipped housing leaves the car, releases its load path, settles and resumes bit-for-bit from a mid-flight snapshot.");
    }
    out<<"\n"<<(issues?"FAIL":"PASS")<<"\n";
    return issues?1:0;
}
