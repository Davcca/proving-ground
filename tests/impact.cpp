#include "crash.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
using namespace pg;
namespace fs=std::filesystem;
struct Test{const char* name;V rear;double yaw,speed,duration;};
struct Impact{
    double energy=0,ended=0,impulse=0,crush=0,plastic=0,damping=0,friction=0,peak=0,yaw=0,minUp=1,tie=0,leak=0,dent=0,mount=0;
    double cut=0,maxForce=0,damage=0,contact=0,absorbed=0,foam=0,turn=0,secondary=0;
    double roofImpulse=0,underImpulse=0,bodyImpulse=0;
    int detached=0,events=0;bool valid=true;
};
Impact run(Test test,double dt,fs::path csv={}){
    Setup s;s.load.driver=0;
    Car c(s);c.place(test.rear,test.yaw,test.speed);
    auto& a=c.state;auto& cage=a.shell;
    auto energy=[&]{auto m=c.metrics();return m.kinetic+m.spin+m.potential;};
    Impact r;r.energy=energy();std::ofstream trace;
    if(!csv.empty()){
        trace.open(csv);trace<<"time_s,x,y,z,speed_m_s,yaw_s,up,load_N,impulse_Ns,crush_J,friction_J,damping_J,spring_J,cut,braking\n";
    }
    Controls u;u.gear=0;
    for(int k=0;k<int(test.duration/dt);k++){
        c.step(u,dt);
        if(!c.healthy()){r.valid=false;break;}
        r.minUp=min(r.minUp,a.body.r.c.z);r.peak=max(r.peak,norm(a.accel)/gravity);r.yaw=max(r.yaw,abs(a.w.z));r.secondary=max(r.secondary,a.ev.secondary);
        if(trace.is_open())trace<<a.clock<<','<<a.body.p.x<<','<<a.body.p.y<<','<<a.body.p.z<<','<<c.speed()<<','<<a.w.z<<','<<a.body.r.c.z<<','<<cage.contact<<','<<cage.impulse<<','<<cage.crushWork<<','<<cage.frictionWork<<','<<cage.damperWork<<','<<cage.springEnergy<<','<<a.ev.cut<<','<<a.ev.secondary<<"\n";
    }
    for(auto& n:cage.node){r.crush=max(r.crush,norm(n.set));r.dent=max(r.dent,n.scuff);}
    r.crush=max(r.crush,survey(cage).permanent);
    for(int i=0;i<frameDef().outer;i++){
        auto& n=cage.impactFrame.point[i];
        auto zone=frameDef().patch[i].zone;
        r.dent=max(r.dent,double(n.scrape)/255.);
        r.bodyImpulse+=n.impulse;
        if(zone==Zone::RoofGlass||zone==Zone::Cant)r.roofImpulse+=n.impulse;
        if(zone==Zone::Shield||zone==Zone::Tray)r.underImpulse+=n.impulse;
    }
    r.events=cage.impactFrame.episodes;
    for(auto& w:a.wheels){r.tie=max(r.tie,abs(w.damage.tie));r.leak=max(r.leak,w.tire.leak);r.mount=max(r.mount,norm(w.damage.mount));r.detached+=w.detached;}
    r.ended=energy();r.impulse=cage.impulse;r.plastic=cage.crushWork;r.damping=cage.damperWork;r.friction=cage.frictionWork;
    r.cut=a.ev.cut;r.maxForce=cage.peakForce;r.damage=c.damage();r.contact=cage.hitDuration;r.absorbed=cage.barrierCrush;r.foam=cage.barrierWork;
    return r;
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/impact";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# V10 and V11 · Impact yard\n\nThe car uses "<<frameDef().patch.size()<<" deformation points and "<<frameDef().links.size()<<" members against rigid obstacles, moving barriers, foam and terrain. Only the isolated two-body momentum test uses the older "<<structureDef().size()<<" patches and "<<bonds().size()<<" links. Dimensions below describe model output only. Each trace starts on the last approach. Step is the outer tick. Solid contact subcycles to 0.0625–0.25 ms during loading. See the [crash lab](lab.md) for a separate, finer integration check.\n\n";
    bool pass=true;
    auto check=[&](bool ok,const char* text){pass&=ok;out<<(ok?"- PASS  ":"- **FAIL**  ")<<text<<"\n";if(!ok)std::cerr<<text<<"\n";};
    out<<"|Test|Step ms|Impulse N s|Set mm|Crush kJ|Damper kJ|Slide kJ|Target kJ|Peak g|Peak yaw rad/s|Min up|Cut|Detached|Energy change kJ|\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    Test tests[]={
        {"Full",{1205,310},0,50./3.6,2.1},{"Offset",{1205,270},0,50./3.6,2.4},
        {"Post",{1205,230},0,18,2.2},{"Foam",{1205,190},0,12,2.5},
        {"Glance",{1396,317.616},.094,12,2.1},{"Underfloor",{1297,150},0,14,1.8},
        {"Ditch",{1172,110},0,22,4.2},{"Roof",{1172,109.7},0,26,4.8},
        {"Severe",{1190,310},0,34,2.4},{"Curb",{1115,390},0,16.67,1.8},
        {"Corner",{1203,269.53},0,27,2.5}};
    Impact results[std::size(tests)]{};
    for(size_t j=0;j<std::size(tests);j++){
        auto t=tests[j];
        for(double dt:{.002,.00025}){
            auto r=run(t,dt,dt==.002?dir/(std::string(t.name)+".csv"):fs::path{});
            out<<"|"<<t.name<<"|"<<dt*1e3<<"|"<<r.impulse<<"|"<<r.crush*1000<<"|"<<r.plastic*.001<<"|"<<r.damping*.001<<"|"<<r.friction*.001<<"|"<<r.foam*.001<<"|"<<r.peak<<"|"<<r.yaw<<"|"<<r.minUp<<"|"<<r.cut<<"|"<<r.detached<<"|"<<(r.ended-r.energy)*.001<<"|\n";
            if(!r.valid||r.ended>r.energy+1000)pass=false;
            if(dt==.002)results[j]=r;
            else if(j<=3){
                double variation=abs(r.crush-results[j].crush);
                pass&=abs(r.impulse/results[j].impulse-1)<.05&&variation<=max(.001,.05*r.crush);
                if(j==3)pass&=r.foam>5000&&abs(r.absorbed-results[j].absorbed)<.05*r.absorbed;
            }
        }
    }
    out<<"\n";
    check(pass,"Finite states, no net energy gain and full, offset, post and soft-target impulse and set converge to 5% (1 mm crush floor)");
    check(results[0].cut&&results[0].secondary>0&&results[0].crush>.1,"Severe full-width hit cuts drive and commands secondary braking");
    check(results[1].yaw>.5&&results[2].crush>.08&&results[3].absorbed>.05,"Offset rotation, pole indentation and deformable target");
    check(results[4].cut==0&&results[4].crush<.07&&results[4].friction>0&&results[4].dent>0&&results[4].tie<.001,"Grazing contact leaves paint loss without steering failure");
    check(results[5].impulse>20,"Underbody reacts to proud obstacle");
    check(min(results[6].minUp,results[7].minUp)<-.1,"Rollover produced without a kinematic flip");
    out<<"\nImpulse on the foam-facing panels "<<results[3].bodyImpulse<<" N s, on underfloor shields over the obstacle "<<results[5].underImpulse<<" N s, and on the two overturned roofs "<<results[6].roofImpulse<<" / "<<results[7].roofImpulse<<" N s. Recorded episodes "<<results[6].events<<" / "<<results[7].events<<".\n\n";
    check(results[3].bodyImpulse>10000&&results[5].underImpulse>100,"Crushable foam and the raised obstacle load the detailed shell");
    check(max(results[6].roofImpulse,results[7].roofImpulse)>100&&max(results[6].events,results[7].events)>1,"A roof strike transfers momentum and impact history survives successive terrain hits");
    check(results[9].tie>.0005&&!results[9].cut,"Corner-only yield is driveable");
    // Hit the same frontal patches twice at increasing speed, preserving set.
    Car repeated;double first=0,second=0;
    for(double speed:{5.,10.}){
        auto old=repeated.state.shell;
        repeated.place({1212,310},0,speed);repeated.state.shell=old;
        for(int k=0;k<1100;k++){Controls u;u.gear=0;repeated.step(u);}
        if(speed==5)first=repeated.state.shell.crushWork;else second=repeated.state.shell.crushWork;
    }
    out<<"\nPlastic work after successive impacts "<<first<<" / "<<second<<" J.\n\n";
    check(first>10&&second>first,"Residual shape and work persist");
    // Restore in the middle of an impact, drive the very same pedal sequence.
    Car live;live.place({1210,310},0,16);Controls coast;coast.gear=0;
    while(live.state.clock<1&&!live.state.shell.contact)live.step(coast);
    Car copy=live;
    for(int k=0;k<650;k++){live.step(coast);copy.step(coast);}
    check(copy.hash()==live.hash()&&copy.state==live.state&&copy.damage()>0,"Bitwise continuation from first impact contact");
    // Two unconstrained sprung bodies, without road, gravity or motor inputs.
    // The pair routine applies impulses to the sprung bodies only in this rig.
    auto pair=[&](double dt){
        Setup s;s.load.driver=0;s.road.layout=Fixture::Level;Car a(s),b(s);
        a.place({-4.1,0},0,8);b.place({4.1,0},pi,5);
        auto momentum=[&]{return a.state.v*a.sprung.kg+b.state.v*b.sprung.kg;};
        auto energy=[&]{double e=0;for(auto c:{&a,&b})e+=.5*(c->sprung.kg*norm2(c->state.v)+dot(c->state.w,c->sprung.inertia*c->state.w));return e;};
        auto angular=[&]{V h{};for(auto c:{&a,&b})h+=cross(c->state.body.p,c->state.v*c->sprung.kg)+c->state.body.r*(c->sprung.inertia*c->state.w);return h;};
        V p0=momentum(),l0=angular();double E0=energy(),work=0,impulse=0;
        for(int k=0;k<int(.55/dt);k++){
            auto hit=collide(a,b,dt);work+=hit.work;impulse+=hit.impulse;
            for(Car* c:{&a,&b}){
                auto& x=c->state;x.body.p+=dt*x.v;
                V L=x.body.r*(c->sprung.inertia*x.w);x.body.r=x.body.r*rotation(x.w*dt);
                x.w=c->sprung.inverse*x.body.r.inv(L);
            }
        }
        double error=abs(energy()+work-E0)/E0;
        out<<"\nClosed pair at "<<dt*1000<<" ms. Momentum error "<<norm(momentum()-p0)<<" kg m/s, angular error "<<norm(angular()-l0)<<" kg m²/s. Impulse "<<impulse<<" N s. Initial kinetic "<<E0<<" J, final "<<energy()<<" J, contact work "<<work<<" J. Residual fraction "<<error<<".\n\n";
        check(norm(momentum()-p0)/(13*a.sprung.kg)<.005&&error<.02&&work>5000&&impulse>1000,"Isolated equal/opposite pair and work-energy closure");
        return impulse;
    };
    double coarse=pair(.0005),fine=pair(.00025);
    check(abs(coarse/fine-1)<.05,"Closed pair step refinement");
    out<<"\nFull assembly energy changes include tires, gravity, rolling, rotation, powered braking and aero. The isolated pair residual tests integration of impulse work, not identification of crush energy from crash measurements.\n\n"<<(pass?"PASS":"FAIL")<<"\n";
    return pass?0:1;
}
