#include "game.hpp"
#include "variation.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace pg;
namespace v=pg::variation;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Run {
    FieldStats stats{};
    double force=0,turn=0,travel=0,stop=0;
};
Run measure(Game& g,Location where,Suspension kit,int ticks){
    g.setup.load.kit=kit;g.flags=Controls::Raw;
    g.restart(Mode::Free,where,true);
    auto& c=g.car;auto& m=start(where);Run r{};
    for(int k=0;k<ticks;k++){
        Driver u{};u.analog=true;
        if(where!=Location::Flight){
            // Keep the car near the lane centre with pedals and steering.
            auto R=c.frame();auto p=R.p;double target=m.flying,speed=c.speed();
            double err=R.local(V{p.x+6.+speed*.54,m.p.y,p.z}).y;
            u.steer=clamp(.24*err*14./(9.+speed*speed*.46),-.82,.82);
            u.power=sat(.115+.30*(target-speed));
            u.brake=sat(.16*(speed-target-.28));
        }
        g.tick(u);
        require(c.healthy()&&c.state.tick==uint64_t(k+1),"Car became unstable");
        r.stats.sample(c);
        r.force=max(r.force,c.state.shell.contact);
        for(int i=0;i<4;i++){
            auto& w=c.state.wheels[i];
            if(!front(i))r.turn=max(r.turn,abs(w.angle)/deg);
            r.travel=max(r.travel,w.q);r.stop=max(r.stop,w.stop);
        }
    }
    return r;
}
}
int main(int argc,char** argv){
    try{
        const fs::path dir=argc>1?argv[1]:"runs/suspension";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Suspension packages\n\n"
            "Each kit uses the same mass ledger and mechanical steering range. The alternate packages use longer equivalent tie links and move both pickups with the wheel datum. The separate height trim moves the subframe without retuning the springs. These are exploratory game setups. The measurements below come from the solver.\n\n"
            "## Static assembly\n\nLeft side at zero travel and centered steering except for the last two columns. Positive toe means toe-in. The compression test moves only the rear left.\n\n"
            "| Kit | Offset mm | Front toe ° | Rear toe ° | Rear at +100 mm ° | Suspension force kN | Stop contribution kN | Inside lock ° | Outside lock ° |\n"
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        auto c=std::make_unique<Car>();auto& a=c->state;
        const auto stock=c->hash();
        c->spec.road.layout=Fixture::Level;
        int samples=0;
        for(auto kind:{Package::Road,Package::Circuit,Package::Raised}){
            for(int trim=-20;trim<=20;trim+=5){
                Suspension kit{kind,int8_t(trim)};c->spec.load.kit=kit;
                c->place({},0.);
                double z=c->frame().p.z;
                require(c->healthy()&&a.wheels[1].kit==kit,"Wheel kit not initialized");
                auto first=sample(*c);
                for(int i=0;i<4;i++){
                    auto& w=a.wheels[i];
                    auto home=c->hub(i);
                    require(abs(first.travel[i]-w.q+kit.lift())<1.e-10,"Ghost pose lost subframe position");
                    require(abs(home.z-(spec::radius-w.compression))<.0001,"Initial tire height changed");
                    auto zero=geometry(w,i,0.);
                    double span=norm(zero.outer-zero.inner);
                    for(int mm=-100;mm<=110;mm++){
                        w.q=mm*.001;
                        for(double rack:{-spec::rackLimit,0.,spec::rackLimit}){
                            auto g=geometry(w,i,rack);
                            require(abs(norm(g.outer-g.inner)-span)<.0008,"Tie link lost length");
                            require(abs(g.yaw)<.84&&abs(g.camber)<.32,"Unreasonable alignment");
                            ++samples;
                        }
                    }
                    w.q=0.;
                }
                if(trim==0){
                    auto& w=a.wheels[2];auto& l=a.wheels[0];
                    auto toe=[&](int i){return -geometry(a.wheels[i],i,0.).yaw/deg;};
                    require(abs(toe(2)-.18)<1.e-9&&abs(toe(0)-.06)<1.e-9,"Static toe");
                    out<<"| "<<kit.tune().name<<" | "<<kit.height()<<" | "<<toe(0)<<" | "<<toe(2);
                    w.q=.100;
                    double loss=0.,stop=0.,force=springForce(*c,2,loss,stop);
                    double inside=geometry(l,0,spec::rackLimit).yaw/deg;
                    double outside=-geometry(l,0,-spec::rackLimit).yaw/deg;
                    require(inside>39.&&inside<42.&&outside>29.&&outside<32.,"Lost full rack lock");
                    require(kind==Package::Road?toe(2)<-4.:abs(toe(2))<.3,"Rear toe in bump");
                    require(loss==0.&&stop>4200.&&force>stop,"Progressive stops");
                    out<<" | "<<toe(2)<<" | "<<force*.001<<" | "<<stop*.001<<" | "<<inside<<" | "<<outside<<" |\n";
                    out.flush();
                }
                c->place({},0.);
                for(int k=0;k<300;k++)c->step({0.,0.,1.});
                require(abs(c->frame().p.z-z)<.003&&c->damage()<1.e-6,"Settling changed ride height");
                c->renew(true);
                require(c->healthy()&&a.wheels[0].kit==kit,"Repair lost hardware");
                for(int sign:{-1,1}){
                    c->place({},0.);
                    for(int k=0;k<265;k++)c->step({double(sign),1.,0.,0.,1,Controls::Raw});
                    require(abs(a.rack.travel*sign-spec::rackLimit)<.000012,"Power interfered with full lock");
                }
            }
        }
        c->spec=Setup{};c->place({},0.);
        require(c->hash()==stock,"Stock setup changed");
        c->spec.load.kit.trim=4;
        require(!c->healthy(),"Ignored mismatched wheel and kit");
        c->place({},0.);
        require(!c->healthy(),"Invalid trim accepted");
        c->spec.load.kit={Package::Count,0};c->place({},0.);
        require(!c->healthy(),"Invalid package accepted");
        c->spec.load.kit={};c->spec.load.drive.bits=22;c->place({},0.);
        require(!c->healthy(),"Unrecognized extension accepted");
        out<<"\n"<<samples<<" linkage solutions across all 27 setups, four corners, three rack positions and 211 travel positions. Full throttle and full stick reached both rack stops in every setup. Neutral placement, settling, repair and malformed kit checks passed.\n\n";
        out<<"## Dynamic runs\n\nThe tabletop uses 79.2 km/h from the station in free coast. On rough ground a feedback driver holds the entry speed and aims down the middle. Wheel lift counts time with at least two unloaded tires. Body force excludes tire contact. Peak rear angle includes elastic deflection.\n\n"
           "| Run | Kit | End x m | Peak bump mm | Rear angle ° | Peak tire kN | Stop kN | Peak body kN | Lift s | All four clear m |\n"
           "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        auto drive=std::make_unique<Game>();auto& g=*drive;
        auto replay=std::make_unique<Recording>(),variant=std::make_unique<Recording>();
        uint64_t expected[3]{};
        for(auto location:{Location::Garden,Location::Articulation,Location::Flight}){
            for(auto type:{Package::Raised,Package::Circuit,Package::Road}){
                int steps=location==Location::Garden?7000:location==Location::Articulation?9700:3600;
                Suspension kit{type,0};
                auto r=measure(g,location,kit,steps);
                auto& f=r.stats;
                double x=g.car.frame().p.x;
                out<<"| "<<start(location).label<<" | "<<kit.tune().name<<" | "<<x<<" | "<<r.travel*1000
                   <<" | "<<r.turn<<" | "<<f.peakLoad*.001<<" | "<<r.stop*.001<<" | "<<r.force*.001<<" | "<<f.twoTicks*spec::tick<<" | "<<f.longestDistance<<" |\n";
                out.flush();
                require(x>(location==Location::Flight?770.:805.)&&g.car.damage()<.04,"Did not clear obstacles");
                require(type==Package::Road?r.turn>2.:r.turn<.5,"Dynamic rear steering");
                if(location==Location::Garden)require(type==Package::Raised?r.force<1000.:r.force>7000.,"Rock impact");
                if(location==Location::Articulation)require(f.twoTicks>80,"No wheel lift");
                if(location==Location::Flight)require(f.longestDistance>2.&&f.peakLoad<24000.,"Short jump failed to clear landing");
                for(int i=0;i<4;i++){
                    auto& wheel=g.car.state.wheels[i];
                    require(abs(g.run.channels(steps,telemetry::Heading)[i]-wheel.angle/deg)<.00001&&
                        abs(g.run.channels(steps,telemetry::Camber)[i]-wheel.camber/deg)<.00001,"Wrong wheel orientation");
                }
                expected[int(type)]=g.car.hash();
                auto path=dir/(std::string(kit.tune().name)+".pgr");
                require(g.run.save(path)&&replay->load(path),"Save round trip");
                replay->seek(*c,steps);
                require(c->state==g.car.state&&c->hash()==g.car.hash(),"Cold replay mismatch");
            }
        }
        v::Source source;source.read(g.run,g.label());
        require(source.fresh&&source.original(v::Hardware)==0.,"Lost initial state");
        v::StudyResult result;
        auto compare=[&](v::Factor f,double value){
            library::Progress progress;
            return v::run(source,{f,value},g.run,*variant,result,progress);
        };
        require(compare(v::Hardware,1.5)==v::Status::Unavailable&&compare(v::Height,-2.)==v::Status::Unavailable,
                "Invalid experimental setting accepted");
        for(int type:{1,2})require(compare(v::Hardware,type)==v::Status::Ready&&result.modified==expected[type],
                                   "Hardware variant differed from direct run");
        require(compare(v::Height,-15)==v::Status::Ready,"Height variant");
        measure(g,Location::Flight,{Package::Road,-15},3600);
        require(result.modified==g.car.hash(),"Height variant differed from direct run");
        out<<"\nAll nine drives restored from disk. Repeating the original tabletop inputs with Circuit, Raised or −15 mm trim produced the same final state as the corresponding direct drive.\n";
        g.setup=Setup{};
        g.restart(Mode::Free,Location::Gap,true);
        FieldStats f;
        for(int i=0;i<3900;i++){g.tick({0.,0.,0.,0.,true});f.sample(g.car);}
        require(g.car.damage()<.005&&f.longestDistance>15.&&f.peakLoad<26000.&&g.car.frame().p.x>840.,"Long jump coasting preset");
        out<<"\nAt the long jump the road car coasting from the revised 106 km/h preset cleared "<<f.longestDistance
           <<" m with all tires off and peaked at "<<f.peakLoad*.001<<" kN. The scored challenge still asks for 16 m.\n";
        g.car.station(Location::Gap);auto old=start(Location::Gap);
        g.car.place(old.p,old.yaw,27.);g.run.begin(g.car);
        for(int i=0;i<15;++i)g.tick({});
        source.read(g.run,g.label());
        require(source.fresh&&source.start.flying==27.,"Pre-change long jump was not recognized");
        std::cout<<"Suspension checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    return 0;
}

