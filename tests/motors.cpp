#include "game.hpp"
#include "setupfile.hpp"
#include "interventions.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
namespace t=pg::telemetry;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct FixtureRun { const char* name; Surface ground; double speed; int gear; bool tc; int ticks; };
constexpr FixtureRun cases[]={
    {"Dry start",Surface::Dry,0.,1,false,11000},
    {"Ice with TC",Surface::Ice,10.,1,true,4513},
    {"Ice with TC off",Surface::Ice,10.,1,false,4513},
    {"Reverse on ice",Surface::Ice,0.,-1,false,5513},
    {"Snow with TC off",Surface::Snow,0.,1,false,5313},
    {"Wet with TC off",Surface::Wet,18.,1,false,3513},
};
struct Result {
    double front=0,rear=0,speed=0,slip=0,wh=0;
    uint64_t hash=0;
};
// An input-only recording made to the previous specification. The version
// in the header selects the curve. No new control bits are written here.
void oldFile(const fs::path& path,const Car& c,const State& start,const std::vector<Controls>& commands){
    struct Header {
        uint32_t magic=0x50475243,rev=spec::version,bytes=fixedState,count=0;
        uint64_t hash=0;
    } h;
    uint64_t final=c.hash();
    h.count=uint32_t(commands.size());
    wire::Configuration encoded(c.spec);
    require(encoded.bytes()==248,"Legacy setup size");
    h.hash=encoded.hash();h.hash=digest(&start,fixedState,h.hash);
    h.hash=digest(&final,sizeof(final),h.hash);
    auto bytes=commands.size()*sizeof(Controls);
    h.hash=digest(commands.data(),bytes,h.hash);
    std::ofstream out(path,std::ios::binary);
    for(auto chunk:{std::pair<const void*,size_t>{&h,sizeof(h)},{&encoded,encoded.bytes()},{&start,fixedState},
                    {&final,sizeof(final)},{commands.data(),bytes}})
        out.write(static_cast<const char*>(chunk.first),chunk.second);
    out.close();require(bool(out),"Legacy file write");
}
Result drive(FixtureRun test,bool old,const fs::path& dir){
    Setup s;s.road.layout=Fixture::Level;s.road.constant=test.ground;
    auto ptr=std::make_unique<Car>(s);auto& c=*ptr;
    c.place({},0.,test.speed);
    auto first=std::make_unique<State>(c.state);
    Result r;std::vector<Controls> commands;
    for(int k=0;k<test.ticks;k++){
        Controls u{};
        u.gear=test.gear;u.flags=Controls::Raw|Controls::Coast|Controls::NoESC;
        if(!test.tc)u.flags|=Controls::NoTC;
        u.power=test.ground==Surface::Ice?.76:1.;
        if(test.ground==Surface::Ice&&u.gear>0)u.steer=.79*cos(1.63*k*spec::tick);
        commands.push_back(u);
        c.step(u,spec::tick,old?ShaftControl::LegacyReplay:ShaftControl::Governed);
        auto& a=c.state;
        require(c.healthy()&&a.inputs==u,"Invalid state or changed driver inputs");
        auto data=t::measure(a);
        r.front=max(r.front,abs(double(data[t::Shaft][0])));
        r.rear=max(r.rear,abs(double(data[t::Shaft][1])));
        r.speed=max(r.speed,abs(c.speed())*3.6);
        for(auto v:data[t::Spin])r.slip=max(r.slip,abs(double(v)));
        auto& e=a.ev;
        if(!test.tc)require(e.traction==0&&DriveInterventions(a).cut==0.,"Shaft limit reported as TC");
        for(auto& m:e.motor)if(!old&&abs(m.shaft)>spec::motorCut+1.)
            require(m.permitted*m.shaft<=0.,"Positive power above motor ceiling");
    }
    r.wh=c.state.ev.usedJ/3600;r.hash=c.hash();
    if(old&&test.ground==Surface::Ice&&test.gear==1&&!test.tc){
        oldFile(dir/"spin.pgr",c,*first,commands);
        Recording run;
        require(run.load(dir/"spin.pgr")&&run.finalHash()==r.hash&&run.verify()<0,"Recover an older over-speed run");
        run.seek(c,run.size());require(c.hash()==r.hash,"Original trajectory changed");
        // Share a partially filled tail block. Appending to the live run
        // must not change the separate frozen copy.
        auto frozen=std::make_unique<Recording>(run);
        for(int i=0;i<1784;i++){
            run.record(c,commands.back());
            if(i==0)for(auto& m:c.state.ev.motor)require(m.permitted==0.,"Old parameters leaked into driving");
        }
        auto end=c.hash();
        require(run.save(dir/"mixed.pgr")&&run.load(dir/"mixed.pgr")&&run.finalHash()==end&&
                run.verify()<0,"Mixed replay did not survive reload");
        run.seek(c,test.ticks);require(c.hash()==r.hash,"Legacy prefix changed after resume");
        frozen->seek(c,test.ticks);
        require(c.hash()==r.hash&&frozen->size()==test.ticks&&frozen->save(dir/"frozen.pgr")&&
                frozen->load(dir/"frozen.pgr"),"Shared replay tail changed");
    }
    return r;
}
void sweep(){
    auto car=std::make_unique<Car>();
    for(int dir:{-1,1})for(int wheel=0;wheel<2;wheel++){
        double last=500.;
        for(int rpm=15500;rpm<=19800;rpm+=20){
            auto& a=car->state;
            a.inputs={0,1.,0,0,dir,Controls::NoTC|Controls::NoESC};
            a.pathSpeed=dir*6.;
            a.ev.motor[wheel].shaft=dir*rpm/spec::rpm;
            a.ev.motor[1-wheel].shaft=dir*410.;
            supervise(*car,.002);
            auto& m=a.ev.motor[wheel];
            double t=m.permitted*dir;
            require(t>=0.&&t<=last+.0001,"Envelope is monotonic");
            if(rpm>=18000)require(!t,"Drive past the limit");
            require(a.ev.motor[1-wheel].permitted*dir>200.,"Cut on the other axle");
            if(rpm>16000)require(abs(t-last)<2.1,"Shaft torque discontinuity");
            last=t;
        }
        auto& a=car->state;a.inputs={0,0,0,0,dir,Controls::NoTC|Controls::NoESC|Controls::NoABS};
        a.pathSpeed=dir*6.;
        supervise(*car,.002);
        require(a.ev.motor[wheel].permitted*dir<0.,"Regeneration suppressed above cutoff");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/motors";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Shaft speed under slip\n\n"
             "Estimated motor envelope for the game. It reduces positive shaft power independently on each axle "
             "between 16,000 and 18,000 rpm. A mechanical load can still turn an unpowered motor. "
             "The reference uses the prior constant-power curve. The car, surface, inputs and step length are otherwise identical. "
             "These are simulated maxima at 500 Hz. Peak slip is the largest absolute difference between tread speed "
             "and contact speed on a loaded tire.\n\n"
             "| Drive | Old front rpm | New front rpm | Old rear rpm | New rear rpm | Old slip (m/s) | New slip (m/s) | New speed (km/h) | Old / new draw (Wh) |\n"
             "|:--|--:|--:|--:|--:|--:|--:|--:|--:|\n";
        for(auto& test:cases){
            auto old=drive(test,true,dir);
            auto fresh=drive(test,false,dir);
            out<<"| "<<test.name<<" | "<<std::fixed<<std::setprecision(0)<<old.front<<" | "<<fresh.front
               <<" | "<<old.rear<<" | "<<fresh.rear<<" | "<<std::setprecision(2)<<old.slip<<" | "<<fresh.slip
               <<" | "<<fresh.speed<<" | "<<old.wh<<" / "<<fresh.wh<<" |\n";out.flush();
            require(fresh.front<=18010&&fresh.rear<=18010,"Rotor above drive range");
            if(max(old.front,old.rear)<16000.)require(fresh.hash==old.hash,"Unchanged range diverged");
            if(test.ground==Surface::Ice&&!test.tc){
                require(max(old.front,old.rear)>19500.&&max(fresh.front,fresh.rear)>16000.&&
                    fresh.slip>30.&&fresh.wh<old.wh,"Ice trial did not distinguish envelopes");
            }
        }
        sweep();
        out<<"\n- Both directions and axles passed the 20 rpm increment sweep. Regeneration remains available above the taper.\n"
             "- TC-off trials report zero traction interventions throughout the run.\n"
             "- Drives that stayed below 16,000 rpm preserved their state hashes.\n"
             "- The 4,513-step old ice recording retained its hash. The first new step after resuming it applied the governor. "
             "Appending 1,784 steps, saving and reloading reproduced both intervals and left an independent frozen copy unchanged.\n";
        std::cout<<"Drive checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
