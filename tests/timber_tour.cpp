#include "timber_driver.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Test {
    const char* name;
    Weather sky;
    Compound tires;
    timber::test::Pace plan;
    bool raised=true,limited=false;
};
// All presets use both motors and stock stability aids. The optional
// seventh index carries an additional passenger and freight.
constexpr Test plans[]={
    {"Tour",Weather::Clear,Compound::Road,{2.45,1.8,16.,9.}},
    {"Fast",Weather::Clear,Compound::Road,{}},
    {"Rain",Weather::Rain,Compound::Trail,{1.38,1.06,15.,9.2}},
    {"Downpour",Weather::Downpour,Compound::Trail,{1.38,1.06,15.,9.2}},
    {"Snow",Weather::Snow,Compound::Winter,{1.18,.78,14.,9.6},true,true},
    {"Ice",Weather::Frost,Compound::Studded,{.94,.61,14.,9.5},true,true},
    {"Low",Weather::Clear,Compound::Road,{2.45,1.8,16.,9.},false},
    {"Laden",Weather::Downpour,Compound::Trail,{1.38,1.06,15.,9.2}},
};
}
int main(int argc,char** argv){
    try{
        if(argc!=4)throw std::runtime_error("timber-tour directory plan direction");
        fs::path dir=argv[1];fs::create_directories(dir);
        int preset=std::stoi(argv[2]);
        require(preset>=0&&preset<int(std::size(plans)),"Unknown plan");
        bool back=std::stoi(argv[3]);
        Test t=plans[preset];
        if(back&&t.sky==Weather::Frost)t.plan={.68,.45,11.,6.5};
        auto owner=std::make_unique<Game>();
        auto& g=*owner;auto& c=g.car;auto& a=c.state;
        auto& road=timber::road();auto& clock=g.gravel;
        g.setup.initialSOC=.65;g.setup.road.weather=t.sky;
        if(t.sky==Weather::Snow||t.sky==Weather::Frost)
            g.setup.road.pavement=g.setup.road.air=-4.;
        if(t.raised)g.setup.load.kit={Package::Raised,0};
        if(t.limited)g.setup.load.drive.set(Clutches::Both);
        if(preset==7){g.setup.load.passenger=75;g.setup.load.ballast=150;}
        g.setup.load.tires=TireSet::all(t.tires);
        g.restart(Mode::Free,back?Location::TimberBack:Location::Timber);
        std::ofstream log(dir/"motion.csv");
        log<<"seconds,station,elevation,lateral,speed,steer,power,brake,airborne,load_n,soc,damage\n";
        double fast=0.,drift=0.,slow=100.,lift=0.,two=0.,flight=0.,force=0.;
        constexpr double dt=spec::tick;
        for(int tick=0;tick<470000;++tick){
            auto input=timber::test::controls(c,back,t.plan);
            g.tick(input);
            auto f=c.frame();auto h=road.locate(f.p);
            auto v=c.speed();
            int n=0;double load=0.;
            for(auto& wheel:a.wheels){
                n+=wheel.load<1.;
                load=max(load,wheel.load);
            }
            if(clock.running()){
                lift+=(n>0)*dt;two+=(n>1)*dt;flight+=(n==4)*dt;
                drift=max(drift,h.gap);fast=max(fast,v);slow=min(slow,v);force=max(force,load);
            }
            if(tick%50==0)log<<a.clock<<','<<h.s<<','<<f.p.z<<','<<h.d<<','<<v<<','<<input.steer<<','
                <<input.power<<','<<input.brake<<','<<n<<','<<load<<','<<a.ev.soc<<','<<c.damage()<<'\n';
            if(clock.finished()||(clock.active()&&!clock.running())||!h.near(5.)||
               (tick>2500&&v<.05)||!c.healthy())break;
        }
        log.close();require(bool(log),"No telemetry");
        std::cerr<<t.name<<(back?" T2 ":" T1 ")<<alpine::reason(clock.result)<<" at "<<clock.metres<<" m. "
                 <<clock.seconds<<" s, damage "<<c.damage()<<", "<<flight<<" s in the air.\n";
        require(clock.finished()&&clock.down==back&&clock.cleared==6&&clock.trace.back()>0,
                "Missed a gate or split");
        require(!g.summit.active(),"Unexpected companion clock");
        require(c.healthy()&&drift<timber::edge&&clock.seconds<alpine::timeout&&clock.card.valid(),
                "Outside stage limits");
        if(!preset)require(c.damage()<.00001,"Tour pace damaged the car");
        if(preset==1)require(flight>1.&&c.damage()>.005,"Fast drive did not stress the landing");
        if(!t.raised)require(c.damage()>0.,"Low car no longer touches down");
        require(g.forest.save(dir,true),"Could not write records");
        int id=alpine::board(t.sky,back);
        require(g.dirt.personal.save(dir,g.forest.best[id],true,id),"Missing recorded line");
        alpine::Log book;
        require(book.load(dir,true)&&book.best==g.forest.best,"Lost a record");
        auto hash=c.hash();
        auto track=dir/"tour.pgr";
        require(g.run.save(track),"Save failed");
        Recording session;
        require(session.load(track)&&session.size()==g.run.size(),"Could not restore a saved drive");
        auto copy=std::make_unique<Car>(c.spec);
        session.seek(*copy,session.size());
        require(copy->hash()==hash,"Stage replay diverged at the end");
        std::ofstream out(dir/"result.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"| "<<t.name<<" | "<<(back?"T2":"T1")<<" | "<<rubber::name(t.tires)<<" | "
           <<clock.seconds<<" | "<<clock.net<<" | "<<slow*3.6<<" | "<<fast*3.6<<" | "<<drift<<" | "
           <<lift<<" | "<<two<<" | "<<flight<<" | "<<force*.001<<" | "<<100.*c.damage()<<" | "<<hash<<" |\n";
        out.close();require(bool(out),"No stage report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
