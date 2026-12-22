#include "game.hpp"
#include "variation.hpp"
#include "weather.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace v=pg::variation;
namespace {
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(what);}
struct Stop {
    double entry=0,distance=0,side=0,time=0,film=0,loss=0,imbalance=0;
    int peakAt=0;
    uint64_t hash=0;
};
Driver command(int i){
    Driver d{};d.analog=true;d.brake=double(i>=500);return d;
}
int duration(Weather w){
    return w==Weather::Frost?24000:w==Weather::Snow?13000:7500;
}
Stop brake(Game& g,Weather sky,int worn,int kmh){
    g.flags=Controls::Raw|Controls::Coast;
    g.setup={};g.setup.road.weather=sky;g.setup.load.worn=uint8_t(worn);
    g.restart(Mode::Free,Location::Straight,true,kmh);
    Stop result;
    V first;
    auto& a=g.car.state;
    auto s=g.car.spec;
    for(int i=0;i<duration(sky);++i){
        if(i==500){first=a.body.p;result.entry=norm(a.v)*3.6;}
        g.tick(command(i));
        if((i%150)==0)require(g.car.healthy()&&s==g.car.spec,"Invalid or restaged car");
        require(a.shell.contact<1.,"Unexpected collision in braking test");
        auto hydro=g.run.channels(i+1,telemetry::Hydro);
        auto film=g.run.channels(i+1,telemetry::Film);
        result.imbalance=max(result.imbalance,abs(double(hydro[0])-hydro[1]));
        for(int j=0;j<4;j++){
            require(hydro[j]>=0.f&&hydro[j]<76.51f&&film[j]>=0.f&&film[j]<=7.001f,"Invalid water channel");
            result.film=max(result.film,double(film[j]));
            if(hydro[j]>result.loss){result.peakAt=i+1;result.loss=hydro[j];}
        }
        if(i>=500&&!result.time&&norm(a.v)<1./3.6){
            result.time=(i+1-500)*spec::tick;
            result.distance=a.body.p.x-first.x;
            result.side=a.body.p.y-first.y;
        }
    }
    require(result.time>0.&&result.entry>kmh-3.&&result.entry<kmh+1.,"Car did not stop on the expected run");
    result.hash=g.car.hash();
    return result;
}
void compare(Game& g,v::Factor factor,double value,const Stop& against){
    v::Source source;source.read(g.run,g.label());
    library::Progress progress;
    v::StudyResult result;
    auto output=std::make_unique<Recording>();
    require(source.fresh&&source.available(factor),"Missing weather or depth dial");
    require(v::run(source,{factor,value},g.run,*output,result,progress)==v::Status::Ready,"Comparison failed");
    require(result.modified==against.hash&&result.original==g.car.hash(),"Changed input or different simulation");
    for(int i=0;i<g.run.size();i++)require(g.run.applied(i)==output->applied(i),"Changed commands");
    require(result.focus.group==telemetry::Hydro&&result.focus.difference>5.,"Missing hydroplaning peak");
}
void roundTrip(Game& g,const fs::path& path){
    require(g.run.save(path),"Save");
    auto rec=std::make_unique<Recording>();
    require(rec->load(path)&&rec->verify()==-1,"Read or verify");
    auto c=std::make_unique<Car>();
    rec->seek(*c,rec->size());
    require(c->hash()==g.car.hash()&&c->spec==g.car.spec,"Cold replay lost weather or tread settings");
    for(int i=0;i<=rec->size();i++)for(auto t:{telemetry::Film,telemetry::Hydro,telemetry::Tread})
        require(rec->channels(i,t)==g.run.channels(i,t),"Weather channel drift on disk");
}
}
int main(int argc,char** argv)try{
    if(argc!=2)return 2;
    fs::path dir=argv[1];
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Weather and tread\n\n"
       <<"Same inputs for every run. Start at the straight, coast for one second, then apply "
       <<"full brake with ABS. Distance is forward travel from the brake input to the first "
       <<"sample below 1 km/h. Side is lateral travel over that interval. Peak water depth "
       <<"and loss include the approach. Loss is the water-speed term of the simulated tire "
       <<"law, reconstructed from band loads, pressure and tread. It excludes other friction changes.\n\n"
       <<"| Weather | Tread mm | Start km/h | Brake km/h | Travel m | Side m | Time s | Film mm | Loss % | Front difference in points |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(2);
    auto ptr=std::make_unique<Game>();
    Game& g=*ptr;
    auto test=[&](Weather w,int worn,int speed=100){
        auto r=brake(g,w,worn,speed);
        out<<"| "<<weather::name(w)<<" | "<<g.car.spec.load.tenths()*.1<<" | "<<speed<<" | "<<r.entry<<" | "
           <<r.distance<<" | "<<r.side<<" | "<<r.time<<" | "<<r.film<<" | "<<r.loss<<" | "<<r.imbalance<<" |\n";
        out.flush();
        return r;
    };
    auto dry=test(Weather::Clear,0),dryThin=test(Weather::Clear,55);
    auto rain=test(Weather::Rain,0),rainThin=test(Weather::Rain,55);
    auto deep=test(Weather::Downpour,0);
    compare(g,v::Conditions,0.,dry);
    roundTrip(g,dir/"pools.pgr");
    auto thin=test(Weather::Downpour,55);
    compare(g,v::TreadDepth,7.1,deep);
    roundTrip(g,dir/"shallow.pgr");
    auto fast=test(Weather::Downpour,0,140);
    auto snow=test(Weather::Snow,0,60),fog=test(Weather::Frost,0,60);
    require(dry.film==0.&&abs(dry.distance-dryThin.distance)<1.&&dry.distance<rain.distance,
            "Unexpected dry or wet stop");
    require(rain.film>.64&&rain.film<.66&&rainThin.distance>rain.distance+5.&&deep.film>6.9,
            "Film depths or reduced drainage");
    require(deep.distance>rain.distance+1.&&thin.distance>deep.distance+15.&&thin.loss>65.&&thin.imbalance>25.&&
            deep.peakAt>100&&fast.loss>deep.loss+15.,"Hydroplaning response");
    require(fog.distance>snow.distance*1.35&&fog.film<.05,"Ice and snow stops");
    out<<"\nBoth downpour drives reproduced their complete final states, all three new graph groups and every input. "
       <<"Changing only the tread depth or the weather in *What if?* matched an independent drive on the new setup.\n\n";

    int count=0,samples=0;
    for(int k=0;k<int(Weather::Count);++k)for(int wear:{0,65}){
        g.setup.road.weather=Weather(k);g.setup.load.worn=uint8_t(wear);
        for(int i=0;i<int(Location::Count);++i){
            auto place=Location(i);
            g.restart(Mode::Free,place,false);
            auto& car=g.car;
            auto& w=car.state.wheels[0];
            require(w.tire.band[1].depth==g.setup.load.tread()&&w.rad==spec::radius-g.setup.load.lostRubber(),
                    "Initial radius and groove depth");
            for(int j=0;j<20;j++)g.tick({});
            require(car.healthy()&&car.state.shell.contact<1.,"Unexpected startup contact at "+std::string(start(place).label));
            ++count;
        }
    }
    for(int i=0;i<2000;++i)for(int j=0;j<100;j++){
        V p{i+.643,j*12.+.17};
        double water=weather::depth(p);
        require(water>=.849&&water<=7.001,"Depth out of range");
        ++samples;
    }
    auto dryPaved=Surface::Dry;
    require(weather::apply(Weather::Downpour,dryPaved,{172,1060},true).film==0.f,"Deck or incline pooling");
    require(weather::apply(Weather::Snow,Surface::Ice,{}).type==Surface::Ice&&
            weather::apply(Weather::Frost,Surface::Water,{}).type==Surface::Ice&&
            weather::apply(Weather::Downpour,Surface::Water,{}).type==Surface::Water,
            "Test surface rules");
    auto& car=g.car;
    car.spec.load.worn=66;require(!car.healthy(),"Invalid initial wear accepted");
    car.spec.load.worn=0;car.spec.road.weather=Weather::Count;require(!car.healthy(),"Invalid weather accepted");
    out<<count<<" clean standing starts over all stations, skies and both wear limits. "<<samples
       <<" points sampled across the water field. The model uses a fixed simulated film, without flowing water or snow accumulation. "
       <<"Temperatures remain independent so the surface change can be isolated. The figures describe this simulation only.\n";
    require(bool(out),"Report write failed");
    std::cout<<count<<" starts, nine stops, two comparisons and two disk replays\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
