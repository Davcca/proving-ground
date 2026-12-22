#include "tirelab.hpp"
#include "setupfile.hpp"
#include "tirefeel.hpp"
#include "variation.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Stop {
    Surface surface;
    double entry,end,temp;
};
double test(Compound c,Stop d,int worn){
    Setup setup;setup.load.tires=TireSet::all(c);setup.load.worn=uint8_t(worn);
    setup.road.layout=Fixture::Level;setup.road.constant=d.surface;setup.road.air=setup.road.pavement=d.temp;
    auto car=std::make_unique<Car>(setup);
    car->place({},0.,d.entry/3.6);
    double p=car->state.body.p.x;
    for(int k=0;k<20000;k++){
        car->step({0.,0.,1.,0.,1,Controls::Raw|Controls::Coast});
        if(k%200==0)require(car->healthy(),"Invalid stop");
        if(car->speed()<d.end/3.6){
            require(car->state.wheels[0].material==d.surface,"Wrong material at the stop line");
            return car->state.body.p.x-p;
        }
    }
    throw std::runtime_error("Run did not reach target speed");
}
void braking(std::ostream& out){
    using S=Surface;
    out<<"## Braking on a uniform surface\n\nNew car, 290 kPa, zero wind, full brake from tick zero. ABS and stability control on. Distances are in metres to the first tick below the exit speed. All values are simulation results. The fixed material tests have no standing water outside the Water row.\n\n"
       <<"| Surface | °C | km/h | Depth | Road | Winter | Studded | Trail | Track |\n"
       <<"|---|---:|---|---:|---:|---:|---:|---:|---:|\n";
    for(auto d:{Stop{S::Dry,100.,1.,20.},{S::Dry,100,1,-10},{S::Dry,100,1,45},{S::Wet,80,1,10},{S::Water,80,1,12},
                {S::Snow,40,5,-5},{S::Ice,25,5,-5},{S::Mud,40,5,12},{S::Gravel,55,1,22},{S::Rock,35,5,18}}){
        std::array<double,TireSet::count> fresh{};
        for(int w:{0,55}){
            std::array<double,TireSet::count> r{};
            out<<"| "<<material(d.surface).name<<" | "<<int(d.temp)<<" | "<<int(d.entry)<<" → "<<int(d.end)
               <<" | "<<(w?"1.6":"7.1")<<" mm";
            for(int i=0;i<TireSet::count;i++){
                r[i]=test(Compound(i),d,w);
                out<<" | "<<r[i];
                require(r[i]>0.&&r[i]<100.,"Braking envelope");
            }
            out<<" |\n";
            if(!w){
                fresh=r;
                if(d.surface==S::Ice)require(r[2]<r[1]&&r[1]<r[0]*.55&&r[4]>r[0],"Ice grip ordering");
                if(d.surface==S::Snow)require(abs(r[1]-r[2])<1.&&r[1]<.7*r[0],"Snow tread engagement");
                if(d.surface==S::Mud||d.surface==S::Gravel)require(r[3]<r[0]*.94,"Open blocks on loose surfaces");
                if(d.surface==S::Dry&&d.temp==20)require(r[0]<r[1]&&r[1]<r[2],"Dry compromise");
                if(d.surface==S::Dry)require((d.temp>40)==(r[4]<r[0]),"Track operating temperature");
            }else{
                if(d.surface==S::Water)for(int i=0;i<TireSet::count;i++)require(r[i]>fresh[i]*1.18,"Worn grooves and film loss");
                if(d.surface==S::Ice)require(r[1]>fresh[1]*1.7&&r[2]>fresh[2]*1.7,"Winter edge wear");
            }
        }
    }
}
void fits(std::ostream& out){
    auto path=std::make_unique<Recording>();
    auto ptr=std::make_unique<Car>(),other=std::make_unique<Car>();auto& c=*ptr;
    auto& set=c.spec.load.tires;
    for(int n=0;n<TireSet::count*TireSet::count;n++){
        set=TireSet::at(n);
        require(set.index()==n&&set.valid(),"Tire code round trip");
        c.spec.road.weather=Weather::Frost;
        c.station(Location::Straight,true);
        require(c.healthy(),"Invalid initial state");
        Setup saved;
        wire::Configuration packed(c.spec);packed.apply(saved);
        require(c.spec==saved,"Tire setup changed on disk");
        path->begin(c);
        for(int j=0;j<320;j++)path->record(c,{.048,.82,0.,0.,1,Controls::Raw|Controls::NoTC});
        path->seek(*other,320);
        require(c.hash()==other->hash()&&other->spec==c.spec,"Seek changed tire assignment");
        for(int j=0;j<4;j++){
            auto& wheel=c.state.wheels[j];
            require(wheel.compound==set.wheel(j),"Wrong axle");
            if(wheel.load>300.){
                const auto& b=wheel.tire.band[1];
                auto feel=touch::TireFeel(wheel);
                require(b.mu>.025&&b.mu<.38&&std::isfinite(feel.demand)&&std::isfinite(feel.intensity()),"Invalid contact");
            }
        }
    }
    auto& front=c.state.wheels[0];front.compound=Compound::Count;
    require(!c.healthy(),"An unknown wheel code was accepted");
    front.compound=Compound::Road;
    require(!c.healthy(),"A mismatched wheel was accepted");
    set.front=Compound::Count;front.compound=Compound::Count;
    require(!c.healthy(),"An invalid set was accepted");
    out<<"\nAll 25 front / rear pairs retained their setup and state through a 320-tick freezing fog replay. Invalid and mismatched codes were rejected.\n";
}
void climb(std::ostream& out){
    out<<"\n## Ice climb from rest\n\nFull accelerator, driving aids on. The test stops at x = 873 m or below 0.35 m/s after four seconds. The rise measures the rear frame point above the apron.\n\n"
       <<"| Set | Depth | x (m) | Peak (m) | Final km/h | Seconds | Crest |\n"
       <<"|---|---:|---:|---:|---:|---:|---|\n";
    for(auto kind:{Compound::Road,Compound::Winter,Compound::Studded,Compound::Trail,Compound::Track})for(int w:{0,55}){
        if(w&&!rubber::soft(kind))continue;
        Setup setup;setup.load.tires=TireSet::all(kind);setup.load.worn=uint8_t(w);
        auto car=std::make_unique<Car>(setup);
        car->station(Location::IceGrade,false);
        double peak=0;int last=0;
        for(int i=0;i<13000;i++){
            car->step({0.,1.,0.,0.,1,Controls::Raw});
            auto p=car->frame().p;
            peak=max(peak,p.z);last=i+1;
            if((i>2000&&car->speed()<.35)||p.x>873)break;
        }
        auto p=car->frame().p;
        bool crest=p.x>873;
        out<<"| "<<rubber::name(kind)<<" | "<<(w?"1.6":"7.1")<<" mm | "<<p.x<<" | "<<peak<<" | "
           <<car->speed()*3.6<<" | "<<last*spec::tick<<" | "<<(crest?"Yes":"No")<<" |\n";
        require(car->healthy()&&crest==(rubber::soft(kind)&&!w)&&peak>3.,"Ice hill result");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/compounds";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Tire set checks\n\n";
        braking(out);
        fits(out);
        climb(out);
        out<<"\nPASS\n";
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
