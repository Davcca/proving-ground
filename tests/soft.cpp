#include "soil_driver.hpp"
#include "rut_checks.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <stdexcept>
using namespace pg;
namespace b=pg::builder;
using S=Surface;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
void row(std::ostream& out,const char* name,int pass,const soil::demo::TrackData& t,Game& g){
    auto& a=g.car.state;
    auto& l=a.soil;
    out<<std::fixed<<std::setprecision(3)<<"| "<<name<<" | "<<pass<<" | "<<t.finish-t.start<<" | "<<t.frontMM()
       <<" | "<<t.rearMM()<<" | "<<l.deepest*.01<<" | "<<l.highest*.01<<" | "
       <<l.settledLitres()<<" | "<<t.power/max(1,t.on)<<" | "<<t.side
       <<" | "<<t.load*.001<<" | "<<t.peakSpin<<" | "<<g.car.hash()<<" |\n";out.flush();
}
void table(std::ostream& out){
    out<<"\n| Bed | Pass | Time (s) | Front rut (mm) | Rear rut (mm) | Deepest (mm) | Berm (mm) | Net packed (L) | Mean throttle | Line error (m) | Peak (kN) | Slip (m/s) | State |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
}
void materialTests(std::ostream& out){
    // Isolate normal stress and shear at the same wheel position. Only
    // this local material test prescribes wheel loads and slip.
    out<<"\n## One tire held over a cell\n\n"
       <<"The fixture holds one wheel in place for one second. Each pair changes normal load, inflation or slip alone.\n\n"
       <<"| Surface | 2 kN | 4 kN | 8 kN | 4 kN at 210 kPa | 4 kN spinning at 7 m/s |\n"
       <<"|---|---:|---:|---:|---:|---:|\n";
    auto ptr=std::make_unique<Car>();
    for(auto m:{S::Snow,S::Mud,S::Gravel,S::Dry}){
        auto& car=*ptr;
        car.spec.road.track=soil::demo::sample(m,m).track;
        V at{b::begin+7.,b::center+.75};
        car.state.body.p=at;
        auto& w=car.state.wheels[0];
        w.contact=at;
        auto& layer=car.state.soil;
        auto sink=[&](double load,double pressure=290.,double slip=0.){
            layer={};w.tire.kPa=pressure;w.load=load;w.omega=slip/.32;w.re=.32;
            for(int i=0;i<500;i++)soil::settle(car,spec::tick);
            require(layer.valid(car.spec.road),"Fixture volume");
            return 1000.*layer.depression(at);
        };
        double low=sink(2000.),middle=sink(4000.),high=sink(8000.),wide=sink(4000.,210.),spin=sink(4000.,290.,7.);
        out<<"| "<<material(m).name<<" | "<<low<<" | "<<middle<<" | "<<high<<" | "<<wide<<" | "<<spin<<" |\n";
        if(m==S::Dry)require(low==0.&&middle==0.&&high==0.&&wide==0.&&spin==0.,"Hard material changed");
        else require(low<middle&&middle<high&&wide<middle&&spin>middle&&layer.highest>0,"Load or shear response");
        require(sink(0.)==0&&layer.pressed==0,"Airborne tread changed material");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/soft";
        bool probe=argc>2&&std::string(argv[2])=="probe";
        fs::create_directories(dir);
        auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        auto owner=std::make_unique<Game>(profile);
        auto& g=*owner;
        std::ofstream out(dir/"report.md");
        out<<"# Wheel ruts and compaction\n\n"
           <<"Three trays, 16 m each, 144 mm deep. A steering and pedal controller aims for 24 km/h on Raised suspension. "
           <<"Only the road surface and existing tracks change. Tire readings sample the road before the current solve deforms it, away from tray edges. "
           <<"A wheel may hit another track or stray onto fresh material. All depths are game estimates.\n";
        table(out);
        int matched=0,stages=0;
        for(auto m:{S::Snow,S::Mud,S::Gravel,S::Dry}){
            auto plan=soil::demo::sample(m,m);
            b::demo::stage(g,plan);
            double previous=0.;
            for(int pass=1;pass<=3;pass++){
                if(pass>1){
                    if(m==S::Dry)break;
                    require(g.repeatBed()&&g.car.state.soil.touched,"Restage the bed");
                }
                auto first=g.car.hash();
                auto t=soil::demo::run(g,plan.kmh);
                row(out,material(m).name,pass,t,g);
                auto& l=g.car.state.soil;
                if(probe){
                    std::cout<<material(m).name<<" "<<pass<<" front "<<t.frontMM()<<" rear "<<t.rearMM()
                       <<" X "<<g.car.frame().p.x<<" t "<<t.finish-t.start<<" worst "<<t.load*.001<<" kN"
                       <<" offset "<<t.side<<" valid "<<l.valid(g.car.spec.road)<<" ctrl "<<t.power/max(1,t.on)
                       <<" rr "<<t.resist0/max(1,t.a)<<" "<<t.resist2/max(1,t.bands)<<" damage "<<g.car.damage()<<"\n";
                    continue;
                }
                require(g.loc==Location::Custom&&g.car.healthy()&&l.valid(g.car.spec.road)&&
                        g.car.frame().p.x>=b::begin+49.&&t.side<1.5&&t.load<34000.,"Bed passage");
                ++stages;
                if(m==S::Dry){
                    require(!l.touched&&!l.pressed&&!l.moved&&!g.repeatBed(),"Solid control");
                    break;
                }
                require(l.touched==7&&l.moved&&l.deepest>0&&l.highest>0&&l.settledLitres()>previous,
                        "Independent trays and conserved signed volume");
                if(pass==1)require(t.rearMM()>t.frontMM()+2.&&t.frontMM()>=0.&&t.resist2/t.bands<t.resist0/t.a,
                                  "Front to rear feedback");
                previous=l.settledLitres();
                if(pass==2){
                    auto file=profile/"bed.pgr";
                    auto reload=std::make_unique<Recording>();
                    auto car=std::make_unique<Car>();
                    require(g.run.save(file)&&reload->load(file),"Save and reload soft ground");
                    reload->seek(*car,0);require(car->hash()==first,"Initial bed hash");
                    reload->seek(*car,reload->size());
                    require(car->state.soil==l&&car->hash()==g.car.hash(),"Final bed hash");
                    for(int i=12;i<reload->size();i+=491){
                        auto test=std::make_unique<Car>();
                        reload->seek(*car,i);g.run.seek(*test,i);
                        require(car->hash()==test->hash(),"Mid-drive compaction");matched++;
                    }
                }
            }
            g.reset();
            require(!g.car.state.soil.touched&&!g.car.state.soil.deepest&&!g.car.state.soil.pressed,
                    "Normal reset must refill all trays");
        }
        if(!probe){
            out<<"\n"<<stages<<" complete crossings. Reloaded three second passes on previously formed ruts and matched "
               <<matched<<" intermediate car and terrain hashes, plus the six endpoints. Ordinary restart refilled the trays.\n";
        }
        if(!probe){softtest::replayCheck(out,g,profile);softtest::edgeCheck(out);}
        materialTests(out);
        fs::remove_all(profile);
        if(!out)throw std::runtime_error("Report unavailable");
        std::cout<<"Soft lane checks complete\n";
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
