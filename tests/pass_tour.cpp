#include "pass_driver.hpp"
#include "weather.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
double hot(const State& a){
    double t=a.wheels[0].brake.rotor;
    for(auto& wheel:a.wheels)t=max(t,wheel.brake.rotor);
    return t;
}
}
int main(int argc,char** argv){
    try{
        if(argc<4)throw std::runtime_error("pass-tour directory 0=up/1=down weather [initial SOC] [limit m/s] [lat m/s2] [braking m/s2] [tire set] [air C] [wear in tenths] [limit]");
        fs::path dir=argv[1];fs::create_directories(dir);
        bool down=std::stoi(argv[2]);
        auto sky=Weather(std::stoi(argv[3]));
        require(sky<Weather::Count,"Unknown weather");
        auto pace=alpine::test::roadPace(sky);
        bool iceLimit=sky==Weather::Frost&&(argc==4||(argc==12&&std::string_view(argv[11])=="limit"));
        auto game=std::make_unique<Game>();Game& g=*game;auto& c=g.car;
        double soc=argc>4?std::stod(argv[4]):.65;
        g.setup.initialSOC=soc;g.setup.road.weather=sky;
        if(argc>5)pace.limit=std::stod(argv[5]);
        if(argc>6)pace.lateral=std::stod(argv[6]);
        if(argc>7)pace.braking=std::stod(argv[7]);
        if(argc>8){
            int tires=std::stoi(argv[8]);
            require(tires>=0&&tires<TireSet::count*TireSet::count,"Unknown tire set");
            g.setup.load.tires=TireSet::at(tires);
        }
        if(argc>9){
            double t=std::stod(argv[9]);
            require(t>=-20.&&t<=45.,"Invalid air temperature");
            g.setup.road.air=g.setup.road.pavement=t;
        }
        if(argc>10){
            int wear=std::stoi(argv[10]);
            require(wear>=0&&wear<=65,"Invalid tread");
            g.setup.load.worn=uint8_t(wear);
        }
        constexpr double dt=spec::tick;
        auto& road=alpine::pass();
        g.restart(Mode::Free,down?Location::Summit:Location::NorthPass);
        auto initial=c.frame().p;
        double start=-1.,end=-1.,worst=0.,peak=hot(c.state),dc=0.,in=0.,out=0.,heat=0.,fast=0.,slow=100.,meters=0.,maxError=0.;
        double previous=down?road.length():34.;
        int wheelLift=0;
        auto epoch=std::chrono::steady_clock::now();
        auto elapsed=[&]{return std::chrono::duration<double>(std::chrono::steady_clock::now()-epoch).count();};
        std::ofstream log(dir/"motion.csv");
        log<<"seconds,s,elevation,grade,across,speed,steer,power,brake,rotor,soc,dc_kw,charge_kwh,heat_kwh\n";
        for(int tick=0;tick<600000;++tick){
            Driver input=alpine::test::controls(c,down,pace);
            g.tick(input);
            auto f=c.frame();auto& a=c.state;
            auto h=road.locate(f.p);
            auto v=c.speed();
            auto t=(tick+1)*dt;
            meters+=norm(a.v)*dt;
            maxError=max(maxError,abs(h.s-previous)-abs(v)*dt);
            bool lift=false;
            for(auto& wheel:a.wheels){
                heat+=wheel.brake.actual*abs(wheel.omega)*dt/3.6e6;
                if(wheel.load<1.)lift=true;
            }
            if(lift&&tick>250)++wheelLift;
            peak=max(peak,hot(a));
            dc=a.ev.dc*.001;
            in+=max(0.,-dc)*dt/3600.;out+=max(0.,dc)*dt/3600.;
            worst=max(worst,h.gap);fast=max(fast,v);
            if(start>0.)slow=min(slow,v);
            if(tick%250==0){
                auto slope=road.read(f.p,f.r.a).grade;
                log<<t<<","<<h.s<<","<<f.p.z<<","<<slope<<","<<h.d<<","<<v*3.6<<","<<input.steer<<","<<input.power<<","<<input.brake<<","<<hot(a)<<","<<a.ev.soc<<","<<dc<<","<<in<<","<<heat<<"\n";
            }
            if(tick%25000==0)std::cerr<<t<<"s | "<<h.s<<" m | "<<v*3.6<<" km/h | "<<peak<<"°C | "<<elapsed()<<"s\n";
            // On a frozen failure use the same end event and tick as the
            // live sector timer. At high speed a separate 5 m cutoff can
            // precede the contact or road boundary by several metres.
            bool failed=iceLimit&&start>0.?g.summit.active()&&!g.summit.running():
                h.gap>5.||c.damage()>.001||(v<.05&&tick>1800);
            if(failed||!c.healthy()){
                if(iceLimit&&c.healthy()&&tick>1800&&h.gap<8.&&start>0.){
                    double first=down?road.topLine():alpine::lowLine;
                    auto distance=(h.s-first)*(down?-1.:1.);
                    require(distance>150.&&distance<2200.,"Expected the icy grade to limit this driver");
                    auto& race=g.summit;
                    require(race.active()&&!race.running()&&!race.finished()&&race.farthest&&
                            abs(race.furthest-distance)<3.,"Ice progress was lost");
                    const char* cause=alpine::reason(race.result);
                    std::ofstream out(dir/"result.md");
                    out<<std::fixed<<std::setprecision(2)<<"| "<<(down?"Down":"Up")<<" | "<<cause<<" | "
                       <<race.furthest<<" | "<<h.s<<" | "<<f.p.z<<" | "<<road.read(f.p,f.r.a).grade*100.<<"% | "
                       <<v*3.6<<" | "<<t-start<<" |\n";
                    out.close();require(bool(out),"No ice report");
                    auto replay=std::make_unique<Car>(g.car.spec);
                    g.run.seek(*replay,g.run.size());
                    require(replay->hash()==c.hash()&&g.run.save(dir/"ice.pgr"),"No ice replay");
                    return 0;
                }
                std::cerr<<"tick "<<tick<<" s "<<h.s<<" gap "<<h.gap<<" damage "<<c.damage()<<" healthy "<<c.healthy()<<" v "<<v<<" p "<<f.p.x<<" "<<f.p.y<<","<<f.p.z<<"\n";
                throw std::runtime_error("Could not maintain the requested pace");
            }
            auto crossing=[&](double s){
                return down?h.s<=s:h.s>=s;
            };
            auto at=[&](double s){
                return (tick+(s-previous)/(h.s-previous))*dt;
            };
            auto first=down?road.topLine():alpine::lowLine;
            auto last=down?alpine::lowLine:road.topLine();
            if(start<0.&&crossing(first))start=at(first);
            if(crossing(last)){end=at(last);break;}
            previous=h.s;
        }
        require(!iceLimit,"Reference pace unexpectedly cleared the ice");
        require(start>0.&&end>start,"No finish");
        auto& trip=g.summit;
        require(trip.finished()&&trip.fastest&&trip.efficient&&trip.cleared==alpine::sectors,"Missing sector record");
        require(abs(end-start-trip.seconds)<1.e-6&&trip.card.valid(),"Start or finish time mismatch");
        auto& record=g.mountains.best[alpine::board(sky,down)];
        require(record.valid(alpine::board(sky,down))&&record.fast==trip.card,"No matching card");
        require(g.mountains.save(dir),"Could not write logs");
        require(g.tarmac.personal.save(dir,record,false,alpine::board(sky,down)),"Missing recorded line");
        alpine::Log book;
        require(book.load(dir)&&book.best==g.mountains.best,"Could not restore sector data");
        std::ofstream splits(dir/"splits.csv");
        splits<<"sector,elapsed,battery_kwh,adjusted_kwh,disc_c,exit_kmh\n";
        for(int i=0;i<alpine::sectors;++i){
            auto& g=trip.card.gates[i];
            splits<<alpine::section(i,down)<<','<<g.seconds<<','<<g.charge<<','<<g.adjusted<<','<<g.hot<<','<<g.kmh<<"\n";
        }
        splits.close();require(bool(splits),"No split report");
        require(worst<2.1&&maxError<.01,"Large path error");
        require((c.frame().p.z-initial.z)*(down?-1.:1.)>500.,"Did not change elevation");
        require(c.healthy()&&c.damage()<.001,"Damaged car");
        require(meters>8550.&&meters<9100.,"Distance");
        if(sky==Weather::Clear&&down&&pace.limit==20.){
            if(soc>.99)require(peak>85.&&c.state.ev.soc<soc,"No friction replacement at full charge");
            else if(soc==.65)require(peak<35.&&c.state.ev.soc>soc+.011,"Slow descent did not regenerate");
        }
        auto hash=c.hash();
        auto check=std::make_unique<Car>(g.car.spec);
        for(double f:{.003,.245,.512,.878,1.}){
            g.run.seek(*check,int(g.run.size()*f));
            require(check->healthy()&&road.locate(check->frame().p).near(2.1),"Playback left road");
        }
        require(check->hash()==hash,"Replay hash changed");
        require(g.run.save(dir/"tour.pgr"),"Save failed");
        std::ofstream file(dir/"result.md");
        file<<std::fixed<<std::setprecision(3);
        file<<"| "<<(down?"Down":"Up")<<" | "<<weather::name(sky)<<" | "<<pace.limit*3.6<<" | "
            <<soc*100.<<" | "<<c.state.ev.soc*100.<<" | "<<end-start<<" | "<<worst<<" | "<<slow*3.6<<" | "<<fast*3.6
            <<" | "<<peak<<" | "<<in<<" | "<<out<<" | "<<heat<<" | "<<wheelLift*dt<<" | "<<g.run.size()<<" | "<<hash<<" |\n";
        file.close();require(bool(file),"Report failed");
        std::cerr<<"Done "<<end-start<<"s / "<<meters<<"m / "<<worst<<"m / "<<peak<<"°C / "<<c.state.ev.soc<<" / wall "<<elapsed()<<"s\n";
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
