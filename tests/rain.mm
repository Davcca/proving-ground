#include "gamepad.hpp"
#include "pilot.hpp"
#include "variation.hpp"
#include "weather.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/rain";
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Weather controls and brake test\n\n";
            auto require=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<".\n";out.flush();
            };
            int width=argc>2?atoi(argv[2]):1440,height=argc>3?atoi(argv[3]):810;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Gamepad pad;PadState input;
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
            int frames=0;
            auto capture=[&](std::string name){
                auto hash=g.shown().hash();
                Frame f=p.frame(double(width)/height);
                p.present(render,width,height);
                render.capture(g,f,width,height).png(dir/(name+".png"));
                if(g.shown().hash()!=hash)throw std::runtime_error("Render changed physics");
                ++frames;
            };
            p.gamepad=true;pad.apply(p,input);
            auto& e=p.experiment;
            p.launch(Mode::Free,Location::Bump,true);
            for(int i=0;i<320;i++)g.tick({});
            auto baseline=g.car.hash();
            press(B::Options);
            for(int i=0;i<5;i++)press(B::Up);
            require(p.waterRow()&&p.cursor==8,"Five rows up select Weather");
            capture("clear");
            press(B::Right);press(B::Right);
            require(g.setup.road.weather==Weather::Downpour&&g.car.spec.road.weather==Weather::Downpour&&
                    g.car.hash()!=baseline,"Downpour is live before leaving Setup");
            baseline=g.car.hash();
            capture("downpour");
            press(B::X);
            require(e.ready()&&e.tab==6&&e.sample&&e.source.fresh&&
                e.request.factor==variation::Conditions&&e.request.value==0.,"Weather compares against Clear");
            auto result=e.job->result;
            out<<"  - Downpour "<<result.a.stop<<" m. Clear "<<result.b.stop<<" m.\n";
            require(result.a.stop>55.&&result.b.stop<45.&&result.b.stop>32.&&
                    result.a.waterLoss>15.&&result.b.waterLoss==0.,"Puddles change simulated stopping distance and grip");
            capture("compare");
            press(B::A);
            require(e.watching()&&p.plot.group==telemetry::Hydro&&e.split,"Paired replay opens on peak loss difference");
            capture("loss");
            press(B::B);
            for(int step=0;step<4;++step)press(B::Right);
            press(B::A);
            require(e.ready()&&e.sample->size()==24000&&e.request.value==4.&&
                    abs(e.job->result.a.stop-result.a.stop)<.0001&&e.job->result.b.stop>230.,
                    "Changing the second road to ice extends both braking tapes without changing the original stop");
            out<<"  - Ice "<<e.job->result.b.stop<<" m with "<<e.sample->size()<<" steps for both cars.\n";
            capture("frozen");
            press(B::B);
            require(p.screen==Screen::Settings&&p.cursor==8&&g.car.hash()==baseline&&g.run.size()==320,
                    "Closing both viewers preserves the ongoing drive and focus");
            press(B::Down);
            for(int i=0;i<11;++i)press(B::Left);
            require(p.cursor==9&&g.setup.load.worn==55,"Dial sets 1.6 mm tread");
            capture("shallow");
            p.tap(K::Space);
            require(e.ready()&&e.request.factor==variation::TreadDepth&&e.request.value==7.1,
                    "Space compares the selected tires against fresh rubber");
            result=e.job->result;
            out<<"  - Worn "<<result.a.stop<<" m. Fresh "<<result.b.stop<<" m.\n";
            require(result.a.stop>result.b.stop+15.&&result.a.waterLoss>60.&&result.b.waterLoss<40.&&
                    result.a.waterSplit>12.,"Worn tires lose more grip in deep patches");
            capture("worn");
            p.tap(K::Accept);
            p.plot.distance=.54;
            capture("pair");
            p.tap(K::PaintMinus);
            require(p.plot.group==telemetry::Film&&p.plot.wheelSelected(),"Wheel focus follows the water film");
            capture("film");
            p.tap(K::PaintPlus);p.tap(K::PaintPlus);
            require(p.plot.group==telemetry::Tread&&p.plot.wheelSelected(),"Tread-depth channels are wheel measurements");
            capture("depth");
            p.tap(K::Back);p.tap(K::Back);
            require(p.screen==Screen::Settings&&p.cursor==9&&p.origin==Screen::Drive,"Return to the same settings row");
            press(B::B);
            require(p.screen==Screen::Drive&&g.car.spec.load.worn==55&&g.run.verify()==-1&&g.run.size()==320&&
                    abs(g.car.state.wheels[0].tire.band[1].depth-.0016)<1.e-10,"New depth and weather on the same recorded drive");
            baseline=g.car.hash();
            auto saved=std::make_unique<Pilot>(profile);
            require(saved->game.setup.road.weather==Weather::Downpour&&saved->game.setup.load.worn==55,
                    "Profile survives a cold start");
            auto file=profile/"driver.cfg";
            std::ifstream in(file);std::string txt((std::istreambuf_iterator<char>(in)),{});
            auto k=txt.rfind("2 55\n");
            require(k!=std::string::npos,"Separate weather and wear record");
            for(auto bad:{"","2 -1\n","9 0\n","-1 35\n","4 255\n","x 64\n"}){
                std::ofstream(file)<<txt.substr(0,k)<<bad;
                auto fresh=std::make_unique<Pilot>(profile);
                if(fresh->game.setup.load.worn||fresh->game.setup.road.weather!=Weather::Clear||
                   fresh->config.video!=p.config.video||fresh->config.tactile.crisp!=p.config.tactile.crisp)
                    throw std::runtime_error("Old or corrupt profile changed controls");
            }
            p.savePreferences();
            input.lookX=1.;pad.apply(p,input);
            p.tap(K::Map);
            p.chooseStation(1);
            pad.apply(p,input);
            require(p.screen==Screen::Stations&&p.stationWeather==Weather::Downpour,"Entering mid-look does not change weather");
            input.lookX=0;pad.apply(p,input);input.lookX=1.;
            for(int i=0;i<24;i++)pad.apply(p,input);
            require(p.stationWeather==Weather::Snow&&g.setup.road.weather==Weather::Downpour,
                    "One right-stick flick makes one pending weather change");
            capture("map");
            input.lookX=0;press(B::B);
            require(g.car.hash()==baseline&&g.setup.road.weather==Weather::Downpour,"Cancel discards weather edits");
            p.tap(K::Map);p.chooseStation(1);
            p.tap(K::W);p.tap(K::W);
            p.usingPad=p.padGuide=false;
            capture("fog-map");
            p.tap(K::S);p.tap(K::Accept);
            require(g.car.spec.road.weather==Weather::Snow&&g.car.spec.load.worn==55,
                    "Launching applies the weather and tread settings");
            for(int i=0;i<170;i++)g.tick({});
            require(g.car.state.wheels[0].material==Surface::Snow,"Selected weather reaches the solver");
            capture("drove");
            press(B::Options);
            p.cursor=8;
            p.asynchronous=true;
            press(B::X);press(B::B);
            if(e.job){e.job->finished.wait();e.update(p);}
            require(p.screen==Screen::Settings&&p.cursor==8&&!e.job,"Asynchronous cancellation restores setup");
            out<<"\n"<<frames<<" Metal frames at "<<width<<" × "<<height<<".\n";
            std::cout<<"Weather menu passed\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
