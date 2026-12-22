#include "gamepad.hpp"
#include "pilot.hpp"
#include "variation.hpp"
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
            fs::path dir=argc>1?argv[1]:"runs/stand";
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Suspension bench\n\n";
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
                if(p.testStand&&(!f.preview||f.preview.get()==&g||f.standWheel!=p.testStand->corner))
                    throw std::runtime_error("Wrong preview target");
                p.present(render,width,height);
                render.capture(g,f,width,height).png(dir/(name+".png"));
                if(g.shown().hash()!=hash)throw std::runtime_error("Render changed physics");
                ++frames;
            };
            p.gamepad=true;pad.apply(p,input);
            p.launch(Mode::Free,Location::Bump,true);
            for(int i=0;i<320;i++)g.tick({});
            auto hub=g.car.hub(2);
            press(B::Options);
            require(p.screen==Screen::Settings&&!p.page&&p.rowCount()==13,"Thirteen car settings accessible from the driver's seat");
            capture("setup");
            press(B::Up);press(B::Up);
            require(p.kitRow()&&p.cursor==11,"Two steps up select the suspension");
            capture("road");
            press(B::X);
            require(p.testStand&&p.testStand->corner==2,"X opens an isolated rear suspension assembly");
            capture("static");
            for(int i=0;i<20;i++)press(B::Right);
            capture("bump");
            auto& car=p.testStand->preview->car;
            auto& rear=car.state.wheels[2];
            require(abs(rear.q-.1)<1.e-9&&rear.angle>4*deg&&rear.spring>11000,"Road rear toes out under 100 mm one-wheel compression");
            press(B::RB);press(B::RB);
            capture("raised");
            require(rear.kit.type==Package::Raised&&abs(rear.angle)<.3*deg&&rear.stop>10000,
                    "Raised reduces toe change and engages the progressive stop");
            press(B::Up);press(B::A);
            capture("tire");
            require(p.testStand->tire&&!p.testStand->corner&&rear.q==0.,"Front cutaway includes the real tire and centers the rear");
            input.x=-1.;pad.apply(p,input);
            capture("lock");
            require(car.state.rack.travel==spec::rackLimit&&car.state.wheels[0].angle>32.*deg,
                    "Full left reaches the physical rack limit even at 100 mm front compression");
            input.x=1.;pad.apply(p,input);capture("opposite");
            require(car.state.rack.travel==-spec::rackLimit&&car.state.wheels[0].angle< -23.*deg,"Full right reaches the other stop");
            input.x=0.;pad.apply(p,input);
            input.lookX=1.;p.dt=.045;
            for(int i=0;i<19;++i)pad.apply(p,input);
            input.lookX=0.;pad.apply(p,input);
            for(int i=0;i<65;i++)press(B::Left);
            capture("droop");
            require(car.state.wheels[0].stop<0&&p.testStand->travel==-100,"Right stick orbit and rebound limit");
            input.power=.91;pad.apply(p,input);
            require(p.testStand->travel==100,"Right trigger applies proportional compression");
            input.power=0.;input.brake=.753;pad.apply(p,input);
            require(p.testStand->travel==-75,"Left trigger applies proportional droop");
            input.brake=0.;pad.apply(p,input);
            require(!p.testStand->travel,"Releasing triggers returns to neutral");
            p.mouse(p.scrubX+1,p.height*.5+47,1);p.drag(p.scrubX+p.scrubW,p.height*.5+47,2,2);
            require(p.scrub&&p.testStand->travel==110,"Dragging the toe curve reaches the same upper limit");
            p.scrub=false;
            press(B::Y);press(B::B);
            require(!p.testStand&&p.kitRow(),"B returns to highlighted row");
            press(B::Down);press(B::Right);press(B::Right);
            capture("trim");
            press(B::B);
            const auto kit=Suspension{Package::Raised,10};
            require(g.car.state.wheels[2].kit==kit&&norm(hub-g.car.hub(2))<1.e-9&&
                    g.run.size()==320&&g.run.verify()==-1,"Kit fits immediately without displacing the hub or losing the drive");
            require(std::make_unique<Pilot>(profile)->game.setup.load.kit==kit,"Profile restores Raised with ten extra millimeters");
            auto file=profile/"driver.cfg";
            std::ifstream in(file);std::string txt((std::istreambuf_iterator<char>(in)),{});
            auto k=txt.rfind("2 10\n");
            require(k!=std::string::npos,"Kit stored after the driver settings");
            for(auto bad:{"","2 19\n","4 0\n","512 256\n","2 -25\n"}){
                std::ofstream(file)<<txt.substr(0,k)<<bad;
                auto fresh=std::make_unique<Pilot>(profile);
                if(fresh->game.setup.load.kit!=Suspension{}||fresh->config.video!=p.config.video||
                    fresh->config.tactile.crisp!=p.config.tactile.crisp)throw std::runtime_error("Old or corrupt profile changed controls");
            }
            p.savePreferences();
            p.launch(Mode::Free,Location::Flight,true);
            require(g.car.state.wheels[2].kit==kit,"Next start installs the new kit");
            for(int i=0;i<3600;i++)g.tick({});
            p.tap(K::Options);p.tap(K::Up);p.tap(K::Space);
            require(p.testStand!=nullptr,"Space opens the rig from the trim row");
            p.tap(K::Telemetry);p.tap(K::Accept);p.tap(K::Down);
            capture("keys");
            require(p.testStand->tire&&!p.testStand->corner&&g.setup.load.kit.type==Package::Road,
                    "Keyboard cycles kits, axles and tire visibility");
            p.tap(K::Back);p.tap(K::Back);
            p.tap(K::Replay);p.tap(K::W);
            p.experiment.select(int(variation::Hardware));
            capture("paired");
            require(p.screen==Screen::Repeat&&p.experiment.source.original(variation::Hardware)==2.,
                    "The experiment uses the recorded kit even after the profile changes");
            p.asynchronous=false;
            p.tap(K::Accept);
            require(p.experiment.ready()&&p.experiment.job->result.focus.group==telemetry::Heading,
                    "Suspension comparisons find the greatest change in wheel heading");
            capture("change");
            p.tap(K::Accept);p.scroll(40.);
            require(p.paired()&&p.plot.wheelSelected()&&p.plot.group==telemetry::Heading,
                    "Paired viewer follows the same wheel on both cars");
            capture("heading");
            p.tap(K::PaintPlus);
            require(p.plot.group==telemetry::Camber,"Camber is adjacent to wheel heading");
            capture("camber");
            out<<"\n"<<frames<<" Metal frames at "<<width<<" × "<<height<<".\n";
            std::cout<<"Suspension bench passed\n";
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}

