#include "gamepad.hpp"
#include "pilot.hpp"
#include "valley.hpp"
#include "timber_driver.hpp"
#include "rival_driver.hpp"
#include "pass_map.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
using S=Screen;
using B=PadKey;
using K=Key;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/rival-view";
            fs::path profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Racing a personal best\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            int frames=0;
            auto capture=[&](std::string name){
                @autoreleasepool{
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    auto image=renderer.capture(g,f,w,h);
                    if(!name.empty())image.png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                "Action outside screen");
                    ++frames;
                }
            };
            Camera cam;cam.position={-5.,0.,2.};
            check(rivalOpacity(cam,{},{{-3.,0.,0.}})==0.&&rivalOpacity(cam,{},{{-8.,0.,0.}})==0.&&
                  rivalOpacity(cam,{},{{4.,0.,0.}})>.99&&rivalOpacity(cam,{},{{1.,2.47,0.}})>.99,
                  "A trailing ghost clears the chase camera and stays visible alongside");
            cam.position={6.,0.,2.};
            check(rivalOpacity(cam,{},{{-4.5,0.,0.}})>.99&&rivalOpacity(cam,{},{{4.5,0.,0.}})==0.,
                  "Looking back reverses the fade");
            p.tick(1./60.);capture("title");
            p.tap(K::Zero);p.tap(K::Zero);p.tap(K::Accept);
            require(p.screen==S::Drive&&g.loc==Location::Timber,"Drive at Timber Run");
            namespace a=pg::alpine;
            auto& car=g.car;
            auto show=[&](std::string name){
                p.noticeLeft=0.;p.resetFrame();capture(name);
            };
            a::test::Survey stage{g,true,false};
            stage.complete(23.6);
            check(g.gravel.finished()&&g.dirt.stored,"Capture an entire timed line");
            show("finish");
            stage.reset();
            for(int i=0;i<6800;i++){
                double m=-.029+22.72*spec::tick*i;
                stage.advance(m,22.72);
                if(i==2820)show("climb");
                if(i==5650)show("brake");
            }
            check(g.ghostOn&&g.reference()&&g.mountainGhost()->lamps,"Stop lamps follow the other driver's lift");
            show("regen");
            auto hash=car.hash();
            p.tap(K::Ghost);
            check(!g.ghostOn&&!g.reference()&&g.gravel.running(),"Hide the car with the clock still running");
            show("off");
            Gamepad pad;PadState state;
            auto press=[&](B key){
                state[key]=true;
                pad.apply(p,state);state[key]=false;pad.apply(p,state);
            };
            p.gamepad=true;pad.apply(p,state);
            press(B::Options);
            require(p.screen==S::Settings&&p.page==0,"Start on Car");
            for(int i=0;i<4;i++)press(B::RB);
            for(int i=0;i<4;i++)press(B::Up);
            check(p.page==4&&p.cursor==6&&p.setting(6).second=="Off","Four right bumpers then four up select Personal ghost");
            press(B::Right);capture("setting");press(B::B);
            check(p.screen==S::Drive&&g.ghostOn&&g.reference()&&car.hash()==hash,"Show the best again at the same instant");
            p.config.view=1;show("seat");
            p.hideHUD=true;show("hidden");
            p.config.view=0;p.hideHUD=false;
            if(argc>4){
                // Optional visual comparison with an actual recorded drive.
                fs::path home=argv[4];
                a::Log book;
                require(book.load(home,true)&&book.best[0].fast.elapsed(),"Real reference missing");
                a::Line line;
                require(line.load(home,book.best[0],true,0)&&line.save(profile,book.best[0],true,0),
                        "Copy the line to the temporary profile");
                g.forest=book;
                g.dirt={};
                g.setup.load.kit={Package::Raised,0};
                stage.reset();
                int shots=0;double next=1.;
                int ahead=0;
                for(int i=0;i<15500;i++){
                    timber::test::Pace plan;
                    plan.limit=argc>5?std::atof(argv[5]):15.5;
                    auto u=timber::test::controls(car,false,plan);
                    p.step(u);
                    if(!g.gravel.running()||g.gravel.seconds<next)continue;
                    if(g.reference()&&car.frame().local(g.reference()->pose.p).x>4.)ahead++;
                    show("drive-"+std::to_string(++shots));
                    next+=2.;
                }
                check(g.opponent()&&shots>=10,"Chase an existing ghost using live steering and pedals");
                out<<"- The other car was more than four metres ahead in "<<ahead<<" of "<<shots<<" captures.\n";
            }else{
                a::test::Survey road{g,false,true,Weather::Rain};
                road.complete(36.8);
                road.reset();
                for(int i=0;i<3500;i++)road.advance(-.053+35.5*i*spec::tick,35.5);
                check(g.reference()&&g.summit.running()&&!g.gravel.running(),"Switch to a different direction, surface and weather");
                show("descent");
            }
            fs::remove_all(profile);
            out<<"\n"<<frames<<" frames at "<<w<<" × "<<h<<". PASS\n";
            if(!out)throw std::runtime_error("Report write");
        }catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
