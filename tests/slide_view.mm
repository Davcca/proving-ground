#include "lane_driver.hpp"
#include "pilot.hpp"
#include "gamepad.hpp"
#include "draw.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace b=pg::builder;
using K=Key;
using B=PadKey;
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/slide-view";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Slide school on screen\n\n";
            auto check=[&](bool ok,const char* why){verify(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            fs::create_directories(profile);
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            auto capture=[&](std::string name,std::optional<Camera> point={},bool hide=false){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    p.previous=sample(g.shown());p.rig.cut=true;
                    auto f=p.frame(double(w)/h);if(point)f.camera=*point;
                    if(hide)f.hideCar=true;
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(!name.empty())pixels.png(dir/(name+".png"));
                    verify(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        verify(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Mouse target outside view");
                    return pixels;
                }
            };
            auto& e=p.editor;
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            auto& school=p.school;
            using School=SlideSchool;
            using S=Screen;
            auto click=[&](K key){
                for(auto& hit:p.hits)if(hit.kind==Click::KeyAction&&hit.index==int(key)){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(key)));
            };
            auto flick=[&]{input.lookY=-.98;pad.apply(p,input);input={};pad.apply(p,input);};
            auto at=[&](int bay){
                V spot{b::begin+b::length*bay+14.5,b::center,0.};
                Camera cam{spot+Z*8.,spot,X,60.};cam.view=5;
                return cam;
            };
            auto drive=[&](int n,bool coast=false){
                for(int i=0;i<n&&p.screen==S::Drive;++i){
                    Driver u{};
                    if(!coast){
                        u=b::demo::controls(g,slide::lessons[school.index].recipe);
                        u.power=u.brake=0.;
                    }
                    p.step(u);
                }
            };
            press(B::Left);press(B::Right);press(B::Down);press(B::Down);press(B::Right);
            auto scratch=e.draft;
            auto setup=g.setup;
            auto flags=g.flags;
            capture("build");
            press(B::R3);
            auto edits=p.stationChanges;
            flick();
            check(p.screen==S::School&&school.phase==School::Preview,"Right stick down opens the lesson list");
            capture("start");
            press(B::Down);capture("ice");
            press(B::B);
            check(p.building()&&p.stationChanges==edits&&g.flags==flags&&e.draft==scratch,"Cancel preserves the draft and pending changes");
            press(B::R3);p.tap(K::Reverse);
            check(p.screen==S::School&&!school.assists,"Keyboard opens school with the pending toggle removed");
            capture("pick");click(K::Three);
            check(school.index==2,"Click selects both plates");
            capture("two");
            for(int i=0;i<2;++i){
                // Same camera, tick, controls, and scene with the signed
                // direction bit on either side. Rendering must not leak it.
                std::vector<uint8_t> masked,unmasked;
                int changed=0;
                for(int mask:{1,1^(1<<i)}){
                    school.start(p,2,mask);
                    drive(i?2980:550);
                    check(p.screen==S::Drive&&school.run.started==i,"Approach stays undecided in the picture");
                    auto before=g.car.hash();
                    auto camera=at(i?4:0);
                    auto pixels=capture(i?"second-covered":"covered",camera,true);
                    auto f=p.frame(double(w)/h);f.camera=camera;f.hideCar=true;f.concealPlates=false;
                    auto shown=render.capture(g,f,w,h);
                    verify(g.car.hash()==before,"A different lens changed the car");
                    if(mask==1){
                        masked=std::move(pixels.bytes);unmasked=std::move(shown.bytes);
                    }else{
                        check(pixels.bytes==masked,"Opposite kicks have identical paint and HUD before contact");
                        for(size_t j=0;j<unmasked.size();++j)changed+=unmasked[j]!=shown.bytes[j];
                    }
                }
                check(changed>200,"Unmasked paint actually changes direction");
            }
            school.launch(p,0);
            drive(950);
            capture("incoming");
            press(B::Menu);
            check(p.screen==S::Pause&&school.racing(),"Pause retains the live attempt");
            press(B::B);
            check(p.screen==S::Drive&&school.racing(),"Return from pause");
            press(B::Y);
            check(school.racing()&&!school.run.ticks&&g.run.size()==0,"Reset starts a fresh, unknown movement");
            drive(17000,true);
            check(p.screen==S::School&&school.phase==School::Result&&!school.run.score.value&&!school.series.next,"Hands off cannot earn a result");
            capture("miss");
            press(B::B);press(B::Y);
            check(p.screen==S::Drive&&school.index==0&&school.racing(),"Y starts a set");
            for(int i=0;i<slide::count;++i){
                if(i)press(B::A);
                drive(1500);
                if(!i)capture("skid");
                drive(15500);
                check(p.screen==S::School&&school.phase==School::Result&&school.index==i&&
                      school.run.score.value==slide::Score::Quick&&school.series.next==i+1,"Clean steering advances the set");
                capture("done-"+std::to_string(i));
                auto score=school.run;
                auto hash=g.car.hash();
                if(i==2){press(B::Right);check(school.focus==1,"Select second kick");capture("second");}
                press(B::X);
                check(p.screen==S::Replay&&g.reviewing&&g.playing&&g.playback==.5&&
                      std::abs(g.playHead*spec::tick-score.moves[school.focus].impact+.48)<.00101,"Replay opens before the selected contact");
                for(int j=0;j<361;++j)p.step({});
                capture("watch-"+std::to_string(i));
                press(B::B);
                check(p.screen==S::School&&school.phase==School::Result&&!g.reviewing&&
                      hash==g.car.hash()&&school.run==score,"Leaving review restores the card and the same car");
            }
            slide::Log again;
            check(school.complete&&school.bestSet&&school.saved&&again.load(profile)&&
                  again.best==school.log.best&&again.best[slide::set].value==slide::Score::Quick,
                  "Three qualifying runs persist separately and as a set");
            press(B::B);
            capture("records");
            press(B::B);
            check(p.building()&&e.draft==scratch&&e.recent.n==0&&g.setup==setup&&g.flags==flags&&
                  !fs::exists(profile/"lanes-v1.txt"),"Grades never replace a course, settings, or lane history");
            capture("restored");
            click(K::Reverse);p.tap(K::Accept);
            drive(980);p.tap(K::Map);
            check(p.building()&&!school.racing(),"Opening the map releases the timed attempt");
            out<<"\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
