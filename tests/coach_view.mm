#include "pilot.hpp"
#include "example_driver.hpp"
#include "apron_example.hpp"
#include "loop_example.hpp"
#include "devices.hpp"
#include <thread>
#include "gamepad.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/coach";
            fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Gold examples and synchronized comparisons\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto capture=[&](std::string title,int width=0,int height=0){
                @autoreleasepool{
                    int x=width?width:w,y=height?height:h;
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(x)/y);
                    p.present(render,x,y);
                    auto pixels=render.capture(g,f,x,y);
                    pixels.png(dir/(title+".png"));
                    require(hash==g.shown().hash(),"Drawing changed physics");
                    for(auto& hit:p.hits)
                        require(hit.area.x>=-.1&&hit.area.y>=-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Off-screen mouse target in "+title+" id "+std::to_string(hit.index));
                }
            };
            auto click=[&](Click what,int index){
                for(auto& hit:p.hits)if(hit.kind==what&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target "+std::to_string(int(what))+" id "+std::to_string(index));
            };
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B k){
                if(k==B::LT||k==B::RT){
                    double& pedal=k==B::RT?input.power:input.brake;
                    pedal=1.;pad.apply(p,input);pedal=0.;pad.apply(p,input);
                }else{input[k]=true;pad.apply(p,input);input[k]=false;pad.apply(p,input);}
            };
            auto& m=p.lesson;
            auto settle=[&](auto condition){
                auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(75);
                while(!condition()&&std::chrono::steady_clock::now()<limit){
                    p.tick(.0001);
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                require(condition(),"Timed out waiting for preview");
            };
            auto car=std::make_unique<Car>();
            auto arrived=[&]{return !m.seeking();};
            auto at=[&](int t){
                m.go(p,t);settle(arrived);
                m.source->seek(*car,t);
                require(m.example->shown().hash()==car->hash(),"Example at tick "+std::to_string(t));
                if(m.personal&&m.split){
                    g.run.seek(*car,m.pairedTick(t));
                    require(m.personal->shown().hash()==car->hash(),"Player at tick "+std::to_string(t));
                }
            };
            auto test=[&](int i){p.book=1+i/5;p.cursor=p.event=i%5;};
            p.tick(.016);p.enter(S::Events);
            p.book=0;check(m.event(p)<0,"Classic events have no medal demonstration");
            test(0);p.dayMenu(true);
            check(m.event(p)<0,"No example can overwrite an in-progress test day");
            p.dayMenu(false);
            for(int i=0;i<series::count;i++){
                test(i);
                require(m.event(p)==i,"Incorrect event mapping");
            }
            test(29);
            auto original=g.car.hash();auto flags=g.flags;
            p.asynchronous=true;p.gamepad=true;
            press(B::R3);
            check(p.screen==S::Coach&&m.id==29&&m.waiting(),"Right stick opens the highlighted demonstration");
            settle([&]{return bool(m.source);});
            check(!m.notes.complete()&&m.source->size()>=250,"The start of a long event plays before the driver finishes");
            p.tick(.016);capture("buffer");
            press(B::B);
            check(p.screen==S::Events&&p.cursor==4&&m.event(p)==29&&g.car.hash()==original,"Cancel restores the same event and player");
            test(0);p.usingPad=p.gamepad=false;capture("brief",1200,900);
            click(Click::KeyAction,int(K::Reverse));
            settle([&]{return m.notes.complete();});p.tap(K::Space);
            check(bool(m.source)&&!m.split&&!m.playing&&m.notes.id==0&&m.source->verify()==-1,"Gold is a valid, replayable stock drive");
            auto target=m.notes.finishHash;
            int brake=-1;
            for(auto& c:m.notes.cues)if(c.action==coach::Action::Brake){brake=c.tick;break;}
            check(brake>0,"Braking point comes from the example");
            at(brake);capture("brake");
            p.tap(K::FrameBack);settle(arrived);
            check(m.display==brake-1,"One step back is exactly 2 ms");
            p.tap(K::FrameNext);settle(arrived);
            check(m.display==brake,"One step forward restores the marker");
            p.tap(K::PaintMinus);settle(arrived);p.tap(K::PaintPlus);settle(arrived);
            check(m.display==brake,"Next and previous cue return to the same tick");
            p.tap(K::Down);p.tap(K::Down);
            auto slow=m.display;p.tap(K::Accept);
            for(int k=0;k<8;++k)p.tick(.02);
            p.tap(K::Accept);
            check(m.display==slow+20,"Quarter speed advances 20 ticks in 160 ms");
            p.tap(K::Camera);capture("cockpit");
            click(Click::KeyAction,int(K::Camera));capture("overhead");
            double x=p.scrubX,y=p.height-92;
            p.mouse(x+.2*p.scrubW,y,1);
            for(int i=1;i<=200;++i)p.drag(x+p.scrubW*double((i*37)%109)/109.,y,0,0);
            p.drag(x+p.scrubW*.75,y,1,1);p.release();settle(arrived);
            check(m.display==int(std::round(.75*m.end())),"Rapid mouse seeks settle on the last request");
            at(m.end());check(m.example->shown().hash()==target,"Last frame reproduces the gold car");
            p.tap(K::Back);
            check(g.journal.complete()==0&&g.flags==flags&&g.car.hash()==original&&g.run.size()==0,"No record, input flag or live drive changed");
            p.tap(K::Reverse);
            check(p.screen==S::Coach&&m.display==0&&m.notes.complete()&&m.notes.finishHash==target,"Reopening uses the completed example at the start");
            p.gamepad=true;press(B::Y);
            check(p.screen==S::Drive&&g.chasing()&&g.ghostOn&&g.best.empty()&&!g.progress.running,"Chase launches a staged, unscored start");
            check(p.showsLine()&&p.racingLine.count()>25&&!p.frame(1.7).arrows.empty(),"The verified chase draws gold markers at the staged start");
            capture("chase");
            p.tap(K::Options);p.setupPage(4);p.tap(K::Up);p.tap(K::Up);
            check(p.cursor==8&&p.config.goldGuide==2,"Gold guide has a row in View");
            capture("line-setting");
            p.tap(K::Left);p.tap(K::Back);
            check(p.showsLine()&&p.config.goldGuide==1,"Road only");
            {
                auto savedGuide=std::make_unique<Pilot>(profile);
                check(savedGuide->config.goldGuide==1,"The guide preference survives restart");
            }
            p.tap(K::Options);p.tap(K::Up);p.tap(K::Up);p.tap(K::Left);p.tap(K::Back);
            check(p.config.goldGuide==0&&p.frame(1.6).arrows.empty()&&g.ghostOn,"Hide only the driving line");
            p.tap(K::Options);p.tap(K::Up);p.tap(K::Up);p.tap(K::Left);p.tap(K::Back);
            check(p.config.goldGuide==2&&!p.frame(1.6).arrows.empty()&&!g.run.size(),"Return to line and pedals without starting");
            p.tap(K::Overlay);
            check(p.frame(1.6).arrows.empty(),"Hiding the HUD removes the guide");
            p.tap(K::Overlay);
            for(int j=0;j<3200&&!g.progress.result.ended;++j)p.step({0.,1.});
            bool visible=bool(g.reference());
            while(p.screen==S::Drive&&g.run.size()<39000)p.step({0.,1.});
            check(visible&&p.screen==S::Result&&!g.progress.result.valid&&!g.journal.complete(),"A missed braking point gives a real failure alongside a visible ghost");
            auto saved=g.car.hash();int count=g.run.size();capture("result");
            press(B::R3);p.tap(K::Space);
            check(p.screen==S::Coach&&m.split&&m.personal&&m.notes.complete(),"Compare opens both cars at tick zero");
            at(count*3/4);capture("compare");capture("narrow",1024,768);
            press(B::L3);settle(arrived);
            auto compareDistance=[&]{
                int k=m.personal->playHead;
                double from=m.example->attempt.distanceAt(m.display);
                auto& a=m.personal->attempt;
                double gap=abs(a.distanceAt(k)-from);
                return gap<=abs(a.distanceAt(k-1)-from)&&gap<=abs(a.distanceAt(k+1)-from)&&gap<.052;
            };
            check(m.byDistance()&&compareDistance()&&m.personal->playHead!=m.display,"Left stick compares at the nearest 2 ms sample of horizontal distance");
            at(brake);capture("distance");
            check(compareDistance(),"Braking point aligns with the other car on the road");
            press(B::A);for(int i=0;i<32;++i)p.tick(.016);press(B::A);settle(arrived);
            check(compareDistance()&&m.display>brake,"Playing by distance advances both cars to matched positions");
            p.tap(K::Tow);settle(arrived);
            check(!m.byDistance()&&m.personal->playHead==min(count,m.display),"Time alignment returns to the same example tick");
            press(B::X);capture("inside");press(B::X);capture("both");
            at(4);press(B::RB);settle(arrived);check(m.display>4,"Right bumper jumps to a decision");
            int here=m.display;
            input.power=.91;pad.apply(p,input);input.power=0.;pad.apply(p,input);settle(arrived);
            check(m.display==here+1,"Right trigger advances a single 2 ms frame");
            at(m.end());
            check(m.example->shown().hash()==target&&m.personal->shown().hash()==saved,"The shorter drive freezes at its own finish");
            press(B::R3);settle(arrived);
            check(!m.split&&m.end()==m.source->size(),"Gold-only view retains the source recording");
            press(B::B);
            check(p.screen==S::Result&&g.car.hash()==saved&&g.run.size()==count&&g.progress.result.ended,"Closing the comparison restores the failed attempt");
            p.tap(K::Reset);
            check(p.screen==S::Drive&&g.chasing()&&!g.run.size()&&g.best.empty(),"A reset keeps the gold reference and resets the player");
            series::example::Robot robot;
            bool ahead=false,braking=false,stopped=false;
            for(int j=0;j<30000&&p.screen==S::Drive;++j){
                p.step(robot.drive(g));
                if(j%25||p.screen!=S::Drive)continue;
                auto f=p.racingLine.sample(g);
                require(p.showsLine()&&f.valid&&f.gap<.15,"Wrong guide after a restart");
                if(!ahead&&f.toChange>20.&&f.toChange<40.&&f.next==gold::Pedal::Brake){
                    ahead=true;p.noticeLeft=0.;capture("lift-off");capture("line-narrow",1024,768);
                    p.config.view=1;capture("line-cockpit");p.config.view=0;
                }
                if(!braking&&f.here.foot()==gold::Pedal::Brake&&f.here.brake>.06&&g.car.speed()>4.){
                    braking=true;capture("braking");
                }
                if(f.here.brake>.51&&g.car.speed()<1.){
                    stopped=true;
                }
            }
            check(ahead&&braking&&stopped,"Brake guidance covers the approach, the moving car and the final hold");
            check(p.screen==S::Result&&g.progress.result.valid&&g.journal.entries[0].finishes==1&&g.car.hash()==target,"Only the physical player run sets the personal record");
            auto prior=g.journal.entries;
            capture("best");click(Click::KeyAction,int(K::Reverse));
            at(brake);capture("matching",1600,900);press(B::B);
            check(g.journal.entries==prior&&g.car.hash()==target,"Reviewing a valid result leaves the personal record intact");
            p.cursor=1;p.tap(K::Accept);
            check(g.mode==Mode::Trials&&g.attempt.selected==1&&!g.chasing(),"The next challenge drops the previous example");
            check(!p.showsLine()&&p.frame(1.6).arrows.empty(),"No markers carry into the next attempt");
            p.enter(S::Events);test(24);p.asynchronous=false;
            p.tap(K::Reverse);p.tap(K::Space);
            check(m.notes.complete()&&m.notes.id==24,"Pole demonstration uses the impact challenge");
            int contact=0;
            for(auto& c:m.notes.cues)if(c.action==coach::Action::Contact)contact=c.tick;
            check(contact>0,"First body contact is a replay marker");
            at(contact);at(contact+210);capture("pole");
            for(int i=0;i<4;i++)p.tap(K::Camera);
            capture("front");
            p.tap(K::Back);
            test(38);p.gamepad=p.usingPad=false;p.tap(K::Reverse);p.tap(K::Space);
            int air=0,land=0;
            for(auto& c:m.notes.cues){
                if(c.action==coach::Action::Air)air=c.tick;
                if(c.action==coach::Action::Land)land=c.tick;
            }
            check(m.notes.complete()&&air>0&&land>air,"The snow landing has takeoff and landing markers");
            at((land+air)/2);capture("flight");
            p.tap(K::Camera);p.tap(K::Camera);p.tap(K::Camera);capture("wheel");
            p.tap(K::Reset);
            check(g.chasing()&&g.journal.entries==prior&&g.attempt.selected==38,"Starting from an example awards no medal");
            // The score book must only respond to physics in the player's run.
            auto model=g.setup;
            auto parked=g.car.hash();
            p.gamepad=p.usingPad=true;
            p.enter(S::Stations);
            int offers=0;
            for(int i=0;i<stationCount;++i){
                p.chooseStation(i);
                int id=m.event(p);
                if(id<0)continue;
                require(coach::station(id)&&coach::exampleStart(id).loc==stations[i].loc,"Wrong station offered");
                ++offers;
            }
            check(offers==16,"Only the sixteen scored stations offer examples");
            p.chooseStation(stationIndex(Location::Kick));
            press(B::R3);press(B::L3);
            check(p.screen==S::Stations&&p.stationChanges==(Controls::NoTC|Controls::NoABS),"Both stick buttons still stage assist changes");
            p.tap(K::W);p.tap(K::D);press(B::RT);
            auto stagedWeather=p.stationWeather;
            capture("spot-brief",1200,900);
            p.asynchronous=true;
            auto flick=[&](double value){
                input.lookY=0.;pad.apply(p,input);
                input.lookY=value;pad.apply(p,input);
                input.lookY=0.;pad.apply(p,input);
            };
            flick(1.);
            check(p.screen==S::Coach&&m.view==5&&!m.split,"A vertical right stick flick opens the station action camera");
            auto waitFull=[&]{
                settle([&]{return m.notes.complete()||m.failed;});
                require(!m.failed&&m.notes.complete(),"Unverified station run");
                at(m.notes.sync);
            };
            waitFull();capture("strike");
            at(m.end());capture("goal");
            check(abs(m.notes.result.value-.12258)<.001&&m.notes.sync>0&&g.arcade.medals()==0,"Spot kick lands inside 13 cm without writing to the score book");
            press(B::B);
            check(p.screen==S::Stations&&p.shotAngle()==-1&&p.entrySpeed()==59&&p.stationWeather==stagedWeather,"Cancel retains the previous aim, speed and weather");
            capture("kick-brief");
            click(Click::KeyAction,int(K::Reverse));at(m.notes.sync);press(B::Y);
            check(p.screen==S::Stations&&p.shotAngle()==-12&&p.flying&&!p.entrySpeed()&&p.stationWeather==stagedWeather&&
                  p.stationChanges==(Controls::NoTC|Controls::NoABS)&&g.car.hash()==parked&&g.setup==model,
                  "Use this start transfers the three-degree aim and rolling entry only");
            press(B::R3);press(B::L3);p.tap(K::S);
            require(!p.applyStation(),"Pending station changes");
            press(B::LT);press(B::A);
            check(p.screen==S::Drive&&g.round.active()&&g.entryKmh==57&&g.launchAngle==-12,"The approach remains adjustable before the player launches");
            for(int k=0;k<20000&&!g.round.done();++k)p.step(apron::demo::controls(g));
            require(g.round.done()&&g.round.first>0,"Missed kick");
            for(int k=0;k<812;++k)p.step({});
            auto kick=g.car.hash();
            auto records=g.arcade.best;
            p.tap(K::Map);
            check(m.scoredStation(p)&&g.run.size()==g.round.ended+812,"The comparison ends at the recorded score even after driving on");
            capture("compare-brief",1280,960);
            flick(-1.);
            check(m.split&&m.syncAvailable()&&m.personalEnd==g.round.ended&&m.personalSync==g.round.first&&
                  m.personalSync>m.notes.sync,"A slower entry has a later strike and the correct finish");
            at(m.notes.sync);
            press(B::L3);settle(arrived);
            check(m.aligned&&!m.byDistance()&&m.personal->playHead==g.round.first&&m.display==m.notes.sync,"Left stick aligns both strikes at their exact ticks");
            capture("two-kicks");
            at(m.display+820);capture("two-balls",1200,900);
            at(m.end());
            check(m.personal->playHead==m.personalEnd&&m.example->playHead==m.source->size(),"Neither replay shows the unscored tail of the drive");
            at(0);
            press(B::R3);settle(arrived);
            check(!m.split&&!m.aligned&&m.personal->playHead==0,"Hiding the player reverts the clock to the unshifted time");
            press(B::B);press(B::B);
            check(p.screen==S::Drive&&g.car.hash()==kick&&g.arcade.best==records,"Closing returns to the original run and score");
            p.tap(K::Map);
            p.chooseStation(loopFirst+1);
            p.tap(K::Reverse);waitFull();
            capture("float");
            p.tap(K::Reset);
            check(p.screen==S::Stations&&p.entrySpeed()==131&&p.trialKit()&&p.trialKit()->height()==74&&g.setup==model,
                  "Weightless stages 131 km/h and the raised kit without changing the garage");
            for(int j=0;j<3;++j)press(B::RT);
            press(B::A);
            for(int k=0;k<13000&&!g.stunt.done();++k)p.step({});
            require(g.stunt.finished()&&g.stunt.firstCrown>0,"High loop attempt");
            p.tap(K::Back);p.tap(K::Map);p.tap(K::Reverse);
            require(m.split&&m.syncAvailable(),"No comparison from pause");
            at(m.notes.sync);
            p.tap(K::Tow);settle(arrived);
            check(m.offset()<0&&m.personal->playHead==g.stunt.firstCrown&&m.personal->shown().state.body.r.c.z<-.85,
                  "A quicker attempt aligns at the crown even when reached before the gold car");
            capture("crowns",1600,900);
            at(0);
            check(m.personal->playHead==0,"Earlier alignments never seek before the start");
            press(B::B);
            p.chooseStation(worksFirst+4);
            p.tap(K::Reverse);waitFull();
            capture("ramp");
            press(B::Y);
            check(p.screen==S::Stations&&p.entrySpeed()==82&&p.trialKit()&&p.trialKit()->height()==74,"Mind the gap transfers the gold approach");
            press(B::RT);press(B::RT);press(B::A);
            for(int k=0;k<8000&&!g.crossing.done();++k)p.step({});
            check(g.crossing.outcome==works::Outcome::Overload&&g.crossing.boarded>0&&g.machinery.medals()==0,
                  "The 84 km/h player landing exceeds 30 kN and earns no medal");
            p.tap(K::Map);p.tap(K::Reverse);
            at(m.notes.sync);press(B::L3);settle(arrived);
            check(m.aligned&&m.personal->playHead==g.crossing.boarded,"The two decks align at first measurable load");
            at(m.personalEnd-m.offset());capture("overload");
            press(B::B);
            p.chooseStation(loopFirst+3);
            p.tap(K::Reverse);waitFull();press(B::Y);press(B::A);
            require(g.stunt.active()&&!g.flying,"Standing start");
            for(int k=0;k<357;++k)p.step({});
            loop::demo::DriverAI driver;
            for(int k=0;k<25000&&!g.stunt.done();++k)p.step(driver.drive(g));
            require(g.stunt.finished()&&g.run.size()==g.stunt.ended+357,"Standing delay");
            p.tap(K::Map);p.tap(K::Reverse);
            at(m.notes.sync);press(B::L3);settle(arrived);
            check(m.personalSync==g.stunt.firstCrown+357&&m.personalEnd==g.stunt.ended+357,
                  "A standing start keeps every pre-launch tick when matching a scored run");
            check(g.setup==model&&g.arcade.best==records&&g.machinery.medals()==0&&g.journal.entries==prior,
                  "Repeated examples leave player settings and previous records intact");
            p.tap(K::Back);
            g.setup={};g.flags=Controls::Raw;p.asynchronous=false;
            using E=series::Event;
            for(auto id:{E::Weave,E::Park,E::Snow,E::Table}){
                p.enter(S::Events);test(int(id));p.tap(K::Reverse);
                require(m.notes.complete()&&m.notes.id==int(id),"Challenge guide could not open");
                p.tap(K::Reset);
                require(p.showsLine()&&p.racingLine.id()==int(id),"Wrong active guide");
                series::example::Robot learner;
                bool pictured=false;
                int reverse=0;
                for(int j=0;j<32000&&p.screen==S::Drive&&!pictured;++j){
                    p.step(learner.drive(g));
                    if(g.gear<0)++reverse;
                    if(j%25||p.screen!=S::Drive)continue;
                    auto f=p.racingLine.sample(g);
                    if(!f.valid||f.gap>=.15)
                        std::cerr<<"event "<<int(id)<<", step "<<j<<", travel "<<g.progress.distance<<", gear "<<g.gear<<", sample "<<f.here.tick<<", metres "<<f.here.metres<<", gap "<<f.gap<<" m\n";
                    require(f.valid&&f.gap<.15,"Wrong guide while moving through gates");
                    if((id==E::Park?reverse>750:
                        id==E::Weave?g.progress.distance>62.:
                        id==E::Snow?g.progress.distance>51.:g.progress.distance>46.)){
                        p.noticeLeft=0;
                        if(id==E::Park)require(f.here.gear<0,"Wrong direction in reverse");
                        capture(id==E::Weave?"line-slalom":id==E::Park?"line-parking":id==E::Snow?"line-snow":"line-takeoff");
                        pictured=true;
                    }
                }
                check(pictured,series::task(int(id)).title);
            }
            std::error_code ec;fs::remove_all(profile,ec);
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
