#include "driver_log.hpp"
#include "pilot.hpp"
#include "devices.hpp"
#include "gamepad.hpp"
#include "driver.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
using namespace pg;
using namespace pg::art;
namespace lb=pg::art::logbook;
using K=Key;
using S=Screen;
using B=PadKey;
void require(bool ok,const std::string& reason){
    if(!ok)throw std::runtime_error(reason);
}
namespace {
void seed(Game& g,bool complete){
    for(int id=0;id<series::count;++id){
        auto& t=series::task(id);
        int level=complete?2:std::array{2,1,-1,0,-1}[id%5];
        if(level>=0)g.journal.submit(id,t.medals[level],std::min(t.limit,14.));
    }
    if(!complete){
        auto& t=series::task(4);
        g.journal.submit(4,t.higher()?0.:t.medals[0]+1.,12.);
        require(!g.journal.entries[4].award(4),"Need a finish with zero medals");
    }
    for(int i=0;i<apron::count;++i){
        auto& t=apron::goals[i];
        if(complete||i!=1)g.arcade.best[i]={complete||i%2?t.gold:t.silver,3.8};
    }
    for(int i=0;i<loop::count;++i){
        auto& t=loop::goals[i];
        if(complete||i!=3){
            auto v=complete||i%2?t.gold:t.bronze;
            g.loops.best[i]={v,i==4?v:10.};
        }
    }
    for(int i=0;i<works::count;++i){
        auto& t=works::goals[i];
        if(complete||i!=1){
            auto v=complete||i%2?t.gold:t.silver;
            g.machinery.best[i]={v,i==3?v:13.};
        }
    }
    for(int i=0;i<days::count;++i){
        if(!complete&&i%3==0)continue;
        auto& e=g.calendar.entries[i];
        e.best.done=days::stages;
        for(int j=0;j<days::stages;++j){
            auto& t=days::plan(i).task(j);
            int k=complete||i==2?2:(i+j)%3;
            e.best.result[j]={t.medals[k],std::min(13.,t.limit)};
        }
        require(e.write(g.data,i),"Save day");
    }
    require(g.arcade.save(g.data)&&g.machinery.save(g.data)&&g.loops.save(g.data)&&g.journal.save(g.data),"Save fixture");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            fs::path dir=argc>1?argv[1]:"runs/log";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Driver log\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<std::endl;};
            int width=argc>2?atoi(argv[2]):1440,height=argc>3?atoi(argv[3]):810;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            auto ptr=std::make_unique<Pilot>(profile);
            auto shot=[&](std::string name){
                @autoreleasepool{
                    auto& p=*ptr;
                    auto before=p.game.car.hash();auto f=p.frame(double(width)/height);
                    p.present(renderer,width,height);
                    renderer.capture(p.game,f,width,height).png(dir/(name+".png"));
                    require(before==p.game.car.hash(),"Changed physical state while drawing");
                }
            };
            auto click=[&](Click kind,int index){
                auto& p=*ptr;
                for(auto hit:p.hits)if(hit.kind==kind&&hit.index==index){
                    auto r=hit.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(*ptr,state);ptr->tick(1./60.);};
            auto press=[&](B k){state[k]=true;sample();state[k]=false;sample();};
            auto trigger=[&](){state.power=.85;sample();sample();state.power=0.;sample();};
            {
                auto& p=*ptr;auto& g=p.game;
                p.tick(1./60.);shot("home");
                require(mapKey(26)==K::Seven,"Keyboard binding");
                click(Click::KeyAction,int(K::Seven));shot("fresh");
                check(p.screen==S::Log&&p.cursor==0&&!p.logPage&&lb::Summary(g).all.done==0,
                      "The title button opens the first uncompleted test on a fresh profile.");
                p.tap(K::Strip);require(p.logPage==1,"Tab");
                p.tap(K::Left);p.tap(K::Space);require(!p.logPage&&p.cursor==1,"Next open");
                p.tap(K::Reset);require(p.cursor==1,"No eligible scores");
                p.tap(K::Back);p.gamepad=true;sample();
                trigger();press(B::LB);press(B::A);
                check(p.showDays&&p.screen==S::Events&&p.cursor==0,"A controller opens the first day without starting it.");
                press(B::B);press(B::RB);press(B::X);press(B::A);
                check(p.book==1&&p.event==1&&p.screen==S::Events&&!p.showDays,"Next unfinished opens the correct challenge brief.");
                press(B::B);press(B::B);
                int seen=0;
                for(int page=0;page<lb::pages;++page)for(int row=0;row<lb::rows(page);++row){
                    if(p.screen!=S::Home)p.enter(S::Home);
                    p.tap(K::Seven);
                    require(p.screen==S::Log,"7 on title");
                    for(int i=0;i<page;++i)p.tap(K::Right);
                    for(int i=0;i<row;++i)p.tap(K::Down);
                    require(p.logPage==page&&p.cursor==row,"Wrong log entry");
                    p.tap(K::Accept);
                    if(page==lb::dayPage)require(p.showDays&&p.dayRow==row,"Wrong plan");
                    else if(page<lb::apronPage)require(p.book==page+1&&!p.showDays&&p.event==row,"Wrong chapter");
                    else require(p.screen==S::Stations&&p.area()==page-lb::apronPage+2&&p.flying!=p.fixedStart(),"Wrong station");
                    p.tap(K::Accept);
                    require(p.screen==S::Drive&&!p.logReturn,"Launch");
                    if(page<lb::apronPage)require(!g.onDay()&&g.mode==Mode::Trials&&g.attempt.selected==page*series::perPage+row,"Trial");
                    if(page==lb::dayPage)require(g.onDay()&&g.day.id==row&&g.day.stage()==0,"Test day");
                    if(page==lb::apronPage)require(g.round.active()&&g.round.id==row,"Apron");
                    if(page==lb::loopPage)require(g.stunt.active()&&g.stunt.id==row,"Loop");
                    if(page==lb::worksPage)require(g.crossing.active()&&g.crossing.id==row,"Works");
                    ++seen;
                }
                check(seen==lb::count&&seen==64,"All 64 entries open their own station, challenge or itinerary and launch the matching test.");
                p.enter(S::Home);trigger();press(B::LB);press(B::A);press(B::A);
                series::test::Robot robot;
                for(int i=0;i<22000&&p.screen==S::Drive;++i)p.step(robot.drive(g));
                require(p.screen==S::Result&&g.progress.result.valid,"Day first stage");
                press(B::A);
                auto saved=g.car.hash();
                check(g.onDay()&&g.day.stage()==1&&g.day.stored,"Completing the first test saves the next start.");
                p.loopChoice=3;p.approachAngles[2]=12;
                p.tap(K::Back);p.tap(K::Down);p.tap(K::Down);shot("pause");
                int station=p.station,day=p.dayRow,n=g.run.size(),selected=p.cursor;
                auto prefs=g.setup;
                trigger();
                require(p.logPage==lb::dayPage&&p.cursor==0,"Checkpoint priority");
                press(B::LB);press(B::Down);press(B::A);press(B::RB);press(B::Right);press(B::B);
                require(p.logPage==lb::worksPage&&p.cursor==1&&p.screen==S::Log,"Return to selected Works test");
                press(B::RB);press(B::Down);press(B::A);press(B::X);press(B::Right);press(B::B);press(B::B);
                check(p.screen==S::Pause&&p.cursor==selected&&p.station==station&&p.dayRow==day&&
                      g.car.hash()==saved&&int(g.run.size())==n&&p.loopChoice==3&&p.approachAngles[2]==12&&g.setup==prefs,
                      "Backing out restores the paused car, history, menu selections, aim, kit and setup.");
                seed(g,false);
            }
            ptr=std::make_unique<Pilot>(profile);
            {
                auto& p=*ptr;auto& g=p.game;
                auto sheet=lb::Summary(g);auto all=sheet.all;
                std::cout<<"Mixed records: "<<all.done<<" complete, "<<all.earned<<" medals, "
                    <<all.gold<<" gold, saved days "<<all.saved<<"\n";
                check(all.earned==g.calendar.medals()+g.machinery.medals()+g.loops.medals()+g.arcade.medals()+g.journal.medals()
                      &&all.done==g.journal.complete()+g.calendar.complete()+13&&all.available==288&&
                      all.saved==1&&all.gold==8+2+1+1+1&&sheet.results[0][4].complete&&!sheet.results[0][4].rank(),
                      "A cold load matches all five scorebooks. A finish below bronze still counts.");
                auto saved=g.calendar.entries[0].start->hash();
                p.tick(1./60.);p.gamepad=true;
                shot("saved");trigger();shot("calendar");
                check(p.logPage==lb::dayPage&&p.cursor==0&&!sheet.results[p.logPage][0].complete,
                      "The day in progress appears first. No additional day finish is counted.");
                click(Click::Tab,0);shot("records");
                require(p.cursor==2,"First open");
                click(Click::KeyAction,int(K::Reset));
                check(p.cursor==3&&p.logPage==0,"Improve selects an existing result with a medal left to earn.");
                press(B::Y);
                require(p.cursor==4,"Eligible finish below bronze");
                press(B::X);
                require(p.logPage==1&&p.cursor==2,"Seek beyond group");
                int open=0,improve=0,savedCount=0;
                for(auto mode:{lb::Find::Open,lb::Find::Improve,lb::Find::Saved}){
                    lb::Position start{lb::dayPage,days::count-1};
                    auto first=sheet.find(start,mode),pos=first;
                    if(!pos)continue;
                    int seen=0;
                    do{
                        auto s=lb::read(g,*pos);
                        if(mode==lb::Find::Open){require(!s.complete,"Finished in open");++open;}
                        if(mode==lb::Find::Improve){require(s.complete&&!s.gold(),"Ineligible improvement");++improve;}
                        if(mode==lb::Find::Saved){require(s.checkpoint,"No saved day");++savedCount;}
                        pos=sheet.find(*pos,mode);require(pos&&++seen<=lb::count,"No wrap");
                    }while(first!=pos);
                }
                check(open+improve+all.gold==lb::count&&savedCount==all.saved,"Cycling through unfinished tests, improvements and saves skips no eligible entries.");
                for(int i=0;i<lb::pages;++i){
                    p.logSection(i);shot("group-"+std::to_string(i));
                    for(auto h:p.hits){
                        auto r=h.area;
                        require(r.x>=0&&r.y>=0&&r.w>0&&r.h>0&&r.x+r.w<=p.width+.001&&r.y+r.h<=p.height+.001,
                                "Entry hitbox outside visible page");
                    }
                }
                click(Click::Tab,lb::loopPage);shot("loop");
                click(Click::Row,1);
                require(p.screen==S::Stations&&stations[p.station].loc==Location::Weightless,"Mouse opens weightless");
                p.tap(K::Back);p.gamepad=false;shot("keyboard");
                p.tap(K::Seven);p.tap(K::Accept);p.tap(K::Accept);
                check(g.onDay()&&g.day.stage()==1&&g.car.hash()==saved,"The log resumes an actual saved day with the complete original car.");
            }
            {
                auto where=profile/"weightless";
                auto demo=std::make_unique<Game>(where);
                auto& g=*demo;
                auto drive=[&](int speed){
                    g.restart(Mode::Free,Location::Weightless,true,speed,97,0,Suspension{Package::Raised,0});
                    for(int i=0;i<9000&&!g.stunt.done();++i)g.tick(Driver{.analog=true});
                    require(g.stunt.finished(),"Loop not finished");
                    std::cout<<"Weightless "<<speed<<" km/h, "<<g.stunt.value<<" s, saved "<<g.stunt.newBest<<'\n';
                    loop::Book copy;
                    require(copy.load(where)&&copy.best==g.loops.best,"Missing loop finish");
                    return lb::read(g,{lb::loopPage,1});
                };
                auto base=drive(136);
                check(base.complete&&!base.rank()&&base.best==0.,"A clean High Loop pass without airtime counts as a finish with zero medals.");
                auto gold=drive(131);
                auto third=drive(136);
                check(gold.gold()&&third.gold()&&third.best==gold.best&&!g.stunt.newBest,
                      "A second pass earns gold. Another zero-airtime run preserves the best.");
            }
            auto perfect=profile/"perfect";
            ptr=std::make_unique<Pilot>(perfect);seed(ptr->game,true);
            ptr=std::make_unique<Pilot>(perfect);
            {
                auto& p=*ptr;
                p.tick(1./60.);shot("complete-home");p.tap(K::Seven);
                auto s=lb::Summary(p.game);
                check(s.all.done==lb::count&&s.all.gold==lb::count&&s.all.earned==288&&
                      !s.find({},lb::Find::Open)&&!s.find({},lb::Find::Improve)&&!s.find({},lb::Find::Saved),
                      "A complete fixture reaches 64 gold results and 288 medals. All tests are still selectable.");
                p.tap(K::Left);shot("complete-days");p.tap(K::Left);shot("complete-works");
                p.tap(K::Accept);p.tap(K::Accept);
                require(p.screen==S::Drive&&p.game.crossing.active(),"Locked after gold");
            }
            out<<"\nThe log uses existing personal records. Tests use an isolated profile, a driven checkpoint and synthetic scores for display and counting.\n";
            std::cout<<"Driver log checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
    return 0;
}
