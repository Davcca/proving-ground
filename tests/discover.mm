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
            fs::path dir=argc>1?argv[1]:"runs/discover";fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1440,h=argc>3?atoi(argv[3]):810;
            std::ofstream out(dir/"report.md");
            out<<"# Discover\n\n";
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
            auto& d=p.discover;using S=Screen;using L=Location;
            p.gamepad=true;
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B key){input[key]=true;pad.apply(p,input);input={};pad.apply(p,input);};
            bool tour=argc>4;
            int start=argc>5?std::atoi(argv[5]):0;
            auto hash=g.car.hash();auto setup=g.setup;
            p.padGuide=false;capture("title");
            press(B::Down);press(B::Down);capture("ready");press(B::A);
            check(p.screen==S::Discover&&d.id()==0,"Title entry opens Discover");
            press(B::B);p.tap(K::Strip);
            check(p.screen==S::Discover,"Tab opens Discover directly");
            p.tap(K::Back);press(B::Menu);
            check(p.screen==S::Discover,"Menu on a controller opens Discover");
            press(B::LB);p.tick(.016);capture("empty");
            check(d.id()==-1&&d.page==d.pages,"Pinned starts empty");
            press(B::LB);verify(d.id()==54,"Mountains remains two pages left");
            press(B::LB);verify(d.id()==48,"Terrain remains three pages left");
            press(B::LB);check(d.id()==60,"Wind is four pages left");
            press(B::LB);verify(d.id()==42,"Wind follows Places");
            for(int i=0;i<4;i++)press(B::RB);
            check(d.page==d.pages,"Move forward through Wind, Terrain and Mountains to Pinned");
            press(B::A);p.tick(.016);capture("first");
            press(B::Y);
            for(int i=1;i<d.rows;i++){press(B::Down);press(B::Y);}
            press(B::Right);press(B::Y);
            check(d.favoriteCount==6&&d.star(d.id())<0,"Six pins and no automatic eviction");
            press(B::Left);press(B::Left);capture("all-pins");
            press(B::Up);press(B::Y);press(B::Y);capture("remove");
            check(d.favoriteCount==4&&d.id()==3,"Unpin at the end of a full list");
            {
                auto peer=std::make_unique<Pilot>(profile);peer->tap(K::Strip);peer->tap(K::Left);
                auto& view=peer->discover;
                check(view.favoriteCount==4&&view.id()==0&&view.favorites[3]==3,"Pins persist in the local profile");
            }
            {
                auto fromDisk=[&](const std::string& data){
                    std::ofstream(profile/"discover.cfg")<<data;
                    auto peer=std::make_unique<Pilot>(profile);peer->tap(K::Strip);peer->tap(K::Left);
                    return peer;
                };
                auto unknown=fromDisk("PG2\n23\n3\n");
                check(unknown->discover.id()==-1,"Unknown pin format stays empty");
                auto pinned=fromDisk("PG1\n47\n54\n23\n59\n51\n24\n");
                check(pinned->discover.id()==47&&pinned->discover.star(23)==2&&pinned->discover.star(59)==3,
                      "Earlier pins keep their original numbers next to mountain and terrain picks");
                auto wind=fromDisk("PG1\n65\n0\n59\n60\n64\n1\n");
                check(wind->discover.id()==65&&wind->discover.star(64)==4,"Pins above 63 keep their identities");
                auto corrupt=fromDisk("PG1\n-1\n66\n33\n33\n4\n20\n6\n8\n42\n22\n");
                auto& view=corrupt->discover;
                check(view.favoriteCount==6&&view.id()==33&&view.star(42)==5&&view.star(22)==-1,
                      "Invalid and duplicate pins are skipped with a six-item limit");
            }
            std::array<int,Discover::count> times{};
            for(int k=0;k<d.count;k++){p.tap(K::Reverse);++times[d.id()];}
            check(*std::min_element(times.begin(),times.end())==1,"Surprise me visits all 66 activities before repeating");
            d.select(p,0,0);p.tick(.016);capture("choose");
            auto click=[&](Click kind,int index){
                for(auto h:p.hits)if(h.kind==kind&&h.index==index){
                    auto r=h.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse control");
            };
            d.choice[3]=0;click(Click::Category,3);p.tick(.016);capture("dyno");click(Click::Pick,2);
            check(d.id()==20,"Mouse selects category and activity");
            auto loc=std::array{
                L::Bowl,L::Weightless,L::Custom,L::Custom,L::Pole,L::Summit,
                L::Articulation,L::SnowGrade,L::IceGrade,L::Garden,L::SplitGrade,L::Ford,
                L::EdgeLeft,L::Target,L::Offset,L::Ditch,L::Wall,L::Pole,
                L::Custom,L::Straight,L::Rollers,L::SplitGrade,L::Custom,L::Ice,
                L::Twin,L::Catch,L::Chain,L::Curl,L::Colors,L::Loading,
                L::Width,L::Ice,L::Flight,L::Wet,L::Loop,L::Split,
                L::Custom,L::Custom,L::Custom,L::Custom,L::Custom,L::Custom,
                L::Loop,L::ShortCourse,L::Sweep,L::AllFour,L::Balance,L::NorthPass,
                L::Custom,L::Custom,L::Custom,L::Custom,L::Custom,L::Custom,
                L::NorthPass,L::Summit,L::Timber,L::TimberBack,L::Timber,L::NorthPass,
                L::Custom,L::Custom,L::Custom,L::Custom,L::Custom,L::Custom};
            static_assert(loc.size()==Discover::count);
            constexpr int race[]={0,9,12,18,10,1};
            int total=0,clips=0;
            for(int i=0;i<d.count;++i){
                d.select(p,i/d.rows,i%d.rows);
                auto id=std::to_string(i);
                p.padGuide=i%2==0;
                p.tick(.02);
                verify(d.clip==i&&d.preview&&d.id()==i,"Preview selection");
                auto& demo=*d.preview;auto still=demo.car.hash();
                p.tap(K::Overlay);p.tick(.05);
                verify(d.paused&&demo.car.hash()==still,"Preview pause");
                p.tap(K::Overlay);
                int progress=0;
                if(i>=60&&!tour){
                    int n=i-60;
                    capture("open-"+id);
                    double final[]={6.5,7.92,6.45,3.8,7.45,11.3};
                    while(d.elapsed<final[n]&&progress++<1800)p.tick(.045);
                    auto& r=demo.passage;
                    verify(progress<1800&&demo.car.healthy()&&r.total.lateral>0.,"Wind preview never reached a bank");
                    if(i==63||i==64)verify(r.tally.pins()==i-62&&!r.tally.drums(),"Trick shot missed");
                    else verify(r.tally.gates()==(i==65||i==62?6:8)&&demo.car.damage()==0.,"A preview gate was lost");
                    if(i==65)verify(r.recovery.catches==2,"The preview lost a save");
                    capture("card-"+id);
                }else if(tour&&i>=start){
                    int stages=0;
                    capture("open-"+id);
                    double last=d.elapsed;
                    while(d.elapsed>=last&&progress++<1800){
                        last=d.elapsed;
                        p.tick(.04);
                        verify(demo.car.healthy(),"Preview invalid state");
                        if(progress%25==0&&stages<12)capture("shot-"+id+"-"+std::to_string(stages++));
                    }
                    verify(progress<1800&&last>1.,"Preview did not close the loop");
                    if(i>=54&&i<60)verify(last>11.&&d.scene.pace&&d.scene.pace->race.id==race[i-54],"Tour line lost while looping");
                    std::cout<<id<<" finished "<<last<<"  "<<stages<<" images\n"<<std::flush;
                }else{
                    for(int k=0;k<4;k++)p.tick(.035);
                    capture(i%6==0||i==41||i>=48?"card-"+id:"");
                }
                verify(hash==g.car.hash()&&g.setup==setup&&!g.run.size(),"Preview mutated parked car");
                ++clips;
            }
            check(clips==Discover::count,"All previews draw in Metal with the parked vehicle unchanged");
            // Entry tests use separate profiles. Never carry the previous
            // launched car or a saved course selection into the next test.
            for(int i=0;i<d.count;i++){
                for(int alternate=0;alternate<=1;++alternate){
                    auto driver=std::make_unique<Pilot>();
                    auto& q=*driver;auto& m=q.discover;auto& stage=q.game;
                    auto before=stage.car.hash();
                    q.enter(S::Home);q.tap(K::Strip);m.select(q,i/6,i%6);
                    q.tap(alternate?K::Space:K::Accept);
                    if(alternate&&q.screen==S::Discover)continue;
                    if(!alternate&&i>=42&&i<48){
                        verify(q.screen==S::Stations&&stations[q.station].loc==loc[i],"Park map");
                    }else if(alternate&&(i<42||i>=48)){
                        if(i>=54&&i<60)verify(q.screen==S::Tour&&q.mountains.selected==race[i-54]&&q.mountains.pace,"Mountain board");
                        else if(i>=29&&i<=34)verify(q.screen==S::Events,"Trial briefing");
                        else verify(q.screen==S::Stations&&stations[q.station].loc==loc[i],"Station or lane configuration");
                        if(i>=60)verify(q.building()&&q.editor.draft.plan==b::preset(i-33),"Wrong bank in editor");
                        if(stage.car.hash()!=before)throw std::runtime_error("Setup applied a drive before confirmation");
                        q.tap(K::Back);
                        verify(q.screen==S::Discover&&m.id()==i,"Return to selected activity");
                    }else if(i==2)verify(q.screen==S::School,"School route");
                    else if(i==17){verify(q.screen==S::Lab,"Lab route");q.tap(K::Back);}
                    else if(i==18)verify(q.screen==S::Settings&&q.rollingRoad,"Dyno route");
                    else if(i==19)verify(q.screen==S::Settings&&q.workshop.open,"Tire workshop route");
                    else if(i==20)verify(q.screen==S::Settings&&q.testStand,"Suspension route");
                    else if(i==21)verify(q.screen==S::Repeat,"Comparison route");
                    else if(i==23)verify(q.screen==S::Settings&&q.page==3&&q.cursor==touch::Tires,"Haptic preview route");
                    else if(i==35)verify(q.screen==S::Events&&q.showDays,"Test day route");
                    else if(i==41)verify(q.building(),"Build route");
                    else{
                        if(q.screen!=S::Drive||stage.loc!=loc[i])throw std::runtime_error("Launch location "+std::to_string(i));
                        if(i>=54&&i<60){
                            int sector=i==58?0:i==59?2:-1;
                            verify(stage.stage.car&&stage.stage.car->race.id==race[i-54]&&stage.stage.practice==sector&&
                                   stage.car.spec==stage.stage.car->race.setup()&&q.awaitingStart()==(sector>=0),"Tour or practice launch");
                        }
                        if(i>=60)verify(stage.car.spec.road.track==b::preset(i-33).track&&
                            stage.entryKmh==b::preset(i-33).kmh,"Start speed or bank arrangement changed");
                        if(i==0)verify(stage.entryKmh==66,"Bowling speed");
                        if(i==1)verify(stage.entryKmh==131&&stage.loopKit,"Loop and suspension");
                        if(i==10)verify(stage.entryKmh==58&&stage.launchCM==75,"Starting offset");
                        if(i==22)verify(!stage.flying&&abs(stage.car.frame().p.x-rollerStart)<.001,"Standing belt start");
                        if(i>=29&&i<=33)verify(stage.mode==Mode::Trials,"Scored trial");
                        if(i==34)verify(stage.mode==Mode::Lap,"Timed lap");
                        if(stage.loc==L::Custom)verify(stage.car.spec.road.track.enabled,"Missing built lane");
                        if(i==0){
                            q.tick(.04);q.tap(K::Back);auto parked=stage.car.hash();int count=stage.run.size();
                            verify(q.screen==S::Pause,"Pause drive");
                            q.tap(K::Strip);q.tick(.04);q.tap(K::Back);
                            verify(q.screen==S::Pause&&parked==stage.car.hash()&&count==stage.run.size(),"Pause was lost");
                        }
                    }
                    verify(stage.setup==setup,"A shortcut changed Garage settings");
                    ++total;
                }
                std::cout<<"checked "<<i<<'\n'<<std::flush;
            }
            out<<"- "<<total<<" primary and alternate actions opened the expected drive, activity or setup.\n";
            {
                auto parked=std::make_unique<Pilot>();auto& q=*parked;
                auto& m=q.discover;auto& state=q.game;
                q.enter(S::Home);q.tap(K::Strip);m.select(q,0,0);q.tap(K::Accept);
                for(int n=0;n<6;n++)q.tick(.02);
                q.tap(K::Back);
                auto car=state.car.hash();auto size=state.run.size();
                int cursor=q.cursor,station=q.station;
                int paths=0;
                for(int i=0;i<Discover::count;++i){
                    bool viaSecond=i>=48||(i<42&&i!=2&&i!=17&&!(i>=18&&i<=21)&&i!=23&&i!=35&&i!=41);
                    q.tap(K::Strip);m.select(q,i/6,i%6);
                    q.tap(viaSecond?K::Space:K::Accept);
                    if(q.screen==S::Discover||q.screen==S::Drive)throw std::runtime_error("Missed detail "+std::to_string(i));
                    for(int n=0;n<5&&q.screen!=S::Discover;++n)q.tap(K::Back);
                    if(q.screen!=S::Discover||m.id()!=i)
                        throw std::runtime_error("Lost Discover on back "+std::to_string(i));
                    q.tap(K::Back);
                    if(q.screen!=S::Pause||q.cursor!=cursor||q.station!=station||
                       car!=state.car.hash()||size!=state.run.size()||state.setup!=setup)
                        throw std::runtime_error("Lost paused run "+std::to_string(i));
                    ++paths;
                }
                check(paths==Discover::count&&size,"All 66 detail views return to the same paused recording");
            }
            fs::remove_all(profile);
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
