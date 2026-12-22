#include "gamepad.hpp"
#include "pilot.hpp"
#include "highlight_driver.hpp"
#include "example_driver.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <thread>
using namespace pg;
using namespace pg::art;
using B=PadKey;
using K=Key;
using S=Screen;
namespace h=pg::highlights;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
void verify(fs::path dir,int w,int height,bool png,bool keep){
    fs::create_directories(dir);
    auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(profile);
    std::ofstream out(dir/"report.md");
    out<<"# Highlight browser\n\n";
    auto check=[&](bool ok,const std::string& why){require(ok,why);out<<"- "<<why<<".\n"<<std::flush;};
    Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
    auto owner=std::make_unique<Pilot>(profile);
    auto& p=*owner;auto& album=p.album;auto& g=p.game;
    Gamepad pad;PadState input;pad.apply(p,input);
    auto press=[&](B key){input[key]=true;pad.apply(p,input);input[key]=false;pad.apply(p,input);};
    int views=0;
    auto draw=[&](const std::string& name){
        @autoreleasepool{
            auto hash=g.shown().hash();
            p.rig.cut=true;p.previous=sample(g.shown());
            auto f=p.frame(double(w)/height);p.present(render,w,height);
            auto frame=render.capture(g,f,w,height);
            if(png)frame.png(dir/(name+".png"));
            for(auto& hit:p.hits)
                require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1&&
                        hit.area.x>=0&&hit.area.y>=0,"Out of bounds button in "+name);
            require(hash==g.shown().hash(),"Drawing changed physics");
            if(p.showStunt())for(auto& hit:p.hits)
                require(!(hit.kind==Click::KeyAction&&hit.index==int(K::Map)&&hit.area.y>p.height*.5),
                    "Minimap overlaps High Loop wheel loads");
            if(p.screen==S::Highlights&&album.scene)
                require(f.preview.get()==album.scene.get()&&f.preview.get()!=&g,"Preview used the current drive");
            views++;
        }
    };
    auto target=[&](Click kind,int index){
        for(auto& hit:p.hits)if(hit.kind==kind&&hit.index==index){
            auto a=hit.area;p.mouse(a.x+a.w*.5,a.y+a.h*.5,1);return;
        }
        throw std::runtime_error("Missing mouse target "+std::to_string(index));
    };
    p.tick(1./60.);draw("home");target(Click::KeyAction,int(K::Nine));
    check(p.screen==S::Highlights&&album.choice==h::Jump&&album.book.enabled&&!album.book.busy(),"Mouse opens an empty collection");
    draw("empty");target(Click::Highlight,h::Float);
    require(album.choice==h::Float,"Mouse row selection");
    press(B::LB);press(B::Y);
    require(album.choice==h::Roll,"Previous page and next unfinished");
    press(B::B);p.gamepad=true;input.power=.9;pad.apply(p,input);input.power=0.;pad.apply(p,input);draw("log");
    require(p.screen==S::Log,"Driver log");
    int row=p.cursor;press(B::L3);press(B::Options);
    auto fresh=std::make_unique<Pilot>(profile);
    check(p.screen==S::Highlights&&!album.book.enabled&&!fresh->album.book.enabled,"The controller shortcut opens Highlights and Auto-save off survives a restart");
    press(B::B);
    require(p.screen==S::Log&&p.cursor==row,"Back to log");
    p.tap(K::Nine);p.tap(K::Options);p.tap(K::Back);p.tap(K::Back);
    require(p.screen==S::Home&&album.book.enabled,"Keyboard option and return");
    g.flags=Controls::Raw;
    for(int q=0;q<h::Count;q++){
        auto k=h::Kind(q);
        auto& ref=h::goals[k];
        auto name=std::string(ref.key);
        if(!q)press(B::Right);else press(B::L3);
        require(p.screen==S::Highlights,"Enter from title or pause "+name);
        for(int i=0;i<12&&album.choice!=k;i++)press(B::Down);
        require(album.choice==k&&album.scene&&!album.scene->reviewing,"Missing suggested run "+name);
        auto prior=g.car.hash();int old=p.station;
        draw("start-"+name);press(B::A);
        require(p.screen==(k==h::Slide?S::Events:S::Stations),"Wrong launch path "+name);
        if(k!=h::Slide){
            require(stations[p.station].loc==ref.loc&&p.entrySpeed()==ref.kmh,"Wrong station "+name);
            if(h::preset(k)>=0)require(p.building()&&p.editor.draft.plan==builder::preset(h::preset(k)),"Wrong layout "+name);
        }
        if(k==h::Stack||k==h::Float||k==h::Loft||k==h::Slide)draw("stage-"+name);
        press(B::B);
        require(p.screen==S::Highlights&&album.choice==k&&p.station==old&&g.car.hash()==prior,"Back from suggestion "+name);
        press(B::A);press(B::A);
        require(p.screen==S::Drive&&g.loc==ref.loc&&g.mode==(k==h::Slide?Mode::Trials:Mode::Free),"Start "+name);
        require(g.car.spec.road.weather==(k==h::Water?Weather::Downpour:Weather::Clear),"Sky "+name);
        require(album.focus==k&&g.setup.road.weather==Weather::Clear,"Highlight changed preferred weather "+name);
        if(k==h::Water){
            p.tap(K::Reset);
            check(g.car.spec.road.weather==Weather::Downpour&&g.setup.road.weather==Weather::Clear&&
                  album.focus==k,"Retry keeps the downpour without changing the saved weather");
        }
        series::example::Robot robot;
        auto amount=k==h::Slide?10500:h::demo::duration(k);
        for(int t=0;t<amount&&p.screen==S::Drive;t++){
            auto u=k==h::Slide?robot.drive(g):h::demo::controls(g,k,t);
            p.step(u);
            // Complete transfers while driving just as a display update would.
            if(!(t%13))album.update(p);
            if((png||k==h::Float)&&t==std::array{2450,9650,3450,3500,3500,2510,2050,2450,1710,863,3040,3110}[k])draw("drive-"+name);
        }
        require(p.screen==S::Drive,"Drive finished early "+name);
        require(h::enough(k,album.book.attempt[k].value),"No live reading "+name);
        auto parked=g.car.hash();auto end=g.run.size();press(B::Menu);
        require(p.screen==S::Pause,"Pause drive "+name);
        for(int i=0;i<5;i++)p.tick(.02);
        if(k==h::Diagonal||k==h::Loft)draw("pause-"+name);
        auto entry=album.book.entries[k];
        check(entry.good()&&!album.book.busy()&&album.book.filled()==q+1,std::string(ref.title)+" saved after driving from its suggested start");
        press(B::L3);
        require(p.screen==S::Highlights&&album.choice==k&&album.scene&&album.scene->reviewing,"Load record "+name);
        auto actual=album.scene->shown().hash();
        draw("best-"+name);
        press(B::X);
        require(p.screen==S::Replay&&album.watching&&p.shelf.watching()&&g.reviewing&&
                !g.playing&&g.playHead==entry.cue&&g.shown().hash()==actual,"Replay at record frame "+name);
        if(k==h::Jump||k==h::Strike||k==h::Roll)draw("watch-"+name);
        press(B::A);p.tick(.08);press(B::A);
        require(g.playHead>=entry.cue&&!album.book.busy(),"Play record "+name);
        press(B::B);
        require(p.screen==S::Highlights&&!album.watching&&!p.shelf.watching()&&album.choice==k&&
                g.car.hash()==parked&&g.run.size()==end,"Return to unmodified original "+name);
        press(B::B);require(p.screen==S::Pause,"Return from record "+name);
    }
    p.tap(K::Nine);draw("all");
    auto parked=g.car.hash();
    p.asynchronous=true;
    for(int i=0;i<7;i++){p.tap(K::Up);p.tick(.081);p.tick(.064);}
    p.tap(K::Space);
    auto wait=[&](auto condition){
        for(int i=0;i<5000&&!condition();i++){p.tick(.012);std::this_thread::sleep_for(std::chrono::milliseconds(4));}
    };
    wait([&]{return p.screen==S::Replay||album.invalid;});
    check(p.screen==S::Replay&&album.watching&&album.choice==h::Slide&&g.playHead==album.book.entries[h::Slide].cue,
          "Cancelled preview reads could not replace the selected slide");
    press(B::B);press(B::B);
    require(p.screen==S::Pause&&g.car.hash()==parked,"Return from asynchronous replay");
    p.tap(K::Nine);album.select(p,h::Jump);press(B::A);
    p.adjustEntry(7);press(B::A);require(p.screen==S::Drive,"Ready for next jump");
    auto before=album.book.entries[h::Jump];
    for(int t=0;t<3125;t++)p.step({.analog=true});
    press(B::Menu);p.tick(.01);press(B::L3);
    check(p.screen==S::Highlights&&album.writing,"A new jump can save while the browser is open");
    wait([&]{return !album.book.busy()&&bool(album.scene);});
    check(!album.book.busy()&&album.book.entries[h::Jump].score>before.score&&album.scene&&
          album.scene->reviewing&&album.scene->playHead==album.book.entries[h::Jump].cue,"Saved improvement replaces the image during browsing");
    press(B::B);p.finishTransfer();
    fresh=std::make_unique<Pilot>(profile);
    check(fresh->album.book.enabled&&fresh->album.book.filled()==h::Count&&!library::any(profile),
          "A fresh player session found all twelve clips and no changes to ordinary saves");
    out<<"\n"<<views<<" Metal views at "<<w<<" × "<<height<<".\n";
    if(!keep)fs::remove_all(profile);
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            verify(argc>1?fs::path(argv[1]):fs::path("runs/highlight-view"),argc>2?atoi(argv[2]):1280,
                argc>3?atoi(argv[3]):720,argc>2,argc>4);
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
