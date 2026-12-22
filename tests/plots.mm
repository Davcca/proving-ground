#include "gamepad.hpp"
#include "pilot.hpp"
#include <fstream>
#include <iostream>
#include <sstream>
#include <set>
using namespace pg;
using namespace pg::art;
namespace t=pg::telemetry;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Run {
    const char* name;
    Location loc;
    double along,speed;
    int ticks;
    t::Group group;
};
constexpr Run trials[]={
    {"spin",Location::Ice,43.,10.,4513,t::Spin},
    {"brake",Location::Split,98.,27.78,2284,t::Aids},
    {"jump",Location::Flight,105.,22.05,1724,t::Load},
    {"crawl",Location::Articulation,58.,3.3,12452,t::Travel},
    {"impact",Location::Pole,109.,11.18,7312,t::Strike}
};
void verify(const TracePlot& trace,const std::vector<t::Point>& points){
    auto group=trace.group;
    double peak=group==t::Inflation?1e20:0.;
    int tick=trace.from;
    for(int i=0;i<4;i++){
        auto& line=trace.lines[i];
        if(!trace.displayed(i)){require(line.empty(),"Hidden trace contributed");continue;}
        double low=1e10,high=-1e10;
        require(!line.empty()&&line.front().x==trace.from&&line.back().x==trace.to,"Graph endpoints");
        int prev=-1;
        for(auto& q:line){
            require(q.x>prev&&q.y==points.at(int(q.x))[group][i],"Envelope is a real time-ordered sample");
            prev=int(q.x);
            low=min(q.y,low);high=max(q.y,high);
        }
        require(low>=trace.lo&&high<=trace.hi&&trace.lo<trace.hi,"Axes cover full interval");
        for(int k=trace.from;k<=trace.to;++k){
            double v=points.at(k)[group][i];
            require(std::isfinite(v)&&v>=low&&v<=high,"Loss of extrema");
            if((group==t::Inflation?v<peak:abs(v)>abs(peak))||(abs(v)==abs(peak)&&k<tick)){tick=k;peak=v;}
        }
    }
    require(tick==trace.peak&&abs(peak)==abs(trace.peakValue)&&
            points.at(tick)[group][trace.channel]==trace.peakValue,"Peak cursor");
}
void csv(const fs::path& path,const Recording& run,const TracePlot& trace){
    std::ifstream in(path);std::string line;std::getline(in,line);
    auto& scale=t::scales[trace.group];
    for(auto label:scale.labels)require(line.find(label)!=line.npos,"CSV legend");
    for(int k=trace.from;k<=trace.to;k++){
        if(!std::getline(in,line))throw std::runtime_error("Missing export step");
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream read(line);
        int tick,drive;double tm,clock;
        require((read>>tick>>tm>>drive>>clock)&&tick==k&&abs(tm-k*spec::tick)<1e-6&&
            drive==int(run.initial().tick)+k&&abs(clock-run.initial().clock-k*spec::tick)<1.e-6,"CSV time base");
        for(auto c:run.channels(k,trace.group)){
            float value=0;require((read>>value)&&value==c,"CSV exact value");
        }
    }
    require(!std::getline(in,line),"Extra export step");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/plots";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Replay graphs\n\nEach row comes from a 500 Hz drive. For each of the sixteen groups the test compares every cached sample "
                  "and every reconstructed sample against the live solver. It checks every trace for lost extrema and selects the earliest "
                  "absolute peak. Time is local to the recorded window.\n\n"
                  "| Test | Steps | Group | Largest magnitude, signed | Time (s) | Channel |\n"
                  "|:--|--:|:--|--:|--:|:--|\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<'\n';};
            int w=argc>2?atoi(argv[2]):1366,h=argc>3?atoi(argv[3]):768;
            Renderer render(MTLCreateSystemDefaultDevice(),argc>4?argv[4]:"client/road.metal");
            auto ptr=std::make_unique<Pilot>(dir);auto& p=*ptr;auto& g=p.game;
            auto& plot=p.plot;p.config.view=0;
            auto capture=[&](std::string name){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(w)/h);p.present(render,w,h);
                    auto bm=render.capture(g,f,w,h);
                    if(!name.empty())bm.png(dir/(name+".png"));
                    require(hash==g.shown().hash(),"Draw mutated physics");
                    for(auto& hit:p.hits)require(hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                                                 "Action outside screen");
                }
            };
            auto click=[&](Click what,int index=0){
                for(auto& target:p.hits)if(target.kind==what&&target.index==index){
                    auto r=target.area;p.mouse(r.x+r.w*.5,r.y+r.h*.5,1);return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            std::set<std::string> names;
            for(auto& info:t::scales)require(names.insert(info.key).second,"Channel identifier reused");
            for(auto& test:trials){
                p.launch(Mode::Free,test.loc,true);
                auto marker=start(test.loc);auto pose=marker.p+heading(marker.yaw)*test.along;
                if(test.loc==Location::Pole)pose.y-=.45;
                g.car.place(pose,marker.yaw,test.speed);
                g.run.begin(g.car);g.progress.last=g.car.frame().p;
                std::vector<t::Point> live{t::measure(g.car.state)};
                for(int k=0;k<test.ticks;k++){
                    Controls u{};u.gear=1;u.flags=Controls::Raw|Controls::Coast;
                    double seconds=k*spec::tick;
                    if(test.loc==Location::Split)u.brake=smooth(.15,.43,seconds);
                    if(test.loc==Location::Ice){
                        u.flags|=Controls::NoTC|Controls::NoESC;
                        u.steer=.79*cos(1.63*seconds);u.power=.76;
                    }
                    if(test.loc==Location::Articulation||test.loc==Location::Flight)
                        u.power=sat(.115+.30*(test.speed-g.car.speed()));
                    g.advance(u);auto& a=g.car.state;
                    live.push_back(t::measure(a));auto& last=live.back();
                    for(int i=0;i<4;i++){
                        if(!a.wheels[i].detached)require(abs(1000.*last[t::Load][i]-a.wheels[i].load)<.01,"Load units");
                        require(last[t::Input][i]>=-100.1&&last[t::Input][i]<100.1,"Driver input units");
                    }
                    if(test.loc==Location::Ice)require(last[t::Aids][0]==0.,"Traction intervention on a TC-off run");
                }
                auto hash=g.car.hash();require(g.run.size()==test.ticks,"Run length");
                Recording copy,clip;
                auto file=dir/(std::string(test.name)+".pgr");
                require(g.run.save(file)&&copy.load(file)&&copy.finalHash()==hash,"Graph replay state hash");
                copy.window(.654,1.666,clip);
                require(clip.offset()==250&&clip.size()==750,"Window offset");
                for(int group=0;group<t::Count;group++){
                    auto id=t::Group(group);
                    for(int k=0;k<=test.ticks;k++){
                        auto& truth=live[k][id];
                        require(g.run.channels(k,id)==truth&&copy.channels(k,id)==truth,"Reconstructed telemetry");
                        if(k>=clip.offset()&&k<=clip.offset()+clip.size())
                            require(clip.channels(k-clip.offset(),id)==truth,"Clipped telemetry");
                    }
                    TracePlot check;check.group=id;
                    check.prepare(copy,test.ticks/2);verify(check,live);
                    if(id==test.group){
                        auto& info=t::scales[group];
                        out<<"| "<<test.name<<" | "<<test.ticks<<" | "<<info.title<<" | "<<check.peakValue<<" "
                           <<info.unit<<" | "<<check.peak*spec::tick<<" | "<<info.labels[check.channel]<<" |\n";out.flush();
                        if(test.loc==Location::Ice)require(check.peakValue>8.,"TC-off wheelspin missing");
                        if(test.loc==Location::Pole)require(check.channel==0&&check.peakValue>90.,"Impact pulse missing");
                        if(test.loc==Location::Split)require(check.peakValue>1.,"No intervention while braking");
                    }
                    check.enlarge(test.ticks);
                    for(int i=0;i<4;i++){
                        check.focus(i);check.prepare(copy,(test.ticks-1)*i/3);verify(check,live);
                    }
                }
                p.tap(Key::Replay);require(g.reviewing,"Replay mode");
                if(test.loc==Location::Ice){capture("replay");click(Click::KeyAction,int(Key::Strip));}
                else p.tap(Key::Strip);
                require(plot.open,"Graph open");
                while(plot.group!=test.group)p.tap(Key::PaintPlus);
                p.tap(Key::Reverse);
                require(!g.playing&&g.playHead==plot.peak,"Peak navigation");
                capture(test.name);verify(plot,live);
                if(test.loc==Location::Ice){
                    p.tap(Key::Telemetry);p.tap(Key::Left);p.tap(Key::Rear);
                    p.tap(Key::PaintPlus);p.tap(Key::PaintPlus);capture("grip");verify(plot,live);
                    p.tap(Key::PaintPlus);p.tap(Key::PaintPlus);capture("aids");verify(plot,live);
                    p.tap(Key::Rear);p.tap(Key::Rear);p.tap(Key::Rear);
                    p.tap(Key::PaintPlus);p.tap(Key::PaintPlus);capture("motors");verify(plot,live);
                    require(plot.peakValue<18050.&&plot.peakValue>16000.,"Governed rotor speed");
                }
                if(test.loc!=Location::Pole){
                    p.tap(Key::Replay);
                    require(p.screen==Screen::Drive&&hash==g.car.hash(),"Replay mutated original drive");
                }
            }
            out<<"\n";
            auto hash=g.car.hash();
            click(Click::Isolate,0);
            p.tap(Key::Rear);p.tap(Key::Rear);p.tap(Key::Rear);p.tap(Key::Reverse);
            capture("peak");
            check(plot.solo==0&&plot.zoom==3&&plot.to-plot.from==100,"Mouse isolates body contact and zoom resolves the 200 ms interval");
            int peak=plot.peak;
            click(Click::Seek);
            check(p.scrub&&g.playHead==plot.tickAt(.5),"Mouse selects the visible interval");
            p.drag(p.scrubX+p.scrubW*1.1,0.,0.,0.);p.release();
            check(g.playHead==plot.to&&!p.scrub,"Drag clamps to the last visible sample");
            p.tap(Key::Reverse);p.tap(Key::Telemetry);p.tap(Key::Left);p.tap(Key::FrameNext);
            check(plot.pin==peak&&g.playHead==peak-4,"Pin and seek preserve a four-step difference");
            capture("delta");
            auto data=dir/"Graphs";std::set<fs::path> before;
            if(fs::is_directory(data))for(auto& file:fs::directory_iterator(data))before.insert(file.path());
            p.tap(Key::Export);int n=0;
            if(fs::is_directory(data))for(auto& file:fs::directory_iterator(data))if(!before.contains(file.path())){
                csv(file.path(),g.run,plot);n++;
            }
            check(n==1&&!g.run.writeChannels(dir/"bad.csv",t::Load,0,g.run.size()+1),
                "Export contains 101 exact rows, including both endpoints. An invalid range is rejected");
            p.noticeLeft=0.;p.gamepad=true;
            Gamepad pad;PadState state;
            auto sample=[&](){pad.apply(p,state);p.tick(1./60.);};
            auto press=[&](PadKey k){state[k]=true;sample();state[k]=false;sample();};
            sample();press(PadKey::R3);press(PadKey::Options);press(PadKey::L3);
            check(plot.zoom==0&&plot.pin<0&&g.playHead==peak&&!p.hideHUD,"R3 finds the peak, Options clears the pin and L3 returns to the full run");
            state.brake=1.;sample();state.brake=0.;sample();
            require(g.playHead==peak-1,"Controller step back");
            state.power=1.;sample();state.power=0.;sample();
            Car truth;g.run.seek(truth,peak);
            check(g.playHead==peak&&g.shown().hash()==truth.hash(),"The two triggers step back and forward by 2 ms with an exact pose");
            press(PadKey::RB);auto load=plot.group;
            press(PadKey::LB);
            state.x=-.8;sample();state.x=-.98;sample();
            require(plot.solo==3,"Left isolation");
            state.x=.99;sample();state.x=0;sample();
            check(load==t::Load&&plot.group==t::Strike&&plot.solo==-1,"Bumpers wrap group selection and stick deflections cycle both ways");
            press(PadKey::Options);press(PadKey::Left);capture("pad");
            double yaw=plot.yaw,dist=plot.distance;
            state.lookX=.82;state.y=.86;sample();state.y=state.lookX=0;sample();
            check(plot.yaw!=yaw&&plot.distance!=dist&&g.playHead==peak-250,
                "The sticks rotate and zoom the replay camera without moving the time cursor");
            press(PadKey::X);
            check(!plot.open&&p.screen==Screen::Replay,"X returns to the standard replay controls");
            press(PadKey::X);press(PadKey::A);sample();press(PadKey::Options);press(PadKey::Options);
            require(!g.playing&&plot.pin==g.playHead,"Pin pauses motion");
            press(PadKey::Y);
            check(p.screen==Screen::Replay&&g.car.hash()==hash,"A short Y press keeps the original drive");
            auto fork=g.shown().hash();
            state[PadKey::Y]=true;
            for(int i=0;i<60&&p.screen==Screen::Replay;i++){pad.apply(p,state);if(p.screen==Screen::Replay)p.tick(1./60.);}
            check(p.screen==Screen::Drive&&g.car.hash()==fork&&!g.run.size()&&g.mode==Mode::Free,
                "Holding Y starts a new free drive from the exact selected state");
            for(int i=0;i<5;i++)g.advance({});
            g.mode=Mode::Compare;g.reveal=false;
            p.tap(Key::Replay);p.tap(Key::Strip);
            require(p.screen==Screen::Drive,"Blind comparison blocks replay");
            g.mode=Mode::Free;p.tap(Key::Replay);
            check(p.screen==Screen::Replay&&!plot.open&&plot.pin<0,"Blind comparison keeps data hidden and a new replay clears the pin");
            std::cout<<"Graph checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
    return 0;
}
