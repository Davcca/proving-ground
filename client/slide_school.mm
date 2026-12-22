#include "slide_school.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include <cstdlib>

namespace pg::art {
using namespace ui;
namespace {
namespace s=slide;
const auto& recipe(int i){return builder::recipes[s::lessons[i].recipe];}
constexpr RGB panel=0x0b1218,amber=0xffbd63,good=0x72efbc,bad=0xff825e;
const char* side(int i){return i>0?"left":"right";}
string timeOrDash(double seconds){return seconds?fmt("%.3f s",seconds):"—";}
}
void SlideSchool::open(Pilot& p){
    if(!seen){
        log.load(p.game.data);
        while(index<s::count-1&&log.best[index].value==s::Score::Quick)++index;
        if(log.best[index].value==s::Score::Quick)index=0;
        seen=true;
    }
    parent=p.origin;assists=p.stationChanges;weather=p.stationWeather;
    phase=Preview;series={};model.reset();
    p.enter(Screen::School);
}
void SlideSchool::start(Pilot& p,int id,unsigned directions){
    auto plan=s::course(id,directions);
    // Keep a private run of the lane. Do not overwrite any work in the
    // editor, push a random course into Recents, or alter the saved sky.
    if(assists){
        p.game.flags^=assists;
        assists=0;p.savePreferences();
    }
    if(p.screen==Screen::Drive)p.album.book.finish(p.game);
    index=id;focus=lastSteer=0;record=complete=bestSet=false;saved=true;
    parent=Screen::Drive;
    series.begin(id);
    run.begin(id);signedTrack=plan.track;
    p.game.restart(Mode::Free,Location::Custom,true,plan.kmh,97,0,plan.suspension(),0,plan.track,plan.sky);
    p.flying=true;
    phase=Running;
    p.driveStart();
}
void SlideSchool::launch(Pilot& p,int id){
    // Draw independently, including repeats. Alternating the direction
    // would give away the next shot on the two-plate lane.
    start(p,id,arc4random_uniform(1u<<s::lessons[id].kicks));
}
void SlideSchool::enter(Pilot& p,Screen to){
    model.reset();
    if(phase==Closed||to==Screen::School)return;
    const auto& g=p.game;
    if(racing()){
        // Practice ends on an edit, takeover, reset to another course
        // or a discontinuity. A pause and a normal replay are harmless.
        if(to!=Screen::Home&&to!=Screen::Stations&&to!=Screen::Events&&
           to!=Screen::Library&&to!=Screen::Coach&&to!=Screen::Highlights&&
           (to!=Screen::Drive||(!g.retry&&g.loc==Location::Custom&&g.mode==Mode::Free&&
                  g.run.size()==run.ticks&&g.car.spec.road.track==signedTrack)))return;
    }else if(phase==Review&&(to==Screen::Replay||to==Screen::Inspect||to==Screen::Photo||
             to==Screen::Repeat||to==Screen::Lab))return;
    phase=Closed;series={};
}
void SlideSchool::observe(Pilot& p){
    auto& g=p.game;
    if(g.loc!=Location::Custom||g.mode!=Mode::Free||g.retry||g.run.size()!=run.ticks+1){
        phase=Closed;series={};return;
    }
    if(run.ticks>0&&g.run.applied(run.ticks).steer!=g.run.applied(run.ticks-1).steer)
        lastSteer=run.ticks;
    run.sample(g.car,g.passage);
    if(!run.finished)return;
    record=log.award(index,run.score);
    complete=series.add(index,run.score);
    bestSet=complete&&log.award(s::set,series.total);
    if((record||bestSet)&&!g.data.empty())saved=log.save(g.data);
    focus=run.started>1&&(!run.moves[1].recovery||!run.moves[1].timely())?1:0;
    phase=Result;p.enter(Screen::School);
}
void SlideSchool::back(Pilot& p){
    if(phase==Review){
        phase=Result;p.resetFrame();p.enter(Screen::School);return;
    }
    if(phase==Result){
        phase=Preview;model.reset();p.hits.clear();
        if(run.score.value)index=(index+1)%s::count;
        return;
    }
    p.station=buildFirst;
    p.enter(Screen::Stations);
    p.origin=parent;p.stationChanges=assists;p.stationWeather=weather;
}
int SlideSchool::cursor()const{
    return std::max(0,int(std::lround((run.moves[focus].impact-.48)/spec::tick)));
}
bool SlideSchool::adjustable()const{
    return phase==Result&&run.moves[focus].first&&lastSteer>cursor();
}
void SlideSchool::key(Pilot& p,Key k){
    if(k==Key::Back||k==Key::Reverse){back(p);return;}
    if(phase==Preview&&k>=Key::One&&k<=Key::Three){
        index=int(k)-int(Key::One);model.reset();p.hits.clear();return;
    }
    if(k==Key::Accept){
        launch(p,phase==Result&&run.score.value?(index+1)%s::count:index);return;
    }
    if(k==Key::Reset){
        series={};launch(p,phase==Result?index:0);return;
    }
    bool prev=k==Key::Up||k==Key::Left;
    if(prev||k==Key::Right||k==Key::Down){
        if(phase==Preview)index=(index+(prev?s::count-1:1))%s::count;
        else if(run.started>1)focus=1-focus;
        p.hits.clear();model.reset();return;
    }
    bool compare=k==Key::W&&adjustable();
    if((k==Key::Space||k==Key::Replay||compare)&&phase==Result){
        auto& g=p.game;
        g.review(true);
        if(!g.reviewing)return;
        g.seek(cursor());
        g.playback=.5;g.playing=true;
        phase=Review;p.plot.open=false;p.resetFrame();p.enter(Screen::Replay);
        if(compare){
            auto& ex=p.experiment;
            ex.open(p);
            if(p.screen==Screen::Repeat&&ex.source.lastSteer>ex.source.event){
                ex.select(variation::SteerTime);
                ex.source.timingFrom=ex.source.event;
            }
        }
    }
}
void SlideSchool::frame(Pilot& p,Frame& f,double){
    const bool show=phase==Result&&run.started;
    if(!model){
        model=std::make_shared<Game>();model->setup=p.game.setup;
        auto plan=s::course(index,0);
        model->restart(Mode::Free,Location::Custom,true,plan.kmh,97,0,plan.suspension(),0,plan.track,plan.sky);
        if(show){
            int tick=int(std::lround((run.moves[focus].impact+.16)/spec::tick));
            p.game.run.seek(model->car,clamp(tick,0,p.game.run.size()));
        }else model->car.place({builder::begin+11.85,builder::center,0},0.,0.);
    }
    const auto& car=model->car;
    f.preview=model;f.interpolated=sample(car);
    f.inspection=true;f.garage=false;f.mirror=false;f.lamps=false;
    f.concealPlates=true;
    auto centre=car.frame()*V{1.25,0.,.56};
    V cam=show?V{-4.77,-4.55,4.2}:V{-4.7,-5.24,3.8};
    double size=std::min(1.11,p.width/1600.);
    double scale=size*900./p.height;
    // Leave room for the lesson list and the reaction graph.
    V across=unit(cross(-cam,Z));
    V target=centre-across*2.39-Z*((show?1.52:.5)/size);
    f.camera={target+cam,target,Z,2.*std::atan(.46/scale)/deg};
    f.camera.view=5;
}

void SlideSchool::gauge(Pilot& p)const{
    const auto& car=p.game.car;
    const auto& a=car.state;
    auto pose=car.frame();
    double drift=pose.p.y+pose.r.a.y*spec::base*.5-builder::center;
    constexpr double x=39,w=329.,mid=x+w*.5,half=w*.5-21;
    const double y=p.height-202.;
    rect(x,y,w,161,panel,.86,10);
    text("Input",x+19,y+23,15.7,ice,Bold);
    text("Rack",x+86,y+23,15.7,white,Bold);
    auto amount=[](double v){
        int pc=int(std::lround(100.*v));
        return pc?fmt("%d%%  %s",abs(pc),pc>0?"L":"R"):std::string{"0%"};
    };
    text(amount(a.inputs.steer),x+w-105,y+23,15.7,ice,Digits,1);
    text(amount(a.rack.travel/spec::rackLimit),x+w-19,y+23,15.7,white,Digits,1);
    auto scale=[&](double v,double limit){
        rect(mid-half,v-2,2*half,4,white,.21,2.);
        rect(mid-limit*half,v-3,2*limit*half,6,ice,.65,2.);
        rect(mid-1,v-8,2,16,white,.65);
    };
    scale(y+52,s::deadband);
    auto marker=[&](double v,double value,RGB tone){
        double u=mid-half*clamp(value,-1.,1.);
        circle(u,v,6.3,panel);circle(u,v,4.7,tone);
    };
    marker(y+48,a.inputs.steer,ice);
    marker(y+57,a.rack.travel/spec::rackLimit,white);
    text("Lane centre",x+19,y+86,15.7,muted,Medium);
    RGB tint=abs(drift)<=1.?ice:amber;
    text(abs(drift)<.005?"0.00 m":fmt("%.2f m  %s",abs(drift),drift>0?"L":"R"),x+w-19,y+86,16.,tint,Digits,1);
    scale(y+114,1./builder::half);
    marker(y+114,drift/builder::half,tint);
    text("L",x+18,y+139,14.,muted,Bold);
    text("Target   ±1 m",mid,y+139,14.,muted,Medium,.5);
    text("R",x+w-18,y+139,14.,muted,Bold,1);
}
void SlideSchool::readout(Pilot& p)const{
    const auto& g=p.game;
    const auto& a=g.car.state;
    const auto& l=s::lessons[index];
    const auto& pass=g.passage;
    constexpr double x=39,y=26,w=429;
    rect(x,y,w,157,panel,.86,10);
    text("SLIDE SCHOOL",x+17,y+22,13.4,ice,Heavy,0,1.3);
    text(l.name,x+155,y+22,16.,white,Bold);
    text(fmt("%d / %d gates",run.gates,run.needed),x+w-17,y+22,16.,muted,Digits,1);
    rect(x+17,y+40,w-34,1,white,.16);
    bool next=run.started<l.kicks;
    if(next&&(!run.started||run.moves[run.started-1].recovery)){
        int bay=run.started?4:0;
        double distance=builder::begin+builder::length*bay+kick::entry-g.car.frame().p.x;
        bool steer=std::abs(a.inputs.steer)>s::deadband;
        text(steer?"Centre your wheel":"Watch the rear tires",x+17,y+70,23,steer?amber:white,Bold);
        text(fmt("%.0f m",max(0.,distance)),x+w-17,y+70,22,white,Digits,1);
        text("Steer with the slide, then unwind.",x+17,y+102,17,muted,Medium);
        text(fmt("Kick %d of %d    /    Direction hidden",run.started+1,l.kicks),x+17,y+131,16,ice,Medium);
    }else if(run.started){
        const auto& move=run.moves[run.started-1];
        bool held=move.recovery>0.;
        bool same=move.first==move.side;
        int hold=pass.recovery.at[move.bay].steady;
        string title=held?"Recovered":hold?"Hold steady":fmt("Rear kicked %s",side(move.side));
        text(title,x+17,y+70,23,held?good:hold?ice:amber,Bold);
        text(fmt("%.3f s",held?move.recovery:a.clock-move.impact),x+w-17,y+70,21,white,Digits,1);
        rect(x+17,y+94,w-34,3,white,.23,1.);
        if(hold)rect(x+17,y+94,(w-34)*hold/150.,3,ice,1,1.);
        string label=move.early?"Steering before the kick":move.first?
            fmt("First move  %s    /    %d ms",side(move.first),move.delayMS()):"Steer with the rear slide";
        text(label,x+17,y+117,17,same&&!move.early?white:amber,Medium);
        text(held?"Finish between the gates":"Centre the car and unwind smoothly",x+17,y+139,15.2,muted,Medium);
    }
}
namespace {
void button(Pilot& p,double x,double y,double w,Key key,const string& name,bool fill=false){
    rect(x,y-25,w,50,fill?accent:white,fill?1.:.09,7.);
    text(name,x+w*.5,y,17.4,white,Bold,.5,0,1.,w-18);
    p.hit(x,y-25,w,50,Click::KeyAction,int(key));
}
void rank(double x,double y,int grade){
    for(int i=1;i<=3;++i){
        double u=x+18*(i-1);
        polygon({{u,y+10},{u+9,y-10},{u+21,y-10},{u+12,y+10}},
                grade>=i?(grade==3?ice:white):white,grade>=i?1.:.15);
    }
}
string bestOf(s::Score best){
    return best.value?fmt("%s    %.3f s",s::grades[best.value],best.seconds):"No finish yet";
}
string note(const s::Run& run,int focus){
    if(run.doubled)return "You fired a plate twice. Keep moving forward through the lane.";
    if(!run.started)return "Coast straight into the first plate. Let the rear tires trigger it.";
    auto& m=run.moves[focus];
    if(m.early)return "Hold the stick at centre for 0.20 s before the kick. Wait for the rear to move.";
    if(!m.first)return fmt("The rear moved %s. Steer %s briefly, then bring the wheel back.",side(m.side),side(m.side));
    if(m.first!=m.side)return fmt("Your first input was %s. Follow the rear %s before you unwind.",side(m.first),side(m.side));
    if(m.slow)return "Try coasting in. Braking before the plate cost you entry speed.";
    if(!m.recovery){
        if(m.delayMS()>s::fastMS)return "React sooner. The first correction arrived more than half a second after the kick.";
        if(m.yaw>25.)return "The car rotated past 25°. Start sooner and ease off as the rotation slows.";
        return "Right first move. Bring the car within 1 m of centre and hold a straight line.";
    }
    if(run.started<s::lessons[run.id].kicks)return "One save down. Stay inside the lane and line up for the second plate.";
    if(!run.score.value)return "Slide caught. Stay between the markings through the end of the lane.";
    if(run.gates!=run.needed)return "Recovery complete. Aim through the centre of each gate to earn Clean.";
    if(!m.timely())return "You caught it. Start steering within 0.50 s for a Quick finish.";
    if(run.score.value<s::Score::Quick)return "Check the other kick. Both first moves count toward Quick.";
    return "On time and in the right direction. Try to settle the car in less time.";
}
void graph(const s::Run& run,int focus,double x,double y,double w){
    const auto& m=run.moves[focus];
    double before=m.side?m.impact-.5:0.;
    double range=m.side?max(3.,m.recovery+.82):max(1.,run.ticks*spec::tick);
    if(run.started>focus+1)range=min(range,run.moves[focus+1].impact-before);
    auto at=[&](double t){return x+w*sat((t-before)/range);};
    constexpr double amp=60.;
    double angle=4.;
    for(auto& q:run.trace)if(q.time>=before&&q.time<=before+range)angle=max(angle,abs(q.yaw));
    angle=5.*ceil(angle/5.);
    for(int i=-1;i<=1;i++)rect(x,y+amp*i,w,1.,white,i?.11:.26);
    for(double dt=0.;dt<=range;dt+=range>8.?2.:range>4.?1.:.5){
        double u=x+w*dt/range;
        rect(u,y-amp,1,2*amp,white,.09);
        text(fmt("%+.1f",dt+before-m.impact),u,y+amp+20,13.8,muted,Digits,.5);
    }
    if(m.side){
        rect(at(m.impact),y-amp,w*kick::strike/range,2*amp,amber,.17);
        rect(at(m.impact),y-amp,2,2*amp,amber,.9);
        if(m.first&&m.when<=before+range)rect(at(m.when),y-amp,2,amp*2,ice,.65);
        if(m.recovery)rect(at(m.impact+m.recovery),y-amp,2,amp*2,white,.8);
    }
    std::vector<V> steer,heading;
    for(auto& q:run.trace)if(q.time>=before&&q.time<=before+range){
        steer.push_back({at(q.time),y-amp*clamp(q.steer,-1.,1.)});
        heading.push_back({at(q.time),y-amp*q.yaw/angle});
    }
    if(heading.size()>1){
        stroke(heading,white,2.2);stroke(steer,ice,2.8);
    }
    double v=y-amp-28;
    text("Steering   ±100%",x,v,16.3,ice,Bold);
    text(fmt("Heading   ±%.0f°",angle),x+189,v,16.3,white,Bold);
    text("Plate",x+368,v,16.3,amber,Bold);
    text("Left is up    /    Seconds from kick",x+w,v,15.2,muted,Medium,1);
}
}
void SlideSchool::draw(Pilot& p)const{
    const bool pad=p.padHints(),show=phase==Result;
    const auto& l=s::lessons[index];
    const auto& lane=recipe(index);
    double W=p.width,H=p.height,x=62,r=W-x,bottom=H-62.;
    double y=(H-900.)*.5;
    const double split=574.;
    gradient(0,0,W,H,panel,panel,.69,.07);
    gradient(0,0,W*.78,H,panel,panel,1.,0.);
    gradient(0,H-401.,W,401.,panel,panel,0.,1.,true);
    rect(0,0,W,88.,panel,.93);
    emblem(x,23,42);
    text("PROVING GROUND",x+60,45,17.4,white,Heavy,0,1.6);
    text("/    BUILD    /    SLIDE SCHOOL",x+278,45,16.3,muted,Bold,0,1.1);
    button(p,r-180,45,180,Key::Back,show?(pad?"B    Exercises":"ESC    Exercises"):(pad?"B    Build":"ESC    Build"));
    text(fmt("%02d    /    %02d",index+1,s::count),r-214,45,17.7,muted,Mono,1);
    rect(0,H-112,W,112,panel,.96);
    rect(x,H-112,W-2*x,1.,white,.16);
    if(!show){
        text("Slide school",x,y+159,51,white,Bold,0,-1.47);
        text("You choose the course. The plate chooses a side.",x+2,y+209,19.,muted,Medium);
        for(int i=0;i<s::count;++i){
            auto& lesson=s::lessons[i];
            bool pick=i==index;
            double cy=y+300.+96.*i;
            rect(x,cy-41,485,83,pick?accent:panel,pick?1.:.77,9);
            text(fmt("%02d",i+1),x+20,cy,20.,pick?white:ice,Mono);
            text(lesson.name,x+78,cy-14,22,white,Bold);
            text(bestOf(log.best[i]),x+78,cy+14,16,pick?white:muted,Digits);
            text(fmt("%d km/h",recipe(i).speed),x+375,cy,17,white,Digits,1);
            rank(x+399,cy,log.best[i].value);
            p.hit(x,cy-41,485,83,Click::KeyAction,int(Key::One)+i);
        }
        text("BEST SET",x+2,y+566,14,muted,Bold,0,1.);
        text(log.best[s::set].value?bestOf(log.best[s::set]):"Finish all three in order",x+140,y+566,18.3,white,Medium);
        rect(x,y+601,485,145,panel,.7,9.);
        auto tier=[&](int i,const char* name,const char* what){
            double cy=y+633.+i*40.;
            text(name,x+20,cy,17.3,i==2?ice:white,Bold);
            text(what,x+103,cy,16.,muted,Medium,0,0,1.,362);
        };
        tier(0,"Held","Catch each slide and finish.");
        tier(1,"Clean","Clear every gate as well.");
        tier(2,"Quick","Add a correct first input within 0.50 s.");
        double bx=split+44.,by=H-251.,span=r-bx;
        rect(bx-19.,by-20.,span+19.,135,panel,.85,10);
        text(fmt("%d km/h    /    %d %s    /    Your car",lane.speed,l.kicks,l.kicks>1?"kicks":"kick"),
             bx,by+10,17,ice,Bold);
        text("Coast in. Steer where the rear moves.",bx,by+48,25.2,white,Bold,0,-.52,1,span-22);
        text(l.hint,bx,by+85,17.7,muted,Medium,0,0,1,span-22);
        button(p,r-276.,bottom,276,Key::Accept,pad?"A     Start exercise   ›":"RETURN     Start exercise   ›",true);
        button(p,r-522.,bottom,229,Key::Reset,pad?"Y    Start all three":"R    Start all three");
        text("↑ ↓    Choose exercise",x,bottom,17.5,white,Medium);
        text(pad?"Hold centre for 0.20 s before the kick.":"Use short taps. Hold centre for 0.20 s before the kick.",
             x+232,bottom,17,muted,Medium,0,0,1.,r-540.-x-232.);
        return;
    }
    const auto& m=run.moves[focus];
    text(fmt("EXERCISE %02d     /     %s",index+1,l.name),x,y+142,17.6,muted,Bold,0,.7);
    text(s::grades[run.score.value],x,y+208,59,white,Bold,0,-1.4);
    rank(x+364,y+209,run.score.value);
    string status=!saved?"Could not save your best":bestSet?"New best set":record?"New personal best":
        complete?"Set complete":series.next?fmt("Set   %d of 3",series.next):"Slide school";
    text(status,x+1,y+264,20,!saved?bad:ice,Bold);
    auto line=[&](int i,string name,string value,RGB tone=white){
        double cy=y+326.+i*50.;
        text(name,x,cy,17.6,muted,Medium);
        text(value,x+426,cy,19.5,tone,Digits,1);
        rect(x,cy+24,426,1,white,.14);
    };
    line(0,run.started>1?"Both recoveries":"Recovery",timeOrDash(run.score.seconds?run.score.seconds:m.recovery));
    line(1,"Clean gates",fmt("%d / %d",run.gates,run.needed));
    line(2,"Personal best",bestOf(log.best[index]));
    if(complete)line(3,"Three in a row",bestOf(series.total),ice);
    else line(3,"At the plate",m.side?fmt("%.1f km/h",m.speed):"—");
    rect(0,H-389,W,277,panel,.91);
    double top=H-350.;
    bool both=run.started>1;
    text(both?fmt("Kick   %d / %d",focus+1,run.started):"Your response",x,top,21,white,Bold);
    if(both){
        button(p,x+206,top,79,Key::Left,"‹   1");
        button(p,x+298,top,79,Key::Right,"2   ›");
    }
    text(m.side?fmt("Rear  %s     /     First input  %s",side(m.side),m.first?side(m.first):"—"):"No rear contact",
         x,top+54,17.3,muted,Medium);
    auto t=m.early?"Early":m.first?fmt("%d ms",m.delayMS()):"—";
    text(t,x,top+119,45,m.timely()?ice:amber,Bold,0,-1.1);
    text(fmt("Peak yaw    %.1f°",m.yaw),x+213,top+108,16.7,white,Digits);
    text(fmt("Recovered   %s",timeOrDash(m.recovery).c_str()),x+213,top+135,16.7,white,Digits);
    graph(run,focus,split-14,top+84,r-split-5);
    text(note(run,focus),x,top+205,18.2,white,Medium,0,0,1.,r-x-390.);
    text("Steering threshold   ±6%    /    Hold   0.30 s",r,top+205,15.2,muted,Medium,1);
    string next=run.score.value?index==s::count-1?"Start a new set":fmt("Next    %s",s::lessons[index+1].name):"Try again";
    button(p,r-304,bottom,304,Key::Accept,(pad?"A    ":"RETURN    ")+next+"   ›",true);
    if(run.score.value)button(p,r-512,bottom,188,Key::Reset,pad?"Y    Try again":"R    Try again");
    button(p,x,bottom,243,Key::Space,pad?"X    Watch at 0.5×":"SPACE    Watch at 0.5×");
    if(adjustable())button(p,x+258,bottom,208,Key::W,pad?"L3   Change timing":"W    Change timing");
    if(both)text("←  →    Kick",x+487,bottom,16.3,muted,Medium);
}
} // namespace pg::art
