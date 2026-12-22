#include "retry_view.hpp"
#include "pilot.hpp"
#include "circuit_view.hpp"
#include "draw.hpp"
#include <mutex>
#include <algorithm>
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB ink=0x091118,soft=0x97b1c2,amber=0xffbb64;
using K=Key;
using M=photo::Moments;
constexpr int columns=360;
using Reading=std::array<double,3>;
Reading signals(const Recording& run,int t){
    auto load=run.channels(t,telemetry::Load);
    auto spin=run.channels(t,telemetry::Spin);
    auto scrub=run.channels(t,telemetry::Scrub);
    double peak=0.,slip=0.;
    for(int k=0;k<4;k++){
        peak=max(peak,double(load[k]));
        if(load[k]>.06)slip=max(slip,sq(double(spin[k]))+sq(double(scrub[k])));
    }
    return {peak,std::sqrt(slip),run.channels(t,telemetry::Strike)[0]};
}
}
struct RetryPicker::Chart {
    // Bin maxima retain brief strikes and load spikes in a long drive.
    std::array<Reading,columns+1> peaks{};
    void read(const Recording& run,int lo,int hi){
        for(int i=0;i<=columns;i++){
            int first=lo+(hi-lo)*i/columns;
            int last=i==columns?hi:max(first,lo+(hi-lo)*(i+1)/columns-1);
            for(int t=first;t<=last;t++){
                auto a=signals(run,t);
                for(int k=0;k<3;k++)peaks[i][k]=max(peaks[i][k],a[k]);
            }
        }
    }
};
struct RetryPicker::Job {
    RetrySource source;
    std::atomic<int> wanted{-1};
    std::mutex guard;
    bool running=false,error=false;
    std::shared_ptr<RestartPoint> ready;
    M events;
    std::shared_ptr<Chart> chart;
    void perform(){
        // One reader of the pinned, immutable recording. Superseded
        // requests are abandoned inside the 500 Hz reconstruction loop.
        for(;;){
            const int tick=wanted.load(std::memory_order_relaxed);
            if(tick<0)return;
            auto next=source.solve(tick,&wanted);
            bool analyze=false;
            {
                std::lock_guard lock(guard);
                if(wanted.load()!=tick)continue;
                ready=std::move(next);error=!ready;
                analyze=!events.ready;
                if(!analyze){running=false;return;}
            }
            // Long drives can take a moment to inspect. Make the first
            // preview available to the player before scanning for events.
            M stats;
            if(wanted.load()<0)return;
            stats.read(*source.drive,0);
            if(wanted.load()<0)return;
            auto summary=std::make_shared<Chart>();
            summary->read(*source.drive,0,source.drive->size());
            std::lock_guard lock(guard);
            chart=std::move(summary);events=stats;
            if(wanted.load()==tick&&ready){running=false;return;}
            if(wanted.load()==tick&&error){running=false;return;}
        }
    }
};
void RetryPicker::open(Pilot& p){
    auto& g=p.game;
    if(active()||p.shelf.busy()||(p.screen!=Screen::Pause&&p.screen!=Screen::Drive))return;
    if(g.retry){
        if(p.screen==Screen::Drive){p.enter(Screen::Pause);return;}
        if(g.originalDrive()){
            p.rig.reset();p.previous=sample(g.car);p.accumulator=0;p.cursor=0;
            if(g.canRepeatBed())p.editor.readTracks(g);
            p.noticeLeft=g.noticeTime;
        }
        return;
    }
    auto source=g.choices();
    if(!source.drive){
        p.notify(g.mode==Mode::Free&&!g.match.drive?"Drive a little further first":"Retry points are for solo free drive");
        return;
    }
    job=std::make_shared<Job>();job->source=std::move(source);
    end=g.run.size();paused=p.screen==Screen::Pause;cursor=p.cursor;
    view=p.config.view;zoom=0;
    g.playing=false;g.reviewing=true;g.replay=g.car;g.playHead=end;
    p.enter(Screen::Replay);
    hidden=p.hideHUD;p.hideHUD=false;p.plot.open=false;
    p.noticeLeft=0;
    jump(p,end-1500);
}
void RetryPicker::close(Pilot& p){
    if(job)job->wanted=-1;
    p.config.view=view;p.hideHUD=hidden;
    job.reset();preview.reset();chart.reset();series=-1;cues.clear();
    pending=error=false;
}
std::pair<int,int> RetryPicker::range()const{
    const int span=zoom==2?100:zoom==1?2000:end;
    const int lo=clamp(center-span/2,0,max(0,end-span));
    return {lo,min(end,lo+span)};
}
void RetryPicker::jump(Pilot& p,int k){
    if(!active()||pending)return;
    const auto [low,high]=range();
    position=clamp(k,0,end-1);
    if(position<low||position>high)center=position;
    if(position==job->wanted&&!error)return;
    {
        std::lock_guard lock(job->guard);
        job->wanted=position;
        job->ready.reset();preview.reset();
        job->error=error=false;
        if(job->running)return;
        job->running=true;
    }
    auto work=job;
    if(!p.asynchronous){work->perform();update(p);return;}
    NSThread* worker=[[NSThread alloc]initWithBlock:^{@autoreleasepool{work->perform();}}];
    worker.name=@"Free drive retry";
    worker.stackSize=8*1024*1024;
    worker.qualityOfService=NSQualityOfServiceUserInitiated;
    [worker start];
}
void RetryPicker::pick(Pilot& p,double fraction){
    auto [lo,hi]=range();
    jump(p,lo+int(std::round(sat(fraction)*(hi-lo))));
}
void RetryPicker::update(Pilot& p){
    if(!active())return;
    std::shared_ptr<RestartPoint> next;
    M events;
    {
        std::lock_guard lock(job->guard);
        if(cues.empty()){events=job->events;chart=job->chart;}
        next=job->ready;
        error=job->error;
    }
    if(events.ready){
        if(series<0)series=events.at[M::Hit]>=0?2:events.flight<5&&events.slide>1.?1:0;
        auto cue=[&](int t,const char* label){
            if(t>=0&&t<end)cues.push_back({t,label});
        };
        cue(0,"Start");
        cue(events.at[M::Hit]-500,"1 s to contact");
        cue(events.at[M::Jump]-500,"1 s to takeoff");
        cue(events.at[M::Jump],"Takeoff");
        cue(events.at[M::Landing],"Landing");
        cue(events.at[M::Slide],"Most slip");
        cue(events.at[M::Load],"Peak load");
        cue(events.at[M::Hit],"Contact");
        cue(end-1500,"3 s back");
        std::stable_sort(cues.begin(),cues.end(),[](auto a,auto b){return a.position<b.position;});
        cues.erase(std::unique(cues.begin(),cues.end(),[](auto a,auto b){return a.position==b.position;}),cues.end());
    }
    if(error||!p.active)pending=false;
    if(next&&next!=preview&&next->prefix.size()==position){
        preview=std::move(next);
        auto& g=p.game;
        g.replay=preview->car;g.playHead=position;
        p.previous=sample(g.replay);p.accumulator=0;
        p.rig.cut=true;
    }
    if(pending&&preview)setPoint(p);
}
void RetryPicker::setPoint(Pilot& p){
    if(error||!active()||!p.active)return;
    if(!preview){pending=true;return;}
    if(!p.game.setRetry(std::move(preview))){error=true;pending=false;return;}
    close(p);
    p.driveStart();
}
void RetryPicker::key(Pilot& p,Key k){
    if(k==K::Back||k==K::Rewind){p.enter(paused?Screen::Pause:Screen::Drive,cursor);return;}
    if(pending)return;
    if(k==K::Accept){setPoint(p);return;}
    if(k==K::Reset){zoom=end<=100?0:zoom==0&&end<=2000?2:(zoom+1)%3;center=position;return;}
    if(k==K::Space||k==K::Camera){p.config.view=(p.config.view+1)%5;p.rig.reset();return;}
    if(k==K::Up||k==K::Down){series=(max(series,0)+(k==K::Up?1:2))%3;return;}
    if(k==K::Left||k==K::Right){
        int step=zoom==2?5:zoom==1?50:250;
        jump(p,position+(k==K::Left?-step:step));
    }
    if(k==K::FrameBack||k==K::FrameNext)jump(p,position+(k==K::FrameBack?-1:1));
    if(cues.empty())return;
    if(k==K::PaintMinus){
        for(auto it=cues.rbegin();it!=cues.rend();++it)if(it->position<position){jump(p,it->position);return;}
        jump(p,cues.back().position);
    }else if(k==K::PaintPlus){
        for(auto c:cues)if(c.position>position){jump(p,c.position);return;}
        jump(p,cues.front().position);
    }
}
void RetryPicker::draw(Pilot& p){
    const double w=p.width,h=p.height,x=62.,y=h-260;
    const auto& run=p.game.run;
    const bool pad=p.padHints();
    auto [lo,hi]=range();
    gradient(0,y-76,w,76,ink,ink,0,.91,true);
    rect(0,y,w,h-y,ink,.945);
    text("FREE DRIVE    /    PRACTICE",x,y+18,14,ice,Bold,0,1.35);
    text("Retry point",x,y+54,35,white,Bold,0,-.8);
    auto label=[&](const char* title,double pos,string value,RGB shade=white){
        text(title,pos,y+20,14,soft,Bold,0,1.);
        text(value,pos,y+54,26,shade,Digits);
    };
    label("TIME",x+242,lapview::timeText(position));
    label("SPEED",x+442,fmt("%.1f km/h",run.speedAt(position)*3.6),ice);
    string event;
    for(auto& c:cues)if(c.position==position)event=c.title;
    if(event.empty())event=fmt("%.3f s back",(end-position)*spec::tick);
    text(error?"RECONSTRUCTION FAILED":!preview?"FINDING POINT…":"SELECTED",x+629,y+20,14,soft,Bold,0,.95);
    text(event,x+629,y+54,24,amber,Bold,0,0,1,w-1090.);
    auto button=[&](double pos,double row,double width,string title,Key action,bool main=false){
        rect(pos,row-21,width,42,main?ice:white,main?.99:.08,7);
        text(title,pos+width*.5,row,16,main?ink:white,Bold,.5,0,1,width-18);
        p.hit(pos,row-21,width,42,Click::KeyAction,int(action));
    };
    button(w-x-326,y+43,118,pad?"B    Cancel":"Esc   Cancel",K::Back);
    button(w-x-194,y+43,194,pending?"Preparing…":pad?"A    Start here":"Return    Start here",K::Accept,true);
    auto now=[&](int k){return x+(w-2*x)*double(k-lo)/(hi-lo);};
    constexpr int n=columns;
    const double top=y+86,bottom=y+151;
    rect(x,top,w-2*x,bottom-top,white,.056,4);
    for(int k=1;k<10;++k)rect(x+(w-2*x)*k/10.,top,1,bottom-top,white,.09);
    std::array<double,n+1> kmh{};
    double ceiling=10.;
    for(int i=0;i<=n;++i){
        kmh[i]=run.speedAt(lo+(hi-lo)*i/n)*3.6;
        ceiling=max(ceiling,kmh[i]);
    }
    std::vector<V> line;
    for(int i=0;i<=n;++i)
        line.push_back({x+(w-2*x)*i/n,bottom-5-(bottom-top-12)*kmh[i]/ceiling});
    if(chart){
        Chart detail;
        if(zoom)detail.read(run,lo,hi);
        auto& peaks=zoom?detail.peaks:chart->peaks;
        double scale=series==0?6.:1.;
        for(auto& col:peaks)scale=max(scale,col[series]);
        std::vector<V> signal;
        for(int i=0;i<=n;++i)
            signal.push_back({x+(w-2*x)*i/n,bottom-4-(bottom-top-14)*peaks[i][series]/scale});
        stroke(signal,amber,2.,.88);
    }
    stroke(line,ice,2.,.84);
    for(auto& c:cues){
        if(c.position<lo||c.position>hi)continue;
        double a=now(c.position);
        rect(a-.5,top,1,bottom-top,amber,.40);
        circle(a,top+3,4,amber);
    }
    double tick=now(position);
    if(chart){
        double value=signals(run,position)[series];
        const char* title=series==0?"Load":series==1?"Slip":"Body";
        double left=w-x-568.;
        rect(left,h-60,191,42,amber,.12,7);
        text(fmt("↑   %s   %.1f %s",title,value,series==1?"m/s":"kN"),left+95,h-39,16,amber,Bold,.5,0,1,178);
        p.hit(left,h-60,191,42,Click::KeyAction,int(K::Up));
    }
    rect(tick,top,w-x-tick,bottom-top,ink,.28);
    rect(tick-1.25,top-5,2.5,bottom-top+9,white);
    circle(tick,bottom,6,white);
    p.scrubX=x;p.scrubW=w-2*x;
    p.hit(x-6,top-8,p.scrubW+12,bottom-top+22,Click::Seek);
    text(lapview::timeText(lo),x,y+171,14,soft,Digits);
    text("The original drive stays available in Pause. Practice doesn’t earn medals.",w*.5,y+174,16,muted,Medium,.5);
    text(lapview::timeText(hi),w-x,y+171,14,soft,Digits,1);
    double a=x;
    auto pair=[&](const char* left,const char* right,string title,Key back,Key next,double width){
        button(a,h-39,46,left,back);
        button(a+52,h-39,46,right,next);
        text(title,a+110,h-39,16,muted,Medium);
        a+=width;
    };
    pair("←","→",zoom==2?"10 ms":zoom==1?"0.1 s":"0.5 s",K::Left,K::Right,210);
    pair(pad?"LT":",",pad?"RT":".","2 ms",K::FrameBack,K::FrameNext,208);
    pair(pad?"LB":"[",pad?"RB":"]","Events",K::PaintMinus,K::PaintPlus,216);
    button(w-x-363,h-39,184,string(pad?"Y    ":"R    ")+(zoom==2?"Full drive":zoom==1||end<=2000?"Zoom to 0.2 s":"Zoom to 4 s"),K::Reset);
    button(w-x-165,h-39,165,pad?"X    Camera":"Space    Camera",K::Space);
}
} // namespace pg::art
