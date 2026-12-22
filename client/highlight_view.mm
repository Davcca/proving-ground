#include "pilot.hpp"
#include "marker_rigid.hpp"
#include "draw.hpp"
#include <ctime>
#include <future>
namespace pg::art {
using namespace ui;
namespace h=pg::highlights;
namespace {
constexpr RGB ink=0x091116,pale=0xd7e2e4,dim=0x9cadb6,slab=0x283941,amber=0xffbd73;
std::string value(h::Kind k,double v){
    auto& q=h::goals[k];
    return fmt("%.*f%s%s",q.digits,v,q.unit[0]=='%'?"":" ",q.unit);
}
std::string date(int64_t at){
    std::time_t clock=at;std::tm wall{};char text[60]{};
    if(!localtime_r(&clock,&wall)||!std::strftime(text,sizeof text,"%d %b %Y    %H:%M",&wall))return "";
    return text;
}
template<class T> void run(const std::shared_ptr<T>& owner,bool async,bool read){
    if(!async){owner->run();return;}
    auto job=owner;
    NSThread* worker=[[NSThread alloc]initWithBlock:^{@autoreleasepool{job->run();}}];
    worker.stackSize=8*1024*1024;
    worker.name=read?@"Highlight preview":@"Highlight save";
    worker.qualityOfService=read?NSQualityOfServiceUserInitiated:NSQualityOfServiceUtility;
    [worker start];
}
}
struct HighlightView::Writer {
    fs::path data;
    h::Request request;
    h::Entry saved;
    std::promise<void> ended;
    std::atomic<bool> done=false;
    void run(){
        try{saved=request.save(data);}catch(const std::exception&){saved={};}
        done.store(true,std::memory_order_release);ended.set_value();
    }
};
struct HighlightView::Reader {
    fs::path path;
    h::Entry record;
    library::Progress progress;
    std::promise<void> ended;
    std::shared_ptr<Game> game;
    std::atomic<bool> done=false;
    void run(){
        try{
            if(!progress.cancel){
                auto drive=std::make_shared<Game>();
                if(drive->loadSlot(path,&progress)&&!progress.cancel&&
                   drive->run.size()==record.slot.steps&&
                   library::describe(path,true).info.seal==record.slot.info.seal){
                    drive->review(true);drive->seek(record.cue);
                    drive->ghostOn=false;drive->playing=false;drive->playback=.25;
                    if(!progress.cancel&&drive->reviewing)game=std::move(drive);
                }
            }
        }catch(const std::exception&){game.reset();}
        done.store(true,std::memory_order_release);ended.set_value();
    }
};
void HighlightView::abandon(){
    if(reading)reading->progress.cancel=true;
    scene.reset();invalid=watchRequested=false;
}
void HighlightView::finish(){
    abandon();
    if(reading){reading->ended.get_future().wait();reading.reset();}
    if(writing){
        writing->ended.get_future().wait();
        book.complete(writing->request,writing->saved);writing.reset();
    }
    while(auto request=book.take()){
        Writer job;job.data=book.base;job.request=std::move(*request);job.run();
        book.complete(job.request,job.saved);
    }
}
void HighlightView::receive(Pilot& p){
    auto k=writing->request.kind;
    bool ok=writing->saved.good();
    book.complete(writing->request,writing->saved);writing.reset();
    p.lastMenu=-1;
    if(ok&&p.screen==Screen::Highlights&&k==choice){
        bool watch=watchRequested;select(p,k);watchRequested=watch;
    }
    if(focus!=k&&!book.working(k)&&p.screen==Screen::Drive&&book.enabled&&
       !p.hideHUD&&p.noticeLeft<=0.&&p.game.mode==Mode::Free&&!p.game.blind()&&!p.monitor){
        if(ok)p.notify(fmt("Highlight    /    %s     %s",h::goals[k].title,value(k,book.entries[k].score).c_str()),2.);
        else p.notify("Highlight could not be saved. Check free disk space.",3.);
    }
}
void HighlightView::update(Pilot& p){
    if(writing&&writing->done.load(std::memory_order_acquire))receive(p);
    if(!writing){
        if(auto claim=book.take()){
            writing=std::make_shared<Writer>();
            writing->data=book.base;writing->request=std::move(*claim);
            run(writing,p.asynchronous,false);
            if(!p.asynchronous)receive(p);
        }
    }
    // At most one preview solve at a time. A fast sweep over rows
    // drops intermediate requests, including completed cancelled reads.
    if(reading&&reading->done.load(std::memory_order_acquire)){
        if(!reading->progress.cancel&&p.screen==Screen::Highlights){
            scene=std::move(reading->game);
            invalid=!scene;
            if(invalid)watchRequested=false;
        }
        reading.reset();
    }
    if(p.screen!=Screen::Highlights||!p.active)return;
    if(!scene&&!reading&&!invalid&&(p.time>=delay||watchRequested))load(p);
    if(scene&&watchRequested)watch(p);
}
void HighlightView::enteredDrive(Pilot& p,bool repeat){
    if(staged)focus=choice;
    else if(!repeat)focus=-1;
    auto& g=p.game;
    if(focus>=0&&(g.loc!=h::goals[focus].loc||
       (focus==h::Slide?(g.mode!=Mode::Trials||g.attempt.selected!=int(series::Event::Slide)):g.mode!=Mode::Free)))focus=-1;
    if(focus>=0)previousBest=book.progress(h::Kind(focus));
    book.meter={};book.readings={};book.attempt={};staged=false;
}
void HighlightView::open(Pilot& p){
    if(p.shelf.opening()||p.shelf.watching())return;
    parent=p.screen;from=p.cursor;origin=p.origin;
    if(book.selected>=0)choice=h::Kind(book.selected);
    resume(p);
}
void HighlightView::resume(Pilot& p){
    watching=false;p.enter(Screen::Highlights);
    p.origin=parent==Screen::Log?origin:parent;
    p.noticeLeft=0;until=0;select(p,choice);
}
void HighlightView::close(Pilot& p){
    p.enter(parent,from);p.origin=origin;
}
void HighlightView::select(Pilot& p,int index){
    abandon();choice=h::Kind(wrapI(index,h::Count));page=int(choice)/h::columns;
    p.cursor=int(choice)%h::columns;p.hits.clear();
    delay=p.time+(p.asynchronous?.11:0.);
    if(!p.asynchronous)load(p);
}
void HighlightView::key(Pilot& p,Key k){
    if(k==Key::Back||k==Key::Nine||k==Key::Highlights){if(watchRequested)watchRequested=false;else close(p);return;}
    if(k==Key::Options){
        if(!book.base.empty()){
            book.enabled=!book.enabled;book.meter={};book.readings={};p.savePreferences();
            alert=book.enabled?"New personal bests save here automatically.":"Auto-save off. Your saved highlights stay here.";
            until=p.time+3.;
        }
        return;
    }
    if(k==Key::Reset){
        for(int i=1;i<=h::Count;i++){
            int next=wrapI(int(choice)+i,h::Count);
            if(!book.entries[next].good()){select(p,next);return;}
        }
        select(p,choice+1);return;
    }
    if(k==Key::Left||k==Key::PaintMinus){select(p,choice-h::columns);return;}
    if(k==Key::Right||k==Key::PaintPlus){select(p,choice+h::columns);return;}
    if(k==Key::Up||k==Key::Down){select(p,choice+(k==Key::Up?-1:1));return;}
    if(k==Key::Space||k==Key::Replay){watch(p);return;}
    if(k==Key::Accept)stage(p);
}
void HighlightView::stage(Pilot& p){
    if(p.screen!=Screen::Highlights)return;
    Pilot::LogReturn restore{{p.cursor,p.station,p.book,p.event,p.flying,p.loopChoice,p.approachAngles},
        p.dayRow,p.lastFull,p.lastQuarry,p.lastApron,p.lastLoop,p.lastWorks,p.lastNorth,p.beforeApron};
    auto base=p.origin;
    if(choice==h::Slide){
        constexpr int trial=int(series::Event::Slide);
        p.book=1+trial/series::perPage;p.event=trial%series::perPage;
        p.enter(Screen::Events);
    }else{
        auto& q=h::goals[choice];
        p.chooseStation(stationIndex(q.loc));p.enter(Screen::Stations);
        p.flying=true;p.speedStation=p.station;p.customSpeed=q.kmh;
        p.stationWeather=choice==h::Water?Weather::Downpour:Weather::Clear;
        if(p.lineMenu())p.offsetCM[p.station]=choice==h::Stack?511:0;
        if(p.canAim())p.approachAngles[p.station-apronFirst]=0;
        if(p.packageMenu())p.loopChoice=0;
        if(h::preset(choice)>=0)p.editor.paste(builder::preset(h::preset(choice)).code());
    }
    p.origin=base;p.logReturn=restore;staged=true;
}
void HighlightView::watch(Pilot& p){
    if(p.screen!=Screen::Highlights||!book.entries[choice].good()||p.shelf.watching()||p.shelf.busy())return;
    if(invalid)select(p,choice);
    if(!scene){watchRequested=!invalid;return;}
    scene->data=p.game.data;scene->response=p.game.response;
    if(scene->car.spec.road.track.enabled)scene->setup=p.game.setup;
    p.shelf.keepHUD=p.hideHUD;p.hideHUD=false;
    p.shelf.parked=std::make_unique<Game>(std::move(p.game));
    p.game=std::move(*scene);watching=true;
    p.resetFrame();p.enter(Screen::Replay);
    p.notify(fmt("%s    /    %s     %s",h::goals[choice].title,
       value(choice,book.entries[choice].score).c_str(),p.padHints()?"   B  Back":"   Esc  Back"),2.);
}
void HighlightView::load(Pilot& p){
    auto& entry=book.entries[choice];
    if(entry.good()){
        reading=std::make_shared<Reader>();
        reading->record=entry;reading->path=h::location(book.base,choice,entry.copy);
        run(reading,p.asynchronous,true);
        if(!p.asynchronous){
            scene=std::move(reading->game);reading.reset();invalid=!scene;
        }
    }else{
        auto& q=h::goals[choice];
        auto g=std::make_shared<Game>();g->setup=p.game.setup;
        g->setup.road.weather=choice==h::Water?Weather::Downpour:Weather::Clear;
        std::optional<Suspension> kit;
        if(choice==h::Float||choice==h::Deck)kit=Suspension{Package::Raised,0};
        if(h::preset(choice)>=0){
            auto plan=builder::preset(h::preset(choice));
            g->restart(Mode::Free,q.loc,true,q.kmh,97,0,plan.suspension(),plan.cm,plan.track,plan.sky);
        }else if(choice==h::Slide)g->startTrial(int(series::Event::Slide));
        else g->restart(Mode::Free,q.loc,true,q.kmh,97,0,kit,choice==h::Stack?511:0);
        scene=std::move(g);
    }
}

namespace {
std::string locationText(h::Kind k){
    auto& q=h::goals[k];
    if(k==h::Slide)return "Winter    /    Sideways";
    const char* title=k==h::Loft?"Heavy hitter":k==h::Snow?"First tracks":k==h::Water?"Main straight":start(q.loc).label;
    const char* group=h::preset(k)>=0?"Build":stations[stationIndex(q.loc)].zone;
    auto text=fmt("%s    /    %s    /    %d km/h",group,title,q.kmh);
    if(k==h::Water)text+="    /    Downpour";
    if(k==h::Deck||k==h::Float)text+="    /    Raised";
    if(k==h::Stack)text+="    /    5.11 m left";
    return text;
}
Camera shot(const Car& c,h::Kind k,int id,bool scored){
    auto& a=c.state;
    auto pose=c.frame();
    V center=pose*V{1.38,0.,.70},x=unit(pose.r.a.flat(),X),y=cross(Z,x);
    if(!scored){
        switch(k){
        case h::Float:return {arch::start+V{-42.,-129.,29.},arch::start+V{2.,0.,26.},Z,48.};
        case h::Climb:return {center-x*9.5+y*3.85+Z*2.85,center+x*3.+Z*1.35,Z,44.};
        case h::Loft:return {{268.,386.8,2.4},{283.,390.,.87},Z,30.};
        case h::Roll:return {{1169.,103.,4.7},{1186.,110.,.12},Z,35.};
        case h::Strike:return {{584.,120.,6.5},{603.,129.,.5},Z,37.};
        case h::Stack:return {center-x*6.7-y*2.45+Z*2.25,center+x*4.,Z,39.};
        default:
            return {center-x*7.7+y*3.65+Z*(k==h::Diagonal?3.14:2.2),center+x*2.3,Z,40.};
        }
    }
    V eye=center+x*4.1+y*6.7+Z*1.47;
    double fov=38.;
    if(k==h::Jump)eye=center+V{-5.5,-14.5,2.1};
    if(k==h::Slide)eye=center+x*4.8-y*5.7+Z*1.32;
    if(k==h::Roll)eye=center+V{7.2,7.8,2.5};
    if(k==h::Float){
        arch::SurfacePoint crown;
        if(arch::query(center,4.,crown)){
            V ground=center-crown.up*crown.height;
            eye=ground-Y*10.8+crown.up*.12;
            center=ground+crown.up*.84;
        }
    }
    if(k==h::Deck)eye=center-x*5.5+y*5.4+Z*1.3;
    if(k==h::Diagonal)eye=center+x*5.6+y*4.55+Z*.56;
    if(k==h::Climb)eye=center-x*4.7-y*6.67+Z*2.;
    if(k==h::Water)eye=center+x*4.-y*6.3+Z*.87;
    if(k==h::Snow)eye=center-x*5.57+y*5.13+Z*.74;
    if(k==h::Stack&&id>=0&&id<bundles::count*bundles::layers){
        int index=id/bundles::layers;
        center=site().objects[site().bundles[index]].center-X*1.39;
        double side=(!bundles::backed(index)||(index-bundles::openPosts)%2)?-1.:1.;
        eye=center+V{-.86,side*6.28,1.36};fov=31.;
    }
    if(k==h::Loft){
        if(auto* m=markerDef(c.spec.road,id)){
            auto q=a.markers.pose(*m,id);
            auto at=q.p+q.r.c*m->balance();
            center=(center+at)*.5;
            V side=unit(cross((at-pose.p).flat(),Z),Y);
            eye=center+side*clamp(norm(at-pose.p)*1.48,11.,85.)+Z*3.5;
            fov=47.;
        }
    }
    if(k==h::Strike){center=apron::tests.back().end-V{.46,0.,-.45};eye=center+V{-10.4,-7.2,6.1};}
    eye.z=max(eye.z,elevation(c.spec.road,eye)+.24);
    return {eye,center,Z,fov};
}
double inset(const Pilot& p){return clamp(p.width*.346,456.,566.);}
double keyBox(std::string s,double x,double y,double w,RGB tint=white){
    rect(x,y-14,w,28,tint,.10,5);border(x+.5,y-13.5,w-1,27,tint,.26,4.5);
    text(s,x+w*.5,y,13.2,tint,Bold,.5);
    return x+w;
}
void mark(double x,double y,RGB color){
    circle(x,y,11,color,.12);
    stroke({{x-5,y},{x-1.6,y+3.4},{x+5.8,y-4}},color,2.2);
}
void cap(std::string label,double x,double y,RGB tint=dim,double align=0.,double maxW=0.){
    text(label,x,y,13.2,tint,Bold,align,1.35,1.,maxW);
}
void speedTrace(const h::Entry& e,double x,double y,double w){
    const auto& path=e.slot.info.path;
    double hi=1.,lo=300.;for(auto q:path){hi=max(hi,double(q.speed));lo=min(lo,double(q.speed));}
    if(hi-lo<3.)lo=hi-3.;
    std::vector<V> points;
    for(size_t i=0;i<path.size();i++)points.push_back({x+w*i/(path.size()-1),y+18.-36.*(path[i].speed-lo)/(hi-lo)});
    double pos=e.cue*(path.size()-1.)/e.slot.steps;
    int a=clamp(int(pos),0,int(path.size())-2);
    auto point=points[a]+(points[a+1]-points[a])*(pos-a);
    rect(x,y+24,w,1,white,.16);
    stroke(points,white,1.85,.89);
    rect(point.x-1.,y-24.,2.,49.,ice,.64);
    circle(point.x,point.y,5.,ice);
}
}
void HighlightView::gauge(Pilot& p)const{
    if(focus<0||!book.enabled||p.hideHUD||p.diagnostics||p.monitor||p.carActions||
       p.navigator.active()||p.game.match.drive||p.game.retry||p.game.blind()||p.awaitingStart())return;
    auto k=h::Kind(focus);
    auto& g=p.game;
    auto& q=h::goals[k];
    if(g.loc!=q.loc||(g.mode!=Mode::Free&&k!=h::Slide))return;
    auto& a=g.car.state;
    auto pos=g.car.frame().p;
    if(k==h::Climb&&pos.x>778&&pos.x<848&&pos.y>244&&pos.y<316&&a.v.x>17.)return;
    auto score=book.attempt[k].value;
    double target=previousBest?previousBest:q.threshold;
    bool passed=h::enough(k,score),better=h::improves(k,score,previousBest);
    double v=score;
    if(k==h::Jump&&book.meter.flight)v=max(v,norm((a.body.p-book.meter.depart).flat()));
    if(k==h::Strike&&!v&&g.round.first>=0)v=g.round.age();
    const double width=302.,x=max(468.,.5*(p.width-width)),y=k==h::Slide?109.:24.;
    auto tone=better?ice:passed?0xffce73:white;
    rect(x,y,width,72.,ink,.83,9.);
    text(q.title,x+17,y+21,17,white,Bold);
    text(v>0.?value(k,v):"—",x+width-17,y+21,19,tone,Digits,1);
    auto goal=previousBest?"Best":"Target";
    text(std::string(goal)+"    "+value(k,target),x+17,y+47.,15,muted,Medium);
    auto state=book.claims[k].error?"Save failed":better?"New best":passed?"Reached":"This run";
    text(state,x+width-17,y+47,15,book.claims[k].error?amber:tone,Medium,1);
    rect(x+17,y+61,width-34,3,white,.16,1.5);
    double fill=k==h::Strike?(passed?1.:g.round.tipped()/10.):sat(v/target);
    if(fill>0.)rect(x+17,y+61,(width-34)*fill,3,passed?ice:accent,1.,1.5);
}
void HighlightView::frame(Pilot& p,Frame& f,double aspect){
    if(!scene){f.hideCar=true;f.garage=true;return;}
    f.preview=scene;f.interpolated=sample(scene->shown());
    f.inspection=true;f.mirror=false;
    auto& e=book.entries[choice];
    f.camera=shot(scene->shown(),choice,e.subject,e.good());
    if(choice==h::Float||choice==h::Stack)f.inspectionLight=.46;
    f.camera.view=5;f.camera.shift=inset(p)/p.width;
    f.camera.raise=.144*900./p.height;
    double extra=max({1.,1.62/aspect,p.height/960.});
    f.camera.fov=2.*std::atan(std::tan(.5*f.camera.fov*deg)*extra)/deg;
}
void HighlightView::button(Pilot& p,double x,double y,bool brief)const{
    double w=brief?176.:248.;
    rect(x,y-27,w,54,ink,.88,10);
    border(x+.5,y-26.5,w-1,53,white,.16,9.5);
    keyBox(p.padHints()?(p.screen==Screen::Home?"→":"L3"):"9",x+13,y,34);
    text("Highlights",x+58,y,18,white,Bold);
    if(!brief){
        text(fmt("%d / %d",book.filled(),h::Count),x+w-44,y,16,book.filled()?ice:dim,Digits,1);
        stroke({{x+w-26,y-6},{x+w-20,y},{x+w-26,y+6}},pale,2.);
    }
    p.hit(x,y-27,w,54,Click::KeyAction,int(Key::Nine));
}

void HighlightView::draw(Pilot& p)const{
    const bool pad=p.padHints();
    auto& goal=h::goals[choice];auto& claim=book.claims[choice];
    auto& entry=book.entries[choice];bool best=entry.good();
    const double W=p.width,H=p.height,split=inset(p),m=51.,x=split+m,r=W-m,w=r-x;
    double cy=H*.5;
    rect(0,0,split,H,ink,.98);
    gradient(0,0,split,H,slab,ink,.39,.2,true);
    if(!scene)rect(split,0,W-split,H,night);
    gradient(split,0,W-split,206,ink,ink,.86,0,true);
    gradient(split,H-382,W-split,314,ink,ink,0,.98,true);
    if(best)gradient(split,H-317,W-split,103,ink,ink,0,.49,true);
    if(best)gradient(split,H-214,W-split,146,ink,ink,.49,0,true);
    rect(split,H-68,W-split,68,ink,.98);
    rect(split,0,1,H,white,.12);
    auto press=[&](Key k,double left,double top,double width,double height=49.){
        p.hit(left,top-height*.5,width,height,Click::KeyAction,int(k));
    };
    auto badge=[](std::string t,double l,double y,double width){return keyBox(t,l,y,width);};
    emblem(m,39,39);text("PROVING GROUND",m+53,59,17,white,Heavy,0,2.1);
    text("Highlights",m,135,49,white,Bold,0,-1.7);
    text(fmt("%d / %d",book.filled(),h::Count),split-m,137,23,book.filled()?ice:dim,Digits,1);
    text("Your best moments, saved as replays.",m,185,18,pale,Medium,0,0.,1.,split-m*2);
    double top=cy-186.,inner=split-m*2;
    for(int i=0;i<h::groups;++i){
        double step=(inner+8.)/h::groups;
        rect(m+step*i,top-32,step-8,3,i==page?accent:white,i==page?1.:.22,1.5);
        p.hit(m+step*i,top-46,step-8,26,Click::Highlight,i*h::columns);
    }
    text(h::chapters[page],m,top+14.,27,white,Bold,0,-.55);
    for(int i=0;i<2;++i){
        auto left=split-m-95.+52.*i;
        badge(pad?(i?"RB":"LB"):(i?"→":"←"),left,top+14.,43);
        press(i?Key::Right:Key::Left,left-3,top+14.,49.,44.);
    }
    for(int i=0;i<h::columns;++i){
        auto k=h::Kind(i+page*h::columns);auto& q=h::goals[k];
        auto& e=book.entries[k];bool sel=k==choice,done=e.good();
        double y=top+99.+i*91.;
        rect(m-11,y-42,inner+22.,84,sel?slab:white,sel?.97:.046,9.);
        border(m-10.5,y-41.5,inner+21,83,white,sel?.19:.035,8.5);
        if(sel)rect(m-11,y-33,4,66,accent,1.,2.);
        if(done)mark(m+19,y,ice);
        else text(fmt("%02d",int(k)+1),m+19,y,15,sel?white:dim,Digits,.5);
        text(q.title,m+50,y-13.,21,sel?white:pale,Bold,0,-.35,1.,inner-50.);
        std::string label=book.claims[k].error?"Save failed":book.working(k)?"Saving…":done?"Personal best":"Target";
        text(label,m+50,y+15.,16,book.claims[k].error?amber:dim,Medium);
        text(value(k,done?e.score:q.threshold),split-m-10.,y+14.,18,done?ice:pale,Digits,1.);
        p.hit(m-11,y-42,inner+22.,84,Click::Highlight,k);
    }
    double base=H-122;
    badge(pad?"Y":"R",m,base,40.);
    text(book.filled()<h::Count?"Next unfinished":"Next highlight",m+55,base,17,white,Medium);
    press(Key::Reset,m-10,base,inner+20);
    rect(m,base+31,inner,1,white,.15);
    badge(pad?"OPTIONS":"O",m,H-55,pad?80.:40.);
    text("Auto-save",m+(pad?94:55),H-55.,17,white,Medium);
    text(book.base.empty()?"Unavailable":book.enabled?"On":"Off",split-m,H-55.,17,book.enabled?ice:muted,Bold,1);
    press(Key::Options,m-10,H-55,inner+20);
    cap(fmt("%02d    /    %02d     %s",int(choice)+1,h::Count,best?(entry.recovered?"RECOVERED BEST":"PERSONAL BEST"):"SUGGESTED START"),x,54.,best?ice:white);
    badge(pad?"B":"ESC",r-115,54.,49.);
    text(watchRequested?"Cancel":"Back",r,54,17,white,Medium,1.);
    press(Key::Back,r-128,54,142.);
    text(goal.title,x,107.,46,white,Bold,0,-1.55,1.,w-260.);
    if(best)text(value(choice,entry.score),r,107.,39,ice,Digits,1.,-1.);
    if(!scene){
        double at=cy-54.;
        text(invalid?"Could not verify this replay":watchRequested?"Opening replay…":best?"Loading your best…":"Loading…",x+w*.5,at,21,white,Medium,.5);
        if(reading&&!reading->progress.cancel){
            rect(x+w*.5-108,at+36.,216.,3.,white,.19);
            rect(x+w*.5-108,at+36.,216.*reading->progress.fraction(),3.,ice);
        }
    }
    double bottom=H-187.;
    if(best){
        double middle=bottom-53.;
        auto& card=entry.slot.info;
        cap(fmt("REPLAY    /    %.2f s",entry.slot.steps*spec::tick),x,middle-15.,white);
        auto loc=card.label.loc;
        auto label=loc==Location::Straight&&choice==h::Water?"Main straight":start(loc).label;
        text(label,x,middle+12.,18,pale,Medium,0,0,1.,w*.28);
        speedTrace(entry,x+w*.31,middle,w*.38);
        text(fmt("Peak   %d km/h",int(std::round(card.speed))),r,middle-15.,19,pale,Digits,1.);
        text(date(card.date),r,middle+12.,16,muted,Medium,1.);
    }
    if(claim.error||p.time<until){
        auto line=claim.error?"Check free disk space. This highlight could not be saved.":alert;
        rect(x,154,w,42,ink,.92,9);
        text(line,x+19.,175.,16,claim.error?amber:ice,Medium,0,0.,1.,w-38.);
    }
    rect(x,bottom,w,1.,white,.23);
    text(goal.instruction,x,bottom+34.,24.,white,Bold,0,-.38,1.,w);
    text(goal.hint,x,bottom+66.,19.,pale,Medium,0,0,1.,w);
    auto action=[&](double l,double sw,const char* cap,const char* desc,Key k,bool bright){
        double y=H-60.;
        rect(l,y-27,sw,54,bright?accent:white,bright?1.:.1,9.);
        badge(cap,l+15,y,strlen(cap)>3?75.:37.);
        text(desc,l+sw-19,y,17.,white,Bold,1.);
        press(k,l,y,sw,54.);
    };
    double launchW=pad?185.:219.;
    action(r-launchW,launchW,pad?"A":"RETURN",choice==h::Slide?"View brief":"Set up run",Key::Accept,true);
    if(best)action(r-launchW-193.,179.,pad?"X":"SPACE",invalid?"Retry":"Replay",Key::Space,false);
    text(locationText(choice),x,H-60.,17.,white,Medium,0,0.,1.,w-launchW-(best?211.:18.));
}
} // namespace pg::art
