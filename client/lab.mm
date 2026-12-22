#include "pilot.hpp"
#include "draw.hpp"
#include "marker_rigid.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr int nLayers=LabDisplay::bearingLayer+1;
constexpr RGB coal=0x090d11,soft=0xa9bbc5,apricot=0xffac57;
struct LabTool {Key key;const char* title;};
constexpr LabTool tools[]={
    {Key::Replay,"Panel tests"},{Key::Nine,"Measured tests"},{Key::W,"Play from approach"},
    {Key::Neutral,"First contact"},{Key::Tow,"Greatest displacement"},{Key::Service,"End of run"},
    {Key::FrameBack,"Back 2 ms"},{Key::FrameNext,"Forward 2 ms"},
    {Key::Slower,"Slower playback"},{Key::Faster,"Faster playback"},{Key::Export,"Export CSV"},
    {Key::Inspect,"Deepest point"},{Key::Telemetry,"Cycle layers"},{Key::Events,"Contact between layers"},
    {Key::S,"Cross section"},{Key::Strip,"Remove front panels"},{Key::Ghost,"Original shape"},
    {Key::Rear,"Body dimensions"},{Key::Map,"Sensors or footwell"},{Key::Options,"Pole contact print"},
    {Key::Park,"Follow next part"},{Key::Camera,"Change camera"}
};
constexpr int toolRows=int(std::size(tools))/2;
bool available(Key k,const ImpactClip& clip){
    if(k==Key::Options)return bool(clip.signals.pole);
    if(k==Key::Map)return bool(clip.intrusion)||bool(clip.signals);
    return true;
}
bool sideOn(const ImpactClip& clip){
    if(clip.object==Trolley::id)return clip.frames.front().trolley.side();
    if(clip.point<0)return abs(clip.at.y)>.72;
    return abs(clip.normal.y)>.634;
}
bool backOn(const ImpactClip& clip){return !sideOn(clip)&&clip.at.x<.42;}
int handOf(const ImpactClip& clip){return clip.at.y<-.062?-1:1;}
bool post(const ImpactClip& clip){
    return clip.object>=0&&clip.object<int(site().objects.size())&&site().objects[clip.object].round();
}
bool layers(const ImpactClip& clip){
    return post(clip)&&site().objects[clip.object].bundle>=0;
}
bool edge(const ImpactClip& clip){
    return clip.object>=0&&clip.object<int(site().objects.size())&&site().objects[clip.object].edge();
}
const char* lens(int index){return std::array{"Orbit","Close","Square","Overhead","Cabin"}[index];}
}
void LabDisplay::slide(double step){
    constexpr V lo={-.975,-1.05,.10},hi={3.75,1.05,1.45};
    level=clamp(.025*std::round(40*(level+step)),lo[cutAxis],hi[cutAxis]);
}
void LabDisplay::cut(const ImpactLab& lab,int axis){
    cutAxis=axis;pan={};scale=1.;
    auto& clip=lab.clip;
    V at=clip.at;
    if(probe){
        int i=probe.id;
        auto base=lab.view.frame();
        at=base.local(worldPatch(lab.view.state.shell.impactFrame,i,base));
    }else{
        // Keep a vertical cut through the centre of the strike during
        // playback, even when the obstacle has already left the shell.
        if(post(clip)&&clip.point>=0&&!clip.frames.empty()){
            at=clip.frame(clip.peakOffset).local(site().objects[clip.object].center);
        }
        at.z=sideOn(clip)?.60:.45;
    }
    level=at[axis];
    slide(0.);
}
void LabDisplay::resetCamera(const ImpactClip& clip){
    int hand=handOf(clip);
    elevation=.229;zoom=1;
    azimuth=sideOn(clip)?1.024*hand:backOn(clip)?2.471*hand:.768*hand;
    if(!post(clip)&&clip.object>=0){
        // See over the exposed end of the barrier into the fold.
        azimuth=1.693*hand;elevation=.225;
    }
    if(edge(clip)){azimuth=1.72*hand;elevation=.377;}
    if(clip.object==Trolley::id){
        azimuth=sideOn(clip)?.397:1.75;
        elevation=sideOn(clip)?.527:.405;
    }
    if(clip.ground()&&camera==0){azimuth=2.21*hand;elevation=.408;}
    if(camera==1){
        azimuth=sideOn(clip)?.998*hand:backOn(clip)?2.656*hand:.535*hand;
        elevation=sideOn(clip)?.244:.371;
    }
    if((MarkerLoads::fixture(clip.object)||layers(clip))&&camera<2){
        azimuth=sideOn(clip)?.38*hand:(camera?1.424:1.027)*hand;
        elevation=camera?.173:.266;
    }
    if(camera==2){azimuth=hand*pi/2;elevation=.091;}
    if(camera==3){azimuth=hand*pi/2;elevation=1.557;}
    if(camera==4){azimuth=sideOn(clip)?1.15*hand:.15;elevation=.17;}
    if(follow!=Panel::Shell&&camera<2){
        int side=panelSide(follow);
        if(!side)side=hand;
        bool rear=follow==Panel::Tail||follow==Panel::Deck||follow>=Panel::LeftTail;
        azimuth=side*(isDoor(follow)?.87:rear?2.45:.73);
        elevation=isDoor(follow)?.454:.354;
    }
}
bool LabDisplay::showTarget(const ImpactLab& lab)const{
    if(barrier||sectionView||lab.clip.ground())return barrier!=2;
    if(strip&&layer<3)return false;
    return lab.index<min(lab.end(),lab.clip.last+24)||(lab.end()==0&&!lab.clip.fromDrive);
}
void LabDisplay::setFrame(Frame& f,const ImpactLab& lab,double aspect)const{
    const auto& clip=lab.clip;
    f.garage=true;f.mirror=false;f.hud=!hidden;
    f.now=lab.view.state.clock;
    f.damageView=original?0:layer;
    f.heatRange=clamp(ceil(clip.travelMax()/.1)*.1,.1,1.5);
    f.xray=!original&&layer>=3;
    f.undamaged=original;
    f.strip=layer>=3?0:strip;
    f.service=f.strip>=2;
    // Keep an obstacle present through compression and rebound. Remove it
    // for the static inspection so it cannot hide the imprint it caused.
    if(showTarget(lab)&&!original&&clip.object!=-1)f.barrier=clip.object;
    Pose pose=f.interpolated->pose;
    auto& onset=clip.frames[clip.first].body;
    V datum=clip.frame(clip.first).p;
    datum.z=clip.fromDrive?clip.frames[clip.first].soil.height(clip.spec.road,datum):0.;
    double zeroAz=angle(onset.r.a),yaw=angle(pose.r.a);
    f.stage=Pose{datum,rz(zeroAz)};
    if(clip.ground()&&onSite(clip.spec.road)&&barrier!=2){
        // A ground impact may be against a ditch or a ramp with a large
        // height change through the car. Place the studio floor below it.
        if(!site().localFeatures(onset.p.x,onset.p.y).empty()||clip.spec.road.track.near(onset.p,4.)){
            f.barrier=-3;
            f.stage->p.z=-1.52;
        }
    }
    double time=.001*lab.current().ms;
    double follow=smooth(.109,.362,time);
    bool observer=camera==0||camera==3;
    if(observer){
        // Hold the view on the strike line through the primary pulse, then
        // recover a clean three-quarter inspection as the vehicle separates.
        double weight=(1.-follow)*smooth(.29,.83,zoom);
        V base=pose.p-datum;
        // The small overlap leaves a great deal of forward travel after
        // contact. Follow the wheel as it comes back into the footwell.
        pose.p-=cap(base.flat(),edge(clip)?.24:1.21)*weight;
        pose.r=rz(yaw-wrap(yaw-zeroAz)*weight);
        pose.p.z=mix(pose.p.z,datum.z,weight);
    }
    if(clip.ground()&&camera!=4){
        // Keep the horizon level through a rollover. The section view still
        // uses the true vehicle axes and the probe follows the physical car.
        V mid{1.38,0,.68};
        pose.r=rz(yaw);
        pose.p=f.interpolated->pose*mid-pose.r*mid;
    }
    auto& c=f.camera;
    double headingAt=azimuth;
    bool trolley=clip.object==Trolley::id;
    if(camera==0&&!post(clip)&&barrier!=1&&clip.object!=-1&&!MarkerLoads::fixture(clip.object)){
        headingAt+=follow*(trolley&&sideOn(clip)?.662:-.733*handOf(clip));
    }
    V ray=heading(headingAt)*cos(elevation)+Z*sin(elevation);
    V focus{1.384+.27*cos(headingAt),.026*sin(headingAt),.69};
    double dist=camera==2?7.81:7.87;
    double lens=clamp(29.*1.7778/aspect,23.,39.);
    double shift=hidden?0.:.205*1.7778/aspect;
    if(camera==1){
        V target=clip.at;
        if(clip.point>=0){
            target+=cap(pg::travel(lab.view.state.shell.impactFrame,clip.point),.779)*.52;
        }
        if(clip.ground())target=pose.local(f.interpolated->pose*target);
        focus=mix(target,V{1.411,0,.72},.138);
        focus.z=mix(focus.z,sideOn(clip)?.77:.655,.67);
        dist=3.12;lens=35.;
        if(MarkerLoads::fixture(clip.object)||layers(clip)){dist=3.98;focus.z=.755;}
        if(f.strip){
            focus={2.89,0,.574};dist=3.24;lens=34.;
        }
    }else if(camera==4){
        V dir=heading(azimuth)*cos(elevation)-Z*sin(elevation);
        V head={.715,.028,1.192};
        c={pose*head,pose*(head+dir),pose.r.c,clamp(63.*zoom,26.,93.)};
        c.near=.023;c.view=Camera::cabinObserver;c.shift=shift;return;
    }
    if((MarkerLoads::fixture(clip.object)||layers(clip))&&camera==0){
        focus.x=mix(focus.x,clip.at.x,.42);
        focus.z=.8;
        dist=8.5;
    }
    if(camera==0)lens*=1.-.19*sq(cos(headingAt));
    double radius=dist*zoom;
    if(!post(clip)&&camera==0&&clip.object>=0){
        focus.x+=.19*follow;
        radius*=1.118-.07*follow;
        if(edge(clip)){focus.x+=.18*(1.-follow);radius*=1.061;}
        if(site().objects[clip.object].kind==Solid::Foam){
            focus.x+=.326;radius*=1.062;
        }
    }
    if(clip.ground()&&camera==0){
        auto& rotation=f.interpolated->pose.r;
        focus={1.38,0,.68};
        radius*=1.141+.362*abs(rotation.a.z)+.263*abs(rotation.b.z);
    }
    if(camera==0&&clip.object==Trolley::id){
        double fade=1.-follow;
        focus+=V{sideOn(clip)?.02:.37,sideOn(clip)?.364:.081,0.}*fade;
        radius*=1.069+fade*(sideOn(clip)?.448:.258);
    }
    if(observer)radius*=1.+(1.-follow)*clamp(abs(clip.kmh-36.)*.0015,0.,.128);
    V target=clip.ground()?pose.local(f.interpolated->pose*clip.at):clip.at;
    if(!f.strip)focus=mix(focus,target,.58*smooth(.93,.26,zoom));
    if(this->follow!=Panel::Shell&&!original&&!f.strip&&!sectionView&&camera<2){
        // Orbit the actual moving centre, including when a door is left
        // behind on the ground. Keep the scene level as the part tumbles.
        auto id=this->follow;
        const auto& hit=lab.view.state.shell.impactFrame;
        const auto& p=hit.parts[int(id)];
        auto& def=frameDef();
        auto base=lab.view.frame();
        V mid{1.38,0.,.71},where{};
        if(p.moving)where=base.local(p.pose.p);
        else{
            double total=0.;
            for(int i:def.parts[int(id)].nodes)if(hit.visible(i)){
                double m=def.patch[i].mass;
                where+=(def.patch[i].at+contactTravel(hit,i))*m;
                total+=m;
            }
            where=total?where/total:mid;
        }
        double drift=p.free?smooth(0.,.55,f.now-p.free):0.;
        double detail=lightUnit(id)?.61:cover(id)?1.21:isDoor(id)?.96:1.;
        double range=camera==1?3.13*detail:mix(isDoor(id)?6.48:6.91,4.29*detail,drift);
        radius=range*zoom;
        lens=clamp(34.*1.7778/aspect,27.,43.);
        pose={base*where,rz(zeroAz)};
        focus=pose.r.inv(base.r*cap(mid-where,1.42))*(camera==1?0.:.351*(1.-drift));
        if(camera==0)focus.z+=.055;
        ray=heading(azimuth)*cos(elevation)+Z*sin(elevation);
        headingAt=azimuth;
    }
    if(!hidden)focus-=(Z*cos(elevation)-heading(headingAt)*sin(elevation))*(radius*std::tan(lens*.5*deg)*.158);
    c={pose*(focus+ray*radius),pose*focus,pose.r.c,lens};
    c.near=.018;c.view=3;c.shift=shift;
}
struct LabJob {
    SolveProgress progress;
    std::atomic<bool> done{false};
    Setup cfg;
    Launch task;
    // The worker has no pointers back into the live game. Esc or another
    // click can discard a calculation without waiting on the UI thread.
    std::unique_ptr<ImpactLab> result=std::make_unique<ImpactLab>();
    std::unique_ptr<Recording> segment;
    std::unique_ptr<State> context;
    bool failed=false;
    double onset=-1;
    void solve(){
        try{
            if(segment)result->capture(*segment,*context,&progress,onset);
            else result->prepare(task,cfg,&progress);
        }catch(const std::exception&){failed=true;}
        done.store(true,std::memory_order_release);
    }
};
void Pilot::cancelLab(){
    if(calculation)calculation->progress.cancel.store(true,std::memory_order_relaxed);
    calculation.reset();afterSolve.clear();
}
void Pilot::requestLab(Launch task,const Car* drive,bool reset){
    cancelLab();
    feel.clear();acoustics.clear();
    noticeLeft=0;
    auto& lab=*game.lab;
    if(lab.launch.panels()!=task.panels())lab.rate=task.panels()?.25:.0625;
    if(reset)bench.follow=task.focus;
    bench.original=false;bench.barrier=0;bench.probe={};bench.picking=false;
    bench.map.active=false;
    bench.ruler.close();
    bench.footwell=-1;bench.projection=0;
    bench.pickups=false;
    if(bench.channel>=3)bench.channel=0;
    double onset=drive&&!bench.strikes.empty()?bench.strikes[bench.impactIndex]:-1.;
    if(!asynchronous){
        if(drive)lab.capture(game.run,drive->state,nullptr,onset);
        else lab.prepare(task,game.setup);
    }else{
        auto work=std::make_shared<LabJob>();
        work->cfg=game.setup;work->task=task;work->onset=onset;
        if(drive){
            work->context=std::make_unique<State>(drive->state);
            work->segment=std::make_unique<Recording>();
            double at=onset<0?drive->state.shell.impactFrame.episodeTime:onset;
            double earliest=game.run.initial().clock;
            if(at<earliest||at>earliest+game.run.size()*spec::tick)at=drive->state.clock;
            bool pieces=drive->state.shell.impactFrame.moving;
            game.run.window(at-.094,at+(pieces?1.929:.426),*work->segment);
        }
        lab.preview(task,game.setup,drive);
        calculation=work;
        NSThread* worker=[[NSThread alloc]initWithBlock:^{@autoreleasepool{work->solve();}}];
        worker.name=@"Impact solve";
        worker.stackSize=8*1024*1024;
        worker.qualityOfService=NSQualityOfServiceUserInitiated;
        [worker start];
    }
    if(reset){
        bench.strip=0;
        bench.camera=0;bench.resetCamera(lab.clip);
        bench.cut(lab,2);
    }
}
void Pilot::updateLab(){
    if(!calculation||!calculation->done.load(std::memory_order_acquire))return;
    if(calculation->failed){
        cancelLab();notify("Impact calculation interrupted");return;
    }
    auto& result=calculation->result;
    result->rate=game.lab->rate;
    if(bench.original)result->playing=false;
    game.lab=std::move(result);
    if(game.lab->clip.fromDrive&&bench.camera==0)bench.resetCamera(game.lab->clip);
    calculation.reset();
    auto inputs=std::move(afterSolve);afterSolve.clear();
    for(auto k:inputs)labKey(k);
}
void Pilot::beginLab(){
    bench={};bench.from=screen;noticeLeft=0;
    auto& source=game.shown();
    bench.own=!atHome()&&game.stageImpact(source);
    if(bench.own){
        const auto& f=source.state.shell.impactFrame;
        int n=int(f.strikes.size());
        double largest=0.;
        // Start on the strongest pulse of the latest closely spaced group
        // of impacts. Do not lose the major strike to a final light scrape.
        for(int i=max(0,f.episodes-n);i<f.episodes;++i){
            auto& e=f.strikes[i%n];
            if(e.time<game.run.initial().clock||e.time>source.state.clock)continue;
            if(!bench.strikes.empty()&&e.time>bench.strikes.back()+1.65)largest=0;
            if(e.peak>largest||bench.strikes.empty()){
                bench.impactIndex=int(bench.strikes.size());
                largest=e.peak;
            }
            bench.strikes.push_back(e.time);
        }
    }
    game.lab=std::make_unique<ImpactLab>();
    requestLab({},bench.own?&source:nullptr,true);
}

void Pilot::labKey(Key k){
    if(k==Key::Help){
        bench.help=!bench.help;bench.hidden=false;
        feel.clear();acoustics.clear();
        bench.picking=rig.drag=scrub=false;noticeLeft=0;
        return;
    }
    if(bench.help){
        if(k==Key::Reveal||k==Key::Space)bench.help=false;
        if(padHints()){
            int column=bench.tool/toolRows;
            if(k==Key::Up||k==Key::Down)
                bench.tool=column*toolRows+wrapI(bench.tool+(k==Key::Up?-1:1),toolRows);
            if(k==Key::Left||k==Key::Right)bench.tool=bench.tool%toolRows+toolRows*(1-column);
            if(k==Key::Accept&&available(tools[bench.tool].key,game.lab->clip)){
                bench.help=false;
                labKey(tools[bench.tool].key);
            }
        }
        return;
    }
    auto& lab=*game.lab;
    auto task=lab.launch;
    bool fixed=lab.clip.fromDrive;
    bool panels=task.panels()&&!fixed;
    bool measured=task.study!=Study::None&&!fixed;
    auto run=[&](bool reset){requestLab(task,nullptr,reset);};
    if(k==Key::Replay){
        task=panels?Launch{}:Launch::panelTrial(0);
        bench.hidden=bench.sectionView=false;
        bench.layer=0;
        run(true);
        return;
    }
    if(calculation)switch(k){
        case Key::Park:case Key::Up:case Key::Down:
            if(!measured&&!(panels&&k==Key::Park))break;
            [[fallthrough]];
        case Key::Reset:case Key::Service:case Key::Neutral:case Key::Tow:case Key::W:case Key::Strip:
        case Key::Export:case Key::Space:case Key::FrameBack:case Key::FrameNext:
        case Key::Options:case Key::S:case Key::Camera:case Key::Accept:case Key::Rear:case Key::Save:case Key::Load:
        case Key::Left:case Key::Right:case Key::Inspect:case Key::Map:case Key::Reverse:case Key::Events:
            if(afterSolve.size()<256)afterSolve.push_back(k);
            return;
        default:break;
    }
    auto seek=[&](int i){lab.playing=false;lab.seek(i);bench.original=false;};
    auto& cells=bench.map;
    auto& ruler=bench.ruler;
    auto& bay=bench.footwell;
    auto& readings=lab.clip.intrusion;
    if(k==Key::Strip){
        if(bench.layer>=3){bench.strip=0;bench.layer=0;}
        if(!bench.strip){
            bench.camera=1;bench.zoom=1.;bench.azimuth=.542*handOf(lab.clip);bench.elevation=.537;
            bench.barrier=0;
        }
        bench.strip=(bench.strip+1)%6;
        bay=-1;ruler.close();cells.active=bench.sectionView=bench.pickups=bench.picking=false;
        bench.probe={};rig.drag=scrub=false;
        if(!bench.strip)bench.resetCamera(lab.clip);
        return;
    }
    if(k==Key::Map&&readings){
        if(bay>=0)bay=-1;
        else{
            cells.active=bench.sectionView=bench.hidden=bench.original=bench.picking=rig.drag=scrub=false;
            ruler.close();bench.pickups=false;bench.probe={};bay=Compartment::Lower;
        }
        return;
    }
    if(bay>=0){
        if(k==Key::Reset||k==Key::Tow){seek(readings.peak(bay));return;}
        if(k==Key::Park||k==Key::Save||k==Key::Load||k==Key::Up||k==Key::Down){
            bay=wrapI(bay+((k==Key::Save||k==Key::Up)?-1:1),Compartment::Count);
            return;
        }
        if(k==Key::Camera){bench.projection=1-bench.projection;return;}
        if(k==Key::Inspect){
            auto& m=readings.history.back();
            bay=int(std::max_element(std::begin(m.movement),std::end(m.movement))-std::begin(m.movement));
            return;
        }
        if(k==Key::Rear||k==Key::S||k==Key::Telemetry||k==Key::Ghost||k==Key::Reverse||k==Key::Events)bay=-1;
    }
    if(k==Key::Rear){
        if(ruler.active())ruler.close();
        else{
            cells.active=bench.sectionView=bench.hidden=bench.original=bench.picking=rig.drag=scrub=false;
            bench.pickups=false;bench.probe={};
            ruler.data.read(lab.clip);
            auto view=sideOn(lab.clip)?(handOf(lab.clip)<0?SheetView::RightDoor:SheetView::LeftDoor):
                      backOn(lab.clip)?SheetView::Rear:SheetView::Front;
            if(lab.clip.ground())view=ruler.data.largest();
            ruler.page(view);
        }
        return;
    }
    if(ruler.active()){
        if(k==Key::Reset||k==Key::Tow){seek(ruler.series().peak);return;}
        if(k==Key::Camera){ruler.page(SheetView(wrapI(1+int(ruler.plane()),sheetCount)));return;}
        if(k==Key::Inspect){ruler.page(ruler.data.largest());return;}
        if(k==Key::Park||k==Key::Save||k==Key::Load){ruler.step(k==Key::Save?-1:1);return;}
        if(k==Key::S||k==Key::Telemetry||k==Key::Ghost||k==Key::Reverse||k==Key::Events||
           (k==Key::Options&&lab.clip.signals.pole)||(k==Key::Map&&measured))ruler.close();
    }
    if(k==Key::Options&&lab.clip.signals.pole){
        cells.active=!cells.active;
        if(cells.active){
            bench.hidden=bench.original=bench.sectionView=bench.picking=rig.drag=scrub=false;
            bench.pickups=false;bench.probe={};
            cells.cumulative=lab.current().ms>132.;
            cells.pick(lab.clip.signals.pole,-1);
        }
        return;
    }
    if(k==Key::Map&&measured&&lab.clip.signals&&!lab.clip.signals.wall){
        cells.active=false;
        bench.pickups=!bench.pickups;
        if(bench.pickups){
            bench.hidden=bench.original=bench.sectionView=bench.picking=rig.drag=scrub=false;
            bench.camera=2;bench.resetCamera(lab.clip);
            bench.layer=3;bench.barrier=2;bench.probe={};
            if(bench.channel<3||bench.channel>=lab.clip.signals.count)bench.channel=3;
        }else bench.channel=0;
        return;
    }
    if(k==Key::Map&&measured&&lab.clip.signals.wall){
        cells.active=!cells.active;
        if(cells.active){
            bench.hidden=bench.original=bench.sectionView=bench.picking=rig.drag=scrub=false;
            bench.probe={};
            cells.cumulative=lab.current().ms>132.;
            cells.pick(lab.clip.signals.wall,-1);
        }
        return;
    }
    if(cells.active){
        if(k==Key::Inspect){
            if(cells.pole)cells.pick(lab.clip.signals.pole,-1);
            else cells.pick(lab.clip.signals.wall,-1);
            return;
        }
        if(k==Key::Park||(measured&&(k==Key::Up||k==Key::Down))){cells.cumulative=!cells.cumulative;return;}
        if(k==Key::Service||k==Key::Tow)cells.cumulative=true;
        if(k==Key::W||k==Key::Neutral)cells.cumulative=false;
        if(k==Key::Reset){
            auto& m=cells.curve.model.stats[1];auto& r=cells.curve.record.stats[1];
            double time=abs(m.peak)>.001?m.at:r.at;
            cells.cumulative=false;seek(int(std::round((time-lab.clip.trace.front().ms)*.5)));
            return;
        }
        if(k==Key::S||k==Key::Camera||k==Key::Telemetry||k==Key::Ghost||k==Key::Reverse||k==Key::Events)
            cells.active=false;
    }
    if(k==Key::Reveal){back();return;}
    if(k==Key::Nine){
        if(measured)task={};
        else task=Launch::measured(task.kind==ImpactCase::Wall?Study::Wall:task.kind==ImpactCase::AE?Study::Mobile:Study::Pole);
        bench.channel=0;
        run(true);
    }else if(panels&&((k>=Key::One&&k<=Key::Eight)||k==Key::Hazards||k==Key::Lamps)){
        task=Launch::panelTrial(k==Key::Hazards?8:k==Key::Lamps?9:int(k)-int(Key::One));
        run(true);
    }else if(measured&&k>=Key::One&&k<=Key::Five){
        task=Launch::measured(Study(1+int(k)-int(Key::One)));
        run(true);
    }else if(k>=Key::One&&k<=Key::Eight){
        task={ImpactCase(int(k)-int(Key::One))};
        task.kmh=task.reference();task.offset=0;
        run(true);
    }else if(measured&&(k==Key::Park||k==Key::Up||k==Key::Down)){
        if(bench.probe)measurePanel(-1);
        else if(readings)labKey(Key::Map);
        else bench.channel=wrapI(bench.channel+(k==Key::Down?-1:1),lab.clip.signals.count+1);
    }else if(k==Key::Zero&&bench.own){
        auto& source=game.reviewing?game.replay:game.car;
        requestLab({},&source,true);
    }else if(k==Key::Park&&!measured){
        auto& f=lab.clip.frames.back().shell.impactFrame;
        Panel candidate=bench.follow;
        for(int i=1;i<=panelCount;i++){
            candidate=Panel((int(bench.follow)+i)%panelCount);
            if(candidate==Panel::Shell||candidate==task.focus||f.moves(candidate)||f.parts[int(candidate)].failed)break;
        }
        bench.follow=candidate;
        if(!panels&&candidate==Panel::Shell&&!f.moving)notify("No loose panels in this run");
        bench.probe={};bench.sectionView=bench.original=false;
        bench.strip=bench.camera=0;bench.resetCamera(lab.clip);
    }else if(k==Key::Accept&&!bench.sectionView&&bench.follow!=Panel::Shell){
        auto list=lab.clip.events(bench.follow);
        if(list.empty()){notify("No separation at this speed and aim");return;}
        for(auto& e:list)if(e.frame>lab.index){seek(e.frame);return;}
        seek(list.front().frame);
    }else if(k==Key::Space){
        bench.original=false;lab.play();
    }else if(k==Key::S){
        bench.hidden=false;
        bench.sectionView=!bench.sectionView;
        if(bench.sectionView){
            bench.original=false;bench.cut(lab,2);
        }
    }else if(bench.sectionView&&(k==Key::Save||k==Key::Load)){
        bench.slide(k==Key::Load?.025:-.025);
    }else if(k==Key::Camera&&bench.sectionView){
        bench.cut(lab,wrapI(bench.cutAxis+(sideOn(lab.clip)?1:-1),3));
    }else if(k==Key::Accept&&bench.sectionView){
        bench.cut(lab,bench.cutAxis);
    }else if(k==Key::Camera){
        bench.camera=wrapI(bench.camera+1,5);bench.resetCamera(lab.clip);
    }else if(k==Key::Telemetry){
        bench.sectionView=false;
        bench.original=false;bench.layer=wrapI(bench.layer+1,nLayers);
        if(bench.bearings()&&bench.probe.joint>=0)measurePanel(bench.probe.id);
    }else if(k==Key::Events){
        const auto& reading=lab.view.state.shell.impactFrame;
        if(!bench.bearings()||bench.sectionView){
            bench.hidden=bench.original=bench.sectionView=false;
            bench.layer=LabDisplay::bearingLayer;
            if(bench.probe.joint>=0)measurePanel(bench.probe.id);
        }else if(bench.probe){
            auto b=reading.bearing[bench.probe.id];
            if(b.peak)measurePanel(b.other);
            else notify("No contact between layers here");
        }else labKey(Key::Inspect);
    }else if(k==Key::Overlay)bench.hidden=!bench.hidden;
    else if(k==Key::Ghost){
        bench.original=!bench.original;
        if(bench.original)lab.playing=false;
    }else if(k==Key::Reverse)bench.barrier=bench.showTarget(lab)?2:1;
    else if(k==Key::PaintPlus||k==Key::PaintMinus)paint(config.paint+(k==Key::PaintPlus?1:-1));
    else if(k==Key::Faster||k==Key::Slower)lab.rate=clamp(lab.rate*(k==Key::Faster?2.:.5),.015625,1.);
    else if(k==Key::FrameBack||k==Key::FrameNext)seek(lab.index+(k==Key::FrameNext?1:-1));
    else if(k==Key::Left||k==Key::Right)seek(lab.index+(k==Key::Right?10:-10));
    else if(k==Key::Reset&&measured&&lab.clip.signals&&!bench.probe&&bench.channel<lab.clip.signals.count){
        double t=lab.clip.signals.model.stats[bench.channel].at;
        seek(int(std::round((t-lab.clip.trace.front().ms)*.5)));
    }
    else if(k==Key::Reset)seek(bench.probe?bench.probe.peak(bench.bearings()):lab.clip.peakForce);
    else if(k==Key::Service)seek(lab.end());
    else if(k==Key::Neutral){
        int first=bench.bearings()?bench.probe.firstBearing:bench.probe.joint>=0?bench.probe.loaded:bench.probe.firstContact;
        seek(bench.probe&&first>=0?first:lab.clip.first);
    }
    else if(k==Key::Tow)seek(bench.probe?bench.probe.peakOffset:lab.clip.peak(bench.structural()));
    else if(k==Key::Inspect){
        int deepest=lab.clip.trace[lab.clip.peak(bench.structural())].deepest(bench.structural());
        if(bench.bearings()&&!bench.probe){
            auto& bearings=lab.clip.frames.back().shell.impactFrame.bearing;
            int best=0;
            for(int i=1;i<int(frameDef().patch.size());++i)if(bearings[i].peak>bearings[best].peak)best=i;
            if(bearings[best].peak)deepest=best;
        }
        measurePanel(bench.probe?-1:deepest>=0?deepest:lab.clip.point);
    }
    else if(k==Key::W){seek(0);lab.play();}
    else if(k==Key::Export){
        bool saved=!game.data.empty()&&lab.clip.exportData(game.data/"impact.csv",bench.probe.id,bench.probe.joint);
        notify(!saved?"Could not export the trace":readings?"Saved impact files and footwell measurements":measured?
            fmt("Saved impact files and test %d",task.number()):"Saved impact files and body dimensions");
    }else if(measured&&(k==Key::A||k==Key::D)){
        auto id=wrapI(int(task.study)-1+(k==Key::D?1:-1),5);
        task=Launch::measured(Study(1+id));
        run(true);
    }else if(fixed&&(k==Key::A||k==Key::D)&&bench.strikes.size()>1){
        bench.impactIndex=wrapI(bench.impactIndex+(k==Key::A?-1:1),int(bench.strikes.size()));
        auto& source=game.reviewing?game.replay:game.car;
        requestLab({},&source,true);
    }else if(!fixed&&(k==Key::Up||k==Key::Down)){
        double delta=k==Key::Up?1:-1;
        double step=task.kmh<10.||(task.kmh==10&&delta<0)?1.:5.;
        task.kmh=clamp(task.kmh+step*delta,2.,120.);
        if(task.kmh!=lab.launch.kmh)run(false);
    }else if(!fixed&&(k==Key::A||k==Key::D)){
        double delta=k==Key::D?.1:-.1;
        if(isDoor(task.ajar))task.offset=clamp(task.offset+delta,-.4,.6);
        else if(task.side()||task.kind==ImpactCase::AE)task.offset=clamp(task.offset+delta,-1.7,1.86);
        else if(task.kind==ImpactCase::MPDB)task.offset=clamp(task.offset+delta,-.9,.75);
        else task.offset=clamp(task.offset+delta,-.9,task.kind==ImpactCase::Corner?.6:.9);
        if(abs(task.offset)<.00001)task.offset=0;
        if(task.offset!=lab.launch.offset)run(false);
    }
}

namespace {
void overline(const string& s,double x,double y,RGB color=soft,double align=0){
    text(s,x,y,12.7,color,Bold,align,1.44);
}
void action(Pilot& p,Key k,string key,string title,double x,double y,double w,bool active=false){
    if(p.padHints()){
        switch(k){
        case Key::Space:key="X";break;
        case Key::Accept:key="A";break;
        case Key::Park:key="L3";break;
        case Key::Camera:key="RT";break;
        case Key::Reverse:key="LT";break;
        case Key::Back:key="B";break;
        case Key::Reset:key="Y";break;
        case Key::Replay:key="OPT";break;
        case Key::Help:key="MENU";title=p.bench.help?"Close":"Tools";break;
        case Key::A:key="LS−";break;
        case Key::D:key="LS+";break;
        default:key="";break;
        }
    }
    bool hover=abs(p.pointerY-y)<21&&p.pointerX>x&&p.pointerX<x+w;
    if(!active)rect(x,y-20,w,40,coal,.518,7);
    rect(x,y-20,w,40,active?accent:white,active?1.:hover?.176:.081,7);
    double keyw=key.empty()?0.:key.size()==1?25.:key.size()*8+12;
    if(keyw){
        rect(x+9,y-12,keyw,24,white,active?.252:.10,4);
        text(key,x+9+keyw*.5,y,13.,white,Bold,.5);
    }
    text(title,x+(w+keyw+5)*.5,y,15.2,white,Medium,.5,0,1,w-keyw-22);
    p.hit(x,y-21,w,42,Click::KeyAction,int(k));
}
void partStatus(Pilot& p,const ImpactLab& lab,double x,double y,double w){
    auto id=p.bench.follow;
    auto& a=lab.view.state;auto& f=a.shell.impactFrame;
    auto& part=f.parts[int(id)];
    overline("FOLLOWING",x,y,soft);
    text(fmt("%.2f kg",panelMass(id)),x+w,y,15.,soft,Digits,1);
    action(p,Key::Park,"B",string(panelName(id))+"    ›",x,y+39,w);
    text(part.phase(),x,y+82,20.5,part.free?apricot:ice,Bold);
    if(part.moving)text(part.free?fmt("%.1f km/h",norm(part.v)*3.6):
        fmt("%.1f°",part.angle/deg),x+w,y+82,19.,white,Digits,1);
    else text(fmt("%.1f km/h",norm(a.v)*3.6),x+w,y+82,19.,white,Digits,1);
    int n=mountsOn(id);double width=w/n;
    for(int j=0;j<n;j++){
        bool broken=part.failed&(1u<<j),open=part.withdrawn&(1u<<j);
        RGB tone=broken?apricot:open?muted:ice;
        double xx=x+j*width;
        rect(xx+1,y+110,width-3,4,tone,.96,2);
        string title=isDoor(id)?std::array{"Upper","Lower","Latch"}[j]:
            hinged(id)?std::array{"Left","Right","Latch"}[j]:fmt("%d",j+1);
        text(title,xx+width*.5,y+134,13.8,soft,Medium,.5);
        text(broken?"Torn":open?"Open":"Held",xx+width*.5,y+155,14.2,tone,Bold,.5);
    }
    rect(x,y+178,w,1,white,.18);
    auto events=lab.clip.events(id);
    const ImpactClip::PanelEvent *last=nullptr,*next=nullptr;
    for(auto& e:events){
        if(e.frame<=lab.index)last=&e;
        else if(!next)next=&e;
    }
    auto event=[&](auto& e,double at,RGB color){
        text(e.name,x,at,15.2,color,Medium);
        text(fmt("%+.1f ms",e.ms),x+w,at,15.,color,Digits,1);
    };
    if(last)event(*last,y+207,white);
    else text(part.withdrawn?"Latch released by hand":"Before separation",x,y+207,15.,soft,Medium);
    if(next)event(*next,y+236,soft);
    else if(part.moving){
        text("Secondary contacts",x,y+236,15.,soft,Medium);
        text(fmt("%.0f J",part.work+part.sliding),x+w,y+236,15.,white,Digits,1);
    }
    if(!events.empty())action(p,Key::Accept,"Return",next?"Next event":"First event",x,y+279,w);
}
void scope(Pilot& p,const ImpactLab& lab,double x,double y,double w,double h){
    auto& clip=lab.clip;
    auto& map=p.bench.map;
    auto& pair=map.active?map.curve:clip.signals;
    int channel=map.active?1:p.bench.channel;
    double lo=0.,hi=.1;
    for(auto line:{&pair.model,&pair.record})for(auto v:line->filtered){
        lo=min(lo,v[channel]);hi=max(hi,v[channel]);
    }
    constexpr double start=-20.,span=240.;
    auto xx=[&](double t){return x+w*(t-start)/span;};
    auto yy=[&](double value){return y+h*(hi-value)/(hi-lo);};
    // Keep the scrubber on the same time base as the source, including
    // the quieter parts of the animation outside the plot.
    p.scrubX=xx(map.sampleTime(clip.trace.front().ms));
    p.scrubW=xx(map.sampleTime(clip.trace.back().ms))-p.scrubX;
    rect(x,y,w,h,white,.045,4);
    rect(xx(0),y,xx(200)-xx(0),h,white,.026,1);
    rect(x,yy(0.),w,1,white,.25);
    for(int tick=0;tick<=200;tick+=25){
        double pos=xx(tick);
        rect(pos,y-1,1,h+6,white,tick?.17:.54);
        text(fmt("%d",tick),pos,y+h+16,12.4,tick?soft:white,Mono,.5);
    }
    text("ms",x+w,y+h+16,12.4,muted,Medium,1);
    double time=map.sampleTime(lab.current().ms);
    double mark=xx(clamp(time,start,start+span));
    rect(mark-.85,y-6,1.7,h+12,white,.87);
    circle(mark,y-6,4.2,white);
    for(auto line:{&pair.record,&pair.model}){
        if(map.active&&map.matched==0&&line==&pair.record)continue;
        RGB c=line==&pair.model?accent:ice;
        std::vector<V> points;
        for(int i=0;i<Pulse::bins;i++)points.push_back({xx(Pulse::ms(i)),yy(line->filtered[i][channel])});
        stroke(points,c,2.4);
        if(time>=Pulse::ms(0)&&time<=Pulse::ms(Pulse::bins-1)){
            double markY=yy(line->sample(time)[channel]);
            circle(mark,markY,6.1,coal);circle(mark,markY,4.25,c);
        }
    }
    p.hit(x-4,y-8,w+8,h+35,Click::Seek);
}
void statistics(const ImpactClip& clip,int channel,double x,double y,double w){
    auto& pair=clip.signals;
    if(!pair)return;
    auto& a=pair.model.stats[channel];
    auto& b=pair.record.stats[channel];
    overline("0 – 200 ms",x,y);
    overline("MODEL",x+170,y,accent,1.);
    overline("NHTSA",x+w,y,ice,1.);
    auto row=[&](string name,const char* pattern,double sim,double test){
        y+=34.;text(name,x,y,15.7,muted,Medium);
        text(fmt(pattern,sim),x+170,y,16.3,white,Digits,1);
        text(fmt(pattern,test),x+w,y,16.3,white,Digits,1);
    };
    bool load=channel==1;
    row(load?"Peak kN":"Peak g",load?"%.0f":"%.1f",a.peak,b.peak);
    row("Time ms","%.0f",a.at,b.at);
    row(load?"kN·s":"Δv   m/s","%.2f",a.area,b.area);
    rect(x,y+24,w,1,white,.22);
    y+=53;
    text("RMS error",x,y,15.7,muted,Medium);
    text(fmt(load?"%.1f kN":"%.2f g",pair.difference(channel)),x+w,y,16.3,apricot,Digits,1);
    auto pickup=pair.station(channel);
    if(pickup){
        text("Sensor",x,y+34,15.7,muted,Medium);
        text(fmt("#%d",pickup->number),x+w,y+34,16.3,white,Digits,1.);
        text("X / Y / Z",x,y+68,15.7,muted,Medium);
        V p=pickup->at;
        text(fmt("%.2f  %+.2f  %.2f m",p.x,p.y,p.z),x+w,y+68,15.1,white,Digits,1.);
        text("Estimated mount   /   3 ms filter",x,y+105,14.2,soft,Medium);
        return;
    }
    text("Peak panel travel",x,y+34,15.7,muted,Medium);
    text(fmt("%.0f mm",clip.travelMax()*1000),x+w,y+34,16.3,white,Digits,1.);
    text("Residual set",x,y+68,15.7,muted,Medium);
    text(fmt("%.0f mm",clip.trace.back().permanent*1000),x+w,y+68,16.3,white,Digits,1.);
    if(pair.study==Study::Wall&&load)text("* 163 of 176 cells available",x,y+105,14.2,soft,Medium);
    else text("Same 3 ms filter on both traces",x,y+105,14.2,soft,Medium);
}
void chart(Pilot& p,const ImpactLab& lab,double x,double y,double w,double h){
    const auto& d=lab.clip;
    int n=d.end();
    if(n<=0){
        text("No earlier frames in this recording",x+w*.5,y+h*.5,17,muted,Medium,.5);
        return;
    }
    p.scrubX=x;p.scrubW=w;
    auto& t=p.bench.probe;
    bool bearing=p.bench.bearings();
    double force=t?max(50.,t.force(t.peak(bearing),bearing)):max(5000.,d.forceMax());
    bool structure=p.bench.structural();
    double disp=t?max(.001,t.samples[t.peakOffset].travel):max(.02,d.travelMax(structure));
    auto u=[&](int i){return x+w*i/n;};
    double mark=u(lab.index);
    rect(x,y+1,w,h,white,.041,4);
    for(int k=0;k<4;k++)rect(x,y+h*(k/3.),w,1,white,.09);
    std::vector<V> load,strokeLine;
    int lastTick=-9000;
    for(int i=0;i<=n;++i){
        auto& m=d.trace[i];
        double xx=u(i);
        int spacing=n>650?200:n>350?100:50;
        int tick=int(std::round(m.ms/spacing));
        if(tick>lastTick&&abs(m.ms-tick*spacing)<1.01){
            lastTick=tick;
            bool zero=!tick;
            RGB color=zero?white:soft;
            rect(xx,y-1,zero?1.67:1,h+6,color,zero?.46:.14);
            if(xx>x+12&&xx<x+w-12)text(fmt("%d",tick*spacing),xx,y+h+16,12.2,color,Mono,.5);
        }
        load.push_back({xx,y+h*(1.-(t?t.force(i,bearing):m.load)/force)});
        strokeLine.push_back({xx,y+h*(1.-(t?t.samples[i].travel:m.movement(structure))/disp)});
    }
    stroke(load,accent,2.3);stroke(strokeLine,ice,2.26);
    if(!t&&p.bench.follow!=Panel::Shell)for(auto& e:d.events(p.bench.follow)){
        double xx=u(e.frame);
        rect(xx-.65,y,1.3,h,apricot,.46);
        circle(xx,y,3.8,apricot);
    }
    rect(mark-.85,y-6,1.7,h+12,white,.95);
    circle(mark,y-6,4.2,white);
    for(int i=0;i<2;++i){
        V a=(i?strokeLine:load)[lab.index];
        circle(mark,a.y,6.,coal);circle(mark,a.y,4.42,i?ice:accent);
    }
    text("ms",x+w,y+h+16,12.4,muted,Medium,1);
    p.hit(x-6,y-9,w+12,h+36,Click::Seek);
}
}
void Pilot::drawLab(){
    const auto& lab=*game.lab;const auto& clip=lab.clip;const auto& m=lab.current();
    const auto& state=lab.view.state;const auto& impact=state.shell.impactFrame;
    double W=width,H=height;
    if(bench.help){
        rect(0,0,W,H,coal,.93);
        double x0=68,y0=H*.5-322,w=(W-2*x0)/3;
        emblem(x0,y0-18,37);
        text("Crash lab",x0+58,y0,35,white,Bold,0,-.7);
        action(*this,Key::Help,"H","Close",W-x0-142,y0,142,true);
        auto list=[&](int section,string name,std::initializer_list<std::pair<string,string>> entries){
            double y=y0+87,x=x0+w*section;
            overline(name,x,y,accent);
            rect(x,y+24,w-40,1,white,.21);
            for(auto& [key,what]:entries){
                y+=43;
                rect(x,y-8,94,30,white,.092,4);
                text(key,x+47,y+7,15.2,soft,Bold,.5);
                text(what,x+110,y+7,18,white,Medium,0,0,1,w-146);
            }
        };
        if(padHints()){
            list(0,"CONTROLLER",{{"LB    RB","Choose a test"},{"OPTIONS","Panel tests"},{"↑    ↓","Speed or sensor"},
                {"LS","Aim / zoom"},{"RS","Orbit"},{"LT    RT","Target / camera"},{"L3","Follow part or next signal"},
                {"A","Next part event / play"},{"X    Y","Play or pause / peak"},{"←    →","Seek 20 ms"},{"R3","Hide controls"}});
            for(int j=0;j<2;j++){
                double x=x0+w*(1+j),y=y0+87;
                overline(j?"INSPECT DAMAGE":"TEST & PLAYBACK",x,y,accent);
                rect(x,y+24,w-40,1,white,.21);
                for(int i=0;i<toolRows;i++){
                    y+=43;
                    int index=j*toolRows+i;
                    auto [key,title]=tools[index];
                    bool select=index==bench.tool,active=available(key,clip);
                    switch(key){
                    case Key::Replay:if(lab.launch.panels())title="All tests";break;
                    case Key::Nine:if(lab.launch.study!=Study::None)title="All tests";break;
                    case Key::S:if(bench.sectionView)title="Return to 3D";break;
                    case Key::Inspect:if(bench.probe)title="Clear measurement";break;
                    case Key::Ghost:if(bench.original)title="Show damage";break;
                    case Key::Options:if(bench.map.active&&bench.map.pole)title="Close pole print";break;
                    case Key::Map:
                        if(clip.intrusion)title=bench.footwell>=0?"Close footwell":"Footwell";
                        else if(clip.signals.wall)title=bench.map.active?"Close wall grid":"Wall grid";
                        else if(clip.signals)title=bench.pickups?"Hide sensors":"Show sensors";
                        break;
                    case Key::Park:if(lab.launch.study!=Study::None)title="Next signal";break;
                    case Key::Rear:if(bench.ruler.active())title="Close dimensions";break;
                    case Key::Camera:if(bench.sectionView)title="Next cut plane";break;
                    default:break;
                    }
                    rect(x,y-13,w-40,40,select&&active?accent:white,select?(active?1.:.13):.032,6);
                    text(title,x+15,y+7,17.5,active?white:soft,select?Bold:Medium,0,0,active?1.:.58,w-100);
                    if(select)text(active?"A":"–",x+w-63,y+7,16,white,Bold,.5);
                }
            }
            rect(x0,y0+604,W-2*x0,1,white,.21);
            text("D-pad    Navigate       A    Use tool       B    Close",x0,y0+643,18,white,Medium);
            text("In a section, move LS left or right to slide the cut plane.",W-x0,y0+643,17,muted,Medium,1);
            return;
        }
        list(0,"CHOOSE A TEST",{{"1  /  6","Left / right side pole"},{"2  /  5","Front / rear pole"},
            {"3  /  4","Full / offset wall"},{"7  /  8","Front / side moving barrier"},{"↑   ↓","Test speed"},
            {"A   D","Shift aim or select recorded hit"},{"0","Your last impact, if available"},
            {"9","Test data   /   1–3 US instruments"},{"4   5","After 9   /   Right, left overlap"},{"B  /  M","Channels / sensors or footwell"},
            {"O  /  M","Pole contact print / wall grid"}});
        list(1,"FOLLOW THE IMPACT",{{"SPACE","Play / pause"},{"W","Play from approach"},
            {"N","First contact"},{"R","Peak force or selected signal"},{"T","Greatest displacement"},{"F","End of run"},
            {",    .","Step by 2 ms"},{"←   →","Step by 20 ms"},{"−   +","Slower / faster"},{"DRAG","Scrub the timeline"},
            {"P","Panel tests   /   1–8    ;    '"}});
        list(2,"INSPECT DAMAGE",{{"CLICK","Measure a panel or member"},{"I","Deepest point / clear selection"},
            {"V   J","Layers / follow inner load"},{"C","Camera / next cut plane"},{"Y","Original geometry"},{"G","Show / hide target"},
            {"S   Enter","Section / centre on point"},{"K   L","Move section or select span"},{"Z","Body dimensions"},
            {"TAB","Remove front panels in stages"},{"U   E","Hide controls / export CSV"},
            {"B  /  Enter","Follow next part / next event"}});
        rect(x0,y0+604,W-2*x0,1,white,.21);
        text("Try the side pole",x0,y0+643,18,ice,Bold);
        text("Press 1, then T. Click the fold in the door and press S to see the pole against the original outline.",
             x0+204,y0+643,18,soft,Medium,0,0,1,W-2*x0-208);
        return;
    }
    double left=38,top=51,bottom=H-47;
    double dividerY=H-206;
    bool grid=bench.map.active;
    bool ruler=bench.ruler.active();
    bool bay=bench.footwell>=0;
    if(bench.sectionView||grid||ruler||bay)rect(0,0,W,H,0x0d141b);
    gradient(0,0,W,236,coal,coal,.94,0,true);
    gradient(0,0,293,H,coal,coal,.965,.834);
    gradient(293,0,197,H,coal,coal,.834,0);
    gradient(0,dividerY-121,W,124,coal,coal,0,.941,true);
    rect(0,dividerY+1,W,H-dividerY,coal,.946);
    emblem(left,top-16,32);
    text("CRASH LAB",left+46,top,19.5,white,Heavy,0,1.68);
    bool measured=lab.launch.study!=Study::None&&!clip.fromDrive;
    bool panels=lab.launch.panels()&&!clip.fromDrive;
    bool wave=grid||(!ruler&&measured&&clip.signals&&bench.channel<clip.signals.count&&!bench.probe);
    int begin=bench.own?-1:0;
    int cases=measured?5:panels?Launch::panelTrials:int(ImpactCase::Count);
    double first=228,span=min(measured?1160.:1430.,W-first-439);
    double each=span/(cases-begin);
    for(int i=begin;i<cases;i++){
        bool selected=i<0?clip.fromDrive:measured?i==int(lab.launch.study)-1:!clip.fromDrive&&i==int(lab.launch.kind);
        double x=first+(i-begin)*each;
        string title;
        if(i<0)title=each<84?"Mine":"My drive";
        else if(!panels)title=Launch{ImpactCase(i)}.title();
        if(panels&&i>=0){
            selected=Launch::panelTrial(i).focus==lab.launch.focus;
            title=each>=84?std::array{"Front L","Front R","Rear L","Rear R","Bumper","Lamp","Rear hit","Fender","Hood","Trunk"}[i]:
                           std::array{"FL","FR","RL","RR","Nose","Lamp","Tail","Wing","Hood","Trunk"}[i];
        }
        if(measured&&i>=0){
            auto task=Launch::measured(Study(i+1));
            title=task.small()?task.title():fmt("%s   /   %d",task.title(),task.number());
        }
        if(selected){
            rect(x+2,top-22,each-5,44,white,.145,7);
            rect(x+13,top+19,each-27,3,accent,1,1.5);
        }else if(pointerX>x&&pointerX<x+each&&abs(pointerY-top)<23)rect(x+3,top-21,each-7,42,white,.079,6);
        double pad=each<84?9:each<105?12:19;
        string shortcut=i<8?std::to_string(i+1):i==8?";":"'";
        if(padHints()&&panels){
            text(title,x+each*.5,top,16,selected?white:muted,selected?Bold:Medium,.5,0,1,each-10);
        }else{
            text(shortcut,x+pad,top,14.4,selected?accent:soft,Digits,.5);
            text(title,x+pad+10,top,16,selected?white:muted,selected?Bold:Medium,0,0,1,each-pad-14);
        }
        auto key=i<0?Key::Zero:i==8?Key::Hazards:i==9?Key::Lamps:Key(int(Key::One)+i);
        hit(x,top-23,each,46,Click::KeyAction,int(key));
    }
    action(*this,Key::Replay,"P",panels?"All tests":"Panels",W-429,top,123,panels);
    action(*this,Key::Nine,"9",measured?"All tests":"Test data",W-296,top,136,measured);
    action(*this,Key::Back,"ESC","Back",W-150,top,117);
    double y=top+66;
    bool saved=clip.fromDrive;
    bool round=post(clip);
    auto& task=lab.launch;
    string name=saved?"Your impact":task.title();
    overline(panels?"PANEL TEST":measured&&task.small()?"IIHS    /    SMALL OVERLAP":measured?fmt("US NCAP     /     %d",task.number()):saved?"RECORDED DRIVE":"CONTROLLED TEST",left,y,accent);
    text(name,left-1,y+39,34,white,Bold,0,-1.03,1,283);
    double overlap=max(0.,min(.5*spec::width,task.offset+1.)-max(-.5*spec::width,task.offset));
    bool foam=clip.object>=0&&site().objects[clip.object].kind==Solid::Foam;
    string label=clip.ground()?"Ground contact":foam?"Crush barrier":state.trolley.enabled()?(state.trolley.side()?"1,400 kg   /   Stationary car":
        fmt("1,400 kg   /   %.0f%% overlap",100*overlap/spec::width)):clip.object<0?"No contact":round?
        fmt("%.0f mm pole    /    %.0f°",site().objects[clip.object].half.x*2000,clip.angle/deg):
        fmt("%s    /    %.0f°",saved?"Obstacle":"Rigid wall",clip.angle/deg);
    if(MarkerLoads::fixture(clip.object)){
        int k=MarkerLoads::slot(clip.object);
        if(auto* m=markerDef(clip.spec.road,k);m&&m->movableTest())
            label=fmt("%s    /    %.1f kg    /    %.1f km/h",m->ball()?"Ball":m->type==MarkerType::Pin?"Pin":"Drum",
                      m->mass()*clip.spec.road.massFactor(*m),norm(state.markers.bodies[k].velocity.value())*3.6);
    }else if(clip.object>=0&&site().objects[clip.object].bundle>=0){
        auto& pile=state.bundles.stacks[site().objects[clip.object].bundle];
        double travel=0.;
        for(auto& belt:pile.belts)travel=max(travel,norm(belt.at));
        label=yielding(clip.spec.road)?fmt("5 tires    /    %.0f mm travel",travel*1000.):"5 tires    /    Fixed";
    }
    if(measured&&task.study==Study::Mobile)label="1,367 kg trolley   /   27° crab";
    if(isDoor(task.ajar))label=clip.object<0?"Clear of the pole":"Open door    /    Reverse pass";
    if(task.ajar==Panel::Hood)label="Raised hood    /    Front pole";
    if(task.ajar==Panel::Deck)label="Raised lid    /    Rear pole";
    if(clip.intrusion||(measured&&task.small()))label="Rigid edge    /    150 mm radius";
    text(label,left+1,y+76,17.,muted,Medium);
    auto value=[&](double yy,string title,string display,Key dec,Key inc){
        text(title,left,yy,15,muted,Medium);
        if(!saved){
            for(int i:{0,1}){
                double x=left+95+i*143.;
                rect(x,yy-15,32,31,white,.118,5);
                text(i?"+":"−",x+16,yy-1,20,white,Medium,.5);
                hit(x-2,yy-20,36,40,Click::KeyAction,int(i?inc:dec));
            }
        }
        text(display,saved?left+267:left+182,yy,17.4,white,Digits,saved?1:.5);
    };
    if(measured){
        text(fmt("%.2f km/h",task.kmh),left,y+115,20.,white,Digits);
        text(fmt("%.0f kg",ledger(clip.spec.load).kg+4*spec::wheelMass),left+269,y+115,20.,white,Digits,1.);
        text(task.small()?(task.hand()<0?"AWD proxy   /   234 kg payload":"RWD proxy   /   150 kg payload"):
             task.study==Study::Wall?"2026 AWD   /   Test mass":"2026 RWD   /   Mass proxy",left,y+148,15.4,muted,Medium);
        string title=bench.probe?"Close probe":task.small()?(bay?"Next location":"Footwell"):bench.channel==clip.signals.count?"Body response":
            clip.signals?clip.signals.channel(bench.channel):"Test channels";
        if(ruler)action(*this,Key::Park,"B","Next span",left,y+195,269);
        else if(grid)action(*this,Key::Park,"B",bench.map.cumulative?"Show force":"Show impulse",left,y+195,269);
        else action(*this,Key::Park,"B",title+"     ›",left,y+195,269);
    }else{
    value(y+127,task.kind==ImpactCase::MPDB?"Each":task.kind==ImpactCase::AE?"Trolley":"Speed",fmt("%.0f km/h",saved?clip.kmh:task.kmh),Key::Down,Key::Up);
    string direction=saved?"Point":isDoor(task.ajar)?"Outward":task.side()||task.kind==ImpactCase::AE?"Aim X":task.kind==ImpactCase::MPDB?"Cart Y":"Car Y";
    value(y+170,direction,saved?fmt("X %.2f   Y %+.2f",clip.at.x,clip.at.y):fmt("%+.2f m",task.offset),Key::A,Key::D);
    if(!saved)text(padHints()?"↑ ↓  Speed       LS  Offset":"↑ ↓  Speed       A D  Offset",left,y+208,14,muted,Medium);
    else if(bench.strikes.size()>1){
        action(*this,Key::A,"A","Prev",left,y+205,91);
        action(*this,Key::D,"D","Next",left+178,y+205,91);
        text(fmt("%d / %d",bench.impactIndex+1,int(bench.strikes.size())),left+135,y+205,15.2,white,Digits,.5);
    }
    }
    double w=269;
    rect(left,y+234,w,1,white,.21);
    double pos=y+267;
    auto& gauge=bench.probe;
    if(bay){
        drawFootwell();
        action(*this,Key::Map,"M","3D view",W-174,top+69,137,true);
        action(*this,Key::Camera,"C","Next view",W-323,top+69,140);
        action(*this,Key::Inspect,"I","Largest change",W-504,top+69,172);
    }else if(ruler){
        drawRuler();
        action(*this,Key::Rear,"Z","3D view",W-174,top+69,137,true);
        action(*this,Key::Camera,"C","Next view",W-321,top+69,138);
        action(*this,Key::Inspect,"I","Largest change",W-504,top+69,174);
    }else if(grid){
        bool pole=bench.map.pole;
        if(pole)drawPole();else drawWall();
        if(!measured)action(*this,Key::Park,"B",bench.map.cumulative?"Show force":"Show impulse",W-503,top+69,166);
        action(*this,pole?Key::Options:Key::Map,pole?"O":"M","3D view",W-174,top+69,137,true);
        action(*this,Key::Inspect,"I","All cells",W-327,top+69,143);
    }else{
    if(gauge)drawMeasurement(left,pos,w);
    else if(wave)statistics(clip,bench.channel,left,pos,w);
    else if(bench.follow!=Panel::Shell&&!bench.sectionView)partStatus(*this,lab,left,pos,w);
    else {
    bool structure=bench.structural();
    overline(structure?"INTERNAL STRUCTURE":"IMPACT RESPONSE",left,pos,soft);
    auto row=[&](const string& name,const string& measure,RGB shade=white){
        pos+=34.;text(name,left,pos,15.6,muted,Medium);
        text(measure,left+w,pos,16.,shade,Digits,1);
    };
    if(structure){
        row("Inner set",fmt("%.0f mm",m.innerSet*1000),m.innerSet>.03?apricot:white);
        row("Absorber loss",fmt("%.0f J",m.padSet+m.viscous));
        row("Drive mounts lost",fmt("%d / %d",m.dislodged,clip.spec.load.rearDriveOnly()?3:6),m.dislodged?apricot:white);
        row("Shafts lost",fmt("%d / %d",m.shafts,clip.spec.load.rearDriveOnly()?2:4),m.shafts?apricot:white);
        row("Shed skin patches",fmt("%d",m.shed),m.shed?apricot:white);
    }else{
        row("Vehicle speed",fmt("%.1f km/h",m.speed));
        if(foam)row("Barrier crush",fmt("%.0f mm",state.shell.barrierCrush*1000),ice);
        else if(state.trolley.enabled())row("Trolley crush",fmt("%.0f mm",state.trolley.maxSet*1000),ice);
        else row("Change in velocity",fmt("%.2f m/s",m.deltaV));
        row("Outer set",fmt("%.0f mm",m.permanent*1000),m.permanent>.03?apricot:white);
        row("Plastic work",fmt("%.1f kJ",m.work*.001));
        row("Failed links",fmt("%d",m.broken));
    }
    int id=m.deepest(structure)>=0?m.deepest(structure):clip.point;
    if(!measured&&!bench.sectionView&&(panels||clip.frames.back().shell.impactFrame.moving)){
        action(*this,Key::Park,"B","Follow a panel",left,pos+62,w);
    }else if(id>=0){
        const auto& g=frameDef().patch[id];const auto& sheet=section(g.zone);
        rect(left,pos+28,w,1,white,.2);
        overline(m.deepest(structure)<0?"FIRST CONTACT":structure?"MAX INTERNAL MOTION":"MAX PANEL MOTION",left,pos+55);
        text(sheet.name,left,pos+85,21.5,white,Bold);
        text(fmt("%s   /   %.2f mm",sheet.metal().name,sheet.gauge),left,pos+113,15.4,muted,Medium);
    }
    }
    double dx=347,dy=dividerY-35;
    double tabW=min(131.,(W-dx-343)/nLayers);
    if(bench.sectionView)drawSection();
    else for(int i=0;i<nLayers;i++){
        static const char* labels[]={"Body","Movement","Contact","Structure","Materials","Inner loads"};
        bool active=bench.layer==i&&!bench.original;
        double x=dx+i*tabW;
        rect(x,dy-20,tabW-4,40,active?white:coal,active?.94:.663,6);
        text(labels[i],x+tabW*.5-2,dy,15.7,active?coal:white,active?Bold:Medium,.5,0,1,tabW-8);
        hit(x,dy-20,tabW-4,40,Click::Layer,i);
    }
    if(!bench.sectionView&&bench.original){
        rect(W*.6-101,126,202,41,coal,.819,21);
        text("Original body",W*.6,146,18,white,Bold,.5);
    }else if(!bench.sectionView&&(bench.layer==1||bench.layer==2)){
        double x=dx+4,w=245;
        RGB colors[]={0x233d50,0x04b3bc,0xf6d03a,0xff3d13};
        for(int i=0;i<3;i++)gradient(x+i*w/3.,dy-56,w/3.+.4,7,colors[i],colors[i+1],1.,1.);
        text(bench.layer==1?"0 mm":"No contact",x,dy-72,13,white,Digits);
        text(bench.layer==1?fmt("%.0f mm",100*clamp(ceil(clip.travelMax()/.1),1.,15.)):"High load",x+w,dy-72,13,white,Digits,1);
        text(bench.layer==1?"25 mm contours":"Peak contact load per patch",x+w+18,dy-53,14,muted,Medium);
    }else if(!bench.sectionView&&bench.layer>=3){
        double x=dx+6;
        auto legend=[&](RGB color,string label){
            circle(x,dy-54,5,color);x+=text(label,x+12,dy-54,14.3,white,Medium)+38;
        };
        if(bench.layer==3){
            legend(0x72889a,"Low strain");legend(0x72deca,"Loaded");legend(0xff9f40,"Yielded");legend(0xff4333,"Failed");
        }else if(bench.bearings()){
            legend(0x59d3c8,"5 kN");legend(0xffcc53,"25 kN");legend(0xff5233,"60+ kN");
            text("Peak between layers",x+5,dy-54,14.3,white,Medium);
            double tx=x+169;
            string action=gauge?"J   Follow contact":"I   Strongest pair";
            rect(tx,dy-71,151,34,coal,.91,6);
            text(action,tx+75,dy-54,15.2,white,Medium,.5);
            hit(tx,dy-71,151,34,Click::KeyAction,int(gauge?Key::Events:Key::Inspect));
        }else{
            legend(0x89cee5,"Aluminium");legend(0xfbc673,"Steel");legend(0xff875c,"HSS");legend(0xea5562,"UHSS");legend(0x8be4c6,"Glass");legend(0x908dba,"Polymer");
        }
    }
    action(*this,Key::Camera,"C",bench.sectionView?"Next cut":lens(bench.camera),W-315,dy,133);
    action(*this,Key::Ghost,"Y",bench.original?"Damage":"Original",W-173,dy,137,bench.original);
    double fly=top+68;
    if(bench.sectionView){
        action(*this,Key::S,"S","3D view",W-174,fly,137,true);
        action(*this,Key::Reverse,"G",bench.barrier==2?"Target off":"Target on",W-330,fly,147);
    }else{
        text(padHints()?"LB  RB  Tests     /     RS  Orbit     /     LS  Aim or zoom":
             bench.pickups?"Select a sensor   /   Drag to orbit   /   Scroll to zoom":
              "Click to measure   /   Drag to orbit   /   Scroll to zoom",W-37,fly,15.5,white,Medium,1);
        action(*this,Key::Reverse,"G",bench.showTarget(lab)?"Hide target":"Show target",W-197,fly+44,162);
        action(*this,Key::S,"S","Section",W-346,fly+44,140);
        if(!gauge&&clip.point>=0)action(*this,Key::Inspect,"I","Deepest point",W-530,fly+44,175);
        if(clip.signals.pole)action(*this,Key::Options,"O","Pole print",W-(measured?850:686),fly+44,146);
        double last=(measured||clip.intrusion)?(clip.signals.pole?850:695):(clip.signals.pole?686:530);
        action(*this,Key::Rear,"Z","Dimensions",W-last-158,fly+44,149);
    }
    if(clip.intrusion&&!bench.sectionView)action(*this,Key::Map,"M","Footwell",W-695,fly+44,156);
    else if(measured&&!bench.sectionView){
        if(!gauge&&(bench.pickups||clip.signals.station(bench.channel)))drawPickups();
        if(task.study==Study::Wall)action(*this,Key::Map,"M","Wall grid",W-682,fly+44,143);
        else action(*this,Key::Map,"M",bench.pickups?"Hide sensors":"Sensors",W-695,fly+44,156,bench.pickups);
    }
    }
    double cy=dividerY+32;
    if(calculation){
        int pc=calculation->progress.percent.load(std::memory_order_relaxed);
        overline(saved?"RESTORING DRIVE":"SIMULATING",left,cy+12,ice);
        text(fmt("%d%%",pc),left,cy+49,31,white,Digits,0,-.98);
        double x=left+227,w=W-x-46;
        rect(x,cy+43,w,5,white,.16,2);
        rect(x,cy+43,max(2.,w*pc*.01),5,ice,.95,2);
        text(saved?"Replaying recorded inputs":"Calculating contact and deformation",x,cy+13,17.,white,Medium);
        text(afterSolve.empty()?"":"Playback input queued",x+w,cy+13,15.4,ice,Medium,1.);
    }else{
    double instrumentTime=bench.map.sampleTime(m.ms);
    text(fmt("%+.0f ms",instrumentTime),left,cy+18,36.5,white,Digits,0,-1.26);
    overline(lab.playing?"PLAYING":lab.index==lab.end()?"END OF RUN":"PAUSED",left+1,cy+59,lab.playing?ice:muted);
    double x=269,plotWidth=W-x-39;
    auto readout=[&](RGB color,string label,string value,double x0){
        circle(x0,cy,4.7,color);
        double end=x0+16+text(label,x0+13,cy,15.,muted,Medium);
        text(value,end+7,cy,17,white,Digits);
    };
    if(bay){
        auto& table=clip.intrusion;
        int id=bench.footwell,peak=table.peak(id);
        readout(ice,Compartment::names[id],fmt("%.1f mm",table.history[lab.index].movement[id]),x+6);
        readout(accent,"Wheel on body",fmt("%.1f kN",table.force[lab.index]*.001),x+255);
        text(fmt("Peak   %.1f mm    /    %+.0f ms",table.history[peak].movement[id],clip.trace[peak].ms),x+plotWidth,cy,16,white,Digits,1);
    }else if(ruler){
        auto& row=bench.ruler.series();
        readout(ice,"Span change",fmt("%+.2f mm",row.changes[lab.index]),x+6);
        readout(accent,"Impact force",fmt("%.0f kN",m.load*.001),x+240);
        text(fmt("Peak   %+.2f mm    /    %+.0f ms",row.changes[row.peak],clip.trace[row.peak].ms),x+plotWidth,cy,16,white,Digits,1);
    }else if(wave){
        auto& pair=grid?bench.map.curve:clip.signals;int ch=grid?1:bench.channel;
        auto display=[&](const Pulse& line){
            if(instrumentTime<Pulse::ms(0)||instrumentTime>Pulse::ms(Pulse::bins-1))return string("—");
            return fmt(ch==1?"%.1f kN":"%.2f g",line.sample(instrumentTime)[ch]);
        };
        readout(accent,"Model",display(pair.model),x+6);
        if(!grid||bench.map.matched)readout(ice,"NHTSA",display(pair.record),x+213);
        string label=grid?bench.map.title+" force":pair.channel(ch);
        text(label+"   /   2 ms samples",x+plotWidth,cy,16,white,Medium,1);
    }else if(gauge){
        auto& sample=gauge.samples[lab.index];
        bool layers=bench.bearings();
        readout(accent,layers?"Inner load":gauge.joint>=0?"Mount load":gauge.internal()?"Link axial":"Patch force",fmt("%.2f kN",gauge.force(lab.index,layers)*.001),x+6);
        readout(ice,gauge.joint>=0?"Relative travel":"Movement",fmt("%.1f mm",1000*sample.travel),x+230);
        text(fmt("Local peak   %.2f kN     /     %.1f mm",gauge.force(gauge.peak(layers),layers)*.001,
                 1000*gauge.samples[gauge.peakOffset].travel),x+plotWidth,cy,16,white,Digits,1);
    }else{
        readout(accent,"Impact force",fmt("%.0f kN",m.load*.001),x+6);
        readout(ice,bench.structural()?"Inner motion":"Panel motion",fmt("%.0f mm",1000*m.movement(bench.structural())),x+237);
        text(fmt("Peak   %.0f kN     /     %.0f mm",clip.forceMax()*.001,1000*clip.travelMax(bench.structural())),x+plotWidth,cy,16,white,Digits,1);
    }
    if(ruler||bay)drawSpanChart(x,cy+25,plotWidth,56.);
    else if(wave)scope(*this,lab,x,cy+25,plotWidth,56.);
    else chart(*this,lab,x,cy+25,plotWidth,56.);
    }
    action(*this,Key::Space,"SPACE",lab.playing||(calculation&&!saved)?"Pause":!calculation&&lab.index>=lab.end()?"Replay":"Play",left,bottom,144,true);
    double a=left+155;
    action(*this,Key::Reset,"R","Peak",a,bottom,95);a+=104;
    action(*this,Key::Service,"F","End",a,bottom,92);a+=101;
    action(*this,Key::FrameBack,",","−2 ms",a,bottom,103);a+=112;
    action(*this,Key::FrameNext,".","+2 ms",a,bottom,103);a+=112;
    action(*this,Key::Slower,"","−",a,bottom,41);
    text(lab.rate<1?fmt("1/%d×",int(1./lab.rate)):"1×",a+89,bottom,16.9,white,Digits,.5);
    action(*this,Key::Faster,"","+",a+136,bottom,41);
    if(!grid&&!ruler&&!bay&&!bench.sectionView){
        static constexpr const char* labels[]={"Front cutaway","Hood off","Liner off","Fascia off","Foam off","Beams off"};
        int step=bench.layer>=3?0:bench.strip;
        action(*this,Key::Strip,"TAB",labels[step],a+191,bottom,180,step!=0);
        text(padHints()?"←  →  Seek    /    R3  Hide":"U  Hide     /     E  Export CSV",W-194,bottom,15.4,muted,Medium,1,0,1,W-a-584);
    }else text(padHints()?"←  →  Seek    /    R3  Hide":"U  Hide     /     E  Export CSV",W-194,bottom,15.4,muted,Medium,1,0,1,W-a-390);
    action(*this,Key::Help,"H","Controls",W-172,bottom,136);
    double fly=top+68;
    if(!grid&&!ruler&&!bay&&!bench.sectionView&&impact.airbags&&m.ms>0&&bench.camera!=4&&bench.layer==0&&!bench.original){
        string events;
        auto stage=[&](string name,double at){
            if(!at)return;
            if(!events.empty())events+="    ";
            events+=name+(at<clip.zero?string(" earlier"):fmt(" +%.0f ms",(at-clip.zero)*1000));
        };
        stage(impact.airbags&PassengerBag?"Front bags":"Driver bag",impact.frontAt);
        bool pair=impact.seatsAt==impact.curtainsAt;
        stage(pair?"Curtains + seats":"Curtains",impact.curtainsAt);
        if(!pair)stage("Seat bags",impact.seatsAt);
        text(events,W-36,fly+92,15.8,white,Digits,1);
    }
    if(!grid&&!ruler&&!bay&&!bench.sectionView&&state.trolley.enabled())text(fmt("Trolley work    %.1f kJ",state.trolley.work*.001),W-36,fly+117,15.8,ice,Digits,1);
}
}

