#include "gamepad.hpp"
#include "pilot.hpp"
namespace pg::art {
namespace {
using B=PadKey;
using K=Key;
using S=Screen;
double cameraAxis(double x){
    constexpr double dead=.10;
    double v=sat((abs(x)-dead)/(1.-dead));
    return pg::sign(x)*v*(.34+.66*v);
}
Key nextCase(const Pilot& p,int direction){
    auto& l=*p.game.lab;
    auto& task=l.launch;
    int count=task.study==Study::None?int(ImpactCase::Count):5;
    int selected=int(task.kind);
    if(l.clip.fromDrive){count=int(ImpactCase::Count);selected=-1;}
    else if(task.panels()){
        count=Launch::panelTrials;
        for(int i=0;i<count;i++)if(Launch::panelTrial(i).focus==task.focus)selected=i;
    }else if(task.study!=Study::None)selected=int(task.study)-1;
    int first=p.bench.own?-1:0;
    int slot=first+wrapI(selected-first+direction,count-first);
    if(slot>=8)return slot==8?K::Hazards:K::Lamps;
    return slot<0?K::Zero:K(int(K::One)+slot);
}
}
void Gamepad::apply(Pilot& p,PadState pad){
    if(!p.active){*this={};return;}
    auto screen=p.screen;
    bool driving=screen==S::Drive,viewing=screen==S::Lab||screen==S::Inspect||
                 screen==S::Studio||screen==S::Comparison;
    // The trigger switches below are for menu commands only. They
    // are never used as pedal values. A held input cannot become a
    // button press on the first frame after a focus or device change.
    pad[B::LT]=pad.brake>(previous[B::LT]?.24:.66);
    pad[B::RT]=pad.power>(previous[B::RT]?.24:.66);
    if(fresh){previous=pad;aim=abs(pad.x)>.45?pg::sign(pad.x):0;fresh=false;}
    auto pressed=[&](B k){return pad[k]&&!previous[k];};
    auto repeating=[&](B k,bool allow){
        auto& next=repeats[int(k)];
        if(!pad[k]||!allow)next=0.;
        if(pressed(k)){if(allow)next=p.time+.37;return true;}
        if(next>0.&&p.time>=next){next=p.time+.099;return true;}
        return false;
    };
    if(pad.down!=previous.down||std::max({abs(pad.x-previous.x),abs(pad.y-previous.y),
            abs(pad.lookX-previous.lookX),abs(pad.lookY-previous.lookY),
            abs(pad.power-previous.power),abs(pad.brake-previous.brake)})>.052){
        p.usingPad=p.padGuide=true;
    }
    if(p.bindings.open){
        // Menu navigation always uses the standard pad layout. Learn
        // physical names here, before translating driving shortcuts.
        for(int i=0;i<int(B::Count);++i){
            auto b=B(i);
            bool once=pressed(b);
            bool move=!p.bindings.waiting&&(b==B::Up||b==B::Down);
            if((move?repeating(b,true):once)){p.bindings.button(p,b);break;}
        }
        p.device={-pad.x,pad.power,pad.brake,0.,true};
        previous=pad;
        park=mirror=false;
        if(!p.bindings.open)repeats={};
        return;
    }
    const auto& layout=p.bindings.current;
    auto action=[&](B k){return pressed(layout.assigned(k));};
    // A held from selecting Drive, B held from cancelling a menu or
    // LB held from a rear-door command must not leak into driving.
    bool staged=p.game.timing.staged||p.game.practiceStart();
    p.carActions=driving&&!staged&&pad[B::A]&&(p.carActions||pressed(B::A));
    // Let the right stick return to centre before accepting another
    // lid command. Entering the layer mid-look must not open the car,
    // and releasing A first must not tip the camera over.
    bool lift=false;
    // Do not change the surface if the driver entered the map mid-look.
    if(screen!=S::Stations&&!p.tracksMenu())weatherArmed=false;
    else if(abs(pad.lookX)<.38)weatherArmed=true;
    else if(weatherArmed&&abs(pad.lookX)>.76){
        if(p.building())p.tap(pad.lookX>0?K::RedoLane:K::UndoLane);
        else p.tap(pad.lookX>0?K::W:K::S);
        weatherArmed=false;
    }
    bool stationInfo=screen==S::Stations&&!p.navigator.planning&&(GoldView::event(p)>=0||p.passMenu());
    if(!p.building()&&!stationInfo&&screen!=S::Home)angleArmed=false;
    else if(abs(pad.lookY)<.38)angleArmed=true;
    else if(angleArmed&&abs(pad.lookY)>.76&&abs(pad.lookX)<.56){
        p.tap(screen==S::Home?K::Zero:stationInfo||(p.building()&&pad.lookY<0.)?K::Reverse:K::Inspect);
        angleArmed=false;
    }
    // Entering Pause while looking up must not move the sampled slice.
    if(!p.tracksMenu()){sliceRepeat=0.;scan=2;}
    else if(abs(pad.lookY)<.38){scan=0;sliceRepeat=0.;}
    else if(scan!=2&&abs(pad.lookX)<.53&&abs(pad.lookY)>.68){
        int dir=pg::sign(pad.lookY);
        if(dir!=scan||p.time>=sliceRepeat){
            p.tap(dir>0?K::FrameNext:K::FrameBack);
            sliceRepeat=p.time+(dir!=scan?.34:abs(pad.lookY)>.93?.033:.096);
            scan=dir;
        }
    }
    if(!driving||abs(pad.lookY)<.38)liftHeld=liftBlocked=false;
    else if(abs(pad.lookY)>.75&&!liftBlocked){
        lift=liftHeld=p.carActions;
        liftBlocked=true;
    }
    park=driving&&pad[layout.assigned(B::B)]&&(park||(!p.carActions&&action(B::B)));
    mirror=driving&&!p.carActions&&pad[layout.assigned(B::LB)]&&(mirror||action(B::LB));
    p.device={-pad.x,pad.power,pad.brake,double(park),true};
    p.rig.rear=p.pressed(K::Rear)||mirror;
    double turn=cameraAxis(pad.lookX),rise=cameraAxis(pad.lookY);
    double dt=clamp(p.dt,0.,.05);
    p.rig.lookX=p.rig.lookY=0.;
    if(p.rollingRoad){
        p.rollingRoad->orbit(-turn*dt*2.52,rise*dt*1.63);
        p.rollingRoad->zoom=clamp(p.rollingRoad->zoom*std::exp(-cameraAxis(pad.y)*dt*1.4),.55,1.35);
    }else if(p.testStand){
        auto& s=*p.testStand;
        if(front(s.corner)&&(abs(pad.x)>.06||s.steering)){
            auto calibration=p.game.response;
            s.steering=abs(pad.x)>.04;
            s.rack=s.steering?calibration.shape(p.device,1,Controls::Raw,0.).steer:0.;
        }
        double q=max(pad.brake,pad.power);
        if(q>.07||s.triggers){
            s.triggers=q>.035;
            double command=clamp(pad.power-pad.brake,-1.,1.);
            s.travel=s.triggers?int(std::round(command*(command>0?110:100))):0;
        }
        s.yaw=wrap(s.yaw-turn*dt*2.52);s.pitch=clamp(s.pitch+rise*dt*1.63,-.16,1.52);
    }else if(screen==S::Photo){
        p.photo.analogue(-turn,rise,cameraAxis(pad.x),cameraAxis(pad.y),
                         cameraAxis(pad.power-pad.brake),dt);
    }else if(p.orbiting()){
        if(!p.scrub&&!p.rig.drag){
            if(turn||rise)p.orbit(-turn*dt*365.,rise*dt*321.);
            if(abs(pad.x)<.45&&abs(pad.y)>.39)p.scroll(pad.y*dt*23.);
        }
    }else if(viewing){
        if(!p.rig.drag&&!p.scrub&&!(screen==S::Lab&&p.bench.help)){
            if(turn||rise)p.orbit(-turn*dt*343.,rise*dt*310.);
            double zoom=cameraAxis(pad.y);
            if(zoom)p.scroll(zoom*dt*23.);
        }
    }else if((driving&&!p.carActions&&!liftHeld)||screen==S::Replay){
        p.rig.lookX=turn;p.rig.lookY=rise;
    }
    auto tap=[&](K key){if(p.screen==screen)p.tap(key);};
    bool leave=(screen!=S::Lab&&pressed(B::Menu))||(!driving&&pressed(B::B));
    bool options=pressed(B::Options);
    if(!p.quitPrompt&&screen==S::Pause&&pressed(B::R3)&&p.game.stage.car)tap(K::Ghost);
    else if(!p.quitPrompt&&((screen==S::Home&&pressed(B::Menu))||(screen==S::Pause&&pressed(B::R3))))tap(K::Strip);
    else if(leave)tap(K::Back);
    else if(screen==S::Tour){
        if(repeating(B::Left,true))tap(K::Left);
        else if(repeating(B::Right,true))tap(K::Right);
        if(repeating(B::Up,true))tap(K::Up);
        else if(repeating(B::Down,true))tap(K::Down);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::A))tap(K::Accept);
        else if(pressed(B::X))tap(K::Space);
        else if(pressed(B::Y))tap(K::Reset);
    }
    else if(screen==S::Discover){
        if(repeating(B::Left,true)||pressed(B::LB))tap(K::Left);
        else if(repeating(B::Right,true)||pressed(B::RB))tap(K::Right);
        if(repeating(B::Up,true))tap(K::Up);
        else if(repeating(B::Down,true))tap(K::Down);
        if(pressed(B::A))tap(K::Accept);
        else if(pressed(B::X))tap(K::Space);
        else if(pressed(B::Y))tap(K::Reset);
        else if(pressed(B::L3))tap(K::Reverse);
        else if(pressed(B::R3))tap(K::Overlay);
    }
    else if(p.rollingRoad){
        if(repeating(B::Left,true))tap(K::Left);
        if(repeating(B::Right,true))tap(K::Right);
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::R3))tap(K::Export);
        if(pressed(B::L3))tap(K::Reverse);
        if(pressed(B::A))tap(K::Accept);
        else if(pressed(B::X))tap(K::Space);
        else if(pressed(B::Y))tap(K::Reset);
    }
    else if(screen==S::School){
        if(pressed(B::L3))tap(K::W);
        if(pressed(B::Up))tap(K::Up);
        if(pressed(B::Down))tap(K::Down);
        if(pressed(B::Left))tap(K::Left);
        if(pressed(B::Right))tap(K::Right);
        if(pressed(B::A))tap(K::Accept);
        if(pressed(B::X))tap(K::Space);
        if(pressed(B::Y))tap(K::Reset);
    }
    else if(screen==S::Coach){
        if(pressed(B::Up))tap(K::Up);
        if(pressed(B::Down))tap(K::Down);
        if(repeating(B::Left,true))tap(K::Left);
        if(repeating(B::Right,true))tap(K::Right);
        if(repeating(B::LT,true))tap(K::FrameBack);
        if(repeating(B::RT,true))tap(K::FrameNext);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::X))tap(K::Camera);
        if(pressed(B::R3))tap(K::Telemetry);
        if(pressed(B::L3))tap(K::Tow);
        if(pressed(B::A))tap(K::Accept);
        if(pressed(B::Y))tap(K::Reset);
    }
    else if(screen!=S::Stations&&pressed(B::R3)&&GoldView::event(p)>=0)tap(K::Reverse);
    else if(p.picker.active()){
        if(pressed(B::Up))tap(K::Up);
        if(pressed(B::Down))tap(K::Down);
        if(repeating(B::Left,true))tap(K::Left);
        if(repeating(B::Right,true))tap(K::Right);
        if(repeating(B::LT,true))tap(K::FrameBack);
        if(repeating(B::RT,true))tap(K::FrameNext);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::X))tap(K::Space);
        if(pressed(B::Y))tap(K::Reset);
        if(pressed(B::A))tap(K::Accept);
    }
    else if(screen==S::Pause&&pressed(B::LT)&&(p.game.canRetry()||p.game.retry))tap(K::Rewind);
    else if(screen==S::Pause&&p.game.retry&&pressed(B::R3))tap(K::KeepDrive);
    else if(screen==S::Lab&&pressed(B::Menu))tap(K::Help);
    else if(screen==S::Lab&&p.bench.help){
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(pressed(B::Left))tap(K::Left);
        if(pressed(B::Right))tap(K::Right);
        if(pressed(B::A))tap(K::Accept);
    }
    else if(screen==S::Photo){
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(repeating(B::Left,true))tap(K::Left);
        if(repeating(B::Right,true))tap(K::Right);
        if(repeating(B::L3,true))tap(K::FrameBack);
        if(repeating(B::R3,true))tap(K::FrameNext);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::X))tap(K::Overlay);
        if(pressed(B::A))tap(K::Accept);
        if(pressed(B::Y))tap(K::Reset);
        if(options)tap(K::Export);
    }
    else if(screen==S::Pause&&pressed(B::Right))tap(K::Photo);
    else if(screen==S::Replay&&options&&(!p.plot.open||p.hideHUD))tap(K::Photo);
    else if(screen==S::Repeat){
        if(pressed(B::X))tap(K::Space);
        if(repeating(B::LT,true))tap(K::FrameBack);
        if(repeating(B::RT,true))tap(K::FrameNext);
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(repeating(B::Left,true))tap(K::Left);
        if(repeating(B::Right,true))tap(K::Right);
        if(pressed(B::LB))tap(K::PaintMinus);
        if(pressed(B::RB))tap(K::PaintPlus);
        if(pressed(B::A))tap(K::Accept);
        if(pressed(B::Y))tap(K::Reset);
    }
    else if((screen==S::Home||screen==S::Pause)&&pressed(B::RT))tap(K::Seven);
    else if((screen==S::Home||screen==S::Pause)&&pressed(B::Left))tap(K::Eight);
    else if((screen==S::Home&&pressed(B::Right))||((screen==S::Pause||screen==S::Log)&&pressed(B::L3)))tap(K::Nine);
    else if(screen==S::Highlights||screen==S::Log){
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(repeating(B::Left,true)||pressed(B::LB))tap(K::Left);
        if(repeating(B::Right,true)||pressed(B::RB))tap(K::Right);
        if(pressed(B::A))tap(K::Accept);
        else if(pressed(B::X))tap(K::Space);
        else if(pressed(B::Y))tap(K::Reset);
        else if(screen==S::Highlights&&options)tap(K::Options);
        else if(screen==S::Log&&pressed(B::RT))tap(K::Seven);
    }
    else if(screen==S::Library){
        if(repeating(B::Up,true))tap(K::Up);
        if(repeating(B::Down,true))tap(K::Down);
        if(pressed(B::Left)||pressed(B::Right)||pressed(B::LB)||pressed(B::RB))tap(K::Strip);
        if(pressed(B::A))tap(K::Accept);
        else if(pressed(B::Y))tap(K::Save);
        else if(pressed(B::X))tap(K::Ghost);
        else if(pressed(B::R3))tap(K::Load);
        else if(pressed(B::L3))tap(K::Telemetry);
    }
    else if(screen==S::Pause&&pressed(B::LB))tap(K::Library);
    else if(screen==S::Pause&&pressed(B::RB))tap(K::Save);
    else if(options)tap(screen==S::Lab?K::Replay:K::Options);
    else if(driving){
        if(staged&&pressed(B::A))tap(K::Accept);
        else if(p.carActions){
            if(lift)tap(pad.lookY>0.?K::Slower:K::Faster);
            if(pressed(B::Left))tap(K::Six);
            if(pressed(B::Right))tap(K::Seven);
            if(pressed(B::LB))tap(K::Eight);
            if(pressed(B::RB))tap(K::Nine);
            if(pressed(B::B))tap(K::Beam);
            if(pressed(B::Up))tap(K::Lamps);
            if(pressed(B::Down))tap(K::Hazards);
            if(pressed(B::L3))tap(K::FrameBack);
            if(pressed(B::R3))tap(K::FrameNext);
            if(pressed(B::X))tap(K::Reveal);
            if(pressed(B::Y))tap(K::Tow);
        }else{
            if(action(B::X))tap(K::Reverse);
            if(action(B::Y))tap(K::Reset);
            if(action(B::RB))tap(K::Camera);
            if(action(B::Up))tap(K::Telemetry);
            if(action(B::Down))tap(K::Inspect);
            if(action(B::Left))tap(K::Map);
            if(action(B::Right))tap(K::Events);
            if(action(B::L3))tap(K::Zero);
            if(action(B::R3))tap(p.monitor?K::Accept:K::Overlay);
        }
    }else{
        bool lab=screen==S::Lab,replay=screen==S::Replay;
        bool fastRows=screen==S::Stations||screen==S::Events||screen==S::Settings||
                      screen==S::Pause||screen==S::Home;
        bool fastValues=(screen==S::Result&&p.game.mode==Mode::Lap)||screen==S::Stations||(screen==S::Settings&&(p.page==3||p.page==5||p.testStand))||lab||replay||screen==S::Comparison;
        if(repeating(B::Up,fastRows))tap(K::Up);
        if(repeating(B::Down,fastRows))tap(K::Down);
        if(repeating(B::Left,fastValues))tap(K::Left);
        if(repeating(B::Right,fastValues))tap(K::Right);
        if(lab&&p.screen==screen){
            if(pressed(B::LB))tap(nextCase(p,-1));
            if(pressed(B::RB))tap(nextCase(p,1));
            if(pressed(B::L3))tap(K::Park);
            if(pressed(B::LT))tap(K::Reverse);
            if(pressed(B::RT))tap(K::Camera);
            int step=(pad.x>.77)-(pad.x<-.77);
            if(step&&step!=aim){
                if(p.bench.sectionView||p.bench.footwell>=0||p.bench.ruler.active())
                    tap(step>0?K::Load:K::Save);
                else tap(step>0?K::D:K::A);
            }
            if(abs(pad.x)<.45||step)aim=step;
        }else if(replay){
            if(p.plot.open&&!p.hideHUD){
                if(pressed(B::LB))tap(K::PaintMinus);
                if(pressed(B::RB))tap(K::PaintPlus);
                if(pressed(B::R3))tap(K::Reverse);
                if(pressed(B::L3))tap(K::Rear);
                int axis=abs(pad.x)>.72?pg::sign(pad.x):0;
                if(axis&&axis!=aim)p.plot.stepFocus(axis);
                if(abs(pad.x)<.45||axis)aim=axis;
            }else{
                if(pressed(B::L3))tap(K::W);
                if(pressed(B::LB))tap(K::Inspect);
                if(pressed(B::RB))tap(K::Camera);
            }
            if(repeating(B::LT,true))tap(K::FrameBack);
            if(repeating(B::RT,true))tap(K::FrameNext);
            if(pressed(B::Y)){
                if(p.experiment.watching())tap(K::Ghost);
                else{resume=true;resumeAt=p.time;}
            }
        }else if(screen==S::Comparison){
            if(pressed(B::LB))tap(K::FrameBack);
            if(pressed(B::RB))tap(K::FrameNext);
        }else if(screen==S::Result&&p.game.mode==Mode::Lap){
            if(pressed(B::LB))tap(K::PaintMinus);
            if(pressed(B::RB))tap(K::PaintPlus);
        }else if(screen==S::Result&&p.game.mode==Mode::Trials){
            if(pressed(B::LB))tap(K::Replay);
            if(pressed(B::RB)&&p.game.stageImpact(p.game.car))tap(K::Reveal);
        }else if(screen==S::Result&&p.game.mode==Mode::Compare&&p.game.blind()&&p.compareMask==3){
            if(pressed(B::LB))tap(K::A);
            if(pressed(B::RB))tap(K::Park);
        }else if(screen==S::Studio||screen==S::Home||screen==S::Help||screen==S::Inspect||screen==S::Settings||screen==S::Stations||screen==S::Events){
            if(pressed(B::LB))tap(K::PaintMinus);
            if(pressed(B::RB))tap(K::PaintPlus);
            if(screen==S::Home&&pressed(B::L3))tap(K::Four);
            if(screen==S::Home&&pressed(B::LT))tap(K::Six);
            if(screen==S::Studio&&pressed(B::L3)&&p.rig.showcase>=7)tap(p.rig.showcase==7?K::Eight:K::Nine);
            if(screen==S::Settings&&p.page==3&&pressed(B::L3))tap(K::Map);
            if(p.soundPage()&&pressed(B::R3))tap(K::Mute);
        }
        if(pressed(B::A))tap(replay?K::Space:K::Accept);
        if(pressed(B::X)){
            if(replay)tap(K::Strip);
            else if(screen==S::Home)tap(K::Inspect);
            else if(screen==S::Result)tap(p.game.mode==Mode::Compare&&!p.game.blind()?K::Telemetry:K::Inspect);
            else if(screen==S::Inspect)tap(K::Reveal);
            else if((screen==S::Settings&&p.page==2)||p.picture()||p.soundPage()||p.kitRow()||p.tireRow()||p.waterRow()||p.drivetrainRow())tap(K::Space);
            else if(screen==S::Settings&&p.page!=3)tap(K::Help);
            else if(screen==S::Pause)tap(K::Service);
            else if(screen==S::Comparison)tap(K::Ghost);
            else tap(K::Space);
        }
        if(pressed(B::Y)&&!replay)tap(screen==S::Home?K::Three:K::Reset);
        if(screen==S::Stations||p.tracksMenu()){
            if(p.curbStation()||p.canAim()||p.packageMenu()||p.lineMenu()||p.tracksMenu()){
                int step=(pad.x>.77)-(pad.x<-.77);
                if(step&&(step!=aim||(curbRepeat>0.&&p.time>=curbRepeat))){
                    tap(step>0?K::D:K::A);
                    curbRepeat=p.time+(step!=aim?.36:.105);
                }
                if(abs(pad.x)<.45||step)aim=step;
            }else{curbRepeat=0.;aim=abs(pad.x)>.45?pg::sign(pad.x):0;}
            if(screen==S::Stations){
                if(repeating(B::LT,true))tap(K::FrameBack);
                if(repeating(B::RT,true))tap(K::FrameNext);
                if(pressed(B::L3))tap(K::One);
                if(pressed(B::R3))tap(K::Two);
            }
        }else if(pressed(B::R3)&&!(replay&&p.plot.open&&!p.hideHUD))tap(screen==S::Home?K::Five:screen==S::Settings&&p.page==3?K::Camera:K::Overlay);
    }
    if(!pad[B::Y]||p.screen!=S::Replay||screen!=S::Replay)resume=false;
    p.resumeProgress=resume?sat((p.time-resumeAt)/.65):0.;
    if(p.resumeProgress>=1.){
        resume=false;p.resumeProgress=0.;tap(K::Accept);
    }
    if(p.screen!=screen){
        park=mirror=false;repeats={};curbRepeat=0.;aim=abs(pad.x)>.45?pg::sign(pad.x):0;
        p.device.park=0.;p.rig.rear=false;
    }
    if(screen==S::Lab&&(pressed(B::Menu)||pressed(B::B)||pressed(B::A))){
        repeats={};curbRepeat=0.;aim=abs(pad.x)>.45?pg::sign(pad.x):0;
    }
    previous=pad;
}
} // namespace pg::art
