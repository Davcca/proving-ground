// A local export of solved drives and ImpactLab snapshots. Only the
// camera moves and telemetry strip are specific to the film.
#include "pilot.hpp"
#include "draw.hpp"
#include "sound.hpp"
#include <bit>
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using namespace pg::art::ui;
namespace {
constexpr int fps=50,samples=48000/fps;
enum Shot {Overview,DriverSeat,Imprint,Probe,Section,Truss,Nose,Corner,Face,Post,Graph,
           Door,Lid,Flight,Throttle,Monitor,Braking,Ridge,Open,Roll};
using Case=ImpactCase;
struct Take {
    Case test;
    Shot shot;
    const char* title;
    const char* label;
    int from,to,frames;
    Study source=Study::None;
    int trial=-1;
    double launchSpeed=0.;
};
constexpr Take edit[]={
    {Case::Side,Overview,"Side pole","32 km/h    /    75°    /    254 mm",0,160,161},
    {Case::Side,DriverSeat,"Curtain deployment","Driver view",23,108,86},
    {Case::Side,Imprint,"Door and sill","Pole hidden",23,204,182},
    {Case::Side,Probe,"Probe","",30,119,145},
    {Case::Side,Section,"Section","",30,119,145},
    {Case::Side,Truss,"Side structure","Member strain",24,144,121},
    {Case::Wall,Nose,"Full width","50 km/h    /    Rigid barrier",5,130,126},
    {Case::Wall,Corner,"Front structure","After separation",131,247,117},
    {Case::HeadOn,Post,"Front pole","50 km/h    /    254 mm",0,161,162},
    {Case::HeadOn,Corner,"Bumper and bonnet","Pole hidden",162,245,84},
    {Case::MPDB,Overview,"Moving barrier","50 + 50 km/h    /    50% overlap",0,172,173},
    {Case::MPDB,Face,"Left corner","Barrier hidden",107,247,141},
    {Case::AE,Overview,"Side barrier","60 km/h    /    Stationary car",0,157,158},
    {Case::AE,Imprint,"Two doors","Barrier hidden",138,247,110},
    {Case::Side,Graph,"Comparison","",13,147,216,Study::Pole},
    {Case::Side,Imprint,"Side pole","Q    /    Crash lab            1    /    Side pole",158,249,100}
};
constexpr Take tour[]={
    {Case::Count,Throttle,"Full throttle","RT    /    Ice & snow",0,1290,130},
    {Case::Count,Monitor,"Trigger feedback","L3    /    R3",1300,3070,178},
    {Case::Count,Braking,"Wet stop","LT    /    Wet straight",0,2490,250},
    {Case::Count,Ridge,"One-wheel bump","50 mm    /    Driver side",1850,2600,151},
    {Case::Side,Overview,"Side pole","32 km/h    /    75°    /    254 mm",0,162,163},
    {Case::Side,DriverSeat,"Curtain deployment","Driver view",23,108,86},
    {Case::Side,Imprint,"Door and sill","Pole hidden",23,204,182},
    {Case::Side,Section,"Section","",30,119,145},
    {Case::Side,Truss,"Side structure","Member strain",24,144,121},
    {Case::Count,Open,"Powered trunk","A + right stick down",0,1760,177},
    {Case::Rear,Lid,"Raised trunk","50 km/h    /    Rear pole",0,319,183,Study::None,9},
    {Case::Rear,Door,"Driver’s door","24 km/h    /    Open door",0,244,149,Study::None,0,24.},
    {Case::Rear,Door,"Driver’s door","32 km/h    /    Same position",0,244,149,Study::None,0},
    {Case::Rear,Flight,"Follow the door","32 km/h    /    After release",245,870,155,Study::None,0},
    {Case::HeadOn,Post,"Front pole","50 km/h    /    254 mm",0,161,162},
    {Case::HeadOn,Corner,"Bumper and hood","Pole hidden",162,245,84},
    {Case::MPDB,Overview,"Moving barrier","50 + 50 km/h    /    50% overlap",0,172,173},
    {Case::Count,Roll,"Rollover","Ditch    /    Rolling start",1580,4930,336}
};
void headings(Pilot& p,const Take& cut){
    auto& overlay=p.overlay;
    constexpr int W=1600,H=900;
    overlay.begin(W,H);
    constexpr RGB ink=0x070b0f;
    overlay.gradient(0,0,W,178,ink,ink,.88,0,true);
    overlay.gradient(0,H-189,W,189,ink,ink,0,.96,true);
    for(int j=0;j<3;j++){
        V o={47.+j*10,56},d={11,-19};
        polygon({o,o+d,o+d+X*6,o+X*6},accent);
    }
    text("PROVING GROUND",101,47,19.,white,Heavy,0,1.56);
    text(cut.test==Case::Count?"TEST AREAS":cut.trial>=0?"PANEL TESTS":"CRASH LAB",344,47,17.,ice,Bold,0,1.66);
    text(cut.label,W-46,47,21.,white,Medium,1);
    text(cut.title,46,834,42.,white,Bold,0,-1.,1,482.);
}
void gauge(double x,const char* label,const char* unit,const string& value,RGB color){
    constexpr double top=799.;
    text(label,x,top,15.2,0xc0c8ce,Bold,0,1.55);
    double width=text(value,x,top+42,34,color,Digits,0,-.8);
    text(unit,x+width+9,top+45,20.,0xcbd6da,Medium);
}
void dial(Pilot& p,Renderer& render,const Take& cut){
    auto& lab=*p.game.lab;auto& m=lab.current();
    headings(p,cut);
    auto& clip=lab.clip;
    gauge(579,"TIME","ms",fmt("%+.0f",m.ms),white);
    if(cut.trial>=0){
        auto id=lab.launch.focus;
        auto& motion=lab.view.state.shell.impactFrame.parts[int(id)];
        gauge(767,"HINGES","of 2",fmt("%d",std::popcount(motion.holding(id)&3u)),ice);
        gauge(957,"PANEL LOAD","kN",fmt("%.1f",motion.load*.001),accent);
        text("PANEL",1246,799,15.2,0xc0c8ce,Bold,0,1.55);
        text(motion.phase(),1246,841,32,white,Bold);
        double progress=double(lab.index)/lab.end();
        rect(48,889,1504,2.,white,.21);
        rect(48,888,1504*progress,4.,ice);
        for(auto& e:clip.events(id))rect(48+1504.*e.frame/lab.end(),881,2.,11.,white);
        p.overlay.submit(render);
        return;
    }
    gauge(761,"BODY FORCE","kN",fmt("%.0f",m.load*.001),accent);
    gauge(964,"MAX MOVEMENT","mm",fmt("%.0f",m.travel*1.e3),ice);
    double x=1180,w=374,y=859;
    auto point=[&](int k,bool force){
        double t=double(k)/lab.end();
        auto& a=clip.trace[k];
        return V{x+w*t,y-67.*(force?a.load/max(1.,clip.forceMax()):a.travel/max(.0001,clip.travelMax()))};
    };
    rect(x,y,w,1.4,white,.28);
    rect(point(clip.first,true).x,y-80,1.,80.,white,.32);
    for(bool force:{true,false}){
        RGB tint=force?accent:ice;
        std::vector<V> path;
        for(int i=0;i<=lab.end();i++)path.push_back(point(i,force));
        stroke(path,tint,1.6,.34);
        path.resize(lab.index+1);
        stroke(path,tint,2.6,.99);
        auto b=path.back();circle(b.x,b.y,4,tint);
    }
    p.overlay.submit(render);
}
void setup(Pilot& p,const Take& cut){
    auto& b=p.bench;
    if(!p.game.lab){
        p.game.lab=std::make_unique<ImpactLab>();
        p.screen=Screen::Lab;
    }
    auto& lab=*p.game.lab;
    Launch test{cut.test};test.kmh=test.reference();
    if(cut.source!=Study::None)test=Launch::measured(cut.source);
    if(cut.trial>=0)test=Launch::panelTrial(cut.trial);
    if(cut.launchSpeed>0.)test.kmh=cut.launchSpeed;
    if(lab.clip.frames.empty()||lab.launch.kind!=test.kind||lab.launch.study!=test.study||
       lab.launch.focus!=test.focus||lab.launch.kmh!=test.kmh){
        if(!lab.prepare(test,{}))throw std::runtime_error("Launch failed");
    }
    if(cut.to>lab.end())throw std::runtime_error("Shot outside the solved clip");
    b={};
    b.hidden=cut.shot!=Probe&&cut.shot!=Section&&cut.shot!=Graph;
    b.camera=cut.shot==Probe?1:0;
    b.follow=test.focus;b.resetCamera(lab.clip);
    b.barrier=(cut.trial>=0||cut.shot==Overview||cut.shot==Nose||cut.shot==Post||cut.shot==DriverSeat||cut.shot==Section)?1:2;
    if(cut.shot==Probe||cut.shot==Section){
        p.measurePanel(lab.clip.trace[lab.clip.peakOffset].point);
        b.level=.59;b.sectionView=cut.shot==Section;
    }
    if(cut.shot==Truss)b.layer=3;
    if(cut.shot==Graph){b.layer=0;b.channel=1;b.barrier=0;}
    lab.rate=.0625;
}
void lens(Pilot& p,Frame& f,const Take& cut,double t){
    auto& car=p.game.shown();
    auto pose=car.frame();
    auto show=[&](V eye,V at,double fov,int view=3){
        f.camera={pose*eye,pose*at,pose.r.c,fov};
        f.camera.view=view;f.camera.near=.023;
    };
    switch(cut.shot){
        case DriverSeat:show({1.285,.375,1.125},{3.67,.755,.923},62,1);break;
        case Imprint:{
            double a=mix(1.94,.736,smooth(-.23,1.39,t));
            V target={1.304,.385,.726};
            double pull=cut.from>150?1.39:0.;
            show(target+heading(a)*(3.287+t*(.875+pull))+Z*(.56+.413*t),target,28.);
            break;
        }
        case Nose:{
            Pose fixed=*f.stage;
            f.camera={fixed*V{3.159,4.104,.886+t*.454},fixed*V{2.72,0,.597},Z,26.8};f.camera.view=3;break;
        }
        case Face:case Corner:{
            double a=cut.shot==Face?.826-.68*t:1.034-.752*t;
            V target{2.893,.097,.593};
            show(target+heading(a)*(3.67+t*.807)+Z*(1.362-.684*t),target,29.3);
            break;
        }
        case Post:{
            Pose fixed=*f.stage;
            f.camera={fixed*V{5.291,3.648,4.109},fixed*V{2.643,0,.655},Z,28.};f.camera.view=3;break;
        }
        default:break;
    }
}
// Feed the regular driver and 4 kHz mixer, without opening the actual
// controller. The live overlay shows a peak envelope of the generated
// grip signals. No actuator signal is mixed into the sound track.
struct Drive {
    std::array<touch::Trigger,2> trigger{};
    touch::Synth grips{};
    static constexpr int bins=360;
    std::array<std::array<float,bins>,2> levels{};
    int step=0;
    void start(Pilot& p,const Take& take){
        bool ice=take.shot==Throttle||take.shot==Monitor;
        Location where=ice?Location::Ice:take.shot==Braking?Location::Wet:
            take.shot==Ridge?Location::Bump:take.shot==Open?Location::Pits:Location::Ditch;
        p.launch(Mode::Free,where,!ice&&take.shot!=Open);
        p.game.flags=Controls::Raw;p.gamepad=p.usingPad=p.hideHUD=true;
        p.config.tactile.crisp=true;
        p.config.view=take.shot==Monitor?1:0;
        if(take.shot==Monitor){p.padGuide=true;p.tap(Key::Zero);}
    }
    void advance(Pilot& p,const Take& take,int until){
        while(step<until){
            double t=step*spec::tick;
            Driver in;in.analog=true;
            if(take.shot==Throttle||take.shot==Monitor){
                in.power=t>=.27&&t<5.91;
                in.steer=t<.27?0.:t<1.46?-1.:t<3.52?1.:t<5.52?-1.:0.;
                if(take.shot==Monitor&&(step==1610||step==2340))p.tap(Key::Accept);
            }else if(take.shot==Braking)in.brake=t>=.32;
            else if(take.shot==Open&&step==83)p.game.flags|=Controls::Trunk;
            else if(take.shot==Roll)in.power=t<3.2?.47:0.;
            p.raw=in;p.step(in);
            auto scene=p.feel.pickup.take();
            for(int j=0;j<2;++j)scene.travel[j]=trigger[j].update(j?in.power:in.brake,false,t);
            scene.scale(p.config.tactile);grips.feed(scene);
            touch::Samples data[8];
            grips.render(data,8);
            for(int j=0;j<2;j++){
                if(grips.urgent(j)||step%8==j*4)grips.takePad(j);
                auto& peak=levels[j][step/2%bins];
                if(!(step&1))peak=0.;
                for(auto& q:data)peak=max(peak,abs(q[2+j]));
            }
            ++step;
        }
        p.accumulator=spec::tick;p.dt=1./fps;
        p.driveTime=p.time=p.since=step*spec::tick;
        if(!p.game.car.healthy()||p.game.run.size()!=step)throw std::runtime_error("Invalid driving shot");
    }
    void camera(Pilot& p,Frame& f,const Take& take,double t){
        if(take.shot==Monitor){
            if(!p.monitor||p.monitor->native||!p.monitor->trace.size)
                throw std::runtime_error("Signal preview is not running");
            f.paint=0xb7101e;
            return;
        }
        f.camera.view=3;f.camera.near=.023;f.mirror=false;
        auto pose=p.game.car.frame();
        double u=smooth(-.2,1.22,t);
        auto orbit=[&](V target,double angle,double radius,double height,double lens){
            f.camera.position=pose*(target+heading(angle)*radius+Z*height);
            f.camera.target=pose*target;f.camera.up=Z;f.camera.fov=lens;
        };
        if(take.shot==Throttle){
            f.paint=0xb7101e;
            orbit({1.61+.74*u,.18*u,.618},1.04-.62*u,7.48-2.42*u,1.53-1.11*u,25.);
        }else if(take.shot==Braking){
            f.paint=0xd4e1e9;
            orbit({.64+.26*u,0.,.70},2.91-.81*u,6.21+1.15*u,1.6-.81*u,24.);
        }else if(take.shot==Ridge){
            f.paint=0xb7101e;
            orbit({1.96-1.26*u,.25,.51},1.37+.53*u,5.87+.28*u,.36+.14*u,26.);
        }else if(take.shot==Open){
            f.paint=0xb7101e;
            orbit({-.09-.33*u,.07,.87+.04*u},2.19+.72*u,5.85-1.69*u,.52+.46*u,32.);
        }else{
            f.paint=0xd4e1e9;
            V target=pose*V{1.37,0.,.72};
            target.z=max(target.z,.47);
            f.camera.position=target+V{4.-6.*u,-9.6+.95*u,2.65-1.1*u};
            f.camera.target=target;f.camera.up=Z;f.camera.fov=26.5;
        }
    }
    void overlay(Pilot& p,Renderer& render,const Take& cut){
        headings(p,cut);
        auto& a=p.game.car.state;
        auto pct=[](double x){
            return abs(x)<.005?string("0"):fmt("%s %.0f",x>0?"L":"R",abs(x)*100.);
        };
        if(cut.shot==Throttle){
            gauge(529,"RT","%",fmt("%.0f",100.*a.inputs.power),ice);
            gauge(690,"STICK","%",pct(a.inputs.steer),white);
            gauge(913,"RACK","%",pct(a.rack.travel/spec::rackLimit),ice);
        }else if(cut.shot==Braking){
            gauge(529,"LT","%",fmt("%.0f",100.*a.inputs.brake),accent);
            gauge(690,"SPEED","km/h",fmt("%.0f",3.6*norm(a.v)),white);
            gauge(913,"ABS RELIEF","%",fmt("%.0f",p.feel.pickup.demand(0)*100.),accent);
        }else if(cut.shot==Ridge){
            gauge(529,"SPEED","km/h",fmt("%.0f",3.6*norm(a.v)),white);
            gauge(731,"LEFT FRONT","kN",fmt("%.1f",.001*a.wheels[0].load),accent);
            gauge(938,"LEFT REAR","kN",fmt("%.1f",.001*a.wheels[2].load),ice);
        }else if(cut.shot==Open){
            auto& lid=a.shell.impactFrame.parts[int(Panel::Deck)];
            gauge(529,"TRAVEL","°",fmt("%.1f",lid.angle/deg),ice);
            gauge(727,"LID MASS","kg",fmt("%.1f",panelMass(Panel::Deck)),white);
            gauge(943,"HINGES","of 2",fmt("%d",std::popcount(lid.holding(Panel::Deck)&3u)),ice);
        }else{
            gauge(529,"SPEED","km/h",fmt("%.0f",3.6*norm(a.v)),white);
            gauge(731,"TILT","°",fmt("%.0f",std::acos(clamp(a.body.r.c.z,-1.,1.))/deg),ice);
            gauge(938,"BODY LOAD","kN",fmt("%.0f",.001*a.shell.contact),accent);
        }
        text("GRIP SIGNAL",1151,785,14.,0xc0c8ce,Bold,0,1.43);
        for(int side=0;side<2;side++){
            double y=818.+37*side;
            auto tint=side?ice:accent;
            text(side?"R":"L",1151,y,17.,tint,Bold);
            rect(1179,y-.65,374,1.3,white,.28);
            int head=(step+1)/2;
            for(int k=0;k<bins;k++){
                double h=16.*sqrt(levels[side][(head+k)%bins]);
                if(h>.3)rect(1179.+374.*k/bins,y-h,1.24,h*2.,tint);
            }
        }
        p.overlay.submit(render);
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        if(argc<2)return 2;
        fs::path dir=argv[1];fs::create_directories(dir);
        bool test=false,full=false;
        for(int i=2;i<argc;i++){
            if(string(argv[i])=="--tour")full=true;
            else test=true;
        }
        int w=test?960:1920,h=w*9/16;
        try{
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            Pilot p({});
            std::ofstream track(dir/"sound.f32",std::ios::binary);
            std::ofstream log(dir/"shots.csv");
            if(!track||!log)return 2;
            log<<"shot,start_s,frame_count,first_tick,last_tick,title\n";
            int id=0,frames=0;
            for(auto& cut:full?std::span<const Take>(tour):std::span<const Take>(edit)){
                ++id;
                std::cerr<<id<<"  "<<cut.title<<" @ "<<double(frames)/fps<<" s\n";
                log<<id<<','<<double(frames)/fps<<','<<cut.frames<<','<<cut.from<<','<<cut.to<<','<<cut.title<<'\n';
                bool driving=cut.test==Case::Count;
                Drive drive;
                audio::Synth synth;audio::Pickup mic;
                if(driving)drive.start(p,cut);else setup(p,cut);
                int previous=-1;
                double rate=.002*fps*(cut.to-cut.from)/double(cut.frames-1);
                for(int i=0;i<cut.frames;++i){
                    bool save=i==0||i==cut.frames-1||i==cut.frames/2||i==cut.frames/4||i==cut.frames*3/4;
                    if(test&&!save){frames++;continue;}
                    @autoreleasepool{
                        double t=double(i)/(cut.frames-1);
                        int now=int(std::round(mix(double(cut.from),double(cut.to),t)));
                        if(driving)drive.advance(p,cut,now);
                        else{
                            auto& lab=*p.game.lab;
                            lab.seek(now);
                            lab.playing=i!=cut.frames-1;
                            p.time=double(frames)/fps;
                            if(previous<0)mic.sample(lab.view);
                            else for(int j=previous+1;j<=now;j++)mic.sample(lab.clip.frames[j],lab.clip.frame(j));
                            previous=now;
                            if(cut.shot==Truss){
                                p.bench.azimuth=1.2-.483*t;p.bench.elevation=.254+.263*t;p.bench.zoom=.84;
                            }
                            if(cut.trial>=0){
                                if(cut.shot==Lid){
                                    p.bench.azimuth=1.96+.44*t;p.bench.elevation=.42+.17*t;p.bench.zoom=1.20;
                                }else if(cut.shot==Flight){
                                    p.bench.azimuth=1.27+.82*t;p.bench.elevation=.53+.32*t;p.bench.zoom=.86;
                                }else{
                                    p.bench.azimuth=1.04+.23*t;p.bench.elevation=.44+.09*t;p.bench.zoom=1.05-.19*t;
                                }
                            }
                        }
                        auto f=p.frame(double(w)/h);
                        if(driving)drive.camera(p,f,cut,t);
                        else{
                            if(cut.test==Case::MPDB||cut.test==Case::AE)f.paint=0x273c64;
                            else f.paint=cut.test==Case::HeadOn?0xd4e1e9:0xb7101e;
                            lens(p,f,cut,t);
                        }
                        p.present(render,w,h);
                        if(driving&&cut.shot!=Monitor){drive.overlay(p,render,cut);f.hud=true;}
                        else if(!driving&&p.bench.hidden){dial(p,render,cut);f.hud=true;}
                        auto pixels=render.capture(p.game,f,w,h);
                        if(save)pixels.png(dir/fmt("%02d-%03d.png",id,i));
                        if(!test){
                            if(fwrite(pixels.bytes.data(),1,pixels.bytes.size(),stdout)!=pixels.bytes.size())return 2;
                            float l[samples],r[samples],mixdown[2*samples];
                            double fade=smooth(0.,5.,i)*smooth(cut.frames-1.,cut.frames-6.,i);
                            synth.publish((driving?p.acoustics:mic).take(p.game.shown(),cut.shot==DriverSeat||cut.shot==Monitor,.68*fade,rate));
                            synth.render(l,r,samples,48000);
                            for(int k=0;k<samples;k++){mixdown[2*k]=l[k];mixdown[2*k+1]=r[k];}
                            track.write(reinterpret_cast<char*>(mixdown),sizeof(mixdown));
                        }
                        frames++;
                    }
                }
            }
            std::cerr<<frames<<" frames\n";
            if(!track)return 2;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
