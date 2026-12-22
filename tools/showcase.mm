// Public gameplay captures use only the packaged car. The shot list
// chooses camera poses, cuts and playback speed. Cars and effects always
// come from the game, including the comparison and its 500 Hz samples.
#ifndef PG_PUBLIC_BUILD
#error Build the showcase with the public mesh
#endif
#include "pilot.hpp"
#include "draw.hpp"
#include "../tests/driver.hpp"
#include "apron_example.hpp"
#include "../tests/soil_driver.hpp"
#include "loop_example.hpp"
#include "works_example.hpp"
#include "playground.hpp"
#include "works_view.hpp"
#include "highloop.hpp"
#include "wind_display.hpp"
#include "lane_objects.hpp"
#include "../tests/timber_driver.hpp"
#include "../tests/pass_driver.hpp"
#include <iostream>
#include <fstream>
#include <span>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using namespace pg::art::ui;
namespace {
constexpr int fps=50,samples=48000/fps;
enum Scene {Leap,Escape,Slalom,Drift,Cold,Cross,Water,Brakes,StudyCard,Traces,Door,Side,Inside,Stamp,FrameView,Release,Tumble,End,Crown,Strike,Piano,Deck,WeatherRun,TireLoads,FinalLoop,Workshop,Ruts,Profile,Timber,Pass,Night,Fans,Trick,TwoShots,Edge,Bent,RodRepair};
struct Cut {
    Scene scene;
    const char* name;
    int first,last,frames,light;
    RGB paint;
    const char* chapter="";
    const char* heading="";
};
constexpr RGB red=0xb7101e,whiteCar=0xd4e1e9,blue=0x183e70;
constexpr Cut shots[]={
    {Crown,"Weightless",3060,3750,119,1,whiteCar,"HIGH LOOP    /    131 KM/H ENTRY","How slow can you go?"},
    {Leap,"Long jump",2350,3110,85,1,red},
    {Slalom,"Cone slalom",2410,3560,116,0,red},
    {Drift,"Sideways",1210,2670,147,3,whiteCar,"TEST  01    /    GRIP","Catch the slide."},
    {WeatherRun,"Read the water",1070,2200,114,2,red},
    {Cross,"Cross-axle crawl",14540,15920,139,1,whiteCar,"TEST  02    /    SUSPENSION","Watch the wheels lift."},
    {TireLoads,"Road force",14840,16030,120,1,whiteCar},
    {Timber,"Timber Run",555,1630,143,0,red,"MOUNTAIN TOUR    /    20 STAGES","Take the gravel road."},
    {Pass,"North Pass",180,1490,132,1,blue},
    {Night,"Moonlight",290,1870,159,4,red},
    {Workshop,"Build a lane",0,0,104,0,red},
    {Ruts,"First tracks",2160,3500,135,1,red,"BUILD A LANE    /    144 MM OF SNOW","Follow your own tracks."},
    {Profile,"Drive the same ruts",0,0,106,1,red},
    {Fans,"Crosswind",223,1360,123,0,whiteCar,"CROSSWIND    /    42 M/S","Steer into the gust."},
    {Trick,"Call it",694,1294,85,0,red},
    {TwoShots,"Reverse wind",1330,1658,133,0,red},
    {Piano,"Piano keys",1710,2920,122,1,red,"TEST  03    /    MOVING STEEL","Time the crossing."},
    {Deck,"Mind the gap",1390,2470,130,0,whiteCar},
    {Strike,"Bowling",1084,3920,285,0,red,"THE APRON    /    BOWLING","Try for a strike."},
    {Brakes,"Split stop",73,1393,133,0,whiteCar,"TEST  04    /    BRAKING","Try it without ABS."},
    {StudyCard,"What if?",0,0,131,0,whiteCar},
    {Traces,"Same brake input",220,1320,151,0,whiteCar},
    {Door,"Powered trunk",33,1490,147,1,red},
    {Side,"Side pole",0,178,152,0,red,"TEST  05    /    IMPACT","Slow it down."},
    {Inside,"Driver camera",22,107,79,0,red},
    {Stamp,"Door intrusion",96,242,104,0,red},
    {FrameView,"Section",25,123,109,0,red},
    {Release,"Unlatched door",10,828,162,0,red},
    {Tumble,"Rollover",1950,3920,198,1,whiteCar},
    {FinalLoop,"All four",1710,3800,210,1,red},
    {End,"Proving Ground",0,0,144,0,red}
};
// The release cut uses the same simulated shots and instruments as the long reel.
// Keep hard cuts on whole frames so excerpts can use the shot log as an edit list.
constexpr Cut trailer[]={
    {Side,"Side pole",0,160,91,0,red,"CRASH LAB    /    SIDE IMPACT","Watch the door."},
    {Inside,"Driver camera",22,107,48,0,red},
    {Stamp,"Door intrusion",96,242,80,0,red,"REPLAY    /    500 TICKS PER SECOND","Hide the pole. Keep the dent."},
    {FrameView,"Section",25,123,89,0,red},
    {Release,"Unlatched door",10,828,116,0,red,"SECOND TEST    /    OPEN DOOR","The hinges can fail too."},
    {Edge,"Left curb",0,323,124,1,red,"97 MM CURB    /    60 KM/H","One wheel clips a curb."},
    {Bent,"Bent tie rod",0,1522,193,1,red,"NO STEERING INPUT    /    BLUE IS INTACT","A tie rod is 2.41 mm shorter."},
    {RodRepair,"Repaired",0,1521,149,1,red,"SAME 50 METRES    /    NO STEERING INPUT","Replace just that tie rod."},
    {Cross,"Cross-axle crawl",14540,15920,103,1,whiteCar,"SUSPENSION    /    CROSS-AXLE TEST","Watch the wheels unload."},
    {TireLoads,"Road force",14840,16030,91,1,whiteCar},
    {Ruts,"First tracks",2160,3500,118,1,red,"144 MM OF SNOW","The next pass feels different."},
    {WeatherRun,"Read the water",1070,2200,86,2,red},
    {Brakes,"Split stop",73,1393,103,0,whiteCar,"SPLIT GRIP    /    SAME BRAKE INPUT","Now switch off ABS."},
    {Traces,"Same brake input",220,1320,125,0,whiteCar},
    {Timber,"Timber Run",555,1630,82,0,red,"MOUNTAIN TOUR    /    TIMBER RUN","Take it onto gravel."},
    {Night,"Moonlight",290,1870,85,4,red},
    {Crown,"Weightless",3060,3750,109,1,whiteCar,"HIGH LOOP    /    131 KM/H","How slow can you go?"},
    {FinalLoop,"All four",1710,3800,129,1,red},
    {End,"Proving Ground",0,0,155,0,red},
};
void verify(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Movie {
    std::unique_ptr<Pilot> owner;
    Pilot& p;
    const Cut& cut;
    series::test::Robot robot;
    loop::demo::DriverAI archDriver;
    audio::Synth synth;
    audio::Pickup mic;
    int previous=-1,step=0,edit=0;
    bool lab=false,stationary=false;
    using L=Location;
    using E=series::Event;
    Movie(const Cut& spec):owner(std::make_unique<Pilot>()),p(*owner),cut(spec){
        p.usingPad=p.gamepad=p.padGuide=true;
        p.asynchronous=false;
        p.config.video.quality=levels[3];p.config.video.light=cut.light;
        p.config.video.resolution=3;p.config.video.sharpness=14;
        p.game.flags=Controls::Raw;
        auto& g=p.game;
        p.hideHUD=true;
        auto trial=[&](E event){
            int index=int(event);
            p.book=1+index/series::perPage;p.event=index%series::perPage;
            p.launch(Mode::Trials);p.hideHUD=false;
        };
        auto scored=[&](int id){
            p.screen=Screen::Drive;
            coach::exampleStart(id).stage(g);
        };
        switch(cut.scene){
        case Edge:case Bent:case RodRepair:{
            p.launch(Mode::Compare,L::Straight,true);
            g.revealComparison();
            p.enter(Screen::Comparison);
            auto& study=*g.study;
            study.select(cut.scene==Edge?Comparison::Impact:cut.scene==Bent?Comparison::Matched:Comparison::Repair);
            study.ghost=cut.scene==Bent;
            auto& end=study.right().data.back();
            verify(study.right().end()>=cut.last,"Incomplete comparison");
            if(cut.scene!=Edge){
                verify(study.right().end()==cut.last&&end.travel>=50,"Coast changed");
                bool bent=cut.scene==Bent;
                verify(std::abs(end.link-(bent?-2.41:0.))<.005&&
                       std::abs(end.offset-(bent?2.636:0.))<.001,"Recheck tie rod captions");
            }
            break;}
        case Timber:case Pass:case Night:{
            bool trail=cut.scene==Timber,night=cut.scene==Night;
            if(trail)g.setup.load.kit={Package::Raised,0};
            p.config.view=night?1:0;
            p.launch(Mode::Free,trail?L::Timber:L::NorthPass,true);
            auto road=trail?timber::road().at(201.):alpine::pass().at(night?3197.:3262.);
            g.car.placeOnRoad(road.at.flat(),angle(road.dir),trail?22.:17.);
            g.run.begin(g.car);g.progress.last=g.car.frame().p;
            p.resetFrame();p.hideHUD=true;p.noticeLeft=0;
            break;}
        case Fans:case Trick:case TwoShots:{
            int lane=cut.scene==Fans?27:30;
            p.tap(Key::Build);
            verify(p.building()&&p.editor.paste(builder::preset(lane).code()),"Lane not available");
            p.tap(Key::Accept);verify(p.onLane(),"Fan start");
            p.hideHUD=true;
            if(cut.scene==TwoShots){
                for(int i=0;i<3200;i++)p.step(builder::windDisplay(g,lane));
                p.hideHUD=false;
                p.tap(Key::Replay);g.playing=false;p.seek(1370);
                p.tap(Key::W);p.tap(Key::Right);p.tap(Key::Accept);
                auto& ex=p.experiment;
                verify(ex.ready()&&ex.request.factor==variation::LaneShape&&ex.request.value==variation::swapFans,"Wind edit");
                auto& r=ex.job->result;
                verify((r.a.tally.tipped&0x5555)&&(r.b.tally.tipped&0xaaaa)&&
                    r.a.tally.pins()==1&&r.b.tally.pins()==1,"Expected opposite pins");
                p.tap(Key::Accept);
                verify(p.paired()&&!p.plot.open,"Wind split");
                p.seek(cut.first);
            }
            break;}
        case Crown:scored(coach::loopBase+1);break;
        case FinalLoop:scored(coach::loopBase);break;
        case Piano:scored(coach::worksBase+3);break;
        case Deck:scored(coach::worksBase+4);break;
        case Strike:scored(coach::apronBase+5);break;
        case WeatherRun:trial(E::Wake);p.hideHUD=true;break;
        case TireLoads:
            p.launch(Mode::Free,L::Articulation,true);
            p.tap(Key::Inspect);p.tap(Key::Reset);p.tap(Key::Back);
            verify(p.tires.active,"Missing tire view");break;
        case Leap:p.launch(Mode::Free,L::Gap,true);break;
        case Escape:trial(E::Elk);break;
        case Slalom:trial(E::Weave);p.config.view=1;break;
        case Drift:trial(E::Slide);p.hideHUD=true;break;
        case Cold:p.launch(Mode::Free,L::SnowGrade,true);break;
        case Cross:p.launch(Mode::Free,L::Articulation,true);break;
        case Water:p.launch(Mode::Free,L::Ford,true);break;
        case Brakes:p.launch(Mode::Free,L::Split,true);break;
        case Door:p.launch(Mode::Free,L::Pits,false);break;
        case Tumble:p.launch(Mode::Free,L::Ditch,true);break;
        case Workshop:case Ruts:case Profile:
            p.hideHUD=false;p.tap(Key::Build);
            for(int i=0;i<9;i++)p.tap(Key::Right);
            verify(p.building()&&p.editor.draft.plan==builder::preset(9),"Custom lane setup");
            if(cut.scene==Workshop){p.tap(Key::Left);stationary=true;break;}
            p.tap(Key::Accept);
            verify(p.onLane()&&g.car.spec.road.track==builder::recipes[9].track,"Missing run-up");
            if(cut.scene==Profile){
                for(int k=0;k<3570;k++)p.step(soil::demo::controls(g,g.entryKmh));
                p.tap(Key::Back);p.tap(Key::Down);p.tap(Key::Down);
                verify(p.screen==Screen::Pause&&g.run.hasRuts()&&p.cursor==2,"Pause in ruts");
                stationary=true;
            }else p.hideHUD=true;
            break;
        case StudyCard:case Traces:
            p.launch(Mode::Free,L::Split,true);
            for(int i=0;i<4100;i++)g.tick({0.,0.,i>=100?1.:0.,0.,true});
            p.hideHUD=false;p.tap(Key::Replay);p.tap(Key::W);p.tap(Key::Accept);
            verify(p.experiment.ready()&&p.experiment.request.factor==variation::ABS,"Comparison failed");
            if(cut.scene==StudyCard)stationary=true;
            else{
                p.tap(Key::Accept);verify(p.experiment.watching(),"Test replay");
                g.seek(cut.first);p.plot.yaw=2.44;p.plot.pitch=.45;p.plot.distance=1.27;
            }
            break;
        case Side:case Inside:case Stamp:case FrameView:case Release:{
            lab=true;
            auto& b=p.bench;
            g.lab=std::make_unique<ImpactLab>();p.screen=Screen::Lab;
            auto& impact=*g.lab;
            Launch test{ImpactCase::Side};test.kmh=test.reference();
            if(cut.scene==Release)test=Launch::panelTrial(0);
            verify(impact.prepare(test,{})&&impact.end()>=cut.last,"Launch unavailable");
            b.hidden=cut.scene!=FrameView;
            b.camera=cut.scene==FrameView?1:0;b.follow=test.focus;b.resetCamera(impact.clip);
            b.barrier=cut.scene==Stamp?2:1;
            if(cut.scene==FrameView){
                p.measurePanel(impact.clip.trace[impact.clip.peakOffset].point);
                b.level=.59;b.sectionView=true;
            }
            impact.rate=.0625;
            break;}
        case End:stationary=true;p.rig.preset(0);break;
        }
    }
    void advance(int now,double t){
        auto& g=p.game;
        // Use the ordinary menu keys, including on skipped proof frames.
        if(cut.scene==Workshop&&t>=.21&&!edit){
            p.tap(Key::Right);edit++;
            verify(p.editor.draft.plan==builder::preset(9),"Missing snow edit");
        }
        if(cut.scene==Profile){
            int offset=int(8.*smooth(.15,.55,t));
            while(edit<offset){p.tap(Key::A);edit++;}
        }
        if(g.studying()){
            // Read the same tick checkpoints and undamaged reference as the blind comparison.
            for(int i=previous<0?now:previous+1;i<=now;++i){
                g.study->seek(i);
                mic.sample(g.shown());
            }
        }else if(lab){
            auto& impact=*g.lab;
            impact.seek(now);impact.playing=true;
            if(previous<0)mic.sample(impact.view);
            else for(int i=previous+1;i<=now;i++)mic.sample(impact.clip.frames[i],impact.clip.frame(i));
            if(cut.scene==Release){
                double a=smooth(.08,.51,t);
                p.bench.azimuth=mix(1.09+.13*t,1.31+.8*t,a);
                p.bench.elevation=.44+.28*t;p.bench.zoom=mix(1.05,.86,a);
            }
        }else if(cut.scene==Traces||cut.scene==TwoShots){
            if(previous<0){g.seek(now);mic.sample(g.shown());}
            else while(g.playHead<now){
                g.run.play(g.replay,g.playHead++);mic.sample(g.shown());
            }
            p.experiment.sync(g.playHead);
            if(cut.scene==Traces)p.plot.yaw=2.59-t*.82;
        }else if(!stationary){
            while(step<now){
                Driver in;in.analog=true;
                if(g.mode==Mode::Trials)in=robot.drive(g);
                else switch(cut.scene){
                case Timber:in=timber::test::controls(g.car,false);break;
                case Pass:case Night:
                    in=alpine::test::controls(g.car,false,alpine::test::roadPace(Weather::Clear));
                    if(cut.scene==Night&&step==745)g.flags|=Controls::HighBeam;
                    break;
                case Fans:case Trick:in=builder::windDisplay(g,cut.scene==Fans?27:30);break;
                case Crown:case FinalLoop:in=archDriver.drive(g);break;
                case Strike:in=apron::demo::controls(g);break;
                case Deck:case Piano:in=works::demo::drive(g);break;
                case Leap:case Cross:case TireLoads:{
                    auto& m=start(g.loc);
                    auto pose=g.car.frame();
                    double v=g.car.speed();
                    in.steer=clamp(.24*pose.local({pose.p.x+6.+v*.54,m.p.y,pose.p.z}).y*14./(9.+v*v*.46),-.82,.82);
                    in.power=sat(.115+.30*(m.flying-v));in.brake=sat(.16*(v-m.flying-.28));
                    break;}
                case Ruts:in=soil::demo::controls(g,g.entryKmh);break;
                case Cold:in.power=.47;break;
                case Water:in.power=.42;break;
                case Brakes:in.brake=step>=100;break;
                case Door:
                    if(step==83)g.flags|=Controls::Trunk;
                    break;
                case Tumble:in.power=step<1600?.47:0.;break;
                default:break;
                }
                p.raw=in;p.step(in);
                if(cut.first-step<500)mic.sample(g.car);
                ++step;
                verify(p.screen==Screen::Drive&&g.run.size()==step,"Driving excerpt out of bounds");
            }
        }
        verify(g.shown().healthy(),"Car state");
        p.accumulator=spec::tick;p.dt=1./fps;
        p.time=p.since=p.driveTime=stationary?(t*cut.frames/fps+.56):now*spec::tick;
        previous=now;
        if(t==1.){
            if(cut.scene==Night)verify(g.car.state.lighting.high(),"No high beam");
            if(cut.scene==Fans)verify(g.passage.total.lateral>2500.,"No crosswind");
            if(cut.scene==Trick)verify(g.car.state.markers.strikes==1,"Missed ball");
            if(cut.scene==Profile)verify(std::abs(p.editor.retryCM)==40,"Profile offset");
            if(cut.scene==Crown)verify(p.game.stunt.longest==393,"Loop did not float");
            if(cut.scene==Strike)verify(p.game.round.finished()&&p.game.round.tipped()==10,"No strike");
        }
    }
    Frame compose(double t,int w,int h){
        auto f=p.frame(double(w)/h);f.paint=cut.paint;
        auto& c=p.game.shown();
        auto pose=c.frame();
        double a=smooth(-.23,1.24,t);
        auto show=[&](V eye,V at,double lens,int view=3){
            f.camera={pose*eye,pose*at,Z,lens};f.camera.view=view;f.camera.near=.023;
            f.mirror=false;
        };
        auto orbit=[&](V at,double angle,double radius,double height,double lens){
            show(at+heading(angle)*radius+Z*height,at,lens);
        };
        switch(cut.scene){
        case Edge:
            orbit({2.78,.65,.36},1.95-.64*a,2.52+.29*a,.39+.29*a,37.);
            f.hud=false;break;
        case Bent:case RodRepair:{
            V target=pose*V{1.53,0.,.32};
            if(cut.scene==Bent)target+=(p.game.study->reference().pose.p-pose.p)*.5;
            f.camera={target+V{-6.3,0.,5.+a*2.7},target,Z,42.};
            f.camera.view=3;f.hud=false;break;}
        case Timber:{
            auto jump=timber::road().at(timber::crests[0].first);
            V at=pose*V{1.43,0.,.61};
            V right=cross(jump.dir,Z);
            f.camera={at-jump.dir*(2.5+3.18*a)+right*(7.58-.6*a)+Z*(1.9-1.1*a),at,Z,30.};
            f.camera.view=3;f.camera.raise=.128;
            break;}
        case Pass:{
            auto& lane=alpine::pass();
            double s=lane.locate(pose.p).s;
            V target=pose*V{1.44,.0,.49};
            V look=lane.at(s+11.).at;
            auto pt=lane.at(s);
            f.camera={target-pt.dir*(12.+14.*a)+cross(pt.dir,Z)*(8.+11.*a)+Z*(7.3+12.65*a),
                      mix(target,look,.16+.15*a),Z,32.};
            f.camera.view=3;
            break;}
        case Fans:{
            V target=pose*V{1.64,.0,.62};
            f.camera={target+V{-10.+9.7*a,4.87+4.32*a,3.54-1.7*a},target,Z,33.};
            f.camera.view=3;f.camera.raise=.131;
            break;}
        case Trick:{
            V target=pose*V{1.96,.0,.77};
            double follow=smooth(.19,.62,t);
            auto shot=playground::flight(p.game.car);
            auto& plan=builder::placed(c.spec.road.track);
            auto goal=plan.at(builder::LaneObjects::id(0));
            V ball=shot?shot->centre:goal.foot+Z*goal.balance();
            V at=mix(target,ball+X*.63,follow);
            f.camera={at+mix(V{.81,9.43,1.53},V{-5.26,1.66,2.38},a),at,Z,33.};
            f.camera.view=3;f.camera.raise=.09;
            break;}
        case Crown:{
            V target=pose*V{1.37,0,.84};
            f.camera={target+V{.11,-13.75+1.5*a,-.8+a*.6},target,Z,23.};
            f.camera.view=3;f.camera.raise=.071;break;}
        case FinalLoop:{
            V target=pose*V{1.37,0,.84};
            auto& top=arch::sections()[180];
            V at=mix(target,top.at-Z*27.,smooth(-.1,.95,t));
            f.camera={at+V{2.4,-15.-125.*a,6.+2.*a},at,Z,30.};
            f.camera.view=3;break;}
        case WeatherRun:
            orbit({.7,.0,.53},-.48-a*.91,7.53+.8*a,.91+.52*a,27.);break;
        case Strike:if(auto shot=playground::actionCamera(p.game))f.camera=*shot;break;
        case Deck:case Piano:if(auto shot=plant::actionCamera(p.game))f.camera=*shot;break;
        case Leap:{
            V target=pose*V{1.36,0,.75};
            f.camera={target+heading(.74+a*1.63)*(9.2+1.49*a)+Z*(1.9-.94*a),target,Z,23.4};
            f.camera.view=3;f.camera.raise=.071;break;}
        case Drift:orbit({1.47,.05,.41},.35+1.52*a,7.88+1.32*a,1.94-.97*a,26.);break;
        case Cold:orbit({.83+.31*a,-.14,.55},2.33+.56*a,6.65+.55*t,1.65-.67*t,29.);break;
        case Cross:orbit({1.36,.07,.46},1.19+.83*a,7.92,.94-.58*t,26.);break;
        case Ruts:{
            V target=pose*V{.36,0.,.38};
            f.camera={target+V{-5.6-a*2.7,-2.61+.84*a,1.12+.79*a},target,Z,34.};
            f.camera.view=3;f.camera.raise=.055;break;}
        case Water:orbit({.69,0,.64},2.74-.81*a,6.88+.76*a,1.06+1.08*a,33.);break;
        case Brakes:orbit({1.35+.4*a,.0,.48},.94-.62*a,8.45-a,1.74-.76*a,25.);break;
        case Door:orbit({-.19-.31*a,.07,.8},2.18+.67*a,5.87-1.42*a,.63+.38*a,31.);break;
        case Inside:show({1.285,.24,1.115},{3.67,.68,.886},65,1);break;
        case Stamp:orbit({1.304,.385,.726},1.94-1.20*a,3.35+1.19*a,.56+.42*t,28.);break;
        case Tumble:{
            V target=pose*V{1.37,0,.72};target.z=max(target.z,.47);
            f.camera={target+V{4.-6.*a,-9.6+.95*a,2.65-1.1*a},target,Z,26.5};
            f.camera.view=3;break;}
        case End:
            orbit({1.37,0.,.71},.96-.45*a,8.35,1.31-.60*a,32.);
            f.camera.shift=.33;
            break;
        default:break;
        }
        return f;
    }
    void titles(Renderer& r,Frame& f,double t){
        if(!cut.heading[0]&&cut.scene!=End)return;
        auto& o=p.overlay;
        o.begin(1600,900);
        if(cut.scene==End){
            o.gradient(0,0,990,900,0x080f13,0x080f13,.98,0,false);
            double x=91,y=360;
            for(int j=0;j<3;j++){
                V a={x+16*j,y+18},d={17,-29};
                polygon({a,a+d,a+d+10*X,a+10*X},accent);
            }
            text("PROVING",x-3,y+94,82,white,Heavy,0,-2.5);
            text("GROUND",x-3,y+172,82,white,Heavy,0,-2.5);
            text("Free for Apple silicon Macs",x,y+234,28,white,Medium);
            text("github.com/Davcca/proving-ground",x,y+285,23,ice,Bold);
            text("Car adapted from RBLXSupercars / brandonleong28   ·   CC BY 4.0   ·   Sources and changes in assets/Highland.txt",x,844,19,white,Medium);
            o.gradient(0,0,1600,900,0,0,smooth(.89,1.,t),smooth(.89,1.,t),false);
        }else{
            double a=1.-smooth(.81,.985,t);
            double x=75,y=771;
            o.gradient(0,545,1600,355,0x071115,0x071115,0.,.926*a,true);
            rect(x,y-39,39,4,accent,a);
            text(cut.chapter,x+54,y-36,19,white,Bold,0,1.63,a);
            text(cut.heading,x-1,y+23,54,white,Bold,0,-1.47,a);
        }
        if(cut.scene==Bent||cut.scene==RodRepair){
            auto& study=*p.game.study;
            auto& value=study.right().data[study.index];
            rect(1174,48,350,125,0x071115,.9,12);
            text(fmt("OFFSET AT %.0f M",value.travel),1349,82,21,white,Bold,.5,1.3);
            text(fmt("%.2f m",std::abs(value.offset)),1349,132,45,cut.scene==Bent?accent:ice,Digits,.5);
        }
        if(cut.scene==Crown||cut.scene==Strike){
            bool loop=cut.scene==Crown;
            auto& g=p.game;
            double n=loop?g.stunt.airtime():g.round.tipped();
            rect(1290,55,238,106,0x071115,.87,13);
            text(loop?"WHEELS OFF":"PINS DOWN",1409,84,20,white,Bold,.5,1.26);
            text(loop?fmt("%.3f s",n):fmt("%.0f / 10",n),1409,125,37,n>0.?ice:white,Digits,.5);
        }
        o.submit(r);f.hud=true;
    }
    void renderAudio(std::ofstream& sound,int frame){
        float l[samples],r[samples],mixdown[2*samples];
        double speed=(cut.last-cut.first)*spec::tick*fps/(cut.frames-1);
        auto m=stationary?audio::Mix{}:mic.take(p.game.shown(),cut.scene==Slalom||cut.scene==Inside||cut.scene==Night,.70,speed);
        synth.publish(m);synth.render(l,r,samples,48000);
        for(int k=0;k<samples;k++){
            double t=frame+double(k)/samples;
            double fade=smooth(0.,2.8,t)*(1.-smooth(cut.frames-3.1,cut.frames,t));
            mixdown[2*k]=float(l[k]*fade);mixdown[2*k+1]=float(r[k]*fade);
            verify(std::isfinite(l[k]+r[k])&&std::abs(l[k])<=1&&std::abs(r[k])<=1,"Audio out of range");
        }
        sound.write(reinterpret_cast<char*>(mixdown),sizeof(mixdown));
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        if(argc<2)return 2;
        fs::path dir=argv[1];fs::create_directories(dir);
        bool press=argc>2&&string(argv[2])=="--stills";
        bool release=argc>2&&string(argv[2]).starts_with("--trailer");
        bool test=press||(argc>2&&(string(argv[2])=="--proof"||string(argv[2])=="--trailer-proof"));
        int select=argc>3?atoi(argv[3]):0;
        int stillFrame=press&&argc>4?atoi(argv[4]):-1;
        int w=press?3840:test?1152:1920,h=w*9/16;
        int saved=0;
        try{
            auto resources=fs::absolute(argv[0]).parent_path()/"Proving Ground.app/Contents/Resources";
            verify(fs::exists(resources/"Highland.pgmesh")&&!fs::exists(resources/"Steering.pgmesh"),"Public resources required");
            auto shader=resources/"road.metallib";
            if(!fs::exists(shader))shader=resources/"road.metal";
            Renderer render(MTLCreateSystemDefaultDevice(),shader);
            std::ofstream track;
            if(!test)track.open(dir/"sound.f32",std::ios::binary);
            std::ofstream log(dir/"shots.csv"),trace(dir/"frames.csv");
            if(!track||!log||!trace)return 2;
            log<<"shot,start_s,frame_count,first_tick,last_tick,title,light\n";
            trace<<"shot,frame,at_s,tick,x,y,z,speed_kmh,airborne,load_kN,material_left,damage,hash\n";
            int id=0,frames=0;
            const std::span<const Cut> edit=release?std::span<const Cut>(trailer):std::span<const Cut>(shots);
            for(auto& cut:edit){
                ++id;
                if(select>0&&id!=select){frames+=cut.frames;continue;}
                std::cerr<<id<<"  "<<cut.name<<" @ "<<double(frames)/fps<<" s\n";
                log<<id<<','<<double(frames)/fps<<','<<cut.frames<<','<<cut.first<<','<<cut.last<<','<<cut.name<<','<<cut.light<<'\n';
                auto clip=std::make_unique<Movie>(cut);
                auto& p=clip->p;
                for(int i=0;i<cut.frames;++i,++frames){
                    bool save=i==0||i==cut.frames-1||i==cut.frames/2||i==cut.frames/4||i==cut.frames*3/4;
                    if(press)save=stillFrame>=0?i==stillFrame:i==cut.frames/2;
                    if(test&&!save)continue;
                    @autoreleasepool{
                        double t=double(i)/(cut.frames-1);
                        // Hold the 50 m result long enough to read the final offset.
                        double phase=cut.scene==Bent||cut.scene==RodRepair?std::min(1.,t/.79):t;
                        int now=int(std::round(mix(double(cut.first),double(cut.last),phase)));
                        clip->advance(now,t);
                        auto& c=p.game.shown();
                        auto a=c.frame().p;
                        uint64_t hash=c.hash();
                        int air=0;
                        for(auto& x:c.state.wheels)air+=x.load<1.&&!x.detached;
                        trace<<id<<','<<i<<','<<double(frames)/fps<<','<<now<<','<<a.x<<','<<a.y<<','<<a.z
                             <<','<<3.6*norm(c.state.v)<<','<<air<<','<<.001*c.state.shell.contact<<','
                             <<material(c.state.wheels[0].material).name<<','<<c.damage()<<','<<hash<<'\n';
                        auto f=clip->compose(t,w,h);
                        p.present(render,w,h);
                        if(!press||cut.scene==End)clip->titles(render,f,t);
                        auto pixels=render.capture(p.game,f,w,h);
                        verify(c.hash()==hash,"Render changed physics");
                        if(save){pixels.png(dir/fmt("%02d-%03d.png",id,i));++saved;}
                        if(!test){
                            verify(fwrite(pixels.bytes.data(),1,pixels.bytes.size(),stdout)==pixels.bytes.size(),"Video pipe stopped");
                            clip->renderAudio(track,i);
                        }
                    }
                }
            }
            verify(!test||saved>0,"No matching shot or frame");
            std::cerr<<frames<<" frames\n";
            if(!track||!log||!trace)return 2;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
