// Feed extended-gamepad samples through the same screen transitions used
// in the live window. No controller, audio engine or output device is opened.
#include "gamepad.hpp"
#include "pilot.hpp"
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
using B=PadKey;
using S=Screen;
namespace {
bool checkLabPickup(Pilot& p,fs::path dir){
    auto& lab=*p.game.lab;
    int start=lab.index;
    double rate=lab.rate,fraction=lab.fraction;
    bool playing=lab.playing;
    std::ofstream out(dir/"lab-cadence.csv");
    out<<"hz,rate,states,frames_with_hits,last_only_different,new_different,separation,audio_tear_frames,audio_knocks,audio_slide\n";
    bool ok=true;
    for(int hz:{30,60,120})for(double pace:{.0625,.25,1.}){
        lab.seek(0);lab.rate=pace;lab.playing=true;p.feel.clear();p.acoustics.clear();
        touch::Pickup direct,coarse;
        audio::Pickup mic;mic.sample(lab.view);
        direct.sample(lab.view);
        int frames=0,states=0,hits=0,oldMiss=0,miss=0;
        int fractures=0,knocks=0;
        double torn=0.,slide=0.;
        while(lab.playing){
            int begin=lab.index;
            // Include an occasional stalled display callback.
            p.tick((frames++%37==7)?.047:1./hz);
            if(frames>10000)throw std::runtime_error("Frozen impact playback");
            for(int j=begin+1;j<=lab.index;j++){
                direct.sample(lab.clip.frames[j],lab.clip.frame(j));
                mic.sample(lab.clip.frames[j],lab.clip.frame(j));
            }
            auto sound=p.acoustics.take(lab.view,false,.66,pace);
            auto expectedSound=mic.take(lab.view,false,.66,pace);
            ok&=sound.hits==expectedSound.hits&&sound.v==expectedSound.v;
            fractures+=sound.hits[audio::Mix::Tear][0]>0.;
            knocks+=sound.hits[audio::Mix::Contact][0]>0.;
            slide=max(slide,double(sound[audio::Mix::SlideL]));
            coarse.sample(lab.view);
            auto a=direct.take(),b=p.feel.pickup.take(),c=coarse.take();
            states+=b.count;
            bool hit=false,wrong=false,oldWrong=false;
            for(int j=0;j<4;j++){
                auto& expected=a.tires[j].attack;
                hit|=*std::max_element(expected.begin(),expected.end())>0.;
                torn=max(torn,b.tires[j].attack[touch::Separation]);
                wrong|=expected!=b.tires[j].attack;
                oldWrong|=expected!=c.tires[j].attack;
                ok&=a.tires[j].level==b.tires[j].level;
            }
            hits+=hit;miss+=wrong;oldMiss+=oldWrong;
            ok&=a.count==b.count&&std::equal(a.trace.begin(),a.trace.begin()+a.count,b.trace.begin());
        }
        out<<hz<<','<<pace<<','<<states<<','<<hits<<','<<oldMiss<<','<<miss<<','<<torn<<','
           <<fractures<<','<<knocks<<','<<slide<<'\n';
        ok&=!miss&&states==lab.end()+1&&hits>0&&torn>.25&&fractures&&knocks&&slide>.01;
    }
    lab.seek(start);lab.fraction=fraction;lab.playing=playing;lab.rate=rate;
    p.feel.clear();p.acoustics.clear();
    return ok;
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/pad-ui";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Extended gamepad routes\n\nScripted button and axis samples through the live game's menu logic. No controller output.\n\n";
            std::unique_ptr<Renderer> render;
            int width=argc>2?atoi(argv[2]):0,height=argc>3?atoi(argv[3]):810;
            if(width)render=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto pointer=std::make_unique<Pilot>();auto& p=*pointer;auto& g=p.game;
            p.gamepad=true;
            Gamepad pad;
            PadState state;
            int checks=0;
            auto check=[&](bool ok,const char* why){
                if(!ok)throw std::runtime_error(why);
                out<<"- "<<why<<'\n';checks++;
            };
            auto image=[&](const std::string& name){
                if(!render)return;
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto f=p.frame(double(width)/height);
                    p.present(*render,width,height);
                    render->capture(g,f,width,height).png(dir/(name+".png"));
                    if(hash!=g.shown().hash())throw std::runtime_error("Drawing altered the physical state");
                }
            };
            auto advance=[&](int n=1){
                for(int i=0;i<n;i++){pad.apply(p,state);p.tick(1./60.);}
            };
            auto hold=[&](B k){state[k]=true;advance();};
            auto release=[&](B k){state[k]=false;advance();};
            auto press=[&](B k){hold(k);release(k);};
            auto scroll=[&](B k,int count){for(int i=0;i<count;i++)press(k);};
            state[B::A]=true;
            advance(3);
            check(p.screen==S::Home,"A held when connecting does not start a drive");
            release(B::A);
            image("home");
            p.padGuide=false;
            press(B::X);
            check(p.screen==S::Studio&&p.padHints(),"Open the studio and restore gamepad prompts");
            press(B::Left);
            check(p.rig.showcase==8&&!p.rig.collapsed,"Choose the door study from the studio");
            advance(75);image("doors");
            press(B::L3);advance(45);
            check(p.rig.collapsed&&p.rig.doors==0.,"Close the doors with the stick button");
            double mag=p.rig.magnification,orbit=p.rig.azimuth;
            state.y=.68;state.lookX=.8;advance(15);
            state.y=state.lookX=0;advance();
            check(p.rig.magnification<mag&&p.rig.azimuth!=orbit,"Orbit and zoom without a mouse");
            press(B::X);press(B::RB);
            check(!p.rig.lights&&p.config.paint==1,"Change studio lamps and paint");
            press(B::R3);check(p.rig.clean,"Hide the studio controls");press(B::R3);
            press(B::B);
            press(B::Up);press(B::A);
            check(p.screen==S::Help,"Find controller help from the main menu");image("help");
            press(B::B);press(B::Options);
            check(p.screen==S::Settings&&p.page==0,"Open setup with Options");
            state.brake=1;
            press(B::X);advance(34);
            check(p.screen==S::Settings&&p.page==3&&p.feel.trial.side<0,"Ignore a trigger held on entry to haptics");
            state.brake=0;advance(12);
            p.feel.sensor=true;
            image("haptics");
            {
                auto car=g.car.hash();
                using Phase=touch::GripResult::Phase;
                auto& test=p.feel.check;
                press(B::L3);
                check(test.phase==Phase::Ready&&!test.session&&p.feel.test<0.,"Open the click instructions without starting output");
                image("grip-test");
                state.power=1;advance(12);press(B::X);
                check(test.phase==Phase::Ready&&p.feel.trial.side<0,"Wait until the accelerator is released");
                state.power=0;advance(4);press(B::X);
                auto first=test.session;
                check(test.running()&&first&&p.feel.test<0.,"Start a deliberate click comparison");
                test.count=9;
                press(B::R3);
                check(test.running()&&p.config.tactile.crisp,"Do not change profiles midway through a pair");
                image("grip-running");
                press(B::X);
                check(test.phase==Phase::Ready&&!test.session,"Cancel the click comparison");
                press(B::X);
                check(test.running()&&test.session!=first,"Ignore the previous test after a restart");
                // Display fixture from the measured Puck run. This UI test
                // has no hardware access and makes no measurement itself.
                test.count=touch::GripResult::total;
                test.hands[0]={{{58.902,8.124},{84.709,11.473}},6};
                test.hands[1]={{{46.216,10.597},{63.468,10.015}},6};
                test.phase=Phase::Complete;
                image("grip-results");
                press(B::B);
                check(p.screen==S::Settings&&p.page==3&&!test.open()&&g.car.hash()==car,
                      "Leave only the test and keep the original driving state");
            }
            p.feel.sensor=false;
            check(p.config.tactile.crisp,"Use the measured short click by default");
            press(B::X);
            check(p.feel.test>=0,"Start the two-sided haptics check");
            press(B::R3);
            check(!p.config.tactile.crisp&&p.feel.test>0,"Switch to Classic while the test continues");
            press(B::X);
            check(p.feel.test<0,"Cancel the haptics check");
            advance(15);
            auto parked=g.car.hash();
            state.brake=1;advance(75);
            check(p.feel.trial.side==0&&p.feel.trial.speed<16.,"Squeeze LT to exercise ABS");image("brake");
            auto stopTick=p.feel.trial.ticks;
            press(B::R3);
            check(p.config.tactile.crisp&&p.feel.trial.ticks>stopTick&&p.feel.trial.side==0,
                  "Compare clicks in the same stop without slowing or restarting");
            auto prior=p.station,priorRow=p.cursor;
            bool rolling=p.flying;
            press(B::L3);
            check(p.screen==S::Stations&&stations[p.station].loc==Location::Wet&&p.flying&&g.car.hash()==parked,
                  "From the LT preview open the wet straight with a rolling start");
            image("wet-area");press(B::B);
            check(p.screen==S::Settings&&p.page==3&&p.feel.trial.side<0&&p.station==prior&&
                  p.cursor==priorRow&&p.flying==rolling&&p.origin==S::Home,
                  "Cancel practice and restore the settings row and previous test area");
            state.brake=0;advance(12);state.power=1;advance(75);
            check(p.feel.trial.side==1&&p.feel.trial.speed>.1,"Squeeze RT to exercise traction control");image("gas");
            press(B::R3);
            check(!p.config.tactile.crisp&&p.feel.trial.side==1,"Change grip profile during traction control");
            state.x=1;advance(26);
            check(p.feel.trial.steer==-1.&&p.feel.trial.rack<-.99999&&p.feel.trial.side==1,
                  "Reach right lock during an ice launch");
            image("gas-right");
            state.x=-1;advance(46);
            check(p.feel.trial.steer==1.&&p.feel.trial.rack>.99999&&p.feel.trial.side==1&&
                  std::count(p.feel.trial.lock.begin(),p.feel.trial.lock.end(),int8_t(1))==1&&
                  std::count(p.feel.trial.lock.begin(),p.feel.trial.lock.end(),int8_t(-1))==1,
                  "Reverse fully and mark both stops during one throttle test");
            image("gas-left");
            press(B::L3);
            check(p.screen==S::Stations&&stations[p.station].loc==Location::Ice&&!p.flying&&g.car.hash()==parked,
                  "Select a standing start on ice without replacing the parked car");
            image("ice-area");press(B::B);
            state.x=0;state.power=0;advance(12);
            press(B::LB);check(p.page==2&&p.feel.trial.side<0,"Leave the test and return to input settings");
            press(B::RB);press(B::Y);
            check(p.page==3&&p.config.tactile==touch::Settings{}&&g.car.hash()==parked,"Restore haptics without changing the car");
            {
                auto flags=g.flags;
                press(B::Down);press(B::Down);
                check(p.cursor==touch::Tires&&p.feel.trial.tires,"Offer isolated tests on the Tire slip row");
                image("tire-guide");
                state.power=1.;advance(82);
                auto spin=p.feel.trial.take();
                check(p.feel.trial.condition==touch::TireReadout::Spin&&
                      p.feel.trial.side==1&&p.feel.trial.slip>25.&&spin.tires[2].level[touch::Spin]>.65&&
                      !spin.pedals[1]&&!spin.effort[1]&&g.flags==flags,
                      "Hold RT for a tire-only launch with traction control off");
                image("tire-spin");
                auto spinTick=p.feel.trial.ticks;
                bool selection=p.config.tactile.crisp;
                press(B::R3);
                check(p.config.tactile.crisp!=selection&&p.feel.trial.ticks>spinTick&&
                      p.feel.trial.side==1&&p.feel.trial.tires&&g.flags==flags,
                      "Change tire profile while holding full throttle without restarting the car");
                press(B::R3);
                press(B::L3);
                check(p.screen==S::Stations&&stations[p.station].loc==Location::Ice&&!p.stationChanges&&!p.flying,
                      "Open a standing start on ice without changing an assist");
                press(B::R3);press(B::L3);
                check(p.stationChanges==(Controls::NoTC|Controls::NoABS)&&g.flags==flags,
                      "Stage traction control and ABS changes independently");
                press(B::B);
                check(!p.stationChanges&&g.flags==flags&&p.cursor==touch::Tires&&p.screen==S::Settings&&
                      p.page==3&&g.car.hash()==parked,"Cancel both edits and leave the parked car alone");
                state.power=0.;advance(12);state.brake=1.;advance(115);
                check(p.feel.trial.condition==touch::TireReadout::Loading,"Approach the limit on the outside tire");
                image("tire-limit");
                advance(21);
                auto corner=p.feel.trial.take();
                check(p.feel.trial.side==0&&p.feel.trial.steer>.16&&corner.tires[1].level[touch::Edge]>.3&&
                      !corner.pedals[0]&&!corner.effort[0],"Hold LT to build up grip demand through a dry bend");
                image("tire-corner");
                advance(31);
                check(p.feel.trial.condition==touch::TireReadout::Front,"Identify the sliding front axle");
                image("tire-slide");
                state.x=1;advance(4);
                check(p.feel.trial.steer==-1.,"Take over cornering with full stick travel");
                press(B::L3);
                check(p.screen==S::Stations&&stations[p.station].loc==Location::Pad&&p.flying,"Open the skidpad from the corner test");
                press(B::B);
                state.x=state.brake=0;advance(5);
                check(p.screen==S::Settings&&p.page==3&&p.feel.trial.side<0&&g.flags==flags&&g.car.hash()==parked,
                      "The tire tests keep the driving assists and live car unchanged");
            }
            press(B::B);press(B::Down);press(B::A);
            check(p.screen==S::Stations,"Choose a test area by controller");
            image("areas");
            bool flying=p.flying;press(B::X);
            check(p.flying!=flying,"Change rolling or standing start");
            press(B::B);hold(B::A);advance(3);
            check(p.screen==S::Drive&&!p.carActions,"Selecting Drive with A does not open car controls");
            release(B::A);image("drive");
            press(B::Menu);
            check(p.screen==S::Pause,"Pause from the controller");image("paused");
            hold(B::B);advance(8);
            check(p.screen==S::Drive&&!p.raw.park&&!p.device.park,"B held on return from pause does not apply the parking brake");
            release(B::B);hold(B::B);
            check(p.raw.park==1.,"A fresh B press sets the parking brake");release(B::B);
            hold(B::A);
            check(p.carActions,"Hold A to open car controls");
            image("controls");
            state.x=1;state.power=1;state.brake=.175;
            advance();
            check(p.raw.steer==-1.&&p.raw.power==1.&&p.raw.brake==.175&&!p.raw.keysSteer,
                  "Full-lock steering and both pedals pass through while holding A");
            state.x=-1;state.brake=1;state.power=.125;advance();
            check(p.raw.steer==1.&&p.raw.brake==1.&&p.raw.power==.125,"Reverse steering lock with both pedals still exact");
            p.key(Key::D);advance();
            check(p.usingPad&&p.raw.keysSteer&&p.raw.steer==-1&&p.raw.brake==1,
                  "Keyboard steering leaves active controller pedals and feedback available");
            p.key(Key::D,false);state.x=state.power=state.brake=0;
            int view=p.config.view;
            auto command=[&](B button,uint32_t expected,const char* why){
                state[button]=true;pad.apply(p,state);
                check((g.flags&Controls::buttons)==expected,why);
                p.tick(1./60.);advance(3);
                if(g.flags&Controls::buttons)throw std::runtime_error("Repeated action while held");
                release(button);
            };
            command(B::Left,Controls::FrontLeft,"Open front left without opening the map");
            command(B::Right,Controls::FrontRight,"Open front right without changing challenge");
            command(B::RB,Controls::RearRight,"Open rear right without moving the camera");
            command(B::Up,Controls::Lamps,"Switch lamps without opening telemetry");
            command(B::B,Controls::HighBeam,"Switch from off to high beams with A and B");
            check(g.car.state.lighting.high()&&!p.raw.park&&!p.device.park,"High beams without parking brake");
            image("high");
            command(B::B,Controls::HighBeam,"Switch to low beams with A and B");
            check(g.car.state.lighting.beam==Lighting::Dipped&&!p.raw.park,"High beams dip on the next press");
            hold(B::B);release(B::A);advance(6);
            check(g.car.state.lighting.high()&&!p.raw.park&&!p.device.park,"Releasing A first does not arm a held B");
            release(B::B);hold(B::A);
            command(B::B,Controls::HighBeam,"Return to dipped beams");
            command(B::Down,Controls::Hazards,"Switch hazards without opening inspection");
            command(B::L3,Controls::LeftTurn,"Signal left with A and L3");
            command(B::R3,Controls::RightTurn,"Signal right with A and R3");
            state.lookY=.93;pad.apply(p,state);
            check((g.flags&Controls::buttons)==Controls::Hood,"Raise the hood with A and the right stick up");
            advance(3);state.lookY=.63;advance();state.lookY=.96;advance();
            auto& panels=g.car.state.shell.impactFrame;
            check(panels.moves(Panel::Hood)&&!panels.parts[5].closing&&!p.rig.lookY,
                  "Holding a lid command leaves the camera and latch alone");
            release(B::A);
            check(!p.rig.lookY&&!p.carActions,"Releasing A before the stick does not jerk the camera");
            state.lookY=0.;advance();
            state.lookY=-.98;advance();hold(B::A);
            check(!panels.moves(Panel::Deck),"Holding A in the middle of looking down leaves the trunk closed");
            state.lookY=0.;advance();state.lookY=-.95;pad.apply(p,state);
            check((g.flags&Controls::buttons)==Controls::Trunk,"Raise the trunk with A and the right stick down");
            state.lookY=0.;advance(3);
            check(panels.moves(Panel::Deck)&&panels.moves(Panel::LeftTail)&&panels.moves(Panel::RightTail),
                  "Both rear lamps move with the trunk");
            image("controls-open");
            check(!p.hideHUD&&!p.diagnostics&&p.config.view==view,"No secondary toggle leaks out of the car controls");
            hold(B::LB);release(B::A);
            check(!p.carActions&&!p.rig.rear&&g.car.state.shell.impactFrame.parts[3].moving,
                  "Releasing A before LB leaves the rear door moving without activating the rear view");
            release(B::LB);hold(B::LB);check(p.rig.rear,"Use LB by itself for the rear view");release(B::LB);
            press(B::RB);check(p.config.view!=view,"Switch driving camera");
            image("dashboard-open");
            press(B::Down);press(B::RB);press(B::A);
            check(p.screen==S::Inspect&&p.corner==1&&p.xray,"Navigate wheel inspection and expose the suspension");
            image("inspect");
            press(B::B);
            press(B::Y);advance(70);
            check(g.run.size()>=500,"Record a drive after restart");
            press(B::Menu);scroll(B::Down,3);press(B::A);
            check(p.screen==S::Replay&&g.reviewing,"Enter the replay from the pause menu");
            if(g.playing)press(B::A);
            p.seek(320);
            auto size=g.run.size();
            state.brake=1;advance(4);state.brake=.34;advance();state.brake=.74;advance();
            check(g.playHead==319,"A partly released trigger does not double-step replay");
            state.brake=0;advance();state.power=1;advance();state.power=0;advance();
            check(g.playHead==320,"RT steps a single 2 ms sample");
            press(B::Left);check(g.playHead==70,"Seek half a second");
            press(B::LB);check(p.screen==S::Inspect,"Inspect a replay frame");press(B::B);
            hold(B::Y);advance(16);image("replay");
            check(p.resumeProgress>.3&&p.resumeProgress<1.,"Show progress before resuming a replay");release(B::Y);
            check(p.screen==S::Replay&&g.run.size()==size&&p.resumeProgress==0.,"A short Y press preserves the recording");
            const auto fork=g.replay.state;
            hold(B::Y);advance(40);
            check(p.screen==S::Drive&&g.run.initial()==fork&&g.run.size()>0&&g.run.size()<40,
                  "Holding Y resumes from the chosen frame without triggering a restart");
            release(B::Y);
            hold(B::A);press(B::X);release(B::A);
            check(p.screen==S::Lab&&g.lab&&p.bench.from==S::Drive,"Open the crash lab directly from a drive");
            press(B::Menu);check(p.bench.help,"Open the lab tools with Menu");
            auto at=g.lab->index;advance(10);check(g.lab->index==at,"Opening the lab tools suspends playback");image("tools");
            press(B::Right);press(B::Down);press(B::A);
            check(!p.bench.help&&p.bench.layer==1,"Choose a damage layer from the tools");
            press(B::Menu);scroll(B::Down,2);press(B::A);
            check(p.bench.sectionView,"Enter the section view");
            double plane=p.bench.level;state.x=plane>0?-1:1;advance(3);
            check(p.bench.level!=plane,"Move the cut plane by a single increment");
            state.x=0;advance();press(B::Menu);press(B::A);
            check(!p.bench.sectionView,"Restore 3D without keyboard input");
            press(B::Options);
            check(g.lab->launch.panels()&&p.bench.follow==Panel::LeftFront,"Enter the independent panel tests");
            check(checkLabPickup(p,dir),"Preserve every 2 ms panel pickup at 30, 60 and 120 Hz across three playback speeds");
            press(B::X);
            if(g.lab->playing)press(B::X);
            auto events=g.lab->clip.events(p.bench.follow);
            check(!events.empty(),"A door event exists in the driver door test");
            press(B::A);
            check(!g.lab->playing&&std::any_of(events.begin(),events.end(),[&](auto& e){return e.frame==g.lab->index;}),
                  "Jump to a real panel event with A");
            check(!p.feel.pickup.take().peak()&&!p.playingImpact(),"Keep paused event jumps silent");
            image("panels");
            int camera=p.bench.camera;state.power=.9;advance(2);int changed=p.bench.camera;
            state.power=.43;advance();state.power=.9;advance();
            check(changed!=camera&&changed==p.bench.camera,"A held RT changes camera once");
            state.power=0;advance();
            int target=p.bench.barrier;state.brake=1;advance(2);state.brake=0;advance();
            check(p.bench.barrier!=target,"LT switches the impact target");
            press(B::RB);check(p.bench.follow==Panel::RightFront,"Move to the passenger door with the right bumper");
            press(B::LB);press(B::LB);
            if(g.lab->clip.fromDrive)press(B::LB);
            check(p.bench.follow==Panel::Deck&&g.lab->launch.ajar==Panel::Deck,
                  "Cycle to the raised trunk without leaving the panel tests");
            press(B::A);
            check(g.lab->index>0&&!g.lab->playing,"Jump to the first real trunk event");
            image("trunk-hit");
            press(B::LB);check(p.bench.follow==Panel::Hood&&g.lab->launch.ajar==Panel::Hood,
                              "Cycle to the raised hood test");
            press(B::A);image("hood-hit");
            press(B::R3);check(p.bench.hidden,"Hide the panel timeline");
            press(B::Menu);check(p.bench.help&&!p.bench.hidden,"Recover the tools from a clean frame");
            press(B::B);check(!p.bench.help&&p.screen==S::Lab,"Back closes the tools before leaving the lab");
            hold(B::B);advance(4);
            check(p.screen==S::Drive&&!p.device.park,"Return from lab without braking or restarting");release(B::B);
            p.focus(false);state[B::A]=true;advance(3);p.focus(true);advance(2);
            check(p.screen==S::Pause,"Focus recovery ignores held selection and leaves the game paused");
            release(B::A);press(B::B);press(B::R3);hold(B::A);
            check(p.hideHUD&&p.frame(1.6).hud,"Bring up car controls while driving without HUD");
            release(B::A);check(!p.frame(1.6).hud,"Release A to restore the hidden HUD");
            press(B::Options);
            if(p.page!=3)press(B::X);
            state.power=1;advance(26);
            press(B::L3);state.power=0;advance(3);press(B::A);
            check(p.screen==S::Drive&&g.loc==Location::Ice&&!g.flying,"Confirm the ice test area with A");
            for(int turn:{1,-1}){
                state.x=turn;state.power=1.;
                int cues=0,locks=0;bool ice=true,exact=true;
                for(int j=0;j<68;++j){
                    advance();
                    auto scene=p.feel.pickup.take();
                    cues+=bool(scene.pedals[1]);
                    locks+=scene.tires[turn>0].attack[touch::Limit]>.5;
                    auto& a=g.car.state;
                    exact&=a.inputs.steer==-turn&&a.inputs.power==1.&&!scene.pedals[0];
                    for(auto& wheel:a.wheels)ice&=wheel.material==Surface::Ice;
                }
                check(ice&&exact&&locks==1&&cues>1&&g.car.state.rack.travel*(-turn)>spec::rackLimit*.99999,
                      turn>0?"Right lock under full RT with four contacts on ice":"Reverse to left lock under full RT on ice");
            }
            image("ice-drive");
            bool hidden=p.hideHUD;
            auto initialProfile=p.config.tactile.crisp;
            auto steering=g.car.state.inputs.steer;
            press(B::L3);
            check(p.monitor&&!p.hideHUD&&!p.monitor->native,"Open a local grip preview from the driver's seat");
            advance(50);
            press(B::R3);
            check(p.config.tactile.crisp!=initialProfile&&p.monitor&&g.car.state.inputs.steer==steering&&
                  g.car.state.inputs.power==1.,"Compare profiles without lifting or centering the wheel");
            advance(38);
            auto chart=p.monitor->trace.plot();
            int actions=0,pads=0,unexpected=0;
            bool classic=false,crisp=false;
            for(auto& column:chart)if(column.at){
                classic|=!column.crisp;crisp|=column.crisp;
                actions+=column.side[1].pedal!=touch::Cue::None;
                pads+=column.side[1].pad;
                unexpected+=column.side[0].pedal!=touch::Cue::None;
            }
            check(actions>=6&&pads>=3&&!unexpected&&classic&&crisp,
                  "Show both profiles and keep traction on the throttle side");
            check(!p.monitor->demand(0)&&p.monitor->demand(1)>.25&&
                  p.monitor->demand(1)==p.feel.pickup.demand(1),
                  "Match the tire pickup across live and preview mixers");
            image("monitor-ice");
            hold(B::A);press(B::L3);press(B::R3);release(B::A);
            check(p.monitor&&p.config.tactile.crisp!=initialProfile&&g.car.state.inputs.power==1.,
                  "Use both turn signals without closing the chart or changing profile");
            auto& viewTrace=p.monitor->trace;
            viewTrace.clear();
            touch::triton::SignalTrace::Packet probe;
            probe.at=1.e6;probe.side[0].high=.25f;
            viewTrace.add(probe);p.monitor->route(true);advance(5);
            check(viewTrace.size==1&&viewTrace.now==probe.at&&viewTrace.plot().back().side[0].high==.25f,
                  "A USB trace never mixes with the local preview");
            p.monitor->route(false);advance(4);
            check(viewTrace.size>0&&viewTrace.now<20.&&viewTrace.size<12,
                  "A disconnected controller starts a fresh preview on the car clock");
            press(B::R3);press(B::L3);
            check(!p.monitor&&p.hideHUD==hidden&&p.config.tactile.crisp==initialProfile,"Return to the previous HUD state");
            {
                auto previous=g.flags;
                g.flags&=~Controls::NoTC;
                state.x=state.power=0.;
                p.station=stationIndex(Location::Ice);p.flying=false;
                p.enter(S::Stations);advance(2);
                press(B::R3);
                check(p.stationChanges==Controls::NoTC&&!(g.flags&Controls::NoTC),"Review TC off before confirming the ice launch");
                image("wheelspin-start");
                press(B::A);
                check(p.screen==S::Drive&&!p.stationChanges&&g.loc==Location::Ice&&
                      (g.flags&Controls::NoTC),"Apply the new TC setting to the drive");
                state.power=1.;
                press(B::L3);advance(105);
                int active[2]{},pedal=0;
                for(auto& col:p.monitor->trace.plot())if(col.at){
                    for(int i=0;i<2;++i){
                        active[i]+=col.side[i].high>.16||col.side[i].low<-.16;
                        pedal+=col.side[i].pedal>=touch::Cue::Dump;
                    }
                }
                check(active[0]>25&&active[1]>25&&!pedal&&!p.monitor->demand(1)&&
                      !g.car.state.inputs.enabled(Controls::NoTC),"Use both grips for wheelspin without a false TC pulse");
                image("monitor-spin");press(B::L3);
                g.flags=previous;
            }
            p.launch(Mode::Free,Location::Wet,true);
            state.x=0;state.power=0;state.brake=1;
            press(B::L3);advance(87);
            image("monitor-brake");
            auto slope=g.car.state.inputs.steer;
            check(p.monitor&&slope==0.&&g.car.state.inputs.brake==1.,"Hold full braking with the monitor open");
            p.tap(Key::Accept);
            check(p.config.tactile.crisp!=initialProfile,"Keyboard comparison in the live display");
            p.padGuide=false;
            image("monitor-keys");
            p.tap(Key::Accept);p.tap(Key::Zero);
            check(!p.monitor&&p.config.tactile.crisp==initialProfile,"Keyboard returns to driving");
            press(B::L3);press(B::Menu);
            check(!p.monitor&&p.screen==S::Pause,"Pause clears the actuator history");
            p.launch(Mode::Compare,Location::Ice,false);
            press(B::L3);
            check(g.blind()&&!p.monitor,"Keep the signal hidden during a blind comparison");
            out<<"\n"<<checks<<" checks passed.\n";
            std::cout<<checks<<" gamepad checks passed\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
    return 0;
}
