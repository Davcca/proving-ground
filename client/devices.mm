#include "devices.hpp"
namespace pg::art {
Key mapKey(unsigned short code){
    switch(code){
        case 126:return Key::Up;
        case 125:return Key::Down;
        case 123:return Key::Left;
        case 124:return Key::Right;
        case 13:return Key::W;
        case 0:return Key::A;
        case 1:return Key::S;
        case 2:return Key::D;
        case 49:return Key::Space;
        case 11:return Key::Park;
        case 36:case 76:return Key::Accept;
        case 53:return Key::Back;
        case 5:return Key::Reverse;
        case 45:return Key::Neutral;
        case 8:return Key::Camera;
        case 6:return Key::Rear;
        case 15:return Key::Reset;
        case 3:return Key::Service;
        case 17:return Key::Tow;
        case 46:return Key::Map;
        case 38:return Key::Events;
        case 9:return Key::Telemetry;
        case 48:return Key::Strip;
        case 34:return Key::Inspect;
        case 35:return Key::Replay;
        case 97:return Key::Library;
        case 98:return Key::Photo;
        case 51:case 117:return Key::Rewind;
        case 42:return Key::KeepDrive;
        case 40:return Key::Save;
        case 37:return Key::Load;
        case 14:return Key::Export;
        case 33:return Key::PaintMinus;
        case 30:return Key::PaintPlus;
        case 31:return Key::Options;
        case 4:case 44:return Key::Help;
        case 12:return Key::Reveal;
        case 16:return Key::Ghost;
        case 32:return Key::Overlay;
        case 7:return Key::Mute;
        case 43:return Key::FrameBack;
        case 47:return Key::FrameNext;
        case 41:return Key::Hazards;
        case 39:return Key::Lamps;
        case 18:return Key::One;
        case 19:return Key::Two;
        case 20:return Key::Three;
        case 21:return Key::Four;
        case 23:return Key::Five;
        case 22:return Key::Six;
        case 26:return Key::Seven;
        case 28:return Key::Eight;
        case 25:return Key::Nine;
        case 29:return Key::Zero;
        case 27:return Key::Slower;
        case 24:return Key::Faster;
        case 100:return Key::Shot;
        default:return Key::None;
    }
}
Devices::~Devices(){
    suspend();
}
void Devices::suspend(){
    pad={};
    playback.suspend();
    tactile.stop();
    if(wheel.acquired)[wheel relinquishDevice];wheel=nil;nextScan=0;
}
void Devices::scan(Pilot& p){
    nextScan=p.time+.75;
    GCController* found=nil;
    for(GCController* candidate in GCController.controllers)if(candidate.extendedGamepad){found=candidate;break;}
    if(found!=controller){
        tactile.bind(found);p.feel.clear();
        if(controller&&p.usingPad&&p.screen==Screen::Drive)p.enter(Screen::Pause);
        controller=found;pad={};p.carActions=false;p.resumeProgress=0.;
        p.usingPad=false;
    }
    if(!wheel||!wheel.acquired){
        auto old=wheel;
        wheel=GCRacingWheel.connectedRacingWheels.anyObject;
        if(wheel&&![wheel acquireDeviceWithError:nil])wheel=nil;
        if(old&&!wheel&&p.screen==Screen::Drive)p.enter(Screen::Pause);
    }
    p.gamepad=controller!=nil;p.wheel=wheel.acquired;
    NSString* description=wheel?wheel.vendorName:controller.vendorName;
    p.controller=description?description.UTF8String:"";
}
void Devices::poll(Pilot& p){
    if(!p.active)return;
    if(p.time>=nextScan)scan(p);
    auto padState=controller.extendedGamepad;
    p.device={};p.rig.lookX=p.rig.lookY=0;
    if(padState){
        using B=PadKey;
        PadState frame;
        frame.x=padState.leftThumbstick.xAxis.value;frame.y=padState.leftThumbstick.yAxis.value;
        frame.lookX=padState.rightThumbstick.xAxis.value;frame.lookY=padState.rightThumbstick.yAxis.value;
        frame.power=padState.rightTrigger.value;frame.brake=padState.leftTrigger.value;
        frame[B::A]=padState.buttonA.pressed;frame[B::B]=padState.buttonB.pressed;
        frame[B::X]=padState.buttonX.pressed;frame[B::Y]=padState.buttonY.pressed;
        frame[B::Menu]=padState.buttonMenu.pressed;frame[B::Options]=padState.buttonOptions.pressed;
        frame[B::LB]=padState.leftShoulder.pressed;frame[B::RB]=padState.rightShoulder.pressed;
        frame[B::Up]=padState.dpad.up.pressed;frame[B::Down]=padState.dpad.down.pressed;
        frame[B::Left]=padState.dpad.left.pressed;frame[B::Right]=padState.dpad.right.pressed;
        frame[B::L3]=padState.leftThumbstickButton.pressed;
        frame[B::R3]=padState.rightThumbstickButton.pressed;
        pad.apply(p,frame);
    }
    tactile.read(p);
    if(wheel.acquired){
        auto device=wheel.wheelInput;
        p.device={-device.wheel.absoluteInput.value,device.acceleratorPedal.pressedInput.value,device.brakePedal.pressedInput.value,0,true,true};
    }
}
void Devices::feedback(Pilot& p){
    bool active=p.active&&(p.live()||p.playingImpact()||p.benchRunning());
    bool listening=active||(p.active&&p.listen);
    playback.update(listening||(p.active&&playback.requested()&&p.since<=1.3),p.time);
    if(playback.requested()){
        auto& synth=playback.synth();
        synth.publish(p.audioSignal(),p.config.mixer,bool(p.listen));
        if(p.listen)p.listen->display(synth.peaks(),p.dt);
        else synth.peaks();
    }
    tactile.run(p,active&&!p.awaitingStart());
}
}
