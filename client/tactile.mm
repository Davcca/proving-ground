#include "tactile.hpp"
#include "pilot.hpp"

namespace pg::art {
namespace {
touch::Motion merge(touch::Motion a,touch::Motion b,double scale=1.){
    b.level*=scale;b.impulse*=scale;b.detail*=scale;
    a.sharp=mix(a.sharp,b.sharp,b.level/max(.001,a.level+b.level));
    a.level=sat(std::hypot(a.level,b.level));
    a.impulse=max(a.impulse,b.impulse);a.detail=max(a.detail,b.detail);
    return a;
}
}
void Tactile::Channel::cancel(bool release){
    [player stopAtTime:CHHapticTimeImmediate error:nil];player=nil;
    if(release){[engine stopWithCompletionHandler:nil];engine=nil;}
}
void Tactile::Channel::open(GCDeviceHaptics* api,GCHapticsLocality locality){
    engine=[api createEngineWithLocality:locality];
    if(engine){
        engine.playsHapticsOnly=YES;
        [engine startWithCompletionHandler:nil];
    }
}
void Tactile::Channel::pulse(touch::Motion signal){
    if(!engine)return;
    // Keep an impulse separate from the continuing tire envelope. All
    // patterns have a finite lifetime even if a controller goes away.
    NSMutableArray<CHHapticEvent*>* events=nil;
    auto event=[&](CHHapticEventType type,double amount,double sharpness,double time,double duration){
        if(!events)events=[NSMutableArray arrayWithCapacity:3];
        auto gain=[[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticIntensity value:float(sat(amount))];
        auto color=[[CHHapticEventParameter alloc] initWithParameterID:CHHapticEventParameterIDHapticSharpness value:float(sat(sharpness))];
        auto e=duration>0?[[CHHapticEvent alloc] initWithEventType:type parameters:@[gain,color] relativeTime:time duration:duration]:
            [[CHHapticEvent alloc] initWithEventType:type parameters:@[gain,color] relativeTime:time];
        [events addObject:e];
    };
    if(signal.impulse>.05)event(CHHapticEventTypeHapticTransient,signal.impulse,signal.sharp,0.,0.);
    else if(signal.level>.014)event(CHHapticEventTypeHapticContinuous,signal.level,signal.sharp,0.,.012);
    if(signal.detail>.29)event(CHHapticEventTypeHapticTransient,.58*signal.detail,.97,.012,0.);
    if(!events.count)return;
    auto pattern=[[CHHapticPattern alloc] initWithEvents:events parameters:@[] error:nil];
    if(!pattern)return;
    player=[engine createPlayerWithPattern:pattern error:nil];
    if(![player startAtTime:CHHapticTimeImmediate error:nil])[engine startWithCompletionHandler:nil];
}
void Tactile::stop(){
    if(link)link->stop();
    for(auto& c:channels)c.cancel();
    connected=apple=false;sent=-1.;
    for(auto& t:buttons)t={};
    synth.clear();
}
Tactile::~Tactile(){
    stop();
    for(auto& c:channels)c.cancel(true);
}
void Tactile::bind(GCController* controller){
    stop();
    for(auto& c:channels)c.cancel(true);
    link.reset();state={};count=0;
    api=output==touch::Puck::Output::Game?controller.haptics:nil;found=controller!=nil;
    if([controller.vendorName localizedCaseInsensitiveContainsString:@"Steam Controller"]||
       [controller.productCategory localizedCaseInsensitiveContainsString:@"Steam Controller"])
        link=std::make_unique<touch::Puck>(output);
    else if(api)core();
}
void Tactile::core(){
    if(!api||count)return;
    auto options=api.supportedLocalities;
    if([options containsObject:GCHapticsLocalityLeftHandle]&&[options containsObject:GCHapticsLocalityRightHandle]){
        channels[0].open(api,GCHapticsLocalityLeftHandle);channels[1].open(api,GCHapticsLocalityRightHandle);
        if(channels[0].engine&&channels[1].engine)count=2;
        if(count==2&&[options containsObject:GCHapticsLocalityLeftTrigger]&&[options containsObject:GCHapticsLocalityRightTrigger]){
            channels[2].open(api,GCHapticsLocalityLeftTrigger);channels[3].open(api,GCHapticsLocalityRightTrigger);
            if(channels[2].engine&&channels[3].engine)count=4;
        }
    }
    if(!count){
        for(auto& c:channels)c.cancel(true);
        channels[0].open(api,GCHapticsLocalityDefault);
        count=channels[0].engine?1:0;
    }
}
void Tactile::read(Pilot& p){
    p.axes.readAt=0.;
    bool timeline=p.screen==Screen::Drive&&p.gamepad&&!p.wheel&&p.config.steamAxes!=2;
    auto* trace=p.monitor&&p.usingPad&&p.config.vibrate&&!p.wheel?&p.monitor->trace:nullptr;
    if(link)state=link->status(timeline?&p.axes:nullptr,trace);
    if(p.monitor){
        p.monitor->route(link&&trace&&state.direct());
        p.monitor->silent=output!=touch::Puck::Output::Game;
    }
    auto& view=p.feel;
    view.steam=state.direct();
    view.sensor=view.steam&&state.sensor&&p.gamepad&&!p.wheel;
    if(view.check.running()){
        if(!view.sensor)view.check.interrupt();
        else if(state.check.session==view.check.session)view.check=state.check;
    }
    if(state.direct()){
        view.transport=state.wired?"Steam Controller  /  USB":"Steam Controller  /  Puck";
        view.routes=4;
    }else{
        view.routes=count;
        if(!found)view.transport="Connect a controller";
        else if(count==4)view.transport="Handles and triggers";
        else if(count==2)view.transport="Left and right handles";
        else if(count)view.transport="Core Haptics";
        else if(link)view.transport="Checking Steam Controller";
        else view.transport="No haptics available";
    }
    if(!link||!state.hasAxes()||p.config.steamAxes==2)return;
    // The GCController values already have an OS dead zone and response
    // curve. The Puck path uses the 16-bit axes from a single state report.
    // In centered mode retain the OS full-scale endpoint for a short gate.
    auto& d=p.device;
    using touch::triton::endpoint;
    if(p.config.steamAxes==1){
        d.steer=state.axes.stick;d.power=state.axes.gas;d.brake=state.axes.brake;
    }else{
        d.steer=endpoint(state.centered,d.steer);
        d.power=endpoint(state.axes.gas,d.power);d.brake=endpoint(state.axes.brake,d.brake);
    }
}
void Tactile::fallback(Pilot& p,const touch::Scene& scene,touch::Display display){
    bool click=scene.pedals[0]||scene.pedals[1];
    if(!api||(!click&&p.time-sent<.03))return;
    core();if(!count)return;
    sent=p.time;apple=true;
    auto& m=display.motion;
    auto left=merge(m[2],m[0],count==4?.52:1.);
    auto right=merge(m[3],m[1],count==4?.52:1.);
    if(scene.identify&&count==4){left=m[2];right=m[3];}
    for(int i=0;i<2;++i){
        auto tap=scene.pedals[i];
        auto& handle=i?right:left;
        // A held UI meter must never retrigger a pulse on subsequent
        // frames. Only a new event starts a transient on this path.
        if(display.pedals[i]){handle={};m[i]={};}
        if(!tap)continue;
        touch::Motion cue{0.,tap.kind==touch::Cue::Dump?.76:.98,tap.gain,
                          tap.kind==touch::Cue::Reduce?tap.gain:0.};
        if(!scene.crisp)cue.sharp*=.78;
        if(count==4)m[i]=cue;
        else handle=cue;
    }
    if(count==1)channels[0].pulse(merge(left,right));
    else{
        channels[0].pulse(left);channels[1].pulse(right);
        if(count==4){channels[2].pulse(m[0]);channels[3].pulse(m[1]);}
    }
}
void Tactile::run(Pilot& p,bool active){
    auto& view=p.feel;
    if(epoch!=view.epoch){stop();epoch=view.epoch;}
    bool setup=p.screen==Screen::Settings&&p.page==3;
    if(setup&&view.check.open()){
        if(view.check.running()&&p.active&&p.config.vibrate&&view.sensor&&link&&state.direct()){
            link->compare(view.check.session,p.config.tactile.triggerGain());
            connected=true;view.live=state.mode==touch::Mode::Running;
        }else{
            view.check.interrupt();
            if(connected)stop();
            view.live=false;
        }
        return;
    }
    bool example=view.test>=0.&&setup;
    bool manual=(setup&&!example)||(active&&(p.screen==Screen::Drive||p.benchRunning())&&!p.scrub);
    bool pedals=manual&&p.gamepad&&!p.wheel;
    bool drive=active&&p.usingPad&&!p.wheel&&!p.scrub;
    bool play=p.active&&p.config.vibrate&&(example||drive||pedals);
    if(!play){
        if(connected){stop();view.meters={};view.live=false;}
        view.pickup.clear();return;
    }
    connected=true;
    auto m=example?touch::exercise(view.test,view.previous):drive?view.pickup.take():touch::Scene{};
    if(!drive)view.pickup.clear();
    if(example)view.previous=view.test;
    bool native=link&&state.direct();
    bool travel=pedals&&!(setup&&view.trial.tires);
    if(pedals&&setup)m=view.trial.take();
    if(travel&&!native)for(int i=0;i<2;++i){
        double x=i?p.device.power:p.device.brake;
        m.travel[i]=buttons[i].update(x,false,p.time);
    }
    m.scale(p.config.tactile);
    if(native){
        if(apple){for(auto& channel:channels)channel.cancel(true);count=0;apple=false;}
        link->play(m,.01*p.config.tactile.percent[touch::Pads],travel?p.config.tactile.triggerGain():0.);
        view.live=state.mode==touch::Mode::Running;
        view.meters=state.display;
    }else{
        if(link)link->stop();
        if(!found&&!example)return;
        synth.feed(m);
        touch::Samples temp[64];
        int n=clamp(int(p.dt*touch::rate+.5),1,400);
        while(n>0){synth.render(temp,min(n,64));n-=64;}
        view.meters=synth.display();
        // Core Haptics receives the selected stroke once, including a
        // pressure change that had to wait for the travel click.
        for(int i=0;i<2;++i){
            m.pedals[i]=synth.stroke(i);
            if(m.pedals[i])synth.takePad(i);
        }
        fallback(p,m,view.meters);view.live=apple;
    }
}
} // namespace pg::art
