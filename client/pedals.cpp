#include "haptics.hpp"
#include "tirefeel.hpp"
namespace pg::touch {
Tap Trigger::update(double x,bool click,double now){
    if(!std::isfinite(x)||!std::isfinite(now))return {};
    x=sat(x);
    double dt=now-time;
    double travel=(x-previous)/max(.002,dt);
    double speed=abs(travel);
    previous=x;time=now;
    // Some firmware sends a digital report before the very end of
    // analog travel. Also handle controllers with no digital report.
    bool seat=(click&&x>.55)||x>=.973;
    if(!ready||dt<0.||dt>.105){
        ready=true;seated=seat;pressed=x>=.07;full=last=now-1.;fast=false;
        anchor=x;motion=-1.;
        return {};
    }
    // The Puck takes time to acknowledge both grips after a rest. Let
    // the worker start the silent stream on first travel, before the
    // click. Neither a steady hold nor small sensor noise keeps it awake.
    if(abs(x-anchor)>=.018){anchor=x;motion=now;}
    Tap t;
    if(!seated&&seat){
        seated=pressed=true;fast=false;
        if(now-full>.046){
            t={Cue::Stop,.85+.15*sat(speed/12.)};
            full=now;
        }
    }else if((!pressed&&x>=.081)||(fast&&x>.031)){
        pressed=true;
        // A snap to the physical stop would put a second click inside
        // the first one's measured decay. Reserve the stroke for the
        // stop while that is imminent. A quick partial pull gets its
        // click as soon as the motion slows. This never filters an axis.
        fast=travel*.042>.973-x;
        if(!fast&&now-last>.032)t={Cue::Takeup,.46+.19*sat(speed/13.)};
    }else if(pressed&&x<=.031){
        pressed=false;fast=false;
        if(now-last>.024)t={Cue::Lift,.28+.13*sat(speed/14.)};
    }
    if(x<.86&&!seat)seated=false;
    if(t)last=now;
    return t;
}
Tap Intervention::onset(int side,double amount){
    if(!(amount>.009))return {};
    double depth=sqrt(sat(amount));
    return side?Tap{Cue::Reduce,.63+.35*depth}:Tap{Cue::Dump,.73+.27*depth};
}
Tap Intervention::sample(int side,double amount,bool reducing,bool restoring,double dt,double now){
    if(!(amount>.009)||dt<=0){
        phase=0;working=rising=falling=false;
        return {};
    }
    // A pressure dump, pressure restoration and recurring pump load
    // are distinct. Pedal pressure alone cannot start the pump. The
    // accelerator meters the fraction of torque being withheld.
    double depth=sqrt(sat(amount)),gap=now-last;
    // Both axles report each change of direction. Two of these edges
    // can otherwise run together before the first grip has settled.
    // Keep an immediate onset and meter sustained cuts by their depth.
    bool attack=(!working||(reducing&&!falling))&&gap>=.064;
    bool release=working&&restoring&&!reducing&&!rising&&gap>=.066;
    working=true;rising=restoring;falling=reducing;
    phase+=dt*(side?7.75+5.9*depth:5.8+6.25*depth);
    Tap t;
    if(attack){
        t=onset(side,amount);
    }else if(release){
        t=side?Tap{Cue::Bite,.33+.17*depth}:Tap{Cue::Reapply,.44+.21*depth};
    }else if(phase>=1.){
        t=side?Tap{Cue::LimitTorque,.34+.43*depth}:Tap{Cue::Pump,.3+.44*depth};
    }
    if(t){last=now;phase=0.;}
    return t;
}
void PedalTrial::start(int index,double now){
    if(!car)car=std::make_unique<Car>();
    side=index;since=now;waiting=-1;armed=false;
    ticks=0;speed=side?0.:tires?21.:20.;reduction=steer=rack=slip=0.;
    rubber={};manual=false;
    condition=TireReadout::Rolling;grip={};
    history={};pulse={};pending={};stops={};lock={};
    car->spec.road.layout=Fixture::Level;
    car->spec.road.constant=side?Surface::Ice:tires?Surface::Dry:Surface::Wet;
    car->place({},0.,speed);
    pickup.clear();pickup.sample(*car);
}
void PedalTrial::update(double brake,double throttle,double now,double input,bool tireTest){
    if(tireTest!=tires){clear();tires=tireTest;}
    if(!std::isfinite(brake)||!std::isfinite(throttle)||!std::isfinite(input)||!std::isfinite(now)||now<0.||
       (last>=0.&&(now<last||now-last>.105))){clear();return;}
    last=now;
    brake=sat(brake);throttle=sat(throttle);
    // Arriving with a pedal already down cannot start an exercise.
    // After a run, both triggers must return to rest before the next.
    if(max(brake,throttle)<.065){
        side=waiting=-1;since=-1.;armed=true;pending={};stops={};return;
    }
    if(side<0){
        if(!armed)return;
        if(max(brake,throttle)<.8){waiting=-1;return;}
        int index=throttle>brake;
        if(waiting!=index){waiting=index;since=now;}
        if(now-since>=.25)start(index,now);
        return;
    }
    if(complete())return;
    if((side?throttle:brake)<.065){side=-1;pending={};stops={};return;}
    // Feathering the trigger changes the pedal command on every step.
    // Keep the strongest stroke between frames and isolate it from
    // engine and road texture in the setup screen.
    steer=clamp(input,-1.,1.);
    Controls u{steer,side?throttle:0.,side?0.:brake,0.,1,Controls::Raw};
    if(tires){
        u.flags|=Controls::NoTC;
        if(!side){
            // A repeatable corner with a lead-in, increasing steer and
            // a release. Touch the stick to steer the rest yourself.
            u.power=.137;u.brake=0.;
            if(abs(steer)>.045)manual=true;
        }
    }
    int target=int(min(double(limit),(now-since)/spec::tick+1.e-7));
    while(ticks<target){
        if(tires&&!side&&!manual){
            double t=ticks*spec::tick;
            steer=u.steer=clamp(.10*(t-.30),0.,.266)*smooth(3.50,2.95,t);
        }
        car->step(u);
        pickup.sample(*car);
        auto scene=pickup.take();
        int bin=ticks++/ticksPerBin;
        speed=abs(car->speed());
        rack=car->state.rack.travel/spec::rackLimit;
        if(tires){
            // Isolate only the tire group. Do not mix in inverter,
            // surface, stop or pedal interventions in these two trials.
            TireReadout summary;
            reduction=0.;
            for(int i=0;i<4;i++){
                auto& l=scene.tires[i].level;
                for(auto k:{Edge,Scrub,Spin,SlipSpeed,SlipHz,SlipDepth,PatchLoad,Skid})rubber[i][k]=l[k];
                auto& w=car->state.wheels[i];
                summary.add(w,i,TireFeel(w));
                reduction=max(reduction,sat(TireFeel::intensity(l[Edge],l[Scrub],l[Spin])));
            }
            condition=summary.phase();
            slip=summary.speed;
            grip[bin]=max(grip[bin],condition);
            history[bin]=max(history[bin],float(reduction));
            continue;
        }
        for(int i=0;i<2;++i){
            double stop=scene.tires[i].attack[Limit];
            stops[i]=max(stops[i],stop);
            if(stop>.5)lock[bin]=i?-1:1;
        }
        reduction=pickup.demand(side);
        history[bin]=max(history[bin],float(reduction));
        if(auto tap=scene.pedals[side]){
            pulse[bin]=true;
            pending[side].add(tap);
        }
    }
}
} // namespace pg::touch
