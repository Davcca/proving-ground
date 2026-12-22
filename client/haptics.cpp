#include "haptics.hpp"
#include "interventions.hpp"
#include "tirefeel.hpp"
#include "gust.hpp"
#include "soil_feel.hpp"
#include "telemetry.hpp"
#include "contact_wave.hpp"
#include <bit>
namespace pg::touch {
namespace {
constexpr Group signalGroups[WheelHz]={
    RoadFeel,RoadFeel,RoadFeel,RoadFeel,Travel,Tires,Tires,Tires,Triggers,Triggers,
    Drive,Drive,Body,Body,Travel,RoadFeel,RoadFeel,RoadFeel
};
constexpr Group attackGroups[Attacks]={Travel,Travel,Travel,Drive,Body,Body,Body,Body,RoadFeel,RoadFeel,Travel,Travel,Travel};
double magnitude(double x){return std::isfinite(x)?sat(x):0.;}
// A center hit reaches both sides, a door hit predominantly reaches
// the struck side. Fore/aft share follows the contact along the sill.
double path(V at,int i){
    double lr=.5+.5*clamp(at.y/.82,-1.,1.)*side(i);
    double fore=sat((at.x+.24)/(spec::base+.48));
    return (.14+.86*min(1.,1.62*lr))*(.32+.68*(front(i)?fore:1.-fore));
}
void strongest(Hits& a,const Hits& b){
    for(int j=0;j<Attacks;j++)a[j]=max(a[j],b[j]);
}
}
void Scene::append(Samples x){
    if(count==traceLength){
        std::move(trace.begin()+1,trace.end(),trace.begin());--count;
    }
    trace[count++]=x;
}
void Scene::combine(const Scene& newer){
    for(int i=0;i<2;++i){
        pedals[i].add(newer.pedals[i]);
        if(newer.travel[i])travel[i]=newer.travel[i];
    }
    effort=newer.effort;
    for(int i=0;i<4;i++){
        tires[i].level=newer.tires[i].level;
        strongest(tires[i].attack,newer.tires[i].attack);
    }
    for(int i=0;i<newer.count;++i)append(newer.trace[i]);
    identify=newer.identify;crisp=newer.crisp;
}
void Scene::scale(const Settings& knobs){
    crisp=knobs.crisp;
    for(auto& pedal:pedals)pedal.gain*=knobs.triggerGain();
    for(auto& edge:travel)edge.gain*=knobs.triggerGain();
    for(auto& pedal:effort)pedal.gain*=knobs.triggerGain();
    double master=clamp(knobs.percent[Master],0,150)*.01;
    auto gain=[&](Group group){return master*clamp(knobs.percent[group],0,150)*.01;};
    for(auto& c:tires){
        for(int j=0;j<WheelHz;j++)c.level[j]*=gain(signalGroups[j]);
        for(int j=0;j<Attacks;j++)c.attack[j]*=gain(attackGroups[j]);
        if(!gain(Tires))c.level[PatchLoad]=0.;
    }
    for(int i=0;i<count;i++)for(auto& x:trace[i])x*=gain(Travel);
}
double Scene::peak()const{
    double high=max({pedals[0].gain,pedals[1].gain,travel[0].gain,travel[1].gain});
    for(auto& c:tires){
        for(int j=0;j<WheelHz;j++)high=max(high,c.level[j]);
        for(double h:c.attack)high=max(high,h);
    }
    for(int i=0;i<count;++i)for(double sample:trace[i])high=max(high,abs(sample));
    return high;
}
Scene Pickup::take(){
    Scene out=pending;
    pending.pedals={};
    for(auto& c:pending.tires)c.attack={};
    pending.count=0;
    return out;
}
void Pickup::sample(const State& a,Pose frame,const Car* car){
    const auto& s=a.shell;
    const auto& f=s.impactFrame;
    if(ready&&a.tick==tick&&a.clock==clock)return;
    const double dt=a.clock-clock;
    bool continuous=ready&&a.tick>tick&&dt>0.&&dt<=.0501&&a.tick-tick<=25;
    if(!continuous){pending={};control[0]={};control[1]={};}
    double elapsed=continuous?dt:spec::tick;
    // The outlet is fixed to the lane. The reaction here is in the
    // car's frame, so pushing through in reverse swaps hands. Latch an
    // increase, never a steady load. Re-arm only after losing enough
    // pressure to distinguish the gap between neighbouring cabinets.
    double windLoad=car&&car->spec.road.track.enabled?gust::measure(a,car->spec,car->sprung.center).force.y:0.;
    if(windLoad!=0.||jet[0].last||jet[1].last)for(int hand:{0,1}){
        auto& m=jet[hand];
        double f=max(0.,side(hand)*windLoad);
        if(!continuous||f<1.)m={f,f,f,f>=72.};
        else{
            if(m.held){
                m.high=max(m.high,f);
                if(f<.54*m.high){m.held=false;m.low=f;}
            }
            if(!m.held){
                m.low=min(m.low,f);
                if(f-m.low>=72.){
                    double slope=(f-m.last)/elapsed;
                    if(slope>310.)pending.tires[hand].hit(AirPush,.14+.72*sqrt(sat(slope/7800.)));
                    m.high=f;m.held=true;
                }
            }
            m.last=f;
        }
    }
    // A hard, loaded strike already supplies the body impulse below.
    // Avoid layering the playground click over the same contact.
    if(const auto& strike=a.latestMarker();continuous&&strike.when>clock&&strike.when<=a.clock&&
       !(a.driven.count&&MarkerLoads::fixture(f.episodeObject)&&f.lastTime>clock)){
        double strength=.67*std::sqrt(sat(strike.impulse/46.))*smooth(.2,2.,strike.speed);
        for(int i:{0,1})
            pending.tires[i].hit(Clip,strength*smooth(-.7,.32,side(i)*strike.side));
    }
    // A stop reaches the hand only through a loaded corner on the
    // plate that just stopped. Use the strongest contact on each side.
    if(!continuous||a.bridges.touched)stops.sample(a.bridges,continuous,[&](int plate,double joules){
        if(!tilt::bounds(a.body.p,5.))return;
        double impulse=.17+.79*std::cbrt(sat((joules-.25)/390.));
        for(int hand:{0,1}){
            int best=-1;
            for(int i:{hand,hand+2}){
                const auto& w=a.wheels[i];
                if(best>=0&&w.load<=a.wheels[best].load)continue;
                if(telemetry::DeckPoint::plate(a.bridges,w,160.)==plate)best=i;
            }
            if(best>=0){
                double load=sqrt(sat(a.wheels[best].load/3200.));
                pending.tires[best].hit(DeckStop,impulse*load);
            }
        }
    });
    // Keep an impact on a loose part out of the grips. A surviving
    // hinge, or the piece hitting the body again, has its own path.
    double direct=s.impulse-s.transfer.outside;
    double force=continuous?max(0.,direct-impulse)/elapsed:0.;
    double coupled=s.transfer.received;
    V moment=s.transfer.firstMoment;
    for(auto& wheel:a.wheels){
        coupled+=wheel.transfer.impulse;
        moment+=wheel.transfer.firstMoment;
    }
    double support=continuous?max(0.,coupled-received)/elapsed:0.;
    V through=support>1.?(moment-firstMoment)/(coupled-received):V{};
    double knock=sqrt(sat((support-max(3200.,bearing)) / 167000.));
    bearing=continuous?relax(bearing,support,126.,elapsed):0.;
    double power=continuous?max(0.,s.crushWork-crushed)/elapsed:0.;
    double drag=continuous?max(0.,s.frictionWork-friction)/elapsed:0.;
    // Force feeds the initial blow. Work rate and sliding drive two
    // separate noise bands while the metal continues to move.
    V strike=f.episodeAt;
    if(force>500.&&s.impact>300.)strike=frame.local(s.lastHit);
    // Feel the physical stop, including travel lost to a damaged arm.
    // Require a little movement back off it before another click.
    double stopAt=rackEnd(a.wheels[a.rack.travel<0?1:0]);
    bool limit=abs(a.rack.travel)>=stopAt*(continuous&&locked?.98:.99999);
    bool dump=false,reapply=false,reduce=false,bite=false;
    double pressure=0.,deficit=0.;
    Samples acc{};
    for(int i=0;i<4;i++){
        const auto& w=a.wheels[i];
        const auto& motor=a.ev.motor[i/2];
        const auto& mat=material(w.material);
        auto& m=last[i];
        auto& c=pending.tires[i];auto& l=c.level;
        l={};
        double belt=w.omega*w.re;
        double vx=w.surfaceSpeed;
        double road=std::hypot(vx,w.sideSpeed);
        double speed=max(road,abs(belt));
        double run=smooth(.03,1.8,speed);
        WheelIntervention action(a,i);
        double contact=action.contact;
        double weight=sqrt(sat(w.load/5900.));
        double rolling=run*weight*contact;
        double materialRough=sat((mat.rough-.00028)/.0048);
        TireFeel feel(w);
        double drum=abs(w.omega)/(2*pi);
        double torque=max(0.,motor.torque*a.inputs.gear);
        double retarding=max(0.,-motor.torque*a.inputs.gear);
        double shunt=path(strike,i);
        l[Speed]=min(90.,speed);l[WheelHz]=min(100.,drum);
        l[SlipSpeed]=min(100.,feel.speed);l[ShaftHz]=min(390.,abs(motor.shaft)/(2*pi));
        // Tread noise, loose grains, discrete paving joints and water
        // are independent sources. The contact must carry a load.
        l[Tread]=rolling*(.2+.8*sat(road/32.))*(.15+.85*sat(mat.rough/.00047));
        l[Stones]=rolling*materialRough*(w.material==Surface::Cobbles?.36:1.)*(.55+.45*sat(road/11.));
        if(a.soil.touched){
            SoilFeel ground(a,i);
            l[Stones]*=ground.grains;
            l[Tread]*=.45+.55*ground.grains;
            if(ground.strength>0.)
                l[w.material==Surface::Snow?PackSnow:w.material==Surface::Mud?PackMud:PackStone]=ground.strength;
        }
        l[Blocks]=rolling*(w.material==Surface::Cobbles);
        l[Film]=rolling*sat(max(mat.wet,w.tire.water))*sat(road/19.);
        // Arm on shallow pavement only. A single bank crossing should
        // produce four separate, side-correct edges, even through the
        // renderer's frame boundary. Tire and ABS clocks keep their phase.
        bool wet=w.material==Surface::Water||w.material==Surface::Wet;
        if(!continuous){m.shallow=false;m.entry=-1.;}
        if(w.detached||w.load<200.)m.shallow=false;
        else if(!wet)m.shallow=true;
        else{
            telemetry::ContactWater patch(w);
            if(patch.film<1.78)m.shallow=true;
            if(patch.film>=2.6){
                if(continuous&&m.shallow&&a.clock-m.entry>.18){
                    double amount=smooth(5.,20.,road)*weight*(.31+.51*sqrt(sat(patch.loss/40.)));
                    if(amount>.025){
                        c.hit(Splash,amount);
                        m.entry=a.clock;
                    }
                }
                m.shallow=false;
            }
        }
        // Keep the side and axle of the failing casing. Restore the
        // natural gaps between tire revolutions at low pressure instead
        // of filling them with a continuous tone.
        m.casing.read(w,continuous);
        if(m.casing.release>.02)c.hit(AirLoss,.86*m.casing.release);
        if(m.casing.beat>.02)c.hit(TireBeat,.56*m.casing.beat);
        double loss=smooth(225.,90.,w.tire.kPa);
        double defect=max(loss,smooth(.0004,.007,w.tire.runout));
        l[Flat]=rolling*sat(w.tire.runout/.005+max(0.,240.-w.tire.kPa)/195.)*(1.-.91*defect);
        // The build-up and fall-off of aligning torque give advance
        // warning before the front tires lose lateral authority.
        if(front(i)){
            l[Steering]=rolling*sat(abs(w.steerTorque)/68.+abs(a.rack.kick)*.031);
        }
        l[Edge]=feel.approach(w,i,m.edgeLevel,continuous?elapsed:0.);
        l[Scrub]=feel.slide;
        l[Spin]=feel.spin;
        // The rise only shapes an existing cue. Eligibility, cadence and
        // release hysteresis always use the physical contact itself.
        l[SlipDepth]=max({feel.edge,feel.slide,feel.spin});
        l[SlipHz]=feel.cadence;
        l[PatchLoad]=feel.contact;
        l[Skid]=double(feel.locked);
        // Energize a pedal only for its own controller, never for a
        // residual closed valve, lift-off regeneration or yaw correction.
        l[Valve]=action.relief;
        l[Cut]=action.cut;
        pressure=max(pressure,l[Valve]);deficit=max(deficit,l[Cut]);
        l[DriveTone]=run*sat(torque/(front(i)?239.:326.))*(1.-double(bool(w.detached)));
        l[Regen]=run*sat(retarding/95.)*(1.-double(bool(w.detached)));
        l[Grind]=max(shunt*sqrt(sat((drag-210.)/116000.)),rolling*sat((w.damage.rub+w.damage.drag)/165.));
        l[Flutes]=shunt*sqrt(sat((power-2700.)/1350000.));
        if(continuous){
            if(w.detached&&!m.lost)c.hit(Separation,.99);
            if(!w.detached&&!m.lost){
                // High-pass the *measured* wheel acceleration, not a
                // sinusoid keyed to vehicle speed. Preserve the waveform
                // through the 60 Hz render boundary for the PCM path.
                double raw=(w.dq-m.vertical)/elapsed;
                m.slow=relax(m.slow,raw,70.,elapsed);
                double kick=front(i)?(w.steerTorque-m.torque)/elapsed:0.;
                acc[i]=float(std::tanh((raw-m.slow)/132.+kick/16400.))*float(run);
                double hard=max(0.,w.impact-m.impact);
                double stop=max(0.,abs(w.stop)-3200.);
                c.hit(Bump,run*max({sat((hard-1400.)/15600.),sat((raw-39.)/210.),sat(stop/33000.)*.75}));
                c.hit(Rebound,run*sat((-raw-65.)/263.));
                if(action.braking>0.){
                    dump|=w.brake.absScale<m.lastPressure-1.e-5;
                    reapply|=w.brake.absScale>m.lastPressure+1.e-5;
                }
                if(action.powering){
                    reduce|=motor.tc<m.delivery-1.e-5;
                    bite|=motor.tc>m.delivery+1.e-5;
                }
                if(front(i)&&limit&&!locked)c.hit(Limit,side(i)*a.rack.travel>0?.62:.20);
                if(a.inputs.gear!=gear)c.hit(Shift,a.inputs.gear?.36:.20);
            }
            if(force>6500.)c.hit(Strike,shunt*sqrt(sat((force-6500.)/335000.)));
            if(knock>0.)c.hit(Strike,path(through,i)*knock);
        }else m.slow=0.;
        m.vertical=w.dq;m.torque=w.steerTorque;m.lastPressure=w.brake.absScale;
        m.impact=w.impact;m.delivery=motor.tc;m.lost=bool(w.detached);
    }
    pending.effort={Intervention::onset(0,pressure),Intervention::onset(1,deficit)};
    if(continuous){
        pending.pedals[0].add(control[0].sample(0,pressure,dump,reapply,elapsed,a.clock));
        pending.pedals[1].add(control[1].sample(1,deficit,reduce,bite,elapsed,a.clock));
    }
    for(int j=1;j<panelCount;j++){
        Panel id=Panel(j);
        auto& m=latch[j];const auto& p=f.parts[j];
        bool detached=p.free>0,broken=p.checkBreak>0,open=p.withdrawn!=0;
        if(continuous){
            int pins=std::popcount(p.failed&~m.failed);
            bool torn=(detached&&!m.free)||(broken&&!m.strap);
            if(pins||torn||open!=m.open){
                V at{isDoor(id)?(j<3?1.95:.86):(id==Panel::Tail||id==Panel::Deck||j>=13?-.4:3.26),panelSide(id)*.88,0.};
                if(p.moving)at=frame.local(p.pose.p);
                for(int i=0;i<4;i++){
                    double k=path(at,i);
                    if(pins)pending.tires[i].hit(Clip,k*min(1.,.51+pins*.14));
                    if(torn)pending.tires[i].hit(Separation,k*(detached?.9:.7));
                    if(open!=m.open)pending.tires[i].hit(Clip,k*(open?.34:.53));
                }
            }
        }
        m={p.failed,detached,broken,open};
    }
    for(size_t j=0;j<panes.size();j++){
        auto& glass=f.panes[j];
        double crack=glass.intensity-panes[j];
        if(continuous&&crack>.015)for(int i=0;i<4;i++)
            pending.tires[i].hit(Glazing,path(glass.start,i)*(.42+.58*sqrt(sat(crack))));
        panes[j]=glass.intensity;
    }
    pending.append(acc);
    clock=a.clock;tick=a.tick;gear=a.inputs.gear;locked=limit;
    received=coupled;firstMoment=moment;
    crushed=s.crushWork;impulse=direct;friction=s.frictionWork;ready=true;
}

double Synth::Osc::wave(double hz){
    cycle+=hz/rate;cycle-=std::floor(cycle);
    return std::sin(2*pi*cycle);
}
double Synth::Bell::excite(double input,double frequency,double decay){
    // Damped quadrature pair. The state retains phase when a second
    // impulse hits or the excitation frequency changes.
    double theta=2*pi*frequency/rate;
    double a=decay*std::cos(theta),b=decay*std::sin(theta);
    double temp=a*x-b*y+input;
    y=b*x+a*y;x=temp;
    return y;
}
Synth::Synth(){
    for(int i=0;i<4;i++)bands[i].seed=0x5193934du+137u*i;
    rubber[0].random=0xa35061d1u;
    rubber[1].random=0x65b91df3u;
}
namespace {
// The two half-height outer lobes balance the central stroke and
// return the signal to rest before the next event.
double stroke(int sample,int half){
    if(sample<0||sample>=3*half)return 0.;
    const double lobe=std::sin(pi*((sample%half)+.5)/half);
    return (sample/half==1?1.:-.5)*lobe;
}
// The measured case motion lasts much longer than the electrical pulse.
// The smaller stroke lands against the rebound. The delay and gain are
// from both grips on the Puck, measured with the controller at rest.
// Both strokes are individually DC balanced. Don't apply this to the
// continuous road mix or it would lift the level of the motor tone.
double click(int sample,int half){
    constexpr int rebound=rate*8/1000;
    return stroke(sample,half)+.68*stroke(sample-rebound,half);
}
constexpr int width[Attacks]={11,9,7,10,13,7,6,9,7,8,7,8,7};
constexpr int spacing[Attacks]={108,103,170,170,108,63,137,111,118,144,160,91,161};
// Leave space for the last lobe of the compensating stroke, including
// the delayed return on composite hits. Otherwise the event ends with
// a directional bias that changes with strength.
constexpr int endOfClick(int half){return 3*half+rate*8/1000;}
static_assert(spacing[Strike]>=45+endOfClick(10));
static_assert(spacing[Separation]>=51+endOfClick(8));
static_assert(spacing[Glazing]>=84+endOfClick(6));
constexpr double gain[Attacks]={1.02,.58,.86,.61,1.52,.98,.85,1.06,.87,1.02,1.12,.96,1.13};
constexpr double pitch0[Attacks]={253,198,265,233,260,308,338,274,305,266,326,221,286};
constexpr double pitch1[Attacks]={158,271,217,165,129,242,306,160,197,192,218,148,185};
double fromNoise(uint32_t& s){
    s^=s<<13;s^=s>>17;s^=s<<5;
    return int32_t(s)*(1./2147483648.);
}
double result(double x){
    if(!std::isfinite(x))return 0.;
    // Keep individual clicks linear. Compress only the overlap of
    // several simultaneous impacts near the end of the available range.
    x*=1.08;
    constexpr double knee=.77,headroom=.962-knee;
    if(abs(x)<=knee)return x;
    return std::copysign(knee+headroom*std::tanh((abs(x)-knee)/headroom),x);
}
struct PedalShape {
    Cue kind;
    bool crisp;
    int half()const{
        switch(kind){
            case Cue::Stop:case Cue::Pump:return 10;
            case Cue::Lift:case Cue::Bite:return 8;
            case Cue::Dump:return 11;
            default:return 9;
        }
    }
    int size()const{
        if(crisp)return int(contact::snap.size())+(kind==Cue::Reduce?24:0);
        return kind==Cue::Reduce?51+endOfClick(8):endOfClick(half());
    }
    double drive(int n,double gain)const{
        double x;
        if(crisp){
            // Preserve a difference between reapplication, a cut and the
            // physical stop even with both sliders all the way up. These
            // shorter strokes produced larger peaks in the receiver test.
            auto at=[](int j){
                return unsigned(j)<contact::snap.size()?contact::snap[j]*(1./16384.):0.;
            };
            x=at(n);
            if(kind==Cue::Reduce)x-=.30*at(n-24);
            // The light detent points into the pull. Returning through
            // it reverses direction. Likewise an ABS release and a cut
            // each give way to a softer stroke in the opposite direction.
            switch(kind){
                case Cue::Takeup:case Cue::Reapply:case Cue::Bite:return x*.94*gain/(1.+.90*gain);
                case Cue::Lift:return -x*.94*gain/(1.+.90*gain);
                case Cue::Reduce:case Cue::LimitTorque:return -x*.90*gain/(1.+.69*gain);
                case Cue::Dump:return -x*1.04*gain/(1.+.76*gain);
                case Cue::Stop:case Cue::Pump:return -x*.94*gain/(1.+.67*gain);
                default:return 0.;
            }
        }else{
            x=click(n,half());
            if(kind==Cue::Reduce)x-=.55*click(n-51,8);
            x*=.958*min(1.,gain);
        }
        if(kind==Cue::Reapply||kind==Cue::Lift||kind==Cue::Bite)return -x;
        return x;
    }
};
constexpr double pulseLimit=.958;
constexpr int pedalSpacing=rate*53/1000;
constexpr int afterValve=rate*30/1000;
static_assert(afterValve>=int(contact::snap.size())+24&&afterValve+int(contact::snap.size())<pedalSpacing);
constexpr int effortLifetime=rate*24/1000;
// Preserve the sum and the first moment of two overlapping strokes.
// Spread any clipped portion over samples with room left, tapering
// the correction at both ends. Never change samples already sent.
bool balance(double* wave,int count){
    double error=0.,moment=0.,a=0.,b=0.,c=0.;
    double step=2./(count-1);
    auto room=[](double level,double t){return (pulseLimit-abs(level))*(1.015-t*t);};
    for(int j=0;j<count;j++){
        double t=j*step-1.;
        double limited=clamp(wave[j],-pulseLimit,pulseLimit);
        double w=room(limited,t);
        error+=wave[j]-limited;moment+=t*(wave[j]-limited);
        wave[j]=limited;
        a+=w;b+=w*t;c+=w*t*t;
    }
    double det=a*c-b*b;
    if(det<=1.e-10)return false;
    double u=(error*c-moment*b)/det,v=(moment*a-error*b)/det;
    for(int j=0;j<count;j++){
        double t=j*step-1.;
        wave[j]+=room(wave[j],t)*(u+v*t);
        if(abs(wave[j])>pulseLimit)return false;
    }
    return true;
}
}
void Synth::trigger(int side,Tap t,bool crisp){
    if(unsigned(side)>1||!t||!std::isfinite(t.gain))return;
    auto& p=pulse[side];
    // Check spacing on the actuator clock too. A slow graphics frame
    // can put consecutive interventions in adjacent USB blocks. A fresh
    // physical trigger stop still takes precedence.
    if(p.tap&&t.intervention()&&p.age<pedalSpacing){
        // A fast pull can reach the stop only a few ms before ABS
        // opens a valve. Wait for a separate stroke, but only if
        // current pressure or torque still calls for feedback.
        if((p.tap.kind==Cue::Stop||p.tap.kind==Cue::Takeup)&&p.fresh&&t.kind==p.effort.kind){
            p.owed=true;
            p.nextCrisp=crisp;
            return;
        }
        // Two interventions at least 64 ms apart in the car can reach
        // the stream only six blocks apart under display or HID jitter.
        // Retain a repeat if it will clear the guard in one packet.
        // A repeat never waits behind a fresh physical press.
        if(p.tap.intervention()&&p.age+packetSamples>=pedalSpacing){
            p.next=t;p.nextCrisp=crisp;
        }
        return;
    }
    p.next={};
    // A lower-amplitude release can replace an intervention that
    // hasn't reached the wire yet. Complete a stroke already in flight.
    if(t.kind==Cue::Lift){
        p.owed=false;
        p.fresh=0;
        if(!p.age&&p.tap.intervention())p.tap={};
    }
    int stroke=PedalShape{p.tap.kind,p.crisp}.size();
    if(p.tap&&p.age<stroke&&t.gain<=p.tap.gain&&t.kind!=Cue::Stop)return;
    if(t.kind==Cue::Stop){
        // The hardware edge may arrive between a simulation update
        // and the very first write that would carry its intervention.
        if(!p.age&&p.fresh&&p.tap.kind==p.effort.kind){
            p.owed=true;p.nextCrisp=p.crisp;
        }
    }else p.owed=false;
    p.tap={t.kind,min(crisp?2.25:1.,t.gain)};
    p.crisp=crisp;
    p.age=0;p.duck=1.;
    // A quieter pad tick accents the shoulder. The main
    // impulse stays in just the grip under the active index finger.
    double mix=t.kind==Cue::Stop?.60:t.kind==Cue::Lift?.27:t.intervention()?.39:.47;
    p.pad=crisp?Pad::snap(mix*t.gain/(.82+.31*t.gain)):
                Pad{Pad::Click,min(1.,mix*t.gain),0.,0.,0.,0.,8};
    pads[side].attack={};rubber[side].pad={};
    wheelOnset[side]=false;
    if(t.intervention())padRest[1-side]=max(padRest[1-side],92);
    padRest[side]=152;
}
void Synth::Pulse::start(){
    static_assert(contact::snap.size()+24<=std::tuple_size_v<decltype(command)>);
    static_assert(51+endOfClick(8)<=std::tuple_size_v<decltype(command)>);
    PedalShape shape{tap.kind,crisp};
    int rest=length-played;
    if(!rest){
        played=0;length=shape.size();
        for(int j=0;j<length;j++)command[j]=shape.drive(j,tap.gain);
        return;
    }
    // A physical stop can interrupt a valve click. Launch it now,
    // keeping the remaining samples even if the profile has changed.
    auto tail=command;
    int offset=played;
    played=0;length=max(rest,shape.size());
    double scale=1.;
    auto combine=[&](double gain){
        for(int j=0;j<length;j++){
            double old=j<rest?tail[offset+j]:0.;
            double add=shape.drive(j,tap.gain);
            if(abs(old+add)>pulseLimit)scale=min(scale,(pulseLimit-abs(old))/abs(add));
            command[j]=old+gain*add;
        }
    };
    combine(1.);
    // Even an adversarial train with insufficient headroom must stay
    // bounded. In that case attenuate the whole incoming pulse once.
    if(scale<1.&&!balance(command.data(),length))combine(max(0.,scale));
}
double Synth::Pulse::step(){
    if(!tap)return 0.;
    if(fresh>0&&--fresh==0)owed=false;
    if(!age)start();
    int n=age++;
    double v=played<length?command[played++]:0.;
    duck=smooth(172,67,n);
    if(n>=rate*.095){tap={};pad={};}
    return v;
}
void Synth::Band::excite(Attack type,double intensity,bool crisp,int offset){
    // Phase is fixed for the life of each stroke. If the measured
    // impulse grows on a later update, layer just the increase. This
    // leaves the first stroke's return in the output at its original time.
    auto volume=[&](double v){
        double x=gain[type]*v;
        return x/std::sqrt(1.+sq(x/.97));
    };
    double amplitude=volume(intensity)-volume(shock[type]);
    shock[type]=intensity;age[type]=0;
    // A steering stop must leave the tire clock alone. Suppressing
    // a stroke in one hand would also retime the other hand's slide.
    if(crisp&&type!=Limit&&type!=Splash&&type!=TireBeat&&type!=AirPush&&intensity>.105)emphasis=max(emphasis,180+offset);
    // Accumulate whole finite commands at their own times. This also
    // preserves the return stroke on an in-flight change of profile.
    static_assert(std::tuple_size_v<decltype(strokes)> >= 84+endOfClick(11));
    static_assert(std::tuple_size_v<decltype(strokes)> >= afterValve+contact::snap.size());
    auto add=[&](int delay,int count,double volume,auto sample){
        unsigned index=(cursor+delay+offset)%strokes.size();
        for(int n=0;n<count;n++){
            strokes[index]+=sample(n)*(volume*amplitude);
            if(++index==strokes.size())index=0;
        }
    };
    if(!crisp){
        auto classic=[&](int delay,int half,double weight){
            add(delay,endOfClick(half),weight,[=](int n){return click(n,half);});
        };
        classic(0,width[type],1.);
        if(type==Strike)classic(45,10,-.52);
        if(type==Separation)classic(51,8,-.62);
        if(type==Glazing){classic(39,7,.59);classic(84,6,-.36);}
        return;
    }
    auto hit=[&](const auto& wave,double volume,int delay=0){
        add(delay,int(wave.size()),volume/16384.,[&](int n){return wave[n];});
    };
    // A bump kicks upward and the rebound pulls back. A rack stop
    // gets one strike. Only breaks in the structure get extra hits.
    using namespace contact;
    switch(type){
        case Bump:hit(snap,.76);break;
        case Rebound:hit(press,.75);break;
        case Limit:hit(snap,.73);break;
        case Shift:hit(snap,.88);break;
        case Strike:hit(catchGrip,.72);hit(press,-.25,28);break;
        case Clip:hit(tick,.66);break;
        case Glazing:hit(snap,.61);hit(tick,-.23,16);break;
        case Separation:hit(snap,.67);hit(press,.28,23);break;
        case Splash:hit(tick,.71);break;
        case DeckStop:hit(snap,.83);break;
        case AirLoss:hit(snap,.86);break;
        case TireBeat:hit(press,.84);break;
        case AirPush:hit(tick,.91);break;
        case Attacks:break;
    }
}
// Irregular, finite compaction strokes. The force comes from the
// indentation under this wheel. No stroke starts above a settled rut.
// A sweep through the same patch with the opposite hand stays quiet.
double Synth::Band::settle(const Levels& l,int id,double noise){
    const double strength=max({l[PackSnow],l[PackMud],l[PackStone]});
    if(strength<.044){
        // A brief light contact between pressure solves is not a new
        // patch. A real gap re-arms the leading stroke at the next touch.
        if(unloaded<rate/32&&++unloaded==rate/32)compact=1.;
    }else{
        unloaded=0;
        const bool snow=strength==l[PackSnow],mud=strength==l[PackMud];
        double speed=sat((l[Speed]+.2*l[SlipSpeed])/13.);
        double hz=(snow?8.:mud?5.:10.)+(snow?7.:mud?5.:8.)*speed+2.*sat(strength);
        compact+=hz/rate;
        if(compact>=1.&&grain.empty()){
            compact=clamp(.19*noise+.035*(id-1.5),-.22,.22);
            if(snow)grain=contact::brush;
            else if(mud)grain=contact::press;
            else grain=contact::tick;
            grainStep=0;
            pulseGain=(snow?.29:mud?.32:.24)*strength/(1.+.42*strength);
            if(!front(id))pulseGain*=-.79;
        }
    }
    if(grain.empty())return 0.;
    double result=grain[grainStep++]*(pulseGain/16384.);
    if(grainStep>=int(grain.size()))grain={};
    return result;
}
double Synth::Band::step(const Levels& goal,double trace,int id){
    for(int i=0;i<Count;i++){
        value[i]+=(goal[i]-value[i])*(i<WheelHz?.1:.12);
        if(abs(value[i])<1.e-10)value[i]=0.;
    }
    auto& l=value;
    double noise=fromNoise(seed),spark=fromNoise(seed);
    fast+=.36*(noise-fast);slow+=.084*(fast-slow);
    double hiss=fast-slow;
    double rubber=wheel.wave(l[WheelHz]);
    double drum=asphalt.wave(min(270.,147.+l[Speed]*3.1));
    double driveline=motor.wave(123.+.56*l[ShaftHz]);
    // Pass over distinct joints and grains, leaving space between them.
    double block=cobble.wave(min(239.,l[Speed]/.154));
    if(noise>.985-min(.019,l[Speed]*.00065))dust=1.;
    else dust*=.875;
    double z=body.excite(trace,138.,.913);
    double treadImpulse=rim.excite(trace,238.,.906);
    double stone=gravel.excite(noise,173.+min(95.,l[Speed]*2.),.88);
    double force=slip.excite(noise,front(id)?212.:164.,.89);
    double tick=tap.excite(spark,296.,.875);
    double buckle=sheet.excite(spark,157.,.90);
    double contact=.043*z-.035*treadImpulse;
    contact+=l[Tread]*(.009*drum*(.68+.32*rubber)+.004*stone);
    contact+=l[Stones]*(.12*stone+.081*tick+.084*drum*noise)*(.22+.78*dust);
    contact+=l[Blocks]*(.155*drum+.047*tick)*sq(max(0.,block));
    contact+=l[Film]*(.017*tick+.036*hiss)+l[Flat]*(.32*drum*sq(sq(max(0.,rubber))));
    // Preserve the actual steering effort and inverter speed without a
    // continuous dominant tone masking individual changes in contact.
    contact+=l[Steering]*(.014*drum+.006*force);
    contact+=l[DriveTone]*(.014*driveline+.004*drum);
    contact+=l[Regen]*(.018*driveline+.004*driveline*drum);
    contact+=l[Grind]*(.08*tick+.066*stone)+l[Flutes]*(.181*buckle+.088*tick);
    transient=strokes[cursor];
    strokes[cursor]=0.;
    if(++cursor==strokes.size())cursor=0;
    if(emphasis>0)--emphasis;
    for(int k=0;k<Attacks;k++){
        if(shock[k]>0.&&++age[k]>=spacing[k])shock[k]=0.;
    }
    // DC rejection for road noise only. The finite pulses already
    // have zero mean, so filtering them would add an unwanted tail.
    dc+=.081*(contact-dc);out+=.68*(contact-dc-out);
    // Preserve the braking part of each pulse outside the DC filter.
    double loose=settle(goal,id,spark);
    return (out+loose)/(1.+.8*(shock[Strike]+shock[Bump]));
}
void Synth::feed(const Scene& frame){
    identify=frame.identify;
    crispMix=frame.crisp;
    // Scale a whole impulse once. A valve or a traction cut arriving
    // halfway through a stroke must not erase its return.
    double limited=max(pulse[0].duck,pulse[1].duck);
    for(auto tap:frame.pedals)if(tap)limited=1.;
    for(auto& c:frame.tires)
        limited=max(limited,smooth(.003,.052,max(magnitude(c.level[Valve]),magnitude(c.level[Cut]))));
    for(int i=0;i<4;i++){
        const auto& c=frame.tires[i];
        auto& b=bands[i];
        for(int k=0;k<Count;k++){
            double f=c.level[k];
            target[i].level[k]=std::isfinite(f)?clamp(f,0.,k<WheelHz?2.25:400.):0.;
            // On the Puck a full wet-road bed can hide the leading
            // wheel even when the mechanical edge sends a larger peak.
            // Keep the soft hiss below the contact and pedal voices as
            // the master gain rises. Do not compress tire slip itself.
            if(frame.crisp&&k==Film)target[i].level[k]/=1.+1.50*target[i].level[k];
        }
        for(int k=0;k<Attacks;k++){
            double attack=std::isfinite(c.attack[k])?clamp(c.attack[k],0.,2.25):0.;
            // A rack stop is on one side. Preserve its direction when
            // the opposite grip is already carrying a pedal intervention.
            if(k==Limit&&attack<frame.tires[i^1].attack[Limit]*.48)attack=0.;
            if(k==Splash)attack*=1.-.81*limited;
            int offset=0;
            if(k==DeckStop||k==AirLoss||k==TireBeat||k==AirPush){
                // A traction cut in the right trigger must leave the left
                // rail intact. Reserve this hand for a physical pedal edge
                // only during its stroke. Keep the end stop as one impact.
                int hand=i%2;
                auto& voice=pulse[hand];
                // Preserve both return strokes. Leave no queue behind a
                // physical press. A brake or torque pulse has a known
                // quiet interval before the next permitted intervention.
                bool next=frame.pedals[hand]&&frame.pedals[hand].intervention();
                bool priorityEdge=frame.travel[hand]||(voice.tap&&!voice.tap.intervention()&&voice.duck>.1);
                if(frame.crisp&&!priorityEdge&&(next||(voice.tap&&voice.tap.intervention()))){
                    offset=max(0,afterValve-(next?0:voice.age));
                    if(offset)attack*=.89;
                }else if(priorityEdge||next||voice.duck)attack*=1.-.81*(priorityEdge||next?1.:voice.duck);
                double priority=max({c.attack[Strike],c.attack[Separation],frame.tires[i%2].attack[Limit]});
                attack*=1.-.90*smooth(.06,.38,priority);
            }
            if(k<Strike)attack*=1.-(k==Limit?.18:.40)*limited;
            if(attack>.002&&(!b.shock[k]||attack>b.shock[k]*1.36)){
                b.excite(Attack(k),attack,frame.crisp,offset);
                if(i<2){
                    // Tire beats and gusts stay in the grip. Trackpads
                    // remain free for slip, pedal and steering accents.
                    if(offset||k==TireBeat||k==AirPush)continue;
                    if((k==Splash||k==DeckStop||k==AirLoss)&&(rubber[i].pad.shape!=Pad::Quiet||frame.tires[i].attack[Limit]>.08))continue;
                    pads[i].hit(Attack(k),attack);
                    if(frame.crisp&&!identify&&attack>.12)wheelOnset[i]=true;
                }
            }
        }
        if(i<2)pads[i].level=target[i].level;
    }
    for(int i=0;i<2;++i){
        auto& p=pulse[i];
        rubber[i].follow(target[i].level,target[i+2].level);
        p.effort=frame.effort[i];
        p.fresh=p.effort?effortLifetime:0;
        if(p.owed)p.nextCrisp=frame.crisp;
        if(!p.fresh)p.owed=false;
        // A gamepad sample and a simulated action can arrive together.
        // Keep both, with the physical edge first as on native USB.
        trigger(i,frame.travel[i],frame.crisp);
        if(frame.travel[i].kind!=Cue::Lift)trigger(i,frame.pedals[i],frame.crisp);
    }
    // A bounded queue prevents an old bump playing a second after a
    // slow render. Keep transients on a separate peak-hold path.
    for(int j=0;j<frame.count;j++){
        if(queued==traceLength){read=(read+1)%traceLength;queued--;}
        history[(read+queued)%traceLength]=frame.trace[j];queued++;
    }
    constexpr unsigned maxDelay=13;
    if(queued>maxDelay){read=(read+queued-maxDelay)%traceLength;queued=maxDelay;}
}
void Synth::render(Samples* out,int frames){
    constexpr int ratio=int(rate*spec::tick+.5);
    static_assert(ratio==8);
    if(frames<=0)return;
    for(int i=0;i<2;++i){
        auto& p=pulse[i];
        if(p.age>=pedalSpacing){
            if(p.owed)trigger(i,p.effort,p.nextCrisp);
            else if(p.next)trigger(i,p.next,p.nextCrisp);
        }
    }
    for(int k=0;k<frames;k++){
        if(!phase){
            prev=next;next={};
            if(queued){next=history[read];read=(read+1)%traceLength;queued--;}
        }
        double x[4],limited=0.;
        for(int i=0;i<4;i++){
            double trace=mix(prev[i],next[i],(phase+1.)/ratio);
            x[i]=bands[i].step(target[i].level,std::isfinite(trace)?trace:0.,i);
            limited=max({limited,bands[i].value[Valve],bands[i].value[Cut]});
        }
        phase=(phase+1)%ratio;
        double mask=1.-.86*smooth(.003,.052,limited);
        double duck=max(pulse[0].duck,pulse[1].duck);
        bool due[2]={rubber[0].advance(),rubber[1].advance()};
        if(due[0]!=due[1]&&rubber[0].together(rubber[1]))due[0]=due[1]=true;
        double stereo=max(rubber[0].level,rubber[1].level);
        for(int i=0;i<2;i++){
            auto& p=pulse[i];
            if(padRest[i]>0)padRest[i]--;
            double cue=p.step();
            double road=mask*(1.-max(.81*duck,p.duck));
            // Pull back the grain under each physical edge, keeping
            // the front/rear pulse distinct even under traction control.
            int remaining=max(bands[i].emphasis,bands[i+2].emphasis);
            if(remaining>0){
                double edge=smooth(0.,75.,remaining);
                road*=1.-.68*edge;
            }
            auto& tire=rubber[i];
            double contact=tire.step(due[i],max(p.duck,remaining>80?.86:0.),stereo,crispMix);
            if(tire.pad.shape!=Pad::Quiet&&!urgent(i))wheelOnset[i]=true;
            if(tire.active)road*=.48;
            double front=road*x[i]+bands[i].transient;
            double rear=road*x[i+2]+bands[i+2].transient;
            out[k][i]=float(result(front+contact*tire.lastFront));
            double grip=result(rear+(identify?0.:.76)*front+contact);
            // A pedal request is already bounded. Only compress the
            // addition where a concurrent event uses the same headroom.
            if(cue*grip>0.){
                double limit=.962-abs(cue);
                double knee=limit*.85;
                if(abs(grip)>knee)grip=std::copysign(knee+(limit-knee)*std::tanh((abs(grip)-knee)/(limit-knee)),grip);
            }
            out[k][i+2]=float(cue+grip);
        }
        for(int i=0;i<4;i++)peaks[i]=std::max(std::abs(out[k][i]),peaks[i]*.995f);
    }
}
Pad Synth::takePad(int side){
    auto& p=pads[side];
    Hits hits=p.attack;
    p.attack={};
    bool contact=wheelOnset[side];
    wheelOnset[side]=false;
    Pad rubberHit=rubber[side].pad;
    rubber[side].pad={};
    auto& pedal=pulse[side].pad;
    if(pedal.shape!=Pad::Quiet){Pad out=pedal;pedal={};return out;}
    const auto& l=p.level;
    Pad out{};
    auto take=[&](Pad::Shape shape,double amount,double hz,int ms,double f2=0.,double lfo=0.,double depth=0.){
        amount=magnitude(amount);
        if(amount<=out.level||amount<.058)return;
        out={shape,amount,hz,f2,lfo,depth,ms};
    };
    for(int k=0;k<Attacks;k++){
        if(k==Limit||k==Clip||k==Shift||k==Glazing)take(Pad::Click,.92*hits[k],0,9);
        else take(Pad::Sweep,hits[k],pitch0[k],k==Strike?19:11,pitch1[k]);
    }
    if(out.level>.11&&(!padRest[side]||hits[Strike]>.16)){
        if(contact)padRest[side]=144;
        if(crispMix){
            // The broad sweep is very weak in short bursts on this
            // controller. Match the brief contact to the grip instead.
            if(hits[Strike]>.16)return {Pad::Tone,.79*out.level,113.,0.,0.,0.,18};
            return Pad::snap((hits[Bump]>.12||hits[Glazing]>.12||hits[Rebound]>.12?.52:.76)*out.level);
        }
        return out;
    }
    if(!padRest[side]&&rubberHit.shape!=Pad::Quiet){
        padRest[side]=144;
        return rubberHit;
    }
    if(contact)return {};
    if(padRest[side]||l[Valve]>.007||l[Cut]>.007)return {};
    double roll=min(36.,l[WheelHz]),speed=min(44.,l[Speed]);
    // Reserve the crisp pad for the entry edge on a smooth wet road.
    // Repeated tone requests would restart before the previous ring ends.
    take(Pad::Tone,.17*l[Stones]+(crispMix?0.:.039)*l[Film],180.+1.8*speed,10,0,11.+roll,56);
    take(Pad::Tone,.28*l[Blocks],206.,14,0,min(122.,speed/.154),92);
    take(Pad::Tone,.57*l[Flutes]+.34*l[Grind],187.,16,0,41.,98.);
    // The short native tone itself can ring on for 60 ms. Do not
    // stack it continuously on the same thumb, even on a wet road.
    if(out.shape!=Pad::Quiet)padRest[side]=int(4.*mix(138.,72.,sat(speed/28.)));
    return out;
}
Display Synth::display()const{
    Display show;
    for(int i=0;i<4;i++){
        const auto& b=bands[i];
        auto& a=b.shock;
        auto& v=show.motion[i];
        v.detail=sat(max({a[Glazing],a[Limit],a[Clip]}));
        v.impulse=sat(*std::max_element(a.begin(),a.end()));
        v.level=sat(peaks[i]*.7);
        v.sharp=sat(.71+.19*v.detail);
        show.levels[i]=peaks[i];
        if(i<2){
            auto& p=pulse[i];
            if(p.tap)show.pedals[i]={p.tap.kind,sat(p.tap.gain)*smooth(rate*.095,rate*.021,p.age)};
        }
    }
    return show;
}

const char* example(double t){
    if(t<0||t>=demoTime)return "Test feedback";
    constexpr const char* names[]={
        "Left grip","Right grip","Left trackpad","Right trackpad",
        "LT   Brake travel","LT   ABS release","LT   ABS return","RT   Throttle travel",
        "RT   Traction cut","RT   Grip returning","Cobbles","Right curb",
        "Front grip limit","Rear slide","Left impact","Clips and glass"
    };
    return names[int(t*2)];
}
Scene exercise(double t,double last){
    Scene scene;
    if(t<0||t>=demoTime)return scene;
    scene.identify=t<2.;
    auto passed=[&](double when){return t>=when&&last<when;};
    for(int i=0;i<2;++i){
        double start=i?3.5:2.;
        auto& pedal=scene.pedals[i];
        if(passed(start+.04))pedal.add({Cue::Takeup,.63});
        if(passed(start+.245))pedal.add({Cue::Stop,1.});
        if(passed(start+1.423))pedal.add({Cue::Lift,.41});
        if(!i){
            for(int j=0;j<6;j++){
                if(passed(2.50+j*.155))pedal.add({Cue::Dump,.94-j*.033});
                if(passed(2.576+j*.155))pedal.add({Cue::Reapply,.54-j*.03});
            }
        }else for(int j=0;j<11;j++){
            if(passed(4.024+j*.072+j*j*.00096))
                pedal.add({j%3?Cue::LimitTorque:Cue::Reduce,1.-.05*j});
        }
    }
    for(int i=0;i<4;i++){
        auto& m=scene.tires[i];auto& l=m.level;
        bool left=!(i&1);
        double stamp=.5*((i+2)%4);
        if(passed(stamp+.072))m.hit(Bump,.86);
        if(passed(stamp+.231))m.hit(Clip,.63);
        if(scene.identify)continue;
        l[WheelHz]=9.;l[Speed]=18.;l[SlipSpeed]=7.;
        if(t>=5.&&t<5.5)l[Blocks]=.97;
        if(!left){
            auto when=front(i)?5.545:5.708;
            if(passed(when))m.hit(Bump,.93);
            if(passed(when+.074))m.hit(Rebound,.63);
        }
        if(t>=6.&&t<6.5&&front(i)){
            l[Steering]=smooth(6.43,6.,t);
            l[Edge]=smooth(6.,6.27,t);
        }
        if(t>=6.5&&t<7.&&!front(i)&&(left==(t<6.75)))l[Scrub]=1.;
        if(t>=7.){
            if(passed(7.042))m.hit(Strike,left?.97:.22);
            if(t<7.31)l[Flutes]=(left?.88:.21)*smooth(7.31,7.14,t);
            if(passed(7.514))m.hit(Clip,left?.94:.18);
            if(passed(7.602))m.hit(Glazing,left?.78:.4);
            if(passed(7.724)&&left)m.hit(Separation,.67);
        }
    }
    return scene;
}
} // namespace pg::touch
