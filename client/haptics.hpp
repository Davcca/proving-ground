#pragma once
#include "pedals.hpp"
#include "deck_events.hpp"
#include "tirefeel.hpp"
#include "tire_events.hpp"
#include <memory>
#include <span>

namespace pg::touch {
// The pickup runs on the fixed physics clock. A controller has its own
// sample clock. A frame crossing preserves shocks as well as mean loads.
constexpr int rate=4000, traceLength=64, packetSamples=31;
enum Signal { Tread, Stones, Blocks, Film, Steering, Edge, Scrub, Spin, Valve, Cut, DriveTone,
              Regen, Grind, Flutes, Flat, PackSnow, PackMud, PackStone, WheelHz, Speed, SlipSpeed, ShaftHz, SlipHz, PatchLoad, Skid, SlipDepth, Count };
enum Attack { Bump, Rebound, Limit, Shift, Strike, Clip, Glazing, Separation, Splash, DeckStop, AirLoss, TireBeat, AirPush, Attacks };
enum Group { Master, RoadFeel, Tires, Travel, Body, Drive, Pads, Triggers, Groups };
constexpr const char* labels[Groups]={"Strength","Road surface","Tire slip","Steering and suspension",
                                     "Crashes and panels","Motors and regen","Trackpads","Trigger feedback"};
struct Settings {
    std::array<int,Groups> percent{85,85,100,100,100,65,90,110};
    bool crisp=true;
    double triggerGain()const{return .0001*clamp(percent[Master],0,150)*clamp(percent[Triggers],0,150);}
    bool operator==(const Settings&)const=default;
};
using Levels=std::array<double,Count>;
using Hits=std::array<double,Attacks>;
using Samples=std::array<float,4>;
struct CornerMix {
    Levels level{};
    Hits attack{};
    void hit(Attack type,double intensity){attack[type]=max(attack[type],sat(intensity));}
};
// The first two channels are front left and front right. The other
// two are the rear tires. Do not mix left and right when folding down.
struct Scene {
    std::array<CornerMix,4> tires{};
    Pedals pedals{},travel{};
    // Unlike the strongest tap since the previous read, this describes
    // only the latest state of pressure and withheld torque.
    Pedals effort{};
    std::array<Samples,traceLength> trace{};
    int count=0;
    bool identify=false,crisp=true;
    void append(Samples x);
    void combine(const Scene& newer);
    void scale(const Settings& knobs);
    double peak()const;
};
class Pickup {
    struct Memory {
        double vertical=0,slow=0,torque=0,impact=0,lastPressure=1,delivery=1;
        double edgeLevel=0.;
        bool lost=false,shallow=false;
        double entry=-1.;
        rolling::Impacts casing;
    } last[4]{};
    Intervention control[2]{};
    struct Latch {
        uint32_t failed=0;
        bool free=false,strap=false,open=false;
    } latch[panelCount]{};
    std::array<float,int(Pane::Count)> panes{};
    uint64_t tick=0;
    int gear=0;
    double clock=0,impulse=0,crushed=0,friction=0;
    double received=0.,bearing=0.;
    V firstMoment{};
    bool locked=false,ready=false;
    bridge::Stops stops{};
    struct Gust {double last=0.,low=0.,high=0.;bool held=false;} jet[2]{};
    Scene pending{};
public:
    void sample(const Car& car){sample(car.state,car.frame(),&car);}
    void sample(const State& state,Pose frame,const Car* car=nullptr);
    // The trigger responds to contact at the tires. The dashboard's
    // general ABS flag can also include a reduction in regeneration.
    double demand(int side)const{
        double depth=0.;
        for(const auto& wheel:pending.tires)
            depth=std::max(depth,wheel.level[side?Cut:Valve]);
        return depth;
    }
    Scene take();
    void clear(){*this=Pickup{};}
};

// A short exercise on an isolated car, using the driving controller
// and the same intervention pickup. Does not advance the player's tape.
class PedalTrial {
    std::unique_ptr<Car> car;
    Pickup pickup;
    double since=-1.,last=-1.;
    bool armed=false,manual=false;
    int waiting=-1;
    Pedals pending{};
    std::array<double,2> stops{};
    std::array<Levels,4> rubber{};
    void start(int index,double now);
public:
    static constexpr int bins=180,ticksPerBin=10,limit=bins*ticksPerBin;
    int side=-1,ticks=0;
    bool tires=false;
    double slip=0.;
    double speed=0.,reduction=0.,steer=0.,rack=0.;
    TireReadout::Phase condition=TireReadout::Rolling;
    std::array<TireReadout::Phase,bins> grip{};
    std::array<float,bins> history{};
    std::array<bool,bins> pulse{};
    std::array<int8_t,bins> lock{};
    bool complete()const{return ticks==limit;}
    void clear(){if(last>=0.)*this=PedalTrial{};}
    void update(double brake,double throttle,double now,double input=0.,bool tireTest=false);
    Scene take(){
        Scene m;
        if(tires){
            if(side>=0&&!complete())for(int i=0;i<4;i++)m.tires[i].level=rubber[i];
            return m;
        }
        m.pedals=pending;
        if(side>=0&&!complete())m.effort[side]=Intervention::onset(side,reduction);
        for(int i=0;i<2;++i)m.tires[i].attack[Limit]=stops[i];
        pending={};stops={};
        return m;
    }
};

struct Pad {
    enum Shape { Quiet, Tone, Sweep, Click, Snap } shape=Quiet;
    double level=0,freq=0,end=0,modulation=0,depth=0;
    int milliseconds=0;
    // At 100 Hz, 1.5 cycles excite the pad at the front of the stroke
    // and substantially cancel the measured rebound at the back.
    static Pad snap(double gain){return {Snap,gain,100.,0.,0.,0.,15};}
    bool click()const{return shape==Click||shape==Snap;}
};
struct Motion {
    double level=0,sharp=0,impulse=0,detail=0;
};
struct Display {
    // Meters are generated signal levels, not actuator measurements.
    Samples levels{};
    std::array<Motion,4> motion{};
    Pedals pedals{};
};
class Synth {
    struct Osc {
        double cycle=0;
        double wave(double hz);
    };
    struct Bell {
        double x=0,y=0;
        double excite(double input,double frequency,double decay);
    };
    struct Band {
        Levels value{};
        Hits shock{};
        std::array<int,Attacks> age{};
        // A stronger hit can arrive before the first has come to rest.
        // Accumulate finite strokes at their own offsets in the stream.
        std::array<double,224> strokes{};
        unsigned cursor=0;
        double transient=0.;
        int emphasis=0;
        double fast=0,slow=0,dc=0,out=0,dust=0;
        double compact=1.,pulseGain=0.;
        std::span<const int16_t> grain{};
        int grainStep=0,unloaded=0;
        double settle(const Levels&,int id,double noise);
        Osc wheel,motor,asphalt,cobble;
        Bell body,rim,tap,gravel,slip,sheet;
        uint32_t seed=0;
        void excite(Attack type,double intensity,bool crisp,int offset);
        double step(const Levels&,double shockInput,int id);
    };
    // One finite contact at a time in each hand. Both axles feed its
    // timing and level. The front also has a separate trackpad route.
    struct TireVoice {
        enum Kind { Approach, Wash, Loose, SpinUp, Lock, Hook };
        Kind wanted=Approach;
        double level=0.,depth=0.,frequency=0.,fore=0.,support=0.,lostFront=0.;
        double cycle=1.,stepSize=1.,volume=0.,initial=0.,lastFront=0.;
        bool active=false,sliding=false,approaching=false;
        int age=rate,rest=0,padAge=rate,settled=0;
        uint32_t random=0;
        std::span<const int16_t> wave{};
        Pad pad{};
        void follow(const Levels& front,const Levels& rear);
        bool advance();
        bool together(const TireVoice& other)const;
        double step(bool due,double occupied,double stereo,bool crisp);
    };
    std::array<TireVoice,2> rubber{};
    std::array<Band,4> bands{};
    std::array<CornerMix,4> target{};
    std::array<CornerMix,2> pads{};
    struct Pulse {
        Tap tap{},next{},effort{};
        bool crisp=true,nextCrisp=true;
        int fresh=0;
        bool owed=false;
        int age=0;
        double duck=0;
        Pad pad{};
        // Keep the remaining waveform independent of the latest
        // unplayed request. Several HID updates can share one packet.
        std::array<double,129> command{};
        int played=0,length=0;
        void start();
        double step();
    };
    std::array<Pulse,2> pulse{};
    std::array<int,2> padRest{};
    std::array<bool,2> wheelOnset{};
    Samples peaks{};
    std::array<Samples,traceLength> history{};
    Samples prev{},next{};
    unsigned read=0,queued=0,phase=0;
    bool identify=false,crispMix=true;
public:
    Synth();
    void feed(const Scene& frame);
    void trigger(int side,Tap tap,bool crisp=true);
    bool urgent(int side)const{return pulse[side].pad.shape!=Pad::Quiet;}
    Tap stroke(int side)const{return urgent(side)?pulse[side].tap:Tap{};}
    bool frontHit(int side)const{return wheelOnset[side];}
    bool crispPulse(int side)const{return pulse[side].crisp;}
    bool waiting(int side)const{return bool(pulse[side].next)||pulse[side].owed;}
    int strokeAge(int side)const{return pulse[side].age;}
    void render(Samples* out,int frames);
    Pad takePad(int side);
    Display display()const;
    void clear(){*this=Synth{};}
};
// A short isolated exercise, selected explicitly in the setup menu.
constexpr double demoTime=8.;
const char* example(double t);
Scene exercise(double t,double last);
} // namespace pg::touch
