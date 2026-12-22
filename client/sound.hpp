#pragma once
#include "model.hpp"
#include "tire_events.hpp"
#include "driving_sound.hpp"
#include "deck_events.hpp"
#include "apron.hpp"
#include "lane_objects.hpp"
#include <atomic>
#include <array>
namespace pg::audio {
// The callback always sees a complete mixer setting. Source controls
// are linear amplitude. Master volume belongs to the per-frame signal.
struct Mixer {
    enum Source { Tire, SurfaceNoise, Motor, Air, Body, Sources };
    std::array<uint8_t,Sources> level{100,100,100,100,100};
    uint8_t night=0,width=2;
    constexpr bool operator==(const Mixer&)const=default;
    bool valid()const{
        for(auto v:level)if(v>125)return false;
        return night<=1&&width<=2;
    }
    constexpr uint64_t pack()const{
        uint64_t u=night|(uint64_t(width)<<8);
        for(int i=0;i<Sources;i++)u|=uint64_t(level[i])<<(16+8*i);
        return u;
    }
    static constexpr Mixer unpack(uint64_t u){
        Mixer m;
        m.night=uint8_t(u);m.width=uint8_t(u>>8);
        for(int i=0;i<Sources;i++)m.level[i]=uint8_t(u>>(16+8*i));
        return m;
    }
};
static_assert(Mixer::Sources<=6);
static_assert(Mixer::unpack(Mixer{}.pack())==Mixer{});

// Snapshot published by the main loop, sampled at the beginning of each buffer.
// The audio callback never locks or touches the vehicle or its recording.
struct Mix {
    enum Lane {Master,Cabin,Velocity,FrontHz,RearHz,FrontLoad,RearLoad,LeftSkid,RightSkid,
        SlipPitchL,SlipPitchR,Wind,ThumpL,ThumpR,Impact,Metal,Grinding,Reverse,ABS,Rate,Crush,Ringing,Brittle,Clips,Inflator,Pan,
        VentL,VentR,SlideL,SlideR,Spindle,
        TravelL,TravelR,RollL,RollR,PavedL,PavedR,HardL,HardR,StoneL,StoneR,
        WetL,WetR,IceL,IceR,PowderL,PowderR,LooseL,LooseR,MudL,MudR,GrassL,GrassR,
        PackSnowL,PackSnowR,PackMudL,PackMudR,PackStoneL,PackStoneR,
        EdgeL,EdgeR,FrostL,FrostR,SnowSlipL,SnowSlipR,ShaleL,ShaleR,MudSlipL,MudSlipR,GrassSlipL,GrassSlipR,
        Rain,StrokeL,StrokeR,BladeSeat,PoolL,PoolR,AirL,AirR,
        RowsFL,RowsFR,RowsRL,RowsRR,PinsFL,PinsFR,PinsRL,PinsRR,LugsFL,LugsFR,LugsRL,LugsRR,
        RollerFL,RollerFR,RollerRL,RollerRR,RateFL,RateFR,RateRL,RateRR,PanFL,PanFR,PanRL,PanRR,
        FanLevel,FanHz=FanLevel+builder::count,FanPan=FanHz+builder::count,Count=FanPan+builder::count};
    enum Event {Release,Seat,Detent,Tear,Contact,Valve,Barrel,Pin,PinTip,Ball,Seam,KeyStop,SlabStop,Belt,Backing,Rupture,Thud,Events};
    using Hits=std::array<std::array<float,2>,Events>;
    Hits hits{};
    std::array<float,Count> v{};
    void addCompaction(const State&);
    float& operator[](int i){return v[i];}
    float operator[](int i)const{return v[i];}
};
Mix measure(const Car&,bool inside,double volume,double rate=1);
// Event edges come from consecutive simulation ticks, including during
// playback. No audio state belongs to the solver or its recording.
class Pickup {
    struct Part {
        V at{};
        uint32_t failed=0;
        bool loose=false,open=false,moving=false,broken=false,checked=false;
        double angle=0.,speed=0.,impulse=0.,sliding=0.,force=0.,knockAt=-1.;
    };
    std::array<Part,panelCount> previous{};
    struct Prop {
        V v{},spin{};
        double at=-1.;
    };
    struct Reflection {
        double at=0.;
        std::array<double,2> gain{};
        Mix::Event type{};
    };
    std::array<Prop,apron::total+builder::LaneObjects::slots> props{};
    std::array<Reflection,48> echoes{};
    bridge::Stops stops{};
    struct Lash {
        double prior=0.,stop=0.,seated=-1.;
        bool moving=false;
    };
    std::array<Lash,bundles::count> supports{};
    struct Patch {int plate=-1;double struck=-1.;};
    std::array<Patch,4> contact{};
    int queued=0;
    void looseSounds(const State& a,Pose frame,bool continuous,const builder::Track* track);
    std::array<double,4> pressure{},fired{};
    std::array<rolling::Impacts,4> casings{};
    std::array<bool,4> releasing{};
    uint64_t tick=0;
    double clock=0.;
    bool ready=false,read=false;
    Mix pending{};
    unsigned pressureTicks=0;
public:
    void sample(const Car& car){sample(car.state,car.frame(),&car.spec.road.track);}
    void sample(const State&,Pose,const builder::Track* track=nullptr);
    Mix take(const Car&,bool inside,double volume,double rate=1.);
    void clear(){if(ready)*this=Pickup{};}
};
class Synth {
    static_assert(std::atomic<float>::is_always_lock_free);
    static_assert(std::atomic<uint64_t>::is_always_lock_free);
    std::array<std::atomic<float>,Mix::Count> inbox{};
    std::array<std::atomic<uint64_t>,Mix::Events> edges{};
    std::atomic<unsigned> reset{};
    std::atomic<uint64_t> levels{Mixer{}.pack()},meter{};
    static constexpr uint64_t monitorBit=1ull<<63;
    // Callback-owned. Slider moves are de-zippered on the sample clock.
    std::array<double,Mixer::Sources+2> gain{};
    double crest=0.;
    bool initialized=false;
    bool sending=false;
    unsigned generation=0;
    struct Voice {
        const float* sound=nullptr;
        double cursor=0.,step=0.;
        std::array<float,2> gain{};
        Mixer::Source source=Mixer::Body;
    };
    static constexpr int length=16384;
    std::array<Voice,16> voices{};
    int playing=0;
    using Bank=std::array<std::array<float,length>,Mix::Events>;
    static const Bank& sounds();
    const Bank& samples;
    void collect(double scale,double speed,bool audible);
    void accents(double (&pair)[2]);
    Mix state{};
    uint32_t random=0x5ca7a63b;
    struct Channel {
        double low=0,wind=0,mids=0,treble=0,vibr=0,sub=0,old=0;
        double hp=0,tone=0,cabin=0,env=0,high1=0,high2=0;
        double drip=0,skin=0,glass=0,pane=0,blade=0,brush=0,rain=0;
        // Two states per damped resonator. Body, steel, glass and trim.
        std::array<double,7> position{},velocity{};
        double chip=0,click=0,fold=0;
    } filters[2];
    RoadVoice road[2]{{0x2d0b53b1u},{0xc483a707u}};
    DriveUnit motors[2]{};
    double phase[7+builder::count]{};
    struct TreadVoice {
        double clock=0.,muffle=0.,ring=0.,velocity=0.,strength=1.,pitch=1.,strikeAt=.5;
        unsigned random=0;
        double sample(double rows,double pin,double lug,double rate,double hz);
    };
    std::array<TreadVoice,4> rollingTires{};
public:
    Synth():samples(sounds()){}
    void publish(const Mix& m,Mixer balance={},bool monitor=false);
    std::array<float,2> peaks();
    void render(float* l,float* r,int count,double sampleRate);
};
}

