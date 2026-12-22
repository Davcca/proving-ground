#pragma once
#include "haptics.hpp"
#include <span>

namespace pg::touch::triton {
// Steam Controller (2026) USB output reports. These identifiers must
// never be used in a feature report. Input reports include the ID byte.
using Bytes=std::span<const uint8_t>;
constexpr uint16_t vendor=0x28de,wired=0x1302,puck=0x1304;
constexpr int block=packetSamples;
constexpr double period=double(block)/rate;
// A receiver waits for several packets before a cold grip can move.
// Only shorten the two opening intervals on the measured Puck path.
// The sample rate and the contents of the three blocks stay unchanged.
struct Startup {
    int remaining=0;
    double first=0.;
    void begin(bool receiver){remaining=receiver?3:0;first=0.;}
    double after(double sent,double normal){
        if(!remaining)return normal;
        if(remaining==3)first=sent;
        return --remaining?sent+.00205:sent+period;
    }
};
// The receiver buffers the grip stream. A short 100 Hz pad note
// peaked about 23 ms earlier in the motion traces. Only delay the
// accent. The original pad click has its own, shorter offset.
struct Accent {
    Pad cue{};
    double stroke=0.;
    bool shifted=false;
    explicit operator bool()const{return cue.shape!=Pad::Quiet;}
    static constexpr double reserve=.0023;
    static bool shaped(Pad p){return p.shape==Pad::Snap||p.shape==Pad::Tone;}
    static constexpr double latest(bool shifted,bool shaped=true){
        return (shifted?(shaped?4.:2.):1.)*period-reserve;
    }
    double deadline()const{return stroke+latest(shifted,shaped(cue));}
    bool mature(double now)const{
        // Check elapsed time, not packet count. At startup the first
        // three packets are much closer together than in a running stream.
        return now>=stroke+(shifted&&shaped(cue)?2.5*period:0.);
    }
    bool ready(double now,double nextPacket)const{
        return *this&&mature(now)&&now<=deadline()&&nextPacket-now>reserve;
    }
    bool retry(double now,double nextPacket)const{
        // Receiver low-water feedback can move the next stereo write
        // forward. Leave it priority and retry only inside this window.
        return shifted&&max(now,nextPacket)+reserve<=deadline();
    }
};
struct PadDelay {
    Accent pending{};
    Accent advance(Pad tick,double stroke,bool receiver,const Startup& opening,uint64_t& skipped){
        if(tick.shape==Pad::Quiet&&pending&&!pending.mature(stroke))return {};
        Accent due=pending;
        pending={};
        if(tick.shape==Pad::Quiet)return due;
        // A new physical stop supersedes a weaker pending take-up click.
        if(due)++skipped;
        if(!receiver||(opening.remaining&&!Accent::shaped(tick)))return {tick,stroke,false};
        pending={tick,stroke,true};
        return {};
    }
};
// An accent belongs to one stereo grip packet. Pedals always have first
// call on both slots. If a quiet-side echo would accompany a strong
// one-wheel strike, leave the opposite trackpad silent.
struct Accents {
    PadDelay queue[2]{};
    bool wheels=false;
    bool waiting(int i)const{return bool(queue[i].pending);}
    // On the Puck, the trackpad peak leads the grip by about 23.5 ms.
    // A stereo write takes about 1.8 ms. When a shaped note is coming
    // due, start just that write a little sooner to leave time for it.
    // Keep the sample clock unchanged and the next interval anchored.
    double packetTime(double scheduled,double previous,const Startup& opening)const{
        if(opening.remaining)return scheduled;
        double when=scheduled;
        for(const auto& q:queue){
            const auto& a=q.pending;
            if(!a||!a.shifted||!Accent::shaped(a.cue))continue;
            double elapsed=scheduled-a.stroke;
            if(elapsed<period*2.7||elapsed>4.*period)continue;
            when=min(when,max({scheduled-.00161,previous+.0053,a.stroke+.0206}));
        }
        return when;
    }
    std::array<Accent,2> pair(Synth& synth,double stroke,bool receiver,const Startup& opening,
                              uint64_t& skipped,uint64_t& wheelSkipped){
        bool pedal=synth.urgent(0)||synth.urgent(1);
        if(pedal&&wheels){
            for(auto& q:queue)if(q.pending){q={};++wheelSkipped;}
        }
        bool priority=pedal||(!wheels&&(waiting(0)||waiting(1)));
        Pad note[2]{};
        for(int i=0;i<2;++i){
            if(synth.urgent(i))note[i]=synth.takePad(i);
            else if(synth.frontHit(i)){
                Pad attack=synth.takePad(i);
                if(!priority)note[i]=attack;
                else if(attack.shape!=Pad::Quiet)++wheelSkipped;
            }
        }
        wheels=!priority;
        if(wheels){
            for(int i=0;i<2;++i)if(note[i].level<.48*note[1-i].level)note[i]={};
        }
        std::array<Accent,2> due{};
        for(int i=0;i<2;++i)
            due[i]=queue[i].advance(note[i],stroke,receiver,opening,wheels?wheelSkipped:skipped);
        return due;
    }
};
struct Report {
    std::array<uint8_t,64> data{};
    int length=0;
    bool valid()const;
};
struct Axes {
    double stick=0,gas=0,brake=0;
    bool click[2]{};
    bool read(Bytes report);
};
// Learn the electrical resting band once from a quiet stick. No temporal
// filtering, and no loss of full scale from subtracting the center bias.
struct Neutral {
    double lo=0,hi=0;
    int observations=0;
    void observe(double x);
    double center(double x)const;
};
// Host timestamps stay in the input layer. Only the resulting commands
// at the fixed physics ticks enter recordings and deterministic playback.
struct History {
    struct Sample {
        double when=0.,centered=0.;
        Axes axes{};
    };
    static constexpr unsigned capacity=256;
    std::array<Sample,capacity> points{};
    unsigned next=0,size=0;
    double readAt=0.;
    void add(double when,const Axes& axes,double centered);
    const Sample* at(double age)const;
};
inline double endpoint(double axis,double os){
    return abs(os)>=.99999&&axis*os>.94?os:axis;
}
// A macOS full-scale reading can confirm a short physical stop on the
// latest report. It cannot turn a previous 95% sample into full lock.
// Allow the same electrical tolerance as the centered stick only when
// the gate actually falls short. Native full-scale travel needs no help.
inline double recordedAxis(double value,double latest,double device){
    if(abs(latest)>=.99999||abs(value-latest)>.003)return value;
    return endpoint(value,device);
}
struct Acknowledgement {
    int channel=0;
    enum Status:uint8_t { Dropped=1, End=2, Low=4, High=8, Invalid=16, OK=32, Busy=64 };
    uint8_t flags=0;
    bool read(Bytes report);
};
bool supports(Bytes descriptor);
uint8_t encode(double sample);
Report start();
Report stop(unsigned accepted);
Report stereo(std::span<const Samples,block> samples);
Report note(int side,Pad signal,double trim);
Report quiet(int side);

// The scope keeps just the extrema of each 7.75 ms grip packet, the
// time of a pad accent and any new pedal cue. No input reports or
// motion data enter the display. All timestamps use one local clock.
struct SignalTrace {
    struct Hand {
        float low=0.,high=0.;
        Cue pedal=Cue::None;
        bool pad=false;
        void merge(const Hand& newer);
    };
    struct Packet {
        double at=0.;
        Hand side[2]{};
        bool crisp=true;
        void read(double time,const Report& wire,const Synth& synth,bool profile);
    };
    static constexpr int bins=160;
    static constexpr double window=1.6;
    using Plot=std::array<Packet,bins>;
    std::array<Packet,384> ring{};
    unsigned next=0,size=0;
    double now=0.;
    void add(Packet p);
    void clear(){next=size=0;now=0.;}
    Plot plot()const;
};
} // namespace pg::touch::triton
