#pragma once
#include "pedals.hpp"
#include <span>

namespace pg::touch {
// The receiver worker owns the sensor window. Only aggregate values in
// GripResult cross into the user interface. No motion log is retained.
struct GripResult {
    enum class Phase { Hidden, Ready, Running, Complete, Interrupted };
    Phase phase=Phase::Hidden;
    static constexpr int pairs=6,total=4*pairs,minimum=4;
    struct Reading {
        double initial=0.,tail=0.;
    };
    struct Hand {
        Reading profile[2]{}; // Classic and Crisp, RMS acceleration in milli-g
        int accepted=0;
        bool usable()const{return accepted>=minimum;}
    };
    std::array<Hand,2> hands{};
    unsigned session=0;
    int count=0;
    bool running()const{return phase==Phase::Running;}
    bool open()const{return phase!=Phase::Hidden;}
    void interrupt(){if(running())phase=Phase::Interrupted;}
};
struct GripPulse {
    int side;
    bool crisp;
    Cue cue;
};
class GripCheck {
    struct Frame {
        double host=0.,device=0.;
        V accel{};
    };
    static constexpr int history=96;
    std::array<Frame,history> ring{};
    int size=0,head=0;
    uint32_t previous=0;
    double device=0.,due=0.,sent=-1.,level=0.;
    std::array<GripResult::Reading,GripResult::total> values{};
    GripResult::Reading measure(double at)const;
    void finish();
    void erase();
public:
    GripResult result{};
    static constexpr double strength=.52;
    // Two pairs of each click per hand. Reverse both order and leading
    // profile so grip, waveform and elapsed time are not confounded.
    static constexpr GripPulse step(int i){
        int pair=i/2, block=pair/2;
        int hand=(pair%2)^(block%2);
        bool crisp=bool((i%2)^(block%2)^hand);
        Cue cue=block%3==0?Cue::Stop:block%3==1?Cue::Takeup:hand?Cue::Reduce:Cue::Dump;
        return {hand,crisp,cue};
    }
    void begin(unsigned session,double now,double gain);
    void cancel();
    void sample(double host,std::span<const uint8_t> bytes);
    bool ready(double now);
    void written(double at);
    GripPulse pulse()const{return step(result.count);}
    double gain()const{return level;}
};
} // namespace pg::touch
