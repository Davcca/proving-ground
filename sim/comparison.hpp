#pragma once
#include "experiment.hpp"
#include <array>
namespace pg {
// A read-only investigation of the same fork as the blind drive. All traces
// contain measured ticks. Sampling the cursor never advances the player's car.
struct Observation {
    double time,travel,offset;
    double load,link,toe,slip,fy,yawMoment,yawRate,rack,pressure,temperature;
    PoseSample pose;
};
struct Trace {
    Setup spec{};
    std::vector<State> keys;
    std::vector<Observation> data;
    uint64_t endHash=0;
    void coast(Car car,int ticks=0);
    int end()const{return int(data.size())-1;}
    Car restore(int tick)const;
    int peak()const;
};
struct Comparison {
    enum Series {Bypass,StrikeRun,HotClean,HotBent,ColdClean,ColdBent,Repaired,Count};
    enum Stage {Impact,AsRun,Matched,Repair,Stages};
    std::array<Trace,Count> lines;
    Car view;
    int stage=0,index=0;
    bool active=false,playing=false,ghost=true;
    double fraction=0;
    explicit Comparison(const Trial&);
    const Trace& left()const;
    const Trace& right()const;
    void select(int page);
    void seek(int tick);
    void advance(double elapsed);
    PoseSample reference()const;
    double recovery()const;
    V translation()const;
};
}

