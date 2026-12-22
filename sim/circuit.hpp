#pragma once
#include "replay.hpp"
#include <optional>

namespace pg::circuit {
constexpr int gates=24;
struct Section {
    int first=0,width=8;
    int last()const{return first+width;}
    bool valid()const{
        return (width==8||width==4||width==1)&&first>=0&&first<=gates-width&&first%width==0;
    }
    bool operator==(const Section&)const=default;
};
struct Mark {
    int ticks=-1;
    int position=-1; // Input count including idle time and any discarded blocks.
    double speed=0;
    int off=0;
    bool reached()const{return ticks>=0;}
    double time()const{return ticks*spec::tick;}
};
using Marks=std::array<Mark,gates+1>;
inline int duration(const Marks& m,Section s){
    auto a=m[s.first],b=m[s.last()];
    return !a.reached()||!b.reached()?-1:b.ticks-a.ticks;
}
struct Reading {
    double distance=0,time=0,speed=0;
    float throttle=0,brake=0;
};
std::optional<Reading> read(const std::vector<Reading>& path,double distance);
struct Difference {
    double seconds=0,speed=0;
    bool available=false;
};
struct Target {
    Section section;
    Marks splits{};
    Ghost ghost;
};
// No changes to the on-disk best lap. At launch reconstruct its split
// times from adjacent poses. Practice can instead use the exact tick of
// each gate crossing, retained for the duration of a visit.
struct Clock {
    Section range{0,gates};
    Marks actual{},reference{};
    std::vector<Reading> path,lineTrace;
    Difference delta{};
    int recent=0,phase=0;
    bool staged=false;
    void begin(const Ghost& ghost,Section span={0,gates},const Marks* exact=nullptr);
    void compare(double course,int next,double seconds,double speed,Controls input);
    void pass(int index,Mark point);
    bool available(Section span,const Recording& run)const;
    Target crop(Section span,const Recording& run)const;
    Section suggest()const;
};
}
