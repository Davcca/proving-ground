#pragma once
#include "model.hpp"

namespace pg::touch {
// Two independent, momentary control paths. Indices always refer to
// brake (left) and throttle (right), even on a split-friction surface.
enum class Cue { None, Takeup, Stop, Lift, Dump, Reapply, Pump, Reduce, LimitTorque, Bite };
struct Tap {
    Cue kind=Cue::None;
    double gain=0;
    explicit operator bool()const{return kind!=Cue::None&&gain>0.;}
    void add(Tap x){if(x.gain>gain)*this=x;}
    bool intervention()const{return kind>=Cue::Dump;}
};
using Pedals=std::array<Tap,2>;
// Sample at HID report time. A very fast squeeze across both thresholds
// creates a single stop. Never send a synthetic press on focus or reconnection.
class Trigger {
    bool ready=false,pressed=false,seated=false,fast=false;
    double previous=0,time=0,last=-1,full=-1,anchor=0,motion=-1;
public:
    Tap update(double value,bool click,double now);
    double movedAt()const{return motion;}
};
// Updated with each solved car state. An onset and recovery can both fall
// between display frames. Keep the more salient one when that happens.
class Intervention {
    double phase=0,last=-1;
    bool falling=false,rising=false,working=false;
public:
    static Tap onset(int side,double amount);
    Tap sample(int side,double amount,bool reducing,bool restoring,double dt,double now);
};
} // namespace pg::touch
