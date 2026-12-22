#pragma once
#include "model.hpp"

namespace pg::builder {
// Session instruments only. A replay already contains all samples and
// wheel loads. Do not feed instrument state back into the dynamics.
struct Reading {
    int ticks=0,light=0,two=0,air=0;
    int wheel=-1;
    double peak=0.,body=0.,roll=0.,side=0.,entry=0.,exit=0.;
    double lateral=0.,yawTorque=0.,lateralImpulse=0.;
    int windFlight=0;
    void add(const Car& c,double deviation,double force,double torque,double flow);
    bool operator==(const Reading&)const=default;
};
struct Tally {
    unsigned crossed=0,between=0,passed=0,clean=0;
    unsigned tipped=0,hit=0;
    double longest=0.;
    std::array<double,count> travel{};
    int pins()const{return std::popcount(tipped);}
    int gates()const{return std::popcount(clean);}
    int drums()const{return std::popcount(hit);}
    bool operator==(const Tally&)const=default;
    void tick(const Car&);
};
struct Recovery {
    // Measured from the first loaded rear strip. Keep the response of the
    // last stroke for each bay, plus the total attempts and saves.
    struct Motion {
        unsigned number=0;
        double when=0.,speed=0.,yaw=0.,rate=0.,offset=0.,saved=0.;
        int steady=0;
        bool operator==(const Motion&)const=default;
    };
    std::array<Motion,count> at{};
    int last=-1,attempts=0,catches=0;
    bool operator==(const Recovery&)const=default;
    void tick(const Car&,double deviation);
};
struct Pass {
    enum State { Approach, Measuring, Completed, OffLine, Broken, Expired };
    State state=Approach;
    int section=0,peakSection=0,quiet=0,after=0;
    double position=0.,throttle=-1.,eight=-1.;
    bool onStand=false;
    Tally tally{};
    Recovery recovery{};
    Reading total{};
    std::array<Reading,count> at{};
    bool done()const{return state>=Completed;}
    bool stopped()const{return !done()&&quiet>=225;}
    void tick(const Car& c);
};
} // namespace pg::builder
