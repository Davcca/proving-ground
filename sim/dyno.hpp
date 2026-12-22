#pragma once
#include "model.hpp"
#include <vector>
#include <filesystem>

namespace pg::dyno {
// Four linked drums. The optional flywheel adds inertia on the same
// shaft. No motor in the stand can push the car or spin up the wheels.
enum class Mode { Sweep, Manual, Hold, Count };
struct Setup {
    Mode mode=Mode::Sweep;
    Motors motors=Motors::Both;
    bool traction=true,abs=true,regen=true;
    int speed=160,mass=1900,grade=0,charge=80,pack=25;
    bool operator==(const Setup&)const=default;
    bool valid()const;
};
struct Strap {
    V at{},anchor{};
    double rest=0.,tension=0.;
};
struct Stand {
    std::array<Strap,4> ties{};
    double mass=0.,target=0.,grade=0.;
    double speed=0.,travel=0.,energy=0.,absorbed=0.,resistance=0.,impulse=0.;
    std::array<double,2> axleJ{},shaftOmega{};
    double shaftJ=0.,returnedJ=0.,slipJ=0.;
    double kinetic()const{return .5*mass*speed*speed;}
    void attach(const Car&,const Setup&);
    void restrain(Car&,BodyLoad&);
    void integrate(Car&,double h);
};
enum class Stage { Ready, Pull, Hold, Lift, Brake, Manual, Finish, Stopped };
struct Sample {
    double clock=0.,kmh=0.,power=0.,brake=0.,pack=0.,shaft=0.,contact=0.,pull=0.,load=0.;
    std::array<double,2> axle{},motor{},rpm{},heat{},torque{};
    double voltage=0.,amps=0.,cell=0.,charge=0.,disc=0.,slip=0.,grip=0.,abs=0.,traction=0.;
    double packMean=0.,shaftMean=0.,contactMean=0.,forceMean=0.;
    double restraint=0.,grade=0.,demand=0.,travel=0.,stored=0.,loss=0.,tireLoss=0.;
    bool operator==(const Sample&)const=default;
};
struct Stats {
    double net=0.,returned=0.,shaft=0.,peakSpeed=0.,tireHeat=0.;
    int first100=-1,limitAt=-1,topPack=-1,topWheel=-1,topShaft=-1,topForce=-1;
    int inBand=0,miss=0,streak=0,longest=0;
};
struct Run {
    static constexpr int limit=120*500,window=50;
    static constexpr int sections=5,sectionTicks=4*500,holdTicks=sections*sectionTicks;
    Setup setup{};
    Stand rig{};
    Stats stats{};
    Stage stage=Stage::Ready;
    int since=0,settled=0;
    std::vector<Sample> samples;
    // Timestamp at the first positive crossing of each whole km/h.
    // Later braking or bouncing off the load brake cannot erase a point.
    std::vector<int> crossing;
    int crossed()const{return int(crossing.size())-1;}
    std::array<double,4> sum{};
    void reset(Car&,const pg::Setup&,const Setup&);
    bool step(Car&,double accelerator=0.,double brake=0.);
    int ticks()const{return int(samples.size());}
    bool done()const{return stage>=Stage::Finish;}
    int holdAt()const{return stats.limitAt<0?0:clamp(ticks()-stats.limitAt,0,holdTicks);}
    int gradeAt(int tick)const;
    int targetAt(int tick)const;
    double score()const{return 100.*stats.inBand/holdTicks;}
    bool csv(const std::filesystem::path&)const;
};
} // namespace pg::dyno
