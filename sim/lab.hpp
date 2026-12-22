#pragma once
#include "launch.hpp"
#include "sensors.hpp"
#include "overlap.hpp"
#include "replay.hpp"
#include <atomic>
namespace pg {
struct SolveProgress {
    std::atomic<bool> cancel{false};
    std::atomic<int> percent{0};
    bool update(int i,int n){
        percent.store(int(100.*i/max(1,n)),std::memory_order_relaxed);
        return !cancel.load(std::memory_order_relaxed);
    }
};
struct ImpactReading {
    double ms=0,speed=0,load=0,travel=0,permanent=0,work=0,deltaV=0;
    int point=-1,touched=0,broken=0;
    double internal=0,innerSet=0,stored=0,padSet=0,viscous=0;
    int member=-1,shed=0,dislodged=0,shafts=0;
    double movement(bool structure)const{return structure?internal:travel;}
    int deepest(bool structure)const{return structure?member:point;}
};
// All readings are in vehicle coordinates relative to the first sample in
// the clip. This keeps older dents out of a second impact's measurements.
struct Gauge {
    V shift{},set{};
    double travel=0,work=0,impulse=0,load=0,linkLoad=0,bearingLoad=0,bearingImpulse=0;
    int lost=0,link=-1;
};
struct GaugeTrace {
    int id=-1,peakOffset=0,peakForce=0,firstContact=-1,peakBearing=0,firstBearing=-1;
    int joint=-1,release=-1,loaded=-1;
    std::vector<Gauge> samples;
    explicit operator bool()const{return id>=0;}
    bool internal()const{return joint>=0||firstContact<0;}
    int peak(bool interfaces)const{return interfaces?peakBearing:peakForce;}
    double force(int k,bool interfaces=false)const{return interfaces?samples[k].bearingLoad:
        internal()?samples[k].linkLoad:samples[k].load;}
};
// A short 500 Hz window has a full working state for every tick. Scrubbing
// therefore has no path dependence and never advances the player's car.
struct ImpactClip {
    Setup spec{};
    Instruments signals{};
    Intrusion intrusion{};
    std::vector<State> frames;
    std::vector<ImpactReading> trace;
    int peakForce=0,peakOffset=0,peakStructure=0,first=0,last=0;
    double zero=0,kmh=0,angle=0;
    V at{},normal{};
    int object=-1,point=-1;
    bool fromDrive=false;
    bool ground()const{return point>=0&&object==-1;}
    int end()const{return int(trace.size())-1;}
    double forceMax()const{return trace[peakForce].load;}
    int peak(bool structure)const{return structure?peakStructure:peakOffset;}
    double travelMax(bool structure=false)const{return trace[peak(structure)].movement(structure);}
    struct PanelEvent {int frame;const char* name;double ms;};
    std::vector<PanelEvent> events(Panel id)const;
    Pose frame(int k)const{
        const auto& a=frames[k];
        return {a.body.p-a.body.r*carriedMass(spec.load,a.shell.impactFrame).center,a.body.r};
    }
    Gauge gauge(int id,int index)const;
    GaugeTrace probe(int id,int joint=-1)const;
    bool exportData(const fs::path& path,int gauge=-1,int joint=-1)const;
    bool preset(Launch test,Setup setup={},SolveProgress* progress=nullptr);
    bool captured(const Recording& run,const State& impact,SolveProgress* progress=nullptr,double onset=-1.);
private:
    friend struct ImpactLab;
    void analyse(double expected);
};
struct ImpactLab {
    int index=0;
    double fraction=0,rate=.0625;
    bool playing=false;
    Launch launch{};
    Car view;
    ImpactClip clip;
    void preview(Launch task,const Setup& cfg,const Car* drive);
    bool prepare(Launch task,const Setup& cfg,SolveProgress* progress=nullptr);
    bool capture(const Recording&,const State&,SolveProgress* progress=nullptr,double onset=-1.);
    void seek(int k);
    void advance(double elapsed);
    void play();
    int end()const{return clip.end();}
    const ImpactReading& current()const{return clip.trace[index];}
};
}
