#pragma once
#include "launch.hpp"
namespace pg {
struct ImpactClip;
constexpr int stationLimit=9;
constexpr int channelLimit=3+stationLimit;
struct PulseSample {
    double g=0,kN=0,cross=0;
    std::array<double,stationLimit> local{};
    double operator[](int channel)const{return channel==0?g:channel==1?kN:channel==2?cross:local[channel-3];}
    PulseSample operator+(const PulseSample& b)const{
        PulseSample out{g+b.g,kN+b.kN,cross+b.cross};
        for(int i=0;i<stationLimit;++i)out.local[i]=local[i]+b.local[i];
        return out;
    }
    PulseSample operator*(double k)const{
        PulseSample out{g*k,kN*k,cross*k};
        for(int i=0;i<stationLimit;++i)out.local[i]=local[i]*k;
        return out;
    }
};
struct Pickup {
    int number=0,axis=0; // 0 forward reversed, 1 right, 2 down
    const char* name=nullptr;
    V at{};
    int point=-1;
    Shape field{};
    V position(const ImpactFrame& f)const;
    double reading(const State& a,const State& b,V before,V after)const;
};
struct PulseStats {
    double peak=0,at=0,area=0,mid=0,rms=0;
};
struct Pulse {
    // Each entry is centred in a 2 ms integration bin. The 10 bins before
    // and after the comparison interval are filter guard bands.
    static constexpr int bins=120,begin=10,end=110;
    std::array<PulseSample,bins> binsRaw{},filtered{};
    std::array<PulseStats,channelLimit> stats{};
    static constexpr double ms(int i){return (i-begin)*2.+1.;}
    void finish();
    PulseSample sample(double ms)const;
};
struct WallPair {
    WallGrid model{},record{};
    void add(const WallPair& other,double scale);
};
struct WallHistory {
    // Raw force and filtered force in kN. Cumulative impulse in N s, at
    // the left boundary of each bin, limited to 0..200 ms after contact.
    std::vector<WallPair> raw,filtered,impulse;
    static bool usable(int cell);
    void read(const ImpactClip&);
    WallPair sample(double ms,bool cumulative)const;
    explicit operator bool()const{return !raw.empty();}
};
struct PoleSlice {
    std::array<double,PoleGrid::cells> model{},record{};
    std::array<float,PoleGrid::size> print{};
    void add(const PoleSlice& s,double f);
};
struct PoleHistory {
    // Signed reactions are projected on the nominal side-test direction
    // or the direction of the total model impulse for a custom launch.
    // The print is separately integrated normal force on the cylinder.
    V axis{};
    bool measured=false;
    std::vector<PoleSlice> raw,filtered,impulse;
    void read(const ImpactClip&);
    PoleSlice sample(double ms,bool cumulative)const;
    explicit operator bool()const{return !raw.empty();}
};
struct Instruments {
    Study study=Study::None;
    Pulse model{},record{};
    double mass=0,cg=0;
    std::array<Pickup,stationLimit> instruments{};
    int count=3;
    const Pickup* station(int channel)const{
        return channel<3||channel>=count?nullptr:&instruments[channel-3];
    }
    WallHistory wall;
    PoleHistory pole;
    void read(const ImpactClip& clip);
    explicit operator bool()const{return study!=Study::None;}
    const char* channel(int id)const;
    double difference(int id)const;
};
}

