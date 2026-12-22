#pragma once
#include "site.hpp"

namespace pg {
struct Car;
namespace soil {
// The bed is above an undeformable floor. Store the depression of each
// vertex in 10 micrometre steps. Negative values are displaced shoulders.
// Fixed-size integer storage also keeps checkpoint copies deterministic.
constexpr int rate=8,cols=int(builder::length)*rate,rows=int(2*builder::half)*rate;
constexpr double pitch=1./rate,quantum=.00001,cellVolume=pitch*pitch*quantum;
constexpr double south=builder::center-builder::half;
constexpr int count=builder::count,capacity=cols*rows;
constexpr int maxBerm=4000;
constexpr bool loose(Surface m){
    return m==Surface::Snow||m==Surface::Mud||m==Surface::Gravel;
}
inline bool bed(const Road& r,V p){
    auto& t=r.track;
    return t.near(p)&&t.bays[t.index(p.x)].yields();
}
inline bool uses(const builder::Track& track){
    if(!track.enabled)return false;
    for(auto& b:track.bays)if(b.yields())return true;
    return false;
}
// The same southwest to northeast diagonal is used by the tire, body,
// material readout, and Metal mesh. x and y are local to one tray.
template<class F> double onGrid(double x,double y,F value){
    x=clamp(x*rate,0.,double(cols));y=clamp((y+builder::half)*rate,0.,double(rows));
    int i=min(cols-1,int(x)),j=min(rows-1,int(y));
    double u=x-i,v=y-j;
    auto a=value(i,j),b=value(i+1,j+1);
    if(u>=v)return (1.-u)*a+v*b+(u-v)*value(i+1,j);
    return (1.-v)*a+u*b+(v-u)*value(i,j+1);
}
struct Tile {
    std::array<int16_t,capacity> cells{};
    bool operator==(const Tile&)const=default;
    static constexpr int id(int x,int y){return x+y*cols;}
    int get(int x,int y)const{
        if(x<0||y<0||x>=cols||y>=rows)return 0;
        return cells[id(x,y)];
    }
    double depth(double x,double y)const;
    double vertex(const builder::Bay& b,int x,int y)const;
    double height(const builder::Bay& b,double x,double y)const;
};
struct Track {
    float depth=0,packing=0,loss=0;
    bool operator==(const Track&)const=default;
};
struct Bed {
    std::array<Tile,count> tiles{};
    std::array<Track,4> tires{};
    uint64_t pressed=0,moved=0;
    uint32_t touched=0;
    int16_t deepest=0,highest=0;
    bool operator==(const Bed&)const=default;
    double depression(V p)const;
    double height(const Road& r,V p)const;
    V normal(const Road& r,V p,double halfSpan=.06)const;
    void condition(const Road& road,V p,Material& mat)const;
    bool valid(const Road& road)const;
    double settledLitres()const{return 1000.*cellVolume*double(pressed-moved);}
};
void settle(Car& car,double dt);
} // namespace soil
} // namespace pg
