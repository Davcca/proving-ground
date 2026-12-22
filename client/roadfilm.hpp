#pragma once
#include "replay.hpp"
#include <bit>
namespace pg::art {
// Approximate coverage on the lower bodywork. Inputs are the same 50 Hz
// contact tracks that produce the tire spray. This is display data only.
// Painting an earlier frame must never include a later rut or puddle.
struct Residue {
    double mud=0.,dust=0.,snow=0.,water=0.;
    bool operator==(const Residue&)const=default;
    double amount()const{return mud+dust+snow;}
    void collect(const Trail& t,double age,Weather sky){
        const auto m=t.material;
        const bool rain=sky==Weather::Rain||sky==Weather::Downpour;
        const bool rinse=m==Surface::Water||m==Surface::Wet;
        const bool grit=m==Surface::Rock||m==Surface::Gravel;
        if(!rinse&&!grit&&m!=Surface::Snow&&m!=Surface::Mud)return;
        // A spinning tire can throw material before the car moves.
        // Darkness includes the normal load and lateral scrub.
        const double travel=min(.82,norm(t.b-t.a));
        const double pickup=travel*t.darkness+.46*t.throwAmount;
        if(rinse){
            const double wash=sat((m==Surface::Water?.087:.012)*(travel+.55*t.throwAmount));
            mud*=1.-wash;dust*=1.-wash;snow*=1.-wash;
            water=max(water,smooth(0.,.39,travel+.13*t.throwAmount)*(1.-smooth(.18,8.,age)));
            return;
        }
        // Wind, rain and melt progressively remove older spray. A
        // smooth tail keeps the history bound invisible on a long drive.
        double retention=1.-smooth(36.,120.,age);
        if(rain)retention*=1.-smooth(1.,sky==Weather::Rain?44.:17.,age);
        if(m==Surface::Snow&&sky!=Weather::Snow)retention*=1.-smooth(14.,55.,age);
        const double dose=sat(retention*pickup*(grit?.014:m==Surface::Mud?.029:.034));
        mud=mix(mud,m==Surface::Mud?1.:0.,dose);
        dust=mix(dust,grit?1.:0.,dose);
        snow=mix(snow,m==Surface::Snow?1.:0.,dose);
        if(m==Surface::Mud)water=max(water,sat(pickup*3.1)*(1.-smooth(.24,16.,age)));
    }
};
using RoadFilm=std::array<std::array<Residue,4>,panelCount>;
inline RoadFilm roadFilm(const std::deque<Trail>& tracks,const State& state,Weather sky){
    RoadFilm film{};
    if(tracks.empty())return film;
    const auto now=state.tick;
    constexpr uint64_t span=60000; // Two minutes at 500 Hz.
    const auto start=now>span?now-span:0;
    auto first=std::lower_bound(tracks.begin(),tracks.end(),start,
        [](const Trail& t,uint64_t tick){return t.tick<tick;});
    const auto& frame=state.shell.impactFrame;
    uint32_t separated=0;
    std::array<double,panelCount> flight{};
    for(auto bits=frame.moving;bits;bits&=bits-1){
        int k=std::countr_zero(bits);
        if(auto release=frame.parts[k].free){
            separated|=1u<<k;
            flight[k]=state.clock-release;
        }
    }
    for(auto it=first;it!=tracks.end()&&it->tick<=now;++it){
        double age=(now-it->tick)*spec::tick;
        // Freeze the deposit pattern when the last mount fails. It can
        // still dry, but a later splash cannot paint a panel left behind.
        for(auto bits=separated;bits;bits&=bits-1){
            int k=std::countr_zero(bits);
            if(age+1.e-8<flight[k]){
                film[k]=film[0];separated&=~(1u<<k);
            }
        }
        film[0][it->wheel].collect(*it,age,sky);
    }
    for(int k=1;k<panelCount;k++)if(!frame.parts[k].free||(separated&(1u<<k)))film[k]=film[0];
    return film;
}
} // namespace pg::art
