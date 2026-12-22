#pragma once
#include "site.hpp"

namespace pg {
// A setup change fits a whole axle. The ordinary road tire is code zero,
// including in drives recorded before tire selection was available.
enum class Compound : uint8_t { Road, Winter, Studded, Trail, Track, Count };
struct TireSet {
    Compound front=Compound::Road,rear=Compound::Road;
    static constexpr TireSet all(Compound t){return {t,t};}
    constexpr Compound wheel(int i)const{return i<2?front:rear;}
    constexpr bool matched()const{return front==rear;}
    constexpr bool valid()const{return front<Compound::Count&&rear<Compound::Count;}
    // The comparison dial lists the five complete sets first, then
    // mixed sets in front / rear order. Only validated indices are used.
    static constexpr int count=int(Compound::Count);
    constexpr int index()const{
        int a=int(front),b=int(rear);
        return matched()?a:count+a*(count-1)+b-(b>a);
    }
    static constexpr TireSet at(int code){
        if(code<0||code>=count*count)return {};
        if(code<count)return all(Compound(code));
        int a=(code-count)/(count-1),b=(code-count)%(count-1);
        return {Compound(a),Compound(b+(b>=a))};
    }
    bool operator==(const TireSet&)const=default;
};
namespace rubber {
// Comparative tunings for the same tire dimensions, mass and pressure.
// Multipliers act on each loaded strip of the tread independently. Fresh
// winter and studded tires are close on snow. Exposed studs bite into ice,
// but sacrifice rubber contact on bare pavement. Worn blocks lose their
// edges. Trail blocks can dig into loose ground while enough lug remains.
struct Pattern {
    const char* name;
    double bare,wet,ice,snow,loose,mud,rock;
    double groove,roll,deflection,wear;
};
inline constexpr Pattern types[]={
    //            bare  wet  ice  snow loose mud rock flow roll flex loss
    {"Road",     1.,  1.,  1.,  1.,  1.,  1.,  1.,  1.,  1.,  1.,  1.},
    {"Winter",  .929,.888,2.14,1.46,1.09,1.12,1.,  .88,1.14,1.14,1.15},
    {"Studded", .893,.891,2.44,1.44,1.08,1.1, .94, .85,1.24,1.1, 1.2},
    {"Trail",   .892,.862,1.07,1.19,1.28,1.48,1.12,.97,1.39,1.21,.86},
    {"Track",  1.139,.91, .71, .67, .78, .68, .87, .64,1.19,.89,1.41}
};
static_assert(std::size(types)==int(Compound::Count));
constexpr const Pattern& pattern(Compound t){
    return types[t<Compound::Count?int(t):0];
}
constexpr const char* name(Compound t){return pattern(t).name;}
constexpr bool soft(Compound t){return t==Compound::Winter||t==Compound::Studded;}
constexpr double blocks(double depth){return smooth(.0008,.0068,depth);}
constexpr double sweetSpot(Compound t){
    return soft(t)?3.:t==Compound::Track?73.:t==Compound::Trail?37.:48.;
}
inline double temperature(Compound t,double c){
    // Skin temperature, not ambient. The current shoulder and centre
    // can be at different points on the same curve.
    if(soft(t))return clamp(1.015-.0038*abs(c-sweetSpot(t))-.0038*max(0.,c-32.),.48,1.015);
    if(t==Compound::Track)return clamp(1.058-.0038*abs(c-sweetSpot(t))-.004*max(0.,c-96.),.44,1.058);
    if(t==Compound::Trail)return clamp(1.02-.0021*abs(c-sweetSpot(t))-.0029*max(0.,c-72.),.51,1.02);
    return clamp(1.054-.00245*abs(c-sweetSpot(t))-.0026*max(0.,c-83),.52,1.055);
}
inline double contact(Compound t,Surface s,double depth){
    if(t==Compound::Road)return 1.;
    auto& p=pattern(t);
    double edge=blocks(depth);
    switch(s){
    case Surface::Ice:
        if(soft(t))return mix(1.14,p.ice,edge);
        return p.ice;
    case Surface::Snow:return mix(min(.88,p.snow),p.snow,edge);
    case Surface::Grass:case Surface::Gravel:return mix(min(.89,p.loose),p.loose,edge);
    case Surface::Mud:return mix(min(.84,p.mud),p.mud,edge);
    case Surface::Rock:return p.rock;
    case Surface::Wet:case Surface::Water:case Surface::Paint:case Surface::Polish:return p.wet;
    default:return p.bare;
    }
}
inline double peakScale(Compound t,Surface s,double depth){
    if(t==Compound::Road)return 1.;
    // Deeper, less supported blocks build lateral force more gradually.
    // Stud penetration resists spin before the tread reaches that angle.
    double bend=mix(.96,pattern(t).deflection,blocks(depth));
    // Additional edges in a deep winter tread key into packed snow.
    if(soft(t)&&s==Surface::Snow)bend*=mix(1.,.72,blocks(depth));
    if(t==Compound::Studded&&s==Surface::Ice)bend*=mix(1.,.88,blocks(depth));
    return bend;
}
inline double drag(Compound t,Surface s){
    if(t==Compound::Road)return 1.;
    // Ploughing through mud already costs energy in the surface model.
    return mix(pattern(t).roll,1.,sat(material(s).compliance*4.));
}
inline double erosion(Compound t,Surface s,double c){
    if(t==Compound::Road)return 1.;
    double wear=pattern(t).wear;
    if(soft(t))wear*=1.+.037*max(0.,c-28.);
    if(t==Compound::Trail&&(s==Surface::Rock||s==Surface::Gravel))wear*=.74;
    return wear;
}
} // namespace rubber
} // namespace pg
