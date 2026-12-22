#pragma once
#include "site.hpp"
namespace pg::weather {
constexpr const char* names[]{"Clear","Rain","Downpour","Snowfall","Freezing fog"};
static_assert(std::size(names)==int(Weather::Count));
constexpr const char* name(Weather w){return w<Weather::Count?names[int(w)]:"Unknown";}

struct Stroke {
    double elapsed,duration,period;
    double phase()const{return 6.283185307179586*std::min(1.,elapsed/duration);}
    double position()const{return .5-.5*std::cos(phase());}
    double speed()const{return elapsed<duration?std::sin(phase()):0.;}
};
inline Stroke wipers(Weather w,double clock){
    double duration=w==Weather::Downpour?1.02:w==Weather::Rain?1.28:1.45;
    double period=w==Weather::Downpour?1.06:w==Weather::Rain?2.16:2.86;
    return {std::fmod(std::max(clock,0.),period),duration,period};
}

// Two irregular fields of elongated depressions, fixed in site coordinates.
// Evaluate in float so the pavement shader can use the same height field.
// A single pass along a given line always encounters the same water.
inline float pool(float u,float v){
    float x=std::floor(u),y=std::floor(v);
    // Keep the cell seed far from a discontinuity when the Metal
    // compiler fuses multiply/add and the scalar solver does not.
    float i=(x*173.f+y*397.f)*.001f+.0005f;
    float j=(x*613.f-y*279.f)*.001f+.0005f;
    float a=(u-x-.38f-.24f*(i-std::floor(i)))*2.48f;
    float b=(v-y-.34f-.32f*(j-std::floor(j)))*3.1f;
    float q=std::clamp(1.38f-1.42f*(a*a+b*b),0.f,1.f);
    float end=std::min(1.f,std::min(u-x,1.f-(u-x))*24.f);
    return q*q*(3.f-2.f*q)*end;
}
// The same shallow undulations displace both drainage fields. Hashing
// lattice corners as integers keeps the moving trace and GPU in phase.
// Each coordinate is continuous across the edge of a cell.
struct Bend {
    float x,y;
};
inline Bend offset(int x,int y){
    uint32_t k=uint32_t(x)*0xbd6ee5du+uint32_t(y)*0x7d45c59u;
    k=(k^(k>>16))*0x7feb352du;k=(k^(k>>15))*0x846ca68bu;k^=k>>16;
    return {float(k&65535u)*(1.f/32768.f)-1.f,float(k>>16)*(1.f/32768.f)-1.f};
}
inline Bend ripple(float x,float y){
    int i=int(std::floor(x)),j=int(std::floor(y));
    float a=x-i,b=y-j;
    a=a*a*(3.f-2.f*a);b=b*b*(3.f-2.f*b);
    auto lerp=[](Bend r,Bend s,float f){return Bend{r.x+f*(s.x-r.x),r.y+f*(s.y-r.y)};};
    return lerp(lerp(offset(i,j),offset(i+1,j),a),lerp(offset(i,j+1),offset(i+1,j+1),a),b);
}
inline float depth(V p){
    // The dry straight has a shallow run-in before the first pool.
    float x=float(p.x)+33.f,y=float(p.y);
    auto wide=ripple(x*.125f+y*.046875f,y*.25f-x*.0625f);
    auto fine=ripple(x*.375f-y*.09375f,y*.625f+x*.1875f);
    x+=3.81f*wide.x+.87f*fine.x;
    y+=1.17f*wide.y+.27f*fine.y;
    float a=pool(x*.0187f+y*.0041f+.34f,y*.0867f-x*.0076f+.12f);
    float b=pool(x*.0303f-y*.0107f+.46f,y*.1561f+x*.0124f+.76f);
    return .85f+6.15f*std::max(a,.78f*b);
}
struct Treatment {
    Surface type;
    float film=0.f;
};
inline Treatment apply(Weather sky,Surface base,V p,bool drains=false){
    using S=Surface;
    if(sky==Weather::Clear)return {base};
    if(sky==Weather::Frost){
        if(base==S::Grass||base==S::Gravel||base==S::Snow||base==S::Mud)return {S::Snow};
        return {S::Ice};
    }
    if(base==S::Ice||base==S::Water)return {base};
    if(sky==Weather::Snow)return {S::Snow};
    switch(base){
    case S::Dry:case S::Concrete:case S::Wet:
        if(sky==Weather::Downpour&&!drains){
            float h=depth(p);
            return {h>2.f?S::Water:S::Wet,h};
        }
        return {S::Wet};
    case S::Rock:case S::Cobbles:return {S::Wet};
    case S::Gravel:case S::Grass:return {S::Mud};
    default:return {base};
    }
}
} // namespace pg::weather
