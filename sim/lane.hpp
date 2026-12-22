#pragma once
#include "math.hpp"
#include <array>
#include <cstdint>

namespace pg {
enum class Surface:uint32_t;
namespace builder {
// Separate, level stretch north of the variable-surface straight. The car
// faces east. The left shoulder is at positive Y. No layout is global.
constexpr int count=8;
constexpr double center=390.,begin=264.,length=16.,half=4.,end=begin+count*length;
constexpr V startPoint{begin-24.,center,0.};
enum class Shape:uint8_t {
    Flat,Roll,Launch,SpeedBumps,Wash,Step,OneSide,Twist,Bank,Ruts,Diagonal,Rock,Bed,Firm,Kick,Rollers,Count
};
constexpr int shapes=int(Shape::Count),levels=10;
inline constexpr const char* names[]={
    "Flat","Crest","Jump","Speed bumps","Washboard","Step","One wheel",
    "Cross-axle","Crossfall","Ruts","Diagonal","Rock ledges","Soft bed","Firm bed","Kick plate","Roller test"
};
// The level sets peak height, plate travel or the four free belts.
// Negative levels mirror the relief or reverse the stroke across
// the centreline. Surface choices always refer to the driver's left/right.
struct Bay {
    Shape shape=Shape::Flat;
    int8_t level=0;
    uint8_t left:4=0;
    // The old left-hand material only used its low nibble. A zero
    // high nibble leaves all earlier setups and recording hashes intact.
    uint8_t jet:4=0;
    // The high nibble of the last byte was zero in PG1/PG2. A positive
    // cover stores 30 mm steps. Bit 3 holds the surface firm on purpose,
    // giving the replay the exact same relief without displacement.
    uint8_t right:4=0;
    uint8_t cover:4=0;
    constexpr Bay()=default;
    constexpr Bay(Shape s,int8_t height=0,uint8_t l=0,uint8_t r=0,uint8_t depth=0,uint8_t fan=0):
        shape(s),level(height),left(l),jet(fan),right(r),cover(depth){}
    static constexpr int winds=7;
    // Positive flow enters from the right and pushes towards +Y.
    constexpr int air()const{return jet>winds?winds-int(jet):int(jet);}
    constexpr void flow(int n){jet=uint8_t(n<0?winds-n:n);}
    constexpr int mps()const{return 6*air();}
    static constexpr unsigned hard=8,maxCover=6;
    constexpr int layerMM()const{return (cover&7)*30;}
    constexpr bool yields()const{return shape==Shape::Bed||(cover&&!(cover&hard));}
    bool acceptsCover()const;
    void mirrorSurface(){auto a=left;left=right;right=a;flow(-air());}
    double thickness(double x,double y)const;
    double core(double x,double y)const;
    constexpr double top()const{return peak()+.001*layerMM();}
    bool operator==(const Bay&)const=default;
    bool valid()const;
    Surface material(double lateral)const{return Surface(lateral>=0?left:right);}
    constexpr bool directional()const{
        return shape==Shape::OneSide||shape==Shape::Twist||shape==Shape::Bank||
               shape==Shape::Diagonal||shape==Shape::Rock||shape==Shape::Kick||
               (shape==Shape::Rollers&&level>=-6&&level<=6);
    }
    static constexpr int heights[]={0,1800,1550,240,64,245,340,455,1080,225,230,390,180,180,0,0};
    constexpr int mm()const{return (heights[int(shape)]*(level<0?-level:level)+5)/levels;}
    constexpr double peak()const{return mm()*.001;}
    double rise(double along,double lateral)const;
};
static_assert(std::size(names)==shapes&&std::size(Bay::heights)==shapes);
// Fixtures sit on the level seam at the end of the selected section.
// Identifiers are part of the shared lane code and saved drive.
enum class Props : uint8_t {
    Empty,Wide,Narrow,Left,Right,Drums,Gate,Barrel,BarrelLeft,BarrelRight,
    Ball,BallLeft,BallRight,Pin,Pair,Split,Count
};
inline constexpr const char* propNames[]={
    "None","Wide cones","Narrow cones","Left gate","Right gate","Drum gate","Pin gate",
    "Drum","Left drum","Right drum","Ball","Left ball","Right ball","One pin","Two pins","Split pins"
};
static_assert(std::size(propNames)==int(Props::Count)&&int(Props::Count)==16);
constexpr Props mirror(Props p){
    switch(p){
    case Props::Left:return Props::Right;
    case Props::Right:return Props::Left;
    case Props::BarrelLeft:return Props::BarrelRight;
    case Props::BarrelRight:return Props::BarrelLeft;
    case Props::BallLeft:return Props::BallRight;
    case Props::BallRight:return Props::BallLeft;
    default:return p;
    }
}
struct Track {
    // Version 1 has a zero second word. Returning the last object to
    // None must recover the exact PG1 bytes, including the version.
    uint32_t enabled=0,objects=0;
    std::array<Bay,count> bays{};
    bool operator==(const Track&)const=default;
    constexpr Props props(int i)const{return Props((objects>>(4*i))&15u);}
    constexpr void setProps(int i,Props value){
        objects=(objects&~(15u<<(4*i)))|(uint32_t(value)<<(4*i));
        enabled=objects?2:1;
    }
    bool valid()const;
    bool near(V p,double margin=0.)const{
        return enabled&&p.x>=begin-margin&&p.x<end+margin&&abs(p.y-center)<=half+margin;
    }
    static int index(double x){return clamp(int((x-begin)/length),0,count-1);}
    // The following two samplers take points already inside the lane.
    double rise(V p)const{
        int i=index(p.x);
        return bays[i].rise(p.x-(begin+i*length),p.y-center);
    }
    Surface material(V p)const{return bays[index(p.x)].material(p.y-center);}
    bool windy()const{
        for(auto& b:bays)if(b.jet)return true;
        return false;
    }
    bool layered()const{
        for(auto& b:bays)if(b.cover)return true;
        return false;
    }
    double ceiling()const{
        double high=0.;
        for(auto& bay:bays)high=max(high,bay.top());
        return high;
    }
};
static_assert(sizeof(Track)==40&&sizeof(Bay)==4);
} // namespace builder
} // namespace pg
