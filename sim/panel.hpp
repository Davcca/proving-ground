#pragma once
#include "math.hpp"
namespace pg {
// Stable assembly numbers. A carrier is the co-moving frame of a
// deformable set of parts, not a draw range or a paint material.
enum class Panel:int {
    Shell,LeftFront,RightFront,LeftRear,RightRear,Hood,Deck,
    Nose,Tail,LeftWing,RightWing,LeftLight,RightLight,LeftTail,RightTail,Count
};
constexpr int panelCount=int(Panel::Count);
constexpr int mountSlots=6;
constexpr uint32_t panelBit(Panel id){return 1u<<int(id);}
constexpr double panelMass(Panel id){
    // Effective mass of the complete assembly including inner skin,
    // trim and moving glazing. This is debited from the sprung ledger.
    constexpr double mass[]={0.,24.6,24.6,21.3,21.3,12.8,17.1,5.25,5.9,
                             3.18,3.18,2.77,2.77,1.04,1.04};
    static_assert(std::size(mass)==panelCount);
    return mass[int(id)];
}
constexpr bool isDoor(Panel id){return id>=Panel::LeftFront&&id<=Panel::RightRear;}
constexpr bool cover(Panel id){return id==Panel::Nose||id==Panel::Tail;}
constexpr bool wing(Panel id){return id==Panel::LeftWing||id==Panel::RightWing;}
constexpr bool lightUnit(Panel id){return id>=Panel::LeftLight&&id<Panel::Count;}
constexpr int panelSide(Panel id){
    if(isDoor(id)||wing(id)||lightUnit(id))return (int(id)&1)?1:-1;
    return 0;
}
constexpr bool hinged(Panel id){return isDoor(id)||id==Panel::Hood||id==Panel::Deck;}
constexpr bool onTrunk(Panel id){return id==Panel::LeftTail||id==Panel::RightTail;}
// Surveyed in the same closed material frame as the pressure points.
// The rear pivot is an effective rotation centre for the deployed
// linkage. The two eyes and the spindle travel inside the side gutter.
namespace lids {
inline constexpr V bonnet{2.498,0.,.901},deck{-.168,0.,1.218};
inline constexpr double frontLimit=1.19,rearLimit=1.524;
inline constexpr V upper(int s){return {2.795,.576*s,.861};}
inline constexpr V lower(int s){return {3.222,.520*s,.766};}
inline constexpr V axle(Panel id,int s){
    return id==Panel::Hood?bonnet+Y*(.685*s):deck+Y*(.558*s);
}
}
constexpr int mountGroup(Panel id){
    if(lightUnit(id))return int(id)-int(Panel::LeftLight);
    if(cover(id))return id==Panel::Nose?4:6;
    return -1;
}
constexpr int mountsOn(Panel id){return cover(id)?6:wing(id)?4:id==Panel::Shell?0:3;}
constexpr uint32_t mountMask(Panel id){return (1u<<mountsOn(id))-1;}
struct PanelPin {
    V part{},anchor{};
    double slip=0,peak=0,torn=0,force=0,impulse=0,pry=0;
    constexpr bool operator==(const PanelPin&)const=default;
};
struct PanelMotion {
    // Material coordinates are frozen in the deformed body at handoff.
    // pose is the world frame of the part's own centre of mass.
    Pose pose{};
    V center{},v{},momentum{};
    M inertia{},inverse{};
    std::array<PanelPin,mountSlots> pins{};
    uint32_t failed=0,pinned=0;
    // A withdrawn latch is reversible. It is not a failed bolt.
    uint32_t withdrawn=0,closing=0;
    double handle=0,checkWork=0,checkBreak=0;
    double moving=0,free=0,firstHit=0,settled=0,supported=0;
    double impulse=0;
    double radius=0,work=0,sliding=0,recovered=0,energy=0,load=0,peak=0;
    double lift=0,angle=0,limit=0,lastPressure=0;
    double onGround=0,hitCar=0;
    V velocityAtRelease{},spinAtRelease{},scuffAt{};
    constexpr bool operator==(const PanelMotion&)const=default;
    uint32_t holding(Panel id)const{return moving?pinned:mountMask(id)&~(failed|withdrawn);}
    bool jammed(Panel id)const{
        return failed||checkBreak||(!isDoor(id)&&work>3.);
    }
    const char* phase()const{
        if(settled)return "At rest";
        if(free)return onGround?"Loose":"In flight";
        if(moving)return pinned==3&&withdrawn?(closing?"Closing":"Open"):pinned==7?"Mounted":"Hanging";
        return failed?"Partly released":"Attached";
    }
    V spin()const{return pose.r*(inverse*pose.r.inv(momentum));}
    Pose relative(Pose body)const{
        M r=body.r.transpose()*pose.r;
        return {body.local(pose.p)-r*center,r};
    }
};
inline const char* panelName(Panel id){
    constexpr const char* name[]={"Body shell","Left front door","Right front door","Left rear door","Right rear door",
        "Hood","Trunk lid","Front bumper cover","Rear bumper cover","Left fender","Right fender",
        "Left headlamp","Right headlamp","Left tail lamp","Right tail lamp"};
    static_assert(std::size(name)==panelCount);
    return name[int(id)];
}
} // namespace pg
