#pragma once
#include "model.hpp"
#include <filesystem>
#include <string>
#include <vector>

namespace pg { class Ghost; }
namespace pg::series {
constexpr int perPage=5;
constexpr const char* sections[]={"Precision","Handling","Suspension","Winter","Flight & impact","Endurance","Storm","Snowfall"};
constexpr int pages=int(std::size(sections)),count=pages*perPage;
enum class Event {
    Rain,Split,Regen,Needle,Park,
    Elk,Weave,Freight,Gravel,Pad,
    Ruts,Rock,Axle,Crests,Tempo,
    Snow,Ice,Half,Skate,Slide,
    Table,Gap,Leap,Crush,Pole,
    Rally,Surface,Ride,Hills,Tour,
    Breakwater,Wake,ReverseSlalom,Upstream,Squall,
    FogStop,SnowElk,Link,Touchdown,White,Count
};
static_assert(int(Event::Count)==count);
enum class Unit {Time,DistanceError,Speed,Travel,Load,SpeedError,Slide};
enum class Rule {Stop,Pedal,Pace,Reverse,Speed,Axle,Load,Constant,Line,Drift,Jump,Leap,Impact,Water,Links,Landing};
struct Checkpoint {
    V at,axis;
    double radius=4;
    double distance=0;
};
struct Task {
    const char* key;
    const char* title;
    const char* goal;
    const char* guide;
    Location area;
    Rule rule;
    Unit unit;
    std::array<double,3> medals; // Bronze, silver, gold
    double limit=120;
    double speed=0;
    Marker spawn{};
    std::vector<Checkpoint> route;
    double corridor=0,damage=.12,minimum=0,pace=0;
    int fixture=-1;
    // Unspecified conditions follow the personal setup. Weather trials
    // restore their own course without touching that setup on exit.
    Weather sky=Weather::Count;
    int worn=-1;
    bool noTraction=false;
    Setup prepare(Setup s)const{
        if(sky!=Weather::Count)s.road.weather=sky;
        if(worn>=0)s.load.worn=uint8_t(worn);
        return s;
    }
    bool higher()const{return unit==Unit::Travel||unit==Unit::Speed||unit==Unit::Slide;}
    bool better(double value,double old)const{return higher()?value>old:value<old;}
    int award(double value)const;
    std::string format(double value)const;
    double distance()const{return route.empty()?0.:route.back().distance;}
    uint32_t assists(uint32_t flags)const;
    void gate(V p,double radius=4.,V axis=X);
    void segment(V to,int n,double radius);
    void turn(V center,double startAngle,double turn,double radius,int n,double width);
};
const Task& task(int i);
inline const Task& task(Event id){return task(int(id));}
inline constexpr const char* rank(int n){return std::array{"Finish","Bronze","Silver","Gold"}[n];}

struct Record {
    double value=0,seconds=0;
    uint32_t finishes=0;
    int award(int id)const{return finishes?task(id).award(value):0;}
    bool operator==(const Record&)const=default;
};
struct Journal {
    std::array<Record,count> entries{};
    int medals(int page=-1)const;
    int complete()const;
    bool load(const std::filesystem::path& dir);
    bool save(const std::filesystem::path& dir)const;
    bool submit(int id,double value,double seconds);
};
struct Attempt {
    int selected=0,next=0,held=0,samples=0,struck=0;
    int sides[2]{};
    double score=0,peak=0,priorSpeed=0,error=0,contactOffset=0,contactSpeed=0;
    double delta=0,lastGate=0,damageAtStart=0;
    V previous{};
    std::vector<double> splits;
    // Exact 500 Hz passage times for the current challenge. A replay
    // restores the arrows of its own drive, even in a paired comparison.
    std::vector<int> crossed;
    int nextAt(int tick)const;
    std::vector<double> travel;
    double distanceAt(int tick)const;
    int tickAt(double metres)const;
    double splitDelta=0;
    void readSplits(const Ghost& ghost);
    bool on=false,persisted=true;
    Record before{};
    const Task& goal()const{return task(selected);}
    const Checkpoint& target()const;
    double lateral(V p)const;
    double along(V p)const;
    void begin(int id,const Car& c,const Journal& j);
    static V center(const Car& car){return (car.frame()*V{spec::base*.5,0,0}).flat();}
};
} // namespace pg::series
