#pragma once
#include "site.hpp"
#include <array>
#include <filesystem>
namespace pg {struct Car;}
namespace pg::apron {
// Origins refer to the unoccupied concrete apron below the surface lanes.
// Each range is relative to Site::apronFirst, after all marker IDs in 1.44.
enum class Event : int { Sweep, Chain, Kick, Curl, Colors, Bowl, Count };
inline constexpr int count=int(Event::Count);
inline constexpr bool contains(Location l){return l>=Location::Sweep&&l<=Location::Bowl;}
inline constexpr Location location(int i){return Location(int(Location::Sweep)+i);}
inline constexpr int index(Location l){return int(l)-int(Location::Sweep);}
static_assert(int(Location::Bowl)+1-int(Location::Sweep)==count);
enum Paint {Amber=1,Blue=2,White=3};
struct Test {
    V at;        // first dynamic object
    V end;       // target, finish or last pin
    int first,size;
    double line; // longitudinal limit for the car's nose, or zero
};
inline constexpr std::array<Test,count> tests={{
    {{252.,151.},{256.,151.}, 0,10,0.},
    {{231.,129.},{237.,131.6},10,16,233.5},
    {{396.,151.},{457.,148.},26,3,419.},
    {{391.,129.},{426.,129.},29,1,400.},
    {{546.,151.},{656.,151.},30,14,0.},
    {{563.,129.},{606.,129.},44,11,589.}
}};
inline constexpr int total=tests.back().first+tests.back().size;
inline constexpr double kickHalf=4.,curlRadius=7.;
inline constexpr int sequence[]={1,-1,1,1,-1,-1,1};
constexpr V drum(int row,int side){
    return {row*1.04,side*.555};
}
V pin(int i);
void arrange(std::vector<LooseMarker>& props);
constexpr bool ballEvent(int i){return i==int(Event::Kick)||i==int(Event::Curl)||i==int(Event::Bowl);}
constexpr bool distance(int i){return i==int(Event::Kick)||i==int(Event::Curl);}
constexpr int angleMax=20; // quarter-degree notches
Marker approach(Location loc,int angle);
struct Goal {
    double bronze,silver,gold;
    double seconds;
};
inline constexpr std::array<Goal,count> goals={{
    {5,8,10,5},{6,12,16,8},{3.2,1.5,.5,16},{7.,3.,1.,20},{3,5,7,50},{4,8,10,10}
}};
int award(int id,double value);
struct Record {
    double value=0,seconds=0;
    bool valid(int i)const;
    int medals(int i)const{return seconds?award(i,value):0;}
    bool operator==(const Record&)const=default;
};
struct Book {
    std::array<Record,count> best{};
    bool save(const std::filesystem::path& dir)const;
    bool load(const std::filesystem::path& dir);
    int medals()const;
};
enum class Status {Approach,Playing,Finished,Line,Miss,Post,Short,Wide,Timeout,Left};
struct Round {
    int id=-1;
    Status status=Status::Approach;
    V object{},speed{};
    int ticks=0,first=-1,ended=-1,lastTip=0;
    unsigned tips=0,hits=0;
    double nose=0,value=0,seconds=0,impact=0;
    bool newBest=false,persisted=true;
    bool active()const{return id>=0;}
    Event event()const{return Event(id);}
    bool finished()const{return status==Status::Finished;}
    bool done()const{return ended>=0;}
    double age()const;
    double after()const;
    int tipped()const;
    int amber()const;
    int blue()const;
    // Returns true only on a new personal best.
    bool tick(const Car& c,Book& records);
};
} // namespace pg::apron
