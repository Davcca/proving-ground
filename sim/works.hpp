#pragma once
#include "tilt.hpp"
#include <filesystem>
namespace pg {struct Car;}

namespace pg::works {
enum class Event : int { Center, Twin, Steps, Keys, Flight, Count };
inline constexpr int count=int(Event::Count);
constexpr bool contains(Location l){return l>=Location::Balance&&l<=Location::Catch;}
constexpr Location location(int i){return Location(int(Location::Balance)+i);}
constexpr int index(Location l){return int(l)-int(Location::Balance);}
static_assert(int(Location::Catch)+1-int(Location::Balance)==count&&count==tilt::lanes);
constexpr bool smaller(int i){return Event(i)!=Event::Flight;}
struct Goal {
    double bronze,silver,gold;
};
inline constexpr std::array<Goal,count> goals={{
    {5.,2.,.7},{16.,12.5,10.},{33.,25.,19.},{28.,17.,12.},{5.,7.,8.6}
}};
constexpr double landingLimit=30.,timeLimit=90.;
constexpr int holdTicks=750;
inline double balanceLine(double mass){
    const auto& d=tilt::decks[0];
    return d.pin.y+1.055*d.limit*d.spring/(gravity*mass);
}
inline double finish(int id){
    const auto& d=tilt::decks[tilt::first[id+1]-1];
    return d.pin.y+d.half.y+(id==int(Event::Flight)?15.:7.);
}
inline int number(int id){return tilt::first[id+1]-tilt::first[id];}
int award(int id,double score);
struct Record {
    double value=0.,seconds=0.;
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
enum class Outcome { Open, Finish, Miss, Edge, Broken, Overload, Timeout };
struct Run {
    int id=-1,ticks=0,ended=-1,held=0,boarded=-1;
    uint32_t tipped=0;
    bool newBest=false,persisted=true,landed=false;
    Outcome outcome=Outcome::Open;
    double peak=0.,roll=0.,airStart=0.,air=0.,value=0.,error=0.,distance=0.,offset=0.;
    bool active()const{return id>=0;}
    Event event()const{return Event(id);}
    bool finished()const{return outcome==Outcome::Finish;}
    bool done()const{return outcome!=Outcome::Open;}
    double seconds()const;
    double after()const;
    int crossed()const;
    bool tick(const Car&,Book&);
private:
    bool end(Outcome,Book&);
};
}
