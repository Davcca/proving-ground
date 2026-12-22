#pragma once
#include "arch.hpp"
#include <filesystem>
namespace pg {struct Car;}

namespace pg::loop {
enum class Event : int { Four, Float, Speed, Stop, Twice, Count };
inline constexpr int count=int(Event::Count);
constexpr bool contains(Location l){return l>=Location::AllFour&&l<=Location::ReturnTrip;}
constexpr Location location(int i){return Location(int(Location::AllFour)+i);}
constexpr int index(Location l){return int(l)-int(Location::AllFour);}
static_assert(int(Location::ReturnTrip)+1-int(Location::AllFour)==count);
constexpr bool smaller(int i){return Event(i)==Event::Stop||Event(i)==Event::Twice;}
struct Goal {
    double bronze,silver,gold;
};
inline constexpr std::array<Goal,count> goals={{
    {1,2,3},{.12,.4,.72},{62.,82.,96.},{2.5,1.,.35},{90.,48.,38.}
}};
constexpr double runway=110.,turnLine=90.,timeLimit=90.;
inline V stop(){return arch::sample(arch::length()+runway).at;}
inline V exit(){return arch::sections().back().at;}
int award(int id,double value);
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
struct Loads {
    int planted=0;
    double weight=0.;
    explicit Loads(const Car&);
};
enum class Stage { Approach,Climb,Drop,Runout,Park,Turn,Done };
enum class Outcome { Open,Finish,Edge,Fall,TurnedBack,Timeout,Scrape,Miss };
struct Run {
    int id=-1;
    Stage stage=Stage::Approach;
    Outcome outcome=Outcome::Open;
    int ticks=0,ended=-1,firstCrown=-1,parked=0,flight=0,longest=0;
    bool returning=false,turnClear=false,scraped=false,lifted=false;
    bool newBest=false,persisted=true;
    double arc=0.,offset=0.,topSpeed=0.,topLoad=0.,highest=0.,peak=0.;
    double distance=0.,value=0.;
    bool active()const{return id>=0;}
    Event event()const{return Event(id);}
    bool finished()const{return outcome==Outcome::Finish;}
    bool done()const{return stage==Stage::Done;}
    double seconds()const;
    double airtime()const;
    double after()const;
    bool tick(const Car& c,Book& records);
private:
    bool end(Outcome,Book&);
};
} // namespace pg::loop
