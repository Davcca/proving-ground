#pragma once
#include "series.hpp"
#include <memory>

namespace pg::days {
inline constexpr int count=8,stages=5;
struct Plan {
    const char* key;
    const char* title;
    const char* brief;
    const char* conditions;
    std::array<series::Event,stages> test;
    const series::Task& task(int i)const{return series::task(test[i]);}
    Setup car(int stage=0,bool serviced=false)const;
};
const Plan& plan(int day);

// All records are for one run through the itinerary. A driver cannot
// assemble a score from five unrelated best attempts on fresh tires.
struct Sheet {
    struct Result {
        double value=0.,seconds=0.;
        bool operator==(const Result&)const=default;
    };
    int32_t done=0,service=-1; // Service is before stage 1…4 (zero based).
    std::array<Result,stages> result{};
    int medals(int id)const;
    int rank(int id)const;
    double elapsed()const;
    bool valid(int id)const;
    bool beats(int id,const Sheet& other)const;
    bool operator==(const Sheet&)const=default;
};
struct Entry {
    Sheet best{},session{};
    std::shared_ptr<const Car> start;
    bool changed=false,recovered=false;
    bool saved()const{return bool(start)&&session.done>0&&session.done<stages;}
    bool load(const std::filesystem::path&,int id);
    bool write(const std::filesystem::path&,int id);
};
struct Book {
    std::array<Entry,count> entries{};
    void load(const std::filesystem::path&);
    int medals()const;
    int complete()const;
};
struct Day {
    int id=-1;
    Sheet prior{};
    std::shared_ptr<const Car> start;
    bool stored=true;
    int stage()const{return prior.done;}
    bool last()const{return stage()==stages-1;}
    bool canService()const{return !last()&&prior.service<0;}
    const Plan& schedule()const{return plan(id);}
    const series::Task& goal()const{return schedule().task(stage());}
    Sheet score(double value,double seconds)const;
    int event()const{return int(schedule().test[stage()]);}
    double initialDamage()const{return start?start->damage():0.;}
    void begin(int id,const Entry&,bool resume);
    bool advance(Entry&,const Car&,const Sheet&,bool service);
    static bool needsService(const Car&);
};
} // namespace pg::days
