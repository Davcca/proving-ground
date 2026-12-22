#pragma once
#include "site.hpp"
#include <atomic>
#include <filesystem>
#include <optional>
#include <array>
namespace pg {
class Recording;
namespace library {
namespace fs=std::filesystem;
constexpr int slots=8; // One quick save and seven selectable saves.
constexpr int samples=161;
struct Trace {
    float x=0,y=0,z=0,speed=0;
};
struct Label {
    Location loc=Location::Loop;
    int32_t trial=-1;
    uint32_t flags=0;
    int32_t gear=1;
};
// A small preview is stored next to the file header. It is read without
// running the solver. No car state is ever restored from these numbers.
struct Card {
    int64_t date=0;
    Label label;
    float speed=0,km=0,load=0,acceleration=0,slip=0,contact=0,air=0,height=0;
    std::array<Trace,samples> path{};
    uint64_t seal=0;
    bool valid()const;
};
static_assert(sizeof(Trace)==16&&sizeof(Label)==16&&sizeof(Card)==2640);
struct Slot {
    enum Status { Empty, Earlier, Recorded, Unreadable };
    Status status=Empty;
    int steps=0;
    Card info{};
    bool good()const{return status==Recorded||status==Earlier;}
    bool present()const{return status!=Empty;}
};
struct Progress {
    std::atomic<int> done=0,total=0;
    std::atomic<bool> cancel=false;
    bool next(int n){
        if(n%64==0)done.store(n,std::memory_order_relaxed);
        return !cancel.load(std::memory_order_relaxed);
    }
    double fraction()const{return double(done.load())/max(1,total.load());}
};
fs::path file(const fs::path& data,int index,bool previous=false);
Slot describe(const fs::path& file,bool verify=false);
bool any(const fs::path& data);
bool store(const Recording& drive,Label label,const fs::path& data,int index);
} // namespace library
} // namespace pg
