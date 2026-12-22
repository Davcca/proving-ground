#pragma once
#include "game.hpp"
#include <atomic>
#include <functional>

namespace pg::coach {
constexpr int apronBase=series::count,loopBase=apronBase+apron::count,
              worksBase=loopBase+loop::count,count=worksBase+works::count;
constexpr bool station(int id){return id>=apronBase&&id<count;}
constexpr int stationId(Location loc){
    return apron::contains(loc)?apronBase+apron::index(loc):
           loop::contains(loc)?loopBase+loop::index(loc):
           works::contains(loc)?worksBase+works::index(loc):-1;
}
struct Start {
    Location loc{};
    bool rolling=false;
    int speed=0,aim=0;
    std::optional<Suspension> kit;
    void stage(Game&)const;
};
Start exampleStart(int id);
// Measured on the same clock as the replay, including time spent
// waiting for power at a standing start. No journal entry is needed.
struct Score {
    int sync=-1,end=-1;
    Result result;
};
Score stationScore(const Game&);
enum class Action {
    Start,Power,Lift,Brake,Release,Left,Right,Reverse,Handbrake,Slide,
    Light,Air,Land,Contact,Load,Fastest,Gate,Hit,Tip,Color,Crown,Deck,Hold,Finish
};
struct Cue {
    int tick=0;
    Action action=Action::Start;
    double amount=0;
    bool operator==(const Cue&)const=default;
};
struct Notes {
    int id=-1,sync=-1;
    std::vector<Cue> cues;
    std::vector<int> gates;
    // A partial stream has no result. Only a verified gold finish
    // can become a chase target.
    Result result;
    uint64_t finishHash=0;
    Ghost ghost;
    bool complete()const;
    int near(int tick)const;
    int jump(int tick,int direction)const;
    bool follow(Game& player)const;
};

// Build a fresh standard car and use only normal driving inputs. The
// callback may share completed replay blocks while the run continues.
// No persistent data or player settings enter the worker.
using Emit=std::function<void(const Game&,Notes&&)>;
bool drive(int id,const std::atomic<bool>& cancel,const Emit& publish);

// The same collector covers every gold run in the full challenge test.
struct Log {
    void step(const Game&);
    Notes describe(const Game&,bool finished)const;
private:
    struct Marker { Cue cue; int priority; };
    std::vector<Marker> events;
    int id=-1,turn=0,light=-1,air=-1;
    bool power=false,brake=false,park=false,contact=false,reverse=false,slide=false;
    double fastest=0,load=0;
    int maxSpeed=0,maxLoad=0,tips=0,points=0,plates=0;
    bool crown=false;
};
} // namespace pg::coach
