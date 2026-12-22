#pragma once
#include "experiment.hpp"
#include "telemetry.hpp"
#include "library.hpp"
#include <deque>
#include <filesystem>
#include <string>
#include <functional>
#include <memory>
namespace pg {
namespace fs=std::filesystem;
// Applied after the indicated input. Only the edited setting travels
// with the recording, so a replay experiment can vary the others.
struct SetupEdit {
    enum Field:uint32_t {Pressure,Charge,Pack,Passenger,Ballast,Air,Wind,Sky,Wear,
                         FrontTire,RearTire,Springs,Trim,Drive,Differential,Count};
    uint32_t after=0;
    Field field{};
    double value=0;
    static std::array<double,Count> read(const Setup&);
    bool valid()const;
    void apply(Car&)const;
};
static_assert(sizeof(SetupEdit)==16&&std::is_trivially_copyable_v<SetupEdit>);
// Derived from the solved contact patch. These are replay visuals only,
// regenerated while verifying a drive, never part of its serialized state.
struct Trail {
    V a,b,scatter;
    double darkness=0,width=0,throwAmount=0,smoke=0;
    uint64_t tick=0;
    Surface material=Surface::Dry;
    int8_t plate=-1;
    int wheel=0;
    float alongA=0.,alongB=0.;
    bool operator==(const Trail&)const=default;
};
class Recording {
    static constexpr int stride=250,poseInterval=25;
    static constexpr size_t maxBlocks=1800; // 15 minutes
    struct Patch {
        V p{};
        int8_t plate=-1;
        float along=0.;
        static Patch read(const State&,int wheel);
    };
    struct Block {
        std::array<Patch,4> contact{};
        std::shared_ptr<const Setup> configuration;
        std::vector<SetupEdit> edits;
        void advance(Car&,int index)const;
        // In-memory only. Disk files contain the initial state and inputs.
        std::vector<uint8_t> origin;
        void store(const State&);
        void restore(State&)const;
        std::array<Controls,stride> key{};
        // Keep a graph contiguous for long sweeps.
        using History=std::array<telemetry::Values,stride>;
        std::array<History,telemetry::DeckTorque> series{};
        // Keep optional road instruments separate. Only a half-second
        // block that actually reaches a deck or bed pays for its graphs.
        std::vector<History> decks,ruts,tires,targets,belts,wind;
        std::array<PoseSample,stride/poseInterval+1> poses{};
        PoseSample tail{};
        std::array<float,stride/poseInterval+1> speed{};
        float endSpeed=0;
        double meters=0.,high=-1.e8;
        float fast=0,load=0,seat=0,slip=0,force=0;
        int count=0,airborne=0,trigger=-1,firstTarget=-1;
    };
    Setup setup{};
    State start{};
    // Whole blocks are immutable once full. A copied run shares those
    // blocks and takes a private copy on the first write to its tail.
    std::deque<std::shared_ptr<Block>> blocks;
    uint64_t tailHash=0;
    int total=0;
    int discarded=0;
    std::deque<Trail> prints;
    std::array<Patch,4> oldContact{};
    void trace(const Car& car);
    void edit(Car&,SetupEdit);
    void copyEdits(Car&,const Recording&,int step);
    telemetry::Values initialWind(telemetry::Group)const;
public:
    const auto& trails()const{return prints;}
    bool hasDecks()const{
        for(auto& b:blocks)if(!b->decks.empty())return true;
        return false;
    }
    bool hasRuts()const{
        for(auto& b:blocks)if(!b->ruts.empty())return true;
        return false;
    }
    int firstTarget()const{
        for(auto& b:blocks)if(b->firstTarget>=0)return b->firstTarget;
        return -1;
    }
    bool hasWind()const{return setup.road.track.enabled&&setup.road.track.windy();}
    bool hasBelts()const{
        for(auto& b:blocks)if(!b->belts.empty())return true;
        return false;
    }
    bool hasSqueeze()const{
        for(auto& b:blocks)if(!b->targets.empty())return true;
        return false;
    }
    bool hasStacks()const{
        for(auto& b:blocks)if(!b->tires.empty())return true;
        return false;
    }
    telemetry::Values channels(int t,telemetry::Group group)const{
        if(t<=0||blocks.empty()){
            if(group<telemetry::Flow)return telemetry::measure(initial())[group];
            return initialWind(group);
        }
        int i=min(t,total)-1;
        auto& b=*blocks[i/stride];
        if(group<telemetry::DeckTorque)return b.series[group][i%stride];
        if(group>=telemetry::Flow){
            if(b.wind.empty())return {};
            return b.wind[group-telemetry::Flow][i%stride];
        }
        if(group>=telemetry::BeltSpeed){
            if(b.belts.empty())return {};
            return b.belts[group-telemetry::BeltSpeed][i%stride];
        }
        if(group==telemetry::Squeeze){
            if(b.targets.empty())return {};
            return b.targets.front()[i%stride];
        }
        if(group>=telemetry::StackTravel){
            if(b.tires.empty())return {};
            return b.tires[group-telemetry::StackTravel][i%stride];
        }
        if(group>=telemetry::Rut){
            if(b.ruts.empty())return {};
            return b.ruts[group-telemetry::Rut][i%stride];
        }
        if(b.decks.empty())return {};
        return b.decks[group-telemetry::DeckTorque][i%stride];
    }
    // The thin pose strip is for displaying a comparison car. Driving,
    // scrubbing and takeover always use the full solver checkpoints.
    PoseSample poseAt(int t)const;
    double speedAt(int t)const;
    int firstDrive()const;
    // File jobs never read cosmetic contact trails. Share the immutable
    // checkpoint blocks while the live car continues on its own tail.
    std::shared_ptr<Recording> fileSnapshot()const;
    // Keep only the last few seconds. Decompress the opening checkpoint
    // on the file worker, not during the collision that caused the save.
    using Pending=std::function<std::unique_ptr<Recording>()>;
    Pending clipTail(int ticks)const;
    Controls applied(int step)const;
    void recordVariant(Car& car,const Recording& source,int step,uint32_t mask,bool set,uint32_t event=0);
    enum class Channel { Steering, Pedals };
    void recordTimed(Car& car,const Recording& source,int step,int readAt,Channel channel);
    library::Card preview(library::Label label)const;
    static bool acceptable(const Car& car);
    static constexpr int limit(){return int(maxBlocks)*stride;}
    static constexpr int interval(){return stride;}
    // Share the immutable blocks before a selected point. A shortened
    // tail must be regenerated to exclude future peaks, poses and tracks.
    bool prefix(int tick,Car&,Recording& result)const;
    void copyTracks(const Recording& parent,uint64_t lastTick);
    bool writeChannels(const fs::path& path,telemetry::Group group,int first,int last,library::Progress* progress=nullptr,
                       const Recording* saved=nullptr,int offset=0)const;
    void begin(const Car& car);
    void adjust(Car&,const Setup& before,const Setup& after);
    void record(Car& car,Controls control);
    void seek(Car& car,int tick)const;
    void play(Car& car,int tick)const;
    // Share only whole keyframe blocks containing the requested interval.
    void window(double from,double through,Recording& output)const;
    bool save(const fs::path& path,const library::Card* card=nullptr)const;
    using Observer=std::function<void(const Car&,int)>;
    bool load(const fs::path& path,library::Progress* progress=nullptr,library::Slot* info=nullptr,
              const Observer& observe={});
    bool writeCSV(const fs::path& path,library::Progress* progress=nullptr)const;
    int size()const{return total;}
    int offset()const{return discarded;}
    int verify()const;
    uint64_t finalHash()const{return tailHash;}
    const State& initial()const{return start;}
};
class Ghost {
public:
    std::vector<PoseSample> frames;
    double seconds=0;
    static constexpr int interval=20;
    void add(const Car& car,int ticks);
    PoseSample at(double seconds)const;
    bool save(const fs::path&)const;
    bool load(const fs::path&);
    bool empty()const{return frames.empty();}
};
}
