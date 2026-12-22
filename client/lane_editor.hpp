#pragma once
#include "blueprint.hpp"
#include <vector>
#include <memory>

namespace pg {class Game;}
namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
struct LaneEditor {
    enum Field { Course, Section, Profile, Height, Left, Right, Cover, Objects, Speed, Offset, Springs, Sky, Wind, Rows };
    struct Step {
        builder::Plan plan=builder::preset(0);
        int index=0,source=0;
        bool operator==(const Step&)const=default;
    };
    Step draft;
    int row=0,view=0;
    int retryCM=0,section=0;
    std::array<int,builder::count> cut{},deepest{};
    void readTracks(const Game&);
    void moveLine(Pilot&,int op);
    void showTracks(Pilot&)const;
    builder::Recent recent;
    std::vector<Step> past,future;
    std::shared_ptr<Game> preview;
    const auto& bay()const{return draft.plan.track.bays[draft.index];}
    void open(const Game&);
    void stage(Step next);
    bool paste(std::string_view code);
    void replay(bool redo);
    void change(int d);
    void adjust(int kmh);
    void click(int op);
    bool handle(Pilot&,Key);
    void drive(Pilot&);
    void frame(Pilot&,Frame&,double aspect);
    void draw(Pilot&)const;
    void readout(Pilot&)const;
    void summary(Pilot&)const;
    std::string label(int i)const;
};
} // namespace pg::art
