#pragma once
#include "tour.hpp"

namespace pg {class Game;}
namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
enum class Screen;
struct MountainTour {
    int selected=0,previous=0,view=0;
    Screen parent{};
    std::shared_ptr<rally::Catalogue> list;
    std::shared_ptr<const rally::Pace> pace;
    std::shared_ptr<Game> preview;
    bool watch=false,paused=false;
    double elapsed=0.,drift=0.;
    std::string warning;
    void open(Pilot&);
    void close(Pilot&);
    void reset();
    void select(Pilot&,int id);
    void key(Pilot&,Key);
    void update(Pilot&);
    int sector()const;
    void frame(Pilot&,Frame&,double aspect);
    void draw(Pilot&)const;
};
}
