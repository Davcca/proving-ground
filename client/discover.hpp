#pragma once
#include "mountain_tour.hpp"
#include <array>
#include <memory>
#include <string>

namespace pg {class Game;namespace dyno {struct Run;}}
namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
enum class Screen;
struct Discover {
    static constexpr int rows=6,pages=11,count=rows*pages;
    Screen parent{};
    int previous=0,page=0;
    std::array<int,pages+1> choice{};
    std::array<int,rows> favorites{};
    int favoriteCount=0;
    bool loaded=false;
    std::string notice;
    double until=0.;
    std::array<int,count> bag{};
    int left=0;
    int clip=-1;
    double elapsed=0.;
    bool paused=false;
    MountainTour scene;
    std::shared_ptr<Game> preview;
    std::shared_ptr<dyno::Run> roller;
    void open(Pilot&);
    void close(Pilot&);
    int id()const;
    int star(int)const;
    int size()const{return page==pages?favoriteCount:rows;}
    void select(Pilot&,int section,int row);
    void favorite(Pilot&);
    void surprise(Pilot&);
    void start(Pilot&,bool configure=false);
    void key(Pilot&,Key);
    void update(Pilot&);
    void reset();
    void frame(Pilot&,Frame&,double aspect);
    void equipment(Pilot&,Frame&,double aspect,bool tire)const;
    void draw(Pilot&)const;
};
}
