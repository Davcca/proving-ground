#pragma once
#include "slide.hpp"
#include <memory>

namespace pg {class Game;}
namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
enum class Screen;
struct SlideSchool {
    enum Phase { Closed, Preview, Running, Result, Review };
    Phase phase=Closed;
    Screen parent{};
    int index=0,focus=0,lastSteer=0;
    int cursor()const;
    bool adjustable()const;
    uint32_t assists=0;
    Weather weather=Weather::Clear;
    bool seen=false,record=false,complete=false,bestSet=false,saved=true;
    std::shared_ptr<Game> model;
    slide::Run run;
    slide::Log log;
    slide::Series series;
    builder::Track signedTrack;
    bool racing()const{return phase==Running;}
    void open(Pilot&);
    void start(Pilot&,int,unsigned directions);
    void launch(Pilot&,int);
    void observe(Pilot&);
    void enter(Pilot&,Screen to);
    void key(Pilot&,Key);
    void back(Pilot&);
    void frame(Pilot&,Frame&,double aspect);
    void draw(Pilot&)const;
    void readout(Pilot&)const;
    void gauge(Pilot&)const;
};
} // namespace pg::art
