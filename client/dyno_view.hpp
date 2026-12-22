#pragma once
#include "dyno.hpp"
#include <memory>
#include <future>
namespace pg {class Game;}
namespace pg::art {
class Pilot;
struct Frame;
enum class Key;
struct PowerBench {
    enum Row {Program,Speed,Mass,Slope,Drive,Charge,Pack,Slip,Abs,Regen,Rows};
    enum Graph {Power,Velocity,MotorsPlot,Axles,Forces,Pedals,Electrics,Temperature,Torque,Curve,Pages};
    std::shared_ptr<Game> preview;
    std::shared_ptr<dyno::Run> run;
    std::shared_ptr<const dyno::Run> pinned;
    std::future<bool> writing;
    std::string file,message;
    dyno::Setup options{};
    bool running=false;
    int selected=0,page=Power,at=0;
    double credit=0.,yaw=-1.05,pitch=.328,zoom=1.,messageTime=0.;
    explicit PowerBench(Pilot&);
    void reset(Pilot&);
    void pause(Pilot&);
    void key(Pilot&,Key);
    void update(Pilot&);
    void configure(Pilot&,int,int);
    void pick(Pilot&,double);
    void orbit(double,double);
    void draw(Pilot&)const;
    void frame(Pilot&,Frame&,double aspect)const;
    bool enabled(int i)const{return options.mode!=dyno::Mode::Hold||(i!=Speed&&i!=Slope);}
    int span()const;
};
}
