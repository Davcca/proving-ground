#pragma once
#include <array>
namespace pg::art {
class Pilot;
// A sample from the macOS extended-gamepad profile. Stick X is positive
// to the right here. Positive steering in the simulator turns left.
enum class PadKey { A,B,X,Y,Menu,Options,LB,RB,Up,Down,Left,Right,L3,R3,LT,RT,Count };
struct PadState {
    std::array<bool,int(PadKey::Count)> down{};
    double x=0,y=0,lookX=0,lookY=0,brake=0,power=0;
    bool operator[](PadKey k)const{return down[int(k)];}
    bool& operator[](PadKey k){return down[int(k)];}
};
class Gamepad {
    PadState previous{};
    std::array<double,int(PadKey::Count)> repeats{};
    bool fresh=true,park=false,mirror=false,resume=false;
    bool liftBlocked=false,liftHeld=false;
    int aim=0;
    bool weatherArmed=false,angleArmed=false;
    double curbRepeat=0.,sliceRepeat=0.;
    int scan=0;
    double resumeAt=0.;
public:
    void apply(Pilot&,PadState);
};
}
