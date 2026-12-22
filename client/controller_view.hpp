#pragma once
#include "triton.hpp"

namespace pg::art {
// Created on demand by the driver. When USB output is unavailable
// a second, isolated mixer can illustrate the same car's cues without
// touching either the input history or the actual device.
struct ControllerView {
    touch::triton::SignalTrace trace{};
    bool native=false,silent=false,restoreHidden=false;
    explicit ControllerView(bool hidden):restoreHidden(hidden){}
    void route(bool usb);
    void sample(const Car& car,const touch::Settings& settings);
    double demand(int side)const{return pickup.demand(side);}
private:
    touch::Pickup pickup{};
    touch::Synth synth{};
    touch::Trigger finger[2]{};
    touch::triton::Accents accents{};
    double packet=-1.,last=-1.;
    double nextNote[2]{};
};
} // namespace pg::art
