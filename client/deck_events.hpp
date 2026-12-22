#pragma once
#include "telemetry.hpp"
#include <bit>

namespace pg::bridge {
// Detect work actually dissipated by a hard stop, once. A stationary
// loaded plate can still have a reaction force, and an unloaded return
// can reach a stop long after the vehicle has left.
struct Stops {
    std::array<double,tilt::count> heat{};
    template<class Receive> void sample(const tilt::Bank& bank,bool continuous,Receive receive){
        if(!continuous)heat.fill(0.);
        for(unsigned bits=bank.touched;bits;bits&=bits-1){
            int id=std::countr_zero(bits);
            const auto& b=bank.at[id];
            double joules=b.stops-heat[id];
            heat[id]=b.stops;
            if(continuous&&joules>.25)receive(id,joules);
        }
    }
};
} // namespace pg::bridge
