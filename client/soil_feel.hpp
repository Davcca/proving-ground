#pragma once
#include "model.hpp"

namespace pg {
// Measure the change directly under a patch, from just before to just
// after the pressure pass. The work estimate is a cue for the driver.
// It is not a second rolling resistance force or part of the integrator.
struct SoilFeel {
    double sink=0.,power=0.,strength=0.,grains=1.;
    explicit SoilFeel(const State& a,int tire){
        const auto& snow=a.soil;
        const auto& reading=snow.tires[tire];
        const auto& w=a.wheels[tire];
        if(!snow.touched||w.detached||w.load<60.||reading.loss<=0.||!soil::loose(w.material))return;
        double movement=max({abs(w.surfaceSpeed),abs(w.sideSpeed),abs(w.omega*w.re)});
        if(movement<=.08)return;
        // A second pass tends to touch an already packed shoulder.
        // Cut the constant grain, retaining a quieter scrape on gravel.
        grains=mix(.46,w.material==Surface::Gravel?.34:.17,double(reading.packing));
        sink=max(0.,snow.depression(w.contact)-reading.depth);
        if(sink<soil::quantum*.5)return;
        power=sink*w.load/spec::tick;
        strength=smooth(.08,1.26,movement)*std::sqrt(power/(power+2150.));
    }
};
} // namespace pg
