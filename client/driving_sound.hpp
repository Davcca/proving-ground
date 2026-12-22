#pragma once
#include "math.hpp"

namespace pg::audio {
struct Mix;

// State variable bandpass. The two integrators stay continuous during a
// pitch sweep. Use unit-variance output for noise or kick the first
// integrator directly for a discrete contact.
struct Bandpass {
    double band=0.,low=0.;
    double sample(double input,double frequency,double damping,double dt,double kick=0.);
};

// One independent pair of bearings and electrical modes per axle.
struct DriveUnit {
    Bandpass bearing,field,mesh;
    double phase=0.,slowHz=0.,slowTorque=0.;
    double sample(int axle,double hz,double torque,double rate,double dt,double noise);
};

struct RoadVoice {
    uint32_t seed;
    double random();
    // Interpolate between irregularly spaced points along the tire path.
    struct Variation {
        double from=0.,to=0.,progress=1.,scale=1.;
        double next(double distance,RoadVoice& source);
    };
    Variation patch{},grain{},flutter{},gust{};
    Bandpass floor{},wall{},rubber{},tread{},mist{},flex{},scrub{},whistle{};
    Bandpass grit{},arch{},flake{},crust{},squish{},bubble{},grass{},spray{},paver{};
    double snowBurst=0.,snowPitch=1.,snowPress=0.,mudBurst=0.,mudPitch=1.,mudPress=0.;
    double stonePitch=1.,waterLine=0.;
    struct Output {double road=0.,tire=0.,wind=0.;};
    Output sample(const Mix& levels,int side,double rate,double dt,double common);
};
}
