#pragma once
#include "sound.hpp"
#include <memory>

namespace pg::audio {
// A mixer preview borrows neither the active car nor its recording. The
// active simulation clock, controller output and score remain stopped.
struct Audition {
    enum Clip { Brakes, Slide, Ford, Launch, Airflow, Pole, Terrain };
    static constexpr int ticks=2500;
    static constexpr Clip choice[]={Brakes,Slide,Ford,Launch,Airflow,Pole,Pole,Terrain};
    static constexpr const char* title[]={"Split stop","Ice launch","Water crossing","Acceleration","Cabin wind","Pole impact","Snow and mud"};
    static constexpr const char* detail[]={
        "The brake valves cycle on a split surface.",
        "Traction control is off. The driven tires spin on ice.",
        "The car enters the ford and climbs out on the other side.",
        "Two electric motors wind up and the driver lifts off.",
        "The driver opens the left door at speed.",
        "A pole catches the front left corner. Listen for falling trim.",
        "The left tires crunch through snow. Then the right tires pick up mud."};
    Clip clip;
    Car car;
    Pickup mic{};
    double elapsed=0.;
    int step=0;
    std::array<double,2> peak{-60.,-60.};
    void display(std::array<float,2> measured,double dt){
        for(int j:{0,1})
            peak[j]=max(peak[j]-29.*max(0.,dt),20.*std::log10(max(.001,double(measured[j]))));
    }
    explicit Audition(Clip kind);
    bool advance(double delta);
    Mix take(double volume){
        double envelope=smooth(0.,.1,elapsed)*(1.-smooth(4.65,5.,elapsed));
        return mic.take(car,clip==Airflow,volume*envelope);
    }
};
} // namespace pg::audio
