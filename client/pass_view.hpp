#pragma once
#include "pilot.hpp"
namespace pg::art::passview {
// Relief is in the same east/north basis as the infield chart.
void relief(double scale,Weather weather);
void sheet(Pilot&,double x,double y,double width);
void summary(Pilot&,double x,double y,double width);
void chart(Pilot&,double x,double y,double w,double h,void (*infield)(double,bool,Weather));
bool readout(Pilot&);
void bestLine(const Game&,V center,V at,double yaw,double scale,double radius);
bool radar(const Car&,V center,V at,double yaw,double scale,double radius);
}
