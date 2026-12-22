#pragma once
#include "pilot.hpp"
namespace pg::art::trials {
void calendar(Pilot& p,double x,double y,double tw,double h,double mx,double w);
void condition(const Pilot& p,double y);
void rows(Pilot& p,double x,double y,double w,double h);
void card(Pilot& p,double x,double y,double w,double h);
void readout(Pilot& p);
bool waterLine(const Game& g,V center);
void radar(const Game& g,V center,double radius,double scale);
void summary(Pilot& p,double x,double y);
}
