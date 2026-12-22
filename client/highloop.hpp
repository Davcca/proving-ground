#pragma once
#include "pilot.hpp"
namespace pg::art::highloop {
const char* objective(int id);
std::optional<Camera> actionCamera(const Game&);
std::string scoreText(int id,double value,bool goal);
void results(Pilot&,double x,double y,double w);
void diagram(Pilot&,double x,double y,double w);
void score(Pilot&);
void gauge(Pilot&);
std::optional<SpotView> spot(const Pilot&,bool replay);
void cameraLabel(Pilot&,double x,double y,double w);
}
