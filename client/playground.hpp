#pragma once
#include "pilot.hpp"
namespace pg::art::playground {
const char* objective(int id);
struct Shot { V centre;double metres,kmh,radius; };
std::optional<Shot> flight(const Car&);
std::string objects(const Car&);
std::optional<Camera> actionCamera(const Game&);
std::string scoreText(int id,double value,bool goal);
void results(Pilot&,double x,double y,double w);
void diagram(Pilot&,double x,double y,double w);
void score(Pilot&);
void cameraLabel(Pilot&);
}
