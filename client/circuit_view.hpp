#pragma once
#include "pilot.hpp"
namespace pg::art::lapview {
std::string range(circuit::Section span);
std::string timeText(int ticks);
void readout(Pilot& p);
void analysis(Pilot& p);
}
