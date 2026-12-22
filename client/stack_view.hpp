#pragma once
#include "pilot.hpp"

namespace pg::art::stackView {
int target(const Car&);
std::optional<SpotView> inset(const Pilot&,bool replay);
Camera compare(int index,double aspect,double raise,const TracePlot&);
void label(const Car&,int index,double x,double y,double w,double h);
}

