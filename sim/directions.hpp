#pragma once
#include "site.hpp"
#include <memory>

namespace pg::directions {
// A suggested route between two places on the site. No access to driver
// inputs, the vehicle, timers, scores or a save file. Coordinates are XY.
struct Cue {
    const char* label;
    // Distances count down to the destination. A cue begins at a
    // larger number than the point at which the message expires.
    double begin,end;
    bool turn;
};
struct Route {
    std::vector<V> line;
    std::vector<double> remaining;
    bool valid()const{return line.size()>1;}
    double length()const{return valid()?remaining.front():0.;}
    // Place on the route measured in metres from the destination.
    V at(double metres)const;
    struct Fix {V point;double metres=0.,gap=0.;};
    Fix nearest(V car)const;
    std::vector<Cue> cues(const Road& road)const;
};
// One reverse search from the selected start. A wrong turn can be
// retraced immediately without another search during the physics run.
class Field {
    Route infield(V from,V forward)const;
    struct Data;
    std::shared_ptr<const Data> data;
public:
    Location place;
    V goal,approach;
    explicit Field(Location);
    Route trace(V from,V forward={})const;
};
void prepare();
V center(Location);
double clearance(V p);
}
