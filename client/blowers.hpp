#pragma once
#include "mesh.hpp"
#include "gust.hpp"

namespace pg::art::blowers {
void housing(Mesh&);
void impeller(Mesh&);
inline Pose placement(int i,int level){
    return {gust::position(i,level>0?1:-1),rz(level>0?0.:pi)};
}
inline Pose rotor(Pose rack,int k,int level,double time){
    // Nine blades sweep past the grille. Matching the speed to the
    // requested flow keeps the animation in sync with the motor note.
    double speed=abs(level)*gust::revolutions;
    return rack*Pose{{(k-1.5)*3.2,0.,0.},ry(k*1.417+time*2.*pi*speed)};
}
} // namespace pg::art::blowers
