#pragma once
#include "model.hpp"
namespace pg {
struct Bond {int first,second;double compliance;};
const std::vector<Bond>& bonds();
struct SurfaceHit {V normal{};double gap=1e6;};
SurfaceHit nearestPoint(V p,const Object& o,double crush=0);
struct WheelHit {
    V normal{},arm{};
    double gap=1e6;
};
// World space. The contact arm is measured from the centre of the hub.
WheelHit wheelHit(V hub,V axis,double radius,const Object& o,double crush=0,V strain={});
// Preserve the full finite-width wheel search at the shoulder of a
// shifted tire. Use just the deepest separating plane across all five.
inline WheelHit fixtureHit(const Car& car,V hub,V axis,double radius,const Object& o,V strain,int& layer){
    layer=-1;
    auto& a=car.state;
    if(o.bundle<0||!yielding(car.spec.road))return wheelHit(hub,axis,radius,o,a.shell.barrierCrush,strain);
    WheelHit closest;
    for(int i=0;i<bundles::layers;i++){
        auto hit=wheelHit(hub,axis,radius,a.bundles.tier(o,i),0.,strain);
        if(hit.gap<closest.gap){closest=hit;layer=i;}
    }
    return closest;
}
V tyreSupport(V axis,double radius,V normal);
V foldedSupport(V axis,double radius,V normal,V strain);
double rimContact(double depth,double vn,double dt,double invMass=0.,double transverse=0.);
struct PairResult {
    double impulse=0,work=0,friction=0;
    V point{},normal{};
};
PairResult collide(Car& a,Car& b,double dt);
}
