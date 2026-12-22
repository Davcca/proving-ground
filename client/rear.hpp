#pragma once
#include "renderer.hpp"
#include "parking.hpp"

namespace pg::art::rear {
// Each mirror is a separate pinhole view in the car's frame. We use a
// slightly wider field on the convex outer glasses. The center view starts
// at the back window, so the driver's head cannot block it.
struct Glass {
    V at{};
    Camera lens{};
    bool on=false;
};
using Glasses=std::array<Glass,3>;
inline Glasses mirrors(const Camera& head,double aspect,const Pose& car,const State& a){
    Glasses out{};
    auto& hit=a.shell.impactFrame;
    V front=unit(head.target-head.position),right=unit(cross(front,head.up)),up=cross(right,front);
    double hy=std::tan(head.fov*.5*deg),hx=hy*aspect;
    auto visible=[&](V at){
        V d=at-head.position;
        double z=dot(d,front);
        // Include corners of the glass, near-plane clipping, and lit
        // samples around the edge when the player turns their head.
        constexpr double rim=.132;
        return z+rim>head.near&&
            abs(dot(d,right)+z*head.shift*hx)<=z*hx+rim*(1.+hx*(1.+abs(head.shift)))&&
            abs(dot(d,up)+z*head.raise*hy)<=z*hy+rim*(1.+hy*(1.+abs(head.raise)));
    };
    V p=car*V{-.88,0,1.12};
    V center=car*V{1.738,.008,1.222};
    out[0]={center,{p,p-car.r.a*7.-car.r.c*.29,car.r.c,26.},visible(center)};
    for(int i=0;i<2;++i){
        auto& door=hit.parts[int(i?Panel::RightFront:Panel::LeftFront)];
        if(door.free||hit.housings[i].released||hit.mirrors[i]>=.66)continue;
        // The socket follows its door. Calibrate a plane normal from the
        // driver's seat and the desired look direction in the closed pose,
        // then reflect the actual eye ray when the door swings.
        int s=i?-1:1;
        V mount{2.004,.944*s,.976};
        Pose glass=door.moving?Pose{door.pose.p-door.pose.r*door.center,door.pose.r}:car;
        auto& mirror=out[i+1];mirror.at=glass*mount;
        if(!visible(mirror.at))continue;
        V normal=glass.r*unit(unit(eye-mount)+unit(V{-1.,s*.257,-.159}));
        V toHead=unit(head.position-mirror.at);
        if(dot(normal,toHead)<.08)continue;
        V aim=normal*(2.*dot(normal,toHead))-toHead;
        mirror.lens={mirror.at,mirror.at+aim,glass.r.c,26.,.097};
        mirror.on=true;
    }
    return out;
}

inline bool engaged(const Game& g){
    return (g.reviewing||g.lab?g.shown().state.inputs.gear:g.gear)<0;
}
inline const char* unavailable(const State& a){
    auto& lid=a.shell.impactFrame.parts[int(Panel::Deck)];
    if(lid.free)return "Camera disconnected";
    if(lid.moving&&abs(lid.angle)>.06)return "Close trunk lid";
    return nullptr;
}
inline Camera camera(Pose car){
    V at=car*V{spec::tail-.018,0.,.782};
    return {at,at-car.r.a-car.r.c*.495,car.r.c,73.,.033};
}
}

