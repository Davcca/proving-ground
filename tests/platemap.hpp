#pragma once
#include "skin.hpp"
namespace pg::art {
// Test the bond to the sheet in the plate's own frame. Keep the
// original all-body visibility check for every still-attached surface.
// A loose bumper passing the camera at a different depth is a separate
// object, even if it happens to be in the line of sight.
struct PlateFrame {
    const ImpactFrame& f;
    Panel id;
    Pose transform{};
    explicit PlateFrame(const Car& car,bool front):f(car.state.shell.impactFrame),
        id(front?Panel::Nose:Panel::Deck){
        if(f.moves(id))transform=f.parts[int(id)].relative(car.frame());
    }
    V local(V p)const{return transform.local(p);}
    bool same(uint32_t code)const{
        Panel part=carrier(code);
        return id==part||(!f.moves(part)&&!f.moves(id));
    }
};
}
