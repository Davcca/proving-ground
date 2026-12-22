#pragma once
#include "crash.hpp"
namespace pg::art {
using AssemblyView=std::array<Pose,panelCount>;
// The strain field remains in material coordinates after separation.
// Picking, section cuts and inspection geometry need the same rigid
// transformation that is applied to those coordinates in the vertex pass.
struct PanelView {
    const ImpactFrame& f;
    Pose body;
    const AssemblyView* stand=nullptr;
    Panel owner(int i)const{
        return stand||f.shed[i]==ImpactFrame::independent?frameDef().part[i]:Panel::Shell;
    }
    bool connected(int i,int j)const{
        return f.visible(i)&&f.visible(j)&&owner(i)==owner(j);
    }
    Pose pose(int i)const{
        auto id=owner(i);
        if(id==Panel::Shell)return {};
        if(f.moves(id))return f.parts[int(id)].relative(body);
        return stand?(*stand)[int(id)]:Pose{};
    }
    V at(int i,bool original=false)const{
        auto& d=frameDef().patch[i];
        if(original)return d.at;
        V delta=pg::travel(f,i);
        if(d.zone==Zone::Hood)delta=hoodFold(f,d.at,delta);
        return pose(i)*(d.at+delta);
    }
};
inline Pose swing(V pivot,V axis,double angle){
    M r=rotation(unit(axis)*angle);
    return {pivot-r*pivot,r};
}
inline AssemblyView openClosures(double amount){
    AssemblyView offsets{};
    for(int k=1;k<=4;k++){
        double s=panelSide(Panel(k));
        V base=k<3?V{2.307,.856*s,.385}:V{1.174,.879*s,.370};
        V axis=k<3?V{-.022,-.051*s,1.}:V{-.072,-.037*s,1.};
        offsets[k]=swing(base,axis,-s*amount*(k<3?1.085:1.168));
    }
    // The same swing as the live actuator. All three units turn
    // together until a mounting point is torn in a collision.
    auto& lid=offsets[int(Panel::Deck)];
    lid=swing(lids::deck,Y,lids::rearLimit*amount);
    offsets[int(Panel::LeftTail)]=offsets[int(Panel::RightTail)]=lid;
    return offsets;
}
inline AssemblyView spreadParts(double extension){
    AssemblyView offsets{};
    for(int k=1;k<panelCount;k++){
        Panel id=Panel(k);
        int side=panelSide(id);
        V shift;
        if(isDoor(id))shift={k<3?.163:-.126,1.19*side,.23};
        if(id==Panel::Hood)shift={.154,0.,1.074};
        if(id==Panel::Deck)shift={-.44,0.,.95};
        if(id==Panel::Nose)shift={1.39,0.,.16};
        if(id==Panel::Tail)shift={-1.42,0.,.145};
        if(wing(id))shift={.445,.934*side,.483};
        if(lightUnit(id))shift={k<=12?.943:-.872,.575*side,.377};
        offsets[k].p=shift*extension;
    }
    return offsets;
}
} // namespace pg::art
