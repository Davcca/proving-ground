#include "lane_objects.hpp"
#include "marker_profile.hpp"
#include "apron.hpp"
namespace pg::builder {
LaneObjects::LaneObjects(const Track& t){
    if(!t.objects||!t.valid())return;
    using P=Props;
    using M=MarkerType;
    for(int i=0;i<count;++i){
        auto add=[&](int side,M kind,double lateral){
            int k=2*i+side;
            auto& m=props[k];
            int tint=(gate(t.props(i))||kind==M::Ball)?apron::Blue:kind==M::Pin?apron::White:apron::Amber;
            m={kind,{line(i),center+lateral},0.,1.,tint};
            // Each join is level. The rims and feet extend onto the two
            // shapes. Rest the bottom sample on the highest supporting
            // surface, including asymmetric banks and beds.
            double z=0.;
            markerSurface(m,m.foot+Z*m.balance(),{},[&](MarkerBall s){
                if(t.near(s.p))z=max(z,t.rise(s.p)+s.radius-s.p.z);
            });
            m.foot.z=z;mask|=1u<<k;
        };
        auto pair=[&](M kind,double offset,double spacing){
            add(0,kind,offset+spacing*.5);
            add(1,kind,offset-spacing*.5);
        };
        switch(t.props(i)){
        case P::Wide:pair(M::Cone,0.,4.18);break;
        case P::Narrow:pair(M::Cone,0.,2.74);break;
        case P::Left:pair(M::Cone,1.35,3.16);break;
        case P::Right:pair(M::Cone,-1.35,3.16);break;
        case P::Drums:pair(M::Barrel,0.,3.13);break;
        case P::Gate:pair(M::Pin,0.,2.63);break;
        case P::Barrel:add(0,M::Barrel,0.);break;
        case P::BarrelLeft:add(0,M::Barrel,.93);break;
        case P::BarrelRight:add(0,M::Barrel,-.93);break;
        case P::Ball:add(0,M::Ball,0.);break;
        case P::BallLeft:add(0,M::Ball,.75);break;
        case P::BallRight:add(0,M::Ball,-.75);break;
        case P::Pin:add(0,M::Pin,0.);break;
        case P::Pair:pair(M::Pin,0.,.85);break;
        case P::Split:pair(M::Pin,0.,2.15);break;
        default:break;
        }
    }
}
const LaneObjects& placed(const Track& t){
    static const LaneObjects empty;
    if(!t.objects)return empty;
    struct Slot {Track key{};LaneObjects objects{};};
    thread_local std::array<Slot,3> slots;
    thread_local int hand=0;
    for(auto& slot:slots)if(slot.key==t)return slot.objects;
    auto& slot=slots[hand];
    hand=(hand+1)%int(slots.size());
    slot.key=t;slot.objects=LaneObjects(t);
    return slot.objects;
}
}

