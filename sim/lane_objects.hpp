#pragma once
#include "markers.hpp"

namespace pg::builder {
// The final sixteen motion records are available to the driver's lane.
// Two stable IDs per section mean section 8 can be edited without
// changing the identity of any object in sections 1 to 7.
struct LaneObjects {
    static constexpr int slots=2*count,first=Markers::limit-slots;
    static constexpr int id(int section,int side=0){return first+2*section+side;}
    static constexpr double line(int section){return begin+length*(section+1);}
    unsigned mask=0;
    std::array<LooseMarker,slots> props{};
    LaneObjects()=default;
    explicit LaneObjects(const Track&);
    bool contains(int i)const{
        return i>=first&&i<Markers::limit&&(mask&(1u<<(i-first)));
    }
    const LooseMarker& at(int i)const{return props[i-first];}
    template<class F> void each(F&& visit)const{
        for(auto bits=mask;bits;bits&=bits-1)visit(first+std::countr_zero(bits));
    }
};
// Immutable during each use. Keep the two drives in a comparison and
// the editor preview separate. Never retain this across a change of lane.
const LaneObjects& placed(const Track&);
constexpr bool gate(Props p){return p>=Props::Wide&&p<=Props::Gate;}
constexpr bool target(Props p){
    return p>=Props::Pin&&p<Props::Count;
}
constexpr bool ball(Props p){return p>=Props::Ball&&p<=Props::BallRight;}
struct Goals {
    int gates=0,targets=0,balls=0,drums=0,pairs=0;
    bool singlePair()const{return targets==2&&pairs==1;}
    explicit Goals(const Track& t){
        for(int i=0;i<count;i++){
            auto p=t.props(i);
            gates+=gate(p);balls+=ball(p);
            drums+=p>=Props::Barrel&&p<=Props::BarrelRight;
            if(target(p)){
                bool pair=p==Props::Pair||p==Props::Split;
                pairs+=pair;targets+=pair?2:1;
            }
        }
    }
};
}

