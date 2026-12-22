#pragma once
#include "dimensions.hpp"
namespace pg {
struct Compartment {
    enum Location { Lower, Upper, Rocker, Foot, Outer, Middle, Count };
    static constexpr int count=12,anchors=4;
    static constexpr int first[]={0,3,6,9,10,11,12};
    static constexpr const char* names[]={"Lower hinge","Upper hinge","Rocker","Footrest","Outer toe","Center toe"};
    using Origin=std::array<V,anchors>;
    struct Sample {
        double movement[Count]{}; // mm. Maxima at hinges, average at rocker
        V delta[count]{}; // rearward, inboard and up, mm
        double measured[count]{},error=0.;
        bool disconnected[count]{},valid=true;
    };
    int hand=1;
    Datum mark[count]{},rear[anchors]{};
    explicit Compartment(int side);
    static Pose align(const Origin& base,const Origin& now);
    static Location group(int i);
    Sample read(const ImpactFrame& base,const ImpactFrame& now,bool alignRear=true)const;
    static const Compartment& sideOf(int side);
};
// Rounded centimetres in the published tables, transcribed as mm.
// The model samples marked structure only. No dummy or injury scores.
struct OverlapRecord {
    const char* id;
    double mm[Compartment::Count];
};
inline constexpr OverlapRecord rightTest[]={
    {"CEP2501",{60,20,10,50,40,40}},
    {"VTP2510",{60,30,0,50,40,30}}
};
inline constexpr OverlapRecord leftTest[]={{"VTN2510",{30,30,10,20,20,-1}}};
struct Intrusion {
    int hand=0;
    bool reference=false;
    std::vector<Compartment::Sample> history;
    std::vector<double> force; // wheel-to-body normal force averaged over each tick
    explicit operator bool()const{return hand!=0;}
    void read(const ImpactClip&);
    int peak(int location)const;
};
}
