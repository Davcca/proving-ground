#pragma once
#include "site.hpp"

namespace pg::arch {
// A bank-free helical loop. Coordinate s measures the length of the
// projection onto the x,z plane. The cross section is extruded along y.
constexpr V start{1530.,465.,0.};
constexpr double pitch=.09,half=4.,depth=1.16;
constexpr int count=360;
constexpr double entrance=136.;
inline bool paved(V p){return p.x>=1300.&&p.x<=1890.&&p.y>=433.&&p.y<=516.;}
inline bool bounds(V p,double margin=0.){
    return abs(p.x-(start.x+50.5))<50.6+margin&&abs(p.y-(start.y+10.1))<14.2+margin&&
           abs(p.z-29.)<30.3+margin;
}
inline bool near(const Road& r,V p,double margin=0.){
    return archOpen(r)&&bounds(p,margin);
}
struct Section {
    V at{},along=X,up=Z;
    double s=0.,r=0.;
    V point(double across=0.,double h=0.)const{return at+Y*across+up*h;}
};
const std::array<Section,count+1>& sections();
double length();
Section sample(double s);
struct SurfacePoint {
    V normal=Z;
    double gap=1.e7,s=0.,offset=0.;
    // Inward surface of the track and its distance, even when the
    // nearest face is the vertical edge or the underside.
    V up=Z;
    double height=0.;
    bool face=false;
    V tangent()const{return {up.z,0.,-up.x};}
};
// Search a narrow band around the complete deck, including its sides
// and soffit. World coordinates. A positive gap means separation.
bool query(V p,double reach,SurfacePoint& point);
// Bounds for patches of the shell. The tangent at the body is corrected
// for the tightest local radius before rejecting a patch.
struct Envelope {
    struct Piece {
        V origin{},n{},t{};
        double bend=0.;
    };
    Piece pieces[3]{};
    int size=0;
    bool outside(V point,double reach)const;
    bool nearBox(Pose box,V half,double margin)const;
    void localize(Pose body);
};
Envelope cover(V center);
void equip(Site&);
}
