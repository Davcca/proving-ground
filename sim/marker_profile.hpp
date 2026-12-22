#pragma once
#include "site.hpp"
namespace pg {
struct MarkerBall {V p;double radius;};
// Shared by contact and the rear clearance display. 'pos' is the
// center of mass. Every sample follows the current pose of the object.
template<class Process>
void markerSurface(const LooseMarker& m,V pos,M r,Process fn){
    V base=pos-r.c*m.balance();
    double h=m.height(),s=m.scale;
    if(m.ball()){fn(MarkerBall{pos,m.radius()});return;}
    if(m.drum()){
        // A rounded side and two flat rims. The base must be able to
        // pivot over its outer edge under a push high on the shell.
        const double R=m.radius(),bead=.038*s;
        int n=m.type==MarkerType::Pin?10:4;
        for(int i=0;i<n;++i)fn(MarkerBall{base+r.c*mix(R,h-R,i/double(n-1)),R});
        constexpr double q=.7071067811865475;
        for(V d:{X,V{q,q},Y,V{-q,q},-X,V{-q,-q},-Y,V{q,-q}}){
            V rim=base+r*(d*(R-bead));
            fn(MarkerBall{rim+r.c*bead,bead});
            fn(MarkerBall{rim+r.c*(h-bead),bead});
        }
        return;
    }
    if(m.type==MarkerType::Delineator){
        // A separate light upright and a weighted socket, sampled closely
        // enough to catch the lip of the back wheel in a sideways slide.
        for(int i=0;i<=10;++i)fn(MarkerBall{base+r.c*mix(.07,1.11,i*.1),.07});
        for(int i:{-1,1})for(int j:{-1,1})
            fn(MarkerBall{base+r*V{.067*i,.075*j,.026},.026});
        return;
    }
    if(m.type==MarkerType::Cone){
        for(int i:{-1,1})for(int j:{-1,1})fn(MarkerBall{base+r*(V{i*.145,j*.145,.03}*s),.03*s});
        for(int i=0;i<5;i++){
            double t=(i+.5)*.2;
            fn(MarkerBall{base+r.c*mix(.09*s,h,t),s*(.147-.117*t)});
        }
    }else{
        int n=m.type==MarkerType::Flag?13:5;
        for(int i=0;i<n;++i){
            double rad=(n==13&&i>3?.055:m.radius());
            fn(MarkerBall{base+r.c*mix(m.radius(),h-rad,i/double(n-1)),rad});
        }
        if(n==13)for(int j=-1;j<=1;j++)
            fn(MarkerBall{base+r*(V{0.,m.flag*.429,2.38+.689*j}*s),.082*s});
    }
}
}
