#pragma once
#include "structure.hpp"
namespace pg {
// Rigid small-overlap fixture. The iron face is a straight metre and an
// analytic 115-degree return. The brace behind the edge is an estimate.
// Local X runs into the steel, Y goes outboard. Mirror once on entry/exit.
struct Flat150 {
    static constexpr double radius=.150,height=1.524,width=1.15,depth=.90,plate=.0381;
    static constexpr double theta=115.*deg;
    static constexpr V origin{depth*.5,width*.5,0},hub{radius,radius,0};
    static constexpr double c=-.42261826174069944,s=.9063077870366499;
    static constexpr V last=hub-V{c,s,0}*radius;
    static constexpr V vertices[]={
        {0,radius},last,{.45,last.y-(.45-last.x)*c/s},{radius+.431,.25},
        {depth,.59},{depth,width},{0,width}
    };
    static constexpr int count=std::size(vertices);
    static constexpr V mirror(V n,int hand){return {n.x,n.y*hand,n.z};}
    static constexpr bool curved(V n){return n.y<=0&&s*n.x-c*n.y<=0;}
    static double support(V axis,int hand){
        V d=mirror(axis.flat(),hand);
        double h=dot(d,vertices[0]);
        for(int i=1;i<count;++i)h=max(h,dot(d,vertices[i]));
        if(curved(d))h=max(h,dot(d,hub)+radius*norm(d));
        return h-dot(d,origin);
    }
    static SurfaceHit hit(V point,int hand){
        V p=mirror(point.flat(),hand)+origin;
        // The largest signed half-space violation is the interior distance.
        // On the outside project to the closest finite edge or the sector.
        V n{},closest{};
        double gap=-1e30,least=1e30;
        auto check=[&](V normal,V delta){
            double h=dot(normal,delta);
            if(h>gap){gap=h;n=normal;}
            double d=norm2(delta);
            if(d<least){least=d;closest=delta;}
        };
        V arm=p-hub;
        if(curved(arm)){
            V normal=unit(arm,-X);
            check(normal,arm-radius*normal);
        }
        for(int i=1;i<count;++i){
            V a=vertices[i],t=vertices[(i+1)%count]-a,delta=p-a;
            check(unit(-left(t)),delta-t*sat(dot(t,delta)/norm2(t)));
        }
        if(gap>0&&least>1.e-24){gap=sqrt(least);n=closest/gap;}
        n=mirror(n,hand);
        double z=abs(point.z)-height*.5;
        V up=point.z<0?-Z:Z;
        if(z>0&&gap>0){
            double r=sqrt(sq(gap)+sq(z));
            return {(gap*n+z*up)/r,r};
        }
        return z>gap?SurfaceHit{up,z}:SurfaceHit{n,gap};
    }
    // Visual tessellation only. Keep the 90-degree tangent in the ring.
    static constexpr int segments=46,points=segments+count-1;
    static V contour(int i,int hand){
        V b=i<=segments?hub-heading(i*theta/segments)*radius:vertices[i-segments+1];
        return mirror(b-origin,hand);
    }
};
}
