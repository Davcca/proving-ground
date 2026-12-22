#pragma once
#include "math.hpp"
namespace pg {
// Barycentric coordinates of the nearest point to the origin. The shared
// vertices on either side of a crease have identical material velocities.
inline V facetWeights(V a,V b,V c){
    V u=b-a,v=c-a;
    double fa=-dot(u,a),ga=-dot(v,a);
    if(fa<=0&&ga<=0)return X;
    double fb=-dot(u,b),gb=-dot(v,b);
    if(fb>=0&&gb<=fb)return Y;
    double z=fa*gb-fb*ga;
    if(z<=0&&fa>=0&&fb<=0){
        double t=fa/(fa-fb);return {1-t,t,0};
    }
    double fc=-dot(u,c),gc=-dot(v,c);
    if(gc>=0&&fc<=gc)return Z;
    double y=fc*ga-fa*gc;
    if(y<=0&&ga>=0&&gc<=0){
        double t=ga/(ga-gc);return {1-t,0,t};
    }
    double x=fb*gc-fc*gb;
    if(x<=0&&gb>=fb&&fc>=gc){
        double t=(gb-fb)/((gb-fb)+(fc-gc));return {0,1-t,t};
    }
    return V{x,y,z}/(x+y+z);
}
}
