#include "site.hpp"
#include <iostream>
#include <random>
using namespace pg;

int main(){
    // Same triangles and distance kernel, tested against an unrestricted
    // column search without the slope-based early exit. Include deep
    // contacts, creases, exact grid seams and their immediate neighbours.
    std::mt19937_64 random(9842);
    auto sample=[&](){return double(random()>>11)*0x1p-53;};
    int total=0,hits=0;
    for(auto& terrain:site().relief){
        auto reference=terrain;
        for(auto& t:reference.tiles){t.extruded=false;t.stretch=1.e10;}
        constexpr double cell=Site::Relief::cell,step=Site::Relief::step;
        auto local=[&](int size,int seam){
            double q=cell*(1+(size-2)*sample());
            if(seam<3)q=std::round(q/step)*step+(seam?1.e-6*(sample()-.5):0.);
            return q;
        };
        for(int k=0;k<20000;k++){
            V p{terrain.x+local(terrain.nx,k%8),terrain.y+local(terrain.ny,k%11)};
            if(!terrain.contains(p))continue;
            p.z=site().height(p.x,p.y)+(k%13==0?-.29:-.06)+.3*sample();
            double r=k%39?.006+.134*sample():.249999;
            V n0{},n1{};
            double d0=reference.distance(p,r,n0),d1=terrain.distance(p,r,n1);
            if((d0<r)!=(d1<r)||(d0<r&&(d0!=d1||n0!=n1))){
                std::cerr<<"Terrain contact changed at "<<p.x<<" "<<p.y<<" "<<p.z<<"\n";
                return 1;
            }
            hits+=d0<r;
            ++total;
        }
    }
    std::cout<<total<<" probes, "<<hits<<" contacts with identical distance and normal\n";
    return hits<10000||total-hits<10000;
}
