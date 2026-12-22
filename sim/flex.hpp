#pragma once
#include "math.hpp"
namespace pg {
// Elastic modes of the sprung structure, superimposed on its rigid motion
// and the irreversible patch displacements. SI modal m and m/s.
constexpr int nFlex=9;
using Coordinates=std::array<double,nFlex>;
struct Flexure {
    Coordinates x{},v{};
    bool operator==(const Flexure&)const=default;
    bool valid()const;
    void step(const Coordinates& load,double mass,double dt,double& energy,double& kinetic,double& loss);
};
struct Shape {
    std::array<V,nFlex> u;
    V sum(const Coordinates& q)const{
        V x=u[0]*q[0];
        for(int i=1;i<nFlex;++i)x+=u[i]*q[i];
        return x;
    }
    void add(Coordinates& q,V f)const{
        for(int i=0;i<nFlex;++i)q[i]+=dot(u[i],f);
    }
};
Shape basis(V station);
}

