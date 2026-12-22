#pragma once
#include "mesh.hpp"
#include "crash.hpp"
#include "panelview.hpp"
namespace pg::art {
constexpr int glassMapSize=2048;
std::vector<uint8_t> fractureAtlas();
void fragments(const Car&,Mesh&,Mesh&,V eye,RGB paint);
// A material point on one of the seven restraint patterns. Each template
// is cut and stitched once, with time-varying pressure and window offsets
// evaluated by Metal. Positions can also be evaluated on the CPU in tests.
struct ClothValues {
    float x=0,y=0,z=0,w=0;
    constexpr ClothValues()=default;
    constexpr ClothValues(double a,double b,double c,double d=0):x(a),y(b),z(c),w(d){}
    constexpr ClothValues(V v,double d=0):ClothValues(v.x,v.y,v.z,d){}
    constexpr V xyz()const{return {x,y,z};}
};
struct ClothMotion {
    ClothValues age[7];
    float intrusion[2][21]{};
    float padding[2]{};
};
struct ClothPin {
    ClothValues a,b,c,d;
    F3 offset;
    uint32_t piece=0;
    uint32_t adjacent[4]{};
    V at(const ClothMotion& motion)const;
};
struct ClothRange {
    uint32_t vertex=0,vertices=0,index=0,indices=0;
};
struct ClothRig {
    Mesh pattern;
    std::vector<ClothPin> pins;
    std::array<ClothRange,7> pieces{};
};
static_assert(sizeof(ClothPin)==96&&sizeof(ClothMotion)==288);
ClothMotion drape(const State&);
const ClothRig& restraints();
void structureModel(const State&,Mesh&,int layer,double bonnet,bool service,int strip,
                    Pose body,const AssemblyView* stand=nullptr);
V beamCentroid(const FrameDef&,const ImpactFrame&,int j,bool upper);
void testFixture(Mesh&,int id,const State&,const Road&);
void roundedBarrier(Mesh&,const Object&);
}
