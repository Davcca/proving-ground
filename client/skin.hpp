#pragma once
#include "mesh.hpp"
#include "crash.hpp"
#include "panel.hpp"
namespace pg::art {
// Packed layout shared with the Metal gather kernel. The low eight bits are
// the surface treatment. Bits 8–10 identify a pane + 1, 11–15 select
// the moving assembly, 16–23 are the material and bit 24 marks the cabin.
constexpr Panel carrier(uint32_t code){return Panel((code>>11)&31);}
struct SkinBinding {
    F3 p{};
    uint32_t code=0;
    uint16_t patches[16]{},weights[16]{};
    uint32_t oldJoints=0,oldWeights=0;
    float influence=1,detail=0;
};
struct NormalFan {
    F3 n{};
    uint32_t start=0,count=0;
};
struct Edges {uint32_t a,b;};
// First ring, then longer fibres along the panel surface.
struct Seam {uint32_t start,count;};
struct Fibre {uint32_t next;float slack;};
// A material point on the skin and its inner pressing share the same
// tangent frame even when the two meshes have different triangulations.
struct Hem {
    uint32_t target,a,b,c;
    F3 weights,normal;
};
struct GasSpring {
    uint32_t first=0,count=0,upper=0,lower=0;
};
static_assert(sizeof(Hem)==40);
// Measure a wider piece of the supporting panel than the registration
// plate itself. This leaves room to re-space the metal along a deep dent.
using Strip=std::array<SkinBinding,97>;
using PlateGuide=std::array<std::array<Strip,3>,2>;
constexpr int platePoints=51;
struct PlatePoint {F3 position;float turn;};
using PlateCurves=std::array<std::array<PlatePoint,platePoints>,2>;
struct Rig {
    std::vector<SkinBinding> bindings;
    std::vector<NormalFan> normals;
    std::vector<Edges> corners;
    std::vector<Seam> seams;
    std::vector<Fibre> fibres;
    std::vector<Hem> hems;
    std::array<GasSpring,2> springs{};
    PlateGuide plates{};
};
static_assert(sizeof(SkinBinding)==96&&sizeof(NormalFan)==20&&sizeof(Edges)==8&&sizeof(Seam)==8&&sizeof(Fibre)==8);
Rig skinRig(Bodywork& art);
struct Dies {
    Pose body{};
    double crush=0.;
    std::array<const Object*,5> tools{};
    const Road* road=nullptr;
    const soil::Bed* bed=nullptr;
    bool loose=false;
    V bend(V p,V up)const;
};
std::array<double,2> bendPlates(const PlateGuide&,const ImpactFrame&,PlateCurves&,const Dies&);
void frontAssembly(const ImpactFrame&,Mesh&,bool foam);
void rearAssembly(const ImpactFrame&,Mesh&);
void conformBeam(Mesh&,const Dies&,const PlateCurves&,double pitch);
}
