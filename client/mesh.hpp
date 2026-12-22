#pragma once
#include "game.hpp"
#include <vector>
#include <functional>
#include <initializer_list>
#include <string>
namespace pg::art {
using RGB=uint32_t;
enum Kind:int {
    Matte, Body, Glass, BlackGlass, Chrome, Rubber, WheelMetal, Lens, Tail, Led, Brake,
    Interior, Display, Mirror, Ground, Marking, Hill, Tree, Board, Building, Trackside,
    Fabric, TyreLetter, Dust, TrailMark, Cone, WetMark, Particle, DashLight, Reverse, Plate, Grill, Rotor, Rim, Trim, Leather, RimBlack, Foliage, Cover, Indicator, Diagram, SurveyFloor, Airbag, Primer, Conduit, Fins, ScreenMesh, Brushed, BeadFoam, GrassTip, LoopTrack, Spray, PivotDeck, DrivingTip, Precast, Prismatic, FloodLens
};
struct Paint {
    RGB rgb;Kind kind=Matte;
    constexpr Paint(RGB c,Kind k=Matte):rgb(c),kind(k){}
};
constexpr Paint body{0xb0141f,Body},seam{0x160e12,Trim},chrome{0xd7d9de,Chrome},black{0x141519,Trim},
    dark{0x111216,Matte},rubber{0x181a1d,Rubber},glass{0x537989,Glass},canopy{0x161b23,BlackGlass},
    charcoal{0x24262a,Interior},leather{0x28282c,Leather},silver{0xb8bec3,WheelMetal},steel{0x818994,WheelMetal},
    whiteLED{0xe2f3ff,Led},redLED{0xff1723,Tail},redBrake{0xff1a19,Brake};
struct F3 {
    float x,y,z;
    constexpr F3(V v={}):x(v.x),y(v.y),z(v.z){}
    operator V() const{return {x,y,z};}
};
struct Vertex {
    F3 p,n;
    uint32_t color;
    float kind;
    float u=0,v=0;
    uint32_t joints=0,weights=0;
};
static_assert(sizeof(Vertex)==48);
inline uint32_t pack(RGB color,double alpha=1){
    return ((color&255)<<16)|(color&0xff00)|((color>>16)&255)|(uint32_t(255*sat(alpha)+.5)<<24);
}
RGB tint(RGB a,double f);
RGB colorMix(RGB a,RGB b,double t);
class Mesh {
public:
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    Pose pose{};
    double alpha=1;
    void reserve(size_t v,size_t i){vertices.reserve(v);indices.reserve(i);}
    void clear(){vertices.clear();indices.clear();}
    uint32_t vertex(V p,V n,Paint mat,double u=0,double v=0);
    void tri(uint32_t a,uint32_t b,uint32_t c);
    void quad(uint32_t a,uint32_t b,uint32_t c,uint32_t d);
    void triangle(V a,V b,V c,Paint);
    void face(V a,V b,V c,V d,Paint m,V n={});
    void box(V center,V size,Paint m,M rotation={});
    void precast(V center,V size,RGB shade,M rotation={});
    void bevel(V center,V size,double radius,Paint m,M rotation={},int segments=3);
    void ellipsoid(V c,V radii,Paint m,M rotation={},int steps=20,int slices=10);
    void cylinder(V a,V b,double r,Paint m,int sides=16,double r2=-1,bool caps=true);
    void line(const std::vector<V>& path,double radius,Paint m,int sides=6,bool closed=false);
    void profile(V center,V axis,const std::vector<V>& contour,Paint m,int radial=52,double start=0,double end=2*pi);
    void ring(V center,V axis,double radius,double tube,Paint m,int sides=48,int segments=8);
    void patch(int w,int h,Paint mat,const std::function<V(double,double)>& surface);
    void decal(V a,V b,V c,V d,Paint m,double u0=0,double v0=0,double u1=1,double v1=1);
    void bind();
    void append(const Mesh&,Pose transform={});
};
void makeTread(Mesh&,Compound);
struct Bodywork {
    std::array<Mesh,TireSet::count> tires;
    Mesh shell,windows,cabin,steering,wheel,brakes[2],discs[2],hardware,frontSeat,dashboard;
};
inline constexpr int markerGroup=100,apronGroup=8,archGroup=9,archLines=10,archDetail=11;
inline constexpr int worksLines=12,worksBase=13,worksDeck=14;
inline constexpr int tireStackGroup=worksDeck+tilt::count;
inline constexpr int passRoad=66,passDistant=67,passFittings=68,oldGate=69;
inline constexpr int postGroup=markerGroup+Markers::limit;
namespace farm {
inline constexpr int heads=70,count=12,rotors=heads+count,
                     foot=rotors+count,detail=foot+1,former=detail+1,signFoot=former+1;
static_assert(oldGate<heads&&signFoot<markerGroup);
struct Motion {Pose head,blades;double rate;};
Motion motion(const Turbine& tower,V wind,double time);
}
static_assert(tireStackGroup+bundles::count<=passRoad&&oldGate<markerGroup);
struct Sector {
    V center;double radius;
    uint32_t index,count;
    int group=0;
    int revision=0; // 0 shared, -1 previous hillside, +1 Timber Run
};
struct World {
    Mesh mesh;
    std::vector<Sector> chunks;
    uint32_t mark=0;
    void end(V center,double radius,int group=0);
};
struct Effects {Mesh hardware,marks,particles,targets;};
Bodywork makeCar(const fs::path& resources);
void surroundings(World&);
void mountain(World&);
namespace farm {void generate(World& w);}
void testAreas(World&);
void stackMesh(Mesh&,const Object&,const bundles::Stack&);
void apronLines(World&);
void loopTrack(World&);
void worksTrack(World&);
void apronProp(Mesh&,const LooseMarker&,Pose,const MarkerLoads::Face* pressure=nullptr);
void ground(World&,bool simplify=true);
void markings(World&);
void landscapes(World&);
void suspensionModel(const State&,Mesh&,int corner);
void movingParts(const Game&,Effects&,V eye,bool small=false);
void wheelWake(const Game&,Effects&,V eye);
constexpr V wheelPivot{1.8375,.375,.874};
constexpr V bonnetPivot=lids::bonnet;
inline Pose bonnetPose(double angle){
    M turn=ry(-angle);
    return {bonnetPivot-turn*bonnetPivot,turn};
}
constexpr double wheelTilt=.318;
constexpr V eye{1.285,.375,1.125};
constexpr V dashCenter{1.943,0,.889};
// The last four cells are tire-specific sidewall lettering. They do
// not introduce new road furniture or change any saved sign IDs.
constexpr int boardCols=4,boardRows=(int(Sign::Count)+TireSet::count-1+boardCols-1)/boardCols;
using ::pg::Sign;
void sign(Mesh& m,V center,V right,V down,Sign id,Kind kind=Board,RGB tint=0xffffff);
std::vector<V> spline(std::initializer_list<V> points,int steps=8);
V cubic(V a,V b,V c,V d,double t);
}
