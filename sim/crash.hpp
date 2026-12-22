#pragma once
#include "structure.hpp"
#include "absorber.hpp"
#include "bonnet.hpp"
#include <string_view>
namespace pg {
namespace arch { struct Envelope; }
enum class Stock : uint8_t { Al5,Al6,Extrusion,Casting,Mild,HSS,UHSS,Polymer,Laminate,Toughened,Polycarbonate,Count };
enum class Zone : uint8_t {
    Nose,Apron,Lamp,TailLamp,Wing,Quarter,Hood,Lid,FrontDoor,BackDoor,SillCover,Cant,Glass,Windscreen,RoofGlass,Backlight,Mirror,Shield,Tray,
    Reinforcement,CrashBox,FrontRail,UpperRail,RearRail,RearBeam,DoorBar,Sill,APost,BPost,CPost,RoofRail,Bow,FloorBeam,Enclosure,Tower,Cradle,DashBar,Cooling,FrontDrive,
    BeltRail,DoorEnd,InnerSill,LowerBeam,LowerBox,
    RearDrive,TrunkFloor,EndPanel,RearShelf,RearBrace,ToeBoard,WheelHouse,LowerRocker,
    RockerLip,DoorInner,LockCarrier,Count
};
constexpr int zoneCount=int(Zone::Count);
constexpr bool isSkin(Zone z){return z<Zone::Reinforcement;}
constexpr bool glazing(Zone z){return z>=Zone::Glass&&z<=Zone::Backlight;}
constexpr bool powerUnit(Zone z){return z==Zone::FrontDrive||z==Zone::RearDrive;}
struct Sheet {
    const char* name;
    double density,young,yield,hardening,ductility,rate; // kg/m³, GPa, MPa, ratio, effective true strain, log-rate factor
};
struct Collapse {
    // Effective bilinear-to-plateau folding response. Distances are
    // permanent local stroke (m), residual and drag are fractions.
    double onset=0,span=0,residual=1,drag=0,crest=0;
    double strength(double set,double stroke)const{
        if(span==0.)return 1.;
        double r=mix(1.,residual,smooth(onset,onset+span,set));
        if(r<1.&&set>stroke)r=mix(r,1.,smooth(0.,.079,set-stroke));
        // A closed extrusion develops a peak as the first fold
        // forms. Its shoulder subsides into the collapse plateau.
        if(crest>0.&&onset>0.&&set<1.4*onset){
            double x=set/onset;
            r*=1.+crest*smooth(.66,.89,x)*(1.-smooth(.98,1.4,x));
        }
        return r;
    }
};
struct Section {
    const char* name;
    Stock stock;
    double gauge,width,stability,stroke,elastic,drag; // mm, equivalent effective width mm, collapse ratio, m, m, damping factor
    Collapse collapse{};
    double area()const{return gauge*width;}
    const Sheet& metal()const;
};
const Section& section(Zone z);
const Sheet& stock(Stock s);
struct PatchDef {
    V at,center,normal;
    double radius=0,mass=0,k=0,yield=0,hardening=0,stroke=0,damping=0,crush=0;
    Zone zone{};
    int mount=-1;
    V web{};
    int root=-1;
};
// The front and rear closures each own their outer sheet, their
// frameless moving pane and their inner reinforcements. The fixed
// quarter glass behind the aft door remains on the body.
inline int doorOf(Zone z,V at){
    int right=at.y<0.;
    switch(z){
        case Zone::FrontDoor:case Zone::Mirror:return right;
        case Zone::BackDoor:return right+2;
        case Zone::Glass:if(at.x<.245)return -1;[[fallthrough]];
        case Zone::DoorBar:case Zone::DoorEnd:case Zone::BeltRail:case Zone::DoorInner:
            return right+(at.x<1.151?2:0);
        default:return -1;
    }
}
enum class JointType : uint8_t {Membrane,Diagonal,Seam,Beam,Spot,Mount,Retainer,Isolator,Hinge,Latch};
constexpr bool discrete(JointType k){return k>=JointType::Retainer;}
struct Mounting {
    std::array<int,3> link{},pickup{};
    std::array<double,3> chord{};
};
struct Member {
    int a,b;
    V axis;
    double length,k,compression,tension,bend,breakPoint,rate;
    JointType kind;
};
// Two layers of a stack can touch as a section folds up. Their contact
// carries compression through a remaining thickness, never tension.
struct Backing {
    int a,b;
    V axis;
    double gap,k,loss,span,limit,frictionMass;
};
// Two initially separate sets of patches. The actual partner is selected
// in the deformed body at each substep, including after a sideways slip.
struct LayerContact {
    std::vector<uint16_t> first,second;
    double elastic,hardening,friction;
};
struct Socket {
    int pickup=-1,support=-1,link=-1;
    double strength=0,travel=0;
};
struct PanelProbe {
    V at{};
    std::array<uint16_t,8> nodes{};
    std::array<float,8> weight{};
    V position(const ImpactFrame&)const;
};
struct PanelDef {
    // Chords of the mobile pressing, retaining the stiffness and yield
    // of the intact links but no connection across an open seam.
    struct Chord {int i,j;double limit,turn;int link=-1;};
    std::vector<uint16_t> nodes,boundary;
    std::vector<PanelProbe> outline;
    std::vector<Chord> sheet;
    std::array<Socket,mountSlots> sockets{};
    V out{};
    double area=0,thickness=0;
};
struct FrameDef {
    struct Bumper {int first=0;std::array<int,14> spans{};};
    std::array<Bumper,2> frontBumpers{};
    Bumper rearBumper{};
    int rearWall=0;
    std::vector<PatchDef> patch;
    std::vector<Member> links;
    std::vector<int> roofBonds;
    std::array<std::vector<int>,2> housings;
    std::array<Mounting,mountCount> assemblies;
    std::array<std::array<int,3>,2> isolators{}; // front, rear / LH, RH, longitudinal
    std::array<std::array<int,3>,5> closures{};  // FL, FR, RL, RR, bonnet
    std::array<std::array<int,2>,4> flanges{};
    std::vector<Backing> supports;
    std::vector<LayerContact> interfaces;
    std::vector<Absorber> foam;
    std::vector<Shape> shape;
    std::array<std::vector<int>,2> webbing;
    Coordinates envelope{};
    // Surface connectivity for geometric queries, independent of welds.
    std::vector<std::array<int,3>> faces;
    std::vector<std::vector<int>> adjacency;
    std::vector<Panel> part;
    std::array<PanelDef,panelCount> parts{};
    int outer=0;
    int cooling=0;
    FrameDef();
};
const FrameDef& frameDef();
void configureUnits(ImpactFrame& f,const Load& load);
V innerJoint(const ImpactFrame& f,int corner);
V outerJoint(const State& a,int corner);
void monitorAxles(Car& car);
inline V travel(const ImpactFrame& f,int i){
    if(f.shed[i]==ImpactFrame::independent)return f.point[i].displacement;
    return V(f.point[i].displacement)+frameDef().shape[i].sum(f.flex.x);
}
void assemblePanels(FrameDef&);
void advancePanels(Car&,double);
Mass carriedMass(const Load&,const ImpactFrame&);
void resetMass(Car&);
void relocatePanels(Car&,Pose old);
bool unlatch(Car&,Panel,double opening=0.);
void latch(Car&,Panel);
bool validPanels(const ImpactFrame&,bool full);
V worldPatch(const ImpactFrame&,int,Pose);
// travel() is the substrate coordinate used for the links and for skin
// blending. The contact patch on a folded bonnet also rides on its ribs.
inline V contactTravel(const ImpactFrame& f,int i){
    auto& p=frameDef().patch[i];
    V x=travel(f,i);
    if(p.zone==Zone::Hood)x.z+=HoodPoint(p.at).position(f);
    return x;
}
inline V plasticSet(const ImpactFrame& f,int i){
    auto& p=frameDef().patch[i];
    V x=f.point[i].permanent;
    if(p.zone==Zone::Hood)x.z+=HoodPoint(p.at).plastic(f);
    if(p.root>=0)x+=p.web*f.web[p.root].set;
    return x;
}
bool validFrame(const ImpactFrame&,bool full=false);
enum Deploy:int {
    DriverBag=1,PassengerBag=2,LeftCurtain=4,RightCurtain=8,MiddleBag=16,LeftSeat=32,RightSeat=64,
    BothCurtains=LeftCurtain|RightCurtain,SeatBags=LeftSeat|RightSeat|MiddleBag
};
void rollover(State&);
int paneIndex(Zone zone,V p);
V hoodFold(const ImpactFrame&,V original,V displacement);
double indentation(const Structure&,Zone zone,int side=0);
bool passClear(const Car&,double dt);
enum class ContactSearch { Bounded, Exhaustive };
void impactStep(Car&,BodyLoad&,std::array<HubLoad,4>&,const std::vector<int>& nearby,double dt,bool ground=false,bool terrain=false,const arch::Envelope* ribbon=nullptr,bool tilting=false,ContactSearch search=ContactSearch::Bounded);
void looseHousings(Car&,double dt);
void releaseHousing(Car&,int side);
struct CrushReadout {
    V at{},delta{},axis{};
    int node=-1,failed=0;
    double peak=0,permanent=0,area=0,energy=0,local=0;
};
CrushReadout survey(const Structure&,bool exteriorOnly=true);
}
