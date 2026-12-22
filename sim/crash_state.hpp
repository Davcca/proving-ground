#pragma once
#include "math.hpp"
#include "flex.hpp"
#include "bulkhead.hpp"
#include "panel.hpp"
namespace pg {
// Deformation coordinates are measured relative to the sprung frame. The
// active simulation uses doubles. Keeping the reduced modes and plastic
// history as floats makes a complete rewind snapshot practical.
struct Local {
    float x=0,y=0,z=0;
    constexpr Local()=default;
    constexpr Local(V v):x(float(v.x)),y(float(v.y)),z(float(v.z)){}
    constexpr operator V()const{return {x,y,z};}
    constexpr bool operator==(const Local&)const=default;
};
constexpr int pointLimit=3576,memberLimit=13664,supportLimit=1536;
constexpr int foamLimit=128,skinLimit=2500;
struct Cushion {
    float strain=0,elastic=0,crushed=0,viscous=0;
    bool operator==(const Cushion&)const=default;
};
enum class Counterface:uint8_t {None,Pole,Barrier,Ground,Foam,Honeycomb,Loose};
// Frame of the cylindrical die at the greatest inward stroke of a piece
// of sheet. The two directions are in sprung-body coordinates. Store one
// turn around the quantized normal, so decoding always gives a right angle.
// The record travels with the metal, independent of subsequent contacts.
struct Impression {
    int8_t x=0,y=0,z=0;
    uint8_t turn=0;
    uint16_t stroke=0; // 0.1 mm
    V raw()const{return {double(x),double(y),double(z)};}
    V normal()const{return unit(raw());}
    static V guide(V n){return unit(reject(abs(n.z)>.94?X:Z,n));}
    V axis()const{
        V n=normal(),b=guide(n);
        double a=turn*(2.*pi/256.);
        return b*cos(a)+cross(n,b)*sin(a);
    }
    void press(V n,V pole,V travel){
        double depth=dot(n,travel);
        if(!(depth>(stroke+.5)*.0001)||abs(dot(pole,n))>.01)return;
        stroke=uint16_t(min(65535.,std::round(1.e4*depth)));
        auto encode=[](double t){return int8_t(std::round(clamp(t,-1.,1.)*127.));};
        x=encode(n.x);y=encode(n.y);z=encode(n.z);
        V m=normal(),b=guide(m);
        double a=std::atan2(dot(pole,cross(m,b)),dot(pole,b));
        turn=uint8_t(int(std::round(a*256./(2.*pi)))&255);
    }
    bool valid()const{return stroke?abs(norm(raw())-127.)<.87:norm2(raw())==0.&&turn==0;}
    bool operator==(const Impression&)const=default;
};
struct Form {
    Local displacement{},velocity{},permanent{};
    // Accumulate before decimating to the display rate. These are normal
    // loads, not pressures. The two bytes below drive the visual heat map.
    float work=0,impulse=0,peakLoad=0,elastic=0;
    // Work dissipated by sliding, plus the tool and direction at peak
    // pressure. A line has no preferred end, so the angles wrap at pi.
    // On a post, poleMM locates its axis at this patch's height.
    float rubbing=0;
    int16_t poleMM=0;
    Counterface tool=Counterface::None;
    uint8_t streak=0;
    uint8_t scrape=0,pressure=0,tear=0,contact=0;
    bool operator==(const Form&)const=default;
};
enum class Pane:int {Left,Right,LeftRear,RightRear,Front,Roof,Rear,Count};
struct Break {
    Local start{};
    float time=0,intensity=0;
    constexpr bool operator==(const Break&)const=default;
};
// Permanent transverse offsets in 25 micron increments, projected onto
// the plane of the rest chord. A broken seam has no residual bending moment.
struct Fold {
    int16_t x=0,y=0,z=0;
    constexpr V get()const{return V{double(x),double(y),double(z)}*.000025;}
    void set(V a){
        auto encode=[](double t){return int16_t(std::round(clamp(t*40000.,-32767.,32767.)));};
        x=encode(a.x);y=encode(a.y);z=encode(a.z);
    }
    constexpr bool operator==(const Fold&)const=default;
};
struct Flute {
    double shortening=0,rise=0,speed=0,peak=0;
    double set=0,work=0,contact=0,thrust=0;
    bool valid()const{
        return rise>=0.&&rise<10.&&shortening>=0.&&shortening<15.&&abs(speed)<1000.&&
               peak>=shortening&&peak<15.&&abs(set)<10.&&work>=0.&&work<1.e9&&
               abs(contact)<1.e9&&abs(thrust)<1.e9;
    }
    constexpr bool operator==(const Flute&)const=default;
};
enum class Fitting:int { Headlamp,RearLight,Fascia,RearCover,Count };
constexpr int mountCount=2*int(Fitting::Count);
constexpr int mountIndex(Fitting part,int side){return 2*int(part)+side;}
struct Attachment{
    double angle=0,omega=0,bend=0,peakLoad=0,distortion=0,opened=0,disconnected=0;
    double equilibrium=0;
    std::array<double,3> brokenAt{},peakElastic{},peakSlip{};
    uint32_t mask=0;
    float loss=0;
    constexpr bool operator==(const Attachment&)const=default;
};
// Source records live in snapshots. Rendering evaluates chips and dust at
// the requested simulation time, including on an arbitrary backwards seek.
enum class Fragment : uint32_t { None,Glazing,Window,Headlight,TailLight,Fastener,Vent,Mirror,Paint,Count };
struct Release {
    V at{};
    double time=0;
    Local velocity{},outward{};
    float severity=0;
    Fragment type=Fragment::None;
    int32_t object=-1;
    uint32_t seed=0;
    constexpr bool operator==(const Release&)const=default;
};
struct ImpactStamp{
    double time=0,impulse=0,peak=0;
    constexpr bool operator==(const ImpactStamp&)const=default;
};
// Pose of the detached housing in world coordinates. Its collision
// geometry and visual mesh use the same local datum and orientation.
struct LooseHousing {
    Pose frame{};
    V velocity{},spin{};
    double released=0,rest=0;
    constexpr bool operator==(const LooseHousing&)const=default;
};
struct Bearing {
    // Strongest contact with a second layer over the history of the run.
    // 16 N per code. A zero load has no associated point.
    uint16_t peak=0,other=0;
    float impulse=0;
    void add(int j,double load,double dt){
        impulse+=float(load*dt);
        if(load<16.*peak+8.)return;
        peak=uint16_t(min(65535.,load/16.+.5));other=uint16_t(j);
    }
    double load()const{return peak*16.;}
    bool operator==(const Bearing&)const=default;
};
struct Bushing {
    float reach=0,peak=0;
    double released=0;
    bool operator==(const Bushing&)const=default;
};
struct JointTravel {
    // Signed excursion of the sliding joint and its largest departure
    // from design length, before shaft or upright separation.
    float plunge=0,extreme=0;
    double failed=0;
    bool operator==(const JointTravel&)const=default;
};
constexpr V housingCentre(int i){return {2.045,i==0?.945:-.945,.975};}
struct ImpactFrame {
    Flexure flex{};
    std::array<Bulkhead,2> web{};
    std::array<Form,pointLimit> point{};
    std::array<Impression,skinLimit> impressions{};
    std::array<float,memberLimit> extension{};
    std::array<float,memberLimit> strainEnergy{};
    std::array<Fold,memberLimit> folds{};
    std::array<uint8_t,memberLimit> failure{};
    std::array<float,supportLimit> bedding{};
    std::array<uint8_t,supportLimit> separation{};
    // The test fleet also contains RWD cars. A missing part has neither
    // a pressure surface nor any load-bearing connections from the start.
    static constexpr uint8_t absent=2,independent=3;
    std::array<uint8_t,pointLimit> shed{}; // 0 attached, 1 shed, 2 never present, 3 on a movable part
    bool visible(int i)const{return !shed[i]||shed[i]==independent;}
    std::array<PanelMotion,panelCount> parts{};
    uint32_t moving=0,waiting=0;
    double carriedEnergy=0;
    bool moves(Panel part)const{return (moving&panelBit(part))!=0;}
    std::array<Bearing,pointLimit> bearing{};
    std::array<Cushion,foamLimit> foam{};
    std::array<Bushing,6> mountsEV{};
    std::array<Bushing,15> closures{}; // four doors and hood, two hinges and latch each
    std::array<JointTravel,4> joints{};
    std::array<LooseHousing,2> housings{};
    std::array<Break,int(Pane::Count)> panes{};
    // Replays hash all bytes. Name both alignment gaps to initialize them on reset.
    uint32_t reservedHood=0;
    std::array<Flute,17> hood{};
    std::array<Attachment,mountCount> mounts{};
    std::array<double,2> clips{},lamps{},tailLamps{},deckClips{},mirrors{};
    std::array<double,4> pinch{};
    // Quantities in SI. Indexing uses the deterministic assembly build order.
    double contactTime=0,lastTime=0,quiet=0,speed=0,angle=0;
    double peakDisplacement=0,stroke=0,work=0,loss=0,spring=0,modal=0,external=0;
    double normalWork=0,shearWork=0,ruptureWork=0,pulse=0,impulse=0,tyreWork=0;
    double escaped=0,fastest=0;
    double internalImpulse=0,internalSlip=0,overlap=0;
    double deployment=0,curtainsAt=0,seatsAt=0,frontAt=0;
    double shunt=0,load=0,peakLoad=0;
    double lower=.121;
    double episodeTime=0,episodeSpeed=0,episodeAngle=0;
    V episodeAt{},episodeNormal{};
    int32_t episodeObject=-1,episodeNode=-1,episodes=0;
    uint32_t reservedStrikes=0;
    std::array<ImpactStamp,12> strikes{};
    V first{},normal{},center{},axis{},impulseVector{},approach{},plane{};
    V recentImpulse{};
    // Smoothed axial impulse, closing work and lateral first moment for
    // staging the visual restraints. Independent of structural strength.
    V frontPulse{},sidePulse{};
    int32_t firstNode=-1,deepest=-1,object=-1,broken=0,touched=0,airbags=0,awake=0,peakIndex=-1;
    std::array<Release,36> debris{};
    bool hit()const{return firstNode>=0;}
    bool operator==(const ImpactFrame&)const=default;
};
static_assert(sizeof(Form)==64&&sizeof(Bearing)==8&&sizeof(ImpactFrame)<512*1024);
}
