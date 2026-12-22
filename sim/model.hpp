#pragma once
#include "markers.hpp"
#include "driveline.hpp"
#include "tilt.hpp"
#include "kick.hpp"
#include "rollers.hpp"
#include "bundles.hpp"
#include "site.hpp"
#include "rubber.hpp"
#include "soil.hpp"
#include "crash_state.hpp"
#include "trolley.hpp"
#include "wall.hpp"
#include "pole.hpp"
#include "cooling.hpp"
#include <bit>
#include <type_traits>
#include <cstddef>
namespace pg {
namespace spec {
constexpr double base=2.875, track=1.584, half=.792, nose=3.743, tail=-.977, width=1.850;
constexpr double radius=.33435, rim=.2286, section=.235, tireK=246000, wheelMass=46;
constexpr double wheelI=1.47, axleRatio=9.03, handLock=1.07*2*pi, rackLimit=.07895;
constexpr double wheelIt=.5*wheelI+wheelMass*section*section/12.;
constexpr double curbMass=1824, curbN=curbMass*gravity/4, hub=radius-curbN/tireK;
constexpr double atmosphere=101325, airR=287.05, volume=.0274, coldK=293.15;
constexpr double tick=.002;
constexpr uint32_t version=0x20261230;
constexpr double rpm=30./pi;
// Estimated drive-unit envelope. This still leaves headroom over the
// road-speed limit, including normal tire deflection and traction slip.
constexpr double motorTaper=16000./rpm,motorCut=18000./rpm;
constexpr double capacity=78.2*3.6e6;
}
// Marker positions use the rear axle. Centre the two axles about the
// gap between the front and rear belts at a standing launch.
inline constexpr double rollerStart=builder::begin+(builder::length-spec::base)*.5;
constexpr bool front(int i){return i<2;}
constexpr int side(int i){return i%2?-1:1;}
constexpr V hub0(int i){return {front(i)?spec::base:0,side(i)*spec::half,spec::hub};}
constexpr const char* wheelName(int i){return std::array{"FL","FR","RL","RR"}[i];}
// The previous little-endian file format used 64 bits for the study
// and 32 bits for the detached flag. Only the low bits were ever set.
// Populate the unused high bytes so old recordings select Road + 0 mm.
static_assert(std::endian::native==std::endian::little);
enum class Package : uint8_t { Road,Circuit,Raised,Count };
struct Suspension {
    Package type=Package::Road;
    int8_t trim=0; // mm of subframe spacing, additional to package height
    struct Tune { const char* name; int height; double coils,damping,bar,stop; };
    static constexpr Tune tune(Package p){
        switch(p){
        case Package::Raised: return {"Raised",74,1.38,1.50,1.,.034};
        case Package::Circuit:return {"Circuit",-12,1.32,1.31,1.22,.052};
        default:return {"Road",0,1.,1.,1.,.067};
        }
    }
    constexpr Tune tune()const{return tune(type);}
    constexpr int height()const{return tune().height+trim;}
    constexpr double lift()const{return height()*.001;}
    constexpr static bool valid(int i,int q){
        return i>=0&&i<int(Package::Count)&&q>=-20&&q<=20&&q%5==0;
    }
    constexpr bool valid()const{return valid(int(type),trim);}
    bool operator==(const Suspension&)const=default;
};
enum class Study : uint16_t { None,Pole,Wall,Mobile,PassengerOffset,DriverOffset };
constexpr bool instrumented(Study s){return s==Study::Pole||s==Study::Wall||s==Study::Mobile;}
struct Load {
    double driver=75,passenger=0,ballast=0;
    V cargo={-.29,0,.53};
    // Controlled reference launches only. Keeps the ordinary AWD car and
    // the different laboratory ballast configurations independent.
    // Reuse two high zero bytes in the original little-endian study
    // word, keeping both the setup digest and older recordings intact.
    Study study=Study::None;
    TireSet tires{};
    Suspension kit{};
    // Additional initial wear in 0.1 mm increments. The default has
    // the same 7.1 mm grooves and byte layout as the original tires.
    uint8_t worn=0;
    DriveKit drive{};
    constexpr double lostRubber()const{return worn*.0001;}
    constexpr double tread()const{return .0071-lostRubber();}
    constexpr int tenths()const{return 71-worn;}
    constexpr bool validTread()const{return worn<=65;}
    constexpr bool rearDriveOnly()const{return study==Study::Pole||study==Study::Mobile||study==Study::DriverOffset;}
    bool operator==(const Load&)const=default;
};
struct Mass {
    double kg=0;
    V center{};
    M inertia{V{},V{},V{}}, inverse{};
    bool operator==(const Mass&)const=default;
};
Mass ledger(const Load&);
enum class ShaftControl { Governed, GrossLiftReplay, LegacyReplay };
enum class ImpactPolicy { Current, LegacyReplay };
struct Controls {
    double steer=0,power=0,brake=0,park=0;
    int32_t gear=1; // +1 Drive, 0 Neutral, -1 Reverse
    uint32_t flags=0;
    enum Flag:uint32_t { NoTC=1,NoABS=2,NoESC=4,NoHold=8,Coast=16,Chill=32,Raw=64,SensorNoise=128,
                         LeftTurn=256,RightTurn=512,Hazards=768,Lamps=1024,
                         FrontLeft=2048,FrontRight=4096,RearLeft=8192,RearRight=16384,
                         Hood=32768,Trunk=65536,HighBeam=1u<<25 };
    static constexpr uint32_t doors=FrontLeft|FrontRight|RearLeft|RearRight;
    static constexpr uint32_t closures=doors|Hood|Trunk;
    // One-shot tire events live alongside door/lamp actions. Bits 29
    // to 31 remain reserved for the recorder's compatibility metadata.
    static constexpr uint32_t failures=0xffu<<17;
    static constexpr uint32_t buttons=Hazards|Lamps|closures|failures|HighBeam;
    static constexpr uint32_t failure(int event){
        // 1..4 rapid loss at FL, FR, RL, RR. 5..8 slower leak.
        return event>0&&event<=8?1u<<(16+event):0;
    }
    static constexpr int damagedCorner(int event){return (event-1)&3;}
    static constexpr double leakRate(int event){return event>4?.009:.106;}
    bool enabled(Flag disable)const{return !(flags&disable);}
    bool operator==(const Controls&)const=default;
};
struct Setup {
    Load load{};
    Road road{};
    double coldKPa=290, initialSOC=.80, packC=25;
    double grip=1, stiffness=1, damping=1, yield=1, drag=1, power=1, steeringAssist=1;
    V carrier{}; // Controlled low-friction side launch. Ordinary runs use a stationary road.
    uint32_t seed=0xa4b3012c, revision=spec::version;
    bool operator==(const Setup&)const=default;
};
struct Band { // ordered inner, center, outer
    double skin=20, depth=.0071;
    double sx=0,sy=0, load=0,slipW=0,mu=0,fx=0,fy=0;
    Surface surface=Surface::Dry;
    // A nonzero value is a spatially varying film, in millimetres.
    // Zero retains the surface's usual depth, including the ford.
    float film=0;
    double waterMM()const{return film>0.?double(film):material(surface).waterMM;}
    double drainage(Compound t=Compound::Road)const{
        return .26+.74*sat(depth/.007)*rubber::pattern(t).groove;
    }
    double hydro(double speed,double gas,Compound t=Compound::Road)const{
        return sat(waterMM()*.18)*smooth(15,38*sqrt(max(.28,gas))*drainage(t)+12,speed);
    }
    // The setup bench uses this same calculation at a stated reference
    // load and speed. A moving car supplies actual strip temperature,
    // combined wheel load, dirt, water film and effective ground material.
    double coefficient(const Material& mat,Compound t,double speed,double gas,double load,
                       double dirt,double grip,bool carrier)const{
        double tread=1-mat.wet*.37*(1-drainage(t));
        double mu=mat.friction*grip*rubber::temperature(t,skin)*tread;
        if(t!=Compound::Road)mu*=rubber::contact(t,surface,depth);
        if(carrier)mu=.035;
        mu*=clamp(1-.10*(load/spec::curbN-1),.69,1.12)*clamp(1-.31*sq(gas-1)-.37*max(0.,.43-gas),.42,1.);
        mu*=1-.765*hydro(speed,gas,t);mu*=1-.07*dirt;
        mu*=1-.058*mat.wet*sat(speed/45);
        return mu;
    }
    bool operator==(const Band&)const=default;
};
struct Tire {
    std::array<Band,3> band{};
    double carcass=20,gas=20,rimC=20,mass=0,kPa=290,leak=0,runout=0;
    static constexpr int sectors=32;
    std::array<double,sectors> flats{};
    static int sectorAt(double phase){return clamp(int((wrap(phase)+pi)*(sectors/(2*pi))),0,sectors-1);}
    static constexpr double sectorCenter(int k){return (k+.5)*(2.*pi/sectors)-pi;}
    double heatIn=0,heatOut=0, rollingW=0, totalWear=0, dirt=0, water=0;
    double outflow()const{return leak*sqrt(max(0.,kPa/290.));}
    double hottest()const{return max(band[0].skin,max(band[1].skin,band[2].skin));}
    int deepest()const{return int(std::max_element(flats.begin(),flats.end())-flats.begin());}
    double flatSpot()const{return flats[deepest()];}
    bool operator==(const Tire&)const=default;
};
struct Brake {
    double rotor=20,pad=20,pressure=0,absScale=1,wet=0,heat=0;
    double requested=0,actual=0,esc=0,frictionW=0;
    double fade()const{return .59*smooth(445,795,pad)+.21*smooth(615,835,rotor);}
    bool operator==(const Brake&)const=default;
};
struct Link {
    // Δ effective tie-rod length, permanent upright and bushing offsets, metres.
    double tie=0,buckle=0,camber=0,drag=0,damper=0,shaft=0,broken=0,arm=0;
    V mount{}, compliance{}, complianceV{};
    double peak=0,work=0,rub=0;
    bool operator==(const Link&)const=default;
};
struct WheelTransfer {
    // Signed exchange with live structural members after hub release.
    // Contact forces at a world obstacle are accounted for separately.
    // Work is the signed change in free-wheel kinetic energy from the
    // shell impulse alone. Loss is estimated damping and friction here.
    double impulse=0,peak=0,contact=0,work=0,loss=0;
    V vector{},firstMoment{}; // Ns in world axes, Nm s in vehicle coordinates
    double external=0.; // cumulative fixture impulse, attached and free
    std::array<double,5> zones{}; // outer, wheelhouse, opening, floor, other
    double farthest=0;
    int32_t nearest=-1,underLoad=0;
    bool operator==(const WheelTransfer&)const=default;
};
struct WheelForm {
    // Dominant flattened sector in the spinning wheel frame. The root
    // circle around the wheel bolts does not move. The face plane records
    // additional elastic squeeze against a fixture in world coordinates.
    static constexpr double root=.085;
    V axis{},normal{};
    double stroke=0.,face=0.,pressure=0.,work=0.;
    V strain(const M& rotation)const{return (rotation*axis)*(stroke/(spec::radius-root));}
    void press(const M& spin,V n,V arm,double depth,double force);
    bool valid()const{
        return stroke>=0.&&stroke<=.122&&pressure>=0.&&pressure<1.e9&&work>=0.&&work<1.e9&&
            abs(face)<20.&&norm2(normal)<1.001&&norm2(axis)<1.001&&
            (!stroke||(abs(norm2(axis)-1.)<1.e-6&&abs(axis.y)<1.e-6));
    }
    bool operator==(const WheelForm&)const=default;
};
struct Corner {
    // Travel and speed of the unsprung slider relative to the sprung frame.
    double q=0,dq=0,omega=0,phase=0;
    double angle=0,camber=0,steerV=0,align=0,steerTorque=0,trail=0;
    double spring=0,damperW=0,damperC=20,stop=0;
    double load=0,fx=0,fy=0,slip=0,alpha=0,compression=0,rad=spec::radius,re=spec::radius;
    double surfaceSpeed=0,sideSpeed=0,grip=0,slipPower=0,impact=0,lastComp=0;
    double drive=0,twist=0,bristle=0,axleSpeed=0;
    V contact{},normal=Z,force{},armForce{},freePos{},freeVel{},freeAxis=Y,freeFront=X,tumble{};
    Tire tire{};
    Brake brake{};
    Link damage{};
    WheelTransfer transfer{};
    WheelForm form{};
    Surface material=Surface::Dry;
    uint8_t detached=0;
    Compound compound=Compound::Road;
    Suspension kit{};
    constexpr V datum(int i)const{return hub0(i)-Z*kit.lift();}
    bool operator==(const Corner&)const=default;
};
static_assert(offsetof(Load,tires)==50&&offsetof(Corner,compound)==1549);
static_assert(sizeof(Load)==56&&offsetof(Load,kit)==52&&sizeof(Corner)==1552&&offsetof(Corner,kit)==1550);
struct Rack {
    double travel=0,rate=0,tieForce=0,torque=0,assist=0,kick=0;
    bool operator==(const Rack&)const=default;
};
constexpr double rackEnd(const Corner& wheel){
    return spec::rackLimit*(1.-.46*wheel.damage.arm);
}
struct Motor {
    double shaft=0,requested=0,permitted=0,torque=0,tc=1,loadNm=0;
    double electric=0,mechanical=0,temp=25,inverter=25,oil=25,efficiency=.95;
    double lash=0,diffSpeed=0,axleTorque=0,loss=0;
    bool operator==(const Motor&)const=default;
};
struct Power {
    Motor motor[2]{};
    double soc=.8,pack=25,coolant=25,volt=355,current=0,dc=0,dischargeLimit=0,chargeLimit=0;
    double usedJ=0,recoveredJ=0,heatJ=0,cooling=0,regen=0,regenDemand=0,compensate=0;
    double derate=1, cut=0,secondary=0,hold=0,traction=0,stability=0,antilock=0,holdTime=0;
    double filteredYaw=0,filteredX=0,filteredY=0;
    double wheelSense[4]{};
    bool operator==(const Power&)const=default;
};
enum class Part:uint32_t {Beam, Rail, Sill, Door, Pillar, Roof, Glazing, Floor, Pack, Mirror, Mount, Rear, Hood};
struct NodeDef { V p; double r; Part part; int corner; };
struct Node {
    V set{},elastic{},scratch{};
    double work=0,force=0,scuff=0,fracture=0;
    bool operator==(const Node&)const=default;
};
constexpr int maxNodes=128;
// A force measured by a fixture may act on a loose part alone. Keep the
// instrument intact and measure what actually reaches the chassis through
// a hinge, the body or a wheel that is still mounted.
struct BodyTransfer {
    double outside=0.,received=0.;
    V firstMoment{};
    void add(double amount,V station){
        received+=amount;
        firstMoment+=station*amount;
    }
    bool valid()const{
        return outside>=0.&&outside<1.e11&&received>=0.&&received<1.e11&&norm2(firstMoment)<1.e25;
    }
    bool operator==(const BodyTransfer&)const=default;
};
struct Structure {
    std::array<Node,maxNodes> node{};
    ImpactFrame impactFrame{};
    WallGrid wall{};
    PoleGrid pole{};
    Cooler cooler{};
    BodyTransfer transfer{};
    double pack=0,peakG=0,peakForce=0,contact=0,impulse=0;
    double crushWork=0,frictionWork=0,damperWork=0,springEnergy=0,impact=0,noise=0,drag=0;
    V lastHit{},hitNormal{},externalImpulse{},externalMoment{};
    // Shell contacts with the ground can coincide with a barrier strike.
    // Keep them in the energy ledger and out of the barrier instruments.
    V groundImpulse{};
    V fixtureImpulse()const{return externalImpulse-groundImpulse;}
    double barrierCrush=0,barrierWork=0,barrierVelocity=0,hitDuration=0,hitPeak=0,deltaV=0;
    int32_t lastNode=-1,lastObject=-1;
    bool operator==(const Structure&)const=default;
};
struct Lighting {
    // Buttons are impulses in the input recording. The relay state and
    // its phase are part of each simulation snapshot, including rewind.
    double start=0;
    uint32_t signal=0;
    uint16_t armed=0;
    // The former 16-bit dark field encoded dipped and off as 0 and 1.
    // Keep that binary layout when seeking an older drive.
    enum Beam:uint16_t {Dipped=0,Off=1,High=2};
    Beam beam=Dipped;
    bool dark()const{return beam==Off;}
    bool high()const{return beam==High;}
    void set(uint32_t value,double clock){
        start=clock;signal=value;armed=0;
    }
    uint32_t flash(double clock)const{
        if(!signal)return 0;
        double phase=(clock-start)*1.5;
        return phase-std::floor(phase)<.5?signal:0;
    }
    bool operator==(const Lighting&)const=default;
};
struct State {
    // origin of pose is the sprung center of mass. w is body-frame angular velocity.
    Pose body{};
    V v{},w{},accel{},angular{},seatG{},air{};
    std::array<Corner,4> wheels{};
    Rack rack{};
    Power ev{};
    Structure shell{};
    Trolley trolley{};
    Controls inputs{};
    Lighting lighting{};
    // Work done by the moving surface under the tyres, including
    // released wheels. Zero on all fixed roads.
    double distance=0,pathSpeed=0,latSpeed=0,roadWork=0,clock=0;
    uint64_t tick=0;
    uint32_t random=0,substeps=0;
    Markers markers{};
    tilt::Bank bridges{};
    soil::Bed soil{};
    bundles::Bank bundles{};
    MarkerLoads driven{};
    // A separate pool for the mountain's light plastic posts keeps the
    // old block of infield and custom-lane markers binary compatible.
    Markers posts{};
    kick::Bank shuttles{};
    rollers::Bank drums{};
    const Markers& latestMarker()const{return posts.when>markers.when?posts:markers;}
    bool stopLamps()const{return inputs.brake>.09||ev.regen>1630.||ev.hold>0.||ev.secondary>0.;}
    bool operator==(const State&)const=default;
};
// Up to and including the moving decks, before the optional loose bed.
inline constexpr size_t fixedState=offsetof(State,soil);
inline constexpr size_t stackState=offsetof(State,driven);
inline constexpr size_t drivenState=offsetof(State,posts);
static_assert(stackState+sizeof(MarkerLoads)==drivenState);
inline constexpr size_t postState=offsetof(State,shuttles);
static_assert(drivenState+sizeof(Markers)==postState);
inline constexpr size_t shuttleState=offsetof(State,drums);
static_assert(postState+sizeof(kick::Bank)==shuttleState);
static_assert(shuttleState+sizeof(rollers::Bank)==sizeof(State));
inline constexpr size_t soilState=offsetof(State,bundles);
static_assert(fixedState==598016);
static_assert(std::is_trivially_copyable_v<State> && std::is_trivially_copyable_v<Setup>);
// Oblique pole rig. The support slides under the tyres on a low-friction
// interface, then brakes. Euro NCAP v7.2 section 6.1 requires at least
// 80 ms of free travel after contact. The stop profile is an estimate.
// The US recording has no carrier trace, so retain uniform motion over
// its entire measured 200 ms interval.
struct Platform {
    V velocity{},travel{};
    static Platform at(const Setup& config,const State& state){
        V v=config.carrier;
        if(norm2(v)==0.)return {};
        auto& f=state.shell.impactFrame;
        double before=f.contactTime+(config.load.study==Study::Pole?.200:.100);
        if(!f.hit()||state.clock<=before)return {v,v*state.clock};
        constexpr double duration=.180;
        double t=sat((state.clock-before)/duration);
        // Primitive of the same cubic speed curve used at the wheels.
        double time=before+duration*t*(1.-t*t*(1.-.5*t));
        return {v*(1.-smooth(0.,1.,t)),v*time};
    }
};
struct Kinematics {
    V point,tangent,curvature;
    double camber=0,yaw=0,arm=0;
    V kingpin,inner,outer;
};
Kinematics geometry(const Corner&,int i,double rack);
double staticToe(const Corner&,int i); // Degrees, positive toe-in, rack and travel centered.
struct BodyLoad {V f{},m{};
    void add(V force,V lever){f+=force;m+=cross(lever,force);}
};
struct HubLoad {
    V r{},tangent{},bias{},vel{},force{},moment{};
    // Non-planar reactions only. The tread shear force already produces a
    // steering torque through trail and scrub, and is not an edge strike.
    V obstacle{};
    double closing=0,arm=0;
    double suspension=0,spinTorque=0;
    bool release=false;
    bool operator==(const HubLoad&)const=default;
};
struct Metrics {
    double mass=0,kinetic=0,potential=0,spin=0;
    V center{},momentum{},angular{};
};
namespace dyno {struct Stand;}
struct Car {
    Setup spec{};
    Mass sprung{};
    uint32_t massMask=0;
    State state{};
    explicit Car(const Setup& config={});
    void place(V rear,double yaw,double speed=0);
    void placeOnRoad(V rear,double yaw,double speed);
    void station(Location loc,bool flying=false);
    void step(Controls input,double dt=pg::spec::tick,ShaftControl shafts=ShaftControl::Governed,dyno::Stand* stand=nullptr,ImpactPolicy impacts=ImpactPolicy::Current);
    void substep(double h,ShaftControl shafts=ShaftControl::Governed,dyno::Stand* stand=nullptr,ImpactPolicy impacts=ImpactPolicy::Current);
    void advanceBody(std::array<HubLoad,4>& hubs,BodyLoad loads,double dt);
    void renew(bool temperature=true);
    Pose frame()const{return {state.body.p-state.body.r*sprung.center,state.body.r};}
    V hub(int i)const;
    V hubVelocity(int i)const;
    Metrics metrics()const;
    double speed()const{return dot(state.v,state.body.r.a);}
    bool healthy()const;
    double damage()const;
    uint64_t hash()const;
};
double pressure(double kg,double c,double volume=spec::volume);
double gasMass(double kPa,double c,double volume=spec::volume);
double tireVolume(double deflection);
double springForce(const Car&,int i,double &loss,double &stop);
void tireContact(Car&,int i,const Kinematics&,HubLoad&,double);
void updateThermal(Car&,int i,double);
void supervise(Car&,double,ShaftControl shafts=ShaftControl::Governed);
void transmit(Car&,double);
void equalize(Car&,const std::array<HubLoad,4>&,double);
void rotateWheel(Car&,int i,const Kinematics&,HubLoad&,double);
void rackStep(Car&,double);
void structure(Car&,BodyLoad&,std::array<HubLoad,4>&,double,ImpactPolicy=ImpactPolicy::Current);
void damageWheel(Car&,int i,V localForce,HubLoad&,double dt);
void releaseWheel(Car&,int i);
void freeWheel(Car&,int i,BodyLoad&,double);
const std::vector<NodeDef>& structureDef();
V deformed(const Structure&,V);

uint64_t digest(const void*,size_t,uint64_t hash=14695981039346656037ull);
}
