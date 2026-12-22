#pragma once
#include "math.hpp"
#include <span>
namespace pg {
enum class TrolleyType:uint32_t {None,Progressive,Side,Crab};
struct Honeycomb {
    double compression=0,v=0,set=0,work=0,load=0;
    bool operator==(const Honeycomb&)const=default;
};
struct Footprint {
    V normal{},velocity{},arm{},rigid{};
    double gap=0,invMass=0;
    int index[4]{};
    double weight[4]{};
};
struct FaceConstraint {
    Footprint contact{};
    V freeVelocity{},reaction{};
    int node=0;
    double compliance=0,k=0,viscous=0,mu=0;
    double hard=0,knee=0;
};
// The cart travels freely in the ground plane. Its deformable impact face
// is a set of compression modes. A load is split conservatively across the
// vertices of the nearest facet using their barycentric weights.
struct Trolley {
    static constexpr int id=-2,rows=8,cols=20;
    double mass()const{return crab()?1367.:1400.;}
    // US configuration 2 yaw inertia per 49 CFR 587.6. European cart
    // uses a separate inertia estimate with its longer wheelbase.
    double inertia()const{return crab()?2572.:2190.;}
    TrolleyType kind=TrolleyType::None;
    uint32_t reservedCenter=0; // Existing replay alignment bytes are part of the state hash.
    V center{},v{},impulse{},reaction{};
    double yaw=0,spin=0,torque=0,work=0,loss=0,maxSet=0,energy=0,peakLoad=0;
    std::array<Honeycomb,cols*rows> cells{};
    bool enabled()const{return kind!=TrolleyType::None;}
    bool crab()const{return kind==TrolleyType::Crab;}
    bool side()const{return kind==TrolleyType::Side||crab();}
    int columns()const{return side()?cols:16;}
    int size()const{return columns()*rows;}
    double width()const{return crab()?1.6764:side()?1.70:1.;}
    double height()const{return crab()?.5588:side()?.50:.568;}
    double low()const{return crab()?.2794:side()?.30:.15;}
    double depth()const{return crab()?.4826:side()?.5:.79;}
    double face()const{return 1.5+depth();}
    double transverse()const{return side()?0.:.35;}
    double stepU()const{return width()/columns();}
    double stepZ()const{return height()/rows;}
    double pitchU(int i)const{return (i%columns()+.5)*stepU()-width()*.5;}
    double pitchZ(int i)const{return (i/columns()+.5)*stepZ()+low();}
    double recess(int i)const;
    double forceLimit(int i,double compression)const;
    double kinetic()const{return .5*(mass()*norm2(v)+inertia()*sq(spin));}
    void start(TrolleyType which,V target,double speed,double approach);
    void predict(double dt);
    void apply(const Footprint&,V reactionOnCar,M body,double dt);
    void solve(std::span<FaceConstraint>,M body,double dt);
    void integrate(double dt);
    bool healthy()const;
    bool operator==(const Trolley&)const=default;
};
struct TrolleyFace {
    Pose frame{};
    V angular{},velocity{};
    double depth[Trolley::cols*Trolley::rows];
    TrolleyFace(const Trolley& t,const Pose& car);
    bool sample(const Trolley& t,V x,double radius,double margin,Footprint& hit)const;
};
}
