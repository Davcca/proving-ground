#pragma once
#include "site.hpp"
#include <bit>
namespace pg {
struct Car;
// Store displacement relative to the original foot so a sleeping cone
// retains millimetre precision even at the far end of the runway.
struct MarkerMotion {
    struct Vec {
        float x=0,y=0,z=0;
        V value()const{return {x,y,z};}
        static Vec pack(V a){return {float(a.x),float(a.y),float(a.z)};}
        bool operator==(const Vec&)const=default;
    };
    Vec offset,along,across,velocity,spin;
    float rest=0;
    Pose pose(const LooseMarker& m)const{
        return {m.foot+offset.value(),ortho(along.value(),across.value())};
    }
    bool operator==(const MarkerMotion&)const=default;
};
struct Markers {
    static constexpr int limit=640;
    std::array<MarkerMotion,limit> bodies{};
    std::array<uint64_t,limit/64> moved{},awake{};
    uint32_t count=0,strikes=0;
    double when=0.,speed=0.,side=0.,impulse=0.;
    bool displaced(int i)const{return moved[i>>6]&(1ull<<(i&63));}
    bool live(int i)const{return awake[i>>6]&(1ull<<(i&63));}
    Pose pose(const LooseMarker& m,int i)const{
        return displaced(i)?bodies[i].pose(m):Pose{m.foot,rz(m.yaw)};
    }
    bool valid(const Road& road={},bool roadside=false)const;
    void step(Car& car,double dt,bool roadside=false);
    bool operator==(const Markers&)const=default;
};
static_assert(sizeof(MarkerMotion)==64);
// Retain ownership of a contact through rebound. An active marker receives
// shell forces at solver frequency instead of a second rigid hull impulse.
struct MarkerLoads {
    static constexpr int limit=16;
    static constexpr int object(int slot){return -4-slot;}
    static constexpr bool fixture(int id){return id<=object(0)&&id>=object(Markers::limit-1);}
    static constexpr int slot(int id){return -4-id;}
    uint16_t count=0;
    std::array<uint16_t,limit> ids{};
    uint16_t reserved[3]{};
    std::array<uint8_t,limit> kinds{};
    // Average pressure direction in world space, instantaneous and
    // peak local indentation, then momentum and work delivered to the
    // movable object by the panel solver in this encounter.
    struct Face {
        MarkerMotion::Vec normal{};
        float depth=0,peak=0,height=0;
        double impulse=0.,work=0.,rimImpulse=0.,rimWork=0.,rimInput=0.;
        bool operator==(const Face&)const=default;
        bool valid()const{
            return depth>=0.&&depth<=peak&&peak<5.&&abs(height)<5.&&
                   abs(norm2(normal.value())-double(depth>0.))<1.e-4&&
                   impulse>=0.&&impulse<1.e7&&abs(work)<1.e9&&
                   rimImpulse>=0.&&rimImpulse<1.e7&&abs(rimWork)<1.e9&&abs(rimInput)<1.e9;
        }
    };
    std::array<Face,limit> faces{};
    const Face* face(int id)const{
        for(int i=0;i<count;++i)if(ids[i]==id&&faces[i].depth>0.)return &faces[i];
        return nullptr;
    }
    bool contains(int id)const{
        for(int i=0;i<count;++i)if(ids[i]==id)return true;
        return false;
    }
    void select(const Car&,double dt);
    bool valid(const Road&)const;
    bool operator==(const MarkerLoads&)const=default;
};
static_assert(sizeof(MarkerLoads)==40+65*MarkerLoads::limit);
} // namespace pg
