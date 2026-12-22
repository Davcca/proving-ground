#pragma once
#include "marker_profile.hpp"
#include "structure.hpp"
#include "lane_objects.hpp"

namespace pg {
inline const LooseMarker* markerDef(const Road& road,int i){
    if(!apronOpen(road)||i<0||i>=Markers::limit)return nullptr;
    if(i>=builder::LaneObjects::first){
        const auto& group=builder::placed(road.track);
        return group.contains(i)?&group.at(i):nullptr;
    }
    return i<int(site().markers.size())?&site().markers[i]:nullptr;
}
// The shell, tire, ground and inter-object solvers all use the same
// mass, center of rotation, inertia tensor and velocity at a contact.
inline SurfaceHit markerTire(V d,V axis,double radius){
    double width=dot(d,axis);
    V tread=reject(d,axis);
    double distance=norm(tread);
    double sideGap=abs(width)-.104,radial=distance-radius;
    V axle=width>=0.?axis:-axis;
    V normal=unit(tread,Z);
    SurfaceHit h;
    if(sideGap>0.&&radial>0.){
        V delta=axle*sideGap+normal*radial;
        h={unit(delta),norm(delta)};
    }else h=sideGap>radial?SurfaceHit{axle,sideGap}:SurfaceHit{normal,radial};
    return h;
}
struct MarkerRigid {
    const LooseMarker& m;
    V pos,v,w;
    M r;
    double mass,inertia,axial;
    MarkerRigid(const LooseMarker& m,Pose foot,const MarkerMotion& a,double factor=1.):
        m(m),pos(foot.p+foot.r.c*m.balance()),v(a.velocity.value()),w(a.spin.value()),r(foot.r),
        mass(m.mass()*factor),inertia(mass*(sq(m.height())*.084+sq(m.radius())*.32)),axial(inertia){
        // Empty plastic cylinders with closed ends. The ball's mass sits
        // close to its skin. All three are free to roll, spin and tumble.
        if(m.drum()){
            inertia=mass*(sq(m.height())*.104+sq(m.radius())*.42);
            axial=.86*mass*sq(m.radius());
        }else if(m.ball())axial=inertia=(2./3.)*mass*sq(m.radius());
    }
    void save(MarkerMotion& a)const{
        using Vec=MarkerMotion::Vec;
        a.offset=Vec::pack(pos-r.c*m.balance()-m.foot);
        a.along=Vec::pack(r.a);a.across=Vec::pack(r.b);
        a.velocity=Vec::pack(v);a.spin=Vec::pack(w);
    }
    template<class Process>void samples(Process fn)const{
        markerSurface(m,pos,r,fn);
    }
    V vel(V p)const{return v+cross(w,p-pos);}
    double response(V p,V n)const{
        V moment=cross(p-pos,n);
        double inv=1./mass+norm2(moment)/inertia;
        if(axial!=inertia)inv+=sq(dot(moment,r.c))*(1./axial-1./inertia);
        return inv;
    }
    V change(V p,V impulse)const{
        V moment=cross(p-pos,impulse);
        V spin=moment/inertia;
        if(axial!=inertia)spin+=r.c*(dot(moment,r.c)*(1./axial-1./inertia));
        return impulse/mass+cross(spin,p-pos);
    }
    void push(V p,V impulse){
        v+=impulse/mass;
        V moment=cross(p-pos,impulse);
        w+=moment/inertia;
        if(axial!=inertia)w+=r.c*(dot(moment,r.c)*(1./axial-1./inertia));
    }
};

struct MarkerLoad:MarkerRigid {
    int id;
    double impulse=0.,speed=0.,side=0.,work=0.,height=0.,indent=0.;
    V pressure{},deepest{};
    double rimImpulse=0.,rimWork=0.,rimInput=0.;
    MarkerLoad(const LooseMarker& def,const Markers& m,int id,double factor):
        MarkerRigid(def,m.pose(def,id),m.bodies[id],factor),id(id){}
    void pressed(V p,V j,V n,double depth,double normal,double closing,double y){
        work+=dot(j,vel(p)+.5*change(p,j));
        push(p,j);impulse+=normal;
        pressure+=n*normal;
        height+=dot(p-pos,r.c)*normal;
        if(depth>indent){indent=depth;deepest=n;}
        if(closing>speed){speed=closing;side=y;}
    }
    void commit(Markers& m,MarkerLoads::Face& face,double clock,double dt)const{
        if(impulse>0.){
            face.impulse+=max(0.,impulse-rimImpulse);face.work+=work-rimWork;
            face.rimImpulse+=rimImpulse;face.rimWork+=rimWork;face.rimInput+=rimInput;
            if(indent>0.){
                V n=unit(pressure,deepest);
                // Pressure can shift from one side of the bumper to the
                // other within a tick. Use a short average for the skin.
                if(face.depth>0.)n=unit(mix(face.normal.value(),n,sat(dt/.0015)),n);
                face.normal=MarkerMotion::Vec::pack(n);
                face.height=float(height/impulse);
            }
        }
        face.depth=float(max(indent,face.depth-dt*72.));
        if(!face.depth){face.normal={};face.height=0;}
        face.peak=max(face.peak,face.depth);
        if(impulse<=0.)return;
        auto& cell=m.bodies[id];save(cell);cell.rest=0;
        if(!m.live(id)){
            ++m.strikes;m.when=clock;m.speed=speed;m.side=side;m.impulse=impulse;
            uint64_t bit=1ull<<(id&63);
            if(!m.displaced(id)){++m.count;m.moved[id>>6]|=bit;}
            m.awake[id>>6]|=bit;
        }else if(clock-m.when<.018){
            m.impulse+=impulse;m.speed=max(m.speed,speed);
        }
    }
};
}
