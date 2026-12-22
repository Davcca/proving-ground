#include "crash.hpp"
#include "gust.hpp"
#include "arch.hpp"
namespace pg {
using namespace spec;
namespace {
// Torus-like shoulders on a solid hub/rim envelope. A continuous centre of
// pressure across the contact strip prevents a numerical tip from one edge
// to the other when running upright or lying on the hub face.
constexpr double shoulder=.025,halfWidth=spec::section*.5-shoulder;
V support(const Corner& w,V n){
    V axle=w.freeAxis,t=reject(n,axle);
    return -axle*(halfWidth*clamp(dot(n,axle)/.039,-1.,1.))
           -t*((w.rad-shoulder)/max(.029,norm(t)))-n*shoulder;
}
}
void releaseWheel(Car& car,int i){
    auto& a=car.state;auto& w=a.wheels[i];
    if(w.detached)return;
    w.freePos=car.hub(i);w.freeVel=car.hubVelocity(i);
    M frame=a.body.r*rz(w.angle)*rx(-side(i)*w.camber);
    w.freeAxis=frame.b;w.freeFront=frame.a;
    w.tumble=reject(a.body.r*(a.w+Z*w.steerV),w.freeAxis);
    w.detached=1;w.damage.shaft=1;
    w.load=w.compression=w.fx=w.fy=w.drive=w.steerTorque=w.slipPower=0;
    w.force=w.armForce={};w.dq=0;
    for(auto& b:w.tire.band)b.fx=b.fy=b.load=b.slipW=0;
}
void freeWheel(Car& car,int i,BodyLoad&,double dt){
    auto& a=car.state;auto& w=a.wheels[i];
    auto& s=a.shell;auto& road=car.spec.road;
    V axis=w.freeAxis;
    // In free flight, angular momentum is fixed in world coordinates.
    // Split the exact symmetric-top motion into precession about L and
    // spin about the axle. Keep phase continuous for rendering at release.
    V L=axis*(wheelI*w.omega)+w.tumble*wheelIt;
    M basis=ortho(w.freeFront,axis);
    M next=rotation(L*(dt/wheelIt))*basis*ry(-dt*w.omega*wheelI/wheelIt);
    basis=ortho(next.a,next.b);
    w.freeAxis=axis=basis.b;w.freeFront=basis.a;
    w.phase=wrap(w.phase+w.omega*dt);
    M spin=basis*ry(w.phase);
    V strain=w.form.strain(spin);
    if(road.track.enabled){
        V flow=gust::local(road.track,w.freePos);
        if(flow.y!=0.){
            V v=w.freeVel-road.wind;
            double axial=abs(dot(axis,unit(v-flow)));
            double projected=pi*sq(w.rad)*axial+2.*w.rad*spec::section*sqrt(max(0.,1.-axial*axial));
            w.freeVel+=gust::pressureDelta(v,flow,.81*projected)*(dt/wheelMass);
        }
    }
    w.freePos+=w.freeVel*dt-Z*(.5*gravity*dt*dt);
    w.freeVel.z-=gravity*dt;
    auto inverse=[&](V t){return t/wheelIt+axis*(dot(t,axis)*(1./wheelI-1./wheelIt));};
    auto impact=[&](V n,V arm,V other,double mu,double restitution,double inverseN=0.,double inverseBelt=0.){
        auto rel=[&](){return w.freeVel+cross(inverse(L),arm)-other;};
        auto mobility=[&](V n){
            V t=cross(arm,n);
            double result=1./wheelMass+dot(t,inverse(t))+inverseN;
            return inverseBelt?result+inverseBelt*sq(n.x):result;
        };
        auto apply=[&](V j){
            w.freeVel+=j/wheelMass;L+=cross(arm,j);
        };
        double v=dot(rel(),n);
        if(v>=0)return V{};
        double magnitude=-v*(1.+restitution*smooth(.6,2.,-v))/mobility(n);
        V normal=n*magnitude;
        apply(normal);
        V slip=reject(rel(),n);
        V tangent=cap(-slip/mobility(unit(slip)),mu*magnitude);
        apply(tangent);
        return normal+tangent;
    };
    auto external=[&](V arm,V n,V j){
        V p=w.freePos+arm;
        s.externalImpulse+=j;s.externalMoment+=cross(p,j);
        double normal=dot(j,n);
        w.transfer.external+=normal;
        s.transfer.outside+=normal;
        s.impulse+=normal;s.contact+=normal/dt;s.impact=max(s.impact,normal/dt);
    };
    // A released wheel often starts between the steel edge and a folded
    // wheelhouse. Keep the casing and rim law across the instant of release.
    // Impulsive projection on *both* sides creates a nearly rigid constraint
    // through the tyre which depends on the number of integration steps.
    auto casing=[&](V n,V arm,V other,double depth,double mass){
        arm+=n*depth;
        V rel=w.freeVel+cross(inverse(L),arm)-other;
        V torque=cross(arm,n);
        double inv=1./wheelMass+dot(torque,inverse(torque))+mass;
        double force=rimContact(depth,dot(rel,n),dt,inv,dot(axis,n));
        w.form.press(spin,n,arm-n*depth,depth,force);
        V shear=reject(rel,n);
        V j=(force*dt)*n-shear*min(.32/inv,.48*force*dt/sqrt(norm2(shear)+.35));
        w.freeVel+=j/wheelMass;L+=cross(arm,j);
        return j;
    };
    if(onSite(road))for(int j:terrainFor(road).nearby(w.freePos.x,w.freePos.y)){
        auto& o=terrainFor(road).objects[j];
        if(!o.deployed(road.track))continue;
        int layer;
        auto h=fixtureHit(car,w.freePos,axis,w.rad,o,strain,layer);
        double penetration=-h.gap;
        if(penetration<=0)continue;
        V arm=h.arm;
        V surface=layer>=0?a.bundles.velocity(o.bundle,layer):V{};
        V J=casing(h.normal,arm,surface,penetration,layer>=0?a.bundles.inverse(o.bundle,layer,-h.normal):0.);
        if(layer>=0)a.bundles.react(o.bundle,layer,-J);
        arm+=h.normal*penetration;
        external(arm,h.normal,J);
        if(j==0){
            V point=w.freePos+arm;
            s.wall.add(point.y-o.center.y,point.z,-J.x,.061);
        }
        if(j==2)s.pole.add(w.freePos+arm-o.center.flat(),J,dot(J,h.normal),.061);
    }
    if(a.trolley.enabled()){
        TrolleyFace sled(a.trolley,{});Footprint hit;
        V arm=foldedSupport(axis,w.rad,sled.frame.r.a,strain);
        if(sled.sample(a.trolley,w.freePos+arm,0.,0.,hit)){
            V J=casing(hit.normal,arm,hit.velocity,-hit.gap,hit.invMass);
            arm-=hit.normal*hit.gap;
            a.trolley.apply(hit,J/dt,{},dt);
            external(arm,hit.normal,J);
        }
    }
    V normal=a.soil.normal(road,w.freePos);
    V arm=w.form.stroke?foldedSupport(axis,w.rad,normal,strain):support(w,normal);
    V p=w.freePos+arm;
    double depth=(a.soil.height(road,p)-p.z)*normal.z;
    if(arch::near(road,w.freePos,.5)){
        arch::SurfacePoint q;
        if(arch::query(w.freePos,.44,q)){
            V foot=w.form.stroke?foldedSupport(axis,w.rad,q.normal,strain):support(w,q.normal);
            double bend=-dot(foot,q.normal)-q.gap;
            if(bend>depth){depth=bend;arm=foot;p=w.freePos+arm;normal=q.normal;}
        }
    }
    int plate=-1;
    if(a.bridges.near(road,w.freePos,.5)){
        tilt::Contact q;
        if(a.bridges.query(w.freePos,.44,q)){
            V foot=w.form.stroke?foldedSupport(axis,w.rad,q.normal,strain):support(w,q.normal);
            double bend=-dot(foot,q.normal)-q.gap;
            if(bend>depth){depth=bend;arm=foot;p=w.freePos+arm;normal=q.normal;plate=q.plate;}
        }
    }
    w.normal=normal;w.contact=p;
    if(depth>0){
        auto& surface=surfaces[int(a.shuttles.pavement(road,p,a.clock))];
        V platform=Platform::at(car.spec,a).velocity;
        if(plate>=0)platform=a.bridges.velocity(plate,p);
        else if(a.shuttles.active)platform.y+=a.shuttles.velocity(road,p,a.clock);
        int rotor=plate<0?rollers::slot(road.track,p):-1;
        if(rotor>=0)platform.x+=a.drums.velocity(rotor);
        V J=impact(normal,arm,platform,surface.friction*.78,.43,0.,rotor<0?0.:1./rollers::mass(road.track,rotor));
        if(rotor>=0)a.drums.react(rotor,J.x);
        if(plate>=0)a.bridges.react(plate,p,J);
        a.roadWork+=dot(J,platform);
        w.freePos+=normal*min(depth,.027);
        // Hysteresis in the casing limits coasting. Once the wheel lies
        // flat the finite contact area also resists spin about the normal.
        double load=dot(J,normal);
        L-=cap(L,w.rad*load*(surface.resistance+.36*sq(dot(axis,normal))));
    }
    w.omega=dot(L,axis)/wheelI;
    w.tumble=reject(L,axis)/wheelIt;
}
}
