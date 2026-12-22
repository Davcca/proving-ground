#include "model.hpp"
#include "crash.hpp"
#include "arch.hpp"
#include "dyno.hpp"
#include "gust.hpp"
namespace pg {
namespace {
BodyLoad airLoad(Car& car){
    auto& a=car.state;
    auto& c=car.spec;
    V v=a.body.r.inv(a.v-c.road.wind);
    double q=.5*1.204*norm(v)*c.drag;
    double trim=clamp(.004+abs(a.wheels[0].q-a.wheels[2].q),0.,.115);
    V f={-q*v.x*(.493+.075*trim+a.shell.drag),-q*v.y*1.37,-q*v.z*.73};
    BodyLoad b;b.add(f,V{1.29,0,.603}-car.sprung.center);
    b.add(Z*(q*abs(v.x)*(.046+trim*.4)),V{spec::base,0,.49}-car.sprung.center);
    b.add(Z*(q*abs(v.x)*(.081-trim*.2)),V{0,0,.49}-car.sprung.center);
    if(c.road.track.enabled){
        auto jet=gust::measure(car);
        b.f+=jet.force;b.m+=jet.moment;
    }
    a.air=b.f;
    return b;
}
}
void Car::step(Controls input,double dt,ShaftControl shafts,dyno::Stand* stand,ImpactPolicy impacts){
    auto& a=state;
    if(massMask!=a.shell.impactFrame.moving){
        // Resuming a raw state snapshot changes the set of flying parts.
        // Its COM position already uses the corresponding mass datum.
        sprung=carriedMass(spec.load,a.shell.impactFrame);
        massMask=a.shell.impactFrame.moving;
    }
    input.steer=clamp(input.steer,-1.,1.);
    input.power=sat(input.power);input.brake=sat(input.brake);input.park=sat(input.park);
    input.gear=clamp(input.gear,-1,1);
    if(input.gear && input.gear*speed()< -1.5){input.gear=0;input.brake=max(input.brake,.65);input.power=0;}
    a.inputs=input;
    if(input.flags&Controls::failures)for(int e=1;e<=8;++e)if(input.flags&Controls::failure(e)){
        auto& w=a.wheels[Controls::damagedCorner(e)];
        if(!w.detached)w.tire.leak=max(w.tire.leak,Controls::leakRate(e));
    }
    if(input.flags&Controls::closures)for(int j=0;j<6;j++)
        if(input.flags&(uint32_t(Controls::FrontLeft)<<j))unlatch(*this,Panel(j+1));
    auto& lamp=a.lighting;
    if(input.flags&Controls::Lamps)lamp.beam=lamp.dark()?Lighting::Dipped:Lighting::Off;
    else if(input.flags&Controls::HighBeam)lamp.beam=lamp.high()?Lighting::Dipped:Lighting::High;
    if(auto press=input.flags&Controls::Hazards){
        lamp.set(press==lamp.signal?0u:press,a.clock);
    }
    if(lamp.signal==Controls::LeftTurn||lamp.signal==Controls::RightTurn){
        double turn=a.rack.travel*(lamp.signal==Controls::LeftTurn?1.:-1.);
        if(turn>.012)lamp.armed=1;
        if(lamp.armed&&turn<.004)lamp.set(0,a.clock);
    }
    bool isolated=a.ev.cut>0.;
    double travel=norm(a.v)+3*norm(a.w);
    bool obstacles=onSite(spec.road)&&terrainFor(spec.road).obstacle(a.body.p,spec.road.track);
    bool fine=!onSite(spec.road)?spec.road.layout==Fixture::LeftStrike||spec.road.layout==Fixture::RightStrike:
        spec.road.track.near(a.body.p,3.8)||!terrainFor(spec.road).localFeatures(a.body.p.x,a.body.p.y).empty()||obstacles||arch::near(spec.road,a.body.p,3.8)||
        (a.bridges.near(spec.road,a.body.p,3.8)&&a.bridges.present(a.body.p,3.8));
    // Discretize fast approaches below the narrowest tread arc sample and subcycle stiff road edges.
    int n=std::max(1,int(std::ceil(dt*max(fine?2000.:1000.,fine?travel/.020:0.)-1e-8)));
    bool unstable=a.body.r.c.z<.973||a.body.p.z<sprung.center.z-.064;
    if(a.shell.impactFrame.awake||unstable||obstacles)
        n=max(n,int(std::ceil(dt*4000.-1e-8)));
    const auto& hit=a.shell.impactFrame;
    bool sliding=hit.episodeObject==-1;
    if(sliding&&hit.load>90000.)n=max(n,int(std::ceil(dt*5000.-1.e-8)));
    a.driven.select(*this,dt);
    // Keep fine updates on first touch. After that, a drum travelling
    // with the car can spend hundreds of ticks under very little load.
    // Follow pressure through release, using the same clock for the
    // target, the body and every tire. Static contacts take precedence.
    bool yielding=a.driven.count&&!obstacles&&(!hit.load||MarkerLoads::fixture(hit.episodeObject));
    if(a.driven.count&&!yielding)n=max(n,int(std::ceil(dt*8000.-1.e-8)));
    if(a.trolley.enabled()){
        n=max(n,int(std::ceil(dt*(hit.load>0.?16000.:8000.)-1.e-8)));
    }else if(yielding){
        bool approach=false;
        for(int j=0;j<a.driven.count;j++){
            const auto& target=a.driven.faces[j];
            if(target.impulse+target.rimImpulse==0.)approach=true;
        }
        double hz=approach||a.clock-a.markers.when<.004?7500.:4000.+2500.*smooth(500.,35000.,hit.load);
        n=max(n,int(std::ceil(dt*hz-1.e-8)));
    }else if(hit.load>0&&!sliding){
        // Limit the approach per contact update to 3 mm in the adaptive
        // range. Retain the approach speed through rebound. Small shunts
        // need fine steps too because only a few mm of trim compress.
        double strike=max(travel,hit.episodeSpeed);
        double hz=clamp(strike/.003,4500.,8000.);
        if(strike<5.)hz=8000.;
        if(hit.load>=800000.)hz=16000.;
        n=max(n,int(std::ceil(dt*hz-1.e-8)));
    }
    a.substeps=uint32_t(min(n,32));
    for(unsigned j=0;j<a.substeps;j++){
        substep(dt/a.substeps,shafts,stand,impacts);
        if(a.driven.count)a.markers.step(*this,dt/a.substeps);
    }
    if(spec.road.track.enabled&&soil::uses(spec.road.track))soil::settle(*this,dt);
    if(!a.driven.count&&onSite(spec.road)&&!original(spec.road))a.markers.step(*this,dt);
    if((a.posts.count||a.body.p.y>1270.)&&passOpen(spec.road.layout))a.posts.step(*this,dt,true);
    // Loose markers use their own two half ticks after the vehicle
    // step. Transfer their impulses before publishing the frame.
    if(a.drums.active)a.drums.advance(0.,spec.road.track);
    if(!isolated&&a.ev.cut>0.)lamp.set(Controls::Hazards,a.clock);
    a.tick++;
}
void Car::substep(double h,ShaftControl shafts,dyno::Stand* stand,ImpactPolicy impacts){
    auto& a=state;
    a.clock+=h;
    if(a.shuttles.active)a.shuttles.advance(a.clock);
    BodyLoad loads=airLoad(*this);
    if(stand)stand->restrain(*this,loads);
    std::array<HubLoad,4> hubs{};
    Kinematics geom[4]{};
    rackStep(*this,h);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        w.form.face=w.form.pressure=0.;
        if(w.detached)continue;
        auto& H=hubs[i];
        auto& g=geom[i]=geometry(w,i,a.rack.travel);
        w.steerV=clamp((g.yaw-w.angle)/h,-9.,9.);
        w.angle=g.yaw;w.camber=g.camber;
        H.r=g.point-sprung.center;H.tangent=g.tangent;
        V travel=g.tangent*w.dq+w.damage.complianceV;
        H.vel=a.body.r.inv(a.v)+cross(a.w,H.r)+travel;
        H.bias=cross(a.w,cross(a.w,H.r))+2*cross(a.w,travel)+g.curvature*sq(w.dq);
        H.suspension=w.spring=springForce(*this,i,w.damperW,w.stop);
        tireContact(*this,i,g,H,h);
    }
    if(a.trolley.enabled())a.trolley.predict(h);
    structure(*this,loads,hubs,h,impacts);
    supervise(*this,h,shafts);
    transmit(*this,h);
    if(spec.load.drive.clutches()!=Clutches::Open)equalize(*this,hubs,h);
    for(int i=0;i<4;i++)if(!a.wheels[i].detached){
        rotateWheel(*this,i,geom[i],hubs[i],h);updateThermal(*this,i,h);
    }
    advanceBody(hubs,loads,h);
    if(a.body.r.c.z<.58)rollover(a);
    for(int i=0;i<4;i++)if(hubs[i].release)releaseWheel(*this,i);
    auto& hit=a.shell.impactFrame;
    if(hit.moving||hit.waiting||hit.awake)advancePanels(*this,h);
    if(a.trolley.enabled())a.trolley.integrate(h);
    if(a.bridges.touched)a.bridges.advance(h,spec.road.deckDamping()*.01);
    if(a.bundles.live)a.bundles.advance(h);
    if(stand)stand->integrate(*this,h);
    else if(a.drums.active)a.drums.advance(h,spec.road.track);
}
}
