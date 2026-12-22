#include "crash.hpp"
#include "arch.hpp"
#include "body_points.hpp"
#include "flat150.hpp"
#include <stdexcept>
namespace pg {
using namespace spec;
const std::vector<NodeDef>& structureDef(){
    static const auto nodes=[]{
        std::vector<NodeDef> v;
        auto add=[&](V p,double r,Part kind,int corner=-1){v.push_back({p,r,kind,corner});};
        // Outer contact patches share load with inner rails, rockers and towers.
        for(int i=-3;i<=3;i++){
            double y=i*.222;
            add({nose-.158-.322*y*y,y,.422},.158,Part::Beam);
            add({tail+.165+.207*y*y,y,.495},.165,Part::Rear);
            add({3.37-.27*y*y,y,.563},.142,Part::Hood);
            add({-.682+.22*y*y,y,.77},.138,Part::Rear);
        }
        for(int side:{1,-1}){
            double s=side;
            for(double x:{.485,.795,1.105,1.415,1.725,2.035,2.345}){
                add({x,s*.744,.317},.159,Part::Sill);
                add({x,s*.753,.658},.163,Part::Door);
            }
            add({2.201,s*.9755,.965},.069,Part::Mirror);
            for(double x:{.204,1.143,2.25})add({x,s*.664,.994},.134,Part::Pillar);
            for(double x:{-.526,.018,2.872,3.349})add({x,s*.774,x<1?.706:.665},.142,Part::Door);
            for(double x:{.32,.62,.92,1.22,1.52,1.82})add({x,s*.452,1.269-.108*sq(x-1.17)},.138,Part::Roof);
            // The isolated two-body test shares the same datum locations.
            auto anchor=[&](V at,Part kind){
                at.y*=s;
                add(at,.105,kind,(at.x>1?0:2)+(s<0));
            };
            anchor(body::lower[1],Part::Rail);
            anchor(body::lower[2],Part::Mount);
            anchor(body::lower[6],Part::Rail);
            anchor(body::lower[5],Part::Mount);
            anchor(body::frontBay[0],Part::Mount);
            anchor(body::frontBay[1],Part::Mount);
        }
        for(double x:{.24,.767,1.29,1.817,2.346,2.87}){
            for(double y:{-.47,0.,.47})add({x,y,.318},.18,Part::Pack);
        }
        for(double x:{.25,.78,1.31,1.84}) add({x,0,1.252-.133*sq(x-1.2)},.188,Part::Glazing);
        if(v.size()>maxNodes)throw std::logic_error("body cage capacity exceeded");
        return v;
    }();
    return nodes;
}
const std::vector<Bond>& bonds(){
    static const auto links=[]{
        std::vector<Bond> list;
        const auto& d=structureDef();
        for(size_t i=0;i<d.size();i++)for(size_t j=0;j<i;j++){
            double l=norm(d[i].p-d[j].p);
            if(l<.57)list.push_back({int(i),int(j),(.57-l)/.57});
        }
        return list;
    }();
    return links;
}
SurfaceHit nearestPoint(V p,const Object& o,double crush){
    M R=o.rotation();V v=R.inv(p-o.center);
    V size=o.half;
    if(o.kind==Solid::Foam){v.x-=crush*.5;size.x-=crush*.5;}
    if(o.edge()){
        auto h=Flat150::hit(v,o.edge());h.normal=R*h.normal;return h;
    }
    if(o.round()){
        double a=norm(v.flat())-size.x,b=abs(v.z)-size.z;
        V n=unit(v.flat());
        if(a>0&&b>0)return {R*unit(n*a+Z*(b*sign(v.z))),sqrt(sq(a)+sq(b))};
        return a>b?SurfaceHit{R*n,a}:SurfaceHit{Z*double(sign(v.z)),b};
    }
    V delta{v.x-clamp(v.x,-size.x,size.x),v.y-clamp(v.y,-size.y,size.y),v.z-clamp(v.z,-size.z,size.z)};
    double d=norm(delta);
    if(d>1e-10)return {R*(delta/d),d};
    double best=-1e9;V n{};
    for(int k=0;k<3;k++){
        if(abs(v[k])-size[k]>best){best=abs(v[k])-size[k];n=V{};n[k]=v[k]<0?-1:1;}
    }
    return {R*n,best};
}
// Travel through a loaded 235/45 casing before the rim takes the load.
// Both fixed and moving targets use the same law. On a moving face the
// denominator includes the local face compliance over the current step.
double rimContact(double depth,double vn,double dt,double invMass,double transverse){
    constexpr double tyre=255000.,rim=2.87e6;
    double radial=sqrt(max(0.,1.-sq(transverse)));
    double takeUp=.0877*radial+.014*abs(transverse);
    double hub=.189*radial+.059*abs(transverse);
    double k=tyre+(depth>takeUp?rim:0.)+(depth>hub?8.e6:0.);
    double damping=3135.+smooth(.0,.037,depth-takeUp)*4700.;
    double force=tyre*depth+rim*max(0.,depth-takeUp)+8.e6*max(0.,depth-hub)-damping*vn;
    return clamp(force/(1.+dt*(dt*k+damping)*invMass),0.,657000.);
}
namespace {
struct Response {double stiffness,yield,limit,hardening,damping;};
Response properties(Part part){
    switch(part){
        case Part::Beam:return {1.32e6,33700,.58,44400,3150};
        case Part::Rear:return {1.34e6,31000,.49,54100,3100};
        case Part::Rail:return {3.8e6,87400,.48,108000,5120};
        case Part::Hood:return {7.3e5,10900,.61,30100,1680};
        case Part::Sill:return {3.7e6,78000,.23,163000,6100};
        case Part::Pillar:return {3.1e6,68100,.25,172000,4930};
        case Part::Door:return {1.19e6,14600,.285,46100,2640};
        case Part::Roof:return {1.42e6,27500,.24,54000,2240};
        case Part::Glazing:return {9.9e5,15600,.26,17300,2410};
        case Part::Mirror:return {2.1e5,1340,.172,780,210};
        case Part::Mount:return {3.76e6,67900,.292,172000,5230};
        default:return {4.92e6,119000,.136,207000,7610};
    }
}
void cutoff(State& a,double severity){
    if(!a.ev.cut){a.ev.cut=severity;a.ev.secondary=2.4;}
}
struct ResponseForce {double fn,plastic,damping,elastic;};
ResponseForce response(Node& node,Part part,V n,double depth,double approachV,double yield){
    auto c=properties(part);
    double k=c.stiffness,used=norm(node.set);
    double threshold=(c.yield+c.hardening*used)*yield;
    double plastic=clamp((k*depth-threshold)/(k+c.hardening),0.,max(0.,c.limit-used));
    if(plastic>0)node.set+=n*plastic;
    double elastic=max(0.,depth-plastic);
    double spring=k*elastic;
    double damping=clamp(approachV*c.damping*smooth(0,.01,elastic),-.86*spring,1.8*threshold);
    node.elastic=n*elastic;
    node.force=spring+damping;
    node.work+=plastic*(threshold+.5*c.hardening*plastic);
    node.fracture=sat((used+plastic)/(.81*c.limit));
    return {node.force,plastic*threshold,damping,.5*k*sq(elastic)};
}
// An oriented clearance bound skips the full grid above level pavement.
// On relief, survey the body footprint first. This only wakes the surface
// solve. No force or plastic deformation comes from the coarse landmarks.
bool nearFloor(const Car& car,bool terrain,double dt){
    auto& a=car.state;auto& f=a.shell.impactFrame;
    auto& r=a.body.r;
    double margin=.001+dt*(norm(a.v)+3*norm(a.w)+3.);
    V base=car.frame().p;
    double reach=min(.7,f.peakDisplacement);
    double minZ=base.z+1.38*r.a.z-(2.432+reach)*abs(r.a.z)-(1.145+reach)*abs(r.b.z);
    minZ+=r.c.z*(r.c.z>0?f.lower:1.55+reach);
    if(!terrain)return minZ<margin;
    if(r.c.z<.92)return true;
    const auto& road=car.spec.road;
    auto near=[&](V at){
        V q=base+r*at;
        return q.z-a.soil.height(road,q)<margin+.078;
    };
    double z=min(.122,f.lower);
    for(double x=-.94;x<3.86;x+=.288)for(double y:{-.95,-.79,-.56,-.27,0.,.27,.56,.79,.95})
        if(near({x,y,z}))return true;
    return near({3.748,0.,z});
}
}
void damageWheel(Car& car,int i,V f,HubLoad& h,double dt){
    auto& a=car.state;auto& w=a.wheels[i];auto& l=w.damage;
    double scale=car.spec.yield;
    // Reactions projected into the outer steering joint via the steering arm,
    // kingpin lateral offset and rim scrub lever. Post-yield shortening changes
    // the geometric constraint itself. No force or yaw bias is added.
    double closing=h.closing;
    double lateral=h.obstacle.y*side(i),fore=h.obstacle.x;
    double vertical=max(0.,h.obstacle.z);
    double upright=abs(lateral)*.87+abs(fore)*.28+.17*vertical;
    double steering=abs(w.steerTorque)/max(.057,h.arm);
    double tieForce=steering+abs(lateral)*.59+abs(fore)*.17+vertical*.14;
    double over=max(0.,tieForce-(front(i)?7650:12800)*scale-abs(l.tie)*338000);
    l.peak=max(l.peak,tieForce);
    if(over>0&&closing>.17){
        double shorten=min(.046+min(0.,l.tie),over*dt*.000084);
        l.tie-=shorten;l.work+=tieForce*shorten;
    }
    double excess=max(0.,upright-15700*scale-168000*l.buckle);
    if(excess>0&&closing>.45){
        double crush=min(.138-l.buckle,dt*excess*.000073);
        l.buckle+=crush;
        l.mount=cap(l.mount+unit(V{fore,f.y,f.z*.09})*crush,.146);
        l.camber=clamp(l.camber+crush*sign(lateral)*1.13,-.29,.29);
        l.arm=sat(l.buckle/.124);l.work+=upright*crush;
    }
    double damage=max(0.,norm(h.obstacle)+max(0.,min(f.z,2.65*curbN))-26400*scale);
    if(damage>0&&closing>.45){
        w.tire.runout=clamp(w.tire.runout+dt*damage*.000009,0.,.023);
        w.tire.leak=max(w.tire.leak,smooth(.001,.017,w.tire.runout)*.027);
        l.damper=max(l.damper,smooth(.002,.021,w.tire.runout));
        l.drag=max(l.drag,1800*smooth(.03,.115,l.buckle));
    }
    l.rub=310*smooth(.021,.116,l.buckle+abs(w.angle)*.039+max(0.,w.q-w.kit.lift()-.074));
    if(l.buckle>.074 || l.tie<-.025)l.shaft=1;
    // A failed link takes its shaft out of service. The other axle
    // still has its own inverter and can supply torque.
    if(l.buckle>.092 || l.tie<-.031)l.broken=1;
    // Distortion leaves a failed but still captive upright. Pull-out also
    // needs an overload on this step. Light rubbing by a rebounding cover
    // can have a large local closing speed long after the impact has ended.
    // Carry the last contact through the coupled solve before release.
    bool failed=l.buckle>.13||(l.broken&&w.form.stroke>.033);
    h.release=failed&&closing>4.&&excess>0.&&!w.detached;
}

void structure(Car& car,BodyLoad& loads,std::array<HubLoad,4>& hubs,double dt,ImpactPolicy impacts){
    auto& a=car.state;auto& s=a.shell;auto& road=car.spec.road;
    const bool legacy=impacts==ImpactPolicy::LegacyReplay;
    auto& R=a.body.r;V pos=a.body.p;
    bool real=onSite(road);
    const auto& map=terrainFor(road);
    auto& nearby=map.nearby(pos.x,pos.y);
    bool bodies=real&&map.obstacle(pos,road.track);
    bool terrain=road.track.near(pos,3.8)||road.layout==Fixture::Incline||(real&&!original(road)&&beyond(pos));
    if(real)for(auto i:map.localFeatures(pos.x,pos.y)){
        auto& feature=map.features[i];
        if(abs(pos.x-feature.x-.5*feature.length)<3.7+.5*(feature.length+abs(feature.diagonal)*feature.width)&&
           abs(pos.y-feature.y)<3.7+.5*feature.width){terrain=true;break;}
    }
    bool ground=nearFloor(car,terrain,dt);
    const bool deck=arch::near(road,pos,5.);
    auto& bank=a.bridges;
    const bool bridges=bank.near(road,pos,5.)&&bank.present(pos,5.);
    bool tilting=false;
    if(bridges){
        const auto& hit=s.impactFrame;
        double spread=min(.7,hit.peakDisplacement);
        double h=1.55+spread,low=hit.lower;
        Pose box{car.frame()*V{1.38,0.,.5*(low+h)},R};
        double margin=.003+dt*(norm(a.v)+3.*norm(a.w)+24.);
        tilting=bank.overlaps(box,{2.432+spread,1.145+spread,.5*(h-low)},margin);
    }
    arch::Envelope envelope;
    if(deck){
        auto pose=car.frame();
        envelope=arch::cover(pos);
        if(envelope.size){
            double low=s.impactFrame.lower,high=1.55+min(.7,s.impactFrame.peakDisplacement);
            double spread=min(.7,s.impactFrame.peakDisplacement);
            Pose box{pose*V{1.38,0.,.5*(low+high)},R};
            V half{2.432+spread,1.145+spread,.5*(high-low)};
            if(envelope.nearBox(box,half,.002+dt*(norm(a.v)+3.*norm(a.w)+3.))){
                ground=true;
                envelope.localize(pose);
            }else envelope.size=0;
        }
    }
    s.barrierVelocity=0;
    double previous=s.contact;
    s.contact=s.noise=s.springEnergy=0;s.impact*=std::exp(-dt*12);
    auto& cart=a.trolley;
    bool nearbyWheel=false;
    for(auto& w:a.wheels)if(w.detached){
        w.transfer.contact=0;w.transfer.underLoad=0;
        nearbyWheel|=norm2(w.freePos-pos)<sq(3.55);
    }
    if(bodies||ground||tilting||s.impactFrame.awake||cart.enabled()||nearbyWheel||a.driven.count){
        static const std::vector<int> empty;
        impactStep(car,loads,hubs,bodies?nearby:empty,dt,ground,terrain,envelope.size?&envelope:nullptr,tilting);
    }
    // Let tethered parts swing to rest even after the structural modes
    // go to sleep or leave the contact broad phase.
    auto& shell=s.impactFrame;
    if(!a.ev.cut&&(shell.hit()||shell.airbags||s.pack>.75)){
        // Gameplay calibration. Use the existing 42 ms decaying vector
        // impulse for a severe body pulse without deployment. Summing
        // positive loads through rebound can trip even on a small tap.
        double pulse=norm(shell.recentImpulse)/(car.sprung.kg+wheelMass*4);
        if(legacy){
            if(shell.hit()&&(s.pack>.75||pulse>3.56||(shell.airbags&&pulse>3.15)))cutoff(a,1);
        }else if(shell.airbags||s.pack>.75||pulse>5.85)cutoff(a,1);
    }
    if(shell.hit())for(int i=0;i<mountCount;++i){
        auto& m=shell.mounts[i];
        if(!m.mask)continue;
        bool lamp=i<4,front=i%4<2;
        double w=(lamp?12.3:9.6)*(2.*pi);
        double ratio=lamp?.353:.27;
        m.omega+=dt*(sq(w)*(m.equilibrium-m.angle)-2.*w*ratio*m.omega);
        m.angle+=dt*m.omega;
        if(!lamp)(front?shell.clips:shell.deckClips)[i&1]=clamp(m.angle/.731,0.,1.22);
    }
    if(shell.housings[0].released||shell.housings[1].released)looseHousings(car,dt);
    TrolleyFace sled(cart,car.frame());
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        if(w.detached){freeWheel(car,i,loads,dt);continue;}
        auto& h=hubs[i];V center=pos+R*h.r;
        V f=R.inv(w.force);
        if(bodies)for(int j:nearby){
            auto& o=map.objects[j];
            if(!o.deployed(road.track))continue;
            M upright=rz(w.angle)*rx(-side(i)*w.camber);
            V axle=upright.b;
            M spin=R*upright*ry(w.phase);
            int layer;
            auto hit=fixtureHit(car,center,R*axle,w.rad,o,w.form.strain(spin),layer);
            double depth=-hit.gap;
            if(depth<=0)continue;
            V normal=R.inv(hit.normal),lever=R.inv(hit.arm)+normal*depth;
            V speed=h.vel+cross(a.w+Z*w.steerV+axle*w.omega,lever);
            if(o.kind==Solid::Foam)speed-=R.inv(heading(o.yaw))*s.barrierVelocity*max(0.,-dot(hit.normal,heading(o.yaw)));
            if(layer>=0)speed-=R.inv(a.bundles.velocity(o.bundle,layer));
            double v=dot(speed,normal);
            double N=rimContact(depth,v,dt,layer>=0?a.bundles.inverse(o.bundle,layer,-hit.normal):0.,dot(normal,axle));
            w.form.press(spin,hit.normal,hit.arm,depth,N);
            w.transfer.external+=N*dt;
            V shear=reject(speed,normal);
            V F=normal*N-shear*(.48*N/sqrt(norm2(shear)+.35));
            if(layer>=0)a.bundles.react(o.bundle,layer,-(R*F)*dt);
            f+=F;h.force+=F;h.moment+=cross(lever,F);h.spinTorque+=dot(axle,cross(lever,F));
            h.obstacle+=F;h.closing=max(h.closing,-v);
            s.contact+=N;s.impulse+=N*dt;s.externalImpulse+=R*F*dt;s.externalMoment+=cross(center+R*lever,R*F)*dt;
            if(j==0){
                V point=center+R*lever;
                s.wall.add(point.y-o.center.y,point.z,-(R*F).x*dt,.061);
            }
            if(j==2)s.pole.add(center+R*lever-o.center.flat(),R*F*dt,N*dt,.061);
            s.impact=max(s.impact,N);
        }
        if(deck||bridges){
            // A lateral strike can meet an exposed steel edge without
            // touching the running surface. Solve the casing there, and
            // when a fallen car hits the deck broadside on the wheel.
            tilt::Contact q;
            bool found=false;
            if(deck){
                arch::SurfacePoint point;
                found=arch::query(center,.42,point);
                q={-1,point.gap,point.normal,point.face};
            }else found=bank.query(center,.42,q);
            V axle=rz(w.angle)*rx(-side(i)*w.camber)*Y;
            if(found&&(!q.face||abs(dot(R*axle,q.normal))>=.72)&&q.gap<center.z){
                M spin=R*rz(w.angle)*rx(-side(i)*w.camber)*ry(w.phase);
                V arm=foldedSupport(R*axle,w.rad,q.normal,w.form.strain(spin));
                double depth=-dot(q.normal,arm)-q.gap;
                if(depth>0.){
                    V n=R.inv(q.normal),lever=R.inv(arm)+n*depth;
                    V speed=h.vel+cross(a.w+Z*w.steerV+axle*w.omega,lever);
                    V point=center+R*lever;
                    if(q.plate>=0)speed-=R.inv(bank.velocity(q.plate,point));
                    double vn=dot(speed,n);
                    double force=rimContact(depth,vn,dt,tilt::inverseMass(q.plate,point,q.normal),dot(n,axle));
                    w.form.press(spin,q.normal,arm,depth,force);
                    w.transfer.external+=force*dt;
                    V shear=reject(speed,n);
                    V delta=n*force-shear*(.48*force/sqrt(norm2(shear)+.35));
                    if(q.plate>=0)bank.react(q.plate,point,R*delta*dt);
                    f+=delta;h.force+=delta;h.moment+=cross(lever,delta);
                    h.spinTorque+=dot(axle,cross(lever,delta));
                    h.obstacle+=delta;h.closing=max(h.closing,-vn);
                    s.contact+=force;s.impulse+=force*dt;s.externalImpulse+=R*delta*dt;
                    s.externalMoment+=cross(center+R*lever,R*delta)*dt;
                    s.groundImpulse+=R*delta*dt;s.impact=max(s.impact,force);
                }
            }
        }
        if(cart.enabled()){
            Footprint hit;
            V axle=rz(w.angle)*rx(-side(i)*w.camber)*Y;
            V normal=sled.frame.r.a;
            M spin=rz(w.angle)*rx(-side(i)*w.camber)*ry(w.phase);
            V lever=foldedSupport(axle,w.rad,normal,w.form.strain(spin));
            // Hub-rim reactions against the broad face are independent of
            // the sheet and feed the same suspension overload calculation.
            if(sled.sample(cart,car.sprung.center+h.r+lever,0,0.,hit)&&hit.gap<0){
                normal=hit.normal;
                V speed=h.vel+cross(a.w+Z*w.steerV+axle*w.omega,lever)-hit.velocity;
                double vn=dot(speed,normal);
                double force=rimContact(-hit.gap,vn,dt,hit.invMass);
                w.form.press(R*spin,R*normal,R*lever,-hit.gap,force);
                w.transfer.external+=force*dt;
                V shear=reject(speed,normal);
                V reaction=normal*force-shear*(.48*force/sqrt(norm2(shear)+.35));
                cart.apply(hit,reaction,R,dt);
                h.force+=reaction;h.obstacle+=reaction;h.closing=max(h.closing,-vn);f+=reaction;
                h.moment+=cross(lever,reaction);h.spinTorque+=dot(axle,cross(lever,reaction));
                s.contact+=force;s.impulse+=force*dt;s.externalImpulse+=R*reaction*dt;
                s.externalMoment+=cross(center+R*lever,R*reaction)*dt;s.impact=max(s.impact,force);
            }
        }
        damageWheel(car,i,f,h,dt);
        auto& l=w.damage;
        if(legacy&&(l.buckle>.092||l.tie<-.031))cutoff(a,2);
        V target=cap(V{f.x/1.26e7,f.y/1.38e7,0},.005);
        V acc=(target-l.compliance)*39800-l.complianceV*361;
        l.complianceV+=dt*acc;l.compliance+=l.complianceV*dt;
    }
    if(shell.hit())monitorAxles(car);
    if(s.contact>0){
        if(previous==0){s.hitDuration=s.deltaV=0;s.hitPeak=s.contact;}
        s.hitDuration+=dt;s.deltaV+=dt*s.contact/(car.sprung.kg+wheelMass*4);
        s.peakG=max(s.peakG,s.contact/(gravity*(car.sprung.kg+wheelMass*4)));
        if(legacy&&s.deltaV>5.85&&s.hitDuration<.26)cutoff(a,1);
        s.drag=min(.63,s.crushWork/398000+s.cooler.blockage*.19+s.pack*.08);
    }
}
V deformed(const Structure& s,V p){
    V delta{};double weight=.00065;
    auto& defs=structureDef();
    for(size_t k=0;k<defs.size();k++){
        auto& d=defs[k];auto& n=s.node[k];
        double d2=norm2(p-d.p);
        if(d2>.85)continue;
        double strength=sq(max(0.,1-d2/.85))/(.013+d2);
        delta+=(n.set+n.elastic)*strength;weight+=strength;
    }
    return p+delta/weight;
}
double Car::damage()const{
    const auto& a=state;
    double value=max({a.shell.cooler.damage(),a.shell.pack,a.shell.crushWork/147000,a.ev.cut});
    value=max(value,a.shell.impactFrame.stroke*1.35);
    if(a.shell.impactFrame.moving)for(auto& part:a.shell.impactFrame.parts)if(part.failed)
        value=max(value,part.free?.44:.12);
    for(auto& w:a.wheels)value=max({value,abs(w.damage.tie)/.023,w.damage.arm,w.tire.runout/.018,w.damage.damper,w.damage.shaft});
    for(auto& n:a.shell.node) value=max({value,n.scuff*.15,.74*norm(n.set)});
    return sat(value);
}
void Car::renew(bool temperature){
    auto& a=state;
    a.shell={};a.ev.cut=a.ev.secondary=0;a.lighting.set(0,a.clock);
    resetMass(*this);
    configureUnits(a.shell.impactFrame,spec.load);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        if(w.detached){w.omega=speed()/.327;w.detached=0;w.q=w.dq=0;}
        w.damage={};w.transfer={};w.form={};w.tire.flats={};w.tire.leak=w.tire.runout=0;
        if(temperature){
            w.brake={};w.tire={};w.tire.kPa=spec.coldKPa;
            w.tire.mass=gasMass(spec.coldKPa,20,tireVolume(spec::curbN/spec::tireK));
            w.damperC=20;
        }
    }
}
PairResult collide(Car& a,Car& b,double dt){
    // Isolated pair fixture. Deepest paired patches, common world point and
    // equal/opposite impulse. Pair can also be used for a moving yard target.
    PairResult out{};
    if(norm2(a.state.body.p-b.state.body.p)>30)return out;
    auto& defs=structureDef();
    std::array<V,maxNodes> ap{},bp{};
    auto A=a.frame(),B=b.frame();
    for(size_t k=0;k<defs.size();k++){
        ap[k]=A*(defs[k].p+a.state.shell.node[k].set);
        bp[k]=B*(defs[k].p+b.state.shell.node[k].set);
    }
    double depth=0;int ia=0,ib=0;
    for(size_t i=0;i<defs.size();i++)for(size_t j=0;j<defs.size();j++){
        double R=defs[i].r+defs[j].r,d2=norm2(ap[i]-bp[j]);
        if(d2<sq(R)&&R-sqrt(d2)>depth){depth=R-sqrt(d2);ia=int(i);ib=int(j);}
    }
    if(depth<=0)return out;
    V n=unit(ap[ia]-bp[ib]),p=ap[ia]+n*(depth*.5-defs[ia].r);
    auto vel=[&](Car& c){auto& x=c.state;return x.v+cross(x.body.r*x.w,p-x.body.p);};
    V relative=vel(a)-vel(b);double vn=dot(relative,n);
    auto& na=a.state.shell.node[ia];auto& nb=b.state.shell.node[ib];
    auto fa=response(na,defs[ia].part,A.r.inv(n),depth*.5,-vn*.5,a.spec.yield);
    auto fb=response(nb,defs[ib].part,B.r.inv(-n),depth*.5,-vn*.5,b.spec.yield);
    V tangent=relative-n*vn;
    double effective=.5*(fa.fn+fb.fn);
    V impulse=(n-tangent*(.28/sqrt(.04+norm2(tangent))))*(effective*dt);
    auto push=[&](Car& car,V j,double plastic){
        auto& x=car.state;auto& s=x.shell;
        x.v+=j/car.sprung.kg;
        x.w+=car.sprung.inverse*x.body.r.inv(cross(p-x.body.p,j));
        s.externalImpulse+=j;s.externalMoment+=cross(p,j);s.impulse+=norm(j);s.crushWork+=plastic;
        s.impact=max(s.impact,effective);
    };
    push(a,impulse,fa.plastic);push(b,-impulse,fb.plastic);
    return {norm(impulse),-.5*dot(impulse,relative+vel(a)-vel(b)),-dot(impulse,tangent),p,n};
}
}
