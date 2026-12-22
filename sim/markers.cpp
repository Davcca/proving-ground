#include "model.hpp"
#include "gust.hpp"
#include "structure.hpp"
#include "marker_rigid.hpp"
#include <cassert>
#include <optional>
#include "arch.hpp"
namespace pg {
namespace {
// Low-mass roadside objects. The heavier structures go through the full
// deformable contact solver. Each moving marker has its own centre of
// mass, pose and momenta, including when a recording is resumed.
using Ball=MarkerBall;
struct Body:MarkerRigid {
    using MarkerRigid::MarkerRigid;
    bool movingFloor=false;
    double restOn(V p,V n,double depth,double friction,double dt,tilt::Bank* bank=nullptr,int plate=-1,
                  bundles::Bank* tires=nullptr,int slot=-1,int layer=-1,double kickSpeed=0.,
                  rollers::Bank* drums=nullptr,int rotor=-1,double inverseDrum=0.){
        if(depth<=0.)return 0.;
        V surface=plate<0?V{}:bank->velocity(plate,p);
        if(tires)surface=tires->velocity(slot,layer);
        V speed=vel(p);
        if(kickSpeed!=0.){surface.y=kickSpeed;movingFloor=true;}
        if(rotor>=0){
            surface.x=drums->velocity(rotor);
            if(surface.x!=0.)movingFloor=true;
        }
        if(plate>=0||tires||kickSpeed!=0.||rotor>=0)speed-=surface;
        double approach=dot(speed,n);
        double bias=min(.65,.20*max(0.,depth-.0008)/dt);
        double bounce=m.ball()?(approach<-.72?.61:0.):(approach< -1.65?.21:0.);
        double inv=tires?tires->inverse(slot,layer,-n):tilt::inverseMass(plate,p,n);
        double j=max(0.,bias-(1.+bounce)*approach)/(response(p,n)+inv);
        if(!j)return 0.;
        push(p,n*j);
        V impulse=n*j;
        if(tires){
            tires->react(slot,layer,-impulse);
            surface=tires->velocity(slot,layer);
            impulse={};
        }
        V slide=reject(plate<0&&!tires&&kickSpeed==0.&&rotor<0?vel(p):vel(p)-surface,n);
        if(norm2(slide)>1.e-12){
            V t=unit(slide);
            double inverse=tires?response(p,t)+tires->inverse(slot,layer,t):response(p,t);
            if(rotor>=0)inverse+=inverseDrum*sq(t.x);
            V tangent=-t*min(friction*j,norm(slide)/inverse);
            push(p,tangent);
            impulse+=tangent;
        }
        if(rotor>=0)drums->react(rotor,impulse.x);
        if(plate>=0){
            movingFloor=true;
            bank->react(plate,p,impulse);
        }
        if(tires){
            movingFloor=true;
            tires->react(slot,layer,-impulse);
        }
        return j;
    }
    void integrate(const Road& road,double h,tilt::Bank& bank,const soil::Bed& bed,bool custom,bundles::Bank& tires,const kick::Bank& sheet,double clock,rollers::Bank& drums){
        if(road.track.enabled){
            V flow=gust::local(road.track,pos);
            if(flow.y!=0.){
                double radius=m.radius();
                double area=m.ball()?.42*pi*sq(radius):.86*m.height()*radius*(m.drum()?1.70:1.04);
                v+=gust::pressureDelta(v-road.wind,flow,area)*(h/mass);
            }
        }
        v.z-=h*gravity;
        if(m.ball()){
            v*=1./(1.+h*(.024+.016*norm(v)));w*=1./(1.+h*.035);
        }else if(m.drum()){
            v*=1./(1.+h*(.066+.026*norm(v)));w*=1./(1.+h*.34);
        }else{
            v*=1./(1.+h*(.24+.022*norm(v)));w*=1./(1.+h*.78);
        }
        pos+=v*h;
        if(axial==inertia){
            M next=rotation(w*h)*r;
            r=ortho(next.a,next.b);
        }else{
            // Exact torque-free step for a symmetric top. Precess about
            // spatial angular momentum, then spin in body coordinates.
            double spin=(1.-axial/inertia)*dot(w,r.c);
            V precession=w-r.c*spin;
            M next=rotation(precession*h)*r*rz(spin*h);
            r=ortho(next.a,next.b);
            w=precession+r.c*spin;
        }
        const auto& ground=terrainFor(road);
        auto& fixed=ground.nearby(pos.x,pos.y);
        // Friction at several base points lets a cone end up on its
        // side, upright, trapped at a wheel or wedged against a rail.
        double high=0.;
        auto terrainContact=[&](Ball s){
            double z=bed.height(road,s.p);
            arch::SurfacePoint q;
            if(arch::near(road,s.p,s.radius)&&arch::query(s.p,s.radius,q)&&q.gap<s.p.z-z){
                double depth=s.radius-q.gap;
                high=max(high,depth);
                restOn(s.p-q.normal*s.radius,q.normal,depth,.67,h);
            }else if(tilt::Contact a;bank.near(road,s.p,s.radius)&&bank.query(s.p,s.radius,a)&&a.gap<s.p.z-z){
                double depth=s.radius-a.gap;
                high=max(high,depth);
                restOn(s.p-a.normal*s.radius,a.normal,depth,.67,h,&bank,a.plate);
            }else if(s.p.z<z+s.radius){
                V n=bed.normal(road,s.p,.035);
                double depth=(z+s.radius-s.p.z)*n.z;
                high=max(high,depth);
                if(custom){
                    // The lane's loose bodies see the same surface the
                    // tires sampled, including weather and existing ruts.
                    // Rubber and plastic have their own effective grip.
                    V at=s.p-n*s.radius;
                    auto surface=sheet.pavement(road,at,clock);
                    auto mat=material(surface);
                    bed.condition(road,at,mat);
                    double friction=.67*mat.friction/material(Surface::Dry).friction;
                    int id=rollers::slot(road.track,at);
                    double load=restOn(at,n,depth,friction,h,nullptr,-1,nullptr,-1,-1,sheet.velocity(road,at,clock),
                                       &drums,id,id<0?0.:1./rollers::mass(road.track,id));
                    if(m.ball()&&load>0.){
                        // Rolling resistance is a moment about the centre.
                        // A sliding ball first has to acquire spin. Use
                        // the normal impulse, so a jump carries no drag
                        // from the surface. Coefficients are estimates.
                        V roll=reject(w,n);
                        double resistance=surface==Surface::Ice?.018:
                            clamp(.085+2.9*(mat.resistance-.0085),.03,.42);
                        double dw=resistance*load*m.radius()/inertia;
                        w-=cap(roll,dw);
                    }
                }else{
                    V at=s.p-n*s.radius;
                    int id=rollers::slot(road.track,at);
                    restOn(at,n,depth,.67,h,nullptr,-1,nullptr,-1,-1,sheet.velocity(road,at,clock),
                           &drums,id,id<0?0.:1./rollers::mass(road.track,id));
                }
            }
            for(int i:fixed){
                auto& o=ground.objects[i];
                if(!o.deployed(road.track))continue;
                if(o.bundle>=0&&yielding(road)){
                    auto hit=tires.stacks[o.bundle].nearest(s.p-o.center,s.radius);
                    if(hit.layer>=0)restOn(s.p-hit.normal*s.radius,hit.normal,s.radius-hit.gap,.52,h,
                                          nullptr,-1,&tires,o.bundle,hit.layer);
                    continue;
                }
                auto hit=nearestPoint(s.p,o);
                restOn(s.p-hit.normal*s.radius,hit.normal,s.radius-hit.gap,.52,h);
            }
        };
        // A drum rolls on circular fillets. Include their exact low points
        // between the discrete rim samples so a rolling drum cannot chatter
        // over the facets. On uneven ground the additional samples
        // around the rim also pass through the local terrain query.
        if(m.drum()&&norm2(r.c.flat())>1.e-10){
            double fillet=.038*m.scale;
            V low=pos-r.c*m.balance()+unit(reject(-Z,r.c))*(m.radius()-fillet);
            terrainContact({low+r.c*fillet,fillet});
            terrainContact({low+r.c*(m.height()-fillet),fillet});
        }
        samples(terrainContact);
        if(high>.002)pos.z+=.35*(high-.002);
        if(high>0.){
            if(m.ball()){
                if(abs(v.z)<.25){
                    double resistance=custom?0.:min(1.,.51*h/max(.002,norm(v.flat())));
                    v.x*=1.-resistance;v.y*=1.-resistance;
                    w.x*=1.-resistance;w.y*=1.-resistance;w.z*=1./(1.+2.9*h);
                }
            }else w*=1./(1.+(m.drum()?1.86:8.)*h);
        }
    }
};
// Resolve the deepest pair once. Contacts at an offset spin both bodies.
// Restrict the bias at rest so a pile can go to sleep.
bool scatter(Body& a,Body& b,double dt){
    double range=a.m.height()-a.m.balance()+b.m.height()-b.m.balance()+.18;
    if(norm2(a.pos-b.pos)>sq(range))return false;
    double overlap=0.;V point{},n{};
    a.samples([&](Ball s){
        b.samples([&](Ball t){
            double r=s.radius+t.radius;
            V d=s.p-t.p;
            if(norm2(d)>=sq(max(0.,r-overlap)))return;
            overlap=r-norm(d);
            n=unit(d);
            point=s.p-n*(s.radius-.5*overlap);
        });
    });
    if(overlap<=0.)return false;
    double inverse=a.response(point,n)+b.response(point,n);
    V speed=a.vel(point)-b.vel(point);
    double rebound=a.m.ball()||b.m.ball()?1.55:a.m.drum()||b.m.drum()?1.29:1.15;
    if((a.m.movableTest()||b.m.movableTest())&&dot(speed,n)>-.62)rebound=1.;
    double push=(min(.45,.115*max(0.,overlap-.0015)/dt)-rebound*dot(speed,n))/inverse;
    if(push<.003)return false;
    V j=n*push-cap(reject(speed,n)*(.39/inverse),.22*push);
    a.push(point,j);b.push(point,-j);
    return true;
}
// The flexible shell of a cone does not dent a car like a rigid pole.
// Use a rounded lower bumper and sills, then independent tire envelopes.
struct CarContact {
    Pose frame;
    std::array<Object,5> panels{};
    struct Wheel {V p,axis;double radius;};
    std::array<Wheel,4> tires{};
    CarContact(const Car& car):frame(car.frame()){
        panels={Object{{1.390,0,.411},{2.165,.884,.247},0.,Solid::Wall,0},
                Object{{1.340,0,.661},{2.183,.836,.198},0.,Solid::Wall,0},
                Object{{1.303,0,1.022},{1.466,.787,.198},0.,Solid::Wall,0},
                Object{{1.14,0,1.295},{.955,.631,.133},0.,Solid::Wall,0},
                Object{{1.40,0,.445},{2.345,.736,.148},0.,Solid::Wall,0}};
        for(int i=0;i<4;i++){
            const auto& w=car.state.wheels[i];
            tires[i]={frame.local(car.hub(i)),w.detached?frame.r.inv(w.freeAxis):rz(w.angle)*rx(-side(i)*w.camber)*Y,w.rad};
        }
    }
    SurfaceHit closest(V point)const{
        V q=frame.local(point);
        SurfaceHit best;
        for(auto& o:panels){
            auto hit=nearestPoint(q,o);
            if(hit.gap<best.gap)best=hit;
        }
        for(const auto& tire:tires){
            V d=q-tire.p;
            auto h=markerTire(d,tire.axis,tire.radius);
            if(h.gap<best.gap)best=h;
        }
        return {frame.r*best.normal,best.gap};
    }
    // Exchange equal and opposite impulses at the same world location.
    bool collide(Car& car,Body& prop,double& amount,double& closing,double& lateral,double dt,bool active)const{
        auto& a=car.state;auto& mass=car.sprung;
        double overlap=0.;V point{},n{};
        prop.samples([&](Ball s){
            auto hit=closest(s.p);
            if(s.radius-hit.gap>overlap){
                overlap=s.radius-hit.gap;n=hit.normal;point=s.p-n*s.radius;
            }
        });
        if(!overlap)return false;
        V lever=a.body.r.inv(point-a.body.p);
        V relative=prop.vel(point)-a.v-a.body.r*cross(a.w,lever);
        V d=a.body.r.inv(n);
        V torque=cross(lever,d);
        double inverse=prop.response(point,n)+1./mass.kg+dot(torque,mass.inverse*torque);
        double arrival=max(0.,-dot(relative,n));
        // A flexible cone caught between the undertray and the road folds.
        // Resolve the initial hit quickly, then limit the sustained reaction
        // to the bending resistance plus momentum from a new hard approach.
        double bias=min(active?.056:.45,overlap*.11/dt);
        double push=max(0.,bias-dot(relative,n)+(active?.05:.18)*arrival)/inverse;
        if(active)push=min(push,prop.mass*dt*42.+max(0.,arrival-1.6)/inverse);
        if(prop.m.movableTest()){
            double bounce=arrival>.65?(prop.m.ball()?.66:.28):0.;
            if(car.spec.road.contactLaw&&prop.m.drum()){
                // The side wall takes up its slack near the onset of a
                // coupled impact. Match rebound at the end of the fast path.
                bool pin=prop.m.type==MarkerType::Pin;
                double ratio=.5*sq(arrival)/(inverse*(pin?1230.:2380.));
                bounce+=(pin?.014:.055)*smooth(.81,1.,ratio);
            }
            // At a fast approach the phase of the first overlap within
            // a 2 ms tick should not decide how strongly a pin rebounds.
            double bias=min(.55,overlap*.14/dt);
            if(car.spec.road.contactLaw&&prop.m.drum())bias=mix(bias,.55,smooth(18.34,19.,arrival));
            push=max(0.,bias-(1.+bounce)*dot(relative,n))/inverse;
        }
        if(push<.001)return false;
        V j=n*push-cap(reject(relative,n)*(.17*prop.mass),(active?.095:.24)*push);
        prop.push(point,j);
        a.v-=j/mass.kg;
        a.w-=mass.inverse*cross(lever,a.body.r.inv(j));
        a.pathSpeed=dot(a.v,a.body.r.a);a.latSpeed=dot(a.v,a.body.r.b);
        if(push>amount){amount=push;closing=arrival;lateral=frame.local(point).y;}
        return true;
    }
};
}
bool MarkerLoads::valid(const Road& road)const{
    if(count>limit||reserved[0]||reserved[1]||reserved[2])return false;
    for(int k=0;k<limit;k++){
        if(k>=count){if(ids[k]||kinds[k]||!(faces[k]==Face{}))return false;continue;}
        if(!faces[k].valid())return false;
        auto* m=markerDef(road,ids[k]);
        if(!road.contactLaw||!m||!m->movableTest()||int(m->type)!=kinds[k])return false;
        for(int j=0;j<k;j++)if(ids[k]==ids[j])return false;
    }
    return true;
}
void MarkerLoads::select(const Car& car,double dt){
    const auto& road=car.spec.road;const auto& a=car.state;
    const auto& group=a.markers;
    if(!count&&!group.count&&norm2(a.v)<sq(road.contactLaw>100?11.:17.)&&norm2(a.w)<1.)return;
    MarkerLoads prev=*this;*this={};
    if(!road.contactLaw||!apronOpen(road))return;
    const auto& map=site();
    const auto& lane=builder::placed(road.track);
    std::optional<CarContact> hull;
    auto visit=[&](int i){
        if(count==limit)return;
        const auto& m=i>=builder::LaneObjects::first?lane.at(i):map.markers[i];
        if(!m.movableTest())return;
        Pose start=group.pose(m,i);
        if(norm2(start.p-a.body.p)>sq(5.8))return;
        if(!hull)hull.emplace(car);
        MarkerRigid prop(m,start,group.bodies[i],road.massFactor(m));
        bool loading=false,held=prev.contains(i);
        // Decide before interpenetration. Test normal approach energy,
        // discounting glancing hits and contact away from the mass center.
        // Keep resolving until the object clears the car, even when both
        // sides are nearly stationary at maximum compression.
        double work=m.ball()?5000.:m.type==MarkerType::Pin?1230.:2380.;
        // Weight comparisons must still resolve a fast hit at half
        // mass. Cap the speed threshold at its stock value, retaining
        // the lower cutoff for a heavier, more energetic body.
        work*=min(1.,road.massFactor(m));
        prop.samples([&](Ball s){
            if(loading)return;
            auto hit=hull->closest(s.p);
            double gap=hit.gap-s.radius;
            if(held&&gap<.18){loading=true;return;}
            V n=hit.normal,point=s.p-n*s.radius;
            V lever=a.body.r.inv(point-a.body.p);
            V relative=prop.vel(point)-a.v-a.body.r*cross(a.w,lever);
            double closing=-dot(relative,n);
            if(closing<=0.||gap>.13+closing*dt)return;
            loading=.5*sq(closing)>work*(prop.response(point,n)+1./car.sprung.kg);
        });
        if(loading){
            for(int j=0;j<prev.count;j++)if(prev.ids[j]==i)faces[count]=prev.faces[j];
            kinds[count]=uint8_t(m.type);
            ids[count++]=uint16_t(i);
        }
    };
    for(size_t word=0;word<group.moved.size();++word)
        for(auto bits=group.moved[word];bits;bits&=bits-1)visit(int(64*word)+std::countr_zero(bits));
    for(auto i:map.localMarkers(a.body.p))if(!group.displaced(i))visit(i);
    lane.each([&](int i){if(!group.displaced(i))visit(i);});
}
void Markers::step(Car& car,double dt,bool roadside){
    if(!(dt>0.))return;
    const auto& map=site();
    auto localAt=[&](V p)->const std::vector<int>&{return roadside?map.localPosts(p):map.localMarkers(p);};
    auto& local=localAt(car.state.body.p);
    const auto& road=car.spec.road;
    static const builder::LaneObjects empty{};
    const auto& lane=roadside?empty:builder::placed(road.track);
    if(!count&&local.empty()&&!lane.mask)return;
    assert(map.markers.size()<=builder::LaneObjects::first);
    auto definition=[&](int i)->const LooseMarker&{
        if(roadside)return map.posts[i];
        return i>=builder::LaneObjects::first?lane.at(i):map.markers[i];
    };
    std::optional<CarContact> hull;
    auto contact=[&]()->const CarContact&{
        if(!hull)hull.emplace(car);
        return *hull;
    };
    auto advance=[&](int i){
        const auto& marker=definition(i);
        if(marker.movableTest()&&!apronOpen(car.spec.road))return;
        auto& a=bodies[i];
        bool active=live(i);
        Pose start=pose(marker,i);
        bool near=norm2((start.p-car.state.body.p).flat())<sq(active||displaced(i)?6.6:marker.ball()?4.75:3.85);
        // Unmoved props are centred on the fixed seam, beyond the plate.
        bool shift=!active&&displaced(i)&&
            (car.state.shuttles.supports(start.p,marker.radius()+.8,car.state.clock)||
             car.state.drums.supports(start.p,marker.radius()+.8));
        if(!active&&!near&&!shift)return;
        Body body(marker,start,a,road.massFactor(marker));
        double amount=0.,closing=0.,lateral=0.;
        bool touch=near&&!car.state.driven.contains(i)&&contact().collide(car,body,amount,closing,lateral,dt,active);
        uint64_t bit=1ull<<(i&63);
        if((touch||shift)&&!active){
            if(touch){++strikes;when=car.state.clock;speed=closing;side=lateral;impulse=amount;}
            if(!displaced(i)){
                ++count;
                moved[i>>6]|=bit;
            }
            awake[i>>6]|=bit;a.rest=0;
        }else if(!active)return;
        // Two short integrations resolve the light base against the floor.
        for(int j=0;j<2;j++)body.integrate(car.spec.road,.5*dt,car.state.bridges,car.state.soil,lane.contains(i),car.state.bundles,car.state.shuttles,car.state.clock,car.state.drums);
        if(!touch&&!body.movingFloor&&norm2(body.v)<.005&&norm2(body.w)<.084)a.rest+=float(dt);
        else a.rest=0;
        if(a.rest>.42){
            body.v=body.w={};
            awake[i>>6]&=~bit;
        }
        body.save(a);
    };
    // Visit every loose body once, including a cone at rest away from
    // its original cell. The untouched majority stay in the spatial grid.
    for(size_t word=0;word<moved.size();++word)
        for(auto bits=moved[word];bits;bits&=bits-1)advance(int(64*word)+std::countr_zero(bits));
    for(auto i:local)if(!displaced(i))advance(i);
    lane.each([&](int i){if(!displaced(i))advance(i);});
    if(!count)return;
    const auto active=awake,initial=moved;
    for(size_t word=0;word<active.size();++word)
        for(auto bits=active[word];bits;bits&=bits-1){
            int i=int(64*word)+std::countr_zero(bits);
            const auto& m=definition(i);
            Body a(m,pose(m,i),bodies[i],road.massFactor(m));
            bool touched=false;
            auto pair=[&](int j){
                uint64_t bit=1ull<<(j&63);
                if(j<=i&&(active[j>>6]&bit))return;
                const auto& other=definition(j);
                if(other.movableTest()&&!apronOpen(car.spec.road))return;
                if(norm2(a.pos-other.foot-bodies[j].offset.value())>sq(m.height()+other.height()+.28))return;
                Body b(other,pose(other,j),bodies[j],road.massFactor(other));
                if(!scatter(a,b,dt))return;
                if(!displaced(j)){++count;moved[j>>6]|=bit;}
                awake[j>>6]|=bit;
                b.save(bodies[j]);bodies[j].rest=0;
                touched=true;
            };
            for(size_t j=0;j<initial.size();++j)
                for(auto used=initial[j];used;used&=used-1)pair(int(64*j)+std::countr_zero(used));
            for(auto j:localAt(a.pos))if(!(initial[j>>6]&(1ull<<(j&63))))pair(j);
            lane.each([&](int j){if(!(initial[j>>6]&(1ull<<(j&63))))pair(j);});
            if(touched){a.save(bodies[i]);bodies[i].rest=0;}
        }
}
bool Markers::valid(const Road& road,bool roadside)const{
    const size_t n=roadside?site().posts.size():apronOpen(road)?site().markers.size():site().apronFirst;
    if(roadside&&count&&!passOpen(road.layout))return false;
    static const builder::LaneObjects empty{};
    const auto& lane=roadside?empty:builder::placed(road.track);
    if(n>size_t(roadside?limit:builder::LaneObjects::first)||count>n+std::popcount(lane.mask)||(bool(count)!=bool(strikes))||!(when>=0.&&when<1.e9&&speed>=0.&&speed<1.e5&&
       abs(side)<100.&&impulse>=0.&&impulse<1.e6))return false;
    unsigned included=0;
    for(int i=0;i<limit;++i){
        if(live(i)&&!displaced(i))return false;
        if(!displaced(i)){
            if(!(bodies[i]==MarkerMotion{}))return false;
            continue;
        }
        if(size_t(i)>=n&&!lane.contains(i))return false;
        ++included;
        const auto& a=bodies[i];
        V x=a.along.value(),y=a.across.value();
        if(!(abs(norm2(x)-1.)<.002&&abs(norm2(y)-1.)<.002&&abs(dot(x,y))<.002&&
             norm2(a.offset.value())<1.e8&&norm2(a.velocity.value())<1.e6&&
             norm2(a.spin.value())<1.e7&&a.rest>=0&&a.rest<=1.))return false;
    }
    return included==count;
}
} // namespace pg
