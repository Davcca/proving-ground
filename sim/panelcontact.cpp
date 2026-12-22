#include "gust.hpp"
#include "panels.hpp"
#include "arch.hpp"
#include <bit>
#include <optional>
namespace pg::parts {
void Body::turn(double dt){
    // Integrate in the frame of the conserved world angular momentum.
    // Re-evaluate the angular velocity at the half turn for a thin,
    // asymmetric object. Its spin axis is generally not fixed.
    M r=m.pose.r;
    M half=rotation((inverse*m.momentum)*(.5*dt))*r;
    V w=half*(m.inverse*half.inv(m.momentum));
    M next=rotation(w*dt)*r;
    m.pose.r=ortho(next.a,next.b);
    inverse=m.pose.r*m.inverse*m.pose.r.transpose();
}
namespace {
void fly(Body& b,Carrier& chassis,double dt){
    auto& p=b.m;
    auto& cfg=chassis.car.spec;
    V v=p.v-cfg.road.wind;
    if(cfg.road.track.enabled)v-=gust::local(cfg.road.track,p.pose.p);
    V n=p.pose.r*b.shape.out;
    double air=.602*cfg.drag*b.shape.area;
    double pressure=dot(v,n);
    V impulse=-(n*(1.12*abs(pressure)*pressure)+v*(.09*norm(v)))*(air*dt);
    // Offset centre of pressure. A broadside sheet tumbles and falls
    // faster edge-on. Angular drag scales with its remaining span.
    V offset=reject(p.pose.r.a,n)*(.112*p.radius);
    b.apply(p.pose.p+offset,impulse);
    p.momentum*=1./(1.+dt*(.086*norm(v)+.051*p.radius*norm(p.spin()))*cfg.drag);
    p.v.z-=gravity*dt;
    p.pose.p+=p.v*dt+Z*(.5*gravity*dt*dt);
    b.turn(dt);
}
struct Contact {
    V at{},normal{};
    int node=-1,object=-1,other=-1;
    double depth=0.;
};
struct Manifold {
    // Keep distinct contact arms, so an edge on the floor can support a
    // couple. Closely packed pressure samples must not imply extra bounce.
    static constexpr int limit=6;
    Contact points[limit]{};
    int count=0;
    void add(Contact c){
        if(c.depth<=0.)return;
        int shallow=0;
        for(int i=0;i<count;i++){
            auto& p=points[i];
            if(norm2(p.at-c.at)<.010&&dot(c.normal,p.normal)>.90&&p.object==c.object){
                if(c.depth>p.depth)p=c;
                return;
            }
            if(p.depth<points[shallow].depth)shallow=i;
        }
        if(count<int(std::size(points)))points[count++]=c;
        else if(c.depth>points[shallow].depth)points[shallow]=c;
    }
};
enum {Ground=-1,Frame=-2,Tyre=-3,Other=-4,Sled=-5};
struct Counterpart {
    V position{},velocity{},rotation{};
    M inverse=M{}*0.;
    double linear=0.;
    // At an attached tyre, resolve the independent axle spin and the
    // rolling moment it takes out of the chassis reaction together.
    V axle{},rolling{};
    double invBelt=0.;
    V speed(V at)const{return velocity+cross(rotation,at-position);}
    V torque(V at,V q)const{return cross(at-position,q)-axle*dot(rolling,q);}
    V response(V at,V q)const{
        V dw=inverse*torque(at,q);
        V delta=q*linear+cross(dw,at-position)+rolling*(dot(q,rolling)/spec::wheelI-dot(dw,axle));
        if(invBelt)delta.x+=q.x*invBelt;
        return delta;
    }
    double mobility(V at,V axis)const{return dot(axis,response(at,axis));}
};
Counterpart vehicle(Carrier& chassis){
    auto& a=chassis.car.state;
    return {chassis.com,chassis.speed(chassis.com),a.body.r*a.w,chassis.inverse,1./chassis.mass};
}
Counterpart otherBody(const Body& body){
    auto& p=body.m;
    return {p.pose.p,p.v,p.spin(),body.inverse,1./body.mass};
}
Counterpart wheel(const Corner& t){
    M inv=M{}*(1./spec::wheelIt)+outer(t.freeAxis,t.freeAxis)*(1./spec::wheelI-1./spec::wheelIt);
    return {t.freePos,t.freeVel,t.tumble+t.freeAxis*t.omega,inv,1./spec::wheelMass};
}
struct Dent {
    struct Node {V q{},rest{},before{};double mobility=0.;};
    bool formed=false;
    Node* samples=nullptr;
    void start(Body& b,ImpactFrame& f){
        thread_local Node buffer[pointLimit];
        auto& d=frameDef();
        samples=buffer;formed=true;
        for(int i:b.shape.nodes){
            auto& g=d.patch[i];
            auto& s=samples[i];
            s.rest=g.at;
            s.before=s.q=g.at+V(f.point[i].displacement);
            s.mobility=1./g.mass;
        }
        for(int j=0;j<mountsOn(b.id);j++)if(b.m.pinned&(1u<<j))
            samples[b.shape.sockets[j].pickup].mobility=0.;
    }
};
void impactMark(Dent& dent,Body& b,ImpactFrame& f,const Contact& h,double plastic,double friction,double travel){
    if(plastic+friction<.015)return;
    auto& m=b.m;
    const auto& d=frameDef();
    V n=m.pose.r.inv(h.normal);
    auto& root=f.point[h.node];
    m.scuffAt=d.patch[h.node].at;
    root.rubbing+=float(friction);
    root.scrape=max(root.scrape,uint8_t(255.*smooth(.125,12.,root.rubbing)));
    root.tool=h.object==Ground?Counterface::Ground:Counterface::Barrier;
    double resistance=lightUnit(b.id)?2310.:cover(b.id)?950.:isDoor(b.id)?6500.:2870.;
    double depth=min(.068,(plastic-1.6)/resistance);
    if(m.withdrawn&&!isDoor(b.id))depth=min(depth,max(.001,h.depth*1.23));
    else depth=min(depth,max(.001,h.depth*1.23+.5*travel));
    if(depth<=0.)return;
    if(!dent.formed)dent.start(b,f);
    // A second blow bends material around the new point of contact.
    // Only the unrecovered kinetic energy from this contact is available.
    double radius=.087+1.23*depth;
    for(int i:b.shape.nodes)if(f.shed[i]==ImpactFrame::independent){
        double r=norm2(d.patch[i].at-m.scuffAt)/sq(radius);
        if(r>=1.||!dent.samples[i].mobility)continue;
        V offset=n*(depth*sq(1.-r));
        dent.samples[i].q+=offset;
    }
}
// A loose pressing can fold or draw its neighbours in, but a concentrated
// blow cannot stretch a 90 mm strip to a metre. Return the plastic
// displacement to the admissible chord lengths of the sheet. No springs
// or fictitious kinetic energy are added to the rigid body. Use the
// rigid contact loss once, in impactMark, before distributing the fold.
void formSheet(Dent& dent,Body& b,ImpactFrame& f){
    auto* samples=dent.samples;
    for(int pass=0;pass<6;pass++){
        double most=0;
        auto solve=[&](const PanelDef::Chord& c){
            if((c.link>=0&&f.failure[c.link]==255)||
               f.shed[c.i]!=ImpactFrame::independent||f.shed[c.j]!=ImpactFrame::independent)return;
            auto& a=samples[c.i];auto& u=samples[c.j];
            V r=u.q-a.q;
            double len2=norm2(r);
            double limit=c.limit;
            // A previously crushed pressing carries its original set
            // into this contact. Do not repair it with the next blow.
            V old=u.before-a.before;
            if(!b.m.withdrawn&&norm2(old)>sq(limit))limit=norm(old);
            if(len2<sq(limit)){
                // Allow folding in compression. Bound the total turn
                // per grid interval to avoid turning the mesh inside out.
                r-=u.rest-a.rest;len2=norm2(r);limit=c.turn;
                if(!b.m.withdrawn){
                    V prior=old-(u.rest-a.rest);
                    if(norm2(prior)>sq(limit))limit=norm(prior);
                }
                if(len2<sq(limit))return;
            }
            double len=sqrt(len2),gap=len-limit;
            if(gap<.000015)return;
            double sum=a.mobility+u.mobility;
            if(!sum)return;
            most=max(most,gap);
            V delta=r*(gap/(sum*len));
            a.q+=delta*a.mobility;u.q-=delta*u.mobility;
        };
        auto& sheet=b.shape.sheet;
        if(pass%2)for(auto i=sheet.rbegin();i!=sheet.rend();i++)solve(*i);
        else for(auto& c:sheet)solve(c);
        if(most<.00024)break;
    }
    for(int i:b.shape.nodes)if(f.shed[i]==ImpactFrame::independent){
        auto& g=f.point[i];
        auto& s=samples[i];
        V shift=s.q-s.before;
        g.permanent=V(g.permanent)+shift;
        g.displacement=V(g.displacement)+shift;
    }
}
struct HitResult {V impulse{};double normal=0.,plastic=0.,friction=0.;};
HitResult resolve(Dent& dent,Body& p,ImpactFrame& f,const Contact& h,const Counterpart& other,
                  double mu,double bounce,double dt){
    V at=h.at,n=h.normal,r=at-p.m.pose.p;
    auto rel=[&]{return p.speed(at)-other.speed(at);};
    auto mobility=[&](V d){return 1./p.mass+compliance(r,d,p.inverse)+other.mobility(at,d);};
    double speed=dot(rel(),n);
    if(speed>=0)return {};
    double magnitude=-speed*(1.+bounce*smooth(.37,2.1,-speed))/mobility(n);
    if((h.object>=0&&p.m.pinned)||h.object==Ground){
        // A flange contact rises over the crushed thickness of the skin.
        // Limit the instantaneous impulse by its local section response.
        auto& sample=frameDef().patch[h.node];
        double k=min(2.4e6,max(1.7e5,sample.k));
        if(h.object==Ground)k=max(k,1.52e6);
        double damping=(h.object>=0?.58:1.17)*sqrt(k/mobility(n));
        double bearing=k*h.depth-damping*speed;
        magnitude=min(magnitude,dt*bearing/(1.+dt*(damping+k*dt)*mobility(n)));
    }
    V j=n*magnitude;
    p.apply(at,j);
    // Evaluate the remaining slip including the counter-impulse before
    // clamping the friction cone. Work is integrated at the mean velocity.
    auto recoil=[&](V q){return other.response(at,q);};
    V after=rel()+recoil(j);
    double plastic=max(0.,-.5*dot(j,after+n*speed));
    V slip=reject(after,n);
    V tangent=cap(-slip/mobility(unit(slip)),mu*magnitude);
    p.apply(at,tangent);
    double friction=max(0.,-.5*dot(tangent,after+rel()+recoil(j+tangent)));
    auto& m=p.m;
    m.work+=plastic;m.sliding+=friction;
    m.impulse+=magnitude;
    m.load+=magnitude/dt;
    m.peak=max(m.peak,m.load);
    impactMark(dent,p,f,h,plastic,friction,-dt*speed);
    return {j+tangent,magnitude,plastic,friction};
}

// An open door can be the only part within reach of the pole. Route its
// strike through the same recording, pressure map and event history as
// an impact on the closed shell. A loose part stays on its own ledger.
void recordStrike(Carrier& chassis,Body& b,const Contact& h,HitResult hit,double dt){
    auto& a=chassis.car.state;auto& s=a.shell;auto& f=s.impactFrame;
    // The former pressure ledger used the North Pass object table even
    // on earlier surveys. Keep those centres for archived door strikes.
    const auto& survey=chassis.car.spec.road.layout<Fixture::FixedSite?ridgeSite():site();
    auto& d=frameDef().patch[h.node];
    auto& u=f.point[h.node];
    V v=a.body.r.inv(a.v);
    V at=chassis.frame.local(h.at),normal=a.body.r.inv(h.normal);
    double force=hit.normal/dt;
    bool first=!f.hit();
    if(first){
        f.firstNode=h.node;f.contactTime=a.clock;f.speed=norm(a.v);
        f.first=at;f.normal=normal;f.approach=v;f.object=h.object;
        f.angle=std::atan2(abs(v.y),v.x);
        f.center=chassis.frame.local(survey.objects[h.object].center);f.axis=a.body.r.inv(Z);
    }
    if(first||a.clock-f.lastTime>.11){
        f.episodeTime=a.clock;f.episodeSpeed=norm(a.v);
        f.episodeAngle=std::atan2(abs(v.y),v.x);
        f.episodeAt=at;f.episodeNormal=normal;
        f.episodeObject=h.object;f.episodeNode=h.node;
        f.strikes[f.episodes%f.strikes.size()]={a.clock};
        ++f.episodes;
    }
    f.lastTime=a.clock;f.awake=1;f.quiet=0;
    f.load+=force;f.peakLoad=max(f.peakLoad,f.load);f.impulse+=hit.normal;
    auto& event=f.strikes[(f.episodes-1)%f.strikes.size()];
    event.impulse+=hit.normal;event.peak=max(event.peak,f.load);
    f.impulseVector+=a.body.r.inv(hit.impulse);f.plane=at;
    s.contact+=force;s.peakForce=max(s.peakForce,s.contact);s.hitPeak=max(s.hitPeak,s.contact);
    if(force>s.impact){s.lastHit=h.at;s.hitNormal=h.normal;s.lastObject=h.object;s.lastNode=-1;s.impact=force;}
    if(!u.pressure)f.touched++;
    u.pressure=max(u.pressure,uint8_t(clamp(255.*force/5700.,1.,255.)));
    u.contact=uint8_t(clamp(255.*force/4400.,1.,255.));
    u.peakLoad=max(u.peakLoad,float(force));
    u.impulse+=float(hit.normal);u.work+=float(hit.plastic);
    double depth=norm(u.permanent);
    if(depth>f.stroke){f.stroke=depth;f.deepest=h.node;}
    if(depth>f.peakDisplacement){f.peakDisplacement=depth;f.peakIndex=h.node;}
    f.external+=hit.plastic+hit.friction;f.normalWork+=hit.plastic;f.shearWork+=hit.friction;
    f.work+=hit.plastic;s.crushWork+=hit.plastic;s.frictionWork+=hit.friction;
    if(survey.objects[h.object].round()){
        u.tool=Counterface::Pole;
        // Position of the die in the moving panel's material frame.
        auto& p=b.m;
        V axis=survey.objects[h.object].center;
        axis.z=h.at.z;
        V line=p.center+p.pose.local(axis);
        bool side=d.at.x>-.42&&d.at.x<3.12;
        u.poleMM=int16_t(clamp(std::round(1000.*(side?line.x:line.y)),-32767.,32767.));
        if(h.node<frameDef().outer)
            f.impressions[h.node].press(b.m.pose.r.inv(h.normal),b.m.pose.r.inv(Z),u.displacement);
    }
    if(isDoor(b.id)){
        auto& pane=f.panes[int(b.id)-1];
        double shatter=smooth(7.,83.,b.m.work);
        if(shatter>pane.intensity){
            if(!pane.time){pane.time=a.clock;pane.start=V{d.at.x,d.at.y,max(.938,d.at.z)};}
            pane.intensity=float(shatter);
        }
    }
}
constexpr int bucketCount=4096;
// Rebuild a sparse grid only while articulated or loose pieces are close
// enough to hit the car or each other. The entries are the current bent
// surfaces. There is no collision with a phantom undeformed bumper.
struct Proximity {
    struct Sample {V p;double radius;int next;int part;};
    Sample samples[pointLimit];
    // The mask avoids walking a bucket containing only samples from
    // this same panel. Keep insertion and visit order for all other hits.
    static_assert(panelCount<=16&&pointLimit<32767);
    struct Bucket {int16_t first=-1;uint16_t parts=0;};
    Bucket buckets[bucketCount];
    bool car=false;
    // At opposite ends of the vehicle a flying lamp and a bumper can
    // leave the entire floorpan between them. Don't insert the floorpan
    // into the contact grid unless a query actually reaches it.
    struct Range {
        V lo{1.e30,1.e30,1.e30},hi=-lo;
        void add(V p){
            lo={min(lo.x,p.x),min(lo.y,p.y),min(lo.z,p.z)};
            hi={max(hi.x,p.x),max(hi.y,p.y),max(hi.z,p.z)};
        }
        bool overlaps(const Range& b,double r)const{
            return lo.x<=b.hi.x+r&&hi.x+r>=b.lo.x&&lo.y<=b.hi.y+r&&hi.y+r>=b.lo.y&&
                   lo.z<=b.hi.z+r&&hi.z+r>=b.lo.z;
        }
    };
    // The first pass of the body filter only needs X. Keep this table
    // contiguous so rejected points never have to fetch the full patch.
    std::array<double,pointLimit> initialX{};
    V outward[pointLimit];
    Proximity(){
        auto& d=frameDef();
        for(size_t i=0;i<d.patch.size();++i){
            initialX[i]=d.patch[i].at.x;
            auto normal=d.parts[int(d.part[i])].out;
            outward[i]=unit(d.patch[i].normal+normal,normal);
        }
    }
    Range limits[panelCount];
    uint32_t neighbours=0;
    // The local hull is independent of rigid flight. Retain the detailed
    // returns until one of their pressure points actually moves. Compare
    // the source values, so scrubbing or switching cars is safe.
    Local saved[pointLimit]{};
    std::array<std::vector<V>,panelCount> hulls;
    const std::vector<V>& outline(const Body& body,const ImpactFrame& f){
        auto& def=body.shape;
        auto& hull=hulls[int(body.id)];
        bool changed=hull.empty();
        for(int i:def.nodes){
            auto now=f.point[i].displacement;
            if(!(saved[i]==now)){saved[i]=now;changed=true;}
        }
        if(changed){
            hull.resize(def.outline.size());
            for(size_t j=0;j<hull.size();j++)hull[j]=def.outline[j].position(f);
        }
        return hull;
    }
    static constexpr double density=7.6;
    static int hash(int x,int y,int z){
        return int((uint32_t(x)*73856093u^uint32_t(y)*19349663u^uint32_t(z)*83492791u)&(bucketCount-1));
    }
    void build(Carrier& vehicle,bool include,bool multiple){
        car=include;
        auto& f=vehicle.car.state.shell.impactFrame;
        auto& d=frameDef();
        std::fill_n(buckets,bucketCount,Bucket{});
        // Find the envelope of possible moving query points in the
        // chassis frame. Bound the fixed points' small modal offsets
        // before evaluating all nine modes. The extra 15 cm covers
        // both contact radii and both offsets inside the outer skin.
        std::array<Range,panelCount> boxes;
        std::array<Range,16> bands;
        auto index=[](double x){return clamp(int(clamp(3.+x*2.,0.,15.)),0,15);};
        double span=.15;
        for(int j=0;j<nFlex;j++)span+=abs(f.flex.x[j])*d.envelope[j];
        neighbours=0;
        std::fill_n(limits,panelCount,Range{});
        for(uint32_t bits=f.moving;bits;bits&=bits-1){
            int id=std::countr_zero(bits);
            auto& p=f.parts[id];
            bool near=include&&norm2(p.pose.p-vehicle.frame*V{1.38,0.,.68})<sq(p.radius+2.74);
            auto r=p.relative(vehicle.frame);
            for(int i:d.parts[id].nodes)if(f.shed[i]==ImpactFrame::independent){
                V x=r*(d.patch[i].at+contactTravel(f,i));
                boxes[id].add(x);
                if(near)for(int j=index(x.x-span),last=index(x.x+span);j<=last;j++)bands[j].add(x);
            }
            if(multiple)for(uint32_t prior=f.moving&((1u<<id)-1);prior;prior&=prior-1){
                int j=std::countr_zero(prior);
                if(boxes[id].overlaps(boxes[j],.15))neighbours|=(1u<<j)|(1u<<id);
            }
        }
        if(!include&&!neighbours)return;
        double firstX=1.e30,lastX=-1.e30;
        for(auto& band:bands){
            band.lo-=V{span,span,span};band.hi+=V{span,span,span};
            firstX=min(firstX,band.lo.x);
            lastX=max(lastX,band.hi.x);
        }
        for(int i=0;i<int(d.patch.size());i++){
            int part=f.shed[i]==ImpactFrame::independent?int(d.part[i]):0;
            if(part==0&&(!include||f.shed[i]))continue;
            auto& g=d.patch[i];
            V p;
            if(part){
                if(!(neighbours&(1u<<part)))continue;
                p=worldPatch(f,i,vehicle.frame);
            }else{
                const auto& u=f.point[i].displacement;
                double x=initialX[i]+u.x;
                if(x<firstX||x>lastX)continue;
                const auto& box=bands[index(x)];
                V lo=box.lo,hi=box.hi;
                if(x<lo.x||x>hi.x)continue;
                double y=g.at.y+u.y;if(y<lo.y||y>hi.y)continue;
                double z=g.at.z+u.z;if((z<lo.z||z>hi.z)&&g.zone!=Zone::Hood)continue;
                V shift=V(u)+d.shape[i].sum(f.flex.x);
                if(g.zone==Zone::Hood)shift.z+=HoodPoint(g.at).position(f);
                p=vehicle.frame*(g.at+shift);
            }
            double radius=clamp(g.radius,.026,.057);
            if(!part&&i<d.outer)p-=vehicle.frame.r*g.normal*(radius*.70);
            int k=hash(int(std::floor(p.x*density)),int(std::floor(p.y*density)),int(std::floor(p.z*density)));
            limits[part].add(p);
            auto& bucket=buckets[k];
            samples[i]={p,radius,bucket.first,part};
            bucket.first=int16_t(i);
            bucket.parts|=uint16_t(1u<<part);
        }
    }
    void find(const ImpactFrame& f,Body& b,int i,V p,double radius,Manifold& hits,bool near,V delta,V outside)const{
        double distance2=norm2(delta);
        bool original=distance2<sq(.163);
        double closing=-dot(delta,outside);
        // Both candidate types would reject this motion below. Check
        // once before walking the neighbourhood of an opening seam.
        if(distance2<.0025&&closing<=.012)return;
        double h=radius+.057001;
        // Test the actual world-space bounds of other samples before
        // looking up cells. On a detached bumper most pressure points
        // have no overlap with the small part at its far end.
        Range query{p,p};
        bool possible=near&&limits[0].overlaps(query,h);
        for(uint32_t bits=neighbours&~(1u<<int(b.id));!possible&&bits;bits&=bits-1)
            possible=limits[std::countr_zero(bits)].overlaps(query,h);
        if(!possible)return;
        const auto allowed=~((1u<<int(b.id))|uint32_t(!near));
        auto low=[&](double v){return int(std::floor((v-h)*density));};
        auto high=[&](double v){return int(std::floor((v+h)*density));};
        for(int x=low(p.x);x<=high(p.x);x++)for(int y=low(p.y);y<=high(p.y);y++)for(int z=low(p.z);z<=high(p.z);z++){
            auto bucket=buckets[hash(x,y,z)];
            if(!(bucket.parts&allowed))continue;
            for(int j=bucket.first;j>=0;j=samples[j].next){
                auto& s=samples[j];
                if(s.part==int(b.id)||(!s.part&&!near))continue;
                // A bolted lamp is nested inside the lid. Do not treat
                // this designed overlap as a second contact just because
                // an unrelated piece has entered the broad phase.
                if(s.part&&((onTrunk(b.id)&&s.part==int(Panel::Deck))||
                            (b.id==Panel::Deck&&onTrunk(Panel(s.part))))){
                    auto& lid=f.parts[int(Panel::Deck)];
                    auto& lamp=f.parts[onTrunk(b.id)?int(b.id):s.part];
                    if(lid.withdrawn&&std::popcount(lamp.pinned)>=2)continue;
                }
                double limit=radius+s.radius;
                V r=p-s.p;
                if(norm2(r)>=limit*limit)continue;
                V normal=unit(r,outside);
                double gap=limit-norm(r);
                // Neighbouring pressings already overlap by a contact
                // radius when the fasteners give way. A pre-existing
                // overlap is unilateral. Let the skin slide out over the
                // underlying hardware without catching on the far side
                // of every discrete sampling ball.
                if(original){
                    if(s.part){
                        if(distance2<.0025||dot(r,delta)>=0.)continue;
                    }else{
                        if(closing<=.012)continue;
                        normal=outside;gap=min(gap,closing-.012);
                    }
                }
                hits.add({p-normal*radius,normal,i,s.part?Other:Frame,s.part,gap});
            }
        }
    }
};
struct Casing {
    int index;
    V center,axis;
    double radius;
    void query(V p,double offset,int node,Manifold& hits)const{
        V to=p-center;
        if(norm2(to)>sq(.52))return;
        V radial=reject(to,axis);
        double width=dot(to,axis),d=norm(radial);
        V n=unit(radial,Z);
        V r=axis*(width-clamp(width,-.093,.093))+n*max(0.,d-radius+.024);
        double limit=.024+offset;
        if(norm2(r)>=sq(limit))return;
        V normal=unit(r,d-radius>abs(width)-.119?n:axis*double(width<0?-1:1));
        hits.add({p-normal*offset,normal,node,Tyre,index,limit-norm(r)});
    }
};
// The hinge brackets, the return lip of a door and its aperture overlap
// at the resolution of the pressure patches. While the pair of bearings
// guides a normal swing, the stop and latch constrain those surfaces.
// Test them against one another again if the aperture folds, a hinge
// tears or the check strap pulls through. External contacts stay active.
bool guided(const Body& b,const ImpactFrame& f){
    if(onTrunk(b.id)){
        auto& deck=f.parts[int(Panel::Deck)];
        if(!deck.withdrawn||deck.pinned!=3||b.m.pinned!=7)return false;
    }else if(!(isDoor(b.id)||b.m.withdrawn)||b.m.pinned!=3||b.m.checkBreak)return false;
    if(f.peakDisplacement<.024)return true;
    for(int j=0;j<3;j++)
        if(norm2(contactTravel(f,b.shape.sockets[j].support))>sq(.024))return false;
    return true;
}
// The support outline can contain hundreds of points. Above a depression
// only its lowest edge can touch. The four corners cover every 20 m cell
// reached by this 4 m box. Fall back to the full sampler at the boundary,
// around the variable curb or on an unrecognised height profile.
bool belowZero(const Road& road,V center){
    if(!onSite(road)||center.x<2.1||center.y<2.1||center.x>1997.9||center.y>1197.9)return false;
    if(adjustable(road)&&abs(center.x-1125.)<6.&&abs(center.y-390.)<6.)return false;
    auto& ground=terrainFor(road);
    for(double dx:{-2.,2.})for(double dy:{-2.,2.})
        for(int i:ground.localFeatures(center.x+dx,center.y+dy)){
            auto& g=ground.features[i];
            if(g.height>0.||(g.type!=Feature::Bar&&g.type!=Feature::Ditch))return false;
        }
    return true;
}
void contacts(Body& b,Carrier& chassis,Proximity& grid,bool check,double dt,Outline mode){
    auto& c=chassis.car;auto& a=c.state;auto& s=a.shell;auto& f=s.impactFrame;
    auto& p=b.m;auto& road=c.spec.road;
    auto& d=frameDef();
    bool near=grid.car&&!guided(b,f)&&norm2(p.pose.p-chassis.frame*V{1.38,0.,.68})<sq(p.radius+2.74);
    bool loose=false;
    Casing tires[4];
    int n=0;
    for(int j=0;j<4;j++){
        auto& w=a.wheels[j];
        if(!w.detached&&!near)continue;
        V hub=c.hub(j);
        if(norm2(hub-p.pose.p)>sq(p.radius+.51))continue;
        tires[n++]={j,hub,w.detached?w.freeAxis:a.body.r*rz(w.angle)*rx(-side(j)*w.camber)*Y,w.rad};
        loose|=w.detached;
    }
    if(p.settled&&!near&&!check&&!loose)return;
    // The points buried deepest in a fixture must never evict a floor
    // contact from the manifold. It can carry the full assembly weight.
    Manifold outside,inside,support;
    auto* fixtures=onSite(road)?&terrainFor(road).nearby(p.pose.p.x,p.pose.p.y):nullptr;
    double roadZ=a.soil.height(road,p.pose.p);
    bool floor=p.pose.p.z-p.radius<roadZ+.2;
    auto& bank=a.bridges;
    bool bridge=bank.near(road,p.pose.p,p.radius+.3)&&bank.present(p.pose.p,p.radius+.3);
    bool deck=bridge||arch::near(road,p.pose.p,p.radius+.3);
    bool flat=onSite(road)?!road.track.near(p.pose.p,3.)&&terrainFor(road).localFeatures(p.pose.p.x,p.pose.p.y).empty():road.layout==Fixture::Level;
    // A built lane with zero relief and no neighbouring site features
    // has exactly the same support plane as its surrounding apron.
    if(mode==Outline::Filtered&&testSite(road)&&road.track.near(p.pose.p,3.)&&
       road.track.ceiling()==0.&&terrainFor(road).localFeatures(p.pose.p.x,p.pose.p.y).empty())flat=true;
    bool awake=!p.settled;
    bool trapped=a.clock-p.moving<.007;
    double radius=lightUnit(b.id)?.027:b.shape.thickness;
    auto* mobile=a.trolley.enabled()?&a.trolley:nullptr;
    std::optional<TrolleyFace> sled;
    if(mobile)sled.emplace(*mobile,Pose{});
    double outlineZ=1000.,deckZ=1000.;V low{},lift{},deckLow{},deckUp{};
    auto sample=[&](V pos,double r,int i,bool hull=false){
        if(awake&&floor){
            double z=flat?roadZ:a.soil.height(road,pos);
            if(hull&&pos.z-r-z<outlineZ){
                outlineZ=pos.z-r-z;low=pos;
                if(outlineZ<-.0015)lift=flat?Z:a.soil.normal(road,pos);
            }
            if(pos.z-z<r+.002&&(hull||p.pinned||outlineZ<.003)){
                V up=flat?Z:a.soil.normal(road,pos);
                double gap=r-(pos.z-z)*up.z;
                // The larger pressure spheres support a hinged sheet in
                // a pinch. A free part must settle on the actual outline.
                if(!hull&&!p.pinned)gap=min(gap,.003-outlineZ);
                support.add({pos-up*r,up,i,Ground,-1,gap});
            }
        }
        if(awake&&deck){
            tilt::Contact q;
            bool found=false;
            if(bridge)found=bank.query(pos,r+.02,q);
            else{
                arch::SurfacePoint track;
                found=arch::query(pos,r+.02,track);
                q={-1,track.gap,track.normal,track.face};
            }
            if(found&&q.gap<pos.z-roadZ){
                const double clear=q.gap-r;
                if(hull&&clear<deckZ){deckZ=clear;deckLow=pos;deckUp=q.normal;}
                if(clear<.002&&(hull||p.pinned||deckZ<.003)){
                    double gap=hull||p.pinned?-clear:min(-clear,.003-deckZ);
                    support.add({pos-q.normal*r,q.normal,i,Ground,q.plate,gap});
                }
            }
        }
        if(awake&&fixtures)for(int j:*fixtures){
            auto& o=terrainFor(road).objects[j];
            if(!o.deployed(road.track))continue;
            if(o.bundle>=0&&yielding(road)){
                V relative=pos-o.center;
                relative.z=max(relative.z,.0002-o.half.z);
                auto v=a.bundles.stacks[o.bundle].nearest(relative,r);
                if(v.layer>=0)outside.add({pos-v.normal*r,v.normal,i,j,v.layer,r-v.gap});
                continue;
            }
            if(o.round()){
                if(norm2((pos-o.center).flat())>sq(r+o.half.x))continue;
            }else if(o.yaw==0.&&!o.edge()){
                V box=pos-o.center;
                if(abs(box.x)>o.half.x+r||abs(box.y)>o.half.y+r||abs(box.z)>o.half.z+r)continue;
            }
            // A foundation flush with the road has no exposed underside.
            // A wrapped edge reaching the foot of a post is still pushed
            // out sideways, never down through the road.
            V query=pos;
            if(o.center.z-o.half.z<=roadZ+.001)
                query.z=max(query.z,o.center.z);
            auto v=nearestPoint(query,o,s.barrierCrush);
            if(v.gap<r)outside.add({pos-v.normal*r,v.normal,i,j,-1,r-v.gap});
        }
    };
    bool fixed=awake&&(floor||deck||(fixtures&&!fixtures->empty()));
    if(!fixed&&!n&&!sled&&!check&&!near&&!p.lastPressure)return;
    if(fixed){
        auto& hull=grid.outline(b,f);
        bool freeFloor=!deck&&(!fixtures||fixtures->empty());
        bool limited=mode==Outline::Filtered&&freeFloor&&(flat||(!road.track.near(p.pose.p,3.)&&belowZero(road,p.pose.p)));
        const V up=p.pose.r.transpose().c;
        // Keep the 7.5 mm outline radius, the 3 mm guard for secondary
        // samples and a numerical margin. The hood also has a hinge mode.
        const double cutoff=(flat?roadZ:0.)+.0075+.003+.00001-p.pose.p.z;
        auto visit=[&](size_t j){
            auto& q=b.shape.outline[j];
            int i=q.nodes[0];
            if(f.shed[i]!=ImpactFrame::independent)return;
            V x=hull[j];
            if(b.id==Panel::Hood)x.z+=HoodPoint(q.at).position(f);
            sample(p.pose*(x-p.center),.0075,i,true);
        };
        if(!limited){
            for(size_t j=0;j<hull.size();j++)visit(j);
        }else for(size_t j=0;j<hull.size();j++){
            V x=hull[j];
            if(b.id==Panel::Hood)x.z+=HoodPoint(b.shape.outline[j].at).position(f);
            V local=x-p.center;
            // A point inside this sphere stays in the checked box at
            // every orientation. Use the same visit order at the edge.
            if(dot(local,up)>cutoff&&(flat||norm2(local)<sq(1.95)))continue;
            visit(j);
        }
    }
    for(int i:b.shape.nodes)if(f.shed[i]==ImpactFrame::independent){
        auto& g=d.patch[i];
        f.point[i].contact=0;
        V t=g.at+contactTravel(f,i)-p.center;
        V pos=p.pose*t;
        double r=clamp(radius,.015,.033);
        if(i<d.outer)pos-=p.pose.r*g.normal*(r*.37);
        if(!lightUnit(b.id))sample(pos,r,i);
        if(sled){
            Footprint h;
            if(sled->sample(*mobile,pos,r,0.,h))outside.add({pos-h.normal*r,h.normal,i,Sled,-1,-h.gap});
        }
        if(!trapped){
            if(near||(check&&(grid.neighbours&(1u<<int(b.id))))){
                V delta=p.pose*t-chassis.frame*(t+p.center);
                V normal=chassis.frame.r*grid.outward[i];
                grid.find(f,b,i,pos,max(.032,r),inside,near,delta,normal);
            }
            for(int j=0;j<n;j++)tires[j].query(pos,r,i,inside);
        }
    }
    double weight=0.;
    Dent dent;
    HitResult strikes[Manifold::limit]{};
    V correction{},edge{};
    int edges=0;
    for(int pass=0;pass<3;pass++){
        auto& manifold=pass==2?support:pass?outside:inside;
        for(int j=0;j<manifold.count;j++){
            auto& h=manifold.points[j];
            V at=h.at;int obj=h.object,rotor=-1;
            double mu=.36,bounce=.14;
            Counterpart other;
            Footprint hit;
            switch(obj){
                case Ground:
                    if(h.other>=0){
                        other.velocity=bank.velocity(h.other,at);
                        other.linear=tilt::inverseMass(h.other,at,h.normal);
                    }else if((rotor=rollers::slot(road.track,at))>=0){
                        other.velocity.x=a.drums.velocity(rotor);
                        other.invBelt=1./rollers::mass(road.track,rotor);
                    }else if(a.shuttles.active)other.velocity.y=a.shuttles.velocity(road,at,a.clock);
                    mu=material(a.shuttles.pavement(road,at,a.clock)).friction*(cover(b.id)?.52:.61);
                    bounce=cover(b.id)?.31:lightUnit(b.id)?.26:.14;
                    break;
                case Sled:
                    if(!sled->sample(*mobile,at,0.,.002,hit))continue;
                    other.velocity=hit.velocity;other.linear=hit.invMass;
                    break;
                case Frame:other=vehicle(chassis);break;
                case Tyre:{
                    auto& w=a.wheels[h.other];
                    if(w.detached)other=wheel(w);
                    else{
                        other=vehicle(chassis);
                        V axis=a.body.r*rz(w.angle)*rx(-side(h.other)*w.camber)*Y;
                        other.axle=axis;other.rolling=cross(axis,at-c.hub(h.other));
                        other.velocity+=c.hubVelocity(h.other)-other.speed(c.hub(h.other))+
                                        other.rolling*(w.omega-dot(other.rotation,axis));
                        mu=.55;
                    }
                    break;
                }
                case Other:other=otherBody(Body(Panel(h.other),f));break;
                default:
                    if(obj>=0&&h.other>=0){
                        other.velocity=a.bundles.velocity(site().objects[obj].bundle,h.other);
                        other.linear=a.bundles.inverse(site().objects[obj].bundle,h.other,-h.normal);
                        mu=.54;
                    }
                    break;
            }
            if(!p.pinned&&pass&&obj!=Sled){
                if(obj==Ground)
                    correction+=h.normal*max(0.,min(h.depth,.023)-dot(h.normal,correction));
                else{
                    // A detached cover can wrap both sides of a post.
                    // Opposed presses must cancel, never moving the entire
                    // part by the depth of the last sample every substep.
                    edge+=h.normal*h.depth;
                    ++edges;
                }
            }
            HitResult result=resolve(dent,b,f,h,other,mu,bounce,dt);
            V q=result.impulse;
            if(result.normal<=0)continue;
            if(!p.firstHit)p.firstHit=a.clock;
            if(p.settled&&result.normal>.008){p.settled=p.supported=0.;}
            if(!pass){
                if(!p.hitCar&&result.normal>.01)p.hitCar=a.clock;
                if(obj==Frame||(obj==Tyre&&!a.wheels[h.other].detached))
                    s.transfer.add(result.normal,chassis.frame.local(at));
                if(obj==Other){
                    Body peer(Panel(h.other),f);
                    peer.apply(at,-q);
                    if(result.normal>.008)peer.m.settled=peer.m.supported=0.;
                }else if(obj==Tyre&&a.wheels[h.other].detached){
                    auto& w=a.wheels[h.other];
                    V spin=other.rotation-other.inverse*cross(at-w.freePos,q);
                    w.freeVel-=q/spec::wheelMass;
                    w.omega=dot(spin,w.freeAxis);w.tumble=reject(spin,w.freeAxis);
                }else if(obj==Tyre){
                    double moment=dot(other.rolling,q);
                    a.wheels[h.other].omega-=moment/spec::wheelI;
                    chassis.apply(at,-q,other.axle*moment);
                }else chassis.apply(at,-q);
            }else if(obj==Ground){
                if(h.other>=0)bank.react(h.other,at,q);
                if(rotor>=0)a.drums.react(rotor,q.x);
                weight+=result.normal;
                if(!p.onGround)p.onGround=a.clock;
            }else{
                s.externalImpulse+=q;s.externalMoment+=cross(at,q);
                s.impulse+=result.normal;
                s.transfer.outside+=result.normal;
                if(obj==Sled)mobile->apply(hit,q/dt,{},dt);
                if(obj>=0&&h.other>=0)a.bundles.react(site().objects[obj].bundle,h.other,-q);
                if(obj>=0&&p.pinned&&p.withdrawn)strikes[j]=result;
                if(obj==0)s.wall.add(at.y-site().objects[0].center.y,at.z,-q.x,.034);
                if(obj==2)s.pole.add(at-site().objects[2].center.flat(),q,result.normal,.034);
            }
        }
    }
    if(dent.formed)formSheet(dent,b,f);
    // Record the final set, including the pull of the surrounding sheet.
    for(int j=0;j<outside.count;++j)if(strikes[j].normal>0.)
        recordStrike(chassis,b,outside.points[j],strikes[j],dt);
    if(p.pinned){
        // A single loose leaf is free to rotate around the remaining
        // eye. Remove only the slow position drift at the road, keeping
        // the eye fixed. Forces and fracture still use the pressure solve.
        if(deckZ<outlineZ){outlineZ=deckZ;low=deckLow;lift=deckUp;}
        if(outlineZ<-.0015&&std::has_single_bit(p.pinned)&&isDoor(b.id)){
            V pivot=p.pose*p.pins[std::countr_zero(p.pinned)].part;
            V arm=cross(low-pivot,lift);
            double distance=min(-.0015-outlineZ,.33*dt);
            M turn=rotation(arm*(distance/max(.0225,norm2(arm))));
            p.pose.r=turn*p.pose.r;
            p.pose.p=pivot+turn*(p.pose.p-pivot);
        }
        return;
    }
    if(!p.settled){
        p.pose.p+=cap(correction,.023);
        if(edges)p.pose.p+=cap(edge*(dt*116./edges),1.85*dt);
        if(weight>0.)p.momentum-=cap(p.momentum,weight*.023);
        // Frictional settling, with explicit wake-up on a later collision.
        // A sleeping part cannot respond when the other end tips.
        if(!bridge&&!a.shuttles.supports(p.pose.p,p.radius,a.clock)&&!a.drums.supports(p.pose.p,p.radius)&&weight>0&&norm2(p.v)+norm2(p.spin())*sq(p.radius)<.0064){
            p.supported+=dt;
            if(p.supported>.108){p.v=p.momentum={};p.settled=a.clock;}
        }else if(weight<=0&&norm2(p.v)<.0016){
            p.supported=max(0.,p.supported-dt*.3);
        }else p.supported=0.;
    }else p.v=p.momentum={};
}

struct BearingPin {
    int index=0,peer=0;
    V at{},error{},bias{},impulse{};
    M mass{};
    double softness=0;
};
double signedAngle(M rel,V axis){
    V t=unit(reject(abs(axis.x)>.85?Y:X,axis));
    return std::atan2(dot(cross(t,rel*t),axis),dot(t,rel*t));
}
void constrain(Body& b,Carrier& chassis,double dt){
    auto& p=b.m;auto& state=chassis.car.state;auto& f=state.shell.impactFrame;
    auto& d=frameDef();
    auto& pose=chassis.frame;
    double forceLimit=chassis.car.spec.yield;
    constexpr double hingeK=1.74e6;
    BearingPin joint[mountSlots];int count=0;
    bool hinge=hinged(b.id)&&(p.pinned&3)==3;
    bool onLid=(b.id==Panel::LeftTail||b.id==Panel::RightTail)&&f.moves(Panel::Deck);
    auto& lid=f.parts[int(Panel::Deck)];
    M support=onLid?lid.pose.r:pose.r;
    M rel=support.transpose()*p.pose.r;
    V axis{},axisW{};
    if(hinge){
        V expected=isDoor(b.id)?-Z*panelSide(b.id):b.id==Panel::Hood?-Y:Y;
        axis=unit(p.pins[0].part-p.pins[1].part,expected);
        if(dot(axis,expected)<0.)axis=-axis;
        axisW=pose.r*axis;
        p.angle=signedAngle(rel,axis);p.lift=max(p.lift,p.angle);
        p.limit=b.id==Panel::Hood?lids::frontLimit:
                b.id==Panel::Deck?(p.withdrawn?lids::rearLimit:1.28):1.13;
        if(isDoor(b.id)){
            double speed=dot(axisW,p.spin()-state.body.r*state.w);
            if(p.handle>0.){
                // Finite effort at the inside pull. A strike overcomes
                // the driver's hand and the door swings under its own mass.
                double target=p.closing?-.018:1.032;
                double effort=clamp(245.*(target-p.angle)-72.*speed,-98.,98.);
                if(p.work>3.||state.clock-p.handle>2.65){p.handle=0.;}
                else{
                    V j=axisW*(dt*effort);
                    b.apply(p.pose.p,{},j);chassis.apply(chassis.com,{},-j);
                }
            }
            if(!p.checkBreak&&!p.handle&&!p.closing&&p.angle>.881){
                // Roller and pocket in the check strap. The shallow
                // detent keeps an unloaded door open on level ground.
                double hold=clamp(275.*(1.002-p.angle)-9.*speed,-20.,20.);
                V j=axisW*(dt*hold*smooth(.881,.953,p.angle));
                b.apply(p.pose.p,{},j);chassis.apply(chassis.com,{},-j);
            }
            if(p.angle>1.13&&speed>0.){
                // Plastic unrolling of the check strap, followed by
                // prying of the two hinge leaves against the door jamb.
                double limit=p.checkBreak?1.264:1.13;
                double bend=max(0.,p.angle-limit);
                double brake=min(p.checkBreak?1020.:897.,bend*15800.);
                V j=axisW*(-dt*brake);
                b.apply(p.pose.p,{},j);chassis.apply(chassis.com,{},-j);
                p.checkWork+=brake*speed*dt;
                if(!p.checkBreak&&p.checkWork>81.*forceLimit)p.checkBreak=state.clock;
            }
        }
        double supportMoment=0.;
        if(b.id==Panel::Hood){
            // Gas springs load the two eyes along their current axes.
            // Compression damping resists slamming the hood shut.
            for(int s:{-1,1}){
                V top=p.pose*(lids::upper(s)-p.center);
                V foot=pose*lids::lower(s);
                V dir=unit(top-foot);
                double speed=dot(dir,b.speed(top)-chassis.speed(foot));
                // In normal service the intact lever has a longer arm
                // than the remaining pickup on a ripped inner pressing.
                double pressure=p.withdrawn?174.-31.*sat(p.angle/p.limit):345.;
                double force=clamp(pressure-speed*112.,-185.,710.);
                V j=dir*(force*dt);
                b.apply(top,j);chassis.apply(foot,-j);
                if(p.withdrawn)supportMoment+=dot(axisW,cross(top-p.pose*p.pins[0].part,dir*force));
            }
        }
        if(!isDoor(b.id)&&p.withdrawn&&p.handle>0.){
            // A hand lifts the hood until the gas springs can support
            // it. The powered trunk has a slower approach and a soft
            // stop. A blocked or struck lid loses the drive. The pins,
            // pressure surfaces and passive springs keep reacting.
            bool front=b.id==Panel::Hood;
            double elapsed=state.clock-p.handle;
            double goal=p.closing?-.025:p.limit+.002;
            double rate=front?1.18:.875;
            double want=clamp(5.1*(goal-p.angle),-rate,rate)*smooth(0.,.133,elapsed);
            double speed=dot(axisW,p.spin()-state.body.r*state.w);
            V pivot=p.pose*p.pins[0].part;
            V weight=(p.pose.p-pivot)*b.mass;
            if(!front)for(Panel light:{Panel::LeftTail,Panel::RightTail}){
                auto& lamp=f.parts[int(light)];
                if(lamp.pinned)weight+=(lamp.pose.p-pivot)*panelMass(light);
            }
            double load=dot(axisW,cross(weight,Z))*gravity-supportMoment;
            double effort=load+(front?78.:154.)*(want-speed);
            double maximum=front?103.:167.;
            if(p.work>3.||p.checkBreak||(front&&elapsed>2.7)||(p.closing&&elapsed>3.75))p.handle=0.;
            else{
                V j=axisW*(dt*clamp(effort,-maximum,maximum));
                b.apply(p.pose.p,{},j);chassis.apply(chassis.com,{},-j);
            }
        }
        // Door check strap and hinge friction. The angular stop itself
        // is unilateral, so a rebound can close an open panel.
        double speed=dot(axisW,p.spin()-state.body.r*state.w);
        double loss=speed*(isDoor(b.id)?13.:5.)+clamp(speed*21.,-2.,2.);
        V torque=axisW*(-dt*loss);
        b.apply(p.pose.p,{},torque);chassis.apply(chassis.com,{},-torque);
    }else{
        double angle=std::acos(clamp(.5*(rel.a.x+rel.b.y+rel.c.z-1.),-1.,1.));
        p.angle=angle;p.lift=max(p.lift,angle);
        // A single strap can twist. A torn plastic return resists
        // twisting less as the last few lugs peel.
        double k=cover(b.id)?2.7:lightUnit(b.id)?.29:wing(b.id)?4.5:12.;
        V twist=support*(cross(X,rel.a)+cross(Y,rel.b)+cross(Z,rel.c))*.5;
        V speed=p.spin()-(onLid?lid.spin():state.body.r*state.w);
        V torque=-(twist*k+speed*(k*.081))*dt;
        b.apply(p.pose.p,{},torque);
        if(onLid)lid.momentum-=torque;else chassis.apply(chassis.com,{},-torque);
    }
    for(int j=0;j<mountsOn(b.id);j++)if(p.pinned&(1u<<j)){
        auto& socket=b.shape.sockets[j];auto& u=p.pins[j];auto& pin=joint[count++];
        pin.index=j;
        V point=p.pose*u.part;
        int target=socket.support;
        pin.peer=f.shed[target]==ImpactFrame::independent?int(d.part[target]):0;
        if(pin.peer==int(b.id))pin.peer=0;
        auto& peer=f.parts[pin.peer];
        V there=worldPatch(f,target,pose)+(pin.peer?peer.pose.r:pose.r)*u.anchor;
        pin.at=(point+there)*.5;
        pin.error=point-there;
        double force=forceLimit*socket.strength;
        double k=hinge?hingeK:force/(socket.travel*(cover(b.id)?.85:.46));
        double damping=1.36*sqrt(k*b.mass/(1.+std::popcount(p.pinned)));
        pin.softness=1./(dt*(damping+dt*k));
        pin.bias=pin.error*(k/(damping+dt*k));
        auto other=pin.peer?otherBody(Body(Panel(pin.peer),f)):vehicle(chassis);
        auto x=skew(pin.at-p.pose.p),y=skew(pin.at-other.position);
        M inv=M{}*(1./b.mass+other.linear+pin.softness)-x*b.inverse*x-y*other.inverse*y;
        pin.mass=inv.inverse();
    }
    bool arm=hinge&&!isDoor(b.id)&&p.withdrawn;
    // At full extension a stamped arm has only a short lever on the
    // pair of brackets. A travel stop cannot absorb unlimited angular
    // momentum. Share the torque budget between all constraint passes.
    double stopBudget=arm?dt*forceLimit*.037*
        (b.shape.sockets[0].strength+b.shape.sockets[1].strength):0.;
    for(int iteration=0;iteration<5;iteration++){
        for(int j=0;j<count;j++){
            auto& pin=joint[j];
            V at=pin.at;
            auto& other=f.parts[pin.peer];
            V v=pin.peer?other.v+cross(other.spin(),at-other.pose.p):chassis.speed(at);
            V q=pin.mass*(v-b.speed(at)-pin.bias-pin.impulse*pin.softness);
            pin.impulse+=q;
            b.apply(at,q);
            if(pin.peer)Body(Panel(pin.peer),f).apply(at,-q);
            else chassis.apply(at,-q);
        }
        if(hinge){
            double speed=dot(p.spin()-state.body.r*state.w,axisW);
            double bound=clamp(p.angle,0.,p.limit);
            double target=(bound-p.angle)*.18/dt;
            bool beyond=!isDoor(b.id)&&p.angle>p.limit&&speed>target;
            bool stop=(p.angle<0.&&speed<target)||(beyond&&!p.checkBreak);
            if(stop){
                double inv=dot(axisW,(b.inverse+chassis.inverse)*axisW);
                double push=(target-speed)/inv;
                if(arm&&beyond){
                    push=max(push,-stopBudget);stopBudget+=push;
                    double loss=-push*(speed+.5*inv*push);
                    if(loss>0.&&speed>.18)p.checkWork+=loss;
                    if(p.checkWork>forceLimit*(b.id==Panel::Hood?94.:127.))p.checkBreak=state.clock;
                }
                V torque=axisW*push;
                b.apply(p.pose.p,{},torque);chassis.apply(chassis.com,{},-torque);
            }
        }
    }
    for(int j=0;j<count;j++){
        auto& pin=joint[j];
        int slot=pin.index;auto& u=p.pins[slot];
        auto& socket=b.shape.sockets[slot];
        double magnitude=norm(pin.impulse);
        double load=magnitude/dt;
        if(!pin.peer)state.shell.transfer.add(magnitude,pose.local(pin.at));
        u.force=load;u.impulse+=magnitude;
        u.peak=max(u.peak,load);
        u.slip=max(u.slip,norm(pin.error));
        double opening=norm(pin.error)/socket.travel;
        if(!isDoor(b.id)&&p.withdrawn&&slot<2){
            // Pull-through progresses while the bearing stress exceeds
            // the effective sheet yield. A peak alone is insufficient.
            double overload=max(0.,load/(forceLimit*socket.strength)-1.);
            u.slip+=dt*min(6.,1.16*overload);
            double lever=b.id==Panel::Hood?.186:.238;
            double pry=arm&&p.checkBreak?lever*max(0.,p.angle-p.limit):0.;
            opening=(u.slip+pry)/socket.travel;
        }
        if(hinge&&isDoor(b.id)&&p.checkBreak){
            // The upper return rolls over first. The remaining pin can
            // still retain the door and now takes the whole shear load.
            double pry=max(0.,p.angle-1.264)*(slot==0?.152:.121);
            u.slip=max(u.slip,pry);
            opening+=pry/socket.travel;
            // Keep the part of the unrolled edge beyond elastic recovery.
            // A leaf losing its mate cannot return to its original length.
            u.pry=max(u.pry,pry-forceLimit*socket.strength*1.06/hingeK);
        }else if(isDoor(b.id)&&u.pry>0.){
            opening+=u.pry/socket.travel;
            u.slip=max(u.slip,norm(pin.error)+u.pry);
        }
        // A short impulse can yield the hole without pulling it through.
        // Require travel or a sustained excessive bearing load.
        double strain=p.withdrawn&&!isDoor(b.id)?norm(pin.error)/socket.travel:opening;
        if(opening>forceLimit||(load>socket.strength*forceLimit*1.35&&strain>.38)){
            snap(state,b.id,slot);
            if(lightUnit(b.id)&&!p.pinned){
                auto& at=f.mounts[mountGroup(b.id)].disconnected;
                if(!at)at=state.clock;
            }
        }
        if(isDoor(b.id)||b.id==Panel::Hood){
            auto& bolt=f.closures[(int(b.id)-1)*3+slot];
            bolt.peak=max(bolt.peak,float(load));
            bolt.reach=max(bolt.reach,float(u.slip));
        }
    }
}
} // namespace

void step(Car& car,double dt,Outline mode){
    auto& f=car.state.shell.impactFrame;
    Carrier chassis(car);
    auto active=[&](auto function){
        for(uint32_t bits=f.moving;bits;bits&=bits-1){
            auto id=Panel(std::countr_zero(bits));
            Body b(id,f);
            function(b);
        }
    };
    bool awake=false,near=false,allGuided=true;
    V center=chassis.frame*V{1.38,0.,.68};
    active([&](Body& b){
        auto& p=b.m;
        p.load=0.;
        for(auto& u:p.pins)u.force=0.;
        bool close=norm2(p.pose.p-center)<sq(p.radius+2.74);
        if(p.settled&&(car.state.shuttles.supports(p.pose.p,p.radius,car.state.clock)||
                       car.state.drums.supports(p.pose.p,p.radius)))p.settled=p.supported=0.;
        if(!p.settled)fly(b,chassis,dt);
        bool aperture=guided(b,f);
        awake|=!p.settled;near|=close&&!aperture;allGuided&=aperture;
    });
    if(!awake&&!near){
        bool loose=false;
        for(auto& w:car.state.wheels)loose|=w.detached;
        if(!loose)return;
    }
    thread_local Proximity grid;
    bool check=!allGuided&&(f.moving&(f.moving-1))!=0;
    if(check||near)grid.build(chassis,near,check);else grid.car=false;
    active([&](Body& b){contacts(b,chassis,grid,check,dt,mode);});
    active([&](Body& b){if(b.m.pinned)constrain(b,chassis,dt);});
    if(auto& lid=f.parts[int(Panel::Deck)];lid.free){
        // The flexible feed enters beside the left hinge. Lamps may
        // still be bolted to a loose deck when its feed pulls apart.
        auto& root=frameDef().parts[int(Panel::Deck)].sockets[0];
        V base=worldPatch(f,root.support,chassis.frame)+chassis.frame.r*lid.pins[0].anchor;
        if(norm2(lid.pose*lid.pins[0].part-base)>sq(.166)){
            for(auto light:{Panel::LeftTail,Panel::RightTail}){
                auto& cable=f.mounts[mountGroup(light)];
                if(!cable.disconnected)cable.disconnected=car.state.clock;
            }
        }
    }
    for(int i=1;i<=6;i++)if(auto& p=f.parts[i];p.withdrawn&&p.closing&&p.angle<.006&&
        !p.failed&&p.moving&&p.handle>0.)latch(car,Panel(i));
}
} // namespace pg::parts
