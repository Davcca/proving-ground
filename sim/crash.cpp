#include "contactworker.hpp"
#include "crash.hpp"
#include "lanefloor.hpp"
#include "valley.hpp"
#include "arch.hpp"
#include "marker_rigid.hpp"
#include "flat150.hpp"
#include <optional>
#include <bit>
#include <cstdint>
#include <cstring>
namespace pg {
namespace {
using D=Zone;
// Every patch participates in the wake pass. Keep the extra contact
// fields separate so a sleeping patch needs no response storage access.
struct alignas(64) ModePoint {
    V position,shift,velocity,force;
    V tyre;
};
struct ModeResponse {
    V flexRate;
    double loss,advance;
    bool cracked,candidate;
};
// For small local loads, visit the links incident to the moving ring.
// Even an inactive member can retain elastic energy. Accumulate it
// in the original order, skipping only groups of exact positive zeros.
struct LinkPass {
    std::array<uint64_t,(memberLimit+63)/64> words;
    bool sparse;
    LinkPass(const FrameDef& d,const bool* moving,size_t active):sparse(active<64){
        if(!sparse)return;
        words.fill(0);
        for(size_t i=0;i<d.patch.size();i++)if(moving[i])
            for(int k:d.adjacency[i])words[k/64]|=uint64_t(1)<<(k%64);
    }
    size_t skip(const ImpactFrame& f,size_t begin,size_t count,double& spring)const{
        size_t word=begin/64;
        uint64_t bits=words[word]>>(begin%64);
        size_t end=count;
        if(bits)end=begin+std::countr_zero(bits);
        else{
            do{++word;}while(word<words.size()&&!words[word]);
            if(word<words.size())end=word*64+std::countr_zero(words[word]);
        }
        while(begin+8<=end){
            const auto* energy=f.strainEnergy.data()+begin;
            uint64_t z[4];
            std::memcpy(z,energy,sizeof(z));
            if(z[0]|z[1]|z[2]|z[3])for(int j=0;j<8;++j)spring+=energy[j];
            begin+=8;
        }
        for(;begin<end;begin++)spring+=f.strainEnergy[begin];
        return end;
    }
};
// The wake pass only needs a centre, a radius and the adjacent point
// indices. Avoid walking the full material and link tables to retrieve
// them for each narrow phase, especially when both roof rails touch.
struct WakeMap {
    struct Row {
        V center;
        double radius;
        uint16_t begin,end;
        bool casing,hood;
    };
    std::vector<uint16_t> adjacent;
    std::vector<Row> rows;
    explicit WakeMap(const FrameDef& d){
        static_assert(memberLimit*2<65536&&pointLimit<65536);
        rows.reserve(d.patch.size());adjacent.reserve(2*d.links.size());
        for(size_t i=0;i<d.patch.size();i++){
            auto& g=d.patch[i];
            uint16_t begin=uint16_t(adjacent.size());
            for(int k:d.adjacency[i]){
                auto& b=d.links[k];adjacent.push_back(uint16_t(b.a==int(i)?b.b:b.a));
            }
            bool casing=(g.at.x>3.134||g.at.x<-.259)&&abs(g.at.y)>.48&&g.at.z<.738;
            rows.push_back({g.center,g.radius,begin,uint16_t(adjacent.size()),casing,g.zone==D::Hood});
        }
    }
};
// Neighbour list for internal interference. Two surfaces can together
// close by twice the rebuild distance. A stale list is discarded even
// on a rewind or after a panel changes ownership. Pair ordering follows
// the original interfaces, so the timing of a rebuild cannot change the
// accumulation of impulses.
struct InternalPairs {
    static constexpr double drift=.009;
    struct Pair {int i,j;const LayerContact* properties;double limit;};
    struct Point {int i;double r;V offset;};
    std::vector<Point> first;
    std::vector<int> watch;
    std::vector<Pair> pairs;
    std::array<V,pointLimit> position{};
    std::array<uint8_t,pointLimit> shed{};
    bool cold=true;
    explicit InternalPairs(const FrameDef& d){
        std::array<bool,pointLimit> needed{};
        for(const auto& h:d.interfaces){
            for(int i:h.first){
                needed[i]=true;
                auto& g=d.patch[i];
                // The broad contact radii tile the exterior. Keep only
                // the outer layer of a sheet against an inner casting.
                double r=isSkin(g.zone)?min(g.radius,max(.006,.003*section(g.zone).gauge)):g.radius;
                first.push_back({i,r,g.normal*(g.radius-r)});
            }
            for(int j:h.second)needed[j]=true;
        }
        for(int i=0;i<int(d.patch.size());++i)if(needed[i])watch.push_back(i);
        pairs.reserve(256);
    }
    static V at(int i,const FrameDef& d,const ImpactFrame& f,const ModePoint* nodes){
        V p=nodes[i].position;
        if(d.patch[i].zone==D::Hood)p.z+=HoodPoint(d.patch[i].at).position(f);
        return p;
    }
    void update(const FrameDef& d,const ImpactFrame& f,const ModePoint* nodes){
        if(!cold){
            bool valid=true;
            for(int i:watch){
                if(shed[i]!=f.shed[i]||(!shed[i]&&norm2(at(i,d,f,nodes)-position[i])>sq(drift))){
                    valid=false;break;
                }
            }
            if(valid)return;
        }
        cold=false;
        pairs.clear();
        for(int i:watch){
            shed[i]=f.shed[i];
            if(!shed[i])position[i]=at(i,d,f,nodes);
        }
        size_t k=0;
        for(auto& h:d.interfaces){
            V lo{100.,100.,100.},hi=-lo;
            for(int j:h.second)if(!shed[j]){
                auto p=position[j];double r=d.patch[j].radius;
                for(int q=0;q<3;q++){lo[q]=min(lo[q],p[q]-r);hi[q]=max(hi[q],p[q]+r);}
            }
            for(int i:h.first){
                auto& a=first[k++];
                if(shed[i])continue;
                double reach=a.r+2*drift+.00001;
                auto& g=d.patch[i];
                V p=position[i]+a.offset;
                if(p.x<lo.x-reach||p.x>hi.x+reach||p.z<lo.z-reach||p.z>hi.z+reach||p.y<lo.y-reach||p.y>hi.y+reach)continue;
                for(int j:h.second){
                    auto& b=d.patch[j];
                    if(shed[j]||norm2(p-position[j])>sq(reach+b.radius))continue;
                    // Bolted parts have no preload at their rest spacing.
                    double limit=min(a.r+b.radius,norm(g.center+a.offset-b.center)-.004);
                    if(limit>.001&&norm2(p-position[j])<=sq(limit+2*drift+.00001))
                        pairs.push_back({int(k-1),j,&h,limit});
                }
            }
        }
    }
};
// Equal and opposite reactions stay internal to the car.
void selfContact(const FrameDef& def,ImpactFrame& f,ModePoint* nodes,bool* moving,Bonnet& hood,
                 double dt,double& energy,double& losses){
    if(f.peakDisplacement<.002)return;
    thread_local InternalPairs cache(def);
    cache.update(def,f,nodes);
    for(auto& pair:cache.pairs){
        auto& surface=cache.first[pair.i];
        int i=surface.i,j=pair.j;
        auto& h=*pair.properties;
        auto& g=def.patch[i];auto& u=nodes[i];
        auto& b=def.patch[j];auto& v=nodes[j];
        V skinOffset=surface.offset;
        V offset=cache.at(i,def,f,nodes)+skinOffset-v.position;
        double d2=norm2(offset),limit=pair.limit;
        if(d2>=sq(limit))continue;
        double length=sqrt(d2),depth=limit-length;
        V normal=length>.00001?offset/length:unit(g.center+skinOffset-b.center);
        double excess=max(0.,depth-.016);
        double load=h.elastic*depth+h.hardening*excess;
        energy+=.5*(h.elastic*sq(depth)+h.hardening*sq(excess));
        V speed=u.velocity-v.velocity;
        if(g.zone==D::Hood)speed.z+=HoodPoint(g.at).speed(f);
        double vn=dot(speed,normal),mass=g.mass*b.mass/(g.mass+b.mass);
        double c=min(.23*mass/dt,.61*sqrt(mass*h.elastic));
        double damp=max(-load,-vn*c);
        double force=load+damp;
        V shear=speed-normal*vn;
        double drag=min(.13*mass/dt,h.friction*force/sqrt(norm2(shear)+.036));
        V reaction=normal*force-shear*drag;
        if(g.zone==D::Hood)hood.add(f,g.at,reaction.z);
        u.force+=reaction;v.force-=reaction;
        moving[i]=moving[j]=true;
        double slip=drag*norm2(shear)*dt;
        losses+=slip-damp*vn*dt;
        f.internalSlip+=slip;
        f.internalImpulse+=force*dt;
        f.overlap=max(f.overlap,depth);
        f.bearing[i].add(j,force,dt);f.bearing[j].add(i,force,dt);
    }
}
// The wheel moves in world space after separation. Every contact is
// evaluated against a deforming patch, not an immovable collision hull.
// The force at the common contact point acts on the free wheel, on the
// rigid-body momentum, on the patch and on its flexible carrier.
void wheelhouse(Car& car,Corner& w,ModePoint* nodes,bool* moving,BodyLoad& body,
                Coordinates& load,double dt){
    auto& a=car.state;
    auto& f=a.shell.impactFrame;
    auto& d=frameDef();
    M r=a.body.r;
    V origin=car.sprung.center;
    V hub=r.inv(w.freePos-a.body.p)+origin;
    if(hub.x<spec::tail-.57||hub.x>spec::nose+.57||abs(hub.y)>1.65||hub.z<-.56||hub.z>2.05)return;
    V axis=r.inv(w.freeAxis),spin=r.inv(w.tumble)+axis*w.omega-a.w;
    V strain=r.inv(w.form.strain(ortho(w.freeFront,w.freeAxis)*ry(w.phase)));
    double squeeze=norm(strain);
    V flat=squeeze>0.?strain/squeeze:V{};
    V velocity=r.inv(w.freeVel-a.v)-cross(a.w,hub-origin);
    V impulse{},angular{};
    auto& tally=w.transfer;
    for(size_t i=0;i<d.patch.size();++i){
        auto& m=nodes[i];auto& g=d.patch[i];
        if(f.shed[i]||glazing(g.zone)||norm2(hub-m.position)>.30)continue;
        V offset=hub-m.position-d.shape[i].sum(f.flex.x);
        double radius=min(g.radius,.061);
        if(isSkin(g.zone)&&norm2(g.normal)>.9){
            radius=min(radius,max(.009,section(g.zone).gauge*.005));
            offset-=g.normal*(g.radius-radius);
        }
        if(norm2(offset)>sq(w.rad+radius+.032))continue;
        V before=offset;
        double pressed=-dot(offset,flat)-WheelForm::root;
        if(pressed>0.)offset-=flat*(pressed*squeeze/(1.-squeeze));
        V radial=reject(offset,axis);
        double x=norm(radial)-(w.rad-.026),y=abs(dot(offset,axis))-(.5*spec::section-.026);
        if(max(x,y)>radius+.026)continue;
        V along=unit(radial,r.inv(w.freeFront)),out=dot(offset,axis)>0?axis:-axis;
        V edge=along*max(0.,x)+out*max(0.,y);
        double depth=radius+.026-norm(edge)-min(0.,max(x,y));
        if(depth<=0.)continue;
        V n=unit(edge,x>y?along:out);
        if(pressed>0.){
            V gradient=n+flat*(dot(n,flat)*squeeze/(1.-squeeze));
            double scale=norm(gradient);
            n=gradient/scale;depth=radius+(depth-radius)/scale;
        }
        V lever=-before+n*(radius-.5*depth);
        V v=velocity+cross(spin,lever)-m.velocity-d.shape[i].sum(f.flex.v);
        double vn=dot(v,n);
        // The soft tread compresses before the wheel transmits significant
        // force. The face of the rim is much closer to the outboard skin.
        double side=abs(dot(axis,n));
        double travel=mix(.080,.017,side*side);
        double metal=max(0.,depth-travel);
        double area=clamp(sq(radius/.048),.17,1.58)*(isSkin(g.zone)?.38:1.);
        double k=area*(28200.+(metal>0?279000.:0.));
        double elastic=area*(28200.*depth+279000.*metal);
        double mass=g.mass*spec::wheelMass/(g.mass+spec::wheelMass);
        double damping=min(.31*mass/dt,1.04*sqrt(k*mass));
        double force=max(0.,(elastic-(damping+k*dt)*vn)/(1.+(damping+k*dt)*dt/mass));
        if(force==0.)continue;
        V slip=v-vn*n;
        double drag=min(.16*mass/dt,.33*force/sqrt(norm2(slip)+.49));
        V reaction=n*force-slip*drag;
        V j=reaction*dt;
        impulse+=j;angular+=cross(lever,j);
        body.add(-reaction,hub+lever-origin);
        m.force-=reaction;m.tyre-=reaction;
        d.shape[i].add(load,-reaction);
        moving[i]=true;
        int group=isSkin(g.zone)?0:g.zone==D::WheelHouse?1:
            (g.zone==D::APost||g.zone==D::Sill||g.zone==D::RockerLip||g.zone==D::LowerRocker)?2:
            (g.zone==D::ToeBoard||g.zone==D::FloorBeam||g.zone==D::Enclosure)?3:4;
        tally.zones[group]+=force*dt;tally.contact+=force;tally.underLoad++;
        tally.firstMoment+=(hub+lever)*(force*dt);
        if(depth>tally.farthest){tally.farthest=depth;tally.nearest=int(i);}
        tally.loss+=dt*(norm2(slip)*drag+max(0.,-(force-elastic)*vn));
    }
    tally.impulse+=tally.contact*dt;tally.peak=max(tally.peak,tally.contact);
    tally.vector+=r*impulse;
    V dv=r*impulse/spec::wheelMass;
    double dw=dot(angular,axis)/spec::wheelI;
    V turn=r*reject(angular,axis)/spec::wheelIt;
    tally.work+=dot(r*impulse,w.freeVel+dv*.5)+dot(r*angular,w.tumble+turn*.5+w.freeAxis*(w.omega+.5*dw));
    w.freeVel+=dv;
    w.omega+=dw;
    w.tumble+=turn;
}
// A soft ball pushed past the bumper can reach a tire while the
// bumper is still loading it. Resolve the common point with the spinning
// casing. Do not bounce it a second time off an undeformed rigid wheel.
void looseTires(Car& car,std::array<HubLoad,4>& hubs,MarkerLoad& prop,double dt){
    auto& a=car.state;
    auto& s=a.shell;
    auto& R=a.body.r;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        auto& h=hubs[i];
        V hub=w.detached?w.freePos:a.body.p+R*h.r;
        auto& m=prop.m;
        double reach=m.ball()?m.radius():std::hypot(m.radius(),max(m.balance(),m.height()-m.balance()));
        if(norm2(hub-prop.pos)>sq(reach+w.rad+.13))continue;
        M basis=w.detached?ortho(w.freeFront,w.freeAxis):R*rz(w.angle)*rx(-side(i)*w.camber);
        V axle=basis.b;
        V n{},at{};
        double depth=0.;
        prop.samples([&](MarkerBall b){
            auto hit=markerTire(b.p-hub,axle,w.rad);
            if(b.radius-hit.gap>depth){
                n=hit.normal;depth=b.radius-hit.gap;
                at=b.p-n*hit.gap;
            }
        });
        if(depth<=0.)continue;
        double crosswise=dot(n,axle);
        double take=.0877*sqrt(max(0.,1.-sq(crosswise)))+.014*abs(crosswise);
        // Two compliances in series, with the rim entering at the
        // same travel as it does against trackside hardware.
        double object=m.ball()?158000.:m.type==MarkerType::Pin?310000.:375000.;
        double blend=object/(255000.+object),tire=blend*depth;
        if(tire>take){
            double folded=object/(255000.+object+2.87e6);
            tire=take+folded*(depth-take/blend);blend=folded;
        }
        V point=at-n*tire,arm=point-hub;
        V spin=(w.detached?w.tumble:R*(a.w+Z*w.steerV))+axle*w.omega;
        V wheel=(w.detached?w.freeVel:R*h.vel)+cross(spin,arm);
        V velocity=prop.vel(point)-wheel;
        double vn=dot(velocity,n);
        double inv=prop.response(point,n)+1./spec::wheelMass;
        double force=rimContact(tire,vn*blend,dt,inv*blend,crosswise);
        if(force<=0.)continue;
        V shear=reject(velocity,n);
        V reaction=n*force-shear*(.39*force/sqrt(norm2(shear)+.35));
        V impulse=reaction*dt,torque=cross(arm,-impulse);
        double old=prop.work;
        prop.pressed(point,impulse,-n,depth-tire,force*dt,-vn,R.inv(point-a.body.p).y);
        prop.rimWork+=prop.work-old;prop.rimImpulse+=force*dt;
        w.form.press(basis*ry(w.phase),-n,at-hub,tire,force);
        w.transfer.external+=force*dt;
        if(w.detached){
            w.freeVel-=impulse/spec::wheelMass;
            w.omega+=dot(torque,axle)/spec::wheelI;
            w.tumble+=reject(torque,axle)/spec::wheelIt;
            continue;
        }
        prop.rimInput+=dot(impulse,a.v+R*cross(a.w,R.inv(point-a.body.p)));
        V load=R.inv(-reaction);
        h.force+=load;h.obstacle+=load;h.closing=max(h.closing,-vn);
        h.moment+=R.inv(torque)/dt;
        h.spinTorque+=dot(torque,axle)/dt;
        s.contact+=force;s.impulse+=force*dt;
        s.externalImpulse-=impulse;s.externalMoment-=cross(point,impulse);
        s.impact=max(s.impact,force);
    }
}
// Static terrain lookup for the nearby quarter-metre cells. Indexing the
// cache does not depend on frame order or what road another car is on.
struct FloorMap{
    static constexpr int width=40;
    struct Cell {const Site::Relief* mesh=nullptr;float limit=1.e6f;};
    Cell entries[width][width];
    int west=-100000,south=-100000;
    // cellTop is valid only for a sub-cell reach within this cache.
    // The full analytic ceiling remains available for longer sweeps.
    double ceiling=0.,cellTop=1.e6;
    bool level=false;
    // The full cache must allow for badly displaced panels. A roadside
    // outcrop in that region can be higher than the entire car. For the
    // stationary points use the closer 23 by 23 cells around this step's
    // position. The caller verifies the arm and its swept reach first.
    static constexpr int halfSpan=11;
    static constexpr double innerRadius=halfSpan*Site::Relief::cell;
    double nearTop(V p)const{
        int u=int(std::floor(4.*p.x))-west,v=int(std::floor(4.*p.y))-south;
        float z=0.;
        for(int j=v-halfSpan;j<=v+halfSpan;++j)for(int i=u-halfSpan;i<=u+halfSpan;++i)
            z=max(z,entries[j][i].limit);
        return z;
    }
    const Site* terrain=nullptr;
    // Cache one replacement tile set per simulation thread. Both cars
    // may share a cell during an input replay. The height is part of the key.
    std::optional<Site::Relief> insert;
    double height=curbStock,baked=-1.;
    const Site::Relief& mesh(const Site::Relief& standard)const{
        if(height!=curbStock&&insert&&standard.contains({1124.,390.}))return *insert;
        return standard;
    }
    builder::Track track{};
    std::shared_ptr<const Site::Relief> lane;
    bool exhaustive=false;
    void bind(V p,const Site& course,const Road& road,bool slow){
        int x=int(std::floor(p.x)),y=int(std::floor(p.y));
        double h=adjustable(road)&&abs(x-1125)<12&&abs(y-390)<11?leftCurb(road):curbStock;
        if((x-5)*4==west&&(y-5)*4==south&&terrain==&course&&height==h&&exhaustive==slow&&
           road.track.enabled==track.enabled&&(!track.enabled||track==road.track))return;
        if(track.enabled!=road.track.enabled||(track.enabled&&track!=road.track)){
            track=road.track;lane=builder::floorMesh(track);
        }
        exhaustive=slow;
        height=h;
        if(h!=curbStock&&baked!=h){
            for(auto& d:course.features)if(d.type==Feature::Curb&&d.y==390.){
                insert.emplace(course,d,&road);baked=h;break;
            }
        }
        terrain=&course;
        west=(x-5)*4;south=(y-5)*4;
        // Bound both the analytic height and all relief cells in reach
        // of a patch within 4 m of the mass centre. Allow for the
        // fractional centre, the terrain stencil and sloped normals.
        ceiling=beyond(p)?1.e6:.161+max(0.,height-curbStock);
        // Flat lane sections can carry solid objects. The road is still
        // sampled as terrain for the wheel model and for deciding when to
        // wake the shell. Only replace its height/normal queries in a tile
        // wholly free of relief, including the edge of the normal stencil.
        level=!exhaustive&&track.enabled&&!lane&&track.near(p,10.)&&
              track.ceiling()==0.&&height==curbStock;
        for(auto& d:course.features){
            double half=.5*d.width;
            if(abs(y-d.y)>half+6.||abs(x-d.x-.5*d.length)>.5*d.length+half*abs(d.diagonal)+6.)continue;
            level=false;
            if(d.type==Feature::Bank)ceiling+=half*abs(d.height);
            else if(d.type==Feature::Grade)ceiling+=d.length*abs(d.height);
            else if(d.type==Feature::Flight)ceiling+=abs(d.height);
            else ceiling+=max(0.,d.height);
        }
        if(lane&&track.near(p,8.))ceiling+=track.ceiling();
        // Keep the point lookup as a reference for the force tests.
        cellTop=1.e6;
        if(exhaustive){
            for(int j=0;j<width;++j)for(int i=0;i<width;++i){
                entries[j][i]={};
                V mid{(west+i+.5)*.25,(south+j+.5)*.25};
                if(lane&&lane->contains(mid)){
                    int xi=int((mid.x-lane->x)*4),yi=int((mid.y-lane->y)*4);
                    entries[j][i]={lane.get(),lane->tiles[yi*lane->nx+xi].ceiling};
                    continue;
                }
                for(auto& src:course.relief)if(src.contains(mid)){
                    auto& d=mesh(src);
                    int xi=int((mid.x-d.x)*4),yi=int((mid.y-d.y)*4);
                    entries[j][i]={&d,d.tiles[yi*d.nx+xi].ceiling};
                    break;
                }
            }
            return;
        }
        // Outside the test apron the road and shoulders share one smooth
        // height field. Bound normal projection over each quarter-metre
        // square instead of treating the whole mountain as a solid box.
        alpine::Pass::Slopes slopes;
        if(passOpen(road.layout)&&y>1211&&alpine::pass().slopeBox(x,y,6.,slopes,hasTrail(road.layout))){
            auto& mountain=alpine::pass();
            V slope=slopes.limits();
            double rate=norm(slope);
            // The true contact point can move by up to one cell from its
            // resting sample. The central difference stencil has half
            // width no larger than .25*.65. The normal divides the
            // vertical distance by no more than sqrt(1+|gradient|^2).
            double extra=.125*(slope.x+slope.y)+.25*(rate+sqrt(1.+sq(rate))-1.)+.00015;
            cellTop=-1.e6;
            for(int j=0;j<width;++j)for(int i=0;i<width;++i){
                double limit=mountain.ground((west+i+.5)*.25,(south+j+.5)*.25,hasTrail(road.layout))+extra;
                entries[j][i]={nullptr,float(limit)};
                cellTop=max(cellTop,limit);
            }
            return;
        }
        // All relief origins and bin edges share the quarter-metre
        // grid. Rasterize each mesh once, in the same first-hit order as
        // the point lookup. A one-cell border belongs to the analytic road.
        if(level){
            cellTop=0.;
            for(auto& row:entries)for(auto& cell:row)cell={nullptr,0.f};
            return;
        }
        for(auto& row:entries)for(auto& cell:row)cell={nullptr,.161f};
        auto raster=[&](const Site::Relief& src){
            int x0=int(src.x*4)-west,y0=int(src.y*4)-south;
            int left=max(0,x0+1),right=min(width,x0+src.nx-1);
            int begin=max(0,y0+1),end=min(width,y0+src.ny-1);
            if(right<=left||end<=begin)return;
            auto& d=mesh(src);
            for(int j=begin;j<end;j++)for(int i=left;i<right;i++){
                auto& slot=entries[j][i];
                if(!slot.mesh)slot={&d,d.tiles[(j-y0)*d.nx+i-x0].ceiling};
            }
        };
        if(lane)raster(*lane);
        for(auto& src:course.relief)raster(src);
        // Unmeshed cells use the height field. The .161 m allowance
        // includes the .16 m projection guard in Target::hit plus rounding.
        // For reaches below one cell, include the half-cell, possible flex,
        // nearest point reach and one facet diagonal (.125+.25+.25+.045).
        constexpr double reach=.75;
        bool edge=x<=6||y<=6||x>=1994||y>=1194;
        for(auto& d:course.features){
            double half=.5*d.width;
            double extent=half*abs(d.diagonal)+reach;
            if(abs(y-d.y)>half+6.||abs(x-d.x-.5*d.length)>.5*d.length+extent+6.)continue;
            int left=max(0,int(std::floor(4*(d.x-extent)))-west);
            int right=min(width,int(std::ceil(4*(d.x+d.length+extent)))-west);
            int begin=max(0,int(std::floor(4*(d.y-half-reach)))-south);
            int end=min(width,int(std::ceil(4*(d.y+half+reach)))-south);
            for(int j=begin;j<end;j++)for(int i=left;i<right;i++){
                auto& slot=entries[j][i];
                if(slot.mesh)continue;
                double z=d.upperBound((west+i+.5)*.25,(south+j+.5)*.25,reach);
                if(d.type==Feature::Curb)z=max(z,height);
                slot.limit+=float(z);
            }
        }
        if(edge)for(auto& row:entries)for(auto& slot:row)if(!slot.mesh)slot.limit=1.e6f;
        cellTop=0.;
        for(auto& row:entries)for(auto& slot:row)cellTop=max(cellTop,double(slot.limit));
    }
    const Cell* find(V p)const{
        unsigned i=unsigned(int(std::floor(4*p.x))-west),j=unsigned(int(std::floor(4*p.y))-south);
        return i<width&&j<width?&entries[j][i]:nullptr;
    }
};
struct Target {
    Pose local{};
    V size{};
    int id=-1;
    bool round=false,foam=false,floor=false;
    const Road* terrain=nullptr;
    const FloorMap* grid=nullptr;
    int edge=0;
    const arch::Envelope* ribbon=nullptr;
    int plate=-1; // -2 for a fixed pedestal, nonnegative for a moving deck
    const soil::Bed* profile=nullptr;
    const bundles::Stack* rubber=nullptr;
    int slot=-1;
    MarkerLoad* prop=nullptr;
    // Signed distance to the finite target in the coordinates of the sprung
    // mass. Use the same normal and point on both sides of the work balance.
    bool hit(V x,double radius,double margin,SurfaceHit& h,int* layer=nullptr)const{
        V q=local.local(x);
        if(floor&&plate==-1){
            if(ribbon){
                // The pavement and the ribbon share the first tangent.
                // Take the nearest face once at that seam. The road in
                // this part of the site is a level slab at z = 0.
                arch::SurfacePoint point;
                double reach=radius+margin;
                if(!ribbon->outside(x,reach)&&arch::query(q,reach,point)&&point.gap<q.z){
                    h.normal=local.r*point.normal;
                    h.gap=point.gap-radius;
                    return h.gap<margin;
                }
                h.normal=local.r.c;h.gap=q.z-radius;
                return h.gap<margin;
            }
            if(grid){
                auto closest=grid->find(q);
                if(closest&&grid->level&&radius+margin<Site::Relief::cell){
                    if(q.z>radius+margin+1.e-7)return false;
                    // Reproduce the normalization of the analytic stencil.
                    // Even a vertical sample can round just below 1.0.
                    V n=unit({0.,0.,2*max(.025,radius*.65)},Z);
                    h.normal=local.r*n;h.gap=q.z*n.z-radius;
                    return h.gap<margin;
                }
                if(closest&&!closest->mesh&&margin+radius<Site::Relief::cell&&
                   q.z>closest->limit+margin+radius+1.e-7)return false;
                if(closest&&closest->mesh&&margin+radius<.25){
                    auto bed=profile&&closest->mesh==grid->lane.get()?profile:nullptr;
                    double high=bed?soil::maxBerm*soil::quantum:0.;
                    if(q.z>=closest->limit+high+margin+radius)return false;
                    V n=Z;
                    double gap=closest->mesh->distance(q,radius+margin,n,bed)-radius;
                    if(gap>=margin)return false;
                    h.normal=local.r*n;h.gap=gap;
                    return true;
                }
                if((!closest||margin+radius>=.25)&&grid->lane&&grid->lane->contains(q)){
                    V n=Z;
                    double gap=grid->lane->distance(q,radius+margin,n,profile)-radius;
                    if(gap>=margin)return false;
                    h.normal=local.r*n;h.gap=gap;
                    return true;
                }
                if(!closest||margin+radius>=.25)for(auto& detail:grid->terrain->relief)if(detail.contains(q)){
                    V n=Z;
                    double gap=grid->mesh(detail).distance(q,radius+margin,n)-radius;
                    if(gap>=margin)return false;
                    h.normal=local.r*n;h.gap=gap;
                    return true;
                }
            }
            double rise=terrain?elevation(*terrain,q):0.;
            if(q.z-rise>radius+margin+(terrain?.16:0.))return false;
            V n=terrain?roadNormal(*terrain,q,max(.025,radius*.65)):Z;
            h.normal=local.r*n;h.gap=(q.z-rise)*n.z-radius;
            return h.gap<margin;
        }
        if(abs(q.x)>size.x+radius+margin||abs(q.y)>size.y+radius+margin||abs(q.z)>size.z+radius+margin)return false;
        if(prop){
            if(prop->m.ball()){
                h={local.r*unit(q,X),norm(q)-size.x-radius};
            }else{
                double rim=.038*prop->m.scale;
                double radial=norm(q.flat())-size.x+rim,axial=abs(q.z)-size.z+rim;
                V side=unit(q.flat(),X),end=q.z>0.?Z:-Z;
                if(radial>0.&&axial>0.){
                    V delta=side*radial+end*axial;
                    h={local.r*unit(delta),norm(delta)-rim-radius};
                }else h={local.r*(radial>axial?side:end),max(radial,axial)-rim-radius};
            }
            return h.gap<margin;
        }
        if(rubber){
            auto point=rubber->nearest(q,radius+margin);
            if(point.layer<0)return false;
            if(layer)*layer=point.layer;
            h={local.r*point.normal,point.gap-radius};
            return true;
        }
        if(edge){
            h=Flat150::hit(q,edge);
            h.normal=local.r*h.normal;
        }else if(round){
            double d2=norm2(q.flat());
            if(d2>sq(size.x+radius+margin))return false;
            double m=sqrt(d2),a=m-size.x,b=abs(q.z)-size.z;
            V n=m>1e-10?q.flat()/m:X;
            if(a>0&&b>0){
                h.gap=sqrt(sq(a)+sq(b));h.normal=local.r*((n*a+Z*(b*sign(q.z)))/h.gap);
            }else if(a>b){h.normal=local.r*n;h.gap=a;}
            else {h.normal=local.r.c*double(sign(q.z));h.gap=b;}
        }else{
            V r{q.x-clamp(q.x,-size.x,size.x),q.y-clamp(q.y,-size.y,size.y),q.z-clamp(q.z,-size.z,size.z)};
            double d=norm2(r);
            if(d>1e-20){h.gap=sqrt(d);h.normal=local.r*(r/h.gap);}
            else {
                double xgap=abs(q.x)-size.x,ygap=abs(q.y)-size.y,zgap=abs(q.z)-size.z;
                int a=xgap>=ygap?0:1;if(zgap>max(xgap,ygap))a=2;
                V axis{};axis[a]=q[a]<0?-1:1;
                h.normal=local.r*axis;h.gap=max({xgap,ygap,zgap});
            }
        }
        h.gap-=radius;return h.gap<margin;
    }
};
uint8_t level(double x){return uint8_t(sat(x)*255+.5);}
void crack(ImpactFrame& f,int pane,V p,double time,double amount){
    if(amount<=0)return;
    Break& b=f.panes[pane];
    if(!b.time){b.start=Local(p);b.time=float(time);}
    b.intensity=max(b.intensity,float(sat(amount)));
}
// A bonded glazing edge can split in shear or compression even if the
// panel as a whole hardly moves. Measure distortion relative to the rail,
// including elastic body bending. Rigid motion cannot trigger this.
void roofEdges(ImpactFrame& f,const FrameDef& def,double time){
    for(int k:def.roofBonds){
        const auto& b=def.links[k];
        const auto& a=def.patch[b.a];const auto& c=def.patch[b.b];
        V relative=travel(f,b.a)-travel(f,b.b);
        if(norm2(relative)<sq(.00235))continue;
        double closing=abs(norm(a.center-c.center+relative)-b.length);
        if(closing<=.00235)continue;
        V p=a.zone==D::RoofGlass?a.at:c.at;
        crack(f,int(Pane::Roof),p,time,smooth(.00235,.007,closing));
        if(p.x>1.14)crack(f,int(Pane::Front),{1.711,.584*sign(p.y),1.304},
                          time,smooth(.0027,.0078,closing));
    }
}
bool brittle(D z){return glazing(z)||z==D::Lamp||z==D::TailLamp;}
double contactSpring(Zone z,bool cracked,bool foil){
    // Effective finite-patch stiffness. The foil and honeycomb end face
    // yield locally before the bulk axial modes of the cart engage.
    return (isSkin(z)?1.8e6:4.7e6)*(cracked?.31:1.)*(foil?.30:1.);
}
// A translating crush face can outrun the thin lip after a short impulse.
// Advance this free sheet closer to the trapezoidal velocity, reserving
// end-point integration for members with a fast return to their anchors.
// 12 ms is the numerical crossover time. The same coefficient must enter
// the common-face solve, local pressure and position update.
double faceWeight(const PatchDef& g){
    return .5+.5*sat(g.k*sq(.012)/g.mass);
}
// After local indentation the thin facing bottoms against the rigid target
// or the compacted honeycomb. Keep the same continuous force and stored
// energy on either side of the knee. An unbounded soft contact lets a
// loaded member pass through an edge and switch to its opposite normal.
struct Interface {
    double k,hard,knee,c;
    Interface(const PatchDef& g,bool cracked,bool cart,double gap){
        k=contactSpring(g.zone,cracked,cart);
        knee=cart?.033:.022;
        hard=k*(cart?8.:3.);
        c=sqrt(k*g.mass)*(.42+(cart?2.45:1.75)*smooth(.62*knee,1.35*knee,-gap));
    }
    void yieldingObject(const PatchDef& g,const LooseMarker& m,double gap){
        // Estimates per loaded patch. The ball spreads its load as it
        // flattens. Plastic sides dissipate more on the closing stroke.
        bool pin=m.type==MarkerType::Pin;
        double skin=m.ball()?2050.:pin?43000.:16000.;
        k=skin*k/(skin+k);knee=m.ball()?.28:pin?.044:.05;
        hard=k*(m.ball()?7.:5.3);
        double folded=smooth(.94*knee,1.3*knee,-gap);
        double pressure=k*max(0.,-gap)+hard*max(0.,-gap-knee);
        c=sqrt(k*g.mass)*((m.ball()?.012:pin?1.35:3.8)+(m.ball()?.2:1.)*folded)
           +pressure*(m.ball()?0.:pin?.02:.112);
    }
    double load(double depth,double vn,double mobility,double dt,bool floor,double blend)const{
        // depth is the free end-of-step overlap. On a continuous rigid
        // face take the midpoint spring force across the actual stroke.
        // On the ground keep the end-point response as the supporting
        // facet can change within a step. The damper is always implicit.
        const double tau=floor?1.:.5;
        double h=tau*dt;
        mobility*=blend;
        double target=depth+(1.-tau)*dt*vn;
        double impedance=h*k+c;
        double f=(target*k-c*vn)/(1.+mobility*impedance);
        double beyond=target-h*mobility*f-knee;
        if(beyond>0)f+=hard*beyond/(1.+mobility*(impedance+h*hard));
        return max(0.,f);
    }
    double energy(double depth)const{
        return .5*(k*sq(max(0.,depth))+hard*sq(max(0.,depth-knee)));
    }
};
// A stationary energy absorber has one shared translating face. Solve the
// plastic stroke rate against every active patch, using the same implicit
// mass and damping as the final contact pass. The force is monotonically
// decreasing in face speed. Unloading never pulls on the vehicle.
double compressFace(const Target& o,const FrameDef& def,const ModePoint* nodes,const ModeResponse* detailRows,
                    std::span<const uint16_t> pass,const Car& car,V v,double margin,double dt){
    constexpr double limit=1.38;
    double used=car.state.shell.barrierCrush;
    if(used>=limit)return 0.;
    struct Term {double free,slope,hard,hardSlope,opening;};
    thread_local std::vector<Term> rows;
    rows.clear();
    double maximum=0;
    V axis=o.local.r.a;
    for(int id:pass){
        const auto& g=def.patch[id];const auto& m=nodes[id];
        if(!detailRows[id].candidate)continue;
        if(dot(axis,m.position-o.local.p)>-o.size.x+.01)continue;
        SurfaceHit hit;
        if(!o.hit(m.position,g.radius,margin+dt*norm(m.velocity+detailRows[id].flexRate),hit))continue;
        double proj=-dot(axis,hit.normal);
        if(proj<=.001)continue;
        V arm=m.position-car.sprung.center-hit.normal*g.radius;
        double vn=dot(v+cross(car.state.w,arm)+m.velocity+detailRows[id].flexRate,hit.normal);
        double depth=-hit.gap-vn*dt;
        if(depth<=0.)continue;
        Interface face(g,detailRows[id].cracked,false,hit.gap);
        // The soft and packed lines use the same midpoint force as
        // Interface::load, including the dependence on barrier velocity.
        double soft=.5*dt*face.k+face.c,stiff=soft+.5*dt*face.hard;
        double mobility=faceWeight(g)*dt/(g.mass+dt*detailRows[id].loss);
        double scale=proj/(1.+mobility*soft),packed=proj/(1.+mobility*stiff);
        double line=(-hit.gap)*face.k-soft*vn,opening=depth/(dt*proj);
        double hard=line+face.hard*(-hit.gap-0.5*dt*vn-face.knee);
        if(max(line,hard)<=0.)continue;
        maximum=max(maximum,opening);
        rows.push_back({scale*line,scale*proj*soft,packed*hard,packed*proj*stiff,opening});
    }
    if(rows.empty())return 0.;
    auto excess=[&](double speed){
        double u=(used+dt*speed)/limit;
        double load=-(82000.+86000.*u+104000.*sq(sq(u))*sq(u)+2600.*speed);
        for(auto& r:rows)if(speed<r.opening)load+=max({0.,r.free-r.slope*speed,r.hard-r.hardSlope*speed});
        return load;
    };
    if(excess(0.)<=0)return 0.;
    double lo=0.,hi=min(maximum,(limit-used)/dt);
    for(int k=0;k<23;k++){
        double mid=.5*(lo+hi);
        if(excess(mid)>0)lo=mid;else hi=mid;
    }
    return lo;
}
// Limit the visual secondary fragments to one source per physical part.
// Keep the original velocities in world space. A shard released during the
// impact no longer rotates or translates with the vehicle after separation.
void release(Car& car,int slot,Fragment type,V p,V normal,V localMotion={}){
    auto& a=car.state;auto& f=a.shell.impactFrame;auto& e=f.debris[slot];
    if(e.type!=Fragment::None)return;
    V r=p-car.sprung.center;
    e.at=a.body.p+a.body.r*r;
    e.velocity=Local(a.v+a.body.r*(cross(a.w,r)+cap(localMotion,8.)*.61));
    e.outward=Local(a.body.r*unit(normal));
    e.object=f.episodeObject;e.type=type;e.time=a.clock;
    e.severity=float(sat((max(f.episodeSpeed,norm(a.trolley.v-a.v))+.18*norm(localMotion))/22.));
    e.seed=hash32(car.spec.seed^uint32_t(1+slot)*0x82e0af41u);
}
// Remove a ruptured patch from contact and the load path. Keep the final
// in-body sample for inspection. Its stored energy leaves the active
// network once, including any bending left in fasteners. The escaped
// modal kinetic energy is a reported subset of the non-returned work.
void separate(ImpactFrame& f,const FrameDef& def,int i,double& loss,double& fracture){
    if(f.shed[i])return;
    auto& p=f.point[i];
    double escaped=.5*def.patch[i].mass*norm2(p.velocity);
    loss+=escaped;f.escaped+=escaped;fracture+=p.elastic;
    f.shed[i]=1;
    p.tear=255;p.velocity={};p.contact=0;p.elastic=0;
    for(int k:def.adjacency[i]){
        if(f.failure[k]!=255){
            f.failure[k]=255;f.broken++;
            auto& e=def.links[k];
            f.point[e.a==i?e.b:e.a].tear=255;
        }
        fracture+=f.strainEnergy[k];f.strainEnergy[k]=0.f;
    }
}
bool pulledLoose(const PatchDef& d,const Form& m){
    // Severed inner pressings can be pulled away as well as exposed
    // sheet. A torn flange no longer carries an arbitrarily long load
    // path back to a stationary panel at the other side of the car.
    if(d.zone==D::EndPanel||d.zone==D::TrunkFloor||d.zone==D::Cooling||d.zone==D::RearShelf){
        V v=m.displacement;
        if(!m.tear)return false;
        return (d.at.x>0?v.x:-v.x)>.438||abs(v.y)>.614||abs(v.z)>.575||norm2(v)>sq(1.07);
    }
    if(d.zone==D::Mirror||!isSkin(d.zone))return false;
    V u=m.displacement;
    // A closure compressed inwards has room to fold into the void behind
    // it. Pulling it sideways or back out places its attachments in tension.
    bool flank=d.at.x>-.28&&d.at.x<2.48;
    double end=d.at.x>1.?1.:-1.;
    double x=u.x*end;
    double y=u.y*sign(d.at.y);
    double pull=max({flank?abs(x):x,y,abs(u.z)*.81});
    if(pull<.23&&norm2(u)<sq(.87))return false;
    double base=glazing(d.zone)?.279:d.zone==D::Nose||d.zone==D::Apron?.343:.374;
    double remaining=m.tear>.5?1.:1.55;
    double available=flank?.77:1.04;
    return pull>base*remaining||norm2(u)>sq(available*(m.tear?1.:1.24));
}
void damageComponent(Car& car,int i,const PatchDef& d,const Form& m,V u,double advance){
    auto& a=car.state;auto& s=a.shell;auto& f=s.impactFrame;
    double crush=norm(u),set=norm(m.permanent);
    auto z=d.zone;V p=d.at;
    int hand=p.y<0;
    auto emit=[&](int slot,Fragment kind){
        release(car,slot,kind,p+u,d.normal,m.velocity);
    };
    if(glazing(z)){
        double amount=smooth(.008,.066,crush);
        if(m.tear>0)amount=max(amount,.72);
        crack(f,paneIndex(z,p),p,a.clock,amount);
        // A common upper glass bond transmits distortion from the forward
        // corners of the canopy to the header of the windscreen.
        if(z==D::RoofGlass&&p.x>1.26&&abs(p.y)>.49&&crush>.012)
            crack(f,int(Pane::Front),{1.712,.584*sign(p.y),1.305},a.clock,smooth(.012,.029,crush));
    }else if(z==D::BeltRail&&crush>.012){
        // A frameless pane can also be loaded through its lower mounting
        // channel as the waist rail folds below the incoming barrier.
        bool rear=p.x<1.135;
        double strain=smooth(rear?.027:.012,rear?.064:.031,abs(u.y));
        if(strain>0)crack(f,int(rear?Pane::LeftRear:Pane::Left)+int(p.y<0),
            {p.x,.804*sign(p.y),p.z+.069},a.clock,strain);
    }else if(z==D::Nose&&abs(p.y)<.548&&p.z<.351){
        if(set>.152&&m.pressure>0)emit(17+hand,Fragment::Vent);
    }else if(z==D::Mirror){
        auto& mirror=f.mirrors[p.y<0];
        mirror=max(mirror,smooth(.02,.136,set));
        if(mirror>.66)emit(15+hand,Fragment::Mirror);
    }else if(z==D::RoofRail||z==D::APost||z==D::BPost){
        if(p.z>1.0&&crush>.008){
            crack(f,int(Pane::Roof),{clamp(p.x,.81,1.61),.589*sign(p.y),1.346},a.clock,smooth(.008,.028,crush));
            if(p.x>1.14)crack(f,int(Pane::Front),{1.711,.584*sign(p.y),1.304},a.clock,smooth(.008,.021,crush));
        }
    }
    if((z==D::Wing||z==D::FrontDoor||z==D::Quarter||z==D::BackDoor)&&set>.104&&m.pressure>121)
        emit(19+hand,Fragment::Paint);
    if(z==D::Enclosure)s.pack=max(s.pack,smooth(.019,.103,set));
    if(d.mount>=0&&advance>0){
        auto& link=a.wheels[d.mount].damage;
        link.mount=cap(link.mount+unit(u)*advance*.212,.138);
        link.arm=max(link.arm,smooth(.014,.11,norm(link.mount)));
    }
    if(crush>f.peakDisplacement){f.peakDisplacement=crush;f.peakIndex=i;}
    if(set>f.stroke){f.stroke=set;f.deepest=i;}
}
// Collapse of a mounting point is a relative measurement. Translating an
// intact lens assembly, or yawing the whole vehicle, cannot break a lug.
// A released return or lamp has an unresolved damped rotation about the
// remaining fixings and loom. The resolved links above carry its forces.
void attachments(Car& car,const FrameDef& def){
    auto& a=car.state;auto& f=a.shell.impactFrame;
    for(int i=0;i<mountCount;i++){
        auto& assembly=def.assemblies[i];
        if(f.shed[assembly.pickup[1]]==ImpactFrame::independent)continue;
        auto& m=f.mounts[i];
        bool front=i%4<2,lamp=i<4;
        int side=i&1;
        double pressure=0,dislocation=0,slip=0,damage=0;
        V p[3];
        int worst=0;
        for(int j=0;j<3;j++){
            int k=assembly.link[j],n=assembly.pickup[j];
            const auto& b=def.links[k];
            const auto& u=f.point[n];
            p[j]=travel(f,n);
            if(f.failure[k]==255&&!(m.mask&(1u<<j))){
                m.mask|=1u<<j;
                m.brokenAt[j]=a.clock;
            }
            double loss=f.failure[k]/255.;
            damage+=loss*(j==2?.54:j==1?.28:.18);
            double load=sqrt(2.*f.strainEnergy[k]*b.k*(1.-loss));
            m.peakLoad=max(m.peakLoad,load);
            m.peakElastic[j]=max(m.peakElastic[j],load);
            double movement=norm(V(f.point[b.a].displacement)-V(f.point[b.b].displacement));
            m.peakSlip[j]=max(m.peakSlip[j],movement);
            if(movement>slip){slip=movement;worst=j;}
            pressure=max(pressure,double(u.peakLoad));
        }
        m.loss=float(sat(damage));
        if(m.mask&&!m.opened)m.opened=a.clock;
        for(int j=0;j<3;j++){
            int h=(j+1)%3;
            V r=def.patch[assembly.pickup[j]].at-def.patch[assembly.pickup[h]].at;
            double length=assembly.chord[j];
            m.distortion=max(m.distortion,abs(norm(r+p[j]-p[h])-length)/length);
            dislocation=max(dislocation,norm(p[j]-p[h]));
        }
        int id=assembly.pickup[worst];
        auto& g=def.patch[id];auto& u=f.point[id];
        if(lamp){
            double& crack=front?f.lamps[side]:f.tailLamps[side];
            double strain=smooth(.018,.165,m.distortion);
            double puncture=smooth(1720.,7100.,pressure);
            crack=max(crack,sat(max(strain,.78*puncture)+.31*damage));
            // A lower lug can let go without opening the circuit. A
            // severed harness or a crushed light board cuts this side only.
            if(!m.disconnected&&((m.mask==7&&slip>.075)||(m.mask&&dislocation>.171)||pressure>11200.))
                m.disconnected=a.clock;
            if(crack>.37)release(car,(front?7:13)+side,front?Fragment::Headlight:Fragment::TailLight,
                                 g.at+p[worst],g.normal,u.velocity);
        }else if(m.mask&6){
            release(car,(front?9:11)+side,Fragment::Fastener,g.at+p[worst],g.normal,u.velocity);
        }
        if(!m.opened)continue;
        // The chord loss across the return folds up the skin. Conserve its
        // peak fold but allow the tip to oscillate and settle on the tether.
        double activation=smooth(.013,lamp?.171:.248,dislocation);
        double aperture=smooth(.016,.14,slip);
        double set=damage*(.07*aperture+.93*activation);
        m.bend=max(m.bend,(lamp?.407:.852)*set);
        m.equilibrium=m.bend*.83+(lamp?.07:.15)*set;
    }
}
void inflate(State& a,int flags){
    auto& f=a.shell.impactFrame;
    if((flags&~f.airbags)==0)return;
    if(!f.airbags)f.deployment=a.clock;
    if((flags&BothCurtains)&&!f.curtainsAt)f.curtainsAt=a.clock;
    if((flags&SeatBags)&&!f.seatsAt)f.seatsAt=a.clock;
    if((flags&DriverBag)&&!f.frontAt)f.frontAt=a.clock;
    f.airbags|=flags;
}
void deploy(Car& car){
    auto& a=car.state;auto& f=a.shell.impactFrame;
    if(!f.hit())return;
    // Use the short pulse during this strike. A long push on the wall
    // or work left over from an older impact can't trigger these events.
    // Thresholds are gameplay estimates.
    if(f.load>64000.){
        // The door has a much shorter available stroke than the nose.
        // Stage the visual effect from local normal work and impulse
        // without waiting for the whole body to change speed.
        auto [p,w,lateral]=f.frontPulse;
        auto [q,u,side]=f.sidePulse;
        bool frontal=p>955.&&w>8900.&&w>4.65*p;
        bool flank=q>286.&&u>2030.&&u>3.85*q&&abs(side)>.42*q;
        bool offset=frontal&&abs(lateral)>.297*p&&w>8.*p&&!f.frontAt;
        if(flank||offset)inflate(a,SeatBags|BothCurtains);
        if(frontal)inflate(a,DriverBag|(car.spec.load.passenger?PassengerBag:0));
    }
}
}
void rollover(State& a){
    // Side roll, not a launch over a crest. This can precede first
    // shell contact so it is evaluated in the chassis integrator.
    if(abs(a.body.r.b.z)>.78&&(abs(a.w.x)>1.35||a.body.r.c.z<.16))inflate(a,BothCurtains);
}
V hoodFold(const ImpactFrame& f,V p,V raw){
    raw.z+=HoodPoint(p).position(f);
    return raw;
}
void configureUnits(ImpactFrame& f,const Load& load){
    if(!load.rearDriveOnly())return;
    const auto& d=frameDef();
    for(size_t i=d.outer;i<d.patch.size();i++)
        if(d.patch[i].zone==Zone::FrontDrive)f.shed[i]=ImpactFrame::absent;
    for(size_t i=0;i<d.supports.size();++i)
        if(f.shed[d.supports[i].a]||f.shed[d.supports[i].b])f.separation[i]=255;
}
namespace {
V centreJoint(int i){
    return {front(i)?spec::base:.038,.302*side(i),front(i)?.324:.331};
}
}
V innerJoint(const ImpactFrame& f,int i){
    auto& d=frameDef();
    auto [upper,lower]=d.flanges[i];
    return centreJoint(i)+mix(pg::travel(f,lower),pg::travel(f,upper),.26);
}
V outerJoint(const State& a,int i){
    // The CV centre is close to the steering axis. Rotating the rim
    // around that point alone does not pull the shaft out of its socket.
    return geometry(a.wheels[i],i,a.rack.travel).kingpin;
}
void monitorAxles(Car& car){
    auto& a=car.state;auto& f=a.shell.impactFrame;
    if(!f.awake&&f.peakDisplacement<.015)return;
    const auto& d=frameDef();
    auto measure=[&](Bushing& m,int k){
        if(m.released)return;
        auto& l=d.links[k];
        V delta=V(f.point[l.b].displacement)-V(f.point[l.a].displacement);
        m.reach=max(m.reach,float(norm(delta)));
        m.peak=max(m.peak,float(norm(delta-f.folds[k].get())*l.k*(1.-f.failure[k]/255.)));
        if(f.failure[k]==255)m.released=a.clock;
    };
    if(f.awake)for(int door=0;door<int(d.closures.size());door++){
        if(f.moves(Panel(door+1)))continue;
        for(int j=0;j<3;j++)measure(f.closures[3*door+j],d.closures[door][j]);
    }
    for(int axle=0;axle<2;axle++){
        if(!axle&&car.spec.load.rearDriveOnly())continue;
        if(f.awake)for(int j=0;j<3;j++)measure(f.mountsEV[3*axle+j],d.isolators[axle][j]);
        for(int i=2*axle;i<2*axle+2;i++){
            auto& w=a.wheels[i];auto& j=f.joints[i];
            if(j.failed)continue;
            if(!w.detached){
                V reference=w.datum(i)-Y*(.042*side(i))-Z*.018-centreJoint(i);
                double stroke=norm(outerJoint(a,i)-innerJoint(f,i))-norm(reference);
                j.plunge=float(stroke);
                if(abs(stroke)>abs(j.extreme))j.extreme=float(stroke);
                // Estimated plunge window including the CV couplings.
                // With a dislodged unit an otherwise intact suspension
                // can lose drive. The open differential then unloads.
                if(stroke>.056||stroke<-.063)w.damage.shaft=1.;
            }
            if(w.damage.shaft>=1.||w.detached)j.failed=a.clock;
        }
    }
}
bool validFrame(const ImpactFrame& f,bool full){
    if(!validPanels(f,full))return false;
    for(auto& w:f.web)if(!w.valid())return false;
    if(!f.flex.valid()||f.awake<0||f.awake>1||f.airbags<0||f.airbags>127||f.firstNode< -1||
       !(f.work>=0&&f.work<1.e11&&f.loss>=0&&f.loss<1.e11&&f.spring>=0&&f.spring<1.e10&&
       f.modal>=0&&f.modal<1.e10&&f.stroke>=0&&f.stroke<15.&&f.peakDisplacement<15.&&
       f.impulse>=0&&f.impulse<1.e10&&f.load>=0&&f.load<1.e10&&abs(f.external)<1.e11&&abs(f.tyreWork)<1.e11&&
       norm2(f.recentImpulse)<1.e19&&norm2(f.frontPulse)<1.e21&&norm2(f.sidePulse)<1.e21&&
       f.lower> -15.&&f.lower<.15))return false;
    for(double t:{f.deployment,f.frontAt,f.seatsAt,f.curtainsAt})if(!(t>=0.&&t<1.e8))return false;
    if(bool(f.airbags)!=bool(f.deployment)||bool(f.airbags&DriverBag)!=bool(f.frontAt)||
       bool(f.airbags&SeatBags)!=bool(f.seatsAt)||bool(f.airbags&BothCurtains)!=bool(f.curtainsAt))return false;
    // An isolated wheel strike can excite the shell from inside before
    // any panel itself touches the road or the fixture.
    if(!full&&!f.hit()&&!f.awake)return true;
    const auto& d=frameDef();
    int n=int(d.patch.size()),k=int(d.links.size());
    for(int id:{f.firstNode,f.deepest,f.peakIndex,f.episodeNode})if(id< -1||id>=n)return false;
    for(int id:{f.object,f.episodeObject})if((id<Trolley::id&&!MarkerLoads::fixture(id))||id>=int(site().objects.size()))return false;
    if(f.broken<0||f.broken>k||f.touched<0||f.touched>n)return false;
    if(f.episodes<0||f.episodes>10000000)return false;
    if(!full)return true;
    for(auto& h:f.strikes)if(!(h.time>=0.&&h.time<1.e8&&h.impulse>=0.&&h.impulse<1.e10&&
        h.peak>=0.&&h.peak<1.e10))return false;
    if(!(norm2(f.episodeAt)<1.e4&&norm2(f.episodeNormal)<1.e4&&
        f.episodeTime>=0&&f.episodeTime<1.e8&&abs(f.deployment)<1.e8))return false;
    for(auto& p:f.panes)if(!(p.intensity>=0&&p.intensity<=1&&norm2(p.start)<1.e4&&abs(p.time)<1.e8))return false;
    for(auto& e:f.debris)if(e.type!=Fragment::None&&!(e.type<Fragment::Count&&e.time>=0.&&e.time<1.e8&&
        e.severity>=0&&e.severity<=1&&norm2(e.at)<1.e14&&norm2(e.velocity)<1.e7&&norm2(e.outward)<2.&&
        (e.object>=Trolley::id||MarkerLoads::fixture(e.object))&&e.object<int(site().objects.size())))return false;
    for(auto& h:f.hood)if(!h.valid())return false;
    for(auto& h:f.mounts)if(!(abs(h.angle)<4&&abs(h.omega)<1.e3&&h.bend>=0.&&h.bend<2.&&
       h.peakLoad>=0&&h.peakLoad<1.e9&&h.distortion>=0&&h.distortion<1.e4&&
       h.opened>=0.&&h.opened<1.e8&&h.disconnected>=0&&h.disconnected<1.e8&&
       h.mask<=7&&h.loss>=0&&h.loss<=1&&h.equilibrium>=0.&&h.equilibrium<2.))return false;
    for(auto& h:f.mounts)for(int j=0;j<3;j++)
        if(!(h.brokenAt[j]>=0&&h.brokenAt[j]<1.e8&&h.peakElastic[j]>=0&&h.peakElastic[j]<1.e9&&
             h.peakSlip[j]>=0.&&h.peakSlip[j]<35.))return false;
    for(auto* v:{&f.lamps,&f.tailLamps,&f.clips,&f.deckClips,&f.mirrors})
        for(double x:*v)if(!(x>=0.&&x<=1.23))return false;
    for(auto& h:f.housings)if(!(h.released>=0.&&h.released<1.e8&&h.rest>=0&&h.rest<1.&&
       norm2(h.frame.p)<1.e14&&norm2(h.velocity)<1.e7&&norm2(h.spin)<1.e9&&
       norm2(cross(h.frame.r.a,h.frame.r.b)-h.frame.r.c)<.00001&&
       abs(norm2(h.frame.r.a)-1.)<.00001&&abs(norm2(h.frame.r.b)-1.)<.00001))return false;
    for(auto& p:f.point)if(!(norm2(p.displacement)<225&&norm2(p.velocity)<1.e4&&
        norm2(p.permanent)<225&&p.work>=0&&p.work<1.e10&&p.impulse>=0&&p.impulse<1.e10&&
        p.peakLoad>=0&&p.peakLoad<1.e10&&p.elastic>=0&&p.elastic<1.e10&&
        p.rubbing>=0&&p.rubbing<1.e11&&p.tool<=Counterface::Loose))return false;
    for(auto x:f.extension)if(!(abs(x)<30.))return false;
    for(auto x:f.strainEnergy)if(!(x>=0.&&x<1.e10))return false;
    for(auto x:f.bedding)if(!(x>=0.&&x<30.))return false;
    for(size_t i=0;i<f.shed.size();i++)if(f.shed[i]>1&&
        !(i<d.patch.size()&&f.shed[i]==ImpactFrame::independent&&f.moves(d.part[i]))&&
        !(i<d.patch.size()&&d.patch[i].zone==D::FrontDrive&&f.shed[i]==ImpactFrame::absent))return false;
    for(auto b:f.bearing)if(b.other>=n||!(b.impulse>=0.&&b.impulse<1.e10))return false;
    for(size_t i=0;i<f.impressions.size();++i)
        if(!f.impressions[i].valid()||(i>=size_t(d.outer)&&f.impressions[i].stroke))return false;
    for(auto p:f.foam)if(!(p.strain>=0.&&p.strain<=1.&&p.elastic>=0.&&p.elastic<1.e8&&
        p.crushed>=0.&&p.crushed<1.e9&&p.viscous>=0.&&p.viscous<1.e9))return false;
    auto validMount=[](auto b){return b.reach>=0.&&b.reach<31.&&b.peak>=0.&&b.peak<1.e10&&
        b.released>=0.&&b.released<1.e8;};
    for(auto b:f.mountsEV)if(!validMount(b))return false;
    for(auto b:f.closures)if(!validMount(b))return false;
    for(auto j:f.joints)if(!(abs(j.plunge)<35.&&abs(j.extreme)<35.&&j.failed>=0.&&j.failed<1.e8))return false;
    if(!(f.internalImpulse>=0.&&f.internalImpulse<1.e11&&f.internalSlip>=0.&&
       f.internalSlip<1.e11&&f.overlap>=0.&&f.overlap<.5))return false;
    if(!(f.fastest>=0&&f.fastest<1.e6&&f.escaped>=0&&f.escaped<1.e11))return false;
    return true;
}
// Project a set of stationary contact balls against the range of slopes
// under the whole car. Rebuild only when a contact position changes.
namespace {
struct Underbody {
    struct Ball { V p; double radius; };
    struct Strip {
        V p;
        double radius=0.;
        std::vector<Ball> patch;
    };
    static constexpr double half=.25;
    std::array<Strip,40> strips{};
    bool usable=true;
    explicit Underbody(const ImpactFrame* f=nullptr){fit(f);}
    void fit(const ImpactFrame* f){
        for(int i=0;i<40;++i){
            auto& bin=strips[i];
            bin.p={-1.+half*(2*(i%10)+1),-1.+half*(2*(i/10)+1),10.};
            bin.radius=0.;bin.patch.clear();
        }
        usable=false;
        size_t i=0;
        for(auto& q:frameDef().patch){
            V p=q.center;
            if(f){
                auto& local=f->point[i++];
                // Even when unloaded, motion or a contact flag requires
                // the normal transition to rest in impactStep.
                if(local.contact||local.velocity!=Local{})return;
                p+=V(local.displacement);
                if(q.zone==D::Hood)p.z+=HoodPoint(q.at).position(*f);
            }
            // Conservatively include any absent or shed points too.
            if(!(p.x>=-1.&&p.x<4.&&abs(p.y)<1.&&p.z>=q.radius&&p.z<1.6&&
                 q.radius>0.&&q.radius<.1))return;
            int ix=min(9,int((p.x+1.)*2.)),iy=min(3,int((p.y+1.)*2.));
            auto& bin=strips[10*iy+ix];
            bin.p.z=min(bin.p.z,p.z-q.radius);
            bin.radius=max(bin.radius,q.radius);
            bin.patch.push_back({p,q.radius});
        }
        usable=true;
    }
};
const Underbody& underside(const ImpactFrame& f){
    static const Underbody stock;
    if(!f.hit())return stock;
    // A replay, a reset or another car can reuse the same address.
    // Check the actual state, including the last point, on every use.
    struct Resting {
        Underbody body;
        decltype(f.point) snapshot{};
        decltype(f.hood) hood{};
    };
    thread_local Resting last;
    if(last.hood!=f.hood||std::memcmp(last.snapshot.data(),f.point.data(),sizeof f.point)){
        last.body.fit(&f);
        last.snapshot=f.point;last.hood=f.hood;
    }
    return last.body;
}
void decay(ImpactFrame& f,double dt){
    if(f.hit()){
        f.recentImpulse*=1./(1.+dt/.042);
        f.frontPulse*=1./(1.+dt/.022);
        f.sidePulse*=1./(1.+dt/.0085);
    }
}
}
bool passClear(const Car& car,double dt){
    const auto& a=car.state;
    const auto& f=a.shell.impactFrame;
    const auto& road=car.spec.road;
    auto p=a.body.p;
    if(p.y<1212.||!passOpen(road.layout)||f.awake||f.moving||f.waiting||f.load||f.pulse||
       a.trolley.enabled()||a.driven.count||a.body.r.c.z<.92)return false;
    if(!f.hit()&&(f.touched||f.broken||f.peakDisplacement||f.spring))return false;
    for(auto& w:a.wheels)if(w.detached)return false;
    // Cover the stock design box, the widest normal stencil and half a
    // metre of motion from the cached centre in either world direction.
    auto c=car.sprung.center;
    auto& r=a.body.r;
    // The full check uses the inverse pose. Decline an unnormalised
    // transform if round-trip displacement exceeds the allowance below.
    if(!(norm2(r*r.inv(p)-p)<1.e-16))return false;
    double reach=norm(V{2.5+abs(c.x-1.5),1.+abs(c.y),.8+abs(c.z-.8)});
    if(!(reach*sqrt(max(norm2(r.inv(X)),norm2(r.inv(Y))))<3.25))return false;
    const auto& body=underside(f);
    if(!body.usable)return false;
    const auto& mountain=alpine::pass();
    struct Tile {double x=0.,y=0.;alpine::Pass::Slopes slopes;bool trail=false;};
    thread_local Tile tile;
    double x=floor(p.x)+.5,y=floor(p.y)+.5;
    bool trail=hasTrail(road.layout);
    if(x!=tile.x||y!=tile.y||tile.trail!=trail){
        if(!mountain.slopeBox(x,y,3.85,tile.slopes,trail))return false;
        tile.trail=trail;
        tile.x=x;tile.y=y;
    }
    const auto& slopes=tile.slopes;
    // G(q) = q.z - ground(q.x,q.y). Take the worst directional
    // derivative of G along each edge. Every ball centre lies at least
    // one radius above its strip in design space.
    V mid=Z-(slopes.lower+slopes.upper)*.5;
    V half=(slopes.upper-slopes.lower)*.5;
    auto error=[&](V d){return abs(d.x)*half.x+abs(d.y)*half.y;};
    auto drift=[&](V d){return abs(dot(mid,d))+error(d);};
    double gain=dot(mid,r.c)-error(r.c);
    if(!(gain>0.))return false;
    double slope=sqrt(1.+norm2(slopes.limits()));
    double margin=.001+dt*(norm(r.inv(a.v))+2.8*norm(a.w)+3.);
    double floorLimit=Underbody::half*(drift(r.a)+drift(r.b))+slope*margin+1.e-6;
    double radiusLimit=max(0.,slope-gain);
    for(auto& bin:body.strips)if(bin.radius){
        V q=p+r*(bin.p-c);
        double height=q.z-mountain.ground(q.x,q.y,trail);
        if(height>floorLimit+bin.radius*radiusLimit)continue;
        // A bank can bring one corner of a strip close to the road
        // without bringing any actual contact ball into range. Tighten
        // its bound before paying for the full assembly solve.
        for(auto& ball:bin.patch){
            V offset=r*(ball.p-bin.p);
            double reach=slope*(ball.radius+margin)+1.e-6;
            if(height+dot(mid,offset)-error(offset)>reach)continue;
            V at=q+offset;
            if(!(at.z-mountain.ground(at.x,at.y,trail)>reach))return false;
        }
    }
    // A re-latched panel or an imported mid-drive state can carry a
    // local set even before a conventional body strike is recorded.
    static constexpr decltype(f.point) intact{};
    if(!f.hit()&&memcmp(f.point.data(),intact.data(),sizeof intact))return false;
    if(!f.hit())for(auto& h:f.hood)if(h.rise||h.speed||h.shortening)return false;
    for(auto& g:f.panes)if(g.intensity)return false;
    for(int k=0;k<nFlex;k++)if(f.flex.x[k]||f.flex.v[k])return false;
    return true;
}
void impactStep(Car& car,BodyLoad& loads,std::array<HubLoad,4>& hubs,const std::vector<int>& nearby,double dt,bool ground,bool terrain,const arch::Envelope* ribbon,bool tilting,ContactSearch search){
    auto& a=car.state;auto& s=a.shell;auto& f=s.impactFrame;
    f.load=f.pulse=0;
    auto& r=a.body.r;
    V origin=car.sprung.center;
    V pos=a.body.p;
    // Bounding sphere and oriented swept half extents. A normal drive never
    // pays for thousands of dormant deformation modes.
    std::array<std::optional<MarkerLoad>,MarkerLoads::limit> props;
    Target objects[33+MarkerLoads::limit];int count=0,foam=-1;
    double targetSpeed=0.;
    V v=r.inv(a.v);
    for(int id:nearby){
        auto& o=terrainFor(car.spec.road).objects[id];
        if(!o.deployed(car.spec.road.track))continue;
        V bounds={2.384,1.075,.733};
        if(f.hit()){double pad=min(f.peakDisplacement,.65);bounds+=V{pad,pad,pad};}
        V c=V{1.38,0,.75};
        M t=o.rotation();
        M orient{r.inv(t.a),r.inv(t.b),r.inv(t.c)};
        V at=origin+r.inv(o.center-pos);
        V d=orient.inv(c-at);
        auto h=[&](V n){return abs(n.x)*bounds.x+abs(n.y)*bounds.y+abs(n.z)*bounds.z;};
        bool yieldingStack=o.bundle>=0&&yielding(car.spec.road);
        V extent=o.half;
        if(yieldingStack){
            auto& pile=a.bundles.stacks[o.bundle];
            extent.x+=pile.peak;extent.y+=pile.peak;
        }
        if(abs(d.x)>extent.x+h(orient.a)||abs(d.y)>extent.y+h(orient.b)||abs(d.z)>extent.z+h(orient.c))continue;
        if(o.kind==Solid::Foam){
            foam=count;
            V half=o.half;half.x-=s.barrierCrush*.5;
            at+=orient.a*(s.barrierCrush*.5);
            objects[count++]={{at,orient},half,id,false,true};
        }else{
            objects[count]={{at,orient},extent,id,o.round()};
            if(yieldingStack){
                auto& pile=a.bundles.stacks[o.bundle];
                objects[count].rubber=&pile;
                objects[count].slot=o.bundle;
                for(auto& belt:pile.belts)targetSpeed=max(targetSpeed,norm(belt.v));
            }
            objects[count++].edge=o.edge();
        }
        if(count==32)break;
    }
    for(int k=0;k<a.driven.count;++k){
        int id=a.driven.ids[k];
        auto* def=markerDef(car.spec.road,id);
        if(!def)continue;
        auto& prop=props[k].emplace(*def,a.markers,id,car.spec.road.massFactor(*def));
        V mid=prop.pos+prop.r.c*(.5*def->height()-def->balance());
        auto& o=objects[count++];
        o.local={origin+r.inv(mid-pos),r.transpose()*prop.r};
        o.size={def->radius(),def->radius(),.5*def->height()};
        o.prop=&prop;o.id=MarkerLoads::object(id);
        targetSpeed=max(targetSpeed,norm(prop.v)+norm(prop.w)*def->height());
    }
    if(tilting){
        for(int i=0;i<tilt::count;i++){
            const auto& d=tilt::decks[i];
            if(!d.close(pos,4.))continue;
            // Boxes are expressed in the same design frame as the shell.
            // These lanes have no stationary obstacles in the near set.
            auto append=[&](Pose world,V half,int plate){
                if(count>=32)return;
                auto basis=r.transpose()*world.r;
                objects[count]={{origin+r.inv(world.p-pos),basis},half,-1,false,false,true};
                objects[count++].plate=plate;
            };
            append(a.bridges.pose(i),d.half,i);
            targetSpeed=max(targetSpeed,abs(a.bridges.at[i].w)*(d.half.y+.2));
            if(abs(pos.y-d.pin.y)<4.)append(d.shaft(),d.base(),-2);
        }
    }
    if(ground){
        if(!count&&terrain&&!ribbon&&search==ContactSearch::Bounded&&passClear(car,dt)){
            // Only the contact search disappears. A previous strike can
            // still contribute stored energy and a decaying crash pulse.
            if(f.hit()){
                decay(f,dt);
                s.springEnergy+=f.spring;
                deploy(car);
            }
            return;
        }
        // The inverse of this pose maps a patch in design coordinates
        // directly into world space for either a sloped or a level road.
        objects[count++]={{origin-r.inv(pos),r.transpose()},{},-1,false,false,true,terrain?&car.spec.road:nullptr};
        if(ribbon){
            objects[count-1].ribbon=ribbon;
            objects[count-1].terrain=&car.spec.road;
        }else if(terrain&&testSite(car.spec.road)){
            thread_local FloorMap grid;
            grid.bind(pos,terrainFor(car.spec.road),car.spec.road,search==ContactSearch::Exhaustive);objects[count-1].grid=&grid;
            if(a.soil.touched&&grid.lane)objects[count-1].profile=&a.soil;
        }
    }
    auto& trolley=a.trolley;
    const bool mobile=trolley.enabled();
    bool loose=false;
    for(auto& w:a.wheels)loose|=w.detached&&norm2(w.freePos-pos)<sq(3.55);
    if(!count&&!f.awake&&!mobile&&!loose)return;
    TrolleyFace sled(trolley,car.frame());
    const auto& def=frameDef();
    const auto n=def.patch.size();
    // Workspace only. Every field read in a pass is assigned before use,
    // including for points that become active for the first time on contact.
    thread_local ModePoint nodes[pointLimit];
    thread_local ModeResponse detailRows[pointLimit];
    bool moving[pointLimit]{};
    // The wake pass already computes speed. A point outside the moving
    // ring either has nothing to dissipate or needs the slow stop below.
    bool stationary[pointLimit];
    double spring=0,modal=0,plastic=0,damping=0,fracture=0;
    double delta=car.spec.yield;double maxVel=0;
    bool active=f.awake!=0||loose;
    double webForce[2]{};
    if(active)for(int j=0;j<2;++j)if(abs(f.web[j].x)>1.e-6)
        for(int i:def.webbing[j])moving[i]=true;
    V axles[4];
    if(active)for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        axles[i]=rz(w.angle)*rx(-side(i)*w.camber)*Y;
        f.pinch[i]=0.;
    }
    bool newEpisode=!f.hit()||a.clock-f.lastTime>.11;
    Bonnet hood;
    double lower=.121;
    if(active)for(int j:{0,1})if(!f.housings[j].released){
        for(int i:def.housings[j]){
            if(f.shed[i])continue;
            const auto& p=f.point[i];
            if(norm2(p.displacement)<sq(.127)&&(!p.tear||norm2(p.displacement)<sq(.085)))continue;
            releaseHousing(car,j);
            for(int id:def.housings[j])separate(f,def,id,damping,fracture);
            break;
        }
    }
    static const WakeMap wake(def);
    size_t excited=0;
    for(size_t i=0;i<n;++i){
        auto& g=def.patch[i];auto& u=f.point[i];auto& m=nodes[i];
        if(f.shed[i])continue;
        auto& info=wake.rows[i];
        if(active&&norm2(u.displacement)>sq(.23)&&pulledLoose(g,u)){
            int panel=g.at.x>2.42?0:g.at.x<-.28?1:2;
            int slot=24+4*panel+2*int(g.at.y<0)+int(g.at.z>.59);
            release(car,slot,glazing(g.zone)?Fragment::Window:Fragment::Vent,
                    g.at+V(u.displacement),g.normal,u.velocity);
            separate(f,def,int(i),damping,fracture);
            continue;
        }
        m.shift=u.displacement;
        m.velocity=u.velocity;
        m.position=info.center+m.shift;
        m.force={};if(loose)m.tyre={};
        double motion=norm2(m.velocity);
        stationary[i]=motion==0.;
        lower=min(lower,m.position.z-info.radius);
        if(info.hood)hood.press(int(i),g.at,m.shift);
        // Retaining a plastic set does not in itself require further
        // integration. A live or recently loaded point wakes one full ring
        // of neighbours. The next pass integrates every link incident to
        // that ring, so forces can still propagate beyond the contact.
        if(!active)continue;
        bool nearCasing=info.casing&&norm2(m.shift)>.00001;
        if(u.contact||nearCasing||motion>sq(.020)){
            ++excited;
            moving[i]=true;
            for(int k=info.begin;k<info.end;k++)moving[wake.adjacent[k]]=true;
        }
    }
    if(active&&!f.moves(Panel::Hood))hood.couple(f,nodes,moving,spring,plastic);
    double margin=.001+dt*(norm(v)+norm(a.w)*2.8+3.+targetSpeed);
    double marginFlex=0.;
    for(int k=0;k<nFlex;k++)marginFlex+=def.envelope[k]*(abs(f.flex.x[k])+dt*abs(f.flex.v[k]));
    thread_local std::vector<FaceConstraint> contacts;
    contacts.clear();
    // A separating plane of a convex target rejects unreachable patches.
    // A simultaneous ground contact needs a second test on the road.
    // Remaining contacts still use the full signed distance and normal.
    V separating{};
    double plane=0;
    bool paired=count==2&&!mobile&&objects[1].floor;
    bool single=count==1&&!mobile&&!objects[0].terrain,cartOnly=mobile&&!count;
    auto* floor=count==1&&!mobile?objects[0].grid:nullptr;
    if((single||paired)&&objects[0].rubber)single=paired=false;
    if(single||paired){
        SurfaceHit h;
        V cg=origin+Z*.18;
        if(objects[0].hit(cg,100.,0.,h)){
            separating=h.normal;
            plane=h.gap+100.-dot(separating,cg);
        }else single=paired=false;
    }
    if(cartOnly){separating=sled.frame.r.a;plane=-trolley.face()-dot(separating,sled.frame.p);}
    // Each movable target has a different center. A separating plane
    // valid for one pin can cut through another. Reject a patch only if
    // it lies beyond the supporting planes of every convex object.
    struct Plane {V n;double offset;};
    Plane support[MarkerLoads::limit];
    bool cluster=!mobile&&count>=2&&count==a.driven.count&&search==ContactSearch::Bounded;
    if(cluster){
        V cg=origin+Z*.18;
        for(int j=0;j<count;++j){
            SurfaceHit h;
            if(!objects[j].prop||!objects[j].hit(cg,100.,0.,h)){cluster=false;break;}
            support[j]={h.normal,h.gap+100.-dot(h.normal,cg)};
        }
    }
    const double extra=cartOnly?dt*(norm(trolley.v)+13.):0.;
    // Several plates and their pedestals can be near one sill. Their
    // union isn't convex. Above the highest corner of every finite box
    // there is no candidate at all. Below it, test each upper face and
    // then both horizontal slabs in the local coordinates of the plate.
    // Tilt comes from the current substep, including a rebounding deck.
    bool stack=tilting&&search==ContactSearch::Bounded&&count>2&&!mobile&&!terrain;
    double ceiling=-1.e8;
    int solids=count-int(ground);
    if(stack)for(int j=0;j<solids;j++){
        const auto& o=objects[j];
        if(o.plate==-1){stack=false;break;}
        auto& t=o.local.r;
        ceiling=max(ceiling,o.local.p.z+abs(t.a.z)*o.size.x+abs(t.b.z)*o.size.y+abs(t.c.z)*o.size.z);
    }
    auto abovePlates=[&](V p,double reach){
        reach+=1.e-8;
        if(ground&&pos.z+dot(p-origin,r.transpose().c)<=reach)return false;
        if(p.z>ceiling+reach)return true;
        for(int j=0;j<solids;j++){
            auto& o=objects[j];
            V q=p-o.local.p;
            if(abs(dot(o.local.r.c,q))<=o.size.z+reach&&
               abs(dot(o.local.r.b,q))<=o.size.y+reach&&
               abs(dot(o.local.r.a,q))<=o.size.x+reach)return false;
        }
        return true;
    };
    // Bound a reach below 25 cm by the highest cell of the ten-metre
    // cache. Every mesh cell also covers its eight neighbours. The 4 m
    // sphere allows for the metre-wide cache key. A maximum loose berm
    // and a transform tolerance cover live changes to the terrain.
    const double berm=floor&&objects[0].profile?soil::maxBerm*soil::quantum:0.;
    const double peak=floor?min(floor->cellTop+berm+1.e-7,floor->ceiling):0.;
    const V up=r.transpose().c;
    const double stationaryReach=margin+marginFlex;
    const bool closer=floor&&search==ContactSearch::Bounded&&peak>.31;
    const double nearbyTop=closer?min(peak,floor->nearTop(pos)+berm+1.e-7):peak;
    const double maxArm2=sq(max(0.,(closer?FloorMap::innerRadius:4.)-stationaryReach));
    const bool planarPair=paired&&objects[1].grid&&objects[1].grid->level;
    auto outside=[&](V at,double radius,double distance) __attribute__((always_inline)){
        if(single||cartOnly)return dot(separating,at)+plane>radius+distance+extra;
        if(cluster){
            double reach=radius+distance+1.e-8;
            for(int j=0;j<count;++j)if(dot(support[j].n,at)+support[j].offset<=reach)return false;
            return true;
        }
        if(ribbon&&count==1&&!mobile){
            double h=pos.z+dot(at-origin,r.transpose().c);
            if(h>radius+distance&&ribbon->outside(at,radius+distance))return true;
        }
        if(floor){
            // Conservatively reject the clear part of the shell before
            // evaluating modal motion and the detailed road triangles.
            V arm=at-origin;
            auto high=radius+distance<Site::Relief::cell?peak:floor->ceiling;
            if(pos.z+dot(arm,up)>high+radius+distance&&norm2(arm)<sq(4.-min(4.,distance)))return true;
            // A relief tile includes the eight neighbouring ceilings.
            // Test before evaluating all nine modal deflections.
            if(radius+distance<Site::Relief::cell){
                V location=objects[0].local.local(at);
                auto box=floor->find(location);
                const double high=objects[0].profile?soil::maxBerm*soil::quantum:0.;
                if(box&&(box->mesh||search==ContactSearch::Bounded)&&location.z>box->limit+high+radius+distance+1.e-9)return true;
            }
        }
        if(paired&&dot(separating,at)+plane>radius+distance){
            SurfaceHit probe;
            if(planarPair&&radius+distance<Site::Relief::cell&&
               pos.z+dot(at-origin,up)>radius+distance+1.e-7&&norm2(at-origin)<15.999)return true;
            return !objects[1].hit(at,radius,distance,probe);
        }
        return count==0&&!mobile;
    };

    // Independent local material trials need only the state at the
    // beginning of the step. The member solve can tear glazing, so any
    // brittle response is checked again after it completes.
    struct Trial {
        V anchor;
        double stored=0.,loss=0.,advance=0.,amount=0.;
        Local set;
        bool yielded=false,valid=false;
    };
    thread_local Trial scratch[pointLimit];
    Trial* plan=scratch;
    // Keep broad-phase rejections together. The main thread can test
    // sleeping points without loading their much larger material trials.
    bool clearPoint[pointLimit];
    auto react=[&](size_t i,Trial& result,bool cracked){
        const auto& g=def.patch[i];const auto& u=f.point[i];
        double k=cracked?g.k*.18:g.k;
        double loss=cracked?g.damping*.42:g.damping;
        double advance=0.;
        V rest=u.permanent;
        V elastic=V(u.displacement)-rest;
        if(g.root>=0)elastic-=g.web*f.web[g.root].x;
        // With no permanent set every collapse profile starts at unity.
        // Stay just below both the static yield and the 1.65x packing
        // knee. Only the linear elastic branch can contribute here.
        if(!cracked&&norm2(rest)==0.){
            const auto displacement=norm2(elastic);
            if(displacement*sq(k)<sq(g.yield*min(1.62,delta*.99))){
                result.yielded=false;
                result.anchor=elastic*k;
                result.stored=.5*k*displacement;
                result.loss=loss;
                result.advance=0.;
                return;
            }
        }
        double length=norm(elastic),set=norm(rest);
        double rate=k*length>g.yield*delta*(cracked?.125:1.)?g.crush*std::log1p(min(80.,norm(u.velocity)*3.)):0.;
        double yield=(g.yield*delta+g.hardening*set)*(1.+rate)*(cracked?.125:1.);
        auto& profile=section(g.zone).collapse;
        if(profile.span>0){
            // Start with the intact section. Successive local folds
            // reduce the active area. Densification closes the folds
            // and brings the backing and compressed stock into play.
            double ratio=profile.strength(set,g.stroke);
            yield*=ratio;
            loss*=mix(1.,ratio,profile.drag);
        }
        // Stock that is tightly packed continues to flow with a rising
        // plateau. An unyielding stop here would store unrealistically
        // large elastic energy in a narrow pole strike.
        double amount=max(0.,set-g.stroke);
        if(amount>0){
            double extra=clamp(amount*12.,0.,3.);
            yield*=1.+4.*extra;
            loss+=.9*sqrt(k*g.mass)*sat(amount*55.);
        }
        // Stacked material also has a stiff elastic branch. Its energy
        // is continuous in elastic strain. Raising the spring constant
        // with plastic stroke while it is loaded creates energy.
        double knee=1.65*g.yield/g.k;
        double packed=cracked?0.:min(2.42e6,g.mass*3.1e6);
        double trial=k*length+packed*max(0.,length-knee);
        result.yielded=trial>yield;
        if(result.yielded){
            double limit=(yield+g.hardening*length)/(k+g.hardening);
            if(limit>knee)limit=(yield+g.hardening*length+packed*knee)/(k+g.hardening+packed);
            advance=length-limit;
            V direction=elastic/length;
            rest+=direction*advance;
            result.set=Local(rest);elastic-=direction*advance;
            result.amount=advance*(yield+.5*g.hardening*advance);
        }
        V anchor=elastic*k;
        double stored=.5*k*norm2(elastic);
        double extension=length-advance;
        if(extension>knee){
            anchor+=elastic*(packed*(extension-knee)/extension);
            stored+=.5*packed*sq(extension-knee);
        }

        result.anchor=anchor;
        result.stored=stored;
        result.loss=loss;
        result.advance=advance;
    };
    // Share only immutable inputs with the worker. In particular, do
    // not read work or tear while the member solve writes them. The
    // plan pointer is bound to the *owner's* thread-local workspace.
    auto prepare=[&]{
        for(size_t i=0;i<n;++i){
            if(f.shed[i])continue;
            auto& e=plan[i];
            e.valid=moving[i];
            if(e.valid)react(i,e,false);
            auto& row=wake.rows[i];
            auto p=row.center+V(f.point[i].displacement);
            if(row.hood)p.z+=HoodPoint(def.patch[i].at).position(f);
            // Reject only beyond an expanded envelope. A fast patch,
            // a newly awakened one or a near miss still takes the
            // original test with the actual updated velocity.
            clearPoint[i]=outside(p,row.radius,margin+marginFlex+(e.valid?dt*99.:0.));
        }
    };
    detail::ContactWorker* worker=nullptr;
    // A convex target and the ground can be tested independently at
    // every point, including when both are close enough for contact.
    // The helper joins before the moving ring or the ground can change.
    if(excited>=160&&(count==1||cluster||paired)&&!mobile&&!detail::ContactWorker::inlineOnly){
        thread_local detail::ContactWorker service;
        if(service.post(prepare))worker=&service;
    }

    // A rotating material frame follows the chord of each member. Integrate
    // axial plastic extension in the member coordinate. A collapsed member
    // can still carry compression after losing tensile strength at a failed
    // weld. Transverse bending is relative to the plastically folded shape.
    // Test the compact endpoints first. Cold link parameters for a remote
    // part of the vehicle stay out of the hot path on a local impact.
    using Ends=std::array<uint16_t,2>;
    static const std::vector<Ends> pairs=[](){
        std::vector<Ends> keys;
        for(auto& e:frameDef().links)keys.push_back({uint16_t(e.a),uint16_t(e.b)});
        return keys;
    }();
    LinkPass ring(def,moving,search==ContactSearch::Bounded?excited:n);
    for(size_t k=0;k<pairs.size();++k){
        if(ring.sparse){
            k=ring.skip(f,k,pairs.size(),spring);
            if(k==pairs.size())break;
        }
        auto pair=pairs[k];int i=pair[0],j=pair[1];
        if(!ring.sparse&&!moving[i]&&!moving[j]){spring+=f.strainEnergy[k];continue;}
        if(f.shed[i]||f.shed[j])continue;
        double before=spring;
        f.strainEnergy[k]=0.f;
        auto& link=def.links[k];
        auto& left=nodes[i];auto& right=nodes[j];
        auto& u=f.point[i];auto& w=f.point[j];
        if(discrete(link.kind)){
            if(f.failure[k]==255)continue;
            // A moulded lug yields in shear and pull-out. It can be
            // compressed further than it can be drawn out of its socket.
            V travel=right.shift-left.shift;
            double pull=dot(travel,link.axis);
            double measure=sqrt(sq(pull*(pull<0?.66:1.))+norm2(reject(travel,link.axis))*.75);
            double yield=link.tension*delta;
            double previous=f.failure[k]/255.;
            auto damage=level(smooth(.50,1.,measure/link.breakPoint));
            f.failure[k]=max(f.failure[k],damage);
            V e=travel-f.folds[k].get();
            double stiffness=link.k*(1.-previous);
            if(previous>0||damage){
                double loss=stiffness-link.k*(1.-f.failure[k]/255.);
                fracture+=.5*loss*norm2(e);
                stiffness-=loss;
            }
            if(f.failure[k]==255){
                u.tear=w.tear=255;f.broken++;
                continue;
            }
            V speed=right.velocity-left.velocity;
            double trial=stiffness*norm(e);
            if(trial>yield){
                yield*=1.+link.rate*std::log1p(min(75.,norm(speed)*4));
                if(trial>yield){
                    V prior=f.folds[k].get();
                    f.folds[k].set(prior+e*(1.-yield/trial));
                    V advance=f.folds[k].get()-prior;
                    double work=yield*norm(advance);
                    plastic+=work;e-=advance;
                    u.work+=float(.5*work);w.work+=float(.5*work);
                }
            }
            double coefficient=link.kind==JointType::Isolator?284.:link.kind==JointType::Retainer?9.:82.;
            V drag=cap(speed*(coefficient*(1.-previous)),.22*yield);
            damping+=dot(drag,speed)*dt;
            V force=e*stiffness+drag;
            double stored=.5*stiffness*norm2(e);
            spring+=stored;f.strainEnergy[k]=float(stored);
            left.force+=force;right.force-=force;
            continue;
        }
        V chord=right.position-left.position;
        double l=norm(chord);
        if(l<1.e-7)continue;
        V dir=chord/l;
        bool snapped=f.failure[k]==255;
        double dl=l-link.length;
        double plast=double(f.extension[k]);
        double ext=dl-plast;
        if(snapped&&ext>=0)continue;
        double velocity=dot(dir,right.velocity-left.velocity);
        // Most neighbours in an active ring are still elastic. Only
        // take this path below the onset of fatigue (.57), static axial
        // yield and static bending yield. Rate can only raise those limits.
        // Preserve the order of the two energy additions for replay.
        if(!f.failure[k] && dl<=link.length*(link.breakPoint*.56)
            && abs(ext)*link.k<=(ext<0?link.compression:link.tension)*delta){
            V dp=right.shift-left.shift;
            // A virgin member has no quantized plastic bend to unpack.
            auto fold=f.folds[k];
            if(fold.x|fold.y|fold.z)dp-=fold.get();
            V transverse=reject(dp,link.axis);
            double diff=norm2(transverse);
            if(diff*sq(link.bend)<=sq(link.tension*delta*.20)){
                double visc=clamp(velocity*12.,-.33*link.compression,.33*link.tension);
                damping+=visc*velocity*dt;
                double axial=ext*link.k;
                spring+=.5*axial*ext;
                V force=dir*(axial+visc)+transverse*link.bend;
                spring+=.5*diff*link.bend;
                left.force+=force;right.force-=force;
                f.strainEnergy[k]=float(spring-before);
                continue;
            }
        }
        double strain=dl/link.length;
        double fatigue=f.failure[k]/255.;
        double rate=1.;
        double yield=(ext<0?link.compression:link.tension)*delta;
        double strength=ext<0?1.:1.-.78*fatigue;
        double elastic=ext;
        // The calibrated rates are nonnegative. Only evaluate the dynamic
        // yield limit if the force first exceeds the static lower bound.
        if(abs(ext)*link.k>yield*strength){
            rate+=link.rate*std::log1p(min(75.,abs(velocity)*4));
            yield*=rate;
        }
        if(abs(ext)*link.k>yield*strength){
            elastic=yield*strength/link.k*sign(ext);
            double set=ext-elastic;
            f.extension[k]=float(plast+set);
            double work=abs(set)*yield*strength;
            plastic+=work;
            u.work+=float(.5*work);w.work+=float(.5*work);
        }
        if(!snapped&&strain>link.breakPoint*.57){
            uint8_t damage=level(smooth(link.breakPoint*.57,link.breakPoint,strain));
            if(damage>f.failure[k]){
                f.failure[k]=damage;
                if(damage==255){
                    f.broken++;
                    fracture+=.5*link.k*sq(elastic);
                    u.tear=max(u.tear,uint8_t(link.kind==JointType::Seam?255:174));
                    w.tear=max(w.tear,uint8_t(link.kind==JointType::Seam?255:174));
                    continue;
                }
            }
        }
        double visc=snapped?0:clamp(velocity*12.,-.33*link.compression,.33*link.tension);
        damping+=visc*velocity*dt;
        double axial=elastic*link.k;
        spring+=.5*axial*elastic;
        V force=dir*(axial+visc);
        if(!snapped){
            V dp=(right.shift-left.shift)-f.folds[k].get();
            V transverse=reject(dp,link.axis);
            double maxBend=link.tension*delta*.20;
            double diff=norm2(transverse);
            double kb=link.bend*(1.-fatigue);
            if(diff*sq(kb)>sq(maxBend)){
                if(rate==1.)rate+=link.rate*std::log1p(min(75.,abs(velocity)*4));
                maxBend=link.tension*delta*rate*.20;
            }
            if(diff*sq(kb)>sq(maxBend)){
                double l=sqrt(diff);
                V yielded=transverse*(1.-maxBend/(kb*l));
                V prior=f.folds[k].get();
                f.folds[k].set(prior+yielded);
                // Charge only the fold stored in the state. Charging
                // unresolved sub-quantum increments repeatedly creates
                // fictitious plastic work during a long low-speed contact.
                V actual=reject(f.folds[k].get()-prior,link.axis);
                transverse-=actual;
                double work=max(0.,maxBend*dot(actual,transverse)/max(1.e-9,norm(transverse)));
                plastic+=work;
                u.work+=float(.5*work);w.work+=float(.5*work);
                diff=norm2(transverse);
            }
            force+=transverse*kb;
            spring+=.5*diff*kb;
        }
        left.force+=force;right.force-=force;
        f.strainEnergy[k]=float(spring-before);
    }
    // The following supporting layers may wake new nodes. Join before
    // any writes to the moving set. Force and work sums retain their
    // original order, independent of which path computed the trial.
    if(worker&&!worker->finish())worker=nullptr;
    if(active)for(size_t row=0;row<def.foam.size();++row){
        const auto& h=def.foam[row];auto& foam=f.foam[row];
        if(foam.strain>=float(Absorber::release))continue;
        auto& a=nodes[h.a];auto& b=nodes[h.b];
        if(f.shed[h.a]||f.shed[h.b]||norm2(reject(b.shift-a.shift,h.axis))>sq(.117)){
            foam.strain=1.f;fracture+=foam.elastic;
            foam.elastic=0.f;
            continue;
        }
        double x=(dot(b.shift-a.shift,h.axis)-h.clearance)/h.depth;
        if(x<=0.){foam.elastic=0.f;continue;}
        double speed=dot(b.velocity-a.velocity,h.axis);
        auto result=h.react(foam.strain,x,speed,dt);
        foam.strain=max(foam.strain,float(min(Absorber::release,x)));
        foam.crushed+=float(result.crush);foam.viscous+=float(result.loss);
        foam.elastic=float(result.spring);
        plastic+=result.crush;damping+=result.loss;spring+=result.spring;
        f.point[h.a].work+=float(result.crush*.5);
        f.point[h.b].work+=float(result.crush*.5);
        if(result.push<=0.)continue;
        V reaction=h.axis*result.push;
        a.force+=reaction;b.force-=reaction;
        f.bearing[h.a].add(h.b,result.push,dt);f.bearing[h.b].add(h.a,result.push,dt);
        moving[h.a]=moving[h.b]=true;
    }
    // A compacted backing can still have a static preload between hits.
    // It may move only when its opposing sheet and links are active too.
    if(active)for(size_t row=0;row<def.supports.size();++row){
        const auto& h=def.supports[row];
        if(f.separation[row]==255)continue;
        if(f.shed[h.a]||f.shed[h.b]){
            V diff=V(f.point[h.b].displacement)-V(f.point[h.a].displacement);
            fracture+=.5*h.k*sq(max(0.,dot(diff,h.axis)-h.gap-f.bedding[row]));
            f.separation[row]=255;continue;
        }
        auto& a=nodes[h.a];auto& b=nodes[h.b];
        V closing=b.shift-a.shift;
        double depth=dot(closing,h.axis)-h.gap-f.bedding[row];
        if(depth<=0.)continue;
        // Contact between layers has a finite footprint. A strap that has
        // slipped off a rail cannot keep pushing straight through empty
        // space. Advance permanent compaction and spend the recoverable
        // energy of any expelled material as the overlap vanishes.
        double across2=norm2(reject(closing,h.axis));
        auto& ga=def.patch[h.a];auto& gb=def.patch[h.b];
        if(ga.zone==D::Nose&&gb.zone==D::Reinforcement){
            // Trim can slide along the beam but goes over its edge after
            // losing vertical overlap. Use the actual face locations.
            V offset=ga.center-gb.center-closing;
            across2=sq(.42*offset.y)+sq(max(0.,abs(offset.z)-.055)*h.span/.141);
        }else if(ga.zone==D::LowerBeam&&gb.zone==D::Cooling){
            // The low path starts folding underneath the cassette before
            // the rear of the can is fully compacted.
            across2+=sq(max(0.,-a.shift.x-.223)*h.span/.127);
        }else if(ga.zone==D::LowerBox){
            across2+=sq(max(0.,-a.shift.x-.291)*h.span/.041);
        }
        uint8_t previous=f.separation[row];
        if(across2>sq(.39*h.span))
            f.separation[row]=max(previous,level(smooth(.39,1.14,sqrt(across2)/h.span)));
        double area=1.-f.separation[row]/255.;
        double capacity=h.limit*area;
        if(depth>capacity){
            double advance=depth-capacity;
            double lost=min(depth,h.limit*(1.-previous/255.))-capacity;
            double work=advance*capacity*h.k;
            fracture+=.5*h.k*sq(lost);
            plastic+=work;
            f.point[h.a].work+=float(.5*work);f.point[h.b].work+=float(.5*work);
            f.bedding[row]+=float(advance);
            depth=capacity;
            if(area<=0)continue;
        }
        double load=depth*h.k;
        double speed=dot(b.velocity-a.velocity,h.axis);
        double drag=max(-load,speed*h.loss*area);
        spring+=.5*depth*load;
        damping+=drag*speed*dt;
        V reaction=h.axis*(load+drag);
        f.bearing[h.a].add(h.b,load+drag,dt);
        f.bearing[h.b].add(h.a,load+drag,dt);
        if(h.frictionMass>0.&&load+drag>0.){
            V slip=reject(b.velocity-a.velocity,h.axis);
            double dragT=min(.18*h.frictionMass/dt,.269*(load+drag)/sqrt(norm2(slip)+.027));
            reaction+=slip*dragT;
            damping+=norm2(slip)*dragT*dt;
        }
        a.force+=reaction;b.force-=reaction;
        moving[h.a]=moving[h.b]=true;
    }
    if(active)selfContact(def,f,nodes,moving,hood,dt,spring,damping);
    double strongest=0;
    V centroid{},meanNormal{};
    V currentImpulse{},fore{},lateral{};
    Coordinates globalLoad{};
    Coordinates wheelLoad{};
    auto startFlex=f.flex.x;
    bool pressed=false;
    if(loose)for(auto& w:a.wheels)if(w.detached){
        wheelhouse(car,w,nodes,moving,loads,wheelLoad,dt);
        pressed|=w.transfer.contact>1.;
    }
    if(pressed){globalLoad=wheelLoad;active=true;f.awake=1;}
    std::array<uint16_t,pointLimit> pass;
    size_t included=0;
    for(size_t i=0;i<n;i++){
        if(f.shed[i])continue;
        auto& g=def.patch[i];auto& u=f.point[i];auto& m=nodes[i];
        if(u.contact)u.contact=0;
        // The hinge line can reach the road before the surrounding sheet,
        // especially in a rollover. Include its current rise in both the
        // broad and exact contact tests even if this mode is sleeping.
        if(wake.rows[i].hood)m.position.z+=HoodPoint(g.at).position(f);
        bool dynamic=moving[i];
        if(!dynamic){
            spring+=u.elastic;
            if(!stationary[i]){
                damping+=.5*g.mass*norm2(m.velocity);
                u.velocity={};m.velocity={};
            }
            if(!count&&!mobile)continue;
            if(worker){
                if(clearPoint[i])continue;
            }else if(floor&&search==ContactSearch::Bounded&&
                     wake.rows[i].radius+stationaryReach<Site::Relief::cell){
                // If this fails, the exact floor test below will do its
                // own cell lookup. Avoid looking up that cell twice.
                auto arm=m.position-origin;
                if(pos.z+dot(arm,up)>nearbyTop+wake.rows[i].radius+stationaryReach&&norm2(arm)<maxArm2)continue;
            }else if(!stack&&outside(m.position,wake.rows[i].radius,stationaryReach))continue;
            if(stack){
                double reach=g.radius+margin+marginFlex;
                if(wake.rows[i].hood)reach+=dt*abs(HoodPoint(g.at).speed(f));
                if(abovePlates(m.position,reach)){
                    if(brittle(g.zone)&&(norm2(m.shift)>.0009||u.tear>0))u.tear=max(u.tear,uint8_t(100));
                    lower=min(lower,g.center.z-g.radius+m.shift.z);
                    continue;
                }
            }
            if(count==1&&objects[0].terrain&&!mobile){
                SurfaceHit candidate;
                if(!objects[0].hit(m.position,g.radius,margin+marginFlex,candidate))continue;
            }
            m.force={};
        }
        pass[included++]=uint16_t(i);
        // The loose-wheel path can apply this load earlier. Otherwise
        // clear it for every included point, even one first hit below.
        if(!loose)m.tyre={};

        double loss=g.damping;
        double advance=0.;
        bool cracked=brittle(g.zone)&&(norm2(m.shift)>.0009||u.tear>0);
        if(cracked){loss*=.42;u.tear=max(u.tear,uint8_t(100));}
        if(dynamic){
            auto& e=plan[i];
            if(!worker||!e.valid||cracked)react(i,e,cracked);
            advance=e.advance;loss=e.loss;
            if(e.yielded){
                u.permanent=e.set;
                u.work+=float(e.amount);
                plastic+=e.amount;
            }
            m.force-=e.anchor;
            if(g.root>=0)webForce[g.root]+=dot(g.web,e.anchor);
            u.elastic=float(e.stored);
            spring+=e.stored;
            // A folding fascia or reinforcement can trap the tyre before
            // the obstacle itself reaches the rim. Evaluate the individual
            // patches in the steered wheel frame. The tyre initially gives,
            // then the alloy wheel carries the load through its upright.
            if(wake.rows[i].casing){
                int index=(g.at.x<0?2:0)+int(g.at.y<0);
                auto& w=a.wheels[index];auto& h=hubs[index];
                V axial=axles[index];
                V local=m.position-origin-h.r;
                V radial=reject(local,axial);
                double length=norm(radial);
                double thickness=min(g.radius,.033);
                double across=dot(local,axial);
                double direction=front(index)?1.:-1.;
                V reference=g.center-hub0(index);
                double support=.407*smooth(.292,.415,direction*reference.x);
                if(!w.detached&&support>0&&length<w.rad+thickness&&abs(across)<.118+thickness&&length>.002){
                    // Signed distance to the rounded shoulder of the casing.
                    // The separated direction carries no contact force.
                    V along=radial/length,out=axial*sign(across);
                    double sideGap=abs(across)-.087,radialGap=length-(w.rad-.031);
                    V near=along*max(0.,radialGap)+out*max(0.,sideGap);
                    double gap=norm(near)+min(0.,max(radialGap,sideGap))-.031;
                    double depth=max(0.,thickness-gap);
                    V normal=unit(near,radialGap>sideGap?along:out);
                    double closing=dot(normal,h.tangent*w.dq+w.damage.complianceV-m.velocity);
                    double bottom=max(0.,depth-.077);
                    double force=support*(21700.*depth+196000.*bottom);
                    double dampingN=max(-force,support*closing*(41.*smooth(0.,.004,depth)+81.*smooth(.0,.019,bottom)));
                    V reaction=normal*(force+dampingN);
                    m.tyre+=reaction;
                    m.force+=reaction;
                    // This is an internal pair, so only its projection on
                    // the suspension coordinate enters the rigid solve.
                    h.suspension+=dot(reaction,h.tangent);
                    h.obstacle-=reaction;
                    if(force>1.)h.closing=max(h.closing,closing);
                    f.pinch[index]=max(f.pinch[index],min(.083,max(0.,support*depth*direction*normal.x)));
                }
            }
        }
        double effectiveMass=g.mass+dt*loss;
        m.velocity=(m.velocity*g.mass+m.force*dt)/effectiveMass;
        auto& response=detailRows[i];
        response.loss=loss;response.advance=advance;response.cracked=cracked;
        bool clear=worker&&plan[i].valid&&clearPoint[i]&&norm2(m.velocity)<sq(98.);
        response.candidate=stack||!dynamic||mobile||(!clear&&!outside(m.position,g.radius,margin+marginFlex+dt*norm(m.velocity)));
        if(response.candidate&&dynamic&&stack){
            double reach=g.radius+margin+marginFlex+dt*norm(m.velocity);
            if(wake.rows[i].hood)reach+=dt*abs(HoodPoint(g.at).speed(f));
            response.candidate=!abovePlates(m.position,reach);
        }
        if(!response.candidate)continue;
        // The global and local coordinates add at the contact point.
        // Local plasticity uses the co-moving support as its datum.
        m.position+=def.shape[i].sum(f.flex.x);
        response.flexRate=def.shape[i].sum(f.flex.v);
        if(g.zone==D::Hood)response.flexRate.z+=HoodPoint(g.at).speed(f);
        if(mobile){
            FaceConstraint c;
            auto& h=c.contact;
            if(!sled.sample(trolley,m.position,g.radius,margin+dt*(norm(m.velocity+response.flexRate)+norm(trolley.v)+12.),h))continue;
            V offset=m.position-origin-h.normal*g.radius;
            c.node=int(i);c.freeVelocity=v+cross(a.w,offset)+m.velocity+response.flexRate;
            c.compliance=dt/effectiveMass;
            Interface face(g,cracked,true,h.gap);
            c.k=face.k;c.hard=face.hard;c.knee=face.knee;c.viscous=face.c;
            c.mu=glazing(g.zone)?.19:trolley.crab()?.16:.333;
            contacts.push_back(c);
        }
    }
    if(mobile)trolley.solve(contacts,r,dt);
    if(foam>=0)s.barrierVelocity=compressFace(objects[foam],def,nodes,detailRows,{pass.data(),included},car,v,margin,dt);
    size_t cursor=0;
    for(size_t item=0;item<included;item++){
        size_t i=pass[item];
        bool dynamic=moving[i];
        auto& g=def.patch[i];auto& u=f.point[i];auto& m=nodes[i];
        const auto& response=detailRows[i];
        double loss=response.loss,advance=response.advance;
        double effectiveMass=g.mass+dt*loss;
        V relative=m.velocity,center=m.position;
        bool cracked=response.cracked;
        V lever=center-origin;
        V endCorrection{};
        int checked=response.candidate?count+int(mobile):0;
        for(int target=0;target<checked;target++){
            bool movingTarget=target==count;
            Target cart{sled.frame,{},Trolley::id,false};
            auto& o=movingTarget?cart:objects[target];
            SurfaceHit hit;
            Footprint footprint;
            V solution{};
            int belt=-1,rotor=-1;
            if(movingTarget){
                if(cursor==contacts.size()||contacts[cursor].node!=int(i))continue;
                auto& c=contacts[cursor++];
                solution=c.reaction;footprint=c.contact;
                hit={footprint.normal,footprint.gap};
            }else{
                if(single&&dot(separating,center)+plane>g.radius+margin+dt*96.)continue;
                if(!o.hit(center,g.radius,margin+dt*norm(relative+response.flexRate),hit,&belt))continue;
                if(o.prop){
                    V world=pos+r*(lever-hit.normal*g.radius);
                    footprint.velocity=footprint.rigid=r.inv(o.prop->vel(world));
                    footprint.invMass=o.prop->response(world,r*hit.normal);
                }
                if(belt>=0){
                    footprint.velocity=footprint.rigid=r.inv(a.bundles.velocity(o.slot,belt));
                    footprint.invMass=a.bundles.inverse(o.slot,belt,-(r*hit.normal));
                }
                if(o.plate>=0){
                    V world=pos+r*(lever-hit.normal*g.radius);
                    footprint.velocity=footprint.rigid=r.inv(a.bridges.velocity(o.plate,world));
                    footprint.invMass=tilt::inverseMass(o.plate,world,r*hit.normal);
                }else if(o.floor&&(a.shuttles.active||car.spec.road.track.enabled)){
                    V world=pos+r*(lever-hit.normal*g.radius);
                    rotor=rollers::slot(car.spec.road.track,world);
                    if(rotor>=0)footprint.velocity=footprint.rigid=r.inv(X*a.drums.velocity(rotor));
                    else if(a.shuttles.active)
                        footprint.velocity=footprint.rigid=r.inv(Y*a.shuttles.velocity(car.spec.road,world,a.clock));
                }
                if(o.foam&&s.barrierVelocity>0.){
                    double n=-dot(hit.normal,o.local.r.a);
                    if(n>0.)footprint.rigid=footprint.velocity=-hit.normal*(n*s.barrierVelocity);
                }
            }
            V normal=hit.normal;
            V offset=lever-normal*g.radius;
            V frameSpeed=v+cross(a.w,offset)+response.flexRate-footprint.velocity;
            V speed=frameSpeed+relative;
            double vn=dot(speed,normal);
            double depth=-hit.gap-vn*dt;
            if(!movingTarget&&depth<=0)continue;
            // Implicit series contact. The local mass and the section load
            // are included before computing this impulse. No velocity reset
            // of the car and no duplicate force from a rigid hull.
            Interface face(g,cracked,movingTarget,hit.gap);
            if(o.prop)face.yieldingObject(g,o.prop->m,hit.gap);
            double inverse=1./effectiveMass+footprint.invMass;
            const double blend=o.foam?faceWeight(g):1.;
            double force=movingTarget?dot(normal,solution):face.load(depth,vn,dt*inverse,dt,o.floor,blend);
            if(force<=0)continue;
            V slip=reject(speed,normal);
            // Smooth cylindrical steel has less tangential bite against
            // the side panels than it does on torn polymer and grilles.
            bool flank=g.at.x>.24&&g.at.x<2.39;
            double mu=glazing(g.zone)?.19:o.floor?.47:o.prop?.33:belt>=0?.58:o.round?(flank?.15433:.272):g.zone==D::Nose?.273:.106;
            V tangent=-slip*min(effectiveMass*.77/dt,mu*force/sqrt(norm2(slip)+.0225));
            if(movingTarget)tangent=solution-normal*force;
            V reaction=normal*force+tangent;
            def.shape[i].add(globalLoad,reaction);
            if(g.zone==D::Hood)hood.add(f,g.at,reaction.z);
            relative+=reaction*(dt/effectiveMass);
            if(o.foam)endCorrection+=normal*((1.-blend)*force*dt/effectiveMass);
            loads.add(reaction,offset);
            V point=pos+r*offset;
            V impulse=reaction*dt;
            if(o.foam)s.barrierWork-=dot(impulse,footprint.rigid);
            V rigidSpeed=v+cross(a.w,offset)-footprint.rigid;
            // Evaluate work at the midpoint velocity of the freely
            // moving object, including its angular acceleration.
            if(o.prop)rigidSpeed-=.5*r.inv(o.prop->change(point,-(r*impulse)));
            if(!o.floor&&g.zone!=D::Mirror){
                if(g.at.x>2.36&&normal.x<-.5)
                    fore+=V{1.,max(0.,rigidSpeed.x),g.at.y}*(-normal.x*force*dt);
                if(g.at.x>-.23&&g.at.x<2.96&&normal.y*g.at.y<-.36)
                    lateral+=V{1.,max(0.,sign(g.at.y)*rigidSpeed.y),g.at.y}*(abs(normal.y)*force*dt);
            }
            double work=-dot(rigidSpeed,impulse);
            f.external+=work;f.normalWork-=dot(rigidSpeed,normal)*force*dt;
            f.shearWork-=dot(rigidSpeed,tangent)*dt;
            // Integrate friction along the step that is actually taken.
            // The pre-solve slip also contains recoverable motion stopped
            // by the stick impulse, which does not traverse the surface.
            double rubbing=max(0.,-dot(frameSpeed+relative,tangent)*dt);
            s.frictionWork+=rubbing;
            s.impulse+=force*dt;s.externalImpulse+=r*impulse;
            if(o.plate>=0)a.bridges.react(o.plate,point,r*impulse);
            if(rotor>=0)a.drums.react(rotor,(r*impulse).x);
            if(belt>=0)a.bundles.react(o.slot,belt,-(r*impulse));
            if(o.prop)o.prop->pressed(point,-(r*impulse),r*normal,-hit.gap,force*dt,-vn,center.y);
            if(o.floor)s.groundImpulse+=r*impulse;
            s.externalMoment+=cross(point,r*impulse);
            if(o.id==0)s.wall.add(point.y-site().objects[0].center.y,point.z,-(r*impulse).x,.87*g.radius);
            if(o.id==2){
                s.pole.add(point-site().objects[2].center.flat(),r*impulse,force*dt,.87*g.radius);
                if(i<size_t(def.outer)&&force>150.)
                    f.impressions[i].press(normal,o.local.r.c,center-g.center);
            }
            if(!f.hit()){
                f.firstNode=int(i);f.contactTime=a.clock;f.speed=norm(a.v);
                f.angle=std::atan2(abs(v.y),v.x);
                f.first=g.at;f.normal=normal;f.object=o.id;f.approach=v;
                f.axis=o.local.r.c;f.center=o.local.p;
            }
            if(newEpisode){
                f.episodeTime=a.clock;f.episodeSpeed=norm(a.v);
                f.episodeAngle=std::atan2(abs(v.y),v.x);
                f.episodeAt=g.at;f.episodeNormal=normal;
                f.episodeObject=o.id;f.episodeNode=int(i);
                f.strikes[f.episodes%f.strikes.size()]={a.clock};
                ++f.episodes;newEpisode=false;
            }
            if(force>strongest){
                strongest=force;
                if(force>s.impact){s.lastHit=point;s.hitNormal=r*normal;s.lastObject=o.id;s.lastNode=-1;}
            }
            if(!u.pressure)f.touched++;
            u.impulse+=float(force*dt);
            if(force>u.peakLoad){
                u.peakLoad=float(force);
                u.tool=movingTarget?Counterface::Honeycomb:o.prop?Counterface::Loose:o.floor?Counterface::Ground:
                       o.foam?Counterface::Foam:o.round?Counterface::Pole:Counterface::Barrier;
                bool alongside=g.at.x>-.42&&g.at.x<3.12;
                bool top=g.zone==D::Hood||g.zone==D::RoofGlass||g.zone==D::Lid;
                V motion=reject(frameSpeed+relative,normal);
                double dx=top?motion.y:alongside?motion.x:motion.y;
                double dy=top?motion.x:motion.z;
                u.streak=uint8_t(int(std::round(std::atan2(dy,dx)*(256./pi)))&255);
                u.poleMM=0;
                if(o.round){
                    V axis=o.local.p+o.local.r.c*dot(center-o.local.p,o.local.r.c);
                    if(belt>=0)axis+=o.local.r*o.rubber->belts[belt].at;
                    u.poleMM=int16_t(clamp(std::round(1000.*(alongside?axis.x:axis.y)),-32767.,32767.));
                }
            }
            u.pressure=max(u.pressure,uint8_t(max(1,int(level(force/5700.)))));
            u.contact=uint8_t(max(1,int(level(force/4400.))));
            u.rubbing+=float(rubbing);
            u.scrape=level(u.rubbing/45.);
            currentImpulse+=impulse;
            centroid+=offset*force;meanNormal+=normal*force;
            f.load+=force;
            s.noise+=norm(slip)*force;
            double normalRate=o.prop?vn+force*dt*inverse:vn+blend*force*dt/effectiveMass;
            damping+=face.c*sq(normalRate)*dt;
            spring+=face.energy(-hit.gap-dt*normalRate);
            dynamic=true;
        }
        if(!dynamic){lower=min(lower,g.center.z-g.radius+m.shift.z);continue;}
        damping+=loss*norm2(relative)*dt;
        if(norm2(relative)>sq(f.fastest))f.fastest=norm(relative);
        if(norm2(relative)>sq(95.))relative=cap(relative,95.);
        // Signed work crossing from the frame to the wheel, its casing and
        // linkage. This includes rebound. Upright set has a separate ledger.
        f.tyreWork-=dot(m.tyre,relative)*dt;
        m.shift+=(relative-endCorrection)*dt;
        u.velocity=Local(relative);u.displacement=Local(m.shift);
        lower=min(lower,g.center.z-g.radius+m.shift.z);
        // Ignore sub-millimetre chatter at the edge of the active set
        // when deciding whether the last significant motion has settled.
        if(norm2(m.shift)>sq(.001)||norm2(relative)>sq(.13))
            maxVel=max(maxVel,norm2(relative));
        modal+=.5*g.mass*norm2(relative);
        if(norm2(m.shift)>.000016)damageComponent(car,int(i),g,u,m.shift,advance);
    }
    for(int k=0;k<a.driven.count;++k)if(props[k]){
        looseTires(car,hubs,*props[k],dt);
        props[k]->commit(a.markers,a.driven.faces[k],a.clock,dt);
    }
    if(active||f.load>0){
        for(int j=0;j<2;++j){
            auto& w=f.web[j];
            double work=w.step(webForce[j],dt,delta,spring,modal,damping);
            if(work>0.){
                plastic+=work;
                double weight=0.;
                for(int i:def.webbing[j])weight+=norm2(def.patch[i].web)*f.point[i].elastic;
                if(weight>0.)for(int i:def.webbing[j])
                    f.point[i].work+=float(work*norm2(def.patch[i].web)*f.point[i].elastic/weight);
            }
            maxVel=max(maxVel,sq(w.v));
        }
        f.flex.step(globalLoad,car.sprung.kg,dt,spring,modal,damping);
        if(pressed)for(int j=0;j<nFlex;++j)f.tyreWork-=wheelLoad[j]*(f.flex.x[j]-startFlex[j]);
        roofEdges(f,def,a.clock);
        attachments(car,def);
        Cooler::Grid core;
        for(int i=0;i<int(core.size());i++)
            core[i]=def.patch[def.cooling+i].at+pg::travel(f,def.cooling+i);
        s.cooler.inspect(core);
        f.lower=lower-marginFlex;
        if(!f.moves(Panel::Hood))hood.step(f,dt,modal,damping,maxVel);
    }
    if(foam>=0)s.barrierCrush=min(1.38,s.barrierCrush+s.barrierVelocity*dt);
    if(mobile&&f.load>0){
        // A cell can support several patches in one substep. Integrate the
        // reaction at the displaced face after all of them have contributed.
        // Its share of interface work belongs to the trolley.
        double delivered=0;
        for(auto& c:trolley.cells)delivered+=c.v*c.load*dt;
        f.external-=delivered;f.normalWork-=delivered;
    }
    decay(f,dt);
    if(f.load>0){
        auto& current=f.strikes[(f.episodes-1)%f.strikes.size()];
        current.impulse+=f.load*dt;current.peak=max(current.peak,f.load);
        double gap=a.clock-f.lastTime;
        f.lastTime=a.clock;
        if(gap>.11){f.shunt=0;f.impulseVector={};f.recentImpulse={};f.frontPulse={};f.sidePulse={};}
        f.frontPulse+=fore;f.sidePulse+=lateral;
        f.recentImpulse+=currentImpulse;
        f.quiet=0;f.awake=1;
        s.contact+=f.load;s.impact=max(s.impact,strongest);
        f.peakLoad=max(f.peakLoad,f.load);
        f.impulse+=f.load*dt;f.impulseVector+=currentImpulse;
        f.plane=origin+centroid/f.load;
        f.shunt=max(f.shunt,norm(f.impulseVector)/(car.sprung.kg+spec::wheelMass*4));
        s.peakForce=max(s.peakForce,s.contact);s.hitPeak=max(s.hitPeak,s.contact);
        f.pulse=f.load/(gravity*(car.sprung.kg+spec::wheelMass*4));
        if(f.load>68300)release(car,21+min(2,max(0,f.episodes-1)),Fragment::Paint,f.plane,-unit(meanNormal));
    }else if(f.awake){
        if(pressed)f.quiet=0.;else f.quiet+=dt;
        if((maxVel<sq(.018)&&f.quiet>.055)||f.quiet>.42){
            f.awake=0;f.flex={};
            for(auto& w:f.web)w.v=0.;
            for(size_t i=0;i<n;i++)f.point[i].velocity={};
        }
    }
    s.crushWork+=plastic+fracture;s.damperWork+=damping;
    f.work+=plastic;f.loss+=damping;f.ruptureWork+=fracture;
    if(active||f.load){f.spring=spring;f.modal=modal;}
    s.springEnergy+=f.spring;
    for(int k=0;k<int(Pane::Count);k++)if(f.panes[k].intensity>.42&&f.debris[k].type==Fragment::None){
        V p=f.panes[k].start;
        V normal=k<4?V{0.,double(sign(p.y)),.23}:k==4?V{.56,0,.82}:k==6?V{-.56,0,.82}:Z;
        release(car,k,k==int(Pane::Rear)?Fragment::Window:Fragment::Glazing,p,normal);
    }
    deploy(car);
}
double indentation(const Structure& s,Zone zone,int side){
    const auto& f=s.impactFrame;
    if(!f.hit())return 0;
    const auto& def=frameDef();
    double depth=0;
    for(size_t i=0;i<def.patch.size();i++){
        auto& g=def.patch[i];
        if(g.zone!=zone||(side!=0&&sign(g.at.y)!=side))continue;
        depth=max(depth,norm2(contactTravel(f,i)));
    }
    return sqrt(depth);
}
CrushReadout survey(const Structure& s,bool exteriorOnly){
    CrushReadout data;
    const auto& f=s.impactFrame;if(!f.hit())return data;
    const auto& def=frameDef();
    int n=exteriorOnly?def.outer:int(def.patch.size());
    data.failed=f.broken;data.energy=f.work+f.ruptureWork;
    for(int i=0;i<n;i++){
        if(!f.visible(i))continue;
        auto& g=def.patch[i];auto& m=f.point[i];V u=contactTravel(f,i);
        double travel=norm(u);
        data.permanent=max(data.permanent,norm(plasticSet(f,i)));
        if(travel>data.peak){
            data.peak=travel;data.node=i;data.at=g.at;data.delta=u;data.axis=g.normal;
        }
        if(travel>.025)data.area+=sq(g.radius*1.72);
        if(m.pressure)data.local=max(data.local,-dot(u,g.normal));
    }
    return data;
}
}
