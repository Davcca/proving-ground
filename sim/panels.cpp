#include "panels.hpp"
#include <bit>
#include <stdexcept>
namespace pg {
namespace {
Panel carrier(const PatchDef& g){
    using P=Panel;
    int side=int(g.at.y<0),door=doorOf(g.zone,g.at);
    if(door>=0)return P(1+door);
    switch(g.zone){
        case Zone::Hood:return P::Hood;
        case Zone::Lid:return P::Deck;
        case Zone::Nose:return P::Nose;
        case Zone::Apron:return P::Tail;
        case Zone::Wing:return side?P::RightWing:P::LeftWing;
        case Zone::Lamp:return side?P::RightLight:P::LeftLight;
        case Zone::TailLamp:
            if(g.at.x>-.666)return P::Shell;
            return side?P::RightTail:P::LeftTail;
        default:return P::Shell;
    }
}
}
V PanelProbe::position(const ImpactFrame& f)const{
    // On a torn cover the two sides can be hundreds of mm apart. A
    // weighted average across that opening invents contact points in
    // the middle of a pole. Keep the nearest sample, then fade out
    // neighbours as the distance between their material points grows.
    V p=at;
    V first=f.point[nodes[0]].displacement;
    double removed=0.;
    for(size_t j=0;j<nodes.size();j++){
        V u=f.point[nodes[j]].displacement;
        double w=weight[j];
        if(norm2(u-first)>sq(.024)){
            auto& d=frameDef();
            V v=d.patch[nodes[j]].at-d.patch[nodes[0]].at;
            double rest=norm(v);
            w*=1.-smooth(sq(.024+1.23*rest),sq(.063+1.37*rest),norm2(v+u-first));
        }
        p+=u*w;removed+=weight[j]-w;
    }
    if(removed>0.)p+=(p-at)*(removed/(1.-removed));
    return p;
}
void assemblePanels(FrameDef& d){
    for(int i=0;i<int(d.patch.size());i++){
        auto id=carrier(d.patch[i]);
        d.part.push_back(id);
        d.parts[int(id)].nodes.push_back(uint16_t(i));
    }
    for(int k=0;k<int(d.links.size());k++){
        auto& e=d.links[k];auto p=d.part[e.a],q=d.part[e.b];
        if(p==q){
            if(p!=Panel::Shell&&!discrete(e.kind)){
                // A door corner draws out locally before the next pressing
                // picks up the load. Bound draw by the less ductile stock
                // on the joint and by the effective tearing strain.
                double draw=.035;
                if(isDoor(p)||cover(p)){
                    auto duct=[&](int i){return stock(section(d.patch[i].zone).stock).ductility;};
                    draw=clamp(.8*min({duct(e.a),duct(e.b),e.breakPoint}),.035,cover(p)?.215:.185);
                }
                double extra=clamp(e.tension/e.k,draw*e.length,max(draw,.142)*e.length);
                d.parts[int(p)].sheet.push_back({e.a,e.b,e.length+extra,e.length*1.04,k});
            }
            continue;
        }
        d.parts[int(p)].boundary.push_back(uint16_t(k));
        d.parts[int(q)].boundary.push_back(uint16_t(k));
    }
    // Sample the returns and lips of the actual detailed assembly as
    // well as its pressure skin. This is purely geometric. In particular,
    // an inner door card does not get a second set of modal masses.
    static constexpr struct Point {int16_t id,x,y,z;} cloud[]={
#include "panel_shapes.inc"
    };
    for(auto g:cloud){
        auto& b=d.parts[g.id];
        auto& probe=b.outline.emplace_back();
        probe.at=V{double(g.x),double(g.y),double(g.z)}*.001;
        std::array<double,8> r;
        r.fill(1.e10);
        for(int k:b.nodes){
            double distance=norm2(probe.at-d.patch[k].at);
            if(distance>=r.back())continue;
            size_t j=r.size()-1;
            while(j&&r[j-1]>distance){r[j]=r[j-1];probe.nodes[j]=probe.nodes[j-1];--j;}
            r[j]=distance;probe.nodes[j]=uint16_t(k);
        }
        double sum=0.,least=r[0];
        for(auto& q:r)sum+=q=std::exp((least-q)/.006);
        for(size_t k=0;k<r.size();k++)probe.weight[k]=float(r[k]/sum);
    }
    for(int i=1;i<panelCount;i++){
        auto id=Panel(i);double s=panelSide(id);
        auto& b=d.parts[i];
        if(b.nodes.empty())throw std::runtime_error("Panel has no pressure surface");
        if(!b.sheet.empty()){
            // The lid wraps around a separate lamp unit. At both outboard
            // tips a sample otherwise only touches the neighbouring lamp.
            for(int site:b.nodes){
                bool joined=false;
                for(int k:d.adjacency[site]){
                    auto& e=d.links[k];
                    if(d.part[e.a]==id&&d.part[e.b]==id){joined=true;break;}
                }
                if(joined)continue;
                V from=d.patch[site].at;
                for(int node:b.nodes)if(node!=site){
                    double span=norm(d.patch[node].at-from);
                    if(span<.175)b.sheet.push_back({site,node,span*1.09,span*1.04});
                }
            }
        }
        b.area=isDoor(id)?.993:id==Panel::Hood?1.185:id==Panel::Deck?.815:
               cover(id)?.725:wing(id)?.432:i<13?.074:.052;
        b.thickness=isDoor(id)?.058:lightUnit(id)?.049:cover(id)?.023:.014;
        b.out=unit(isDoor(id)||wing(id)?Y*s:id==Panel::Hood?V{.19,0,1.}:
            id==Panel::Deck?V{-.48,0,.7}:cover(id)?(id==Panel::Nose?X:-X):V{i<13?.68:-.61,.59*s,.22});
        auto socket=[&](int slot,int k,int point){
            auto& e=d.links[k];int other=e.a==point?e.b:e.a;
            if(e.a!=point&&e.b!=point)throw std::runtime_error("Invalid panel socket");
            b.sockets[slot]={point,other,k,e.tension,e.breakPoint};
        };
        if(isDoor(id)||id==Panel::Hood){
            for(int j=0;j<3;j++){
                int k=d.closures[i-1][j];
                auto& e=d.links[k];
                socket(j,k,d.part[e.a]==id?e.a:e.b);
            }
        }else if(int group=mountGroup(id);group>=0){
            for(int j=0;j<mountsOn(id);j++){
                auto& a=d.assemblies[group+j/3];
                socket(j,a.link[j%3],a.pickup[j%3]);
            }
        }else{
            // The deck and fenders have distributed flanges in the shell
            // model. Measure opening across selected fastener stations,
            // without doubling the stiffness of the pressings below.
            auto flange=[&](int slot,V at,Zone backing,double strength,double reach){
                int site=-1,anchor=-1;double a=100.,c=100.;
                for(int k:b.nodes){
                    double x=norm2(d.patch[k].at-at);
                    if(x<a){site=k;a=x;}
                }
                for(size_t k=d.outer;k<d.patch.size();k++)if(d.patch[k].zone==backing){
                    double x=norm2(d.patch[k].at-at);
                    if(x<c){anchor=int(k);c=x;}
                }
                if(anchor<0||site<0)throw std::runtime_error("Flange missing its support");
                b.sockets[slot]={site,anchor,-1,strength,reach};
            };
            if(wing(id)){
                flange(0,{2.41,.84*s,.80},Zone::APost,2710.,.044);
                flange(1,{2.41,.88*s,.28},Zone::Sill,2280.,.048);
                flange(2,{2.816,.67*s,.865},Zone::Tower,1820.,.055);
                flange(3,{3.345,.619*s,.74},Zone::UpperRail,1580.,.045);
            }else{
                flange(0,{-.465,.488,1.08},Zone::RearShelf,11300.,.074);
                flange(1,{-.465,-.488,1.08},Zone::RearShelf,11300.,.074);
                flange(2,{-.908,0,.679},Zone::EndPanel,5430.,.050);
            }
        }
    }
}

Mass carriedMass(const Load& l,const ImpactFrame& f){
    Mass body=ledger(l);
    if(!f.moving)return body;
    V first=body.center*body.kg;
    M aboutOrigin=body.inertia+parallel(body.center,body.kg);
    for(int i=1;i<panelCount;i++)if(f.moves(Panel(i))){
        auto& p=f.parts[i];double m=panelMass(Panel(i));
        first-=p.center*m;
        aboutOrigin=aboutOrigin-(p.inertia+parallel(p.center,m));
        body.kg-=m;
    }
    body.center=first/body.kg;
    body.inertia=aboutOrigin-parallel(body.center,body.kg);
    body.inverse=body.inertia.inverse();
    return body;
}
void resetMass(Car& c){
    // Changing the sprung mass datum cannot move a hub, the driver, a
    // flying part or any point of the body by even one simulation step.
    auto& a=c.state;
    auto reduced=carriedMass(c.spec.load,a.shell.impactFrame);
    V r=reduced.center-c.sprung.center;
    a.v+=a.body.r*cross(a.w,r);
    a.body.p+=a.body.r*r;
    c.sprung=reduced;
    c.massMask=a.shell.impactFrame.moving;
}
void relocatePanels(Car& c,Pose old){
    auto& f=c.state.shell.impactFrame;
    if(!f.moving)return;
    resetMass(c);
    // A tow carries the parts still on their hinges. Loose pieces remain
    // where they landed. Servicing or restarting restores the whole car.
    Pose base=c.frame();
    for(int i=1;i<panelCount;i++)if(auto& p=f.parts[i];p.moving&&p.pinned){
        if(onTrunk(Panel(i))&&f.parts[int(Panel::Deck)].free)continue;
        p.pose=base*Pose{old.local(p.pose.p),old.r.transpose()*p.pose.r};
        p.v=c.state.v+cross(base.r*c.state.w,p.pose.p-c.state.body.p);
        p.momentum=p.pose.r*(p.inertia*p.pose.r.inv(base.r*c.state.w));
    }
}
V worldPatch(const ImpactFrame& f,int i,Pose frame){
    const auto& d=frameDef();
    V p=d.patch[i].at+contactTravel(f,i);
    if(f.shed[i]==ImpactFrame::independent){
        const auto& m=f.parts[int(d.part[i])];
        return m.pose*(p-m.center);
    }
    return frame*p;
}
namespace parts {
Carrier::Carrier(Car& c):car(c),frame(c.frame()),mass(c.sprung.kg){
    auto& a=car.state;
    V first{};
    M inertia=a.body.r*c.sprung.inertia*a.body.r.transpose();
    for(int i=0;i<4;i++)if(!a.wheels[i].detached){
        V r=c.hub(i)-a.body.p;
        first+=r*spec::wheelMass;
        inertia=inertia+parallel(r,spec::wheelMass);
        mass+=spec::wheelMass;
    }
    V r=first/mass;
    com=a.body.p+r;
    inverse=(inertia-parallel(r,mass)).inverse();
}
void snap(State& a,Panel id,int j){
    auto& f=a.shell.impactFrame;
    auto& p=f.parts[int(id)];
    if(p.failed&(1u<<j))return;
    p.failed|=1u<<j;
    p.pins[j].torn=a.clock;
    p.pinned&=~(1u<<j);
    auto& b=frameDef().parts[int(id)].sockets[j];
    if(b.link>=0&&f.failure[b.link]!=255){
        f.failure[b.link]=255;
        f.broken++;
    }
    if(int group=mountGroup(id);group>=0){
        auto& m=f.mounts[group+j/3];
        m.mask|=1u<<(j%3);
        if(!m.brokenAt[j%3])m.brokenAt[j%3]=a.clock;
        if(!m.opened)m.opened=a.clock;
        if(m.mask==7)m.loss=1.f;
    }
    if(isDoor(id)||id==Panel::Hood){
        auto& bolt=f.closures[(int(id)-1)*3+j];
        if(!bolt.released)bolt.released=a.clock;
    }
    if(p.moving&&!p.pinned&&!p.free){
        p.free=a.clock;
        p.velocityAtRelease=p.v;
        p.spinAtRelease=p.spin();
    }
}
namespace {
void observe(Car& c,Panel id){
    auto& a=c.state;auto& f=a.shell.impactFrame;
    auto& d=frameDef();auto& b=d.parts[int(id)];auto& p=f.parts[int(id)];
    for(int j=0;j<mountsOn(id);j++){
        auto& u=b.sockets[j];auto& pin=p.pins[j];
        if(p.failed&(1u<<j)){pin.force=0.;continue;}
        V delta=V(f.point[u.pickup].displacement)-V(f.point[u.support].displacement);
        if(u.link>=0){
            pin.slip=max(pin.slip,norm(delta));
            const auto& link=d.links[u.link];
            V strain=delta*(u.pickup==link.b?1.:-1.)-f.folds[u.link].get();
            pin.force=norm(strain)*link.k*(1.-f.failure[u.link]/255.);
            pin.peak=max(pin.peak,pin.force);
            if(f.failure[u.link]==255)snap(a,id,j);
        }else{
            double separation=dot(delta,b.out);
            // A jammed panel bears on the flange in compression. Opening
            // and in-plane shear can instead pull a bolt through the skin.
            double slip=sqrt(.70*norm2(delta)+.3*sq(separation)-
                             .87*sq(min(0.,separation)));
            pin.slip=max(pin.slip,slip);
            pin.force=min(1.,slip/(.27*u.travel))*u.strength;
            pin.peak=max(pin.peak,pin.force);
            if(slip>u.travel*c.spec.yield)snap(a,id,j);
        }
    }
    auto mask=p.failed;
    if(!mask)return;
    bool move=hinged(id)?(mask&4)||std::popcount(mask)>1:
        cover(id)?((mask&7)==7||(mask&56)==56||std::popcount(mask)>=4):
        std::popcount(mask)>=2;
    if(move&&!(f.waiting&panelBit(id))){
        f.waiting|=panelBit(id);p.lastPressure=a.clock;
    }
}
V at(const ImpactFrame& f,int i){return frameDef().patch[i].at+contactTravel(f,i);}
void handoff(Car& c,Panel id,bool opening=false){
    auto& a=c.state;auto& s=a.shell;auto& f=s.impactFrame;
    const auto& d=frameDef();const auto& b=d.parts[int(id)];
    auto& p=f.parts[int(id)];
    double kg=panelMass(id);
    // Project the patch velocities onto the six rigid modes of the
    // CURRENT crumpled shape. The pressure masses are numerical modal
    // masses. Normalize the rigid projection to the assembly's own mass.
    V v{},center{},L{},normal{},pressure{};
    double springback=0;
    double kinetic=0.,elastic=0.,weight=0.;
    for(int i:b.nodes)if(!f.shed[i]){
        auto& u=f.point[i];double dm=d.patch[i].mass;
        v+=V(u.velocity)*dm;
        center+=at(f,i)*dm;
        weight+=dm;
        kinetic+=.5*dm*norm2(u.velocity);
        elastic+=u.elastic;
        // Elastic distortion in the patch-to-foundation path is stored
        // between the assembly and the rest of the car. Internal link
        // stresses alone cannot accelerate a free assembly.
        V dir=d.patch[i].normal;
        double opening=dot(V(u.permanent)-V(u.displacement),dir);
        double recover=min(double(u.elastic),.5*d.patch[i].k*sq(max(0.,opening)));
        springback+=recover;normal+=dir*recover;pressure+=at(f,i)*recover;
    }
    if(weight<=0){f.waiting&=~panelBit(id);return;}
    v=v/weight;center=center/weight;
    M inertia=M{}*(kg*sq(max(.042,b.thickness)));
    for(int i:b.nodes)if(!f.shed[i]){
        auto& u=f.point[i];
        V r=at(f,i)-center;
        double dm=kg*d.patch[i].mass/weight;
        p.radius=max(p.radius,norm(r)+b.thickness);
        inertia=inertia+parallel(r,dm);
        L+=cross(r,V(u.velocity)-v)*dm;
        for(int k:d.adjacency[i]){
            elastic+=f.strainEnergy[k];f.strainEnergy[k]=0.f;
        }
        u.displacement=travel(f,i);u.velocity={};u.elastic=0;u.contact=0;
        f.shed[i]=ImpactFrame::independent;
    }
    if(id==Panel::Hood){
        for(int j=0;j<17;j++){
            auto& h=f.hood[j];
            kinetic+=.5*Bonnet::mass*sq(h.speed);
            elastic+=.5*2250.*sq(h.rise-h.set);
            if(j)elastic+=.5*Bonnet::lateral*sq(f.hood[j-1].rise-h.rise);
            h.speed=h.thrust=h.contact=0.;
        }
    }
    p.moving=max(a.clock,1.e-9);
    for(auto& q:b.outline)p.radius=max(p.radius,norm(q.position(f)-center)+.02);
    p.center=center;p.inertia=inertia;p.inverse=inertia.inverse();
    Pose body=c.frame();
    p.pose={body*center,body.r};
    p.v=a.v+body.r*cross(a.w,center-c.sprung.center);
    p.momentum=body.r*(inertia*a.w);
    p.pinned=mountMask(id)&~(p.failed|p.withdrawn);
    for(int j=0;j<mountsOn(id);j++){
        const auto& u=b.sockets[j];auto& pin=p.pins[j];
        V pivot=at(f,u.pickup);
        if(isDoor(id)&&j<2){
            // The pin axis is outboard of the inner reinforcement row.
            // Keep the bracket offset as the door pressing bends.
            double s=panelSide(id);
            bool front=id<=Panel::RightFront;
            V base=front?V{2.307,.856*s,.385}:V{1.174,.879*s,.370};
            V axis=front?V{-.022,-.051*s,1.}:V{-.072,-.037*s,1.};
            pivot=base+axis*(j==0?.322:0.)+contactTravel(f,u.pickup);
        }else if(opening&&p.withdrawn&&j<2){
            // The folding linkage is intact. Use its operating centre,
            // with the bracket offset carried by the underlying metal.
            pivot=lids::axle(id,j?-1:1)+contactTravel(f,u.pickup);
        }
        pin.part=pivot-center;
        pin.anchor=pivot-at(f,u.support);
        pin.force=0.;
    }
    // A surviving hinge is a real connection. A failed joint conducts
    // neither tension nor damping to the original body in subsequent hits.
    // Operating the latch unloads the flange reversibly. Shed points
    // already suspend these links until the sheet is seated again.
    if(!opening)for(int k:b.boundary)if(f.failure[k]!=255){
        // A clip picked up by the neighbouring part (such as the
        // offside light attached to the good end of a fascia) retains
        // its own load history. It is not a torn sheet edge.
        if(discrete(d.links[k].kind))continue;
        f.failure[k]=255;f.broken++;
    }
    f.moving|=panelBit(id);
    f.waiting&=~panelBit(id);
    resetMass(c);
    Carrier chassis(c);
    // Recoil is paid for by the modal kinetic and recoverable spring
    // energy carried by this patch set. Pure translations and rotations
    // of an undisturbed body impart no separating velocity.
    Body piece(id,f);
    V impulse=body.r*v*kg,torque=body.r*L;
    p.recovered=springback*(cover(id)?.34:lightUnit(id)?.19:.12);
    if(p.recovered>1.e-6){
        V direction=body.r*unit(normal,b.out);
        double current=dot(impulse,direction);
        double gain=sqrt(sq(current)+2.*p.recovered*kg)-abs(current);
        V j=direction*gain;
        impulse+=j;
        torque+=cross(body.r*(pressure/springback-center),j);
    }
    double budget=kinetic+p.recovered;
    V r=p.pose.p-chassis.com;
    V spin=cross(r,impulse)+torque;
    double need=.5*(norm2(impulse)*(1./kg+1./chassis.mass)+dot(torque,piece.inverse*torque)+
                     dot(spin,chassis.inverse*spin));
    double fraction=need>budget?sqrt(budget/need):1.;
    impulse*=fraction;torque*=fraction;
    piece.apply(p.pose.p,impulse,torque);
    chassis.apply(p.pose.p,-impulse,-torque);
    p.energy=need*sq(fraction);
    f.carriedEnergy+=p.energy;
    double lost=max(0.,kinetic-p.energy);
    double broken=max(0.,elastic-max(0.,p.energy-kinetic));
    f.modal=max(0.,f.modal-kinetic);f.spring=max(0.,f.spring-elastic);
    f.loss+=lost;s.damperWork+=lost;
    f.ruptureWork+=broken;s.crushWork+=broken;
    s.springEnergy=max(0.,s.springEnergy-elastic);
    if(!p.pinned){
        p.free=p.moving;p.velocityAtRelease=p.v;p.spinAtRelease=p.spin();
        if(lightUnit(id)){
            auto& loom=f.mounts[mountGroup(id)];
            if(!loom.disconnected)loom.disconnected=a.clock;
        }
    }
}
} // namespace
} // namespace parts

bool unlatch(Car& c,Panel id,double opening){
    if(!hinged(id))return false;
    auto& a=c.state;auto& f=a.shell.impactFrame;
    auto& p=f.parts[int(id)];
    if(p.jammed(id)||f.waiting&panelBit(id))return false;
    uint32_t transfer=panelBit(id);
    if(p.moving){
        if(!p.withdrawn||p.checkBreak)return false;
        p.closing^=1;
    }else{
        p.withdrawn=4;
        parts::handoff(c,id,true);
        if(!p.moving){p.withdrawn=0;return false;}
        if(id==Panel::Deck)for(Panel light:{Panel::LeftTail,Panel::RightTail}){
            if(f.moves(light))continue;
            parts::handoff(c,light,true);
            if(f.moves(light))transfer|=panelBit(light);
        }
    }
    if(opening>0.){
        // A pre-opened specimen is set up before the first launch tick.
        // Its test speed and the carrier velocity are the same.
        Pose body=c.frame();
        V base=p.pins[1].part;
        V axis=unit(p.pins[0].part-base)*(isDoor(id)?-panelSide(id):id==Panel::Hood?-1:1);
        p.lift=p.angle=clamp(opening,0.,isDoor(id)?1.126:id==Panel::Hood?lids::frontLimit:lids::rearLimit);
        for(uint32_t bits=transfer;bits;bits&=bits-1){
            auto& m=f.parts[std::countr_zero(bits)];
            m.pose.r=body.r*rotation(axis*p.angle);
            V arm=&m==&p?base:base+p.center-m.center;
            m.pose.p=body*(base+p.center)-m.pose.r*arm;
            m.v=a.v+cross(a.body.r*a.w,m.pose.p-a.body.p);
            m.momentum=m.pose.r*(m.inertia*m.pose.r.inv(a.body.r*a.w));
        }
        if(id==Panel::Deck&&p.angle==lids::rearLimit)p.handle=max(a.clock,1.e-9);
    }else p.handle=max(a.clock,1.e-9);
    return true;
}
void latch(Car& c,Panel id){
    auto& f=c.state.shell.impactFrame;
    auto& p=f.parts[int(id)];
    if(!p.withdrawn||p.failed||p.pinned!=3)return;
    auto before=c.metrics();
    auto seat=[&](Panel part){
        for(int k:frameDef().parts[int(part)].nodes)if(f.shed[k]==ImpactFrame::independent){
            f.shed[k]=0;
            f.point[k].displacement=V(f.point[k].displacement)-frameDef().shape[k].sum(f.flex.x);
        }
        f.moving&=~panelBit(part);
        f.parts[int(part)]={};
    };
    if(id==Panel::Deck)for(Panel light:{Panel::LeftTail,Panel::RightTail}){
        // Never respawn a lost unit or mend a failed bolt. A damaged
        // one keeps solving against the now stationary deck pickups.
        auto& m=f.parts[int(light)];
        if(m.moving&&m.pinned==7&&!m.failed&&m.work<.01)seat(light);
    }
    seat(id);
    resetMass(c);
    auto after=c.metrics();
    V impulse=before.momentum-after.momentum;
    parts::Carrier body(c);
    body.apply(body.com,impulse,before.angular-after.angular-cross(body.com,impulse));
}

void advancePanels(Car& car,double dt){
    auto& a=car.state;auto& f=a.shell.impactFrame;
    if(f.moving)parts::step(car,dt);
    if(!f.awake&&!f.waiting)return;
    for(int i=1;i<panelCount;i++){
        auto id=Panel(i);
        if(f.moves(id))continue;
        parts::observe(car,id);
        if(!(f.waiting&panelBit(id)))continue;
        auto& p=f.parts[i];
        // Failed clips do not make a loaded panel disappear between a
        // barrier and its backing. Maintain distributed compressive load
        // until unloading, then transfer the intact crumpled island.
        if(f.load>0.){
            bool pressure=false;
            for(int k:frameDef().parts[i].nodes)if(f.point[k].contact>0){pressure=true;break;}
            if(pressure)p.lastPressure=a.clock;
            if(a.clock-p.lastPressure<.008||a.clock-f.episodeTime<.067||
               f.load>.22*f.peakLoad)continue;
        }else if(a.clock-f.lastTime<.00075)continue;
        parts::handoff(car,id);
        if(id==Panel::Deck){
            // Transfer the still bolted lamps at the same instant.
            // Their surviving pins now react against the moving lid
            // through the peer constraint, with their own failure loads.
            for(auto light:{Panel::LeftTail,Panel::RightTail})if(!f.moves(light)){
                parts::observe(car,light);
                parts::handoff(car,light);
            }
        }
    }
}
bool validPanels(const ImpactFrame& f,bool full){
    constexpr uint32_t all=(1u<<panelCount)-2;
    if(((f.moving|f.waiting)&~all)||(f.moving&f.waiting)||!(f.carriedEnergy>=0&&f.carriedEnergy<1.e9))return false;
    if(!full&&!f.moving)return true;
    for(int i=0;i<panelCount;i++){
        auto& p=f.parts[i];Panel id=Panel(i);
        if((p.failed|p.pinned|p.withdrawn)&~mountMask(id)||p.failed&p.pinned||
           p.withdrawn&(p.pinned|p.failed)||(p.withdrawn&&(!hinged(id)||p.withdrawn!=4))||
           p.closing>1||!(p.handle>=0&&p.handle<1.e8&&p.checkWork>=0&&p.checkWork<1.e10&&
           p.checkBreak>=0&&p.checkBreak<1.e8)||
           !(p.moving>=0&&p.moving<1.e8&&p.free>=0&&p.free<1.e8&&
             p.lastPressure>=0&&p.lastPressure<1.e8))return false;
        if((p.moving>0)!=f.moves(id))return false;
        if(full)for(auto& u:p.pins)if(!(norm2(u.part)<100&&norm2(u.anchor)<100&&
            u.force>=0&&u.force<1.e10&&u.impulse>=0&&u.impulse<1.e11&&
            u.pry>=0&&u.pry<1.&&u.slip>=0&&u.slip<50&&u.peak>=0&&u.peak<1.e10&&u.torn>=0&&u.torn<1.e8))return false;
        if(!f.moves(id))continue;
        if((p.pinned|p.failed|p.withdrawn)!=mountMask(id)||bool(p.pinned)==bool(p.free))return false;
        M r=p.pose.r;
        if(!(norm2(p.pose.p)<1.e14&&norm2(p.center)<100&&norm2(p.v)<1.e6&&norm2(p.momentum)<1.e9&&
             norm2(cross(r.a,r.b)-r.c)<1.e-9&&abs(norm2(r.a)-1.)<1.e-6&&abs(norm2(r.b)-1.)<1.e-6&&
             abs(dot(r.a,r.b))<1.e-5&&p.radius>0&&p.radius<12.&&p.work>=0&&p.work<1.e9&&
             p.sliding>=0&&p.sliding<1.e9&&p.energy>=0&&p.energy<1.e9&&p.peak>=0&&p.peak<1.e11&&
             p.firstHit>=0&&p.firstHit<1.e8&&p.impulse>=0&&p.impulse<1.e11&&
             p.load>=0&&p.load<1.e11&&p.lift>=0&&p.lift<1.e4&&p.limit>=0&&p.limit<5.&&
             p.onGround>=0&&p.onGround<1.e8&&p.hitCar>=0&&p.hitCar<1.e8&&p.recovered>=0&&p.recovered<1.e9&&
             norm2(p.spinAtRelease)<1.e8&&norm2(p.velocityAtRelease)<1.e8&&norm2(p.scuffAt)<1.e5&&
             p.settled>=0&&p.settled<1.e8&&abs(p.angle)<1.e4&&p.supported>=0&&p.supported<1.e8&&
             norm2(p.spin())<1.e8))return false;
        if(full){
            M product=p.inertia*p.inverse-M{};
            if(!(norm2(product.a)+norm2(product.b)+norm2(product.c)<1.e-12&&
                p.inertia.a.x>0&&p.inertia.b.y>0&&p.inertia.c.z>0&&
                norm2(p.inertia.a)+norm2(p.inertia.b)+norm2(p.inertia.c)<1.e5))return false;
            for(int j:frameDef().parts[i].nodes)if(!f.shed[j])return false;
        }
    }
    return true;
}
} // namespace pg
