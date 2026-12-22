#include "works_driver.hpp"
#include "panels.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(what);}
double energy(const tilt::Bank& bank){
    double worst=0.;
    for(int i=0;i<tilt::count;i++){
        auto& m=bank.at[i];auto& d=tilt::decks[i];
        double sum=d.potential(m.q)+.5*d.inertia*sq(m.w)+m.damping+m.stops;
        worst=max(worst,abs(sum-m.received));
    }
    return worst;
}
void rig(std::ostream& out){
    using namespace tilt;
    Bank b;
    int checked=0;
    for(int i=0;i<count;i++){
        auto& d=decks[i];
        require(bounds(d.pin)&&d.base().z>0.,"Pivot outside the paved field");
        require(abs((d.pose(0.)*V{0.,-d.direction*d.half.y,d.half.z}).z-.004)<1.e-9,"Lip placement");
        for(int k=0;k<=24;k++){
            b.at[i].q=-2.*d.limit*(k/24.);
            Pose plane=b.pose(i);
            for(double u:{-.85,-.46,0.,.46,.85})for(double v:{-.96,-.45,0.,.45,.96}){
                V top=plane*V{d.half.x*u,d.half.y*v,d.half.z};
                Contact face;
                require(bounds(top)&&b.query(top+plane.r.c*.18,.19,face)&&face.face&&face.plate==i&&
                        abs(face.gap-.18)<1.e-9&&dot(face.normal,plane.r.c)>.999999,"Top projection "+std::to_string(i));
                V bottom=plane*V{d.half.x*u,d.half.y*v,-d.half.z};
                if(abs(v)>.2&&bottom.z>.08){
                    Contact low;
                    require(b.query(bottom-plane.r.c*.053,.06,low)&&!low.face&&low.plate==i&&
                            abs(low.gap-.053)<1.e-9&&dot(low.normal,plane.r.c)<-.999999,"Underface");
                    ++checked;
                }
                ++checked;
            }
            for(double side:{-1.,1.}){
                V at=plane*V{side*(d.half.x+.031),d.half.y*.4,0};
                Contact edge;
                require(b.query(at,.064,edge)&&edge.plate==i&&!edge.face&&abs(edge.normal.x-side)<1.e-9,"Side wall");
                if(d.pin.z>.75){
                    V p=d.shaft().p+Y*(d.base().y+.061);
                    require(b.query(p,.08,edge)&&edge.plate==-1&&!edge.face&&abs(edge.normal.y-1.)<1.e-9,"Pedestal "+std::to_string(i));
                    ++checked;
                }
                ++checked;
            }
        }
        b={};
        auto& m=b.at[i];
        V arm{0.,.66*d.half.y*d.direction,.06};
        V J={1.,-2.,31.};
        double h=.0005;
        b.react(i,d.pin+arm,J);
        require(abs(m.impulse+cross(arm,J).x*d.direction)<1.e-9,"Force couple");
        b.advance(h);
        require(m.w<0.&&m.q<0.&&b.touched==(1u<<i),"Only the loaded beam moves");
        double residual=d.inertia*m.w-cross(arm,-J).x*d.direction-
            h*(d.spring*(.055*d.limit-.5*m.q)-.5*d.damper*m.w);
        require(abs(residual)<1.e-8,"Angular momentum at launch");
        require(dot(J,b.velocity(i,d.pin+arm))<0.,"Sign of work");
        for(int j=0;j<6200;j++){
            if(j<2300)b.react(i,d.pin+arm,Z*((d.direction<0.?180000.:48000.)*h));
            b.advance(h);
            require(m.valid(d)&&energy(b)<.00001,"Work deposited in spring, shaft, dampers and stops");
        }
        require(m.stops>0.&&m.damping>0.,"Hit stop and absorbed energy "+std::to_string(i));
        for(int j=0;j<24000&&m.q!=0.;j++)b.advance(h);
        require(m.w==0.&&m.q==0.,"Reset to entry stop "+std::to_string(i));
        b={};
    }
    out<<checked<<" surface and foundation probes at 25 pitches per deck. Angular impulse, damper work, both hard stops and unloaded return checked separately on each hinge.\n\n";
}
void station(Game& g,std::ostream& out,int id){
    auto before=g.setup;
    works::test::stage(g,id);
    auto& a=g.car.state;auto& bank=a.bridges;auto& r=g.crossing;
    int count=0,two=0;double worst=0.,speed=0.,mechanical=0.;int mid=-1;
    auto save=std::make_unique<Car>();
    require(!bank.closed&&!bank.touched&&r.id==id&&g.car.spec.load.kit.height()==74,"Fresh installation");
    for(int i=0;i<45002&&!r.done();++i){
        g.tick(works::test::drive(g));
        require(r.active()&&g.car.healthy(),"Unhealthy car");
        double motion=0.;
        for(int j=0;j<tilt::count;j++){
            auto& m=bank.at[j];
            if(j<tilt::first[id]||j>=tilt::first[id+1])require(m==tilt::Motion{},"Neighbour entry moved");
            else motion=max(motion,abs(m.w)*tilt::decks[j].half.y);
        }
        if(motion>speed){
            speed=motion;
            if(mid<0&&speed>.03){*save=g.car;mid=g.run.size();}
        }
        int planted=0;
        for(auto& w:a.wheels)if(!w.detached&&w.load>=80.)++planted;
        if(planted<=2)++two;
        worst=max(worst,energy(bank));++count;
    }
    for(auto& m:bank.at)mechanical+=m.received;
    out<<"| "<<start(g.loc).label<<" | "<<works::test::speeds[id]<<" | "<<r.value<<" | "<<r.seconds()
       <<" | "<<r.peak<<" | "<<r.roll<<" | "<<two*spec::tick<<" | "<<speed<<" | "<<mechanical*.001
       <<" | "<<g.car.damage()<<" | "<<works::award(id,r.value)<<" |\n";out.flush();
    require(r.finished()&&r.newBest&&r.persisted&&g.machinery.best[id].medals(id)==3,"Gold "+std::to_string(id));
    require(mid>0&&speed>.06&&worst<.00001&&g.setup==before&&count==g.run.size(),"Energy, commands or setup "+std::to_string(id));
    auto path=g.data/("motion"+std::to_string(id)+".pgr");
    auto log=std::make_unique<Recording>();auto recovered=std::make_unique<Car>();
    require(g.run.save(path)&&log->load(path),"Save and reload");
    require(log->trails()==g.run.trails(),"Recreate tire marks and spray after a cold read");
    log->seek(*recovered,mid);
    require(recovered->hash()==save->hash()&&recovered->state.bridges==save->state.bridges,"Seek during motion");
    log->seek(*recovered,g.run.size());
    require(recovered->hash()==g.car.hash()&&recovered->state.bridges==bank,"Resolve full input recording");
    g.reset();
    require(r.active()&&r.id==id&&r.ticks==0&&bank==tilt::Bank{}&&g.entryKmh==works::test::speeds[id],"Restage beams and car");
}

// Compare the optional early rejection against the full solve. Pick
// heights that put the lowest node arbitrarily close to the moving face,
// including chassis roll, modal velocity and already deformed material.
void shellCheck(std::ostream& out){
    auto seed=std::make_unique<Car>(),a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto& def=frameDef();
    int total=0,loaded=0;
    for(int lane:{1,3}){
        double x=tilt::track[lane];
        seed->place({x,130.},pi*.5,4.);
        auto& state=seed->state;auto& bank=state.bridges;
        auto& f=state.shell.impactFrame;
        int lo=tilt::first[lane],end=tilt::first[lane+1];
        for(int k=0;k<148;k++){
            int id=lo+k%(end-lo);
            auto& target=tilt::decks[id];
            for(int j=lo;j<end;j++){
                bank.touched|=1u<<j;
                auto& d=tilt::decks[j];
                bank.at[j].q=d.limit*(cos(.736*k+2.043*j)-1.);
                bank.at[j].w=.24*sin(3.21*k+j);
            }
            f.awake=int(k%3!=0);
            for(size_t i=0;i<def.patch.size();i++){
                auto p=def.patch[i].center;
                auto& point=f.point[i];
                point.displacement=k%4?V{.025*sin(4.*p.y),.016*cos(p.z),.018*cos(7.*p.x)}:V{};
                point.velocity=f.awake&&i%29==0?V{.54,-.27,.1*cos(double(i))}:V{};
            }
            for(int j=0;j<nFlex;j++){
                f.flex.x[j]=.002*sin(1.7*k+j);
                f.flex.v[j]=2.15*cos(2.1*k+j);
            }
            auto plate=bank.pose(id);
            double off=(target.half.y-.32)*sin(2.22*k);
            V anchor=plate*V{.5*sin(k),off,target.half.z};
            auto& pose=state.body;
            pose.r=rz(pi*.5+.74*sin(k*.48))*rx(k%5?.21*sin(k*.6):k*1.6)*ry(.21*cos(.84*k));
            double base=-1.e6;
            for(size_t n=0;n<def.patch.size();n++){
                auto& g=def.patch[n];
                V p=g.center+V(f.point[n].displacement)+def.shape[n].sum(f.flex.x);
                V arm=pose.r*(p-seed->sprung.center);
                base=max(base,(g.radius-dot(arm,plate.r.c))/plate.r.c.z);
            }
            state.v={-.24,4.1,-.082};state.w={-.13,.31,.05};
            for(double gap:{-.106,-.014,-.001,-.00001,0.,.00001,.001,.005,.028,.164,.63}){
                pose.p=anchor+Z*(base+gap);
                *a=*seed;*b=*seed;
                std::array<HubLoad,4> ha{},hb{};
                BodyLoad la,lb;
                for(int j=0;j<4;j++)ha[j].r=hb[j].r=geometry(state.wheels[j],j,0.).point-seed->sprung.center;
                double dt=k%2?.00025:.0005;
                bool ground=bool(k%3);
                impactStep(*a,la,ha,{},dt,ground,false,nullptr,true);
                impactStep(*b,lb,hb,{},dt,ground,false,nullptr,true,ContactSearch::Exhaustive);
                require(a->state==b->state&&ha==hb&&la.f==lb.f&&la.m==lb.m,
                        "Bridge contact mismatch at "+std::to_string(k)+" gap "+std::to_string(gap));
                ++total;
                if(b->state.shell.impactFrame.load>0.)++loaded;
            }
        }
    }
    require(loaded>500&&total-loaded>500,"Deck contact coverage");
    out<<"\nThe bounded shell search matched an exhaustive search in "<<total<<" poses over split rails and piano keys. "
       <<loaded<<" registered contact. Each comparison includes the entire car and deck state, body forces, moments and all four hub reactions.\n";
}
void partsTest(std::ostream& out){
    auto obj=std::make_unique<Car>();auto& c=*obj;auto& a=c.state;
    auto& bank=a.bridges;
    const auto& d=tilt::decks[0];
    V at=bank.pose(0)*V{.05,3.,d.half.z};
    out<<"\n## Contact away from the tread\n\n";
    c.place({125.,1054.},0.);
    releaseWheel(c,0);
    auto& w=a.wheels[0];
    w.freePos=at+Z*1.12;w.freeAxis=X;w.freeFront=Y;w.tumble={};
    w.omega=0.;w.freeVel=-Z*7.;
    BodyLoad b{};
    double height=50.,up=-99.,swing=0.;
    for(int j=0;j<340;j++){
        freeWheel(c,0,b,.001);bank.advance(.001);
        height=min(height,bank.pose(0).local(w.freePos).z-d.half.z);
        up=max(up,w.freeVel.z);swing=max(swing,abs(bank.at[0].w));
    }
    out<<"- A free wheel cleared the surface by "<<height<<" m at its center, rebounded at "<<up
       <<" m/s and moved the shaft at "<<swing/deg<<"°/s.\n";out.flush();
    require(height>.15&&height<.35&&up>.25&&swing>.003,"Wheel reaction");
    c.place({125.,1054.},0.);a.clock=1.;
    auto id=Panel::Hood;
    require(unlatch(c,id),"Release hood");
    parts::snap(a,id,0);parts::snap(a,id,1);
    auto& panel=a.shell.impactFrame.parts[int(id)];
    require(panel.free&&!panel.pinned,"Unpinned component");
    panel.pose={at+Z*1.2,rx(d.limit)};
    panel.v=-Z*6.;panel.momentum={};
    height=50.;swing=0.;
    for(int j=0;j<500;j++){
        a.clock+=.001;advancePanels(c,.001);bank.advance(.001);
        height=min(height,bank.pose(0).local(panel.pose.p).z-d.half.z);
        swing=max(swing,abs(bank.at[0].w));
    }
    out<<"- A detached hood reached "<<height<<" m above the plate and moved the shaft at "<<swing/deg<<"°/s.\n";out.flush();
    require(height>0.&&height<.56&&swing>.0001,"Hood reaction");
    // Run across the tall end from outside the lane. The pedestal and
    // exposed edge must not be bypassed by the tire-only broad phase.
    for(double along:{0.,1.95,6.65}){
        c.place({995.,155.+along},0.,10.4);
        double hit=0.,speed=10.4;double spin=0.;
        for(int j=0;j<790;j++){
            c.step({.flags=Controls::Coast});
            hit=max(hit,a.shell.contact);speed=min(speed,c.speed());spin=max(spin,abs(bank.at[0].w));
            require(c.healthy(),"Side contact health");
        }
        out<<"- Side approach at "<<along<<" m from the pivot reached "<<hit*.001
           <<" kN. Speed fell from 10.4 to "<<speed<<" m/s. Peak shaft speed was "<<spin/deg<<"°/s.\n";out.flush();
        if(along>6.)require(hit<1.&&a.body.p.x>1010.&&speed>9.,"Pass under the raised end");
        else require(hit>30000.&&speed<9.&&a.body.p.x<1005.,"Side contact");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/works";
        fs::path data=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(data);
        std::ofstream out(dir/"report.md");
        out<<"# The Works\n\nA fixed axle carries each deck. Wheel and body loads turn it against a return spring, a damper and two stops. Dimensions and material values are estimates for this game.\n\n";
        rig(out);
        out<<"## Five reference drives\n\nRaised suspension, dry pavement, legal throttle, brake and steering inputs. "
              "Scores measure the largest pitch error while holding the first deck, peak roll on the split rails, peak tire load in kN, "
              "elapsed seconds on the twelve plates and the distance in meters between takeoff and first touchdown on the far deck. "
              "Each row includes a fresh read of a file and an exact seek to a moving hinge.\n\n"
              "| Lane | Start km/h | Score | Time s | Tire kN | Roll ° | Two or fewer loaded s | Tip m/s | Shaft work kJ | Damage | Medals |\n"
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(3);
        auto p=std::make_unique<Game>(data);
        for(int i=0;i<works::count;i++)station(*p,out,i);
        works::Book recovered;
        require(recovered.load(data)&&recovered.best==p->machinery.best&&recovered.medals()==15,"Persist five wins");
        works::test::stage(*p,4,84);
        for(int j=0;j<5000&&!p->crossing.done();j++)p->tick({});
        require(p->crossing.outcome==works::Outcome::Overload&&p->machinery.best==recovered.best,"Excess load scores nothing");
        out<<"\nAt 84 km/h the jump went over the 30 kN limit at "<<p->crossing.peak
           <<" kN. The previous best stayed unchanged. Angular work closed within 0.00001 J per deck in the five drives.\n";
        p->review(true);p->resumeFromHere();
        require(!p->crossing.active(),"No credit for takeover");
        partsTest(out);shellCheck(out);
        auto& a=p->car.state;
        a.bridges={};a.bridges.at[0].q=-.1;
        require(!Recording::acceptable(p->car),"Reject undeclared motion");
        a.bridges.touched=1;a.bridges.at[0].w=std::numeric_limits<double>::quiet_NaN();
        require(!Recording::acceptable(p->car),"Reject invalid velocity");
        a.bridges={};a.bridges.touched=1u<<30;
        require(!Recording::acceptable(p->car),"Reject invalid mask");
        fs::remove_all(data);
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
