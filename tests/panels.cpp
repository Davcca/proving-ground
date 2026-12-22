#include "launch.hpp"
#include "panels.hpp"
#include "replay.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <bit>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
double massOf(const ImpactFrame& f){
    double kg=0;
    for(int k=1;k<panelCount;k++)if(f.moves(Panel(k)))kg+=panelMass(Panel(k));
    return kg;
}
void matching(const Car& a,const Car& b){
    require(a.state==b.state&&a.hash()==b.hash(),"replay trajectory diverged");
    require(a.massMask==b.massMask&&a.sprung==b.sprung,"stale mass after seek");
}
void definitions(std::ostream& out){
    const auto& d=frameDef();
    size_t probes=0,skin=0,bolts=0;
    std::vector<int> counts(d.patch.size());
    for(int k=1;k<panelCount;++k){
        auto id=Panel(k);
        const auto& part=d.parts[k];
        require(panelMass(id)>0&&!part.nodes.empty()&&!part.outline.empty(),"empty assembly");
        for(int i:part.nodes){
            require(d.part[i]==id&&++counts[i]==1,"overlap between two carriers");
            ++skin;
        }
        for(auto& c:part.sheet){
            require(d.part[c.i]==id&&d.part[c.j]==id&&c.limit>0.&&c.turn>0.,"foreign membrane edge");
            if(c.link>=0)require(d.links.at(c.link).a==c.i&&d.links.at(c.link).b==c.j,"wrong tear index");
        }
        for(auto& q:part.outline){
            double sum=0.;
            for(size_t j=0;j<q.nodes.size();j++){
                require(d.part[q.nodes[j]]==id&&q.weight[j]>=0.,"foreign surface node");
                sum+=q.weight[j];
            }
            require(abs(sum-1.)<2.e-6,"collision weights");probes++;
        }
        for(int j=0;j<mountsOn(id);j++){
            auto& s=part.sockets[j];bolts++;
            require(d.part[s.pickup]==id&&d.part[s.support]!=id&&s.travel>0.&&s.strength>0.,"invalid connection");
            if(id==Panel::LeftTail||id==Panel::RightTail)
                require(d.part[s.support]==Panel::Deck,"tail lamp attached to fixed quarter");
        }
    }
    out<<panelCount-1<<" assemblies, "<<skin<<" pressure points, "<<probes<<" collision samples and "
       <<bolts<<" attachment stations. Every sample uses its own assembly's material coordinates.\n\n";
}
void mass(std::ostream& out){
    auto specimen=std::make_unique<Car>();auto& c=*specimen;
    c.spec.load.ballast=112.;c.spec.load.passenger=73.;
    c.spec.road.layout=Fixture::Level;c.place({27.,61.,0.},-.73,21.);
    auto& a=c.state;
    a.v+=V{.94,-1.7,-.83};a.body.r=a.body.r*ry(.14)*rx(.062);a.w={.18,-.34,.71};
    auto initial=c.metrics();
    Pose pose=c.frame();
    auto& f=a.shell.impactFrame;
    double dp=0.,dl=0.,de=0.,dc=0.;
    auto compare=[&]{
        auto current=c.metrics();
        dc=max(dc,norm(initial.center-current.center));
        dp=max(dp,norm(initial.momentum-current.momentum));
        dl=max(dl,norm(initial.angular-current.angular));
        de=max(de,abs(initial.kinetic-current.kinetic));
        require(abs(current.mass-initial.mass)<1.e-8&&abs(c.sprung.kg+massOf(f)-ledger(c.spec.load).kg)<1.e-8,
                "mass changed at handoff");
        require(norm(c.frame().p-pose.p)<1.e-10,"body origin jumped at handoff");
    };
    for(int k=1;k<=6;k++){
        Panel id=Panel(k);
        require(unlatch(c,id)&&f.moves(id),"opening failed");
        compare();
        for(int i:frameDef().parts[k].nodes)
            require(norm(worldPatch(f,i,c.frame())-pose*frameDef().patch[i].at)<1.e-8,"shape jumped at handoff");
    }
    for(int k:{2,6,4,5,3,1}){
        latch(c,Panel(k));compare();
    }
    require(!f.moving&&c.sprung==ledger(c.spec.load)&&!f.broken,"re-latching left an open connection");
    out<<"The rotating, ballasted car opened all six latches and closed them in a different order. "
       <<"Peak changes were "<<std::scientific<<std::setprecision(3)<<dc<<" m in centre of mass, "<<dp
       <<" N s in linear momentum, "<<dl<<" N m s in angular momentum and "<<de<<" J in kinetic energy.\n\n";
    require(dc<1.e-10&&dp<1.e-7&&dl<1.e-6&&de<1.e-6,"non-conservative handoff");
}
void doors(std::ostream& out){
    auto car=std::make_unique<Car>();auto& c=*car;
    c.spec.road.layout=Fixture::Level;c.place({},0);
    auto& f=c.state.shell.impactFrame;
    double lo=180.,hi=0;
    for(int k=0;k<1650;k++){
        Controls u=Launch::neutral;
        if(!k||k==750)u.flags|=Controls::doors;
        c.step(u);
        require(!f.broken&&c.healthy(),"hand opening damaged a door");
        if(k==749){
            for(int j=1;j<=4;j++){
                auto& p=f.parts[j];
                require(p.pinned==3&&p.withdrawn==4&&!p.failed&&!p.checkBreak&&!p.hitCar,"door snagged on shell");
                lo=min(lo,p.angle/deg);hi=max(hi,p.angle/deg);
            }
            require(validPanels(f,true),"invalid swinging door");
        }
    }
    require(!f.moving&&c.massMask==0&&lo>49&&hi<70&&f.work<.01,"unsuccessful open and close");
    out<<std::fixed<<std::setprecision(1)<<"Hand opening reached "<<lo<<" to "<<hi
       <<" degrees. All four doors re-latched, with no broken connection.\n\n";
}
void invalid(Car& c){
    auto& f=c.state.shell.impactFrame;
    require(validFrame(f,true),"unreadable good frame");
    auto& door=f.parts[1];
    auto good=door;
    f.moving|=1u<<29;require(!validPanels(f,true),"reserved mask accepted");f.moving&=~(1u<<29);
    door.pinned|=door.failed;require(!validPanels(f,true),"broken pin still holding");door=good;
    door.pose.r.a={};require(!validPanels(f,true),"non-rotation accepted");door=good;
    door.inverse.a*=.5;require(!validPanels(f,true),"invalid inertia");door=good;
    door.v.y=NAN;require(!validPanels(f,true),"non-finite velocity");door=good;
    door.pins[1].pry=NAN;require(!validPanels(f,true),"non-finite hinge");door=good;
    auto& instrument=c.state.shell.transfer;
    auto saved=instrument;instrument.outside=NAN;
    require(!c.healthy(),"non-finite detached impulse");instrument=saved;
    int i=frameDef().parts[1].nodes[0];
    auto tag=f.shed[i];f.shed[i]=0;require(!validPanels(f,true),"duplicate part");f.shed[i]=tag;
    require(validFrame(f,true),"invalid restored snapshot");
}
void replay(std::ostream& out,fs::path dir){
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto tape=std::make_unique<Recording>();
    Launch::panelTrial(0).position(*a);
    tape->begin(*a);tape->seek(*b,0);matching(*a,*b);
    for(int k=0;k<250;k++)tape->record(*a,Launch::neutral);
    auto& f=a->state.shell.impactFrame;
    require(f.parts[1].free&&f.moves(Panel::LeftFront),"test door did not separate");
    invalid(*a);
    b->place({},0,0);tape->seek(*b,250);matching(*a,*b);
    for(int k=0;k<106;k++)tape->record(*a,Launch::neutral);
    tape->seek(*b,251);for(int k=251;k<tape->size();k++)tape->play(*b,k);matching(*a,*b);
    tape->seek(*b,79);for(int k=79;k<tape->size();k++)tape->play(*b,k);matching(*a,*b);
    // Persist a clip beginning *after* detachment, with no pre-crash frame.
    auto clip=std::make_unique<Recording>();
    tape->window(.511,.7,*clip);
    require(clip->initial().shell.impactFrame.parts[1].free&&clip->size()==106,"late clip start");
    auto path=dir/"part.pgr";
    require(clip->save(path)&&tape->load(path)&&tape->verify()==-1,"restart from disk");
    b->place({},0,0);tape->seek(*b,tape->size());matching(*a,*b);
    fs::remove(path);
    out<<"The open door, first tear, free flight and ground contact replayed identically across a keyframe. "
       <<"A disk recording starting after separation restored the same state and inertia.\n\n";
}
void cases(std::ostream& out){
    auto specimen=std::make_unique<Car>();auto& c=*specimen;
    double driftAtLamp=0.,lidMovement=0.;
    int lampSamples=0;
    out<<"|Test|km/h|Moving at ms|Free at ms|Floor at ms|Rest at ms|Pins left|Work J|Peak kN|\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(1);
    for(int k=0;k<13;k++){
        Launch test=Launch::panelTrial(k);
        if(k==8)test=Launch::catchDoor(Panel::LeftFront,24.);
        if(k==9)test=Launch{};
        if(k==10)test={ImpactCase::Wall,6.};
        if(k>=11)test={ImpactCase::Rear,50.,k==11?.47:-.47,Study::None,Panel::Shell,
                       k==11?Panel::LeftTail:Panel::RightTail};
        test.position(c);
        auto& f=c.state.shell.impactFrame;
        int n=(k==2||k==0||k==6?1900:k==4||k>=11?430:k==7?760:308);
        auto before=c.metrics();double e=before.kinetic+before.potential+before.spin;
        Panel id=test.focus;
        auto& p=f.parts[int(id)];
        double low=1.,bottom=1.,jump=0.,gap=0.;
        for(int j=0;j<n;j++){
            V start=p.pose.p,speed=p.v;
            bool free=p.free>0.;
            c.step(Launch::neutral);
            if((k==0||k==2||k==6)&&p.moving){
                if(free)jump=max(jump,norm(p.pose.p-start-(speed+p.v)*(.5*spec::tick)));
                bottom=1.;
                for(auto& q:frameDef().parts[int(id)].outline)if(f.shed[q.nodes[0]]==ImpactFrame::independent){
                    V x=p.pose*(q.position(f)-p.center);
                    bottom=min(bottom,x.z-.0075-elevation(c.spec.road,x));
                    if(k==6&&p.settled){
                        auto& o=site().objects[2];
                        gap=max(gap,o.half.x+.0075-norm((x-o.center).flat()));
                    }
                }
                low=min(low,bottom);
            }
            if((k==6||k>=11)&&f.moves(Panel::Deck)){
                auto body=c.frame();
                auto& lid=f.parts[int(Panel::Deck)];
                lidMovement=max(lidMovement,norm(lid.relative(body)*lid.center-lid.center));
                for(auto unit:{Panel::LeftTail,Panel::RightTail}){
                    const auto& lamp=f.parts[int(unit)];
                    require(lamp.moving>0.&&lamp.moving<=lid.moving,"lamp stayed behind when lid broke loose");
                    for(int i=0;i<mountsOn(unit);i++)if(lamp.pinned&(1u<<i)){
                        auto& pin=lamp.pins[i];
                        auto& socket=frameDef().parts[int(unit)].sockets[i];
                        V there=worldPatch(f,socket.support,body)+lid.pose.r*pin.anchor;
                        double gap=norm(lamp.pose*pin.part-there);
                        require(gap<socket.travel,"retained tail lamp missed its anchor");
                        driftAtLamp=max(gap,driftAtLamp);lampSamples++;
                    }
                }
            }
            if(j%23==0||j==n-1){
                require(c.healthy()&&validFrame(f,true),"bad state during a release");
                auto m=c.metrics();
                require(abs(m.mass-before.mass)<1.e-7&&c.massMask==f.moving,"unaccounted mass");
                auto drift=m.kinetic+m.spin+m.potential-e;
                require(drift<max(5.,e*.01),"mechanical energy grew");
            }
        }
        if(k==9||k==10){
            require(!f.moving,"closed components released too early");
            continue;
        }
        if(k>=11){
            auto far=id==Panel::LeftTail?Panel::RightTail:Panel::LeftTail;
            require(f.moves(Panel::Deck)&&std::popcount(f.parts[int(Panel::Deck)].pinned)==1,
                    "offset strike did not leave lid on one hinge");
            require(f.mounts[mountGroup(id)].disconnected>0.,"loose lamp still powered");
            require(f.parts[int(far)].pinned==7&&!f.mounts[mountGroup(far)].disconnected,
                    "opposite lamp or its loom failed");
        }
        auto when=[&](double t){if(t)out<<1000*t;else out<<"—";out<<"|";};
        out<<"|"<<panelName(id)<<"|"<<test.kmh<<"|";when(p.moving);when(p.free);when(p.onGround);when(p.settled);
        out<<std::popcount(p.pinned)<<"|"<<p.work+p.sliding<<"|"<<p.peak*.001<<"|\n";
        require(p.moving&&p.peak>0.&&p.work>0.,"part has no contact response");
        if(k==1||k==3||k==8)require(!p.free&&std::popcount(p.pinned)==1,"door did not stay on final hinge");
        else require(p.free&&!p.pinned&&p.failed,"unreleased assembly");
        if(k==0||k==2||k==6){
            // The lower edge can touch the road before the last pin tears.
            require(p.settled&&p.onGround&&p.onGround>=p.moving&&p.settled>max(p.free,p.onGround),"ground response");
            require(low>-.008&&abs(bottom)<.004,"buried or floating part");
            require(jump<.006&&gap<.011,"trapped panel jitter or penetration");
            require(norm(p.v)==0.&&norm(p.momentum)==0.,"drift after settling");
            auto old=p.pose;
            for(int j=0;j<50;j++)c.step(Launch::neutral);
            require(old==p.pose,"sleeping pose changed");
        }
        if(k==0){
            auto& d=frameDef().parts[int(id)];
            double deepest=0.;
            for(int i:d.nodes)deepest=max(deepest,norm(f.point[i].permanent));
            require(deepest>.012&&f.parts[1].checkBreak&&f.panes[0].intensity>.35,"missing plastic dent, door check or glass damage");
        }
        if(k==6){
            auto old=p.pose;
            auto origin=c.frame();
            c.state.body.p+=V{25,-33,0};
            relocatePanels(c,origin);
            require(old==p.pose,"tow teleported loose debris");
        }
    }
    require(lidMovement>.06&&lampSamples>400,"insufficient lid motion");
    out<<"\nIn the two offset rear impacts, the struck lamp came off and lost power. The opposite lamp kept "
       <<"all three pins and its electrical connection. Across all three rear impacts the lid centre moved up to "
       <<lidMovement*1000.<<" mm relative to the body after release. "
       <<"The largest mismatch between a retained lamp pin and its lid socket was "<<driftAtLamp*1.e3
       <<" mm across "<<lampSamples<<" samples.\n\n"
       <<"Closed doors stayed attached in the side pole test. The low-speed wall test released no panel. "
       <<"Times refer to the simulation clock, including the approach. Parts reaching the floor can slide before coming to rest.\n";
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/assemblies";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Body panel tests\n\n";
    try{
        definitions(out);mass(out);doors(out);replay(out,dir);cases(out);
        out<<"\nPASS\n";std::cout<<"panel tests passed\n";
    }catch(const std::exception& e){out<<"\nFAIL  "<<e.what()<<"\n";std::cerr<<e.what()<<"\n";return 1;}
}
