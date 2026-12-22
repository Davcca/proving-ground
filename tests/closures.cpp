#include "launch.hpp"
#include "panels.hpp"
#include "replay.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace pg;

namespace {
using P=Panel;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

void cycle(std::ostream& report,const fs::path& dir){
    auto vehicle=std::make_unique<Car>();auto& c=*vehicle;
    c.spec.road.layout=Fixture::Level;c.place({34.,19.,0.},.62);
    auto& f=c.state.shell.impactFrame;
    double initial=c.metrics().mass,kg=c.sprung.kg;
    double hingeGap=0,lampGap=0,hood=0,trunk=0;
    auto tape=std::make_unique<Recording>();
    tape->begin(c);
    // Keep the car still beyond the end of the opening assistance. The
    // hinges must work even when the frame is rotated and away from zero.
    for(int k=0;k<3610;k++){
        Controls u=Launch::neutral;
        if(!k||k==2040)u.flags|=Controls::closures;
        tape->record(c,u);
        require(c.healthy()&&c.massMask==f.moving&&abs(c.metrics().mass-initial)<1.e-7,"bad mass in cycle");
        require(!f.hit()&&!f.broken&&!f.waiting,"false collision during opening or closing");
        for(P id:{P::Hood,P::Deck,P::LeftTail,P::RightTail}){
            auto& m=f.parts[int(id)];
            if(!m.moving)continue;
            bool light=onTrunk(id);
            require(m.pinned==(light?7:3)&&!m.failed&&!m.hitCar&&!m.checkBreak&&!m.work,
                    "intact part damaged itself");
            auto& d=frameDef().parts[int(id)];
            auto frame=c.frame();
            for(int j=0;j<(light?3:2);j++){
                auto& pin=m.pins[j];
                V here=m.pose*pin.part;
                V there=worldPatch(f,d.sockets[j].support,frame)+(light?f.parts[int(P::Deck)].pose.r:frame.r)*pin.anchor;
                double gap=norm(there-here);
                if(light)lampGap=max(lampGap,gap);
                else hingeGap=max(hingeGap,gap);
            }
        }
        if(k==2039){
            hood=f.parts[int(P::Hood)].angle;trunk=f.parts[int(P::Deck)].angle;
            require(f.moving==0x607e&&abs(c.sprung.kg-kg+123.78)<1.e-7,"open assembly ledger");
            require(abs(hood-lids::frontLimit)<.02&&abs(trunk-lids::rearLimit)<.02,"failed to hold open");
            require(validFrame(f,true),"invalid open frame");
        }
    }
    require(!f.moving&&c.sprung.kg==kg&&validFrame(f,true),"failed to re-seat panels");
    std::cerr<<"Peak gap "<<hingeGap*1000<<" mm at hinges, "<<lampGap*1000<<" mm at lamps\n";
    require(hingeGap<.001&&lampGap<.001,"excessive drift at mounts");
    report<<std::fixed<<std::setprecision(1)<<"All four doors opened together with the hood and trunk. After 4.08 seconds "
          <<"the hood held at "<<hood/deg<<"° and the trunk at "<<trunk/deg<<"°. The six closures and both "
          <<"tail lamps accounted for 123.78 kg. They all seated without damage or lost mass. Over the whole "
          <<"cycle the largest hinge error was "<<std::setprecision(3)<<hingeGap*1000<<" mm. The largest "
          <<"lamp bracket error was "<<lampGap*1000<<" mm.\n\n";
    auto verify=std::make_unique<Car>();
    auto path=dir/"cycle.pgr";
    // Start the disk recording at a keyframe while both lids are rising.
    auto clip=std::make_unique<Recording>();tape->window(.511,8.,*clip);
    auto& start=clip->initial().shell.impactFrame;
    require(start.moves(P::Deck)&&start.parts[int(P::Deck)].angle<trunk-.1,"missing mid-travel sample");
    require(clip->save(path)&&tape->load(path)&&tape->verify()==-1,"closure replay failed");
    tape->seek(*verify,tape->size());fs::remove(path);
    require(c.state==verify->state&&c.hash()==verify->hash()&&c.sprung==verify->sprung,"restored closure trajectory differs");
    for(int k=0;k<1650;k++){
        Controls u=Launch::neutral;
        if(!k||k==280||k==371||k==594)u.flags|=Controls::Hood|Controls::Trunk;
        c.step(u);
        require(c.healthy()&&!f.broken&&!f.hit(),"damage when reversing direction");
        if(k==280||k==371||k==594)for(auto id:{P::Hood,P::Deck}){
            auto& p=f.parts[int(id)];
            require(p.moving&&p.closing==uint32_t(k!=371),"failed to reverse");
        }
    }
    require(!f.moving&&validFrame(f,true)&&kg==c.sprung.kg,"closure stuck after reversal");
    report<<"A recording saved mid-lift reproduced the final state exactly after loading. Both lids also "
          <<"latched after three changes of direction while moving.\n\n";
}

struct Strike {
    double hit=0,lift=0,stop=0,loose=0,road=0,deform=0,extension=0,extra=0,work=0;
    int hinges=0;
};
Strike strike(Launch task,P id,double opening=0.){
    auto vehicle=std::make_unique<Car>();auto& c=*vehicle;
    task.position(c);
    if(opening>0.)require(unlatch(c,id,opening),"fixture could not open");
    auto& f=c.state.shell.impactFrame;
    auto& m=f.parts[int(id)];
    require(m.withdrawn==4&&m.pinned==3,"incorrect launch");
    auto& d=frameDef();
    auto& part=d.parts[int(id)];
    double kg=c.metrics().mass;
    auto energy=[](Metrics a){return a.kinetic+a.potential+a.spin;};
    double initial=energy(c.metrics());
    Strike r;
    for(int k=0;k<1000;k++){
        c.step(Launch::neutral);
        require(c.healthy()&&validPanels(f,false)&&c.massMask==f.moving,"invalid impact state");
        auto now=c.metrics();
        require(abs(now.mass-kg)<1.e-6,"impact lost mass");
        r.extra=max(r.extra,energy(now)-initial);
        auto at=[&](int i){return d.patch[i].at+V(f.point[i].displacement);};
        for(int i:part.nodes){
            r.deform=max(r.deform,norm(f.point[i].displacement));
            for(int k:d.adjacency[i]){
                auto& edge=d.links[k];int j=edge.b;
                if(i!=edge.a||d.part[j]!=id)continue;
                r.extension=max(r.extension,norm(at(i)-at(j))-norm(d.patch[i].at-d.patch[j].at));
            }
        }
    }
    r.hit=m.firstHit;r.work=m.work;r.lift=m.lift;r.stop=m.checkBreak;
    r.loose=m.free;r.road=m.onGround;r.hinges=(m.pinned&1)+((m.pinned>>1)&1);
    require(f.hit()&&validFrame(f,true),"fixture missed the car");
    require(r.extra<1.&&r.extension<.060,"excess energy or a stretched sheet");
    if(m.jammed(id))require(!unlatch(c,id),"opening command bypassed failed mount");
    if(m.free)require(!m.pinned&&m.failed==3,"free assembly retained an active hinge");
    return r;
}
void trials(std::ostream& out){
    out<<"|Raised panel at 50 km/h|Contact ms|Travel stop failed ms|Free ms|Hinges left|Max deformation mm|Largest link extension mm|\n"
       <<"|---|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(1);
    for(int slot:{8,9}){
        auto t=Launch::panelTrial(slot);
        auto r=strike(t,t.ajar);
        auto time=[&](double v){if(v)out<<1000*v;else out<<"—";out<<"|";};
        out<<"|"<<panelName(t.ajar)<<"|";time(r.hit);time(r.stop);time(r.loose);
        out<<r.hinges<<"|"<<r.deform*1000<<"|"<<r.extension*1000<<"|\n";
    }
    auto r=strike({ImpactCase::Rear,78.,0.},P::Deck,.115);
    require(r.hit>0.&&r.work>1000&&r.deform>.1,"no local fold after severe crown strike");
    out<<"\nBoth presets ran for two seconds at 500 Hz. The separate 78 km/h strike at 6.6° of lift "
       <<"produced a local fold of "<<r.deform*1000<<" mm. The worst increase in distance between connected "
       <<"material points was "<<r.extension*1000<<" mm. Measurements use the panel frame, excluding rigid motion.\n";
}
void sweep(const fs::path& dir){
    std::ofstream out(dir/"closure-sweep.csv");
    out<<"panel,km_h,offset_m,open_deg,contact_ms,lift_deg,stop_failure_ms,free_ms,ground_ms,hinges_left,"
       <<"deformation_mm,extension_mm,work_J,energy_rise_J\n";
    for(double speed:{12.,24.,32.,50.,78.})for(double offset:{0.,.475})for(int a=0;a<5;a++)
        for(auto id:{P::Hood,P::Deck}){
            bool front=id==P::Hood;
            double angle=a?.115+(a-1)*(front?.353:.46):.012;
            auto r=strike({front?ImpactCase::HeadOn:ImpactCase::Rear,speed,offset},id,angle);
            out<<panelName(id)<<','<<speed<<','<<offset<<','<<angle/deg<<','<<r.hit*1000<<','<<r.lift/deg
               <<','<<r.stop*1000<<','<<r.loose*1000<<','<<r.road*1000<<','<<r.hinges<<','<<r.deform*1000
               <<','<<r.extension*1000<<','<<r.work<<','<<r.extra<<'\n';
            out.flush();
            require(bool(out),"failed to save sweep");
        }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/closures";
        fs::create_directories(dir);
        if(argc>2&&std::string(argv[2])=="--sweep"){sweep(dir);return 0;}
        std::ofstream out(dir/"report.md");
        out<<"# Opening, reversing and striking the hood and trunk\n\n";
        cycle(out,dir);trials(out);require(bool(out),"failed to save closure report");
        std::cout<<"Closure checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
