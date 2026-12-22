#include "blueprint.hpp"
#include "marker_rigid.hpp"
#include "game.hpp"
#include "lab.hpp"
#include "variation.hpp"
#include "lane_driver.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace pg;
namespace b=pg::builder;
using L=b::LaneObjects;
using P=b::Props;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
constexpr Controls coast{0.,0.,0.,0.,1,Controls::Coast};
b::Plan course(P type){
    auto plan=b::preset(8);
    for(int i=0;i<b::count;++i){
        plan.track.bays[i]=b::pavement(Surface::Dry);
        plan.track.setProps(i,i?P::Empty:type);
    }
    return plan;
}
double kinetic(const MarkerRigid& d){
    return .5*(d.mass*norm2(d.v)+d.inertia*norm2(d.w)+(d.axial-d.inertia)*sq(dot(d.w,d.r.c)));
}
void rigid(std::ostream& out){
    int trials=0;double worst=0.,rot=0.,speed=0.;
    for(auto type:{P::Pin,P::Ball,P::Barrel}){
        auto plan=course(type);
        auto& m=b::placed(plan.track).at(L::first);
        MarkerMotion motion;
        for(int i=0;i<320;i++){
            double t=i*.21;
            MarkerRigid a(m,{m.foot,rotation({.7*t,2.*sin(t),.11*t})},motion);
            V q=a.pos+a.r*(heading(t)*m.radius()+Z*(.48*m.height()*sin(.6*t)));
            a.v=heading(.2*t)*19.+Z*(4.*sin(t));a.w=heading(2.*t)*60.+Z*t;
            V p=a.v*a.mass;
            auto L=[&](){return a.w*a.inertia+a.r.c*((a.axial-a.inertia)*dot(a.w,a.r.c));};
            V h=L(),j=unit(heading(t)+Z*std::sin(.74*t))*(3.*i+1.);
            V dv=a.change(q,j),v=a.vel(q);
            double K=kinetic(a),work=dot(v+.5*dv,j);
            a.push(q,j);
            speed=max(speed,norm(a.vel(q)-v-dv));
            rot=max(rot,max(norm(a.v*a.mass-p-j),norm(L()-h-cross(q-a.pos,j))));
            worst=max(worst,abs(kinetic(a)-K-work));trials++;
        }
    }
    require(speed<1.e-7&&rot<1.e-7&&worst<1.e-6,"Rigid contact work or moment");
    out<<"## Local energy and momentum\n\n"
       <<trials<<" independent impulses at different orientations and initial spins. Maximum error between midpoint work and the change in translation plus rotation was "
       <<worst<<" J. The largest linear and angular impulse residual was "<<rot
       <<". The maximum speed residual was "<<speed<<" m/s.\n\n";
}
struct Hit {
    double peak=0.,speed=0.,spin=0.,work=0.,target=0.,impulse=0.,energy=0.,crush=0.,damage=0.;
    double wheel=0.,wheelPeak=0.,wheelWork=0.,pressure=0.,balance=0.,gain=0.,before=0.,exit=0.,height=0.;
    int direct=0,first=-1,at=-1,last=-1,peakAt=-1,simultaneous=0,contact=-1;
    uint64_t hash=0;
};
Hit shoot(Car& c,P type,int kmh,double y=0.,int law=1,Recording* rec=nullptr,
          std::ostream* trace=nullptr,double angle=0.,int tail=65){
    auto plan=course(type);
    auto& road=c.spec.road;road.track=plan.track;road.contactLaw=law;
    V ray=heading(angle);
    c.place(V{L::line(0),b::center+y}-ray*7.,angle,kmh/3.6);
    auto& a=c.state;auto& m=a.markers;
    auto& f=a.shell.impactFrame;
    auto& group=b::placed(road.track);
    if(rec)rec->begin(c);
    Hit h;
    double rigidWork=0.;
    std::array<double,2> net{},pulse{},tire{},rotor{},wheel{};
    if(trace)*trace<<"tick,car_kmh,object_ms,contact_N,peak_N,panel_m,cap_m,object_J,impulse_Ns,interface_J,rigid_J,energy_residual_J\n";
    for(int t=1;t<=int(500*8./(kmh/3.6))+tail;t++){
        const V v=a.v,omega=a.body.r*a.w,at=a.body.p;
        const V linear=a.shell.externalImpulse,angular=a.shell.externalMoment;
        if(rec)rec->record(c,coast);else c.step(coast);
        require(c.healthy()&&m.valid(road)&&a.driven.valid(road),"Invalid state during collision");
        if(h.first<0&&m.count){h.first=t;h.before=norm(v);}
        if(h.at<0&&f.hit())h.at=t;
        if(f.load>0.)h.last=t;
        h.simultaneous=max(h.simultaneous,int(a.driven.count));
        double depth=0.;
        for(int j=0;j<a.driven.count;j++){
            auto& face=a.driven.faces[j];int slot=a.driven.ids[j]-L::first;
            require(slot>=0&&slot<2,"Unrelated object pressed");
            net[slot]=face.work;pulse[slot]=face.impulse;
            tire[slot]=face.rimImpulse;rotor[slot]=face.rimInput;wheel[slot]=face.rimWork;
            if(face.depth>depth){depth=face.depth;h.height=face.height;}
        }
        h.target=net[0]+net[1];h.impulse=pulse[0]+pulse[1];
        h.wheel=tire[0]+tire[1];h.wheelWork=wheel[0]+wheel[1];h.wheelPeak=max(h.wheelPeak,h.wheel);
        if(depth>h.pressure){h.pressure=depth;h.peakAt=t;}
        V dJ=a.shell.externalImpulse-linear;
        V dH=a.shell.externalMoment-angular;
        rigidWork-=dot((a.v+v)*.5,dJ)+dot((omega+a.body.r*a.w)*.5,dH-cross((a.body.p+at)*.5,dJ));
        double speed=0.,energy=0.,lift=0.;
        group.each([&](int i){
            if(!m.displaced(i))return;
            MarkerRigid d(group.at(i),m.pose(group.at(i),i),m.bodies[i],road.massFactor(group.at(i)));
            energy+=kinetic(d);lift+=d.mass*gravity*(d.pos.z-d.m.balance()-d.m.foot.z);
            speed=max(speed,norm(d.v));h.spin=max(h.spin,norm(d.w));
        });
        // Compare with simultaneous work. A pin that comes back down
        // on the car can transfer kinetic energy back into the bonnet.
        if(h.at>=0)h.gain=max(h.gain,energy+lift-h.target-h.wheelWork);
        h.energy=max(h.energy,energy);
        h.speed=max(h.speed,speed);
        h.balance=rigidWork-h.target-f.external-rotor[0]-rotor[1];
        if(trace)*trace<<t<<','<<c.speed()*3.6<<','<<speed<<','<<f.load<<','<<f.peakLoad<<','
                       <<f.peakDisplacement<<','<<depth<<','<<h.target<<','<<h.impulse<<','<<f.external
                       <<','<<rigidWork<<','<<h.balance<<'\n';
        if(h.first>=0&&t-h.first>=tail)break;
    }
    h.peak=f.peakLoad;h.exit=c.speed()*3.6;
    h.work=f.work;h.crush=f.peakDisplacement;
    h.contact=f.object;h.direct=m.strikes;h.damage=c.damage();
    h.hash=c.hash();
    require(validFrame(f,true),"Frame cannot be restored");
    return h;
}
void row(std::ostream& out,P p,int kmh,double offset,const Hit& h){
    out<<"| "<<b::propNames[int(p)]<<" | "<<kmh<<" | "<<offset<<" | "<<h.direct<<" | "<<h.speed
       <<" | "<<h.peak*.001<<" | "<<h.pressure*1000<<" | "<<h.crush*1000<<" | "<<h.work*.001
       <<" | "<<h.target*.001<<" | "<<h.balance<<" |"<<std::endl;
}
void table(std::ostream& out){
    out<<"| Target | km/h | Offset m | Strikes | Top m/s | Peak kN | Squeeze mm | Body mm | Plastic kJ | To target kJ | Residual J |\n"
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
}
void direct(std::ostream& out,const fs::path& dir){
    out<<"## Same nose, different targets\n\n"
         "Coast on dry asphalt starting 7 m from the target at the rear axle. Top speed is the fastest object in the pair. Squeeze measures the deepest instantaneous indentation of a loose object at 2 ms sampling. Body movement is the greatest displacement of a point on the moving car. Plastic work is for the body. Work on the target includes angular motion. The residual compares the sum of interface and target work with a separate 500 Hz integration of impulses and moments about the sprung center. It includes other shell contacts when present.\n\n";
    table(out);
    auto c=std::make_unique<Car>();
    for(auto prop:{P::Ball,P::Barrel,P::Pin,P::Pair}){
        Hit prior{};
        for(int v:{36,66,85,110,150,200}){
            std::ofstream trace(dir/(std::to_string(int(prop))+"-"+std::to_string(v)+".csv"));
            auto h=shoot(*c,prop,v,0.,1,nullptr,&trace);
            row(out,prop,v,0.,h);
            require(h.first>0&&h.direct==(prop==P::Pair?2:1),"Pass-through");
            require(h.speed>prior.speed&&h.speed<2.*v/3.6,"Rebound speed");
            if(v<=66){
                auto old=shoot(*c,prop,v,0.,0);
                require(h.hash==old.hash&&h.contact==-1,"Low energy strike changed");
            }else{
                require(MarkerLoads::fixture(h.contact)&&h.peakAt>=h.first&&h.at>0&&h.last>h.at&&
                        h.simultaneous==h.direct,"Missing panel contact");
                require(h.pressure>.01&&h.work>prior.work&&h.crush>.02&&h.impulse>55.&&
                        h.target>100.&&h.gain<2.&&abs(h.balance)<.001*(h.target+1.),"Energy or pressure lost "+std::to_string(h.gain));
            }
            prior=h;
        }
    }
    out<<"\n";
}
void corner(std::ostream& out,const fs::path& dir){
    out<<"## When the ball also hits the front tire\n\n"
         "Start 7 m from the ball with the rear axle offset to either side. A negative offset places the ball on the left. Compare direct readings at all four hubs with the separate pressure and tire impulses on the ball. Work includes rotation. The residual is the error in independently integrating the change in car momentum against the shell and wheel contact work.\n\n"
         "| km/h | Offset m | Tire | Panel N s | Tire N s | Panel kJ | Tire kJ | Residual J |\n"
         "|---:|---:|---|---:|---:|---:|---:|---:|\n";
    auto c=std::make_unique<Car>();
    for(int v:{150,200})for(double y:{-.7,.7,-.93,.93,-1.05,1.05}){
        auto run=std::make_unique<Recording>();
        bool exportTest=v==150&&y==.93;
        auto h=shoot(*c,P::Ball,v,y,1,exportTest?run.get():nullptr);
        int hit=y>0.?1:0;
        out<<"| "<<v<<" | "<<y<<" | "<<wheelName(hit)<<" | "<<h.impulse<<" | "<<h.wheel<<" | "
           <<h.target*.001<<" | "<<h.wheelWork*.001<<" | "<<h.balance<<" |"<<std::endl;
        require(h.direct==1&&h.simultaneous==1&&h.impulse>100.&&h.wheel>30.&&h.wheelWork>1000.&&
                h.gain<2.&&abs(h.balance)<.001*(h.energy+1.),"Wheel energy or contact mismatch");
        for(int i=0;i<4;i++)require(abs(c->state.wheels[i].transfer.external-(i==hit?h.wheel:0.))<1.e-5,
                                    "Tire impulse on the wrong side");
        if(exportTest){
            auto lab=std::make_unique<ImpactLab>();
            fs::path path=dir/"corner.csv";
            require(lab->capture(*run,c->state)&&lab->clip.object==h.contact&&lab->clip.exportData(path),
                    "Missing wheel and panel strike");
            std::ifstream in(path);std::string line,tail;
            std::getline(in,line);
            require(line.ends_with(",target_wheel_impulse_Ns,target_wheel_work_J"),"Missing wheel export");
            while(std::getline(in,line))if(!line.empty())tail=line;
            auto col=tail.rfind(',');
            require(col!=std::string::npos,"Missing last wheel value");
            auto prior=tail.rfind(',',col-1);
            require(prior!=std::string::npos&&abs(std::stod(tail.substr(prior+1,col-prior-1))-h.wheel)<.001&&
                    abs(std::stod(tail.substr(col+1))-h.wheelWork)<.001,"Wheel measurement not held after release");
        }
    }
    out<<"\n";
}
void sweep(std::ostream& out,int start,int stride){
    out<<"## One km/h at a time\n\n"
         "Four setups, each driven from 66 to 200 km/h with fixed steering. Check for skipped contacts and discontinuities at the transition to panel loading.\n\n";
    table(out);
    auto c=std::make_unique<Car>();
    for(auto prop:{P::Ball,P::Barrel,P::Pin,P::Pair}){
        double previous=0.;
        for(int v=start;v<=200;v+=stride){
            auto h=shoot(*c,prop,v);
            row(out,prop,v,0.,h);
            require(h.first>0,"Target missed at "+std::to_string(v));
            if(stride==1)require(h.speed>previous&&(!previous||h.speed-previous<1.),
                                 "Discontinuity at "+std::to_string(v));
            previous=h.speed;
        }
    }
}
void angles(std::ostream& out){
    out<<"## Offset and oblique approaches\n\n";
    auto c=std::make_unique<Car>();
    for(double yaw:{0.,-.16,.16}){
        out<<"Yaw "<<yaw/deg<<"°.\n\n";table(out);
        for(auto prop:{P::Ball,P::Barrel,P::Pin,P::Pair})
            for(double y:{-1.6,-1.2,-.91,-.6,-.3,0.,.3,.6,.91,1.2,1.6}){
                auto h=shoot(*c,prop,167,y,1,nullptr,nullptr,yaw);
                row(out,prop,167,y,h);
                if(abs(y)<=.91)require(h.first>0,"Lost the corner of the car");
                require(h.speed<99.&&h.spin<580.&&h.pressure<.74,"Oblique stability");
            }
        out<<"\n";
    }
}
bool contains(const fs::path& file,std::string phrase){
    std::ifstream in(file);
    for(std::string line;std::getline(in,line);)if(line.find(phrase)!=std::string::npos)return true;
    return false;
}
void recovery(std::ostream& out,const fs::path& dir){
    out<<"## Restarting a strike in progress\n\n";
    auto c=std::make_unique<Car>();auto test=std::make_unique<Car>();
    auto run=std::make_unique<Recording>(),tail=std::make_unique<Recording>(),restored=std::make_unique<Recording>();
    for(auto prop:{P::Ball,P::Barrel,P::Pair}){
        auto h=shoot(*c,prop,110,0.,1,run.get(),nullptr,0.,154);
        require(run->verify()==-1&&run->hasSqueeze()&&run->firstTarget()==L::first,"Missing target recording");
        auto key=std::to_string(int(prop));
        auto location=dir/("during-"+key+".pgr");
        run->seek(*test,h.peakAt);
        auto& driven=test->state.driven;
        require(driven.count==h.direct&&driven.face(L::first)&&driven.faces[0].impulse>0.&&Recording::acceptable(*test),
                "Missing active collision at peak compression");
        auto before=test->hash();
        tail->begin(*test);
        for(int i=h.peakAt;i<run->size();i++)tail->record(*test,run->applied(i));
        require(test->hash()==h.hash&&tail->save(location)&&restored->load(location)&&restored->verify()==-1&&
                restored->finalHash()==h.hash,"Incomplete moving object restore");
        restored->seek(*test,0);
        require(test->hash()==before&&test->state.driven==tail->initial().driven,"Incorrect start of restored strike");
        int count=0;
        for(int i=0;i<=restored->size();++i){
            if(i)restored->play(*test,i-1);
            auto now=telemetry::measure(test->state)[telemetry::Squeeze];
            require(now==restored->channels(i,telemetry::Squeeze)&&now==run->channels(i+h.peakAt,telemetry::Squeeze),
                    "Movement graph mismatch");
            count+=4;
        }
        auto lab=std::make_unique<ImpactLab>();
        require(lab->capture(*run,c->state)&&lab->clip.object==h.contact&&lab->clip.first>0,"Wrong lab fixture");
        auto path=dir/("press-"+key+".csv");
        auto graph=dir/("graph-"+key+".csv");
        auto all=dir/("all-"+key+".csv");
        require(lab->clip.exportData(path)&&run->writeCSV(all)&&
                run->writeChannels(graph,telemetry::Squeeze,0,run->size()),"Missing exported signals");
        require(contains(path,"target_squeeze_mm")&&contains(dir/("press-"+key+"-patches.csv"),",loose object,")&&
                contains(all,"ball_squeeze_mm"),"Missing target columns");
        out<<"- "<<b::propNames[int(prop)]<<". At "<<2*h.peakAt<<" ms the deepest contact was "
           <<h.pressure*1000.<<" mm. "<<count<<" restored graph values and the final state "
           <<std::hex<<h.hash<<std::dec<<" matched.\n";
        restored->seek(*test,0);
        auto valid=test->state.driven;
        auto& check=test->state.driven;
        check.count=MarkerLoads::limit+1;require(!Recording::acceptable(*test),"Bad count");check=valid;
        check.ids[0]=Markers::limit;require(!Recording::acceptable(*test),"Bad object index");check=valid;
        check.kinds[0]=0;require(!Recording::acceptable(*test),"Bad type");check=valid;
        check.faces[0].work=NAN;require(!Recording::acceptable(*test),"NaN work");check=valid;
        check.faces[0].normal={};require(!Recording::acceptable(*test),"Empty axis");check=valid;
        check.count=2;check.ids[1]=check.ids[0];check.kinds[1]=check.kinds[0];
        require(!Recording::acceptable(*test),"Duplicate compressed object");check=valid;
        test->spec.road.contactLaw=0;require(!Recording::acceptable(*test),"Impulse-only solver during pressure");
        test->spec.road.contactLaw=42;require(!Recording::acceptable(*test),"Unsupported mass");
    }
    out<<"\n";
}
void timings(std::ostream& out){
    out<<"## Braking after the shot\n\n"
         "Coast on the original line and brake at full demand after the indicated delay from first contact. The ball can avoid the drum even when the car then reaches it.\n\n"
         "| Input | Delay ms | Pins down | Drums hit | Direct hits | Stop x m |\n"
         "|---|---:|---:|---:|---:|---:|\n";
    auto g=std::make_unique<Game>();
    for(auto raw:{true,false})for(int ms:{250,400}){
        b::demo::stage(*g,b::preset(16));
        if(!raw)g->flags=0;
        int first=-1;
        auto& m=g->car.state.markers;
        for(int t=1;t<=3150;++t){
            g->tick({0.,0.,double(first>=0&&2*(t-1-first)>=ms),0.,true});
            if(first<0&&m.count)first=t;
        }
        auto& tally=g->passage.tally;
        out<<"| "<<(raw?"Direct":"Shaped")<<" | "<<ms<<" | "<<tally.pins()<<" | "<<tally.drums()
           <<" | "<<m.strikes<<" | "<<g->car.state.body.p.x<<" |"<<std::endl;
        require(tally.pins()==2&&tally.drums()==int(ms>300)&&m.strikes==1u+(ms>300),
                "Shot cannot be played with delayed brake input");
    }
    out<<"\n";
}
void weight(std::ostream& out,const fs::path& dir){
    namespace v=pg::variation;
    auto owner=std::make_unique<Game>();auto& g=*owner;
    auto p=b::preset(16);
    b::demo::stage(g,p);
    require(g.car.spec.road.objectWeight()==100&&p.track.props(0)==P::Ball,"Heavy hitter start");
    for(int t=0;t<3250;++t)g.tick({0.,0.,double(g.car.state.markers.count>0),0.,true});
    auto initial=g.car.hash();
    require(g.run.hasSqueeze()&&g.run.verify()==-1&&g.run.save(dir/"heavy.pgr"),"No loaded target");
    v::Source src;src.read(g.run,g.label());
    require(src.fresh&&src.available(v::TargetMass)&&src.target==L::first&&src.original(v::TargetMass)==100.&&
            src.suggested(v::TargetMass)==200.,"Mass choice not offered");
    out<<"## Heavy hitter\n\nLane code "<<p.code()<<".\n\n"
         "Coast at the 100 km/h preset, then brake as soon as the ball moves. Repeat the original brake timing at each mass. The pins change mass in the same proportion. Measurements track the same blue ball, even if a different object reaches the car later.\n\n"
         "| Mass | Ball kg | Top km/h | Squeeze mm | To ball kJ | Normal N s | Body mm | Damage % | Drums hit | Pins down |\n"
         "|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    auto cold=std::make_unique<Recording>(),variant=std::make_unique<Recording>();
    auto car=std::make_unique<Car>();
    double light=0.;
    for(int value:{50,100,150,200}){
        v::StudyResult result;library::Progress progress;
        require(v::run(src,{v::TargetMass,double(value)},g.run,*variant,result,progress)==v::Status::Ready,"Mass replay failed");
        auto& m=result.b;
        out<<"| "<<value<<"% | "<<m.targetKg<<" | "<<m.targetSpeed<<" | "<<m.squeeze*1000<<" | "
           <<m.targetWork*.001<<" | "<<m.targetImpulse<<" | "<<m.crush<<" | "<<m.damage<<" | "
           <<m.tally.drums()<<" | "<<m.tally.pins()<<" |"<<std::endl;
        require(result.original==initial&&g.car.hash()==initial&&result.ticks==g.run.size()&&
                ((result.original==result.modified)==(value==100)),"Changed original or ineffective weight");
        g.run.seek(*car,0);car->spec.road.contactLaw=value==100?1:value;
        for(int t=0;t<g.run.size();t++){
            require(g.run.applied(t)==variant->applied(t),"Changed input");
            car->step(g.run.applied(t));
        }
        require(car->hash()==result.modified&&result.focus.group==telemetry::Squeeze&&
                abs(m.targetKg-.215*value)<1.e-6&&m.targetSpeed>60.,"Mass experiment disagrees with direct solve");
        if(value==50){
            require(m.targetWork>4500.&&m.squeeze>.13&&m.targetImpulse>250.,"No pressure on the light ball");
            light=m.crush;
        }
        if(value==100)require(!m.tally.drums()&&m.tally.pins()==2,"Ball missed pair");
        if(value==200){
            require(m.tally.drums()==1&&!m.tally.pins(),"Heavy ball did not hit the drum");
            require(m.crush>light+30.&&m.squeezePeak&&m.targetWork>8000.,"Missing mass response");
            require(variant->save(dir/"double.pgr")&&cold->load(dir/"double.pgr")&&cold->finalHash()==car->hash()&&
                    cold->verify()==-1&&cold->hasSqueeze(),"Did not store adjusted target mass");
            cold->seek(*car,cold->size());require(car->spec.road.objectWeight()==200,"Target mass reset on load");
        }
    }
    for(double mass:{0.,49.,51.,100.5,205.}){
        v::StudyResult result;library::Progress progress;
        require(v::run(src,{v::TargetMass,mass},g.run,*variant,result,progress)==v::Status::Unavailable,"Bad mass accepted");
    }
    out<<"\nAll "<<g.run.size()<<" steering and pedal commands stayed identical in each drive. The 200% run also matched after a cold load. The size, contact materials and damping are game estimates.\n\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"loose";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Loose objects against the body\n\n";
        if(argc>2&&std::string(argv[2])=="--series"){sweep(out,66,1);return 0;}
        if(argc>2&&std::string(argv[2])=="--angles"){angles(out);return 0;}
        rigid(out);
        if(argc<=2){direct(out,dir);corner(out,dir);recovery(out,dir);timings(out);}
        weight(out,dir);
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
