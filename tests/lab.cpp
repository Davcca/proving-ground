#include "lab.hpp"
#include <bit>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
using namespace pg;
namespace {
struct Summary {
    double first=0,kmh=0,angle=0,impulse=0,peak=0,stroke=0,flat=0,peakForce=0;
    double initial=0,work=0,loss=0,residual=0,cart=0,cartWork=0,mismatch=0;
    double yaw=0,earlyYaw=0,door=0,back=0,side=0,pillar=0,roof=0,lift=0,opposite=0;
    double x=0,y=0,z=0,skin=0,curtain=0,seats=0,driver=0;
    int lamps=0,bags=0,broken=0,touched=0,cut=0,glass=0;
    std::array<Attachment,mountCount> mounts{};
    Zone zone{};
    bool good=true;
};
Summary run(Launch test,double h,const Setup& cfg={}){
    Car c;test.position(c,cfg);
    auto& a=c.state;auto& m=a.shell.impactFrame;auto& t=a.trolley;
    Summary s;auto& d=frameDef();
    auto energy=[&]{auto e=c.metrics();return e.kinetic+e.potential+e.spin+t.kinetic();};
    double initial=energy(),work=0,cartWork=0;
    auto atStart=c.metrics();
    s.initial=atStart.kinetic+atStart.spin+t.kinetic();
    for(int k=0;k<int(std::llround(.5/h));++k){
        c.step(Launch::neutral,h);
        s.good&=c.healthy()&&work<=m.work&&cartWork<=t.work;
        work=m.work;cartWork=t.work;
        if(t.enabled())s.mismatch=max(s.mismatch,norm(t.impulse+a.shell.fixtureImpulse()));
        if(!s.good)break;
        if(a.clock<.21)s.earlyYaw=angle(a.body.r.a)/deg;
        if((k+1)%max(1,int(std::llround(spec::tick/h)))==0){
            s.skin=max(s.skin,survey(a.shell).peak);
            s.pillar=max(s.pillar,indentation(a.shell,Zone::BPost,test.hand()));
            s.roof=max(s.roof,indentation(a.shell,Zone::RoofRail,test.hand()));
        }
        for(auto& panel:m.hood)s.lift=max(s.lift,panel.rise);
    }
    s.good&=m.hit()&&validFrame(m,true)&&t.healthy()&&energy()<=initial+1.&&
            (!a.ev.cut||a.lighting.signal==Controls::Hazards);
    if(!s.good)return s;
    auto surveyResult=survey(a.shell);
    s.first=m.contactTime;s.kmh=m.speed*3.6;s.angle=m.angle/deg;
    s.peak=m.peakDisplacement;s.stroke=m.stroke;s.flat=surveyResult.permanent;
    s.peakForce=m.peakLoad;s.impulse=m.impulse;s.touched=m.touched;s.broken=m.broken;
    s.work=m.work+m.ruptureWork;s.cart=t.maxSet;s.cartWork=t.work;
    s.loss=m.loss+a.shell.frictionWork;
    s.residual=m.external-(m.spring+m.modal+s.work+s.loss+m.tyreWork+m.carriedEnergy);
    s.yaw=angle(a.body.r.a)/deg;s.bags=m.airbags;s.cut=int(a.ev.cut);
    auto ms=[&](double t){return t?1000.*(t-m.contactTime):-1.;};
    s.curtain=ms(m.curtainsAt);s.seats=ms(m.seatsAt);s.driver=ms(m.frontAt);
    s.zone=d.patch[m.firstNode].zone;
    auto p=d.patch[surveyResult.node].at;
    s.x=p.x;s.y=p.y;s.z=p.z;
    s.lamps=int(m.lamps[0]>.25)+int(m.lamps[1]>.25);
    s.mounts=m.mounts;
    for(int i=0;i<int(Pane::Count);i++)if(m.panes[i].intensity>.1)s.glass|=1<<i;
    int hand=test.hand();
    s.door=indentation(a.shell,Zone::FrontDoor,hand);
    s.back=indentation(a.shell,Zone::BackDoor,hand);
    s.side=indentation(a.shell,Zone::DoorBar,hand);
    s.opposite=indentation(a.shell,Zone::FrontDoor,-hand);
    return s;
}
bool replayTest(fs::path dir){
    Launch test{ImpactCase::MPDB,50,0};
    Car c;test.position(c);
    // Start the recording mid-pulse, including both deformed structures.
    for(int i=0;i<60;++i)c.step(Launch::neutral);
    if(!(c.state.trolley.work>100&&c.state.shell.impactFrame.load>1.e4))return false;
    Recording run;run.begin(c);
    for(int i=0;i<90;++i)run.record(c,Launch::neutral);
    fs::path file=dir/"inside.pgr";
    Recording copy;
    if(!run.save(file)||!copy.load(file)||copy.verify()!=-1)return false;
    Car restored;
    for(int k=0;k<=run.size();k+=15){
        run.seek(c,k);copy.seek(restored,k);
        if(c.hash()!=restored.hash()||!(c.state==restored.state))return false;
    }
    auto last=c.hash();
    c.state.shell.impactFrame.episodeNode=pointLimit;
    run.begin(c);
    if(!run.save(file)||copy.load(file))return false;
    c.state.shell.impactFrame.episodeNode=0;
    c.state.shell.impactFrame.point[0].velocity.y=std::numeric_limits<float>::quiet_NaN();
    run.begin(c);
    if(!run.save(file)||copy.load(file))return false;
    copy.seek(restored,copy.size());fs::remove(file);
    return last==restored.hash();
}
bool dieTest(fs::path dir){
    for(int i=0;i<200;++i){
        M pose=rx(6.28*noise(i))*ry(6.28*noise(i+250))*rz(6.28*noise(i+500));
        Impression mark;mark.press(pose.a,pose.c,pose.a*.05765+pose.b*.22);
        auto keep=mark;
        mark.press(-pose.a,pose.c,-pose.a*.026);
        if(!mark.valid()||mark!=keep||abs(mark.stroke-576)>1||norm(mark.normal()-pose.a)>.0071||
           norm(mark.axis()-pose.c)>.015||abs(dot(mark.normal(),mark.axis()))>1.e-10)return false;
    }
    Launch test;
    Car car;test.position(car);
    for(int i=0;i<60;++i)car.step(Launch::neutral);
    auto& stamps=car.state.shell.impactFrame.impressions;
    if(std::count_if(stamps.begin(),stamps.end(),[](auto p){return p.stroke>300;})<15)return false;
    Recording run;run.begin(car);
    for(int i=0;i<196;++i)run.record(car,Launch::neutral);
    uint64_t expected=car.hash();
    auto after=stamps;
    Recording fresh;auto file=dir/"pressed.pgr";
    if(!run.save(file)||!fresh.load(file)||fresh.verify()!=-1)return false;
    fresh.seek(car,0);
    if(stamps==after)return false;
    fresh.seek(car,fresh.size());
    if(car.hash()!=expected||stamps!=after)return false;
    stamps[0].stroke=250;stamps[0].x=0;stamps[0].y=0;stamps[0].z=0;
    run.begin(car);
    if(!run.save(file)||fresh.load(file))return false;
    fs::remove(file);return true;
}
// Both moving faces must be closed solids, including from the back and at
// a narrow edge. Verify that derivatives agree with the reported reaction.
bool gradients(){
    for(auto kind:{TrolleyType::Progressive,TrolleyType::Side}){
        Trolley t;t.start(kind,{},0,0);
        for(int i=0;i<t.size();i++)t.cells[i].compression=.125+.032*std::sin(.5*(i%t.columns()))+.001*(i/t.columns());
        TrolleyFace sled(t,{});
        V p={t.face()-.096,t.transverse()-.146,.031};
        for(V q:{p,V{t.face()-.24,t.transverse()+.5*t.width()+.011,0.},V{1.4,t.transverse(),0.},V{1.65,t.transverse(),t.low()-.515}}){
            auto hit=[&](V at){
                Footprint f;
                if(!sled.sample(t,sled.frame*at,.053,.12,f))f.gap=1.e7;
                return f;
            };
            auto test=hit(q);V grad{};
            if(abs(test.gap)>.115||abs(norm(test.normal)-1.)>1.e-7)return false;
            for(int j=0;j<3;j++){
                V x{};x[j]=1.e-6;
                grad[j]=(hit(q+x).gap-hit(q-x).gap)*5.e5;
            }
            if(norm(sled.frame.r*grad-test.normal)>2.e-5)return false;
        }
    }
    return true;
}

bool rigTest(){
    auto c=std::make_unique<Car>();
    for(auto launch:{Launch{},Launch{ImpactCase::Passenger},Launch::measured(Study::Pole),
                     Launch{ImpactCase::HeadOn,50.},Launch{ImpactCase::Side,32.,9.}}){
        launch.position(*c);
        auto& a=c->state;
        auto& f=a.shell.impactFrame;
        const bool miss=launch.offset>5.;
        const double speed=launch.side()?launch.kmh/3.6:0.;
        const double coast=launch.study==Study::Pole?.200:.100;
        auto energy=[&]{auto m=c->metrics();return m.kinetic+m.spin+m.potential;};
        auto prev=Platform::at(c->spec,a);
        double start=energy(),peak=0.;
        for(int i=0;i<270;i++){
            c->step(Launch::neutral);
            auto p=Platform::at(c->spec,a);
            if(!c->healthy()||norm(p.velocity)>norm(prev.velocity)+1.e-9)return false;
            if(!f.hit()||a.clock<=f.contactTime+coast){
                if(abs(norm(p.velocity)-speed)>1.e-8||norm(p.travel-p.velocity*a.clock)>1.e-9)return false;
            }
            if(f.hit()&&a.clock>=f.contactTime+coast+.180){
                if(norm(p.velocity)>1.e-9||abs(norm(p.travel)-speed*(f.contactTime+coast+.090))>1.e-8)return false;
            }
            // Compare against a separately integrated distance over the tick.
            if(norm(p.travel-prev.travel-(p.velocity+prev.velocity)*(.5*spec::tick))>1.3e-6)return false;
            if(!launch.side()&&a.roadWork!=0.)return false;
            if(!f.hit()){
                peak=max(peak,energy()-start);
                if(energy()-start-a.roadWork>1.)return false;
            }
            prev=p;
        }
        if(f.hit()==miss)return false;
        // The right-side launch gains measurable energy before impact.
        // Accounting for input at the moving contact must explain the rise.
        if(launch.kind==ImpactCase::Passenger&&peak<5.)return false;
    }
    return true;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/lab-verification";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<std::fixed<<std::setprecision(3);
    auto& d=frameDef();
    bool pass=true;
    auto check=[&](bool ok,const std::string& title){
        pass&=ok;out<<(ok?"- PASS  ":"- **FAIL**  ")<<title<<"\n";if(!ok)std::cerr<<title<<'\n';
    };
    out<<"# Impact laboratory\n\nLocal simulation results on the game vehicle with a 75 kg driver. The effective properties have been tuned against separate US vehicle tests. The [model notes](crash-model.md) distinguish test conditions, observations and assumptions.\n\n";
    out<<"The frame has "<<d.outer<<" skin patches and "<<(int(d.patch.size())-d.outer)<<" internal points connected by "<<d.links.size()<<" members in "<<zoneCount<<" sections. For each run, the default 2 ms tick subcycles through contact in 0.0625–0.25 ms steps based on the surface, closing speed and load. The comparison integrates the whole half-second using 0.0625 ms everywhere, or 0.03125 ms for the moving targets.\n\n";
    constexpr int n=int(ImpactCase::Count);
    Summary results[n];bool valid=true;
    out<<"|Test|km/h|First contact ms|Peak kN|Impulse kN s|Local peak mm|Skin with flex mm|Set mm|Cart set mm|Δ impulse %|Δ set %|Work balance %|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int i=0;i<n;++i){
        Launch task{ImpactCase(i)};task.kmh=task.reference();
        auto a=run(task,spec::tick);results[i]=a;
        auto b=run(task,task.mobile()?.00003125:.0000625);
        double di=100*(a.impulse/b.impulse-1),ds=100*(a.flat/b.flat-1);
        double ratio=100*a.residual/a.initial;
        out<<'|'<<task.title()<<'|'<<task.kmh<<'|'<<1000*a.first<<'|'<<.001*a.peakForce<<'|'<<.001*a.impulse<<'|'<<1000*a.peak<<'|'<<1000*a.skin<<'|'<<1000*a.flat<<'|'<<1000*a.cart<<'|'<<di<<'|'<<ds<<'|'<<ratio<<"|\n"<<std::flush;
        valid&=a.good&&b.good&&a.work>2000&&a.cut&&a.mismatch<1.e-6&&a.first>.08&&a.first<.09&&abs(di)<5.&&abs(ds)<5.&&abs(ratio)<2.;
    }
    out<<"\nPeak force uses the finest instantaneous section load. The player displays the average over each 2 ms sample. Impulse is the time integral of the normal forces on the body. The last column compares interface work delivered to the car with permanent work, rupture, damping, sliding, work transferred to the tyres and stored modal energy, divided by initial combined kinetic energy. Direct obstacle loads on the wheels are separate. Set is the largest residual exterior coordinate. It does not measure cabin intrusion.\n\n";
    out<<"Local peak uses every substep and includes internal parts. Skin with flex reports maximum attached exterior movement including elastic body modes at the same 2 ms intervals as the player.\n\n";
    check(valid,"All eight launches reach the target, remain finite, lose mechanical energy, isolate drive and keep impulse and set within 5% of the finer run. The work residual is under 2% of incoming energy.");
    check(rigTest(),"Both side launches coast for 100 ms after contact and the US rig for 200 ms. The stop takes 180 ms. Velocity integrates to the recorded travel. A miss keeps coasting and a fixed road contributes no work. Platform work accounts for the right-side rise before contact.");
    check(gradients(),"Face, edge, underside and backing plate contact normals match finite differences.");
    auto& l=results[0];auto& r=results[5];auto& w=results[2];auto& h=results[1];auto& a=results[7];auto& b=results[6];
    check(abs(l.angle-75)<.15&&abs(r.angle-75)<.15&&abs(l.kmh-32)<.2&&abs(l.yaw+r.yaw)<2&&l.earlyYaw>1&&abs(l.flat-r.flat)<.01,"Both side-pole launches have 75° approaches with opposite yaw and similar local set.");
    check(l.door>.12&&l.opposite<.005&&l.side>.01&&l.roof>.01&&l.pillar>.01&&l.lamps==0&&
          (l.glass&(1<<int(Pane::Left)))&&(l.glass&(1<<int(Pane::Roof)))&&(l.glass&(1<<int(Pane::Front)))&&
          !(l.glass&(1<<int(Pane::Right))),"Door bar, pillar and roof rail carry load. The far door, far glazing and headlamps stay intact.");
    check(w.lift>.12&&w.lift<.32&&w.lamps==2&&w.bags&DriverBag&&w.touched>h.touched&&h.flat>w.flat+.08,"The wall folds the hood and both lights. The narrow frontal pole crushes deeper over fewer patches.");
    bool complete=true;
    for(auto& row:results)for(auto& part:row.mounts)for(int j=0;j<3;j++){
        bool broken=part.mask&(1u<<j);
        complete&=broken==(part.brokenAt[j]>0.);
        if(broken)complete&=part.peakElastic[j]>1.&&part.opened>=row.first&&part.brokenAt[j]>=part.opened;
    }
    check(complete,"Each failed retainer has a timestamp and carried elastic load before separation.");
    auto& offset=results[3];
    bool clean=true;
    for(auto& part:l.mounts)clean&=!part.mask&&!part.disconnected;
    auto faster=run({ImpactCase::Wall,55},spec::tick);
    for(int j:{0,1})clean&=w.mounts[j].mask==3&&w.mounts[j].disconnected>=w.first&&
                           h.mounts[j].mask==2&&!h.mounts[j].disconnected&&faster.good&&
                           faster.mounts[j].mask==7&&faster.mounts[j].disconnected>=faster.first;
    check(clean&&offset.mounts[0].disconnected>offset.first&&!offset.mounts[1].disconnected&&
          !offset.mounts[1].mask&&offset.mounts[4].mask&&!offset.mounts[5].mask&&b.mounts[0].mask&&!b.mounts[1].mask,
          "The center post breaks only the lower headlamp lugs and leaves both lights powered. Wall impacts sever both circuits, retaining the outer mounts at 50 km/h and releasing all six at 55. The corner and mobile frontal strikes leave the far mounts intact. The side pole leaves all 24 lugs intact.");
    auto rear=run({ImpactCase::Rear,50,.5},spec::tick);
    check(rear.mounts[2].mask&&rear.mounts[2].disconnected>rear.first&&!rear.mounts[3].disconnected&&
          !rear.mounts[0].mask&&!rear.mounts[1].mask,"A rear offset post disconnects the struck tail lamp independently of the front lamps.");
    out<<"\n|Test|Left lamp lugs lost|Right lamp lugs lost|Left cover lugs lost|Right cover lugs lost|Left circuit opens ms|Right circuit opens ms|\n|---|---:|---:|---:|---:|---:|---:|\n";
    for(int i:{1,2,-1,3,6,4}){
        int base=i==4?2:0;
        auto& m=i==-1?faster:results[i];
        out<<'|'<<(i==-1?"Full width, 55 km/h":Launch{ImpactCase(i)}.title())<<'|';
        for(int k:{0,1,4,5})out<<std::popcount(m.mounts[base+k].mask)<<'|';
        for(int k:{0,1}){
            double time=m.mounts[base+k].disconnected;
            if(time)out<<1000*(time-m.first);else out<<"live";
            out<<'|';
        }
        out<<'\n';
    }
    out<<"\nThe table uses front modules except on the rear launch. Each has three lugs. Circuit opening times are relative to the first body contact. These are estimated bracket responses, with no measured Tesla pull-out data.\n";
    check(a.cart>.1&&b.cart>.3&&a.cartWork>25000&&b.cartWork>50000&&a.door>.05&&a.back>.05&&a.touched>l.touched&&b.mismatch<1.e-6&&a.mismatch<1.e-6,"A moving side barrier engages both doors. Both honeycombs take work and receive equal and opposite impulses.");
    out<<"\n|Test|First zone|Patches touched|Ruptures|Door mm|Rear door mm|Door bar mm|B-pillar mm|Roof rail mm|Hood rise mm|Body plastic and rupture kJ|Trolley plastic kJ|Yaw at 0.5 s °|\n|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int i=0;i<n;i++){
        auto& m=results[i];
        out<<'|'<<Launch{ImpactCase(i)}.title()<<'|'<<section(m.zone).name<<'|'<<m.touched<<'|'<<m.broken<<'|'<<1.e3*m.door<<'|'<<1.e3*m.back<<'|'<<1.e3*m.side<<'|'<<1.e3*m.pillar<<'|'<<1.e3*m.roof<<'|'<<1.e3*m.lift<<'|'<<m.work*.001<<'|'<<m.cartWork*.001<<'|'<<m.yaw<<"|\n";
    }
    out<<"\nThe B-pillar and roof rail columns show peak 3D displacement sampled every 2 ms, including elastic deflection. Door and door bar columns use the 0.5 s state on the selected side. Hood rise is the peak of the coupled longitudinal folding modes. Failed links include spot joints and skin links.\n\n";
    auto plus=run({ImpactCase::Side,32,.5},spec::tick);
    auto minus=run({ImpactCase::Side,32,-.5},spec::tick);
    auto slow=run({ImpactCase::Side,12,0},spec::tick);
    auto small=run({ImpactCase::MPDB,50,.5},spec::tick);
    out<<"Moving the launch aim by 1.0 m moved the deepest exterior patch from x = "<<minus.x<<" to "<<plus.x<<" m. Reducing the side-pole speed to 12 km/h changed residual set from "<<1000*l.flat<<" to "<<1000*slow.flat<<" mm.\n\n";
    check(plus.good&&minus.good&&plus.x>minus.x+.6&&slow.good&&slow.work<.45*l.work&&slow.flat<.65*l.flat,"Offset moves the damage and speed changes the severity.");
    out<<"\nVisual restraint onset after contact in ms. A dash means the group stayed stowed. These are game cues, independent of the structural solve.\n\n"
       <<"|Test|Front|Curtains|Seat bags|\n|---|---:|---:|---:|\n";
    for(int i=0;i<n;++i){
        auto& m=results[i];
        out<<'|'<<Launch{ImpactCase(i)}.title()<<'|';
        for(double t:{m.driver,m.curtain,m.seats}){
            if(t<0)out<<"–";else out<<t;
            out<<'|';
        }
        out<<'\n';
    }
    constexpr int lateral=BothCurtains|SeatBags;
    auto timely=[](const Summary& s){return s.bags==lateral&&s.curtain>2&&s.curtain<10.&&s.seats==s.curtain;};
    check(timely(l)&&timely(r)&&timely(a)&&!slow.bags&&!results[4].bags,
          "The side launches start both curtains and seat bags within the first 10 ms. The gentle pole tap and rear strike leave them stowed.");
    check(w.bags==DriverBag&&h.bags==DriverBag&&offset.bags==(lateral|DriverBag)&&b.bags==(lateral|DriverBag),
          "A centred frontal impact opens the driver bag. Severe frontal overlap adds side protection.");
    {
        Car car;
        Launch{ImpactCase::Wall,50}.position(car);
        auto& q=car.state;
        auto& f=q.shell.impactFrame;
        auto at=q.body.r;
        q.clock=.025;
        q.body.r=ry(.4*pi);q.w=Y*2.;rollover(q);
        bool roll=!f.airbags;
        q.body.r=rx(.4*pi);q.w=X*2.;rollover(q);
        roll&=f.airbags==BothCurtains&&f.curtainsAt==q.clock&&!f.hit();
        q.body.r=at;q.w={};
        for(int i=0;i<80;i++)car.step(Launch::neutral);
        check(roll&&f.curtainsAt==.025&&f.deployment==.025&&f.frontAt>f.contactTime&&f.airbags==(DriverBag|BothCurtains),
              "Roll can initiate the curtains before contact. A subsequent wall hit fires the driver bag independently without re-timing the curtains.");
    }
    check(small.good&&small.mismatch<1.e-6&&abs(small.residual)<.02*small.initial,"Glancing mobile frontal strike closes the interface work budget.");
    {
        ImpactClip clip;
        clip.preset({});
        auto t=clip.probe(clip.trace[clip.peakOffset].point);
        auto& f=clip.frames.back().shell.impactFrame;
        double impulse=0,work=0,integral=0;int touched=0;
        for(auto& p:f.point){impulse+=p.impulse;work+=p.work;touched+=p.impulse>0;}
        for(auto& g:t.samples)integral+=g.load*spec::tick;
        double sliding=0.;int count=0;
        for(auto& p:f.point){
            sliding+=p.rubbing;
            if(p.tool==Counterface::Pole&&p.poleMM>950&&p.poleMM<1670)count++;
        }
        check(count==touched&&count>20&&sliding>10.&&abs(sliding-clip.frames.back().shell.frictionWork)<.05,
              "Per-patch marks preserve the pole position and recover the full interface sliding work.");
        check(t&&t.firstContact>0&&t.peakOffset>=t.firstContact&&t.peakForce>=t.firstContact&&
              abs(integral-t.samples.back().impulse)<.001&&abs(impulse-f.impulse)<.05&&
              touched==f.touched&&abs(work-f.work)<1&&t.samples[t.peakOffset].travel>.15&&
              t.peakOffset==clip.peakOffset&&abs(t.samples[t.peakOffset].travel-clip.travelMax())<1.e-6&&
              t.samples[t.peakOffset].travel>t.samples.back().travel+.005&&
              t.samples[t.peakForce].load>500.&&clip.probe(-1).id<0,
              "Per-patch probes recover total impulse and plastic work. The probe force trace integrates to the impulse of the selected point.");
        bool saved=clip.exportData(dir/"side.csv",t.id);
        std::ifstream ribs(dir/"side-hood.csv");
        std::string row;int lines=0;
        while(std::getline(ribs,row))lines++;
        check(saved&&lines==1+17*(clip.end()+1)&&d.faces.size()>3200&&fs::file_size(dir/"side-patches.csv")>100000&&fs::file_size(dir/"side.csv")>25000&&
              fs::file_size(dir/"side-mounts.csv")>1500&&fs::file_size(dir/"side-dimensions.csv")>500000,
              "The horizontal slice has surface connectivity. The probe and the end-state survey export independently of the visible frame.");
    }
    check(replayTest(dir),"A recording starting during contact restores every tested frame on both bodies. Invalid point indices and non-finite mode data are rejected without replacing the good recording.");
    check(dieTest(dir),"The deepest contact retains its cylindrical frame under springback. A mid-impact save and rewind reproduces the marks exactly and rejects a zero contact normal.");
    out<<"\n"<<(pass?"PASS":"FAIL")<<"\n";return pass?0:1;
}
