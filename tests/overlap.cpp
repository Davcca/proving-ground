#include "flat150.hpp"
#include "lab.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace pg;
namespace {
using Room=Compartment;
bool tangent(std::ostream& out){
    double err=0.,gap=0.,normal=0.,lever=0.;
    M spin=rz(.23)*rx(.18)*ry(-.4);
    for(int dir:{-1,1}){
        auto& barrier=site().objects[dir<0?4:5];
        if(dir!=barrier.edge())return false;
        for(int i=0;i<=230;++i){
            V n=Flat150::mirror(-heading(i*.5*deg),dir);
            V q=Flat150::mirror(Flat150::hub-Flat150::origin,dir)+n*.15;
            err=max(err,abs(Flat150::support(n,dir)-dot(q,n)));
            for(double d:{-.032,.019,.0001}){
                SurfaceHit h=Flat150::hit(q+n*d,dir);
                err=max(err,abs(h.gap-d));normal=max(normal,norm(h.normal-n));
            }
            if(i%5)continue;
            for(double k:{0.,.39}){
                V flat=spin.a*k;
                V arm=foldedSupport(spin.b,spec::radius,n,flat);
                auto h=wheelHit(barrier.center+q-arm-.009*n,spin.b,spec::radius,barrier,0,flat);
                gap=max(gap,abs(h.gap+.009));lever=max(lever,norm(h.arm-arm));
            }
        }
        V top=Flat150::mirror(Flat150::hub-Flat150::origin,dir)-X*.162+Z*(.5*Flat150::height+.016);
        auto h=Flat150::hit(top,dir);
        if(norm(h.normal-V{-.6,0,.8})>1.e-8||abs(h.gap-.02)>1.e-8)return false;
    }
    out<<"Largest distance error over the return = "<<err*1000<<" mm, normal error = "<<normal
       <<", wheel contact error = "<<gap*1000<<" mm and arm error = "<<lever*1000<<" mm.\n\n";
    return err<1.e-8&&normal<1.e-8&&gap<5.e-7&&lever<5.e-5;
}
bool shoulder(std::ostream& out){
    double error=0.;
    M basis=rz(-.78)*rx(.391);
    WheelForm f;
    f.press(basis,-basis.a,basis.a*spec::radius,.085,108000.);
    if(f.stroke>0)return false;
    f.press(basis,-basis.a,basis.a*spec::radius,.192,264000.);
    M spin=basis*ry(.643);
    V u=spin.a,folded=f.strain(spin);
    double k=norm(folded);
    if(!(f.valid()&&f.work>0&&k>.02&&norm(folded-u*k)<1.e-8))return false;
    double tip=dot(foldedSupport(spin.b,spec::radius,-u,folded),u);
    if(abs(tip+f.stroke-spec::radius)>1.e-8)return false;
    // The returned support must dominate every sampled point on the skin.
    std::vector<V> points;
    for(int i=0;i<13000;++i){
        double z=-1.+(i+.5)/6500.;
        V n=heading(i*2.39996323)*sqrt(1.-z*z)+Z*z;
        V a=tyreSupport(spin.b,spec::radius,n);
        points.push_back(a-folded*max(0.,dot(u,a)-WheelForm::root));
    }
    for(int j=0;j<571;++j){
        V n=unit(heading(j*.631)+Z*sin(j*1.393));
        V arm=foldedSupport(spin.b,spec::radius,n,folded);
        for(V p:points)error=max(error,dot(arm-p,n));
    }
    f.press(basis,basis.a,-basis.a*spec::radius,.257,410000.);
    out<<"Largest violation of rotating dent support vs 13,000 surface samples in 571 directions = "<<error*1000<<" mm.\n\n";
    return error<1.e-6&&norm(f.strain(spin)-folded)<1.e-8;
}
bool folding(std::ostream& out){
    double worst=0.;
    for(double dt:{.00025,.000125,.0000625}){
        Bulkhead b;
        double input=0,loss=0;
        for(int i=0;i<int(.17/dt);i++){
            double t=i*dt;
            double f=t<=.004?23000.:t<=.034?69000.:t<=.045?-22000.:t<.069?74000.:0.;
            double elastic=0.,kin=0.,set=b.set,old=b.x;
            double work=b.step(f,dt,1.,elastic,kin,loss);
            input+=f*(b.x-old);
            if(!b.valid()||b.set<set||work<0.)return false;
            worst=max(worst,abs(input-(elastic+kin+loss+b.work)));
        }
        if(!(b.work>500.&&b.set>.02&&b.maximum>b.set))return false;
    }
    out<<"Maximum isolated floor work imbalance = "<<worst<<" J through elastic, yielding, reversing and unloading phases.\n\n";
    return worst<1.e-6;
}
bool registration(){
    auto blank=std::make_unique<ImpactFrame>();
    for(auto side:{-1,1}){
        auto& s=Room::sideOf(side);
        Room::Origin start{},now{};
        Pose pose{{.001,.912,-.039},rotation({.421,.218,-.650})};
        for(int j=0;j<Room::anchors;++j){
            start[j]=s.rear[j].position(*blank);
            now[j]=pose*start[j];
        }
        Pose r=Room::align(start,now);
        for(auto& p:s.mark)if(norm(r*p.at-pose*p.at)>1.e-8)return false;
        auto& broken=blank->failure[s.rear[1].member];
        broken=255;if(s.read(*blank,*blank).valid)return false;
        broken=0;if(!s.read(*blank,*blank).valid)return false;
    }
    return true;
}
struct Run {
    Room::Sample final{},late{};
    bool good=true;
    double speed=0.,impulse=0.,set=0.,error=0.,residual=0.,peak=0.;
};
Run extra(Launch test,double h,double equipment=0.,double end=.5){
    Car c;
    test.position(c);
    auto& a=c.state;
    auto& f=a.shell.impactFrame;
    c.spec.load.ballast+=equipment;
    if(equipment){
        c.sprung=ledger(c.spec.load);
        auto p=test.target()-X*(spec::nose+test.kmh*.084/3.6)-Y*test.offset;
        c.place(p,0.,test.kmh/3.6);
    }
    auto base=std::make_unique<ImpactFrame>(f);
    auto& markers=Room::sideOf(test.hand());
    Run b;
    auto initial=c.metrics();
    for(int i=0;i<int(std::llround(end/h));++i){
        double prev=a.shell.impulse;
        c.step(Launch::neutral,h);
        if(!c.healthy()){b.good=false;break;}
        if(!b.speed&&f.hit())b.speed=f.episodeSpeed*3.6;
        b.peak=max(b.peak,(a.shell.impulse-prev)/h);
        if(abs(a.clock-.5)<h*.5){
            b.final=markers.read(*base,f);
            b.impulse=a.shell.impulse;
            b.set=a.wheels[test.hand()<0].form.stroke;
            b.residual=f.external-(f.spring+f.modal+f.tyreWork+f.work+f.loss+f.ruptureWork+a.shell.frictionWork);
            b.error=100.*abs(b.residual)/(initial.kinetic+initial.spin);
        }
    }
    b.late=markers.read(*base,f);
    b.good&=validFrame(f,true)&&b.final.valid&&b.error<2.&&b.final.error<2.;
    return b;
}
bool csv(const fs::path& path,int expected){
    std::ifstream in(path);
    std::string header,s;
    if(!std::getline(in,header))return false;
    auto count=[](const std::string& s){return std::count(s.begin(),s.end(),',');};
    int n=0;
    while(std::getline(in,s)){
        if(count(s)!=count(header))return false;
        ++n;
    }
    return n==expected;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/overlap";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Small overlap and the footwell\n\n"
       <<"Use **Q → 9 → 4** for the passenger side, **5** for the driver. **M** opens the footwell plot. Click a location or use **K** and **L**. **R** jumps to its greatest movement and **F** to the end. **C** changes the projection. Orange tracks the wheel and the centre of its pressure on the car. **E** writes the gauges and wheel telemetry.\n\n"
       <<"The [IIHS Model 3 tables](https://www.iihs.org/ratings/vehicle/tesla/model-3/2026) give centimetres after testing. Values below are mm. A dash means no public counterpart for this point. "
       <<"The [test protocol](https://www.iihs.org/media/b24c70f3-5354-4251-af20-0408adad2cf0/JjvNIg/Ratings/Protocols/current/small_overlap_test_protocol.pdf) defines the fixture, approach and reference points. "
       <<"The [rating protocol](https://www.iihs.org/media/4ff6d6ee-2dc9-459c-a588-1cdcae448531/0ynC3A/Ratings/Protocols/current/small_overlap_rating_protocol.pdf#page=17) describes the directions and aggregation. "
       <<"The simulated rear door opening opposite the impact supplies four reference positions. A rigid fit removes motion of their common frame. Each group uses the largest of three hinge distances, the mean inboard rocker travel or a single toe pan point. "
       <<"The wheel and the loaded body exchange momentum at every active contact. Reported fixture force counts direct wheel and body reactions once. "
       <<"The permanent deformation of the wheel uses a single dominant radial sector. It cannot represent multiple independent dents in the same rim.\n\n"
       <<"We fitted the effective toe pan, floor and cowl parameters using the two right-hand records. The left launch was run afterwards as a separate check. "
       <<"The same frame and constitutive laws apply on both sides. The [first comparison](overlap-initial.md) records the unmodified model's errors. "
       <<"Absolute pedal, seat and gauge coordinates, the fixture backing, equipment position and driveline mass distribution are approximations. The instrumented vehicle masses for these three tests are unknown. "
       <<"Reported residuals come from the end of the half-second game run, checked again at one second. Neither moment is a measurement on a vehicle at rest after recovery. No safety or injury rating is inferred.\n\n"
       <<"## Component tests\n\n"<<std::fixed<<std::setprecision(7);
    int issues=0;
    auto check=[&](bool ok,const char* why){
        out<<"- "<<(ok?"PASS  ":"FAIL  ")<<why<<"\n\n";
        if(!ok){++issues;std::cerr<<why<<"\n";}
    };
    check(tangent(out),"Both sides use the same metre of plate, 150 mm return and 115° swept arc, including vertical corners.");
    check(shoulder(out),"The permanent dent rotates with the hub. An opposite hit cannot move that dent across the rim.");
    check(folding(out),"Floor work is balanced and accumulated set cannot decrease.");
    check(registration(),"A common rotation and translation cancel. Loss of a registration link invalidates the fit.");
    for(auto study:{Study::PassengerOffset,Study::DriverOffset}){
        Launch task=Launch::measured(study);
        int i=task.hand()<0;
        ImpactClip clip;
        clip.preset(task);
        auto& table=clip.intrusion;
        auto& a=clip.frames.back();auto& w=a.wheels[i];
        double mass=ledger(clip.spec.load).kg+4*spec::wheelMass;
        out<<std::setprecision(1)<<"## "<<task.title()<<" at "<<task.kmh<<" km/h\n\n"
           <<(i?"Passenger side, AWD proxy and 234 kg payload":"Driver side, RWD proxy and 150 kg payload")
           <<", "<<mass<<" kg in all. First contact at "<<clip.kmh<<" km/h. "
           <<"Peak 2 ms fixture force "<<clip.forceMax()/1000.<<" kN. The wheel finished with "
           <<w.form.stroke*1000<<" mm radial set. Its peak 2 ms force against the shell was "
           <<*std::max_element(table.force.begin(),table.force.end())*.001<<" kN.\n\n";
        check(table.reference&&table.hand==task.hand()&&!clip.signals&&abs(mass-(i?2058.:1899.))<1.e-6&&
             abs(clip.kmh-task.kmh)<.5&&table.history.size()==251&&clip.object==task.fixture(),
             "The mass, side, speed and body references match the selected launch.");
        bool okay=true;
        double integrated=0.,body=0.,sum=0.;
        for(int k=0;k<=clip.end();++k){
            auto& m=clip.frames[k];
            auto& s=m.shell.impactFrame;
            double impulse=s.impulse;
            for(auto& c:m.wheels)impulse+=c.transfer.external;
            integrated+=clip.trace[k].load*spec::tick;
            body+=table.force[k]*spec::tick;
            okay&=abs(integrated-impulse)<1.e-5&&abs(impulse-m.shell.impulse)<1.e-5&&
                abs(body-m.wheels[i].transfer.impulse)<1.e-5;
            auto& report=table.history[k];
            okay&=report.valid&&report.error<3.;
            for(int j=0;j<Room::count;++j)okay&=!report.disconnected[j]&&report.measured[j]>=0&&report.measured[j]<180.;
        }
        for(double q:w.transfer.zones)sum+=q;
        check(okay&&w.detached&&!a.wheels[1-i].detached&&w.transfer.zones[3]>2000&&abs(body-sum)<.001&&
              w.form.stroke>.015&&w.form.stroke<.084&&w.transfer.loss>0.,
              "The rim folds and the released wheel loads the floor. All twelve markers remain attached. Internal reactions are excluded from fixture totals.");
        auto forced=extra(task,spec::tick,0.,1.);
        auto fine=extra(task,.0000625);
        auto& result=table.history.back();
        double maximum=0.,drift=0.,err=0.;
        int count=0;
        out<<"|Location|Peak|Peak ms|End|At 1 s|62.5 µs step|"<<(i?"CEP2501|VTP2510":"VTN2510")<<"|\n|---|---:|---:|---:|---:|---:|---:|"<<(i?"---:|":"")<<"\n";
        for(int j=0;j<Room::Count;++j){
            int peak=table.peak(j);
            double b=result.movement[j],ref=fine.final.movement[j],late=forced.late.movement[j];
            out<<'|'<<Room::names[j]<<'|'<<table.history[peak].movement[j]<<'|'<<clip.trace[peak].ms<<'|'<<b
               <<'|'<<late<<'|'<<ref;
            double u=i?rightTest[0].mm[j]:leftTest[0].mm[j],v=i?rightTest[1].mm[j]:u;
            if(u>=0.){
                out<<'|'<<u;
                if(i)out<<'|'<<v;
                err+=abs(b-clamp(b,min(u,v),max(u,v)));count++;
            }else out<<"|—";
            out<<"|\n";
            maximum=max(maximum,abs(b-ref));drift=max(drift,abs(late-b));
            okay&=abs(forced.final.movement[j]-b)<1.e-8;
        }
        out<<"\nMean absolute distance outside the published point or range, treating rounded values as printed = "
           <<err/count<<" mm. Maximum change at the finer step = "<<maximum<<" mm. Maximum change by one second = "<<drift
           <<" mm. Opposite door fit at the end = "<<std::setprecision(3)<<result.error
           <<" mm RMS. Body work residual = "<<forced.error<<"% of incoming kinetic energy.\n\n";
        check(okay&&forced.good&&fine.good&&maximum<3.&&drift<2.&&abs(fine.impulse/forced.impulse-1.)<.04&&
              abs(fine.set-forced.set)<.003&&abs(fine.peak/forced.peak-1.)<.055,
              "The independent launch, refinement and longer run preserve the residual bend and total impulse.");
        check(i?(err/count<5.&&result.movement[Room::Lower]>49.&&result.movement[Room::Foot]>38.):
              (err/count<14.&&result.movement[Room::Lower]>15.&&result.movement[Room::Foot]>10.),
            "The floor and lower post carry a persistent load. The comparison stays within the documented development limits.");
        if(!i)out<<"The independent left test is the harder check. The model overestimates lower hinge and footrest movement, and underestimates upper hinge and rocker movement. The load paths, drive mass, seat placement and launch tolerances cannot be separated from these data alone.\n\n";
        out<<std::setprecision(1)<<"### Sensitivity without refitting\n\n"
           <<"|Change|Lower hinge|Upper hinge|Rocker|Footrest|Outer toe|Centre toe|\n|---|---:|---:|---:|---:|---:|---:|\n";
        double low=1e6,high=0.;
        for(int j=0;j<4;++j){
            auto v=task;
            if(j<2)v.offset=(j==0?.0185:-.0185)*task.hand();
            double change=j==2?(i?-34.:-25.):j==3?(i?41.:25.):0.;
            auto result=extra(v,spec::tick,change);
            okay&=result.good;
            low=min(low,result.final.movement[0]);high=max(high,result.final.movement[0]);
            if(j<2)out<<'|'<<(j?"26%":"24%")<<" overlap";
            else out<<'|'<<(i?234.:150.)+change<<" kg payload";
            for(double d:result.final.movement)out<<'|'<<d;
            out<<"|\n";
        }
        out<<"\n";
        check(okay&&high-low>1.,"Changing aim or payload changes the result using the same structure.");
        fs::path file=dir/(i?"right":"left");
        check(clip.exportData(file.string()+".csv")&&csv(file.string()+".csv",251)&&
              csv(file.string()+"-footwell.csv",251*12)&&csv(file.string()+"-wheels.csv",251*4),
              "The export includes every 2 ms row for each of the four wheels and the twelve measurement points.");
        // Resume with an already dented, free wheel under load.
        auto car=std::make_unique<Car>(clip.spec);
        car->state=clip.frames[84];
        for(int k=85;k<=clip.end();++k)car->step(Launch::neutral);
        check(clip.frames[84].wheels[i].detached&&car->state==clip.frames.back(),
              "A mid-impact restart preserves the casing, floor, free-wheel state and all recorded reactions.");
    }
    out<<(issues?"FAIL":"PASS")<<"\n";
    return issues?1:0;
}
