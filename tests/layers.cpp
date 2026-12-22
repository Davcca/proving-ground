#include "lab.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
using ZN=Zone;
using K=ImpactCase;
struct Absorption {
    double input=0,stored=0,set=0,loss=0,x=0,peak=0,imbalance=0;
    bool valid=true;
    void compress(const Absorber& pad,double target,double speed){
        constexpr int subdivisions=10000;
        const double dx=(target-x)/subdivisions;
        if(!dx)return;
        double v=sign(dx)*speed,dt=pad.depth*dx/v;
        double last=pad.react(peak,x,v,dt).push;
        for(int i=1;i<=subdivisions;i++){
            x=i==subdivisions?target:x+dx;
            auto q=pad.react(peak,x,v,dt);
            valid&=q.push>=0.&&q.spring>=0.&&q.crush>=0.&&q.loss>=0.;
            input+=(q.push+last)*.5*dx*pad.depth;
            last=q.push;stored=q.spring;set+=q.crush;loss+=q.loss;
            peak=max(peak,x);
            imbalance=max(imbalance,abs(input-stored-set-loss));
        }
    }
};
// Metrics over the entire 500 ms interval. Changes in the projections use
// displacement including the large-scale flexure at the point, while set
// refers to the permanent portion of the local degree of freedom.
struct BumperTest {
    double speed=0,cover=0,set=0,beam=0,drive=0,cradle=0,brace=0,inner=0,maxCover=0,maxBeam=0;
    double crease=0,foam=0,loss=0,reserve=0,change=0,transfer=0,friction=0,fastest=0;
    int pairs=0,broken=0,bags=0,incident=0,detached=0,isolators=0;
    bool ok=true,cut=false;
    BumperTest(Launch setup){
        const auto& d=frameDef();
        Car car;setup.position(car);auto& a=car.state;auto& m=a.shell.impactFrame;
        double energy=car.metrics().kinetic+car.metrics().spin;
        std::array<Cushion,foamLimit> previous{};
        double last=0;
        for(int frame=0;frame<250;++frame){
            car.step(Launch::neutral);
            double stored=0.;
            for(size_t j=0;j<d.foam.size();++j){
                auto p=m.foam[j],q=previous[j];
                ok&=p.strain>=q.strain&&p.crushed>=q.crushed&&p.viscous>=q.viscous;
                previous[j]=p;
                stored+=p.elastic;
            }
            ok&=m.internalImpulse>=last;
            last=m.internalImpulse;
            reserve=max(reserve,stored);
            for(int j=0;j<int(d.patch.size());j++){
                auto z=d.patch[j].zone;
                if(z==ZN::Nose||z==ZN::Apron)maxCover=max(maxCover,norm(travel(m,j)));
                if(z==ZN::RearBeam||z==ZN::Reinforcement)maxBeam=max(maxBeam,norm(travel(m,j)));
            }
        }
        speed=a.v.x;incident=m.episodes;cut=a.ev.cut;bags=m.airbags;broken=m.broken;
        for(auto& axle:d.isolators)for(int j:axle)isolators+=m.failure[j]==255;
        for(size_t i=0;i<d.patch.size();i++){
            auto z=d.patch[i].zone;auto& b=m.bearing[i];
            double shift=norm(travel(m,int(i)));
            switch(z){
                case ZN::Nose:case ZN::Apron:
                    if(m.shed[i]){detached++;break;}
                    cover=max(cover,shift);set=max(set,norm(m.point[i].permanent));break;
                case ZN::RearBeam:case ZN::Reinforcement:beam=max(beam,shift);break;
                case ZN::RearDrive:case ZN::FrontDrive:drive=max(drive,shift);break;
                case ZN::Cradle:cradle=max(cradle,shift);break;
                case ZN::RearBrace:case ZN::ToeBoard:brace=max(brace,shift);break;
                default:break;
            }
            if(!isSkin(z)&&!m.shed[i])inner=max(inner,shift);
            if(b.peak){
                ok&=b.other<d.patch.size()&&b.other!=i&&b.impulse>0.;
                pairs++;
            }
        }
        for(auto& u:m.foam){
            foam+=u.crushed;loss+=u.viscous;crease=max(crease,double(u.strain));
        }
        transfer=m.internalImpulse;friction=m.internalSlip;fastest=m.fastest;
        change=100*(m.external-m.spring-m.modal-m.tyreWork-m.work-m.loss-m.ruptureWork-a.shell.frictionWork)/energy;
        ok&=validFrame(m,true)&&abs(change)<2.5&&fastest<94.99&&pairs>0&&incident>=1;
    }
};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/layers";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Bumper recovery and internal contact\n\n";
    bool pass=true;
    auto check=[&](bool ok,const char* name){
        pass&=ok;
        out<<(ok?"- PASS  ":"- **FAIL**  ")<<name<<"\n";
        if(!ok)std::cerr<<name<<'\n';
    };
    const auto& d=frameDef();
    double volume[2]{},area[2]{};int count[2]{};
    bool valid=true;
    for(auto& h:d.foam){
        int i=h.axis.x<0;volume[i]+=h.volume();area[i]+=h.area;count[i]++;
        valid&=h.area>0.&&h.depth>0.&&h.clearance>0.&&h.a<d.outer&&h.b>=d.outer&&abs(norm2(h.axis)-1.)<1.e-8;
    }
    out<<std::fixed<<std::setprecision(3)
       <<"The front model uses "<<count[0]<<" elements with "<<1000*volume[0]<<" L of effective absorber. "
       <<"The rear compliance estimate uses "<<count[1]<<" elements with "<<1000*volume[1]<<" L. "
       <<"The [reference notes](references.md) distinguish the proxy material and estimated installation from vehicle data.\n\n";
    check(valid&&area[0]>.09&&area[1]>.05,"The strips connect separate outer and inner parts with positive thickness and no initial preload.");
    const Absorber specimen{0,1,X,0.,.1,.01};
    bool material=true;
    constexpr double pressure[]={150e3,220e3,460e3},work[]={70.,160.,290.};
    out<<"\nOne litre of the proxy material compressed at 8 km/h. Slow pressure is checked separately.\n\n"
       <<"|Strain|Slow kPa|Dynamic J|Recovered J|Permanent J|Rate loss J|\n|---:|---:|---:|---:|---:|---:|\n";
    for(int k=0;k<3;k++){
        double x=.25*(k+1),p=Absorber::sample(x).pressure;
        Absorption curve;curve.compress(specimen,x,Absorber::speed);
        double start=curve.input,set=curve.set,stored=curve.stored;
        curve.compress(specimen,0.,.1);
        double returned=start-curve.input;
        curve.compress(specimen,x*.89,.21);
        curve.compress(specimen,0.,.21);
        material&=abs(p-pressure[k])<.001&&abs(start-work[k])<.001&&abs(returned-stored)<.001&&
                  curve.set==set&&curve.imbalance<.02&&curve.valid;
        out<<'|'<<x<<"|"<<p*.001<<"|"<<start<<"|"<<returned<<"|"<<set<<"|"<<start-returned-set<<"|\n";
    }
    Absorption expelled;expelled.compress(specimen,1.,2.8);
    double lost=expelled.input;
    expelled.compress(specimen,0.,1.4);expelled.compress(specimen,1.,.72);
    out<<'\n';
    check(material,"The pressure and energy knots agree with the proxy. Unloading recovers the stored part. Reloading below the previous peak adds no new set.");
    check(expelled.valid&&expelled.stored==0&&lost==expelled.input&&expelled.imbalance<.03,
          "The expelled layer carries no further load. Work closes to within 0.03 J per litre.");
    out<<"\nRuns below use the same car and material laws as free driving. Distances are mm at 500 ms from release except for the peak column. "
       <<"Peak cover includes pieces up to separation. Cover and set use only parts that remain attached. Set measures plastic displacement. "
       <<"The beam, drive unit, subframe and brace columns take the largest displacement in each group. "
       <<"Internal impulse sums sliding pairs that find each other during collapse, excluding fixed backing pairs and foam. "
       <<"Balance is unaccounted contact work as a percentage of the initial kinetic energy. These are engineering checks, not measured crash outcomes.\n\n"
       <<"|Target|km/h|Peak cover|Cover|Set|Shed|Peak beam|Beam|Drive|Isolators lost|Subframe|Brace or toe|Stored peak J|Set J|Rate J|Paired points|Internal N s|Broken joints|Balance %|\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    bool closure=true,taps=true,progressive=true,severe=true;
    double residual[2]{};
    for(auto kind:{K::Wall,K::HeadOn,K::Rear}){
        double previous=-1.,previousBeam=-1.;
        for(int speed:{2,6,12,20,50,90,120}){
            Launch rig{kind,double(speed)};
            BumperTest t(rig);
            out<<'|'<<rig.title()<<'|'<<speed<<std::setprecision(1);
            for(auto x:{t.maxCover,t.cover,t.set})out<<'|'<<1000*x;
            out<<'|'<<t.detached;
            for(auto x:{t.maxBeam,t.beam,t.drive})out<<'|'<<1000*x;
            out<<'|'<<t.isolators;
            for(auto x:{t.cradle,t.brace})out<<'|'<<1000*x;
            out<<'|'<<t.reserve<<'|'<<t.foam<<'|'<<t.loss<<'|'<<t.pairs<<'|'<<t.transfer<<'|'<<t.broken<<'|'
               <<std::setprecision(2)<<t.change<<"|\n";
            if(!t.ok)std::cerr<<rig.title()<<" "<<speed<<" km/h, balance "<<t.change<<"%, speed "<<t.fastest<<" m/s\n";
            closure&=t.ok;
            progressive&=(speed>50?t.maxBeam>previousBeam:t.maxCover>previous)&&t.foam>0.&&t.loss>0.;
            previous=t.maxCover;previousBeam=t.maxBeam;
            if(speed==2)taps&=!t.cut&&!t.bags&&!t.broken&&t.cover<.025&&t.cover<.56*t.maxCover&&
                t.set<.009&&t.drive<.002&&t.reserve>10.&&t.crease<.55&&t.transfer==0;
            if(speed==6&&kind!=K::Rear)residual[int(kind==K::HeadOn)]=t.cover;
            if(speed<=12)taps&=!t.bags&&!t.cut;
            if(speed==120&&kind!=K::Wall)severe&=t.transfer>1.e4&&t.friction>1000&&t.drive>.125&&t.beam<1.12&&
                t.inner<1.2&&t.brace>.008&&t.broken>10&&t.isolators>=2;
        }
    }
    out<<'\n';
    check(closure,"All histories stay finite, passive in crush, below the velocity guard and within 2.5% work imbalance. Each load record points to another part.");
    check(taps,"Light taps rebound without breaking joints or reaching the drive unit. No isolation or deployment occurs up to 12 km/h in these three setups.");
    check(progressive&&residual[1]>1.4*residual[0],"Peak cover motion grows up to 50 km/h. Beyond that the beam continues to travel farther. The pole dents the cover more deeply than the wall at 6 km/h.");
    check(severe,"Both 120 km/h pole strikes engage the drive unit and bulkhead. Inner parts no longer travel through the entire trunk or engine compartment.");
    return (out&&pass)?0:1;
}
