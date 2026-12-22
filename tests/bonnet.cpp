#include "lab.hpp"
#include "game.hpp"
#include <fstream>
#include <limits>
#include <iostream>
#include <iomanip>
using namespace pg;
namespace {
// Check both gradient pairs independently of the vehicle trajectories.
// A start point away from the dry hinge limit keeps the finite difference
// on a single branch of the return map.
bool virtualWork(double& worst){
    auto frame=std::make_unique<ImpactFrame>();
    auto& f=*frame;
    struct End {V force;};
    End points[4]{};
    bool moving[4]{};
    for(int k=0;k<17;++k){
        auto& u=f.hood[k];
        u.set=u.rise=.04+.003*k;
        u.speed=.06*k-.18;
    }
    auto energy=[&](double x,double h){
        f.hood[9].rise=.067+h;
        for(auto& row:points)row={};
        Bonnet m;
        m.press(0,{3.5,.087,.66},{x,0,0});
        m.press(1,{3.6,-.26,.68},{-.105,0,0});
        m.press(2,{3.4,.51,.685},{-.19,0,0});
        double work=0,spring=0;
        m.couple(f,points,moving,spring,work);
        return V{spring,points[0].force.x,m.force[9]};
    };
    constexpr double eps=1.e-7;
    bool ok=true;
    for(double x:{-.008,-.021,-.041,-.06,-.15,-.394,-.76}){
        V base=energy(x,0);
        double dx=(energy(x+eps,0).x-energy(x-eps,0).x)/(2.*eps);
        double dz=(energy(x,eps).x-energy(x,-eps).x)/(2.*eps);
        worst=max({worst,abs(base.y+dx),abs(base.z+dz)});
        ok&=worst<.0002;
    }
    Bonnet m;
    const V p{3.03,-.292,.758};
    m.add(f,p,-1981.);
    double w=0.;
    for(int i=0;i<17;i++)w+=f.hood[i].speed*m.force[i];
    ok&=abs(w+1981.*HoodPoint(p).speed(f))<1.e-8;
    auto bad=f.hood[9];
    bad.contact=std::numeric_limits<double>::quiet_NaN();
    return ok&&!bad.valid();
}
bool boundary(){
    const auto& d=frameDef();
    int total=0;
    for(auto& m:d.links){
        bool a=d.patch[m.a].zone==Zone::Hood,b=d.patch[m.b].zone==Zone::Hood;
        if(a==b)continue;
        if(m.kind!=JointType::Hinge&&m.kind!=JointType::Latch)return false;
        ++total;
    }
    if(total!=3)return false;
    for(int k=0;k<3;++k){
        auto& m=d.links[d.closures[4][k]];
        auto& a=d.patch[m.a];
        auto& b=d.patch[m.b];
        if(a.zone!=Zone::Hood||b.zone!=(k==2?Zone::LockCarrier:Zone::Tower))return false;
        if(m.kind!=(k==2?JointType::Latch:JointType::Hinge))return false;
        if(k!=2&&a.at.y*(k?-1:1)<.54)return false;
        if(HoodPoint(a.at).crease>1.e-6)return false;
    }
    return true;
}
bool testFasteners(std::ostream& out,const fs::path& dir){
    const auto& d=frameDef();
    bool ok=true;
    out<<"\n## Hood attachment loads\n\n"
       <<"The two rear brackets and one front catch have independent estimated travel and pull-out limits. "
       <<"Peaks use substeps up to release. The last column is relative to first contact.\n\n"
       <<"|Launch|km/h|Aim m|Left kN|Right kN|Latch kN|Left mm|Right mm|Latch mm|Latch opens ms|\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    using C=ImpactCase;
    std::array<Launch,6> cases={Launch{C::HeadOn,12},Launch{C::HeadOn,50},Launch{C::HeadOn,72},
        Launch{C::Wall,50},Launch{C::Corner,50},Launch{C::Side,32}};
    for(auto& launch:cases){
        ImpactClip c;
        if(!c.preset(launch))return false;
        const auto& f=c.frames.back().shell.impactFrame;
        auto* mounts=&f.closures[12];
        out<<std::fixed<<std::setprecision(2)<<'|'<<launch.title()<<'|'<<launch.kmh<<'|'<<launch.offset;
        for(int k=0;k<3;++k)out<<'|'<<mounts[k].peak*.001;
        for(int k=0;k<3;++k)out<<'|'<<mounts[k].reach*1000;
        if(mounts[2].released)out<<'|'<<(mounts[2].released-c.zero)*1000<<"|\n";else out<<"|held|\n";
        for(int k=0;k<3;++k){
            int link=d.closures[4][k];
            auto& m=d.links[link];
            const auto& mount=mounts[k];
            bool torn=launch.kind==C::HeadOn&&launch.kmh>=50&&k==2;
            auto gauge=c.probe(m.a,link);
            if(!gauge||gauge.joint!=link)return false;
            ok&=(gauge.release>=0)==torn&&(mount.released!=0.)==torn&&(f.failure[link]==255)==torn;
            if(launch.kind!=C::Side)
                ok&=mount.peak>500&&mount.reach>.0001&&gauge.loaded>=0&&gauge.force(gauge.peakForce)>200;
            if(torn){
                if(gauge.release<0)return false;
                ok&=mount.released>c.zero&&gauge.peakForce<gauge.release;
                ok&=abs(c.frames[gauge.release].clock-mount.released)<=spec::tick+1.e-8;
                for(int t=gauge.release;t<=c.end();++t)ok&=gauge.force(t)==0;
                if(launch.kmh==50){
                    if(!c.exportData(dir/"strike.csv",m.a,link))return false;
                    std::ifstream csv(dir/"strike-mounts.csv"),flutes(dir/"strike-hood.csv");
                    int hood=0,rows=0;
                    std::string line;
                    while(std::getline(csv,line))if(line.starts_with("hood "))++hood;
                    while(std::getline(flutes,line))++rows;
                    ok&=hood==3&&rows==1+17*int(c.frames.size());
                    Car restored;
                    restored.spec=c.spec;restored.state=c.frames[gauge.release-1];
                    for(int j=gauge.release;j<=c.end();++j)restored.step(Launch::neutral);
                    ok&=restored.state==c.frames.back();
                }
            }
        }
        if(launch.kind==C::HeadOn)
            ok&=abs(mounts[0].peak-mounts[1].peak)<.08*max(mounts[0].peak,mounts[1].peak);
    }
    return ok;
}
struct Reading {
    double maxForce=0,work=0,up=0,down=0,lift=0,delta=0,external=0;
    int hits=0;
    bool ok=true;
};
Reading track(){
    auto game=std::make_unique<Game>();
    game->restart(Mode::Free,Location::Ditch,true);
    auto& c=game->car;
    auto& a=c.state;
    auto& s=a.shell;
    auto& f=s.impactFrame;
    Reading read;
    double prev=0;
    for(int k=0;k<5500;k++){
        Driver u{};
        u.analog=true;
        u.power=k<1600?.47:0.;
        game->tick(u);
        read.ok&=c.healthy();
        if(!f.hit())continue;
        double work=0;
        for(auto& rib:f.hood){
            read.ok&=rib.valid();
            work+=rib.work;
            read.maxForce=max(read.maxForce,abs(rib.thrust));
            read.up=max(read.up,rib.contact);
            read.down=max(read.down,-rib.contact);
            read.lift=max(read.lift,rib.rise);
        }
        read.ok&=work>=prev;
        prev=work;
        read.work=work;
        read.hits=f.episodes;
        read.external=f.external;
        read.delta=read.external-(f.work+f.loss+f.modal+f.spring+f.ruptureWork+f.tyreWork+s.frictionWork);
    }
    return read;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/bonnet";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Bonnet reaction and rollover\n\nThe road car starts at the rolling Rollover station. An analogue accelerator is held at 47% for 3.2 s, then released. "
         "This test covers 11 s of driving including successive contacts and periods between them. The 17 hood strips transfer vertical load to an in-plane reaction. "
         "Strip loads are sampled at the ends of the 2 ms ticks.\n\n";
    bool pass=true;
    auto check=[&](bool ok,const char* s){
        pass&=ok;
        out<<(ok?"\n- PASS  ":"\n- **FAIL**  ")<<s;
        if(!ok)std::cerr<<s<<'\n';
    };
    double error=0;
    auto valid=virtualWork(error);
    auto r=track();
    out<<"Maximum difference between a force and the negative gradient of stored energy in the strip experiment was "<<error<<" N. "
       <<"The drive produced "<<r.hits<<" contact episodes. The largest end thrust magnitude was "<<r.maxForce<<" N and the largest downward contact contribution was "<<r.down<<" N. "
       <<"Peak rise was "<<r.lift*1000<<" mm. Hinge work was "<<r.work<<" J. Residual at 11 s was "<<r.delta<<" J across "<<r.external<<" J of contact work. "
       <<"This is the shell work balance, excluding the separate tire contacts.\n";
    check(valid,"End shortening and rise have reciprocal restoring forces. The vertical contact projection preserves power and a nonfinite reaction is rejected.");
    check(r.ok&&r.hits>=3&&r.down>120&&r.lift>.012&&r.maxForce>50&&r.work>1.,
          "During the rollover the road pushes down on a raised part of the hood. A loaded rib transmits pressure back to its end and hinge work never decreases.");
    check(r.external>2.e5&&abs(r.delta)<.02*r.external,
          "The shell work discrepancy after successive contacts stays under 2% of contact work.");
    check(boundary(),"Only the three brackets load the hood across its boundary. There are no welds to the windshield or fender.");
    check(testFasteners(out,dir),"The catch opens on hard center pole strikes. Both hinges hold. Replay across the release is exact, released joints have zero tension and the attachment and strip traces export.");
    out<<'\n';
    return pass&&out?0:1;
}

