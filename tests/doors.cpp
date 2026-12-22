#include "lab.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
int part(int i){
    const auto& g=frameDef().patch[i];
    return doorOf(g.zone,g.at);
}
bool joints(){
    const auto& d=frameDef();
    // Only the hinges and latches constrain relative motion across the
    // opening in tension. Separate unilateral contacts allow compression.
    int n=0;
    for(auto& m:d.links){
        int a=part(m.a),b=part(m.b);
        if((d.patch[m.a].zone==Zone::Hood||d.patch[m.b].zone==Zone::Hood)&&a==b)continue;
        bool fastener=m.kind==JointType::Hinge||m.kind==JointType::Latch;
        if(fastener!=(a!=b))return false;
        if(fastener)n++;
    }
    if(n!=12)return false;
    for(int id=0;id<4;id++){
        int contacts=0,inner=0;
        for(auto& h:d.supports)if(part(h.a)==id){
            contacts+=part(h.b)<0;
            inner+=d.patch[h.b].zone==Zone::DoorInner;
        }
        if(contacts<4||inner<12)return false;
        V end[3];
        for(int p=0;p<3;p++){
            auto& m=d.links[d.closures[id][p]];
            int a=part(m.a)==id?m.a:m.b,b=a==m.a?m.b:m.a;
            if(part(a)!=id||part(b)!=-1||d.patch[a].zone!=Zone::DoorEnd||
               m.kind!=(p==2?JointType::Latch:JointType::Hinge)||m.k<=0||m.breakPoint<=0)return false;
            end[p]=d.patch[a].at;
            if((d.patch[b].at.y<0)!=(id%2==1))return false;
        }
        if(end[0].z-end[1].z<.2||end[0].x-end[2].x<.58)return false;
    }
    return true;
}
struct Response {
    double door=0,peak=0,inner=0,guard=0,rocker=0,far=0;
    double coreWork=0,lipWork=0,span=0,transfer=0,pull=0,hold=0;
    double ground=0;
    int hits=0,released=0;
    bool ok=true;
    Response(Launch test,std::ofstream& out){
        ImpactClip c;
        if(!c.preset(test)){ok=false;return;}
        const auto& d=frameDef();
        int hand=test.hand();
        double begin=100.,end=-10;
        auto& f=c.frames.back().shell.impactFrame;
        ok=validFrame(f,true);
        for(int j=0;j<int(d.patch.size());j++){
            auto& g=d.patch[j];auto& u=f.point[j];
            if(g.at.y*hand<=0.){
                if(g.zone==Zone::FrontDoor||g.zone==Zone::BackDoor)far=max(far,norm(u.permanent));
                continue;
            }
            double m=norm(travel(f,j));
            if(g.zone==Zone::FrontDoor||g.zone==Zone::BackDoor){
                door=max(door,m);
                if(u.impulse>3.){
                    begin=min(begin,g.at.x);end=max(end,g.at.x);++hits;
                }
            }else if(g.zone==Zone::DoorInner){
                inner=max(inner,m);transfer+=f.bearing[j].impulse;coreWork+=u.work;
            }else if(g.zone==Zone::DoorBar)guard=max(guard,m);
            else if(g.zone==Zone::RockerLip)lipWork+=u.work;
            else if(g.zone==Zone::Sill)rocker=max(rocker,m);
        }
        span=max(0.,end-begin);
        for(int j=0;j<int(c.frames.size());j++){
            const auto& now=c.frames[j].shell.impactFrame;
            peak=max(peak,indentation(c.frames[j].shell,Zone::FrontDoor,hand));
            for(int id=0;id<4;id++)for(int k=0;k<3;k++){
                int m=d.closures[id][k];
                auto& b=now.closures[id*3+k];
                if(j>0){
                    auto& old=c.frames[j-1].shell.impactFrame;
                    auto& before=old.closures[id*3+k];
                    ok&=b.reach>=before.reach&&b.peak>=before.peak&&now.failure[m]>=old.failure[m];
                    if(before.released)ok&=before.released==b.released;
                }
            }
        }
        for(int id=0;id<4;id++)for(int k=0;k<3;k++){
            int m=d.closures[id][k];
            auto& b=f.closures[id*3+k];auto& l=d.links[m];
            int pickup=part(l.a)==id?l.a:l.b;
            auto gauge=c.probe(pickup,m);
            ok&=gauge&&gauge.joint==m&&bool(b.released)==(f.failure[m]==255);
            if(!gauge)continue;
            double load=gauge.force(gauge.peakForce);
            hold=max(hold,load);pull=max(pull,double(b.reach));
            ok&=load<=b.peak*1.001+.2;
            if(!b.released){ok&=gauge.release<0;continue;}
            if(id%2!=(hand<0))ok=false;
            ++released;
            ok&=gauge.release>0&&gauge.peakForce<gauge.release&&gauge.loaded>0&&load>2000.&&b.released>=c.zero;
            if(gauge.release>0)for(int j=gauge.release;j<=c.end();j++)ok&=gauge.force(j)==0.;
        }
        if(test.post()){
            for(auto& step:c.frames){
                ok&=norm(step.shell.pole.sum()-step.shell.fixtureImpulse())<.001;
                ground=max(ground,norm(step.shell.groundImpulse));
            }
        }
        out<<'|'<<test.title()<<'|'<<test.kmh<<'|'<<test.offset*1000<<'|'<<hits<<'|'<<span*1000<<'|'<<peak*1000
           <<'|'<<door*1000<<'|'<<guard*1000<<'|'<<inner*1000<<'|'<<rocker*1000<<'|'<<pull*1000<<'|'<<hold*.001<<'|'<<released<<"|\n"<<std::flush;
    }
};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/doors";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Door structures and support loads\n\n"
       <<"The two side launches use the normal driver and road car settings. The last two launches are deliberately severe game experiments. "
       <<"The [reference notes](references.md) describe assumptions. Counts use door skin patches with over 3 N s of normal impulse. Span measures their original longitudinal extent. "
       <<"Peak uses the front skin. The following four columns show the largest movement of any point on each part on the struck side at the end of the run. "
       <<"Fastener readings are relative to the moving opening. They measure elastic load at 2 ms intervals and peak relative travel until release. All distances in mm.\n\n"
       <<"|Launch|km/h|Aim|Hits|Span|Peak|Outer|Guard|Inner|Rocker|Fastener|kN|Released|\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(1);
    using K=ImpactCase;
    Response gentle({K::Side,6.},out);
    Response side({K::Side,32.},out),right({K::Passenger,32.},out);
    Response cart({K::AE,60.},out);
    Response latch({K::Side,100.,-.13},out),hinge({K::Side,120.,.92},out);
    bool pass=true;
    auto check=[&](bool ok,const char* s){
        pass&=ok;
        out<<(ok?"\n- PASS  ":"\n- **FAIL**  ")<<s;
        if(!ok)std::cerr<<s<<'\n';
    };
    check(joints(),"Each aperture has two distinct leading hinges, a rear latch and pressure contacts. There are no skin welds across a door gap.");
    check(gentle.ok&&side.ok&&right.ok&&cart.ok&&latch.ok&&hinge.ok,
          "The support forces account for the pole impulse. Anchor strain and maximum load are monotone. Released fasteners stop carrying load.");
    check(side.ground<.001&&latch.ground+hinge.ground>1.,
          "A secondary ground strike in a severe launch is accounted for separately from the pole at every sample.");
    check(gentle.door<side.door*.35&&gentle.pull<side.pull&&side.peak>side.door+.01&&side.far<.005&&right.far<.005,
          "The skin rebounds after peak load. An ordinary strike leaves a local dent. A low-speed contact has a smaller set.");
    check(side.inner>.02&&side.guard>.02&&side.rocker>.04&&side.coreWork>100.&&side.lipWork>100.&&side.transfer>100.,
          "The skin transmits force to the guard, inner sheet and rocker lip. These components do permanent work.");
    check(abs(side.door-right.door)<.016&&abs(side.inner-right.inner)<.016&&abs(side.rocker-right.rocker)<.016,
          "Changing the struck side moves the damage to the other door while preserving comparable deformation.");
    check(!gentle.released&&!side.released&&!right.released&&!cart.released&&cart.hits>side.hits*2&&cart.span>side.span+.5,
          "The wide impact engages a larger part of the two doors. All fasteners stay connected in the standard launches.");
    check(latch.released+hinge.released>0&&latch.released+hinge.released<=4,
          "A severe off-centre strike can tear a connection without releasing every hinge or latch.");
    out<<'\n';
    return (out&&pass)?0:1;
}
