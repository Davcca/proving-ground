#include "game.hpp"
#include "structure.hpp"
#include "bundle_checks.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
namespace bs=pg::bundles;
namespace {
void require(bool ok,std::string why){if(!ok)throw std::runtime_error(why);}
void bankTest(std::ostream& out){
    double worst=0.,e=0.,symmetry=0.;
    int shots=0;
    for(int layer=0;layer<bs::layers;layer++){
        for(double strength:{6.,43.,230.,420.,920.,2000.,5600.}){
            bs::Bank first,second;
            V h=heading(.903*layer+.32);
            first.react(0,layer,h*strength);
            second.react(1,4-layer,-left(h)*strength);
            auto& a=first.stacks[0];auto& b=second.stacks[1];
            double K=.5*sq(strength)/bs::mass;
            double prior=K;
            for(int t=0;t<1400;++t){
                auto dt=t%2?.002:.000125;
                first.advance(dt);second.advance(dt);
                double now=a.energy();
                double delta=abs(a.work-a.dissipated-a.bottom-now);
                worst=max(worst,delta);
                e=max(e,delta/max(1.,K));
                for(int i=0;i<5;i++){
                    auto x=a.belts[i].at,y=b.belts[4-i].at;
                    symmetry=max(symmetry,norm(left(x)+y));
                }
                require(now<=prior+.000001,"Stack gains energy in free motion");
                prior=now;
                if(!first.live&&!second.live)break;
            }
            require(first.touched==1&&second.touched==2,"Wake mask");
            require(first.valid({})&&second.valid({})&&!first.live&&!second.live,"Rest state");
            require(a.peak>0&&a.peak<=bs::limit&&a.travel[layer]>0.,"Empty contact history");
            require(abs(a.work-K)<1.e-7&&abs(a.work-a.dissipated-a.bottom)<.00001,"Work balance");
            ++shots;
        }
    }
    out<<"## Isolated stacks\n\n"
          "The same impulse is applied at mirrored heights with a quarter-turn between the two piles. The tests alternate 0.125 and 2 ms time steps until both sleep.\n\n"
       <<shots<<" pairs. Maximum displacement disagreement "<<symmetry*1000.<<" mm, maximum work imbalance "
       <<worst<<" J, largest fractional error "<<e<<".\n\n";
    require(symmetry<1.e-8&&e<1.e-8,"Stack symmetry or energy");
    bs::Bank bad;
    bad.live=8;require(!bad.valid({}),"Unmarked stack awake");bad={};
    bad.touched=bad.live=1;bad.stacks[0].belts[1].v.x=NAN;
    require(!bad.valid({}),"NaN vibration");bad={};
    bad.stacks[0].belts[2].at.y=.2;
    require(!bad.valid({}),"Untouched stack contains movement");
}
void shapeTest(std::ostream& out){
    auto& yard=site();
    require(yard.bundles.size()==bs::count,"Stack inventory");
    double worst=0.;
    bs::Bank bank;
    for(int k=0;k<bs::count;k++){
        auto& o=yard.objects[yard.bundles[k]];
        require(o.bundle==k&&o.kind==Solid::Bundle&&o.yaw==0.,"Wrong object slot");
        auto& pile=bank.stacks[k];
        for(int p=0;p<16;++p)for(int j=-7;j<=7;++j){
            V offset=heading(2.*pi*p/16)*.713+Z*(j*.126);
            auto before=nearestPoint(o.center+offset,o);
            auto after=pile.nearest(offset);
            worst=max(worst,max(abs(before.gap-after.gap),norm(before.normal-after.normal)));
            require(after.layer>=0&&after.layer<5,"Missing collision layer");
        }
        for(int i=0;i<bs::layers;i++){
            // Move just the struck tier towards a point outside the old
            // radius. Neither an adjacent tier nor a second stack may move.
            auto dir=heading(.41*k+1.6*i);
            auto& belt=pile.belts[i];
            pile.peak=.25;belt.at=dir*.25;
            V offset=Z*bs::z(i)+dir*.795;
            auto current=pile.nearest(offset,.03);
            require(current.layer==i&&abs(current.gap+.025)<1.e-8&&dot(current.normal,dir)>.99999,
                    "Missed a displaced belt");
            auto cut=pile.nearest(Z*bs::z(i)-dir*.478,.05);
            require(cut.layer<0,"Old tire surface still collides");
            belt={};pile.peak=0.;
        }
    }
    out<<"## Contact geometry\n\n"
       <<bs::count<<" stacks and "<<bs::layers*bs::count<<" individually displaced tiers. Across "
       <<bs::count*16*15<<" queries of the original envelope, the largest difference in gap (m) or normal was "
       <<worst<<".\n\n";
    require(worst<.000001,"Rest envelope changed");
}
void backing(std::ostream& out){
    // Compare the clearances against the actual box, including its yaw.
    double err=0.,drift=0.,maximum=0.,corner=0.;
    int surfaces=0,cases=0;
    for(int k=0;k<bs::count;k++){
        auto& yard=site();
        auto& o=yard.objects[yard.bundles[k]];
        double d=1000.;
        for(auto& cage:yard.objects)if(cage.kind==Solid::Container)
            d=min(d,nearestPoint(o.center,cage).gap-bs::radius);
        if(!bs::backed(k)){
            require(d>1.,"Wrong Quarry post");continue;
        }
        err=max(err,abs(d-bs::wall));
        ++surfaces;
        for(int i=0;i<5;i++)for(double angle:{0.,.28,-.48,1.10,-1.23}){
            bs::Bank bank;auto& stack=bank.stacks[k];
            auto dir=heading(angle);
            bank.react(k,i,dir*5100.);
            for(int t=0;t<1132;t++){
                bank.advance(t<512?.00025:.002);
                if(t<512&&t%32==0)bank.react(k,i,dir*120.);
                if(!bank.live)break;
                for(auto& ring:stack.belts){
                    maximum=max(maximum,ring.at.x);
                    corner=max(corner,norm(ring.at));
                    require(ring.at.x<=bs::wall+1.e-10&&norm2(ring.at)<sq(bs::limit)+1.e-9,"Hit through backing");
                }
                drift=max(drift,abs(stack.work-stack.energy()-stack.bottom-stack.dissipated));
            }
            require(!bank.live&&stack.bottom>0.&&bank.valid({}),"Did not dissipate against hard stop");
            ++cases;
        }
    }
    require(surfaces==14&&err<1.e-8&&abs(maximum-bs::wall)<1.e-9&&
            abs(corner-bs::limit)<1.e-9&&drift<.001,"Backstop measurement");
    // Pure normal load on a stationary wall cannot do work or accelerate
    // the layer, but motion parallel to the wall is still possible.
    bs::Bank a;constexpr int k=bs::openPosts;
    auto& stack=a.stacks[k];
    stack.belts[1].at=X*bs::wall;
    require(a.inverse(k,1,X)==0.&&a.inverse(k,1,-X)>0.&&a.inverse(k,1,Y)>0.,"Blocked tangent");
    a.react(k,1,X*1500.);
    require(stack.work==0.&&a.velocity(k,1)==V{},"Phantom wall work");
    a.react(k,1,Y*155.);
    require(abs(a.velocity(k,1).y-5.)<1.e-8,"Sliding along backing");
    out<<"## Container backing\n\n"
       <<surfaces<<" steel faces. The clearance computed from each rotated box agrees with the mechanical stop to "
       <<err*1000.<<" mm. In "<<cases<<" strikes and follow-up pushes across all heights, travel towards the box was at most "
       <<maximum*1000.<<" mm. Radial travel reached "<<corner*1000.<<" mm. The largest work discrepancy was "
       <<drift<<" J. At full compression an extra forward impulse on a stationary belt performed no work. A sideways impulse still moved it.\n\n";
}
void refinement(std::ostream& out){
    out<<"## Integration check\n\n"
         "Apply 700 N s to layer 2, then discard the forcing. Compare all five centres at 2 ms intervals for 100 ms against a 31.25 µs solve.\n\n"
         "| Stop | Step, µs | Max offset error, mm | Max speed error, m/s | Peak travel, mm |\n"
         "|---|---:|---:|---:|---:|\n";
    for(bool dock:{false,true}){
        double last=1.;
        for(int sub:{8,16,32}){
            bs::Stack coarse,fine;
            V impulse=heading(.22)*700.;
            coarse.react(1,impulse,dock);fine.react(1,impulse,dock);
            double diff=0.,speed=0.;
            for(int t=0;t<50;++t){
                for(int j=0;j<sub;++j)coarse.step(.002/sub,dock);
                for(int j=0;j<64;++j)fine.step(.002/64.,dock);
                for(int i=0;i<5;i++){
                    diff=max(diff,norm(coarse.belts[i].at-fine.belts[i].at));
                    speed=max(speed,norm(coarse.belts[i].v-fine.belts[i].v));
                }
            }
            out<<"| "<<(dock?"Box":"Post")<<" | "<<2000./sub<<" | "<<diff*1000.
               <<" | "<<speed<<" | "<<coarse.peak*1000.<<" |"<<std::endl;
            require(coarse.valid(dock)&&diff<last&&diff<.0005,"No convergence seen");
            last=diff;
        }
    }
    out<<"\n";
}
struct Hit {
    double offset=0.,yaw=0.,kmh=0.,peak=0.,crush=0.,distance=0.,work=0.,loss=0.,bottom=0.,last=0.,error=0.,tilt=0.;
    uint64_t hash=0;
    int first=-1,tier=-1,active=0;
    bool fixed=false;
};
Hit strike(Car& c,int k,double offset,double yaw,double v,bool fixed,int steps,Recording* rec=nullptr,std::ostream* trace=nullptr){
    auto& o=site().objects[site().bundles[k]];
    V d=heading(yaw);
    c.spec.road.layout=fixed?Fixture::FixedSite:Fixture::Site;
    c.place(o.center.flat()+left(d)*offset-d*6.,yaw,v);
    if(rec)rec->begin(c);
    auto& a=c.state;
    auto& bank=a.bundles;
    auto& pile=bank.stacks[k];
    Hit h{offset,yaw,v*3.6};h.fixed=fixed;
    for(int t=1;t<=steps;++t){
        Controls u{0.,0.,0.,0.,1,Controls::Coast};
        if(rec)rec->record(c,u);else c.step(u);
        h.peak=max(h.peak,a.shell.contact*.001);
        if(h.first<0&&a.shell.contact>100)h.first=t;
        if(bank.touched){
            h.error=max(h.error,abs(pile.work-pile.dissipated-pile.bottom-pile.energy()));
            for(int i=1;i<5;++i)
                h.tilt=max(h.tilt,norm(pile.belts[i].at-pile.belts[i-1].at));
        }
        if(trace){
            *trace<<t<<','<<c.speed()<<','<<a.shell.contact<<','<<pile.work<<','<<pile.dissipated<<','
                  <<pile.bottom<<','<<pile.energy();
            for(auto& b:pile.belts)*trace<<','<<b.at.x<<','<<b.at.y;
            *trace<<'\n';
        }
        if(!c.healthy()||!bank.valid(c.spec.road)){
            std::cerr<<"Unhealthy at "<<k<<' '<<v<<' '<<t<<" step, work "<<pile.work<<", loss "
                     <<pile.dissipated<<", stop "<<pile.bottom<<", stored "<<pile.energy()<<", peak "<<pile.peak<<"\n";
            throw std::runtime_error("Unstable response");
        }
    }
    h.distance=pile.peak;h.work=pile.work*.001;h.loss=pile.dissipated*.001;h.bottom=pile.bottom*.001;
    h.hash=c.hash();h.crush=a.shell.impactFrame.peakDisplacement;h.last=c.speed()*3.6;
    h.tier=int(std::max_element(pile.travel.begin(),pile.travel.end())-pile.travel.begin());
    h.active=std::popcount(bank.touched);
    return h;
}
void survey(std::ostream& out){
    constexpr int n=bs::count;
    auto c=std::make_unique<Car>();
    out<<"## All approaches\n\n"
         "Each retaining post is struck at three combinations of speed, offset and angle. The two Quarry posts are approached from opposite ends of the guardrail. Dock angles start inside the aisle. Positive yaw rotates counterclockwise in the world frame. Contact and work are measured until 0.42 s past the nominal nose crossing time.\n\n"
         "| Slot | km/h | Offset, m | Yaw, ° | Peak kN | Body mm | Travel mm | Shear mm | Work kJ | Stop kJ | Error J |\n"
         "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int k=0;k<n;k++){
        int side=k%2?1:-1;
        double angle=k==1?pi:0.;
        for(int j=0;j<3;j++){
            double speed=std::array{8.,19.,52.}[j];
            double yaw=angle+side*std::array{0.,.59,.18}[j];
            double offset=side*std::array{0.,-.66,.24}[j];
            auto h=strike(*c,k,offset,yaw,speed,false,int((.42+(6.-spec::nose)/speed)/spec::tick));
            out<<"| "<<k+1<<" | "<<speed*3.6<<" | "<<offset<<" | "<<yaw/deg<<" | "<<h.peak<<" | "
               <<h.crush*1000.<<" | "<<h.distance*1000.<<" | "<<h.tilt*1000.<<" | "<<h.work<<" | "
               <<h.bottom<<" | "<<h.error<<" |"<<std::endl;
            require(h.distance>.02&&h.distance<=bs::limit&&h.work>0.&&h.error<.01&&h.first>0&&h.active>=1,
                    "Post did not engage at "+std::to_string(k)+" speed "+std::to_string(speed));
        }
    }
    out<<"\n";
}
void impacts(const fs::path& dir,std::ostream& out){
    out<<"## Matched approach speeds\n\n"
         "| km/h | Offset, m | Post | Peak shell kN | Peak panel mm | Stack travel mm | Layers apart mm | Net work kJ | Damping kJ | End stop kJ | Exit km/h | Error J |\n"
         "|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    auto car=std::make_unique<Car>();
    for(auto offset:{0.,.85})for(auto v:{6.,12.,16.,24.,35.,52.})for(bool fixed:{true,false}){
        std::ofstream trace(dir/(std::string(fixed?"bolted":"stack")+"-"+std::to_string(int(offset*100))+"-"+std::to_string(int(v))+".csv"));
        auto h=strike(*car,0,offset,0.,v,fixed,int((.53+2.35/v)/spec::tick),nullptr,&trace);
        out<<"| "<<h.kmh<<" | "<<offset<<" | "<<(fixed?"Fixed":"Tied")<<" | "<<h.peak<<" | "<<h.crush*1000
           <<" | "<<h.distance*1000<<" | "<<h.tilt*1000<<" | "<<h.work<<" | "<<h.loss<<" | "<<h.bottom<<" | "
           <<h.last<<" | "<<h.error<<" |"<<std::endl;
        require(h.first>0&&h.peak>1.&&h.crush>0.,"No collision");
        if(fixed)require(!h.active,"Bolted stack moved");
        else require(h.active==1&&h.distance>0.&&h.distance<=bs::limit&&h.work>0.&&h.error<.01,"Unexpected recoil");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/bundles";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Tire stacks\n\n";
        if(argc>2&&std::string(argv[2])=="--survey"){survey(out);return 0;}
        bankTest(out);shapeTest(out);backing(out);refinement(out);
        out.flush();
        stackChecks::pieces(out);stackChecks::sounds(dir,out);if(argc>2&&std::string(argv[2])=="--unit")return 0;
        stackChecks::compare(dir,out);
        if(argc>2)return 0;
        impacts(dir,out);
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}

