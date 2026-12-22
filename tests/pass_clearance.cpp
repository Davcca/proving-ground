#include "game.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "contactworker.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
size_t gradients(std::ostream& out){
    auto& pass=alpine::pass();
    int tiles=0,refused=0,below=0;
    size_t probes=0;
    double maximum=0.;
    for(int i=0;i<1200;i++){
        auto road=pass.at(pass.length()*(i+.37)/1200.);
        V p=i%2?road.at+left(road.dir)*sin(2.94*i)*12.:
            V{1000.+1395.*cos(17.73*i),2600.+1395.*sin(4.01*i)};
        for(double r:{3.85,6.}){
            alpine::Pass::Slopes b;
            if(!pass.slopeBox(p.x,p.y,r,b)){refused++;continue;}
            tiles++;
            maximum=max(maximum,norm(b.limits()));
            for(int j=0;j<=10;j++)for(int k=0;k<=10;k++){
                V q=p+V{r*(.2*j-1.),r*(.2*k-1.)};
                double z=pass.ground(q.x,q.y);
                if(z<0.)below++;
                for(double h:{.0001,.025,.089*.65,.25*.65}){
                    for(int d:{0,1}){
                        V w=q;
                        double step=w[d]>=p[d]?-h:h;
                        w[d]+=step;
                        double g=(pass.ground(w.x,w.y)-z)/step;
                        require(g>=b.lower[d]&&g<=b.upper[d],"Slope outside its control hull");
                        probes++;
                    }
                }
            }
        }
    }
    require(refused&&below&&maximum>.6&&tiles>1500,"Incomplete slope coverage");
    out<<"Checked "<<probes<<" finite differences on "<<tiles
       <<" tiles. The slope boxes included "<<below<<" positions below zero elevation. "
       <<"The largest gradient limit was "<<maximum<<". In "<<refused
       <<" boxes that reached the edge, the lookup declined the shortcut.\n\n";
    return probes;
}
struct Range {const char* title;int count;Fixture survey;};
void contacts(std::ostream& out){
    auto seed=std::make_unique<Car>();
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto& def=frameDef();
    auto& pass=alpine::pass();
    Range sets[]={{"Travel lanes",72,Fixture::Site},{"Legacy pass",48,Fixture::RidgeSite},
        {"Shoulders",72,Fixture::Site},{"Beyond the barriers",72,Fixture::Site},
        {"Survey edges",48,Fixture::Site},{"Rollovers",48,Fixture::Site},
        {"Active deformation",72,Fixture::Site},{"Previous hills",24,Fixture::FencedSite},
        {"Gravel crests",90,Fixture::Site},{"After scraping",96,Fixture::Site},
        {"Settled body on pavement",54,Fixture::PostSite},{"Hood folds",36,Fixture::Site},
        {"A point waking",24,Fixture::Site},{"Pending fracture",24,Fixture::Site},
        {"Severe local set",24,Fixture::Site},{"Rotated crest and verge",72,Fixture::Site}};
    int total=0,clear=0,hit=0;
    out<<"| Area | Poses and gaps | Cleared in groups | Loaded |\n| --- | ---: | ---: | ---: |\n";
    for(int group=0;group<int(std::size(sets));group++){
        auto& course=seed->spec.road;
        const auto& row=sets[group];
        course.layout=row.survey;
        int n=0,cold=0,hot=0;
        for(int i=0;i<row.count;i++){
            auto road=pass.at(92.+(pass.length()-111.)*(i+.25)/row.count);
            if(group>=8&&group!=10){
                auto& stage=timber::road();
                road=stage.at(timber::lead+timber::distance()*(i+.33)/row.count);
                if(group==15)road=stage.at(std::array{249.,1146.,2927.,2969.,3742.,4810.}[i%6]+14.*sin(.239*i));
            }
            double off=(group==2?7.5:group==3?24.:group==15?6.7:2.94)*sin(i*.937+4.*group);
            V start=(road.at+left(road.dir)*off).flat();
            if(group==4){
                double inset=4.+(i%12)*.955;
                start=i<12?V{-400.+inset,2856.}:i<24?V{2400.-inset,1979.}:
                    i<36?V{1440.,1200.+inset}:V{1850.,4000.-inset};
            }
            double yaw=angle(road.dir)+(i%2?pi:0.)+.21*sin(.613*i);
            double speed=std::array{1.7,14.,27.,55.55}[i%4];
            seed->place(start,yaw,speed);
            auto& s=seed->state;auto& pose=s.body;auto& f=s.shell.impactFrame;
            double dt=std::array{.002,.001,.0005,.00025}[(i+group)%4];
            pose.r=pose.r*rx(group==5?i*1.694:.023*sin(.41*i))*ry(.042*cos(.751*i));
            s.v.z-=2.2+.65*cos(.95*i);s.w={.42*sin(i),.5*cos(i),.12};
            double base=-1.e6;
            if(group>=9){
                s.clock=.15;f.firstNode=0;f.episodes=1;f.touched=3;
                f.spring=110.;f.peakDisplacement=.051;
                f.recentImpulse=V{4.,43.,810.};
                f.frontPulse={1284.,10340.,80.};f.sidePulse={428.,2381.,270.};
                // Probe both ordinary decay and a threshold crossing
                // during the first sleep step after a landing.
                if(i%3==0)f.recentImpulse.x=12017.;
                if(group==11)for(auto& h:f.hood){
                    h.rise=.186+.05*cos(double(i));h.speed=2.;h.shortening=.04;
                }
                if(group==12)f.point[321].velocity=V{.07,.15,.41};
                if(group==13)f.panes[1].intensity=.52;
            }
            if(group==6){
                f.awake=i%2;
                for(int j=0;j<nFlex;j++){
                    f.flex.x[j]=.0032*cos(2.4*i+j);f.flex.v[j]=2.15*sin(2.15*i+j);
                }
            }
            for(size_t j=0;j<def.patch.size();j++){
                auto& g=def.patch[j];
                if(f.shed[j])continue;
                auto& u=f.point[j];
                if(group==6){
                    u.displacement=V{.067*sin(1.7*g.at.y*i),.063*cos(.71*g.at.x),.164*cos(5.36*g.at.x)};
                    if(f.awake&&j%29==0)u.velocity=V{.254,-.33,1.3*sin(double(j))};
                }
                if(group>=9&&g.center.z<.67&&j%19==0){
                    u.displacement=V{.006*sin(1.7*g.at.y*i),.004*cos(.71*g.at.x),.039*cos(5.36*g.at.x+.11*i)};
                    u.elastic=2.;
                }
                if(group==14&&j==251)u.displacement=V{.01,-.02,-g.center.z-.09};
                V p=g.center+V(u.displacement);
                if(g.zone==Zone::Hood)p.z+=HoodPoint(g.at).position(f);
                V arm=pose.r*(p-seed->sprung.center);
                V q=pose.p+arm;
                double ratio=roadNormal(course,q,max(.025,g.radius*.65)).z;
                base=max(base,elevation(course,q)+g.radius/ratio-arm.z);
            }
            for(double gap:{-.041,-.00001,.00001,.006,.029,.117,.42}){
                pose.p.z=base+gap;
                bool early=passClear(*seed,dt);
                if(gap<=.00001)require(!early,"Cleared a touching patch");
                if(group==6||group==7||(group>=12&&group<=14))
                    require(!early,"Bypassed unresolved contact, fracture or an early survey");
                *a=*seed;*b=*seed;
                std::array<HubLoad,4> ha{},hb{};
                BodyLoad la,lb;
                for(int j=0;j<4;j++)ha[j].r=hb[j].r=geometry(s.wheels[j],j,0.).point-seed->sprung.center;
                impactStep(*a,la,ha,{},dt,true,true);
                detail::ContactWorker::inlineOnly=true;
                impactStep(*b,lb,hb,{},dt,true,true,nullptr,false,ContactSearch::Exhaustive);
                detail::ContactWorker::inlineOnly=false;
                if(a->state!=b->state||ha!=hb||la.f!=lb.f||la.m!=lb.m)
                    throw std::runtime_error("Contact mismatch in "+std::string(row.title)+
                        " at "+std::to_string(i)+" gap "+std::to_string(gap));
                if(b->state.shell.impactFrame.load>0.){
                    require(!early,"Cleared a loaded underside");
                    hot++;
                }
                n++;cold+=early;
            }
        }
        require(hot>0&&hot<n,"No load transition");
        if(group<=1||(group>=8&&group<=11))require(cold>row.count,"Skipped too few clear poses");
        out<<"| "<<row.title<<" | "<<n<<" | "<<cold<<" | "<<hot<<" |\n";
        total+=n;hit+=hot;clear+=cold;
    }
    out<<"\n"<<total<<" matching states including "<<hit
       <<" loaded contacts. The grouped check cleared "<<clear<<" of the poses.\n";
}
}
int main(int argc,char** argv)try{
    auto dir=fs::path(argc>1?argv[1]:"runs/pass-clearance");
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# North Pass and Timber Run ground contact\n\n";
    gradients(out);
    out<<"For each pose, compute the minimum ride height that keeps every sphere above the road, "
       <<"including the radius-dependent normal projection. Move from 41 mm penetration "
       <<"to 420 mm clearance with two trials only 10 micrometres from contact. Compare with "
       <<"a full terrain lookup and single-threaded material evaluation. Require matching "
       <<"body force, moment, four wheel reactions and complete car state after the substep.\n\n";
    contacts(out);
    out<<"\nPASS\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
