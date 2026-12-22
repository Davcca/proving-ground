#include "game.hpp"
#include "contactworker.hpp"
#include "lane_objects.hpp"
#include "recipes.hpp"
#include "lane_driver.hpp"
#include "panels.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace {
void require(bool ok,const std::string& msg){if(!ok)throw std::runtime_error(msg);}
size_t bounds(){
    size_t probes=0;
    for(const auto& d:site().features)for(int z=0;z<76;z++){
        double half=z%5==0?.125:.75;
        double dy=(z%3?.581*sin(z*.95):.5)*d.width;
        double x=d.x+d.diagonal*dy+(.5+.78*cos(z*.31))*d.length;
        double y=d.y+dy;
        double high=d.upperBound(x,y,half);
        require(high>=0.,"Negative terrain limit");
        for(int i=-4;i<=4;i++)for(int j=-4;j<=4;j++){
            double h=d.sample(x+i*half*.25,y+j*half*.25);
            require(h<=high+1.e-9,"Profile exceeded its bound");
            probes++;
        }
    }
    return probes;
}
struct Range {const char* title;V from,to;Fixture layout=Fixture::Site;int custom=-1;};
constexpr Range lanes[]={
    {"Heavy hitter, level apron",{261.,390.},{394.,390.},Fixture::Site,16},
    {"Build, winter ridge",{264.,392.},{393.,388.},Fixture::Site,6},
    {"Rock garden",{775,195.6},{946,196.4}},
    {"Cross-axle",{772,181.6},{945,180.8}},
    {"Ruts",{775,210.4},{916,211.6}},
    {"Grade shoulder",{1420,565},{1745,599}},
    {"Split climb",{779,265.4},{934,261.8}},
    {"Washboard",{774,607.5},{906,612.5}},
    {"Tabletop",{695,883.5},{819,882.5}},
    {"Adjustable curb",{1121.5,390.5},{1129,391.7},Fixture::AdjustableCurb},
    {"Rollover",{1180,109.8},{1210,112.3}},
    {"Earlier curb",{1120,349.6},{1129,352.1},Fixture::Original},
    {"Edge of site",{1995.,521},{2007.,531.}},
    {"Build, mixed",{262.,389.6},{394.,390.4},Fixture::Site,0},
    {"Build, twist",{264.,390.3},{392.,389.7},Fixture::Site,2},
    {"Build, high shoulder",{265.,393.9},{393.,393.6},Fixture::Site,7},
    {"Worked snow",{264.,390.},{392.,390.},Fixture::Site,9},
    {"Displaced mud",{264.,389.6},{392.,390.4},Fixture::Site,10},
    {"Split shoulder after a pass",{264.,390.6},{392.,389.4},Fixture::Site,11}
};
void linkCheck(std::ostream& out){
    auto seed=std::make_unique<Car>();
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto& def=frameDef();
    int total=0;
    for(int n:{0,1,2,7,23,47,63,64,65,161,470,1800})for(int pattern=0;pattern<18;++pattern){
        seed->station(Location::Pits,false);
        auto& f=seed->state.shell.impactFrame;
        f.awake=1;
        // Move nodes at both ends of the table and on either side of
        // 64-link boundaries. Keep a nonzero elastic ledger on sleeping
        // links, including very small values between much larger ones.
        for(int i=0;i<n;++i){
            auto j=(pattern*193+i*29)%def.patch.size();
            auto& point=f.point[j];
            point.velocity=V{.157*sin(j*9.),-.06,.1*cos(double(j))};
            if(pattern%3==0)point.displacement=V{.005*cos(i),-.003,.001};
        }
        int period=std::array{1,2,8,63,257,16384}[pattern%6];
        for(size_t k=0;k<def.links.size();++k)if((k+pattern)%period==0)
            f.strainEnergy[k]=k%3==0?47.3125f:k%3==1?0x1p-22f:.30891f;
        f.strainEnergy[def.links.size()-1]=.093871f;
        *a=*seed;*b=*seed;
        std::array<HubLoad,4> ha{},hb{};
        BodyLoad la,lb;
        for(int j=0;j<4;j++)ha[j].r=hb[j].r=geometry(seed->state.wheels[j],j,0.).point-seed->sprung.center;
        for(int step=0;step<3;++step){
            a->state.shell.impactFrame.awake=b->state.shell.impactFrame.awake=1;
            impactStep(*a,la,ha,{},.0005,false,false);
            impactStep(*b,lb,hb,{},.0005,false,false,nullptr,false,ContactSearch::Exhaustive);
            if(a->state!=b->state||ha!=hb||la.f!=lb.f||la.m!=lb.m)
                throw std::runtime_error("Link mismatch with "+std::to_string(n)+" moving seeds, pattern "+std::to_string(pattern));
            ++total;
        }
    }
    out<<"\n## Inactive members\n\n"<<total<<" matching substeps against the full link pass, with 0 to 1,800 moving seeds. "
       <<"The two paths retained exactly the same state and reactions across the change from sparse to dense loads.\n";
}
// Run both searches on the same shallow scrape, with a loose target
// at the nose. Cover a clean side, undertray contact and rolling off
// support with a freshly dented bumper. The reference keeps all of the
// terrain lookups and evaluates the material trials on the owner thread.
void pairedCheck(std::ostream& out){
    using P=builder::Props;
    using Lane=builder::LaneObjects;
    auto seed=std::make_unique<Car>();
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto& def=frameDef();
    int total=0,both=0,hit=0,road=0;
    auto posts=detail::ContactWorker::submissions;
    for(auto prop:{P::Ball,P::Barrel,P::Pin})for(int kind=0;kind<3;++kind){
        auto& course=seed->spec.road;
        course.layout=Fixture::Site;course.contactLaw=1;
        course.track=builder::recipes[std::array{16,2,6}[kind]].track;
        course.track.setProps(0,prop);
        for(int i=0;i<32;++i){
            auto yaw=.34*sin(.84*i);
            double x=Lane::line(0)-3.72+(i%3)*.10;
            V start{x,builder::center+.78*sin(1.47*i)};
            seed->place(start,yaw,std::array{1.,14.,27.,55.55}[i%4]);
            auto& state=seed->state;auto& pose=state.body;auto& frame=state.shell.impactFrame;
            pose.r=rz(yaw)*rx(i%6?.146*sin(i*.66):i*1.64)*ry(.081*cos(.84*i));
            frame.awake=1;
            for(int j=0;j<nFlex;j++){
                frame.flex.x[j]=.0032*cos(2.4*i+j);
                frame.flex.v[j]=2.15*sin(2.15*i+j);
            }
            double base=-1.e6;
            for(size_t n=0;n<def.patch.size();n++){
                auto& g=def.patch[n];
                auto& p=frame.point[n];
                p.displacement=i%4?V{.013*sin(4*g.at.y),.015*cos(g.at.z),.012*cos(7*g.at.x)}:V{};
                p.velocity=n%(i%2?7:71)==0?V{.526,-.24,.16*cos(double(n))}:V{};
                V v=g.center+V(p.displacement)+def.shape[n].sum(frame.flex.x);
                V arm=pose.r*(v-seed->sprung.center);
                base=max(base,state.soil.height(course,pose.p+arm)+g.radius-arm.z);
            }
            state.v.z=-3.;state.w={-.16,.19,.41};
            state.driven.count=1;state.driven.ids[0]=Lane::id(0);
            for(double gap:{-.030,-.00001,.001,.042}){
                pose.p.z=base+gap;
                *a=*seed;*b=*seed;
                std::array<HubLoad,4> ha{},hb{};
                BodyLoad la,lb;
                for(int j=0;j<4;j++)ha[j].r=hb[j].r=geometry(state.wheels[j],j,0.).point-seed->sprung.center;
                double dt=i%2?.00025:.0005;
                impactStep(*a,la,ha,{},dt,true,true);
                detail::ContactWorker::inlineOnly=true;
                impactStep(*b,lb,hb,{},dt,true,true,nullptr,false,ContactSearch::Exhaustive);
                detail::ContactWorker::inlineOnly=false;
                if(a->state!=b->state||ha!=hb||la.f!=lb.f||la.m!=lb.m)
                    throw std::runtime_error("Paired contact mismatch on section "+std::to_string(kind)+
                        " prop "+std::to_string(int(prop))+" pose "+std::to_string(i)+" gap "+std::to_string(gap));
                bool touched=a->state.driven.faces[0].impulse>0.;
                bool loaded=norm2(a->state.shell.groundImpulse)>0.;
                both+=touched&&loaded;road+=loaded;hit+=touched;total++;
            }
        }
    }
    require(both>10&&hit>both&&road>both&&road<total,"Missing simultaneous contact");
    out<<"\n## Object and ground together\n\n"<<total
       <<" matching trials with a ball, drum or pin and a flat, rutted or banked lane. "
       <<"The object carried load in "<<hit<<" substeps and the ground in "<<road
       <<". Both pushed on the car in "<<both<<". The bounded path posted "
       <<detail::ContactWorker::submissions-posts<<" read-only material jobs.\n";
}
void check(std::ostream& out){
    auto seed=std::make_unique<Car>(),a=std::make_unique<Car>(),b=std::make_unique<Car>();
    auto& def=frameDef();
    int total=0,loaded=0;
    for(auto line:lanes){
        int struck=0,count=0;
        std::unique_ptr<soil::Bed> bed;
        if(line.custom>=9&&line.custom<=11){
            auto g=std::make_unique<Game>();
            auto m=builder::preset(line.custom);
            builder::demo::stage(*g,m);
            for(int i=0;i<18000&&!g->passage.done();i++)g->tick(builder::demo::controls(*g,line.custom));
            require(g->car.state.soil.touched==255&&g->car.state.soil.valid(g->car.spec.road),"Missing ruts");
            bed=std::make_unique<soil::Bed>(g->car.state.soil);
            bed->tires={};
        }
        for(int k=0;k<68;k++){
            double u=(k+.5)/68;
            V center=line.from*(1.-u)+line.to*u+Y*(.94*sin(3.21*k));
            double yaw=.24*sin(k*.777);
            auto& road=seed->spec.road;
            road.layout=line.layout;
            road.track=line.custom>=0?builder::recipes[line.custom].track:builder::Track{};
            if(line.custom==7)for(auto& cell:road.track.bays)cell.level=cell.level<0?-10:10;
            if(adjustable(road))road.curbHeight=std::array{0.,.019,.097,.126,.180}[k%5];
            seed->place(center-X*1.38,yaw,2.7+.23*k);
            auto& state=seed->state;auto& pose=state.body;auto& frame=state.shell.impactFrame;
            if(bed)state.soil=*bed;
            pose.p=center;
            pose.r=rz(yaw)*rx(k%5?.21*sin(k*.66):k*1.64)*ry(.17*cos(.84*k));
            frame.awake=k%3!=0;
            for(int j=0;j<nFlex;j++){
                frame.flex.x[j]=.0028*sin(1.63*k+j);
                frame.flex.v[j]=2.15*cos(2.15*k+j);
            }
            double base=-1.e6;
            for(size_t n=0;n<def.patch.size();n++){
                auto& g=def.patch[n];
                auto& p=frame.point[n];
                p.displacement=k%4?V{.013*sin(4*g.at.y),.015*cos(g.at.z),.012*cos(7*g.at.x)}:V{};
                p.velocity=frame.awake&&n%53==0?V{.54,-.27,.1*cos(double(n))}:V{};
                V v=g.center+V(p.displacement)+def.shape[n].sum(frame.flex.x);
                V arm=pose.r*(v-seed->sprung.center);
                base=max(base,state.soil.height(road,center+arm)+g.radius-arm.z);
            }
            state.v.z=-(1.+5.*u);state.w={-.16,.19,.41};
            for(double gap:{-.082,-.019,-.00001,.00001,.043,.202,.695}){
                pose.p.z=base+gap;
                *a=*seed;*b=*seed;
                std::array<HubLoad,4> ha{},hb{};
                BodyLoad la,lb;
                for(int j=0;j<4;j++)ha[j].r=hb[j].r=geometry(state.wheels[j],j,0.).point-seed->sprung.center;
                double dt=k%2?.00025:.0005;
                impactStep(*a,la,ha,{},dt,true,true);
                impactStep(*b,lb,hb,{},dt,true,true,nullptr,false,ContactSearch::Exhaustive);
                if(a->state!=b->state||ha!=hb||la.f!=lb.f||la.m!=lb.m)
                    throw std::runtime_error(std::string(line.title)+" mismatch at "+std::to_string(k)+" gap "+std::to_string(gap));
                struck+=b->state.shell.impactFrame.load>0.;
                ++count;
            }
        }
        total+=count;loaded+=struck;
        require(struck>50&&count-struck>50,line.title);
        out<<"| "<<line.title<<" | "<<count<<" | "<<struck<<" |"<<std::endl;
    }
    out<<"\n"<<total<<" matching states including "<<loaded<<" contacts.\n";
}
}
int main(int argc,char** argv)try{
    auto dir=fs::path(argc>1?argv[1]:"runs/groundsearch");
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Terrain contact search\n\n"<<bounds()<<" elevation samples bounded across the course profiles. "
       <<"The fast lookup is compared with the original mesh search and the full height calculation. "
       <<"Every test requires equal body force, moment, four wheel reactions and complete car state. "
       <<"Each line includes seven gaps, body roll, motion and shell deflection.\n\n"
       <<"| Surface | Compared | Contacts |\n|---|---:|---:|\n";
    check(out);linkCheck(out);pairedCheck(out);
    if(!out)throw std::runtime_error("Report write failed");
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
