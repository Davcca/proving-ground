#include "replay.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
using namespace pg;
namespace {
bool inside(const std::vector<int>& ids,int k){
    return std::find(ids.begin(),ids.end(),k)!=ids.end();
}
bool inspect(const Site& map){
    int i=0;
    for(const auto& o:map.objects){
        if(o.id!=i++||!(o.half.x>0&&o.half.y>0&&o.half.z>0&&norm2(o.center)<1e8))return false;
        for(int x:{-1,0,1})for(int y:{-1,0,1}){
            V q=o.center+o.rotation()*V{o.half.x*x,o.half.y*y,o.half.z*x};
            if(!inside(map.nearby(q.x,q.y),o.id))return false;
        }
    }
    for(auto& tree:map.trees){
        auto& o=map.objects.at(tree.object);
        if(o.kind!=Solid::Trunk||o.half.x!=tree.radius||gap(tree.p,o.center)>.001||
           abs(tree.p.z-map.height(tree.p.x,tree.p.y))>.001)return false;
    }
    for(auto& t:map.turbines)if(map.objects.at(t.object).kind!=Solid::Tower)return false;
    for(auto& prop:map.structures)if(prop.first<0||prop.count<=0||
        prop.first+prop.count>int(map.objects.size())||gap(map.objects.at(prop.first).center,prop.p)>1.)return false;
    i=0;
    for(auto& m:map.markers)if(!inside(map.localMarkers(m.foot),i++)||
        abs(m.foot.z-map.height(m.foot.x,m.foot.y))>.001)return false;
    i=0;
    for(auto& d:map.posts)if(!inside(map.localPosts(d.foot),i++)||
        abs(d.foot.z-map.height(d.foot.x,d.foot.y))>.001||d.type!=MarkerType::Delineator)return false;
    return map.markers.size()<=Markers::limit&&map.posts.size()<=Markers::limit;
}
struct ApproachCase {
    const char* name;
    V p;
    double yaw;
    bool solid;
    bool light=false;
};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/grounds";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    const auto& map=site();
    auto car=std::make_unique<Car>();
    auto& a=car->state;
    auto& m=a.markers;
    bool pass=true;
    auto check=[&](bool ok,const char* label){
        if(!ok){pass=false;std::cerr<<label<<"\n";}
        return ok?"Pass":"FAIL";
    };
    out<<"# Trackside contact\n\n"<<map.objects.size()<<" static shapes including "<<map.trees.size()
       <<" trunks and "<<map.turbines.size()<<" towers. "<<map.markers.size()<<" infield props and "<<map.posts.size()<<" mountain reflectors move independently. "
       <<"Spatial index, dimensions and placement check · "<<check(inspect(map),"Spatial index")<<".\n\n"
       <<"## Straight approaches at 43.2 km/h\n\n"
       <<"Peak body contact, maximum local displacement, speed at 540 ms and count of loose objects disturbed. "
       <<"These check the simulated response. They are not measurements of actual crash severity.\n\n"
       <<"| Target | kN | mm | km/h | Moved | Result |\n|---|---:|---:|---:|---:|---|\n";
    std::vector<ApproachCase> cases={
        {"Tree",(map.trees.back().p-X*6.).flat(),0,true},
        {"Lighting mast",{169.,1141},0,true},
        {"Distance sign",{214.,1051.2},0,true},
        {"Lane board",{126.,1068.},0,true},
        {"Timing bridge, inside",{1804.,1100},0,false},
        {"Timing bridge, column",{1804.,1090.28},0,true},
        {"Start gantry, inside",{1107.,1010},pi,false},
        {"Start gantry, foot",{1107.,1000},pi,true},
        {"Perimeter",{1000.,1192.},pi/2,true},
        {"Pit building, doors",{810.,949.},pi/2,true},
        {"Pit building, corner pier",{779.,963.},0.,true},
        {"Loading container",{1676.,278.},pi/2,true},
        {"Quarry, tire stack",{857.,95.},0.,true},
        {"Quarry, concrete divider",{900.,89.},pi/2,true},
        {"Bollard at first aperture",{1619.,267.914},0.,true},
        {"First aperture, centered",{1619.,265.},0.,false},
        {"Last aperture, centered",{1853.,265.},0.,false},
        {"Steel rail",{1410.,314.},pi/2,true},
        {"Advertising wall",{648.,982.},pi/2,true},
        {"Slalom cone",{174.,492.},0,false,true},
        {"Clears cone by 1.2 m at centerline",{174.,493.2},0,false}
    };
    for(auto t:{MarkerType::Reflector,MarkerType::Flag}){
        for(auto& d:map.markers)if(d.type==t&&d.foot.x>500){
            V p=(d.foot-heading(d.yaw)*6.).flat();
            cases.push_back({t==MarkerType::Flag?"Gate flag":"Bend marker",p,d.yaw,false,true});
            break;
        }
    }
    out<<std::fixed<<std::setprecision(1);
    for(auto& run:cases){
        car->place(run.p,run.yaw,12.);
        double force=0;
        for(int i=0;i<270;i++){
            car->step({0.,0.,0.,0.,1,Controls::Coast});
            force=max(force,a.shell.contact);
        }
        double displacement=a.shell.impactFrame.peakDisplacement;
        bool okay=car->healthy()&&m.valid()&&(run.light==(m.count!=0))&&
            (run.solid?force>60000&&displacement>.009&&car->speed()<10.:
                       force<1&&displacement<.001&&car->speed()>11.);
        out<<"| "<<run.name<<" | "<<force*.001<<" | "<<displacement*1000<<" | "<<car->speed()*3.6
           <<" | "<<m.count<<" | "<<check(okay,run.name)<<" |\n";
    }
    out<<"\n## Loose props\n\n";
    auto rec=std::make_unique<Recording>(),play=std::make_unique<Recording>();
    double clear=0;
    for(int test=0;test<4;++test){
        double v=test==3?35.:14.;
        double offset=std::array{1.2,.8,0.,0.}[test];
        car->place({174.,492.+offset},0,v);
        rec->begin(*car);
        double peak=0.,rise=0.;
        bool healthy=true;
        for(int i=0;i<1900;++i){
            rec->record(*car,{0.,0.,0.,0.,1,Controls::Coast});
            healthy&=car->healthy();
            peak=max(peak,norm(m.bodies[0].spin.value()));
            rise=max(rise,double(m.bodies[0].offset.z));
        }
        if(!test)clear=car->speed();
        bool result=healthy&&m.valid()&&car->damage()<.001&&
            (test?(m.count>=3&&peak>6.&&rise>.09&&!m.live(0)&&norm(m.bodies[0].offset.value())>2.):m.count==0)&&
            (test==3?car->speed()>31.:car->speed()>clear-.37);
        out<<"- "<<check(result,"Cone exit")<<" · "<<v*3.6<<" km/h, "<<offset<<" m lateral offset. "
           <<m.count<<" moved, "<<peak<<" rad/s peak spin, "<<rise<<" m base lift. Exit after 3.8 s at "<<car->speed()*3.6<<" km/h.\n";
        if(test==2){
            auto end=car->hash();
            auto path=dir/"cones.pgr";
            bool ok=rec->save(path)&&play->load(path)&&play->verify()==-1;
            play->seek(*car,132);for(int i=132;i<play->size();++i)play->play(*car,i);
            ok&=end==car->hash();
            out<<"- "<<check(ok,"Cone replay")<<" · A saved recording restores moving objects through a mid-impact seek and replay.\n";
            m.bodies[0].spin.x=std::numeric_limits<float>::quiet_NaN();
            out<<"- "<<check(!m.valid()&&!car->healthy(),"Invalid motion")<<" · Reject non-finite motion.\n";
        }
    }
    car->station(Location::Loop,false);
    out<<"- "<<check(!m.count&&m.valid(),"Reset")<<" · Restaging restores the props.\n";
    std::cout<<"Trackside contact "<<(pass?"passed":"failed")<<"\n";
    return pass?0:1;
}
