#include "mesh.hpp"
#include "replay.hpp"
#include "valley.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void inventory(std::ostream& out){
    auto& m=postSite();auto& former=ridgeSite();
    require(m.objects.size()==former.objects.size()&&m.turbines.size()==farm::count,"Survey size changed");
    for(int k=16;k<=39;k++){
        Road r;r.layout=Fixture(k);
        auto& world=terrainFor(r);
        require(&world==(k<22?&fencedSite():k<28?&former:k<34?&m:&site())&&passOpen(r.layout)==(k>=22),"Bad replay survey");
        require(fixedStacks(r)==((k-16)%6<3)&&yielding(r)!=fixedStacks(r),"Stack generation");
        require(curbFree(r)==((k-16)%3==1)&&adjustable(r)==((k-16)%3==2),"Lost insert");
        for(int variant=0;variant<6;variant++){
            auto f=Fixture(int(Fixture::FixedSite)+variant);Road change=r;
            change.layout=sameSurvey(r.layout,f);
            require(equipmentFor(change.layout)==f&& &terrainFor(change)==&world,"Variant changed survey");
        }
    }
    out<<"# Tower footings\n\nThe two archived layouts immediately before and after the footing change each contain "<<m.objects.size()
       <<" fixed objects. The current forest has "<<site().objects.size()<<" solids. All 24 combinations of fence, footing, branch, stack and curb preserved their survey through six equipment changes each.\n\n";
    double root=100.;
    for(auto& tree:m.trees){
        auto& trunk=m.objects.at(tree.object);
        auto& old=former.objects.at(tree.object);
        require(abs(trunk.center.z+trunk.half.z-old.center.z-old.half.z)<1.e-9&&
                abs(trunk.center.z-trunk.half.z-tree.p.z+.85)<1.e-9,"Trunk end");
        for(int j=0;j<12;j++){
            V p=tree.p+heading(j*pi/6.)*tree.radius;
            root=min(root,m.height(p.x,p.y)-trunk.center.z+trunk.half.z);
        }
    }
    out<<"At 12 places around each of "<<m.trees.size()<<" trunks the shallowest root was "<<1000.*root<<" mm below ground.\n\n";
    out.flush();
    require(root>0.,"Exposed trunk");
    double oldGap=0.,gap=0.;
    size_t pads=0,gaps=0;
    for(auto& prop:m.structures)if(prop.type==Furnishing::Board){
        for(int id:{prop.first+2,prop.first+4}){
            auto& current=m.objects.at(id);
            auto& legacy=former.objects.at(id);
            auto footprint=[&](const Object& o){
                double air=-1.e6;
                for(int x:{-1,0,1})for(int y:{-1,0,1}){
                    V p=o.center+V{x*o.half.x,y*o.half.y,-o.half.z};
                    air=max(air,p.z-m.height(p.x,p.y));
                }
                return air;
            };
            auto last=footprint(legacy);
            gaps+=last>.001;
            gap=max(gap,footprint(current));oldGap=max(oldGap,last);
            pads++;
        }
    }
    out<<"Of "<<pads<<" inspected sign bases, "<<gaps<<" had over 1 mm of air under at least one sample on the original survey. "
       <<"The largest gap changed from "<<oldGap*1000.<<" to "<<gap*1000.<<" mm.\n\n";
    require(pads>300&&gaps>0&&gap<1.e-5,"Floating support");
    World w;farm::generate(w);
    auto& mesh=w.mesh;
    size_t closed=0,poses=0;
    for(auto& c:w.chunks){
        bool spinning=c.group>=farm::heads&&c.group<farm::foot;
        for(uint32_t i=0;i<c.count;i++){
            auto& v=mesh.vertices.at(mesh.indices.at(c.index+i));
            require(std::isfinite(norm2(v.p))&&std::isfinite(norm2(v.n)),"Invalid tower mesh");
            if(spinning){
                auto& t=m.turbines.at((c.group-farm::heads)%farm::count);
                auto pose=farm::motion(t,{0.,11.},5.7);
                V p=(c.group>=farm::rotors?pose.blades:pose.head)*V(v.p);
                require(norm(p-c.center)<=c.radius,"Blade leaves draw sphere");
            }else require(norm(V(v.p)-c.center)<=c.radius,"Invalid tower group");
        }
        if(c.group==farm::foot)++closed;
    }
    require(closed==farm::count,"Missing tower base");
    out<<"All radii sampled at 360 angles on the tire surface. The rotor check covers wind settings in 2 m/s increments and all blade angles in 5° increments.\n\n"
       <<"| Tower | Radius m | Low edge exposed before, m | Least embedment now, m | Clearance under moving tip, m |\n"
       <<"|---|---:|---:|---:|---:|\n";
    for(auto& t:m.turbines){
        auto& object=m.objects.at(t.object);
        auto& old=former.objects.at(t.object);
        double exposed=0.,depth=100.,clear=1e6;
        require(object.kind==Solid::Tower&&object.half.x==t.radius()&&
                abs(object.center.z+object.half.z-t.top().z)<1.e-8,"Tower extent");
        for(int i=0;i<360;i++){
            V p=t.base+heading(i*deg)*t.radius();
            double z=m.height(p.x,p.y);
            exposed=max(exposed,old.center.z-old.half.z-z);
            depth=min(depth,z-object.center.z+object.half.z);
            require(t.base.z+t.plinth>z,"Lower part of tower buried");
        }
        for(int k=-20;k<=20;k+=2){
            V wind=Y*k;
            auto origin=farm::motion(t,wind,0.);
            V base=origin.blades.p;
            double radius=t.height*.504;
            double tip=radius*origin.rate;
            require(tip>=0.&&tip<=73.00001,"Overspeed");
            auto p=farm::motion(t,wind,11.);
            require(norm(origin.blades.r*rx(11.*origin.rate)*Z-p.blades.r.c)<1.e-9,"Unexpected rotor phase");
            for(int i=0;i<72;i++){
                V end=base+origin.blades.r*rx(5.*i*deg)*(Z*radius);
                clear=min(clear,end.z-m.height(end.x,end.y));
                ++poses;
            }
        }
        out<<"| "<<t.object<<" | "<<t.radius()<<" | "<<exposed<<" | "<<depth<<" | "<<clear<<" |\n";
        out.flush();
        require(depth>.64&&clear>15.,"Foundation or blade clearance");
    }
    out<<"\n"<<poses<<" blade positions. Only the tower column and the buried footing carry contact. The rotor and nacelle are scenery.\n";
}
struct Contact {
    double time=0.,speed=0.,residual=0.,z=0.,peak=0.;
    int id=-1;
};
void impacts(const fs::path& dir,std::ostream& out){
    auto r=std::make_unique<Recording>();
    auto play=std::make_unique<Recording>();
    auto c=std::make_unique<Car>();
    auto& t=site().turbines.at(8);
    double lowest=1e6;
    V down;
    for(int k=0;k<240;k++){
        V dir=heading(k*pi/120.);
        V p=t.base+dir*t.radius();
        double h=site().height(p.x,p.y);
        if(h<lowest){lowest=h;down=dir;}
    }
    out<<"\n## Eight approaches to the bank\n\nStart at 50.4 km/h with 9.4 m from rear axle to the column face. Coast for 0.8 s. "
       <<"The offset is the first contact point above 1 kN relative to the shell radius. Negative values are inside. "
       <<"The first two rows repeat the same downhill approach. Both were saved, reopened and verified.\n\n"
       <<"| Survey | From low side ° | Time s | Speed km/h | Offset mm | Impact height m | Peak force kN |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|\n";
    double previous=0.;
    for(int k=-1;k<8;k++){
        V radial=rz(max(0,k)*pi/4.)*down;
        c->spec.road.layout=k<0?Fixture::RidgeSite:Fixture::Site;
        c->place((t.base+radial*(t.radius()+9.4)).flat(),angle(-radial),14.);
        r->begin(*c);auto& a=c->state;
        Contact h;
        for(int i=0;i<400;i++){
            r->record(*c,{0.,0.,0.,0.,1,Controls::Coast});
            if(a.shell.contact>1000&&h.time==0.){
                h={a.clock,c->speed(),gap(a.shell.lastHit,t.base)-t.radius(),a.shell.lastHit.z,0.,a.shell.lastObject};
            }
            h.peak=max(h.peak,a.shell.contact);
            require(c->healthy(),"Unstable approach");
        }
        out<<"| "<<(k<0?"Original":"Footing")<<" | "<<max(0,k)*45<<" | "<<h.time<<" | "<<h.speed*3.6
           <<" | "<<1000.*h.residual<<" | "<<h.z<<" | "<<h.peak*.001<<" |\n";
        out.flush();
        require(h.id==t.object&&h.time>0.&&h.peak>1.e5,"Missed turbine");
        if(k<0){
            require(h.residual<-.55,"Original depth changed");previous=h.time;
        }else{
            require(abs(h.residual)<.012,"Hit too early or too late");
            if(!k)require(previous-h.time>.08&&h.z<t.base.z-.55,"Footing missed");
        }
        if(k<=0){
            auto path=dir/(k<0?"first-pass.pgr":"grounded.pgr");
            require(r->save(path)&&play->load(path)&&play->verify()==-1&&play->finalHash()==c->hash(),"Footing replay");
            play->seek(*c,200);
            require(c->spec.road.layout==(k<0?Fixture::RidgeSite:Fixture::Site),"Seek changed survey");
        }
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/footings";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(4);
        inventory(out);impacts(dir,out);
        out<<"\nPASS\n";
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
