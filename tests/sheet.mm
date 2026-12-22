#include "renderer.hpp"
#include "launch.hpp"
#include "flat150.hpp"
#include "breakage.hpp"
#include "platemap.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
using namespace pg;
using namespace pg::art;
namespace {
using Point=SkinSurvey::Point;
// Look through the front face of the plate onto the bumper underneath.
// One ray per film vertex. A lid, tab or broken grille can block that
// ray even if the sheet itself clears the external tool.
struct Visibility {
    std::array<std::vector<V>,32*20> bins;
    int direction=1,hidden=0,group=0;
    double overlap=0.;
    V source{};
    static int iy(double v){return clamp(int((v+.8)*20),0,31);}
    static int iz(double v){return clamp(int(v*20.),0,19);}
    void add(V p){bins[iz(p.z)*32+iy(p.y)].push_back(p);}
    void face(V p,V q,V s,int owner){
        V a=q-p,b=s-p;
        double den=a.y*b.z-a.z*b.y;
        if(abs(den)<1.e-13)return;
        for(int y=iy(min({p.y,q.y,s.y}));y<=iy(max({p.y,q.y,s.y}));++y)
            for(int z=iz(min({p.z,q.z,s.z}));z<=iz(max({p.z,q.z,s.z}));++z)
                for(auto& site:bins[z*32+y]){
                    V d=site-p;
                    double u=(d.y*b.z-d.z*b.y)/den,w=(a.y*d.z-a.z*d.y)/den;
                    if(u<0.||w<0.||u+w>1.)continue;
                    double occlusion=direction*(u*a.x+w*b.x-d.x);
                    if(occlusion>.0005)++hidden;
                    if(occlusion>overlap){group=owner;overlap=occlusion;source=site;}
                }
    }
};
struct Minimum {
    double gap=1.e6;
    int group=0,time=0;
    void take(double d,int part,int t){
        if(d<gap){gap=d;group=part;time=t;}
    }
};
struct Scan {
    Minimum points,centres,segments;
    size_t vertices=0,triangles=0,near=0;
    double extension=0.,length=0.,over=0.,under=0.,corrugation=0.;
    double rebound=0.,opposite=0.,peakBlock=0.;
    int at=0,group=0,frames=0;
    bool valid=true;
    void read(const SkinSurvey& mesh,const Mesh& bumper,const Car& car,const Launch& launch,int ms,std::ostream& log){
        const auto& o=site().objects[launch.fixture()];
        Pose pose=car.frame();M basis=rz(o.yaw);
        auto local=[&](V p){return basis.inv(pose*p-o.center);};
        auto gap=[&](V u){return nearestPoint(o.center+basis*u,o).gap;};
        std::vector<V> moved;
        std::vector<double> distance;
        std::map<float,std::map<float,V>> plate;
        Visibility rays;
        rays.direction=launch.kind==ImpactCase::Rear?-1:1;
        PlateFrame mount(car,rays.direction>0);
        double dent=0.,far=0.,vertex=100.;
        auto group=[](const Point& p){return int(p.code&255);};
        moved.reserve(mesh.samples.size());distance.reserve(mesh.samples.size());
        for(auto& p:mesh.samples){
            V offset=p.shift,pos=V(p.at)+offset;
            V m=local(pos);moved.push_back(m);
            double d=gap(m);distance.push_back(d);
            valid&=norm2(offset)<36.&&norm2(p.normal)<2.&&abs(p.cut)<10.&&std::isfinite(d);
            if(p.cut< -1.55)continue;
            points.take(d,group(p),ms);++vertices;vertex=min(vertex,d);
            if(((p.code>>16)&255)==Plate&&group(p)==(launch.kind==ImpactCase::Rear?15:14)){
                plate[p.at.z][p.at.y]=pos;
                rays.add(mount.local(pos));
            }
            if(launch.side()&&group(p)==3&&p.at.z>.32&&p.at.z<.87&&abs(p.at.y)>.84){
                bool same=p.at.y*launch.hand()>0;
                if(same)dent=max(dent,-launch.hand()*offset.y);
                else far=max(far,abs(offset.y));
            }
        }
        double ext=0.,edge=100.,mid=100.;
        int owner=0;
        auto checkEdge=[&](V u,V r,double length,double atA,double atB,int panel){
            // The distance field is 1-Lipschitz. Skip segments whose
            // endpoints already exclude contact along the whole edge.
            if(atA+atB>length+.016)return;
            ++near;
            auto test=[&](double t){
                double x=gap(u+r*sat(t));
                segments.take(x,panel,ms);edge=min(edge,x);
            };
            test(.5);
            if(o.round()||o.edge()){
                V h=u.flat();
                if(o.edge())h+=Flat150::mirror(Flat150::origin-Flat150::hub,o.edge());
                double t=-dot(h,r)/max(1.e-16,norm2(r.flat()));
                if(t>0.&&t<1.)test(t);
            }else{
                // Also test where the closest face changes on the
                // square end of the offset wall.
                double x=abs(u.x)-o.half.x,y=abs(u.y)-o.half.y;
                double diff=r.x*sign(u.x)-r.y*sign(u.y);
                if(abs(diff)>1.e-10&&abs(x-y)<length*1.415)test((y-x)/diff);
            }
        };
        for(size_t j=0;j<mesh.faces.size();j+=3){
            auto *id=&mesh.faces[j];
            const Point *v[]={&mesh.samples[id[0]],&mesh.samples[id[1]],&mesh.samples[id[2]]};
            if(min({v[0]->cut,v[1]->cut,v[2]->cut})< -1.55)continue;
            ++triangles;
            V a=moved[id[0]],b=moved[id[1]],c=moved[id[2]];
            auto& first=*v[0];
            if(mount.same(first.code)&&group(first)!=14&&group(first)!=15&&group(first)!=4&&!(first.code>>24)&&
               (rays.direction>0?first.at.x>2.52:first.at.x<.02)&&abs(first.at.y)<.67&&first.at.z<.96&&first.at.z>.18){
                auto body=[&](const Point* p){return mount.local(V(p->at)+V(p->shift));};
                rays.face(body(v[0]),body(v[1]),body(v[2]),group(first));
            }
            double d=gap((a+b+c)/3.);
            mid=min(mid,d);centres.take(d,group(*v[0]),ms);
            for(int k=0;k<3;++k){
                int n=(k+1)%3;
                V u=moved[id[k]],r=moved[id[n]]-u;
                double length=norm(r),change=length-norm(V(v[k]->at)-V(v[n]->at));
                if(change>ext){
                    ext=change;owner=group(*v[k]);
                    if(change>.105 && getenv("PG_TRACE_EDGES")){
                        auto show=[](V x){std::cerr<<" ("<<x.x<<","<<x.y<<","<<x.z<<")";};
                        std::cerr<<ms<<" ms  growth "<<change<<" group "<<owner<<" ["
                                 <<((first.code>>16)&255)<<"] carrier "<<((first.code>>11)&31)<<"  ";
                        show(v[k]->at);show(v[n]->at);
                        std::cerr<<" -> tool";show(u);show(u+r);std::cerr<<'\n';
                    }
                }
                checkEdge(u,r,length,distance[id[k]],distance[id[n]],group(*v[k]));
            }
        }
        valid&=bumper.vertices.size()>800;
        moved.clear();distance.clear();
        for(const auto& v:bumper.vertices){
            valid&=norm2(v.p)<40.&&norm2(v.n)<2.;
            moved.push_back(local(v.p));
            double d=gap(moved.back());distance.push_back(d);
            points.take(d,64+int(v.kind),ms);++vertices;
            vertex=min(vertex,d);
        }
        for(size_t j=0;j<bumper.indices.size();j+=3){
            auto fetch=[&](int k)->const Vertex&{return bumper.vertices[bumper.indices[j+k]];};
            V a=fetch(0).p,b=fetch(1).p,c=fetch(2).p;
            int panel=64+int(fetch(0).kind);
            if(rays.direction>0&&mount.same(0))rays.face(a,b,c,panel);
            auto id=&bumper.indices[j];
            double d=gap((moved[id[0]]+moved[id[1]]+moved[id[2]])/3.);
            mid=min(mid,d);centres.take(d,panel,ms);
            for(int k=0;k<3;++k){
                auto low=id[k],high=id[(k+1)%3];
                V span=moved[high]-moved[low];
                checkEdge(moved[low],span,norm(span),distance[low],distance[high],panel);
            }
            ++triangles;
        }
        if(ext>extension){extension=ext;at=ms;this->group=owner;}
        double width=0,maximum=0;
        for(auto& [z,row]:plate){
            V prev=row.begin()->second;
            double arc=0.;
            for(auto& [y,p]:row){arc+=norm(p-prev);prev=p;}
            maximum=max(maximum,abs(arc-.518));
            width+=arc/plate.size();
            valid&=row.size()==51;
        }
        valid&=plate.size()==10;
        under=min(under,width-.518);over=max(over,width-.518);
        corrugation=max(corrugation,maximum);
        length=max(length,dent);
        peakBlock=max(peakBlock,rays.overlap);
        if(ms==512){rebound=dent;opposite=far;}
        log<<launch.title()<<','<<launch.kmh<<','<<launch.offset<<','<<ms<<','<<1.e3*vertex
           <<','<<1.e3*mid<<','<<1.e3*min(1.,edge)<<','<<1.e3*ext<<','<<owner<<','<<1.e3*width<<','<<1.e3*maximum
           <<','<<1.e3*dent<<','<<1.e3*far<<','<<rays.hidden<<','<<rays.overlap*1.e3<<','<<rays.group
           <<','<<rays.source.x<<','<<rays.source.y<<','<<rays.source.z<<'\n';
        ++frames;
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool {
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/sheet";
        fs::create_directories(dir);
        Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
        auto game=std::make_unique<Game>();auto& g=*game;g.restart(Mode::Free,Location::Pole);
        Frame frame;frame.hud=false;frame.garage=true;
        std::ofstream out(dir/"report.md"),log(dir/"scan.csv");
        log<<"launch,kmh,offset,ms,all_vertex_gap_mm,centroid_gap_mm,edge_gap_mm,max_edge_growth_mm,group,mean_plate_arc_mm,max_row_error_mm,dent_mm,opposite_mm,blockages,cover_overlap_mm,block_group,x_m,y_m,z_m\n";
        out<<"# Contact on the rendered body\n\nMeasured on the Metal meshes and the front bumper assembly with the fixture hidden. Vertex, centre and edge gaps include the beam, harness and foam. Extension is measured on the persistent skinned mesh. Distances are in millimetres. Positive means outside. The edge check includes close midpoints, closest approaches to circular tools and crossings of the corner of the rectangular wall. The width error measures the most changed of ten rows of the registration plate. Times are milliseconds after launch.\n\n"
           <<"|Launch|km/h|Aim m|Frames|Vertex|Centre|Edge|Max extension|At ms|Plate error|Cover overlap|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        using K=ImpactCase;
        std::array<Launch,13> jobs={Launch{K::Side,32},Launch{K::Passenger,32},Launch{K::HeadOn,50},Launch{K::Rear,50},
            Launch{K::Wall,50},Launch{K::Corner,50},Launch::measured(Study::Pole),
            Launch::measured(Study::PassengerOffset),Launch::measured(Study::DriverOffset),Launch{K::Side,43,.25},
            Launch{K::HeadOn,68,-.55},Launch{K::Rear,72,.30},Launch{K::Wall,90}};
        bool pass=true;
        size_t vertices=0,triangles=0,near=0;
        std::ostringstream doors;
        for(auto& launch:jobs){
            if(argc>2&&!(atoi(argv[2])&(1<<int(&launch-jobs.data()))))continue;
            Scan result;
            launch.position(g.car);
            int tick=0;
            for(int ms:{86,90,104,120,130,142,150,166,182,190,210,232,248,512})@autoreleasepool{
                while(tick<ms){g.car.step(Launch::neutral);tick+=2;}
                if(!g.car.state.shell.impactFrame.hit())continue;
                frame.now=g.car.state.clock;
                render.capture(g,frame,400,226);
                result.read(render.surface(),render.bumper(),g.car,launch,ms,log);
            }
            auto& m=result;
            out<<'|'<<launch.title()<<'|'<<launch.kmh<<'|'<<launch.offset<<'|'<<m.frames<<'|'<<std::fixed<<std::setprecision(2)<<m.points.gap*1000
               <<'|'<<m.centres.gap*1000<<'|'<<m.segments.gap*1000<<'|'<<m.extension*1000<<'|'<<m.at<<'|'<<std::setprecision(4)<<m.corrugation*1000<<'|'<<m.peakBlock*1000<<"|\n"<<std::flush;
            log.flush();
            std::cerr<<launch.title()<<" v "<<m.points.gap*1e3<<" c "<<m.centres.gap*1e3<<" e "<<m.segments.gap*1e3
                     <<" g"<<m.segments.group<<" at "<<m.segments.time<<" length "<<m.extension*1e3<<" g"<<m.group<<" at "<<m.at
                     <<" plate "<<m.under*1e3<<" to "<<m.over*1e3<<" row "<<m.corrugation*1e3<<"\n";
            vertices+=m.vertices;triangles+=m.triangles;near+=m.near;
            pass&=m.frames>=12&&m.valid&&m.points.gap>=-.0001&&m.centres.gap>=-.0002&&m.segments.gap>=-.0004&&m.extension<.11;
            pass&=m.corrugation<.000005&&m.peakBlock<=.0005;
            if(launch.side()){
                doors<<'|'<<launch.title()<<'|'<<launch.kmh<<'|'<<launch.offset<<'|'<<std::setprecision(5)<<m.length*1.e3<<'|'<<m.rebound*1.e3<<'|'<<m.opposite*1.e3<<"|\n";
                pass&=m.rebound>.105&&m.length>m.rebound+.035&&m.opposite<.004;
            }
        }
        out<<"\n## Door motion\n\nMaximum inward movement across the visible struck door below the belt line, then movement remaining at 512 ms. Measured in the vehicle frame. The maximum can move from one location to another.\n\n"
           <<"|Launch|km/h|Aim m|Peak mm|Remaining mm|Opposite mm|\n|---|---:|---:|---:|---:|---:|\n"<<doors.str();
        out<<"\n"<<vertices<<" vertices, "<<triangles<<" triangle centres and "<<near<<" near-surface edge checks. The case set samples specific times and materials. It excludes released faces, wheels, separate effects and loose hardware.\n\n"<<(pass?"PASS":"FAIL")<<"\n";
        return pass?0:1;
    }
}
