#include "renderer.hpp"
#include "launch.hpp"
#include "breakage.hpp"
#include "platemap.hpp"
#include "skin.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <map>
using namespace pg;
using namespace pg::art;
namespace {
using Point=SkinSurvey::Point;
V moved(const Point& p){return V(p.at)+V(p.shift);}
int kind(const Point& p){return (p.code>>16)&255;}
int group(const Point& p){return p.code&255;}
struct Clearance {
    double margin=1.e6;
    V at{};
    int overlap=0,rays=0;
};
// Intersect the lateral ray through each fabric point with the *rendered*
// glass triangles. A vertical grid in the door plane accelerates the search.
Clearance curtain(const SkinSurvey& s,const std::vector<Vertex>& bags,int hand){
    struct Tri {V p,a,b;double det;};
    using Bin=std::vector<Tri>;
    std::array<Bin,60*18> bins;
    auto x=[](double t){return clamp(int((t-.05)*24.),0,59);};
    auto z=[](double t){return clamp(int((t-.802)*24.),0,17);};
    for(size_t i=0;i<s.faces.size();i+=3){
        const auto& m=s.samples[s.faces[i]];
        if(group(m)!=8||m.at.y*hand<=0.)continue;
        V p=moved(m),u=moved(s.samples[s.faces[i+1]]),v=moved(s.samples[s.faces[i+2]]);
        V a=u-p,b=v-p;
        double det=a.x*b.z-a.z*b.x;
        if(abs(det)<1.e-13)continue;
        for(int j=x(min({p.x,u.x,v.x}));j<=x(max({p.x,u.x,v.x}));++j)
            for(int k=z(min({p.z,u.z,v.z}));k<=z(max({p.z,u.z,v.z}));++k)
                bins[k*60+j].push_back({p,a,b,1./det});
    }
    Clearance r;
    for(auto& c:bags){
        V p=c.p;
        if(p.y*hand<.29||p.z<.87)continue;
        double inner=100.;
        for(auto& t:bins[60*z(p.z)+x(p.x)]){
            V d=p-t.p;
            double u=(d.x*t.b.z-d.z*t.b.x)*t.det;
            if(u<0.||u>1.)continue;
            double v=(t.a.x*d.z-t.a.z*d.x)*t.det;
            if(v<0.||u+v>1.)continue;
            inner=min(inner,hand*(t.p.y+u*t.a.y+v*t.b.y));
        }
        if(inner>2.)continue;
        double gap=inner-hand*p.y;
        ++r.rays;
        r.overlap+=gap<0.;
        if(gap<r.margin){r.at=p;r.margin=gap;}
    }
    return r;
}
struct Result{
    bool finite=true;
    int total=0,hidden=0,stretched=0;
    double depth=0,span=0,width=0,maximum=0;
    uint32_t worst=0;
};
Result inspect(const SkinSurvey& s,bool front,std::ostream& log,const Car& car){
    Result r;
    PlateFrame mount(car,front);
    int dir=front?1:-1;
    struct Tri{V p,a,b;double det;int id;};
    std::vector<Tri> faces;
    std::map<float,std::map<float,V>> plate;
    for(size_t i=0;i<s.faces.size();i+=3){
        auto a=s.faces[i],b=s.faces[i+1],c=s.faces[i+2];
        auto& m=s.samples[a];auto& n=s.samples[b];auto& o=s.samples[c];
        if(carrier(m.code)!=carrier(n.code)||carrier(n.code)!=carrier(o.code)){
            if(r.finite)std::cerr<<"triangle bridges separate parts on group "<<group(m)<<" at "<<m.at.x<<","<<m.at.y<<","<<m.at.z<<"\n";
            r.finite=false;
        }
        V p=moved(m),u=moved(n)-p,v=moved(o)-p;
        if(min({m.cut,n.cut,o.cut})< -1.54)continue;
        V e=V(n.at)-V(m.at),f=V(o.at)-V(m.at);
        double stretch=max({norm(u)-norm(e),norm(v)-norm(f),norm(v-u)-norm(f-e)});
        if(stretch>r.maximum){r.maximum=stretch;r.worst=a;}
        if(stretch>.13)r.stretched++;
        if(!mount.same(m.code)||group(m)==14||group(m)==15||group(m)==4||m.code>>24)continue;
        if(front?m.at.x<2.52:m.at.x>.02)continue;
        if(abs(m.at.y)>.67||m.at.z<.18||m.at.z>.96)continue;
        p=mount.local(p);u=mount.transform.r.inv(u);v=mount.transform.r.inv(v);
        double det=u.y*v.z-u.z*v.y;
        if(abs(det)>1.e-13)faces.push_back({p,u,v,1./det,group(m)});
    }
    for(auto& m:s.samples){
        r.finite&=(norm2(m.shift)<1.e5&&norm2(m.normal)<2.&&std::isfinite(m.cut));
        if(group(m)==14||group(m)==15)r.finite&=carrier(m.code)==(group(m)==14?Panel::Nose:Panel::Deck);
        if(group(m)==4)r.finite&=carrier(m.code)==(m.at.y>0.?Panel::LeftFront:Panel::RightFront);
        if(kind(m)!=Plate||group(m)!=(front?14:15))continue;
        V p=mount.local(moved(m));int culprit=-1;
        double blocking=-10.;
        plate[m.at.z][m.at.y]=p;
        for(auto& t:faces){
            V d=p-t.p;
            double u=(d.y*t.b.z-d.z*t.b.y)*t.det;
            if(u<0.||u>1.)continue;
            double v=(t.a.y*d.z-t.a.z*d.y)*t.det;
            if(v<0.||v+u>1.)continue;
            double ahead=dir*(u*t.a.x+v*t.b.x-d.x);
            if(ahead>blocking){blocking=ahead;culprit=t.id;}
        }
        log<<m.at.y<<','<<m.at.z<<','<<p.x<<','<<p.y<<','<<p.z<<','<<blocking<<','<<culprit<<'\n';
        r.hidden+=blocking>.0005;
        r.total++;
        r.depth=max(r.depth,blocking);
    }
    for(auto& [z,row]:plate){
        double width=0;
        V last=row.begin()->second;
        for(auto& [y,p]:row){width+=norm(p-last);last=p;}
        r.width+=width/double(plate.size());
        r.span+=norm(last-row.begin()->second)/double(plate.size());
    }
    return r;
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/skin";
        fs::create_directories(dir);
        Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
        auto game=std::make_unique<Game>();auto& g=*game;g.restart(Mode::Free,Location::Pole);
        Frame frame;frame.hud=false;frame.garage=true;
        std::ofstream out(dir/"report.md");
        out<<"# Metal surface survey\n\nAt 512 ms each test reads positions and normals back from the Metal deformation passes. The width is the mean arc length of the plate rows. The chord shortens as the sheet bends. Each plate sample is ray tested against nearby exterior triangles along the body axis. The final columns track edge length increase on surviving triangles of the bound vehicle meshes.\n\n"
           <<"|Case|Plate width mm|Endpoint chord mm|Obscured samples|Most overlap mm|Worst new edge extension mm|Faces over 130 mm|\n|---|---:|---:|---:|---:|---:|---:|\n";
        bool pass=true;
        size_t tested=0;
        double error=0.;
        auto cloth=[&]{
            const auto& rig=restraints();
            auto replay=drape(g.car.state);
            auto vertices=render.fabric();
            size_t index=0;
            for(int j=0;j<7;++j)if(replay.age[j].x>0.f){
                auto& group=rig.pieces[j];
                for(size_t k=0;k<group.vertices;++k){
                    auto& pin=rig.pins[group.vertex+k];
                    V expected=pin.at(replay);
                    auto& read=vertices.at(index++);
                    double gap=norm(V(read.p)-expected);
                    pass&=gap<.00002&&abs(norm2(read.n)-1.)<.003;
                    error=max(error,gap);++tested;
                }
            }
            pass&=index==vertices.size();
            return vertices;
        };
        for(auto& test:std::array<Launch,10>{Launch{ImpactCase::Side,32},Launch{ImpactCase::HeadOn,50},Launch{ImpactCase::Wall,50},
                 Launch{ImpactCase::Corner,50},Launch{ImpactCase::Rear,50},Launch{ImpactCase::MPDB,50},Launch{ImpactCase::AE,60},
                 Launch{ImpactCase::HeadOn,72},Launch{ImpactCase::Wall,88},Launch{ImpactCase::Corner,50,.6}}){
            test.position(g.car);
            for(int i=0;i<256;++i)g.car.step(Launch::neutral);
            std::string name=std::to_string(int(test.kind))+"-"+std::to_string(int(test.kmh))+(test.offset?"-edge":"");
            frame.now=g.car.state.clock;
            render.capture(g,frame,464,262);
            auto mesh=render.surface();
            cloth();
            std::ofstream csv(dir/(name+".csv"));
            csv<<"s,z,x_now,y_now,z_now,distance_to_cover,cover_group\n";
            auto r=inspect(mesh,test.kind!=ImpactCase::Rear,csv,g.car);
            pass&=r.finite&&r.total==510&&!r.hidden&&abs(r.width-.518)<.0015&&!r.stretched;
            auto& m=mesh.samples[r.worst];
            std::cerr<<name<<" width "<<r.width<<" hidden "<<r.hidden<<"/"<<r.total<<" depth "<<r.depth<<" extension "
                     <<r.maximum<<" count "<<r.stretched<<" at "<<m.at.x<<' '<<m.at.y<<' '<<m.at.z<<" g"<<group(m)<<" k"<<kind(m)<<"\n";
            out<<'|'<<test.title()<<' '<<test.kmh<<(test.offset?" glancing":"")<<'|'<<std::fixed<<std::setprecision(1)<<r.width*1000<<'|'<<r.span*1000
               <<'|'<<r.hidden<<'/'<<r.total<<'|'<<r.depth*1000<<'|'<<r.maximum*1000<<'|'<<r.stretched<<"|\n";
        }
        out<<"\nLimits are 518 ± 1.5 mm developed length, no sample more than 0.5 mm behind its cover, finite skin data and no visible triangle edge extended by more than 130 mm. This spot check can miss intersections between samples or at other times.\n\n";
        out<<"## Curtain clearance\n\nSideways rays from the moving fabric to deformed side glazing on both sides. The smallest signed clearance must be positive. Time runs from launch.\n\n|Case|Time ms|Hits|Through window|Minimum gap mm|\n|---|---:|---:|---:|---:|\n";
        for(auto test:{Launch{ImpactCase::Side,32},Launch{ImpactCase::Passenger,32},Launch{ImpactCase::AE,60}}){
            test.position(g.car);
            int tick=0;
            for(int ms:{98,102,106,120,138,154,184,222,308,498}){
                while(tick<ms){g.car.step(Launch::neutral);tick+=2;}
                frame.now=g.car.state.clock;
                render.capture(g,frame,464,262);
                auto mesh=render.surface();
                auto bags=cloth();
                for(int hand:{1,-1}){
                    auto result=curtain(mesh,bags,hand);
                    out<<'|'<<test.title()<<(hand==1?" L":" R")<<'|'<<ms<<'|'<<result.rays<<'|'<<result.overlap<<'|'<<result.margin*1000<<"|\n";
                    if(result.overlap||result.rays<200){
                        auto p=result.at;
                        std::cerr<<test.title()<<" at "<<ms<<" ms  "<<result.rays<<" rays, overlap "<<result.overlap<<" gap "<<result.margin<<" at "<<p.x<<" "<<p.y<<" "<<p.z<<"\n";
                        pass=false;
                    }
                }
            }
        }
        out<<"\nCompared "<<tested<<" live fabric vertices from Metal against the CPU pattern equations. Maximum deviation "<<std::setprecision(5)<<1.e3*error<<" mm with a 0.02 mm limit.\n";
        pass&=tested>1000000;
        out<<"\n"<<(pass?"PASS":"FAIL")<<"\n";
        return pass?0:1;
    }
}
