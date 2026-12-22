#include "breakage.hpp"
#include <fstream>
#include <iostream>
using namespace pg;
using namespace pg::art;
namespace {
bool same(const Mesh& a,const Mesh& b){
    if(a.indices!=b.indices||a.vertices.size()!=b.vertices.size())return false;
    for(size_t i=0;i<a.vertices.size();i++){
        auto& m=a.vertices[i];auto& n=b.vertices[i];
        if(!(V(m.p)==V(n.p)&&V(m.n)==V(n.n)&&m.color==n.color&&m.kind==n.kind))return false;
    }
    return true;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/effects";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Component fragments\n\n|Preset|Sources|Triangles in flight|Repeat from seek|Settled on ground|\n|---|---:|---:|---|---|\n";
    Mesh m,n,f,g;
    auto lab=std::make_unique<ImpactLab>();
    auto& c=lab->view;
    auto draw=[&](Mesh& a,Mesh& b){a.clear();b.clear();fragments(c,a,b,c.frame()*V{4.11,4.95,2.1},0xbf1a23);};
    bool pass=true;
    for(auto which:{ImpactCase::Side,ImpactCase::HeadOn,ImpactCase::Wall,ImpactCase::Rear,ImpactCase::AE}){
        Launch task{which};
        task.kmh=task.reference();lab->prepare(task,{});
        draw(m,f);pass&=m.vertices.empty()&&f.vertices.empty();
        lab->seek(lab->end());auto& hit=c.state.shell.impactFrame;
        int count=0,lights=0;
        for(auto& e:hit.debris)if(e.type!=Fragment::None){
            count++;lights+=e.type==Fragment::Headlight;
            pass&=e.time>=hit.contactTime;
        }
        pass&=count>0&&(which!=ImpactCase::Side||lights==0)&&(which!=ImpactCase::Wall||lights==2);
        int tick=max(lab->clip.last,104);
        lab->seek(tick);draw(m,f);lab->seek(0);lab->seek(tick);draw(n,g);
        bool repeat=same(m,n)&&same(f,g)&&m.vertices.size()>20;
        lab->seek(lab->end());c.state.clock+=5.;draw(n,g);
        bool sane=!n.vertices.empty()&&g.vertices.empty();
        for(auto& p:n.vertices)if(!(norm2(V(p.p)-c.state.body.p)<sq(24.)&&p.p.z>=-.008&&p.p.z<.02)){
            sane=false;std::cerr<<task.title()<<" vertex at "<<p.p.x<<", "<<p.p.y<<", "<<p.p.z<<"\n";break;
        }
        out<<"|"<<task.title()<<"|"<<count<<"|"<<m.indices.size()/3<<"|"<<(repeat?"PASS":"FAIL")<<"|"<<(sane?"PASS":"FAIL")<<"|\n";
        pass&=repeat&&sane;
    }
    out<<"\nAll flake positions, normals, colors and mesh indices are compared after an intervening seek to the first pre-impact frame. Ground clearance is checked five seconds after the end of the clip. Sources describe secondary visual effects and carry no additional dynamic mass.\n\n"<<(pass?"PASS":"FAIL")<<"\n";
    return pass?0:1;
}
