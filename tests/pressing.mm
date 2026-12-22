#include "renderer.hpp"
#include "clearance.hpp"
#include "launch.hpp"
#include "skin.hpp"
#include <fstream>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
struct Sweep {
    double eyeError=0.;
    uint64_t checked=0;
    int frames=0,paint=0,lining=0,badge=0,tub=0,small=0,bay=0;
    int worst=0,when=0;
    bool ok=true;
    void read(const SkinSurvey& mesh,int ms,const std::array<GasSpring,2>& springs){
        auto at=[&](uint32_t i){
            const auto& p=mesh.samples[i];
            return V(p.at)+(ms?V(p.shift):V{});
        };
        for(auto& spring:springs){
            for(uint32_t pin:{spring.upper,spring.lower}){
                double gap=2.;
                for(uint32_t i=spring.first;i<spring.first+spring.count;i++){
                    if(norm2(V(mesh.samples[i].at)-mesh.samples[pin].at)<1.e-12)
                        gap=min(gap,norm(at(i)-at(pin)));
                }
                eyeError=max(eyeError,gap);
            }
        }
        auto tri=[&](const uint32_t* f){
            return clearance::Triangle{at(f[0]),at(f[1]),at(f[2])};
        };
        clearance::Surface outer;
        for(size_t j=0;j<mesh.faces.size();j+=3){
            auto* p=&mesh.faces[j];
            if((mesh.samples[*p].code&0xff00ff)==(1u|(Body<<16)))
                outer.triangles.push_back(tri(p));
        }
        ++frames;
        paint=int(outer.triangles.size());
        if(paint<10000){ok=false;return;}
        outer.build();
        // Clip the search when the boxes cannot touch. Test all three
        // edges of each triangle against the other in both directions.
        // Count touched faces, not hit pairs or projected pixels.
        int crossed=0;
        for(size_t j=0;j<mesh.faces.size();j+=3){
            auto* f=&mesh.faces[j];
            const auto& p=mesh.samples[*f];
            auto group=p.code&255,kind=(p.code>>16)&255;
            if(!((group==1&&kind!=Body)||group==12||group>=18))continue;
            if(ms&&p.cut< -1.55)continue;
            auto face=tri(f);
            if(norm2(cross(face.b-face.a,face.c-face.a))<1.e-23)continue;
            clearance::Closest hit;hit.squared=1.e-18;
            outer.test(hit,face);++checked;
            if(hit.squared>=1.e-19)continue;
            ++crossed;
            if(group==12)++tub;
            else if(group!=1)++bay;
            else if(kind==Interior)++lining;
            else if(kind==Chrome)++badge;
            else ++small;
        }
        if(crossed>worst){worst=crossed;when=ms;}
    }
    bool clear()const{return ok&&frames>0&&checked>50000&&worst==0&&eyeError<.0005;}
    void report(std::ostream& out,const std::string& name){
        out<<'|'<<name<<'|'<<frames<<'|'<<paint<<'|'<<checked<<'|'<<lining<<'|'<<badge<<'|'<<small
           <<'|'<<tub<<'|'<<bay<<'|'<<when<<'|'<<eyeError*1.e3<<"|\n"<<std::flush;
        if(!clear())std::cerr<<name<<", maximum "<<worst<<" crossing faces at "<<when<<" ms\n";
    }
};
bool supports(std::array<GasSpring,2>& springs){
    Bodywork car=makeCar("assets");
    auto rig=skinRig(car);
    springs=rig.springs;
    std::vector<uint8_t> support(rig.bindings.size());
    for(const auto& hem:rig.hems){
        if(hem.target>=support.size()||support[hem.target]++)return false;
        auto& b=rig.bindings[hem.target];
        if((b.code&255)!=1||((b.code>>16)&255)==Body)return false;
        for(uint32_t src:{hem.a,hem.b,hem.c}){
            if(src>=support.size()||(rig.bindings[src].code&0xff00ff)!=(1u|(Body<<16)))return false;
        }
        V w=hem.weights;
        if(min({w.x,w.y,w.z})<0||abs(w.x+w.y+w.z-1)>.00001||abs(norm(hem.normal)-1.)>.00001)return false;
    }
    for(size_t k=0;k<rig.bindings.size();++k){
        auto code=rig.bindings[k].code;
        if((code&255)==1&&((code>>16)&255)!=Body&&!support[k])return false;
    }
    return rig.hems.size()>15000;
}
}
int main(int argc,char** argv){
    @autoreleasepool {
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/pressing";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        std::array<GasSpring,2> springs;
        bool pass=supports(springs);
        out<<"# Outer hood clearance\n\n"
           <<(pass?"PASS":"FAIL")<<" on unique material coordinates and orientation of the attachment frames.\n\n"
           <<"Each face is tested against the triangles of the painted outer sheet in three dimensions. "
             "Entries after the face count give intersecting faces, summed across the sampled frames. "
             "A zero means no crossings in this sample. Released faces and loose effects are excluded. "
             "Times use the launch clock. The camera and the hidden obstacle have no effect on the checks.\n\n"
             "The last column reports the largest gap between a spring eye and the ball stud it rides on.\n\n"
             "|Test|Frames|Paint faces|Faces checked|Pressing|Emblem|Hood hardware|Tub|Bay|Worst ms|Eye mm|\n"
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
        auto game=std::make_unique<Game>();
        game->restart(Mode::Free,Location::Pole);
        Frame frame;frame.hud=false;frame.garage=true;
        using K=ImpactCase;
        std::array<Launch,10> jobs={Launch{K::HeadOn,50},Launch{K::HeadOn,72},Launch{K::HeadOn,68,-.55},
            Launch{K::HeadOn,68,.55},Launch{K::Wall,50},Launch{K::Wall,90},Launch{K::Corner,50},
            Launch{K::MPDB,50},Launch::measured(Study::PassengerOffset),Launch::measured(Study::DriverOffset)};
        bool rest=true;size_t total=0;int frames=0;
        for(auto& launch:jobs){
            Sweep run;
            auto& car=game->car;
            launch.position(car);
            int tick=0;
            for(int ms:{104,118,122,124,126,130,142,150,158,160,174,190,206,214,220,246,270,500})@autoreleasepool{
                while(tick<ms){car.step(Launch::neutral);tick+=2;}
                if(!car.state.shell.impactFrame.hit())continue;
                frame.now=car.state.clock;
                render.capture(*game,frame,400,226);
                auto surface=render.surface();
                if(rest){
                    Sweep initial;initial.read(surface,0,springs);
                    initial.report(out,"Closed");
                    pass&=initial.clear();rest=false;
                }
                run.read(surface,ms,springs);
            }
            std::string name=std::string(launch.title())+" "+std::to_string(int(launch.kmh+.5))+" km/h";
            if(launch.offset)name+=" "+std::to_string(int(std::round(launch.offset*1000.)))+" mm";
            run.report(out,name);
            total+=run.checked;frames+=run.frames;
            pass&=run.clear()&&run.frames>=12;
        }
        out<<"\n"<<total<<" checks across "<<frames<<" deformed poses.\n\n"<<(pass?"PASS":"FAIL")<<"\n";
        return pass&&out?0:1;
    }
}
