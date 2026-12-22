#include "renderer.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(std::move(what));}
struct Route {Location location;Surface type;const char* name;int ticks;double power;};
constexpr Route tests[]={
    {Location::SnowGrade,Surface::Snow,"snow",890,.47},{Location::Wet,Surface::Wet,"rain",1150,.34},
    {Location::ShaleGrade,Surface::Gravel,"gravel",950,.50},{Location::Ruts,Surface::Mud,"mud",2490,.58},
    {Location::IceGrade,Surface::Ice,"ice",720,.95},{Location::Ford,Surface::Water,"ford",4190,.42},
    {Location::Straight,Surface::Dry,"dry",910,0.}
};
uint64_t check(const Mesh& m){
    uint64_t hash=digest(m.indices.data(),m.indices.size()*sizeof(uint32_t));
    return digest(m.vertices.data(),m.vertices.size()*sizeof(Vertex),hash);
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/wake";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            std::unique_ptr<Renderer> renderer;
            if(argc>2)renderer=std::make_unique<Renderer>(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto game=std::make_unique<Game>(dir);auto& g=*game;
            out<<"# Contact effects\n\n"
                 "Primary material under the tires, number of contact samples, peak throw level and visible geometry at the end of the run. "
                 "The test scrubs back to the start, seeks to the end and reloads a saved drive. "
                 "It compares both meshes at the same camera pose and checks the physical state.\n\n"
                 "| Lane | Samples | Throw | Track triangles | Particle triangles |\n"
                 "|:--|--:|--:|--:|--:|\n";
            for(const auto& trial:tests){
                g.restart(Mode::Free,trial.location,true);
                if(trial.type==Surface::Ice)g.flags|=Controls::NoTC;else g.flags&=~Controls::NoTC;
                int water=0;
                for(int j=0;j<trial.ticks;++j){
                    g.tick({0.,trial.power});
                    if(trial.type==Surface::Water&&g.car.state.wheels[2].material==Surface::Water&&++water>133)break;
                }
                auto h=g.car.hash();
                if(trial.type==Surface::Water)require(g.car.state.wheels[2].material==Surface::Water,"inside the ford");
                auto stored=g.run.trails();
                double amount=0;
                int count=0;
                for(auto& q:stored)if(q.material==trial.type){++count;amount=max(amount,q.throwAmount);}
                Frame frame;frame.hud=false;frame.paint=0x9b1920;
                auto body=g.car.frame();
                frame.camera={body*V{-5.77,3.8,1.15},body*V{.68,0,.61},Z,42.};
                auto eye=frame.camera.position;
                Effects original;wheelWake(g,original,eye);
                out<<"| "<<trial.name<<" | "<<count<<" | "<<std::fixed<<std::setprecision(3)<<amount<<" | "
                   <<original.marks.indices.size()/3<<" | "<<original.particles.indices.size()/3<<" |\n";
                std::cout<<trial.name<<" "<<count<<" samples   "<<amount<<" throw   "<<original.particles.indices.size()/3<<" particles\n";
                if(trial.type!=Surface::Dry){
                    require(count>10&&amount>.05&&!original.particles.indices.empty(),"missing wheel throw");
                    if(trial.type==Surface::Snow||trial.type==Surface::Mud||trial.type==Surface::Gravel)
                        require(original.marks.vertices.size()>20,"missing tread");
                }else require(amount==0.&&original.particles.vertices.empty(),"dry coasting must stay clear");
                if(renderer){
                    @autoreleasepool{
                        renderer->capture(g,frame,1536,864).png(dir/(std::string(trial.name)+".png"));
                        frame.camera={body*V{-5.,0.,2.46},body*V{2.57,0.,.56},Z,53.};
                        renderer->capture(g,frame,1536,864).png(dir/(std::string(trial.name)+"-chase.png"));
                    }
                }
                auto same=[&]{
                    Effects next;wheelWake(g,next,eye);
                    require(check(original.marks)==check(next.marks)&&check(original.particles)==check(next.particles),"changed contact image");
                    require(g.shown().hash()==h,"changed physical state");
                };
                g.review(true);g.seek(0);
                Effects empty;wheelWake(g,empty,eye);
                require(empty.marks.vertices.empty()&&empty.particles.vertices.empty(),"future tracks leaked into earlier frames");
                g.seek(g.run.size());same();g.review(false);
                require(g.save()&&g.load()&&stored==g.run.trails(),"input logs regenerate all contacts");
                same();
                fs::remove(g.saveFile());
            }
            out<<"\nAll seven drives passed. Dry coasting produced no particles.\n";
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
