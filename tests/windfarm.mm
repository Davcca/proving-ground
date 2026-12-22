#include "pilot.hpp"
#include "valley.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Difference {
    size_t altered=0,all=0;
    int peak=0;
    Difference(const Bitmap& a,const Bitmap& b){
        require(a.width==b.width&&a.height==b.height,"Image sizes");
        for(size_t i=0;i<a.width*a.height;i++){
            int change=0;
            for(int j=0;j<3;j++)
                change=max(change,abs(int(a.bytes[4*i+j])-int(b.bytes[4*i+j])));
            peak=max(peak,change);all++;
            altered+=change>18;
        }
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"results/windfarm";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(4);
            int w=argc>2?atoi(argv[2]):1152,h=w*9/16;
            auto pilot=std::make_unique<Pilot>();
            auto& p=*pilot;auto& g=p.game;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto& m=site();auto& t=m.turbines.at(8);
            V q=t.base;
            auto reset=[&](V wind,Fixture survey){
                p.enter(Screen::Drive);
                p.config.video.quality=levels[2];p.config.video.light=0;
                g.setup.road.wind=wind;
                g.restart(Mode::Free,Location::NorthPass);
                g.car.spec.road.layout=survey;
                V from=(q-Y*(t.radius()+9.4)).flat();
                g.car.place(from,.5*pg::pi,14.);
                g.run.begin(g.car);
                p.hideHUD=true;p.noticeLeft=0;p.resetFrame();
            };
            auto drive=[&](int count){
                for(int i=0;i<count;i++)g.run.record(g.car,{0.,0.,0.,0.,1,Controls::Coast});
                p.resetFrame();
            };
            size_t readings=0;
            auto shot=[&](const std::string& tag,V eye,V target,double fov=43.){
                @autoreleasepool{
                    auto hash=g.car.hash();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    f.camera.position=eye;f.camera.view=5;
                    f.camera.target=target;f.camera.fov=fov;
                    renderer.survey(Renderer::ScenePath::Live);
                    auto snap=renderer.capture(g,f,w,h);
                    auto range=renderer.sampleReflections();
                    require(g.car.hash()==hash,"Draw changed vehicle");
                    require(renderer.stats().faces==6&&!range.invalid&&range.peak>0.,"Bad reflection");
                    readings+=range.readings;
                    if(!tag.empty())snap.png(dir/(tag+".png"));
                    return snap;
                }
            };
            reset({},Fixture::Site);
            auto top=t.top();
            auto head=farm::motion(t,{},0.);
            V perch=top+head.head.r.a*147.;
            auto begin=shot("still",perch,top);
            auto paused=shot("",perch,top);
            drive(240);
            auto spin=shot("turned",perch,top);
            g.run.seek(g.car,0);p.resetFrame();
            auto back=shot("return",perch,top);
            Difference still(begin,paused),move(begin,spin),rewind(begin,back);
            out<<"# Wind farm\n\nThe camera faces the rotor. Counts refer to pixels differing by more than 18 channel levels from the first draw.\n\n"
               <<"| View | Changed pixels | Largest difference |\n|---|---:|---:|\n"
               <<"| No simulation step | "<<still.altered<<" | "<<still.peak<<" |\n"
               <<"| After 240 ticks | "<<move.altered<<" | "<<move.peak<<" |\n"
               <<"| Seek to first frame | "<<rewind.altered<<" | "<<rewind.peak<<" |\n";
            out.flush();
            require(still.altered==0&&rewind.altered==0&&move.altered>move.all/250,"Unexpected rotor motion");
            auto base=[&](std::string suffix){
                V eye=q+V{10.5,-4.2};
                eye.z=m.height(eye.x,eye.y)+1.62;
                shot("base-"+suffix,eye,q+V{0.,-4.1,.07},41.);
            };
            for(int k:{0,1}){
                reset({},k?Fixture::Site:Fixture::RidgeSite);
                drive(238);base(k?"approach":"prior");
                drive(65);base(k?"impact":"under");
            }
            reset({},Fixture::Site);
            V eye=q-Y*130.+Z*16.;
            shot("tower",eye,q+Z*(t.height*.70),62.);
            p.config.video.light=1;
            shot("amber",q+V{17.,-21.,6.},q+Z*11.,53.);
            size_t shifted=0;
            for(int k:{-1,1}){
                reset(Y*(14.*k),Fixture::Site);
                auto snap=shot(k<0?"south":"north",perch,top);
                auto turn=Difference(begin,snap);
                shifted+=turn.altered;
                require(turn.altered>turn.all/250,"Wind direction missing");
            }
            out<<"\nChanged pixels in the two crosswinds combined, "<<shifted<<". "
               <<readings<<" valid reflection channel readings. All renders left the car unchanged.\n\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
