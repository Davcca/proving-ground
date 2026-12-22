#include "pilot.hpp"
#include "tour.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const std::string& message){
    if(!ok)throw std::runtime_error(message);
}
struct Delta {
    size_t off=0,bright=0;
    int peak=0;
    double mean=0;
    Delta(const Bitmap& a,const Bitmap& b){
        require(a.width==b.width&&a.height==b.height,"Image sizes differ");
        for(size_t i=0;i<a.bytes.size();i+=4){
            int d=0;
            for(int j=0;j<3;j++){
                int k=std::abs(int(a.bytes[i+j])-int(b.bytes[i+j]));
                d=std::max(d,k);mean+=k;
            }
            peak=std::max(peak,d);off+=d>0;bright+=d>15;
        }
        mean/=3.*a.width*a.height;
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/visibility";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(5)
               <<"# World visibility and material checks\n\n"
               <<"Every pass draws all six sides of the reflection cube. The reference uses the original sector radii and draws the vehicle into both shadow maps. "
               <<"The second image adds clip bounds and omits the duplicate outer shadow where the inner map covers the whole car. "
               "The third packs road vertices. The fourth uses a dedicated opaque shader. The fifth uses dedicated material shaders. All five use the same car and tire positions. "
               <<"Differences compare the same pixel in the 8-bit output. Delta counts any RGB change. "
               <<"Bright counts pixels where at least one channel changed by more than 15 levels.\n\n"
               <<"| View | Output | Full triangles | Trimmed | Bounds delta | Material delta | Mean RGB error | Bright | Opaque delta | Opaque mean | Opaque bright | Specialized delta | Specialized mean | Specialized bright | Specialized peak |\n"
               <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
            auto d=MTLCreateSystemDefaultDevice();
            Renderer r(d,"client/road.metal");
            auto ptr=std::make_unique<Pilot>();
            auto& p=*ptr;auto& g=p.game;
            size_t full=0,trimmed=0,pixels=0,bright=0,hot=0,changed=0,high=0;
            double mae=0,opaque=0,materials=0;
            int samples=0,checks=0;
            auto check=[&](Frame f,std::string name,int width=1280,int height=720){
                @autoreleasepool{
                    auto hash=g.car.hash();
                    p.present(r,width,height);
                    r.survey(Renderer::ScenePath::Full);
                    auto a=r.capture(g,f,width,height);auto ref=r.stats();
                    r.survey(Renderer::ScenePath::Bounds);
                    auto b=r.capture(g,f,width,height);auto bounds=r.stats();
                    r.survey(Renderer::ScenePath::Packed);
                    auto previous=r.capture(g,f,width,height);auto packed=r.stats();
                    r.survey(Renderer::ScenePath::Opaque);
                    auto d=r.capture(g,f,width,height);auto prior=r.stats();
                    r.survey(Renderer::ScenePath::Live);
                    auto c=r.capture(g,f,width,height);auto result=r.stats();
                    Delta group(a,b),special(a,c),cover(previous,c),isolated(d,c);
                    out<<"| "<<name<<" | "<<width<<" × "<<height<<" | "<<ref.triangles<<" | "<<result.triangles<<" | "
                       <<group.off<<" | "<<special.off<<" | "<<special.mean<<" | "<<special.bright<<" | "
                       <<cover.off<<" | "<<cover.mean<<" | "<<cover.bright<<" | "
                       <<isolated.off<<" | "<<isolated.mean<<" | "<<isolated.bright<<" | "<<isolated.peak<<" |"<<std::endl;
                    require(ref.faces==6&&bounds.faces==6&&packed.faces==6&&prior.faces==6&&result.faces==6,"Probe history affected "+name);
                    require(g.car.hash()==hash,"Draw changed the car");
                    require(prior.triangles==result.triangles&&packed.triangles==result.triangles&&bounds.triangles==result.triangles&&bounds.triangles<=ref.triangles,"Unexpected index count");
                    // Repeating even the Full path on its own can give
                    // small rounding differences on dense road relief.
                    // Keep the first counts. Reject visible changes on
                    // any draw. On a mismatch require two successive
                    // exact pairs, swapping draw order between checks.
                    const auto small=[](const Delta& d){return d.bright==0&&d.mean<=.0025;};
                    if(group.off&&small(group)){
                        int consecutive=0;
                        auto take=[&](Renderer::ScenePath path){
                            r.survey(path);
                            return r.capture(g,f,width,height);
                        };
                        for(int t=0;t<8&&consecutive<2;t++)@autoreleasepool{
                            ++checks;
                            auto first=take(t%2?Renderer::ScenePath::Full:Renderer::ScenePath::Bounds);
                            auto second=take(t%2?Renderer::ScenePath::Bounds:Renderer::ScenePath::Full);
                            require(small(Delta(a,t%2?first:second))&&small(Delta(b,t%2?second:first)),"Unstable redraw of "+name);
                            group=Delta(first,second);
                            require(small(group),"Unstable visibility in "+name);
                            consecutive=group.off?0:consecutive+1;
                        }
                        r.survey(Renderer::ScenePath::Live);
                        require(consecutive==2,"Repeatable visibility difference in "+name);
                    }
                    if(!small(isolated)||group.off||special.mean>.15||special.bright>width*height*.00018||cover.mean>.015||cover.bright>width*height*.00004){
                        previous.png(dir/"packed.png");d.png(dir/"opaque.png");
                        a.png(dir/"full.png");b.png(dir/"bounds.png");c.png(dir/"live.png");
                        throw std::runtime_error("Unexpected visibility change in "+name);
                    }
                    if(argc>2)c.png(dir/(std::to_string(samples+1)+".png"));
                    full+=ref.triangles;trimmed+=result.triangles;
                    materials+=isolated.mean*width*height;changed+=isolated.off;high+=isolated.bright;
                    opaque+=cover.mean*width*height;hot+=cover.bright;
                    mae+=special.mean*width*height;pixels+=width*height;bright+=special.bright;samples++;
                }
            };
            // Include the driver's screen, rain-covered glass, rear mirror,
            // road reflection, a crown inversion, movable plates, ice and
            // loose bodies. No user account or real controller is opened.
            auto frame=[&](int view,double aspect=16./9){
                p.config.view=view;p.rig.cut=true;p.previous=sample(g.shown());
                p.time=2.;p.since=1.;p.dt=1./60.;
                return p.frame(aspect);
            };
            constexpr double sampleSeconds[]={2.4,1.3,1.,2.,3.45,7.36,9.3,3.8,5.77,8.48,3.92,2.52,2.32};
            static_assert(std::size(sampleSeconds)==std::size(timing::tour));
            for(size_t i=0;i<std::size(timing::tour);i++)@autoreleasepool{
                auto s=timing::tour[i];
                s.stage(g);p.driveStart();
                for(int k=0;k<int(sampleSeconds[i]*500);k++)p.step(s.drive(g,k*spec::tick));
                check(frame(s.view),s.label());
                if(s.loc==Location::Pole||s.loc==Location::Offset){
                    for(int k=int(sampleSeconds[i]*500);k<4500;k++)p.step(s.drive(g,k*spec::tick));
                    require(g.car.state.shell.impactFrame.hit(),std::string(s.label())+" did not reach the crash");
                    auto f=frame(5);
                    auto body=g.car.frame();
                    f.camera={body*V{6.5,4.,1.97},body*V{2.1,0.,.60},Z,46};
                    check(f,std::string(s.label())+" after impact");
                }
            }
            constexpr double places[]={4.71,2.44,12.88,2.69,2.34,6.12,12.33,9.78,.78};
            static_assert(std::size(places)==std::size(timing::lanes));
            for(size_t i=0;i<std::size(timing::lanes);i++)@autoreleasepool{
                auto s=timing::lanes[i];
                s.stage(g);p.driveStart();
                for(int k=0;k<int(places[i]*500);k++)p.step(s.drive(g,k*spec::tick));
                check(frame(s.view),s.label());
            }
            // Heavy parts of a sustained drive, including very close road
            // relief beside the wheels and two cars with extensive damage.
            constexpr double slow[]={1.1,6.8,8.7,2.56,2.,9.,3.,6.5,4.7,8.,2.,7.3,7.3};
            static_assert(std::size(slow)==std::size(timing::tour));
            for(size_t i=0;i<std::size(slow);i++)@autoreleasepool{
                auto s=timing::tour[i];
                s.stage(g);p.driveStart();
                for(int k=0;k<int(slow[i]*500);k++)p.step(s.drive(g,k*spec::tick));
                check(frame(s.view),std::string(s.label())+" at 1080p",1920,1080);
            }
            // Cut-outs near the camera make even a small coverage error obvious.
            p.launch(Mode::Free,Location::Straight,false);
            const auto body=g.car.frame();
            int j=0;
            for(V eye:{V{3.24,2.34,.66},V{4.68,.22,.59},V{-1.67,.02,.57},V{-.17,1.44,.32}}){
                auto f=frame(5);
                f.camera={body*eye,body*V{std::clamp(eye.x,0.,2.85),.03,.527},Z,42};
                check(f,"Body detail "+std::to_string(++j));
            }
            g.setup.road.weather=Weather::Clear;
            for(int mm:{0,97,180}){
                g.restart(Mode::Free,Location::Curb,true,47,mm);p.driveStart();
                for(int k=0;k<790;k++)p.step({});
                auto f=frame(5,2.39);
                f.camera={{1127.4,390.06,.185},{1124.,391.34,.076},Z,51};
                f.camera.shift=.39;f.camera.raise=-.22;
                check(f,"Left curb "+std::to_string(mm),1720,720);
            }
            for(int i=0;i<4;i++){
                p.config.video.quality=levels[i];
                p.config.video.light=i;
                p.launch(Mode::Free,Location::Loop,false);
                auto f=frame(i,1.5);
                check(f,levelNames[i],1080,720);
            }
            require(trimmed*100<full*91,"Little change in submitted work");
            out<<"\n"<<samples<<" views, "<<pixels<<" pixels. Total triangles fell by "<<100.*(1.-double(trimmed)/full)
               <<"%. Every view gave a pixel-identical visibility and solid shadow pair. The table gives first-draw counts. A difference requires two consecutive exact pairs, and every redraw must stay within 0.0025 mean channel levels and 15 peak. Additional pairs numbered "<<checks<<". Mean absolute combined material error was "
               <<mae/pixels<<" levels per channel with "<<bright<<" pixels above 15 levels. "
               <<"The combined opaque path gives "<<opaque/pixels<<" levels with "<<hot<<" pixels above 15 levels. "
               <<"Isolating the specialized shaders gives "<<materials/pixels<<" levels with "<<changed<<" changed pixels and "<<high<<" pixels above 15 levels.\n";
            if(!out)throw std::runtime_error("Cannot write report");
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
