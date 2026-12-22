#include "pilot.hpp"
#include "valley.hpp"
#include "weather.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"results/canopy";
            fs::create_directories(dir);
            int w=argc>2?atoi(argv[2]):1152,h=w*9/16;
            auto driver=std::make_unique<Pilot>();
            auto& p=*driver;
            auto& g=p.game;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(3);
            out<<"# Reflections around trees\n\nEvery image forces a refresh of the six paint reflection faces. "
               <<"The readback checks every red, green and blue sample at the highest resolution before the display tone curve. "
               <<"Non-finite values, negative radiance or values above 1,024 fail the test. Rendering must preserve the state of the car.\n\n"
               <<"| View | Weather | Light | Preset | Face width | Samples | Peak | Invalid |\n"
               <<"|---|---|---|---|---:|---:|---:|---:|\n";
            auto& route=alpine::pass();
            size_t readings=0,images=0;
            auto shot=[&](std::string name,Weather weather,int light,int level,V at,double yaw,const Camera* camera=nullptr){
                @autoreleasepool{
                    p.enter(Screen::Drive);
                    p.config.view=0;p.config.video.quality=levels[level];p.config.video.light=light;
                    g.setup.road.weather=weather;
                    g.restart(Mode::Free,Location::NorthPass);
                    g.car.place(at.flat(),yaw,0.);
                    auto hash=g.car.hash();
                    p.hideHUD=true;p.noticeLeft=0;p.resetFrame();
                    auto frame=p.frame(double(w)/h);p.present(renderer,w,h);
                    if(camera)frame.camera=*camera;
                    renderer.survey(Renderer::ScenePath::Live);
                    auto bm=renderer.capture(g,frame,w,h);
                    auto cost=renderer.stats();
                    auto range=renderer.sampleReflections();
                    bm.png(dir/(name+".png"));
                    require(cost.faces==6&&cost.reflection==p.config.video.envSize(),"Missing reflection faces");
                    require(g.car.hash()==hash,"Geometry changed the simulation");
                    require(range.readings==size_t(18)*cost.reflection*cost.reflection,"Missing samples");
                    out<<"| "<<name<<" | "<<pg::weather::name(weather)<<" | "<<lightNames[light]<<" | "<<levelNames[level]
                       <<" | "<<cost.reflection<<" | "<<range.readings<<" | "<<range.peak<<" | "<<range.invalid<<" |\n";
                    ++images;readings+=range.readings;
                    require(range.invalid==0&&range.peak>.011f,"Unexpected radiance in the paint");
                    if(name=="grove"){
                        renderer.survey(Renderer::ScenePath::Live);
                        auto again=renderer.capture(g,frame,w,h);
                        auto second=renderer.sampleReflections();
                        if(again.bytes!=bm.bytes||second.invalid||range.peak!=second.peak){
                            again.png(dir/"twice.png");
                            int biggest=0,changed=0,total=0;
                            Bitmap diff(w,h);
                            for(int i=0;i<w*h;++i){
                                int maxDelta=0;
                                for(int j=0;j<3;++j)maxDelta=max(maxDelta,abs(int(bm.bytes[i*4+j])-int(again.bytes[i*4+j])));
                                if(maxDelta)++changed;
                                total+=maxDelta;biggest=max(biggest,maxDelta);
                                for(int j=0;j<3;++j)diff.bytes[i*4+j]=min(maxDelta*16,255);
                                diff.bytes[i*4+3]=255;
                            }
                            diff.png(dir/"changed.png");
                            std::cerr<<"Paused frame: "<<changed<<" pixels, max "<<biggest<<", sum "<<total<<" HDR "<<range.peak<<" "<<second.peak<<" "<<second.invalid<<" invalid\n";
                        }
                        require(again.bytes==bm.bytes&&second.invalid==0&&range.peak==second.peak,"Paused frame changed");
                    }
                }
            };
            const pg::Tree* pine=nullptr;
            const pg::Tree* oak=nullptr;
            for(auto& tree:site().trees){
                if(tree.p.y<1200.||tree.p.y>1800.||tree.height<9.5||route.locate(tree.p).gap>27.)continue;
                if(tree.variety==0&&!pine)pine=&tree;
                if(tree.variety==6&&!oak)oak=&tree;
            }
            require(pine&&oak,"Missing tree targets");
            for(int i=0;i<4;i++){
                V a=pine->p;
                Camera c;c.view=5;
                c.position=a+X*14.4+Z*2.7;
                c.target=a+Z*5.7;
                shot("spruce-"+std::to_string(i),Weather::Clear,0,i,a+X*3.,pg::pi*.5,&c);
            }
            Camera detail;detail.view=5;
            detail.position=pine->p+X*.85+Z*1.52;
            detail.target=pine->p+Z*1.52;
            shot("wood",Weather::Clear,0,2,pine->p+X*3.,pg::pi*.5,&detail);
            detail.position=pine->p+X*4.+Z*5.2;detail.target=pine->p+Z*4.;
            shot("needles",Weather::Clear,0,2,pine->p+X*3.,pg::pi*.5,&detail);
            detail.position=pine->p+X*15.3+Z*2.7;detail.target=pine->p+Z*5.8;
            shot("winter",Weather::Snow,2,2,pine->p+X*3.,pg::pi*.5,&detail);
            detail.position=oak->p+X*18.+Z*3.1;detail.target=oak->p+Z*6.4;
            shot("broadleaf",Weather::Clear,1,2,oak->p+X*3.,pg::pi*.5,&detail);
            for(int k=0;k<5;++k){
                auto q=route.at(k==0?304.:611.+k*271.);
                shot(k==0?"grove":("sky-"+std::to_string(k)),Weather(k),k%4,2,q.at,angle(q.dir));
            }
            for(int i=0;i<6;++i){
                auto q=route.at(190.+i*8.6);
                shot("transition-"+std::to_string(i),Weather::Clear,0,2,q.at,angle(q.dir));
            }
            out<<"\n"<<readings<<" channel readings in "<<images<<" views at "<<w<<" × "<<h
               <<". A second full refresh of the paused grove produced identical pixels and the same peak radiance.\n";
            out.close();require(bool(out),"No tree render report");
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
