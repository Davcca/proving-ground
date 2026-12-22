#include "pilot.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace pg;
using namespace pg::art;
struct NightScene{const char* name;Location site;double start;Weather sky;int preset,camera;bool high;};
using S=Location;
using W=Weather;
constexpr NightScene list[]={
    {"Pines",S::NorthPass,305.,W::Clear,0,0,false},
    {"Storm",S::NorthPass,670.,W::Downpour,0,1,false},
    {"Winter",S::NorthPass,5132.,W::Snow,0,0,false},
    {"Morning",S::Timber,140.,W::Frost,0,0,false},
    {"Clear",S::NorthPass,305.,W::Clear,4,0,false},
    {"Full",S::NorthPass,305.,W::Clear,4,0,true},
    {"Dusk",S::NorthPass,670.,W::Downpour,3,1,true},
    {"Snow",S::NorthPass,5132.,W::Snow,4,0,true},
    {"Wet",S::Timber,140.,W::Rain,4,0,false},
    {"Trail",S::Timber,140.,W::Frost,4,0,false},
    {"Frost",S::Timber,140.,W::Frost,4,0,true},
    {"Seat",S::Timber,140.,W::Frost,4,1,true},
    {"Masts",S::Split,229.,W::Rain,4,0,true},
    {"Plates",S::Straight,313.,W::Frost,4,0,true},
    {"View",S::Timber,5180.,W::Frost,4,0,true},
    {"Crest",S::Timber,5180.,W::Snow,4,1,true},
};
namespace {
using Path=Renderer::ScenePath;
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void place(Pilot& p,const NightScene& shot,int level){
    auto& g=p.game;
    g.setup.road.weather=shot.sky;g.restart(Mode::Free,shot.site);
    auto put=[&](auto& road){
        auto q=road.at(shot.start);
        g.car.placeOnRoad(q.at.flat(),angle(q.dir),11.);
    };
    if(shot.site==S::NorthPass)put(alpine::pass());
    else if(shot.site==S::Timber)put(timber::road());
    else g.car.place({shot.start,g.car.frame().p.y},0.,11.);
    g.car.state.lighting.beam=shot.high?Lighting::High:Lighting::Dipped;
    g.run.begin(g.car);
    p.driveStart();p.config.video.quality=levels[level];p.config.video.light=shot.preset;
    p.gamepad=true;p.config.view=shot.camera;p.rig.cut=true;
}
void advance(Pilot& p,int i,int& k){
    p.time=(i+1)/60.;p.dt=1./60;p.since+=p.dt;p.driveTime+=p.dt;
    while(k<(i+1)*500/60){p.game.tick({0.,.078});++k;}
    p.accumulator=((i+1)*500%60)/60.*spec::tick;
}
}
int main(int argc,char** argv)try{
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/leaf-depth";fs::create_directories(dir);
        bool timing=argc>2&&(std::string_view(argv[2])=="--direct"||std::string_view(argv[2])=="--live");
        bool direct=timing&&std::string_view(argv[2])=="--direct";
        int width=timing?1920:argc>2?clamp(atoi(argv[2]),480,3840):1152,height=width*9/16;
        int n=argc>3?clamp(atoi(argv[3]),1,120):48,level=argc>4?clamp(atoi(argv[4]),0,3):2;
        auto device=MTLCreateSystemDefaultDevice();
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:width height:height mipmapped:NO];
        desc.storageMode=MTLStorageModePrivate;desc.usage=MTLTextureUsageRenderTarget;
        auto texture=[device newTextureWithDescriptor:desc];
        Renderer r(device,"client/road.metal");
        if(!timing){
            std::ofstream out(dir/"report.md");
            out<<"# Forest cover\n\nThe same crowns, trunks and changing wind pass through two Metal paths. The original draws and lights each visible cutout together. The live path first writes coverage into the depth buffer. Each picture includes all six paint reflections. Counts refer to pixels with any channel more than 3 or 32 levels apart out of 255.\n\n"
               <<"| View | Preset | MSAA | Pixels over 3 | Over 32 | Max | Average |\n"
               <<"|---|---|---:|---:|---:|---:|---:|\n";
            size_t pixels=0,large=0,severe=0,images=0;
            int worst=0;
            bool ok=true;
            for(int q=0;q<4;++q)for(auto& shot:list)if(q==2||shot.site==S::Timber)@autoreleasepool{
                auto p=std::make_unique<Pilot>();
                auto& g=p->game;
                place(*p,shot,q);
                int k=0;
                for(int i=0;i<14+5*q;++i)advance(*p,i,k);
                auto hash=g.car.hash();
                auto f=p->frame(double(width)/height);
                p->present(r,width,height);
                auto grab=[&](Path opt){
                    r.survey(opt);
                    auto image=r.capture(g,f,width,height);
                    require(r.stats().faces==6&&r.sampleReflections().invalid==0,"Invalid paint reflections");
                    require(g.car.hash()==hash,"Geometry changed the simulation");
                    return image;
                };
                auto base=grab(Path::DirectTrees);
                auto live=grab(Path::Live);
                require(base.bytes.size()==live.bytes.size(),"Readback size mismatch");
                int peak=0,n3=0,n32=0;
                double sum=0.;
                for(size_t i=0;i<base.bytes.size();i+=4){
                    int diff=0;
                    for(int j:{0,1,2})diff=std::max(diff,abs(int(base.bytes[i+j])-int(live.bytes[i+j])));
                    n3+=diff>3;n32+=diff>32;sum+=diff;peak=std::max(peak,diff);
                }
                std::string name=std::string(shot.name)+"-"+std::to_string(q);
                if(getenv("SHOT")||peak>32){
                    base.png(dir/(name+"-base.png"));
                    live.png(dir/(name+".png"));
                }
                size_t count=size_t(width)*height;
                double mean=sum/count;
                out<<"| "<<shot.name<<" | "<<levelNames[q]<<" | "<<r.stats().msaa<<" | "<<n3<<" | "<<n32<<" | "<<peak<<" | "<<std::fixed<<std::setprecision(6)<<mean<<" |\n"<<std::flush;
                pixels+=count;large+=n3;severe+=n32;worst=std::max(peak,worst);++images;
                ok&=mean<.012&&n3*10000.<count*3&&n32<=std::max(1,int(count/500000));
                if(shot.site==S::Timber&&shot.high){
                    auto again=grab(Path::Live);
                    require(live.bytes==again.bytes,"Paused leaves changed");
                }
            }
            out<<"\n"<<images<<" views, "<<pixels<<" compared pixels, "<<large<<" over 3, "<<severe<<" over 32. Worst channel difference "<<worst<<".\n\n"<<(ok?"PASS":"FAIL")<<"\n";
            return ok?0:1;
        }
        r.survey(direct?Path::DirectTrees:Path::Live);
        std::ofstream out(dir/"frames.csv");
        out<<"shot,frame,triangles,draws,faces,cpu,gpu\n";
        for(auto& shot:list)@autoreleasepool{
            auto p=std::make_unique<Pilot>();auto& g=p->game;
            place(*p,shot,level);
            int k=0;
            std::vector<double> vals;
            for(int i=0;i<12+n;i++)@autoreleasepool{
                advance(*p,i,k);
                auto f=p->frame(double(width)/height);
                p->present(r,width,height);
                r.render(g,f,texture,nil,true);
                auto stats=r.stats();
                out<<shot.name<<','<<i<<','<<stats.triangles<<','<<stats.draws<<','<<stats.faces<<','<<stats.frame<<','<<stats.gpu<<'\n';
                if(getenv("SHOT")&&i==11+n)r.capture(g,f,width,height).png(dir/(std::string(shot.name)+".png"));
                if(i>=12)vals.push_back(stats.gpu);
            }
            std::sort(vals.begin(),vals.end());
            std::cout<<shot.name<<' '<<vals[n/2]<<' '<<vals[95*n/100]<<' '<<g.car.hash()<<std::endl;
        }
    }
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
