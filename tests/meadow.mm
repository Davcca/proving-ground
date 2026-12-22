#include "pilot.hpp"
#include "tour.hpp"
#include "meadow.hpp"
#include "valley.hpp"
#include "arch.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void plots(std::ofstream& out){
    meadow::Field field;field.seed();
    size_t index=0,under=0,over=0;
    double maxError=0.;
    const auto& s=site();
    for(auto& patch:field.patches){
        require(patch.first==index&&patch.count&&patch.first+patch.count<=field.roots.size(),"Grass cell range");
        for(size_t j=patch.first;j<patch.first+patch.count;j++){
            auto& plant=field.roots[j];
            V base=plant.at;
            auto shift=base-patch.center;
            require(norm(shift)<patch.radius&&abs(shift.x)<patch.extent.x&&abs(shift.y)<patch.extent.y&&
                    abs(shift.z)<patch.extent.z,"Grass cell bounds");
            require(s.surface(base.x,base.y)==Surface::Grass&&!arch::paved(base),"Grass on a test lane");
            maxError=max(maxError,abs(s.height(base.x,base.y)-base.z));
            require(abs(sq(double(plant.cosine))+sq(double(plant.sine))-1.)<2.e-6&&
                    sq(plant.dx)+sq(plant.dy)<1.13,"Invalid blade frame");
            if(base.y>1200.)++over;else ++under;
        }
        index+=patch.count;
    }
    out<<"# Road banks and grass\n\nThe survey placed "<<under<<" plants on the proving ground and "<<over
       <<" on the pass in "<<field.patches.size()<<" draw regions. Every plant starts in grass. "
       <<"Maximum height difference after rounding to the GPU coordinates was "<<maxError*1000.<<" mm.\n\n";
    out.flush();
    require(index==field.roots.size()&&under>150000&&over>11500&&maxError<.00005,"Field inventory or ground height");
    meadow::Tuft plant;
    require(plant.counts[2]==plant.mesh.indices.size()&&plant.counts[0]<plant.counts[1]&&
            plant.counts[1]<plant.counts[2],"Blade topology");
    for(unsigned tier=0;tier<3;tier++){
        for(unsigned j=tier?plant.counts[tier-1]:0;j<plant.counts[tier];j++){
            auto index=plant.mesh.indices[j];
            require(index<plant.mesh.vertices.size(),"Invalid blade");
            auto v=plant.mesh.vertices[index];
            require(v.u==meadow::limits[tier]&&v.v>=0.&&v.v<=1.&&v.kind==float(GrassTip),"Unexpected blade tier");
        }
    }
    auto tile=meadow::weave();
    require(tile.size()==meadow::size*meadow::size*4&&tile==meadow::weave(),"Non-repeatable grass texture");
    double mean=0.,rms=0.,edge=0.,inside=0.;
    constexpr int n=meadow::size;
    for(int k=0;k<n*n;k++){
        double t=tile[4*k+2]/255.;
        mean+=t;rms+=sq(t);
        auto jump=[&](int i){return abs(t-tile[i*4+2]/255.);};
        if(k%n)inside+=jump(k-1);else edge+=jump(k+n-1);
        if(k>=n)inside+=jump(k-n);else edge+=jump(k+n*(n-1));
    }
    mean/=n*n;rms=sqrt(rms/(n*n)-mean*mean);
    edge/=(2*n);inside/=(2*n*(n-1));
    out<<"Triangles per plant, far to near, "<<plant.counts[0]/3<<", "<<plant.counts[1]/3<<", "<<plant.counts[2]/3
       <<". The "<<n<<" × "<<n<<" ground tile reproduced byte for byte. Mean "<<mean<<", standard deviation "<<rms
       <<", adjacent difference "<<inside<<" within the tile and "<<edge<<" at its edges.\n\n";
    out.flush();
    require(mean>.3&&mean<.7&&rms>.095&&abs(edge-inside)<.015,"Ground tile coverage or seam");
}
// Sweep the camera by 1/12 of a pixel per frame. A hard material
// choice at a joint used to switch a quarter of the resolved colour
// at once. Check the join along the lane and the split down its middle.
void sweep(Renderer& r,Pilot& p,std::ostream& out){
    constexpr int n=321;
    auto& g=p.game;
    timing::lanes[6].stage(g);p.driveStart();
    p.config.video.quality=levels[2];p.hideHUD=true;p.noticeLeft=0;
    p.resetFrame();
    auto hash=g.car.hash();
    auto f=p.frame(1.);p.present(r,n,n);
    f.camera.view=5;f.camera.fov=27.;f.camera.up=Y;
    constexpr double h=4.;
    double pixel=2.*std::tan(f.camera.fov*.5*pg::deg)*h/n;
    out<<"\n## Winter Ridge joints\n\n33 overhead views 1/12 pixel apart per seam. "
       <<"Each reading averages the green channel of 49 pixels parallel to the joint. "
       <<"One pixel covers "<<1000.*pixel<<" mm of road.\n\n"
       <<"| Crossing | Low | High | Largest step | Step / range |\n|---|---:|---:|---:|---:|\n";
    for(int dir=0;dir<2;dir++){
        V at=dir?V{352.,390.}:V{360.,391.279};
        double low=255.,high=0.,previous=0.,largest=0.;
        for(int i=-16;i<=16;i++)@autoreleasepool{
            f.camera.target=at+(dir?Y:X)*(pixel*i/12.);
            f.camera.position=f.camera.target+Z*h;
            auto snap=r.capture(g,f,n,n);
            require(snap.width==n&&snap.height==n,"Unexpected sweep dimensions");
            double value=0.;
            for(int offset=-24;offset<=24;offset++){
                int x=n/2+(dir?offset:0),y=n/2+(dir?0:offset);
                value+=snap.bytes[4*(y*n+x)+1]/49.;
            }
            if(i!=-16)largest=max(largest,abs(value-previous));
            low=min(low,value);high=max(high,value);
            previous=value;
        }
        out<<"| "<<(dir?"Ice to gravel":"Gravel to snow")<<" | "<<low<<" | "<<high
           <<" | "<<largest<<" | "<<largest/max(1.,high-low)<<" |\n";
        out.flush();
        require(high-low>15.&&largest<.23*(high-low),"Material change jumps at a bay edge");
    }
    require(g.car.hash()==hash,"Joint sweep changed vehicle");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"results/meadow";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(4);
            plots(out);
            int w=argc>2?atoi(argv[2]):1152,h=w*9/16;
            auto driver=std::make_unique<Pilot>();
            auto& p=*driver;
            auto& g=p.game;
            Renderer renderer(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto& survey=site();
            auto& route=alpine::pass();
            size_t reads=0;
            out<<"| View | Preset | Draws | Triangles | Brightest reflection |\n|---|---|---:|---:|---:|\n";
            auto shot=[&](std::string title,V at,double yaw,int level,int light,Weather sky,
                          double rise,double step,double turn,double wind=0.){
                @autoreleasepool{
                    p.enter(Screen::Drive);
                    p.config.view=0;p.config.video.quality=levels[level];p.config.video.light=light;
                    g.setup.road.weather=sky;
                    g.restart(Mode::Free,Location::NorthPass);
                    g.car.spec.road.wind={.92*wind,-.39*wind,0.};
                    g.car.place(at.flat(),yaw,0.);
                    auto hash=g.car.hash();
                    p.hideHUD=true;p.noticeLeft=0;p.resetFrame();
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    if(rise>0.){
                        V focus=g.car.frame().p;
                        V eye=focus.flat()+heading(yaw+turn)*step;
                        eye.z=survey.height(eye.x,eye.y)+rise;
                        f.camera.position=eye;f.camera.view=5;
                        f.camera.target=focus+Z*.46;
                        f.camera.fov=49.;
                    }
                    renderer.survey(Renderer::ScenePath::Live);
                    auto bm=renderer.capture(g,f,w,h);
                    auto cost=renderer.stats();
                    auto range=renderer.sampleReflections();
                    bm.png(dir/(title+".png"));
                    require(cost.faces==6&&range.readings==size_t(18)*cost.reflection*cost.reflection,"Missing reflection");
                    require(hash==g.car.hash(),"Rendering changed vehicle");
                    out<<"| "<<title<<" | "<<levelNames[level]<<" | "<<cost.draws<<" | "<<cost.triangles<<" | "<<range.peak<<" |\n";
                    out.flush();
                    require(!range.invalid&&range.peak>0.,"Reflection range");
                    reads+=range.readings;
                }
            };
            V spot{525.,730.};
            require(survey.surface(spot.x,spot.y)==Surface::Grass,"No grass by handling circle");
            for(int i=0;i<4;i++)shot("cover-"+std::to_string(i),spot,.7,i,0,Weather::Clear,.41,4.7,1.34);
            shot("gold",spot,.7,2,1,Weather::Clear,.19,4.8,1.18,7.);
            shot("fresh",spot,.7,2,0,Weather::Clear,1.75,4.7,1.34);
            shot("gust",spot,.7,2,0,Weather::Clear,1.75,4.7,1.34,13.);
            shot("rain",spot,.7,2,2,Weather::Rain,.49,3.8,1.17,6.);
            shot("frost",spot,.7,2,2,Weather::Frost,.52,5.1,1.34);
            shot("blue",spot,.7,2,3,Weather::Clear,.47,5.5,.57);
            for(double s:{278.,1134.,2740.,5069.}){
                auto pt=route.at(s);
                shot("road-"+std::to_string(int(s)),pt.at,angle(pt.dir),2,0,Weather::Clear,.0,0.,0.);
                shot("bank-"+std::to_string(int(s)),pt.at,angle(pt.dir),2,1,Weather::Clear,.61,8.5,1.57,5.);
            }
            out<<"\n"<<reads<<" valid RGB readings before the tone curve. Rendering each view left the vehicle unchanged.\n";
            auto demo=std::make_unique<Pilot>();
            sweep(renderer,*demo,out);
            out<<"\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
