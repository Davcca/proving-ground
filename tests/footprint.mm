#include "pilot.hpp"
#include "tour.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// Sample the shipping function in a test-only Metal kernel. The second row
// turns both surface and tire upside down. The third places the wheel on its side.
void profile(id<MTLDevice> device,std::ostream& out){
    NSError* error=nil;
    auto source=[NSString stringWithContentsOfFile:@"client/road.metal" encoding:NSUTF8StringEncoding error:&error];
    require(source!=nil,"Missing road shader");
    auto test=[source stringByAppendingString:
        @"\nkernel void contactTest(device float4 *result [[buffer(0)]],uint i [[thread_position_in_grid]]){"
         "float3 z=float3(0,0,1),y=float3(0,1,0);float r=.33435,w=.1175,h=float(i)*.001;"
         "float3 v=z*(h+r);"
         "result[i]=float4(tireCover(v,z,r,y,w),tireCover(-v,-z,r,y,w),"
         "tireCover(z*(w+h),z,r,z,w),tireCover(v,-z,r,y,w));}\n"];
    auto lib=[device newLibraryWithSource:test options:nil error:&error];
    if(!lib)throw std::runtime_error(error.localizedDescription.UTF8String);
    auto kernel=[device newComputePipelineStateWithFunction:[lib newFunctionWithName:@"contactTest"] error:&error];
    if(!kernel)throw std::runtime_error(error.localizedDescription.UTF8String);
    constexpr int n=1024;
    auto values=[device newBufferWithLength:n*sizeof(F4) options:MTLResourceStorageModeShared];
    auto queue=[device newCommandQueue];auto cmd=[queue commandBuffer];
    auto e=[cmd computeCommandEncoder];[e setComputePipelineState:kernel];
    [e setBuffer:values offset:0 atIndex:0];
    [e dispatchThreads:MTLSizeMake(n,1,1) threadsPerThreadgroup:MTLSizeMake(64,1,1)];
    [e endEncoding];[cmd commit];[cmd waitUntilCompleted];
    require(!cmd.error,"Failed to read tire occlusion");
    const auto* v=static_cast<const F4*>(values.contents);
    for(int k=0;k<n;k++){
        require(v[k].x>=0.&&v[k].x<1.&&abs(v[k].x-v[k].y)<1.e-5,"Inverted profile");
        require(v[k].w==0.,"Shading through the back of a surface");
        if(k)require(v[k].x<=v[k-1].x+.00001,"Non-monotone tire cover");
    }
    require(v[0].x>.8&&v[100].x<.18&&v[500].x<.01&&v[700].x==0.,"Height response");
    require(v[0].z>.30&&v[500].z<.01,"Tire on its side");
    out<<"# Contact shadows\n\n"
        "The Metal check samples the actual tire shading function every millimetre. "
        "These values are fractions of indirect light occluded by an isolated tire. "
        "They do not change the tire force or the measured load.\n\n"
        "| Gap mm | Upright | Inverted | Wheel on side | Behind surface |\n"
        "|---:|---:|---:|---:|---:|\n";
    for(int i:{0,25,50,100,200,300,500,700})
        out<<"| "<<i<<" | "<<v[i].x<<" | "<<v[i].y<<" | "<<v[i].z<<" | "<<v[i].w<<" |\n";
}
struct Score {
    double sum=0;
    int peak=0,pixels=0;
    Score(const Bitmap& ref,const Bitmap& shot,int firstRow){
        for(size_t k=4*size_t(ref.width)*firstRow;k<ref.bytes.size();k+=4){
            int d=0;
            for(int j=0;j<3;j++)d+=int(ref.bytes[k+j])-int(shot.bytes[k+j]);
            sum+=max(0,d)/3.;
            peak=std::max(peak,d/3);
            pixels+=d>=9;
        }
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        [NSApplication sharedApplication];
        try{
            fs::path dir=argc>1?argv[1]:"runs/footprint";fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<std::fixed<<std::setprecision(5);
            auto device=MTLCreateSystemDefaultDevice();
            profile(device,out);
            Renderer r(device,"client/road.metal");
            auto ptr=std::make_unique<Pilot>();
            auto& p=*ptr;auto& g=p.game;
            p.config.video.light=2;
            p.config.video.bloom=0;
            p.config.video.sharpness=0;
            out<<"\n## Paired 1280 × 720 renders\n\n"
                "Only the new indirect shadow is switched off in the reference image. "
                "The direct lighting, camera, car and terrain are identical. The reflection cube is refreshed for both images. "
                "Counted pixels darkened by at least three levels on average over RGB. "
                "The last group uses a detached wheel placed 12 m ahead of the car on a flat road. For that group the score covers the pavement from row 535 down, avoiding changes in wheel reflections.\n\n"
                "| Scene | Darker pixels | Peak RGB change | Sum of darkening |\n"
                "|---|---:|---:|---:|\n";
            int firstRow=0;
            auto shoot=[&](std::string name,Camera camera,bool hide=false){
                @autoreleasepool{
                    auto hash=g.car.hash();
                    p.config.view=5;p.rig.cut=true;p.previous=sample(g.car);p.dt=1./60.;
                    auto f=p.frame(16./9.);
                    f.camera=camera;f.camera.view=5;f.hud=false;f.hideCar=hide;
                    f.mirror=false;f.spot.reset();f.interpolated=p.previous;
                    r.survey(Renderer::ScenePath::NoContact);
                    auto before=r.capture(g,f,1280,720);
                    r.survey(Renderer::ScenePath::Live);
                    auto image=r.capture(g,f,1280,720);
                    require(g.car.hash()==hash,"Rendering affected the car");
                    Score score(before,image,firstRow);
                    out<<"| "<<name<<" | "<<score.pixels<<" | "<<score.peak<<" | "<<score.sum<<" |"<<std::endl;
                    if(argc>2){before.png(dir/(name+"-ref.png"));image.png(dir/(name+".png"));}
                    return score;
                }
            };
            auto car=[&](std::string name){
                auto body=g.car.frame();
                return shoot(name,{body*V{3.21,3.54,.487},body*V{2.262,.12,.43},body.r.c,36});
            };
            p.launch(Mode::Free,Location::Straight,false);
            auto onRoad=car("Asphalt");
            require(onRoad.pixels>1024,"Missing near field shading");
            for(int index:{5,6,9,8}){
                const auto& scene=timing::tour[index];
                scene.stage(g);p.driveStart();
                int k=0;
                for(;k<6000;k++){
                    p.step(scene.drive(g,k*spec::tick));
                    if(index==8?g.car.frame().r.c.z<-.96:k>=(index==9?3960:3250))break;
                }
                require(k!=6000,"No inverted run");
                auto result=car(scene.label());
                require(result.pixels>100,"Missing contact on a raised course");
            }
            p.launch(Mode::Free,Location::Straight,false);
            releaseWheel(g.car,0);
            auto& w=g.car.state.wheels[0];
            auto ground=g.car.frame()*V{12.,0.,0.};
            ground.z=elevation(g.car.spec.road,ground);
            w.freeAxis=Y;w.freeFront=X;w.freeVel={};w.tumble={};w.omega=0.;
            Camera aimed{ground+V{1.15,1.98,.52},ground+Z*.30,Z,32};
            w.freePos=ground+Z*spec::radius;
            firstRow=535;
            auto seated=shoot("Contact",aimed);
            w.freePos.z+=.15;
            auto light=shoot("Lift",aimed);
            w.freePos.z+=.76;
            auto clear=shoot("Air",aimed);
            require(seated.pixels>1500&&seated.peak>12&&light.peak*3<seated.peak&&light.pixels<seated.pixels/3&&clear.peak<2,"Detached wheel height");
            w.freePos=ground+Z*(spec::section*.5);w.freeAxis=Z;
            auto side=shoot("Sidewall",aimed);
            require(side.pixels>500,"Wheel resting on its side");
            auto empty=shoot("Hidden",aimed,true);
            require(empty.peak==0,"Invisible car cast a shadow");
            if(!out)throw std::runtime_error("Cannot write report");
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
