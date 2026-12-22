#include "pilot.hpp"
#include "weather.hpp"
#include "arch.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

// Append a test-only entry point to the source actually shipped to Metal.
// Include the two paths of the first 140 m of the braking straight in
// addition to random points on the site.
void comparePavement(id<MTLDevice> device,std::ostream& out){
    NSError* error=nil;
    NSString* base=[NSString stringWithContentsOfFile:@"client/road.metal" encoding:NSUTF8StringEncoding error:&error];
    require(base!=nil,"Missing road shader");
    NSString* test=[base stringByAppendingString:
        @"\nkernel void checkFilm(device const float2 *p [[buffer(0)]],device float *depth [[buffer(1)]],"
         "uint i [[thread_position_in_grid]]){depth[i]=waterDepth(p[i]);}\n"
         "kernel void checkLand(device float *out [[buffer(0)]],uint i [[thread_position_in_grid]]){"
         "float y=(int(i%7)-3)*.0183333;float r=.33435-.12*y*y;"
         "float depth=.0001*(i/7);out[i]=wornRadius(r,y,depth)-wornRadius(r-.0071,y,depth);}\n"];
    auto library=[device newLibraryWithSource:test options:nil error:&error];
    if(!library)throw std::runtime_error(error.localizedDescription.UTF8String);
    auto kernel=[device newComputePipelineStateWithFunction:[library newFunctionWithName:@"checkFilm"] error:&error];
    if(!kernel)throw std::runtime_error(error.localizedDescription.UTF8String);
    constexpr int n=131072,track=32768;
    auto points=[device newBufferWithLength:sizeof(simd_float2)*n options:MTLResourceStorageModeShared];
    auto depth=[device newBufferWithLength:sizeof(float)*n options:MTLResourceStorageModeShared];
    auto p=static_cast<simd_float2*>(points.contents);
    auto d=static_cast<const float*>(depth.contents);
    uint32_t seed=80171;
    auto rand=[&](){seed=seed*1664525u+1013904223u;return float(seed>>8)/16777216.f;};
    for(int i=0;i<n;++i){
        if(i<track)p[i]={120.f+(i/2)*280.f/track,1060.f+((i&1)?-.792f:.792f)};
        else p[i]={2000.f*rand(),1200.f*rand()};
    }
    auto queue=[device newCommandQueue];
    auto cmd=[queue commandBuffer];
    auto e=[cmd computeCommandEncoder];
    [e setComputePipelineState:kernel];
    [e setBuffer:points offset:0 atIndex:0];[e setBuffer:depth offset:0 atIndex:1];
    [e dispatchThreads:MTLSizeMake(n,1,1) threadsPerThreadgroup:MTLSizeMake(128,1,1)];
    [e endEncoding];[cmd commit];[cmd waitUntilCompleted];
    require(cmd.status==MTLCommandBufferStatusCompleted,"GPU pavement test");
    double worst=0.,rms=0.;int choices=0,wet=0;
    for(int i=0;i<n;++i){
        double cpu=weather::depth({p[i].x,p[i].y});
        require(d[i]>=.84f&&d[i]<=7.01f,"Water shader bounds");
        double err=abs(cpu-d[i]);
        rms+=err*err;worst=max(worst,err);
        wet+=cpu>2.;choices+=(d[i]>2.)!=(cpu>2.);
    }
    out<<n<<" depths compared between the CPU tire model and Metal pavement, including "<<track
       <<" points on the two wheel tracks. RMS error "<<std::setprecision(7)<<sqrt(rms/n)
       <<" mm. Largest difference "<<worst<<" mm. "<<wet<<" points over 2 mm. "
       <<choices<<" classifications differ at this boundary.\n\n";
    out.flush();
    require(worst<.006&&choices<5&&wet>10000&&wet<100000,"CPU and GPU puddles disagree");
    kernel=[device newComputePipelineStateWithFunction:[library newFunctionWithName:@"checkLand"] error:&error];
    if(!kernel)throw std::runtime_error(error.localizedDescription.UTF8String);
    cmd=[queue commandBuffer];e=[cmd computeCommandEncoder];
    [e setComputePipelineState:kernel];[e setBuffer:depth offset:0 atIndex:0];
    [e dispatchThreads:MTLSizeMake(504,1,1) threadsPerThreadgroup:MTLSizeMake(64,1,1)];
    [e endEncoding];[cmd commit];[cmd waitUntilCompleted];
    require(cmd.status==MTLCommandBufferStatusCompleted,"GPU tread test");
    double radial=0.;
    for(int i=0;i<504;++i){
        require(std::isfinite(d[i]),"Invalid tread displacement");
        radial=max(radial,abs(double(d[i])*1000.-(i/7)*.1));
    }
    out<<"Checked the tread land and groove deformation at 72 depths from 0 to 7.1 mm, "
       <<"each at seven lateral positions. Largest error "<<radial<<" mm before tire deflection.\n\n";
    out.flush();
    require(radial<.0002,"Visible groove depth");
}
double difference(const Bitmap& a,const Bitmap& b){
    require(a.width==b.width&&a.height==b.height,"Image sizes");
    double error=0.;
    for(size_t i=0;i<a.bytes.size();++i)if(i%4!=3)error+=std::abs(int(a.bytes[i])-int(b.bytes[i]));
    return error/(a.width*a.height*3.);
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/storm";
            int width=argc>2?atoi(argv[2]):1440,height=argc>3?atoi(argv[3]):810;
            auto id=std::chrono::steady_clock::now().time_since_epoch().count();
            auto profile=dir/("test-"+std::to_string(id));fs::create_directories(profile);
            std::ofstream out(dir/"report.md");
            out<<"# Weather in the driving cameras\n\n";
            auto metal=MTLCreateSystemDefaultDevice();
            @autoreleasepool{comparePavement(metal,out);}
            Renderer render(metal,"client/road.metal");
            auto ptr=std::make_unique<Pilot>(profile);
            auto& p=*ptr;auto& g=p.game;
            p.gamepad=true;
            auto start=[&](Weather sky,Location where=Location::Straight,int kmh=100,int worn=0){
                p.config.view=0;p.config.video=Video{};
                p.diagnostics=0;p.hideHUD=true;p.monitor.reset();
                g.setup.road.weather=sky;g.setup.load.worn=worn;
                p.launch(Mode::Free,where,true);
                g.restart(Mode::Free,where,true,kmh);
                p.hideHUD=true;g.flags=Controls::Raw|Controls::Coast;
            };
            auto drive=[&](int n,double brake=0.,double gas=0.){
                Driver u{};u.analog=true;u.brake=brake;u.power=gas;
                for(int i=0;i<n;++i)g.tick(u);
            };
            auto frame=[&](int camera=0){
                p.config.view=camera;p.previous=sample(g.shown());p.rig.cut=true;
                return p.frame(double(width)/height);
            };
            int frames=0;
            auto shot=[&](const std::string& name,Frame f){
                @autoreleasepool{
                    auto hash=g.shown().hash();
                    auto n=g.run.size();
                    p.present(render,width,height);
                    auto image=render.capture(g,f,width,height);
                    require(g.shown().hash()==hash&&n==g.run.size(),"Graphics changed the simulation");
                    auto s=render.stats();
                    if(!name.empty()){
                        image.png(dir/(name+".png"));
                        out<<"| "<<name<<" | "<<weather::name(g.shown().spec.road.weather)<<" | "
                           <<g.shown().state.tick<<" | "<<f.camera.view<<" | "<<s.precipitation<<" | "
                           <<s.waterMirrors<<" | "<<s.faces<<" | "<<s.gpu<<" |\n";
                        out.flush();
                    }
                    ++frames;
                    return image;
                }
            };
            out<<"Each capture reads the solved car without advancing it. GPU timings are individual off-screen measurements on "
               <<metal.name.UTF8String<<" at "<<width<<" × "<<height<<". They include reflection refreshes. "
               <<"The precipitation count includes camera volumes before culling and the rear view where enabled.\n\n"
               <<"| View | Conditions | Tick | Camera | Particles | Water reflections | Cube faces | GPU ms |\n"
               <<"|---|---|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(3);
            // Change only the road at a single camera and pose to exercise
            // invalidation of the rolling reflection cache, including on pause.
            start(Weather::Clear);
            auto still=frame();
            auto dry=shot("dry",still);
            require(!render.stats().precipitation&&!render.stats().waterMirrors,"Clear pass");
            start(Weather::Rain);
            auto rain=shot("rain",still);
            require(render.stats().faces==6&&render.stats().waterMirrors==1,"Rain reflected frame");
            auto sparse=render.stats().precipitation;
            start(Weather::Downpour);
            auto wet=shot("storm",still);
            auto dense=render.stats().precipitation;
            require(sparse>0&&dense>sparse&&render.stats().faces==6,"Precipitation density");
            still.now+=20.;
            auto paused=shot("",still);
            double diff=difference(wet,paused);
            require(diff<.12,"Paused rain advanced on wall time");
            require(difference(dry,rain)>5.&&difference(dry,wet)>9.&&difference(rain,wet)>3.,"Weather separation");
            auto low=still;low.video.quality.reflections=1;low.video.quality.scenery=0;
            shot("low",low);
            require(render.stats().precipitation>0&&render.stats().precipitation<dense&&!render.stats().waterMirrors,"Low tier");
            auto studio=still;studio.garage=true;
            shot("",studio);
            require(!render.stats().precipitation&&!render.stats().waterMirrors,"No precipitation in the studio");
            auto cockpit=shot("park",frame(1));
            drive(114);
            auto first=shot("sweep",frame(1));
            auto glassHash=g.car.hash();
            drive(141);shot("top",frame(1));
            drive(132);shot("return",frame(1));
            drive(120);shot("cleared",frame(1));
            require(difference(cockpit,first)>.5,"Moving through rain");
            g.review(true);g.seek(114);
            require(g.shown().hash()==glassHash,"Seek did not restore the wiper frame");
            auto review=shot("rewound",frame(1));
            double rewind=difference(first,review);
            // Reprojection can change probe age or dashboard map pixels.
            // Check the whole view against the corresponding drive.
            require(rewind<2.,"Weather replay changed cabin view");
            g.review(false);
            start(Weather::Downpour,Location::Straight,100,55);
            drive(406);
            p.hideHUD=false;shot("grip",frame(0));
            p.tap(Key::Telemetry);
            require(p.diagnostics==4,"Wet telemetry shortcut did not select contact patches");
            shot("film",frame(0));
            p.hideHUD=true;shot("dash",frame(1));
            render.instruments().png(dir/"dash-screen.png");
            p.hideHUD=true;p.diagnostics=0;
            shot("spray",frame(0));
            auto wetSide=frame(3);
            auto body=g.car.frame();
            wetSide.camera={body*V{6.5,-4.5,1.14},body*V{1.35,0.,.31},Z,32};
            shot("pool",wetSide);
            auto close=wetSide;
            close.camera={body*V{4.83,1.7,1.55},body*V{2.1,0.,1.16},Z,25};
            shot("glass",close);
            drive(94);drive(180,1.);
            shot("brake",frame(0));
            shot("brake-cabin",frame(1));
            p.config.video.light=3;
            shot("night",frame(0));shot("night-cabin",frame(1));
            p.config.video.light=1;shot("evening",frame(0));
            start(Weather::Rain,Location::AllFour,136);drive(2710);
            shot("loop",frame(0));shot("loop-cabin",frame(1));
            start(Weather::Snow,Location::Garden,15);drive(780);
            shot("quarry",frame(0));shot("quarry-cabin",frame(1));
            start(Weather::Snow,Location::Loop,68);drive(455);
            shot("powder",frame(0));shot("powder-cabin",frame(1));
            p.config.video.light=3;shot("snow-night",frame(0));
            start(Weather::Frost,Location::Loop,68);drive(455);
            shot("fog",frame(0));
            require(!render.stats().precipitation,"Freezing fog drew precipitation");
            shot("fog-cabin",frame(1));
            p.config.video.light=1;shot("dawn",frame(0));
            auto wheel=[&](int worn,std::string name){
                start(Weather::Clear,Location::Straight,0,worn);
                auto f=frame(3);
                f.garage=true;f.lamps=false;f.mirror=false;
                f.xray=true;f.standWheel=0;f.standTire=true;
                auto car=g.car.frame();
                auto hub=car*hub0(0);
                f.camera={hub+car.r*V{.945,.349,.305},hub+Z*.034,Z,32};
                f.inspectionLight=.72;
                return shot(name,f);
            };
            auto fresh=wheel(0,"new");
            auto worn=wheel(55,"worn");
            require(difference(fresh,worn)>.11,"No visual change at the grooves");
            // Precipitation stays on intact portions of the actual pane
            // when the glass has fractured.
            start(Weather::Rain,Location::Pole,81);
            int after=0;
            for(int i=0;i<3300&&after<155;++i){
                drive(1);
                if(g.car.state.shell.impactFrame.hit())++after;
            }
            require(after==155,"Rain collision did not reach pole");
            shot("crash",frame(0));shot("crash-cabin",frame(1));
            out<<"\n"<<frames<<" views. Difference on pause "<<diff
               <<" of 255. Rewinding to the first sweep changed the average by "<<rewind
               <<" of 255. Both the car and the tape were unchanged by drawing.\n";
            std::cout<<frames<<" weather views\n";
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
