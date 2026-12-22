#import "boot_screen.hpp"
#include "pilot.hpp"
#include "tour.hpp"
#include <future>
#include <iostream>
#include <fstream>
#include <set>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/launch";
            fs::create_directories(dir);
            std::ofstream out(dir/"report.md");
            out<<"# Native loading view\n\n";
            auto view=[[PGLaunchView alloc] initWithFrame:NSMakeRect(0,0,1600,900)];
            auto draw=[&](int w,int h,const char* title,ScenePrep::Step step){
                @autoreleasepool{
                    view.frame=NSMakeRect(0,0,w,h);
                    view.step=step;
                    require(view.isFlipped&&view.isOpaque,"Loading view must cover the drawable");
                    require(![view hitTest:NSMakePoint(10,10)],"Mouse events leaked into the loading view");
                    auto before=view.paints;
                    Bitmap image(w,h);
                    [view layoutSubtreeIfNeeded];
                    NSView* art=view.subviews.firstObject;
                    require(art.layer.contents&&art.frame.size.width>0,"Missing car layer");
                    CGImageRef plate=(__bridge CGImageRef)art.layer.contents;
                    require(CGImageGetWidth(plate)==2180&&CGImageGetHeight(plate)==1340,"Unexpected car texture");
                    image.draw([&]{
                        [view drawRect:view.bounds];
                        // Reproduce the compositor transform in an offscreen context.
                        auto cg=NSGraphicsContext.currentContext.CGContext;
                        CGContextSaveGState(cg);
                        CGContextTranslateCTM(cg,NSMinX(art.frame),NSMaxY(art.frame));
                        CGContextScaleCTM(cg,1,-1);
                        CGContextSetInterpolationQuality(cg,kCGInterpolationHigh);
                        CGContextDrawImage(cg,CGRectMake(0,0,NSWidth(art.frame),NSHeight(art.frame)),plate);
                        CGContextRestoreGState(cg);
                    });
                    require(view.paints==before+1&&view.firstPaint>0.,"Missing launch paint");
                    require([view.accessibilityLabel containsString:[NSString stringWithUTF8String:launchLabel(step)]],
                            "The accessible label did not change");
                    int orange=0,light=0,drawing=0;
                    for(int i=0;i<w*h;++i){
                        auto b=image.bytes.data()+i*4;
                        require(b[3]==255,"Transparent launch background");
                        if(b[2]>204&&b[1]<155)++orange;
                        if(i%w<w*.4&&b[2]>220)++light;
                        if(i%w>=w*.4&&b[1]>106)++drawing;
                    }
                    require(orange>w*h*.0005&&light>w*h*.008&&drawing>w*h*.01,"Missing title, frame or stage bar");
                    out<<"- "<<w<<" × "<<h<<" · "<<launchLabel(step)<<" · "<<drawing<<" illustration pixels\n";
                    image.png(dir/(std::string(title)+".png"));
                }
            };
            draw(1600,900,"launch",ScenePrep::Car);
            draw(960,535,"small",ScenePrep::Metal);
            draw(1736,690,"wide",ScenePrep::Passes);
            draw(1024,1200,"tall",ScenePrep::Ready);
            ScenePrep state;
            std::set<std::string> seen;
            for(int i=0;i<ScenePrep::Count;++i){
                auto step=ScenePrep::Step(i);
                state.begin(step);
                require(state.stage==step&&state.stamps[i]>0.,"Lost stage progress");
                require(seen.insert(launchLabel(step)).second,"Repeated stage text");
            }
            state.cancelled.store(true);
            bool stopped=false;
            try{state.begin(ScenePrep::Metal);}catch(const std::runtime_error&){stopped=true;}
            require(stopped&&state.stage==ScenePrep::Ready,"A cancelled worker advanced");
            auto device=MTLCreateSystemDefaultDevice();
            fs::path file="client/road.metal";
            auto images=[](Renderer& renderer,bool warm){
                std::vector<Bitmap> pixels;
                auto draw=[&](Pilot& p,int w,int h){
                    if(warm){
                        ui::PaintList ink;
                        auto sheet=std::async(std::launch::async,[&ink]{
                            @autoreleasepool{return ink.rasterize(Pilot::mapSheet);}
                        });
                        ink.upload(renderer,sheet.get());
                        p.overlay=std::move(ink);
                    }
                    auto f=p.frame(double(w)/h);p.present(renderer,w,h);
                    pixels.emplace_back(renderer.capture(p.game,f,w,h));
                };
                draw(*std::make_unique<Pilot>(),1280,720);
                // The independent synchronous reference should agree across
                // lighting modes, MSAA levels, precipitation and broken panels.
                int level=0;
                for(auto [scene,ticks]:{std::pair{1,730},{2,1120},{5,1910},{12,1140}})@autoreleasepool{
                    auto p=std::make_unique<Pilot>();
                    const auto& shot=timing::tour[scene];
                    shot.stage(p->game);
                    p->driveStart();
                    p->config.video.quality=levels[level];
                    p->config.video.light=level++;
                    p->config.view=shot.view;
                    for(int i=0;i<ticks;++i){
                        p->raw=shot.drive(p->game,i*spec::tick);
                        p->step(p->raw);
                    }
                    p->time=p->driveTime=p->since=ticks*spec::tick;
                    p->rig.cut=true;
                    draw(*p,960,540);
                }
                return pixels;
            };
            auto test=std::make_unique<ScenePrep>();
            auto make=[&](const fs::path& shader){
                return std::async(std::launch::async,[&,shader]{
                    @autoreleasepool{
                        require(![NSThread isMainThread],"Renderer built on the window thread");
                        return std::make_unique<Renderer>(device,shader,test.get());
                    }
                }).get();
            };
            for(auto name:{"missing.metal","missing.metallib"}){
                bool caught=false;
                try{(void)make(dir/name);}catch(const std::runtime_error&){caught=true;}
                require(caught,"A missing shader was accepted");
            }
            // A legal library with incomplete stages must propagate worker
            // errors across the dispatch boundary and allow a fresh start.
            auto temp=dir/NSUUID.UUID.UUIDString.UTF8String;
            require(fs::create_directory(temp),"Could not isolate launch fixture");
            auto bad=temp/"incomplete.metal",mesh=temp/"Highland.pgmesh";
            {std::ofstream shader(bad);shader<<"#include <metal_stdlib>\nkernel void idle(){}\n";}
            fs::copy_file("assets/Highland.pgmesh",mesh);
            bool error=false;
            try{(void)make(bad);}catch(const std::runtime_error& e){
                error=std::string_view(e.what()).starts_with("Missing ");
            }
            fs::remove(mesh);
            fs::remove(bad);
            fs::remove(temp);
            require(error&&test->stage==ScenePrep::Passes,"Did not propagate a missing pipeline stage");
#ifdef PG_TEST_LIBRARY
            fs::path prepared=PG_TEST_LIBRARY;
#else
            fs::path prepared=file;
#endif
            test=std::make_unique<ScenePrep>();
            auto background=make(prepared);
            require(test->stage==ScenePrep::Passes,"Lighting is incomplete");
            test.reset();
            auto pixels=images(*background,true);
            background.reset();
            Renderer reference(device,file);
            auto compare=images(reference,false);
            require(pixels.size()==5&&compare.size()==pixels.size(),"Missing launch scenes");
            for(size_t n=0;n<pixels.size();++n){
                auto& a=pixels[n].bytes;
                auto& b=compare[n].bytes;
                size_t different=0;
                int peak=0;
                require(a.size()==b.size()&&!a.empty(),"Unexpected frame size");
                for(size_t i=0;i<a.size();++i){
                    different+=a[i]!=b[i];
                    peak=std::max(peak,std::abs(int(a[i])-int(b[i])));
                }
                out<<"\nScene "<<n<<" · changed bytes "<<different<<" of "<<a.size()<<" · peak "<<peak<<" levels.\n";
                // Runtime and offline Metal compilers can round isolated
                // floating-point samples differently. Keep the title exact.
                require(n?(different*1000<a.size()&&peak<=16):different==0,
                        "Concurrent preparation changed the picture");
            }
            out<<"\nPASS\n";
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}
