#include "pilot.hpp"
#include "gamepad.hpp"
#include "tour.hpp"
#include <iostream>
#include <fstream>
#include <chrono>
#include <thread>
#import <AVFoundation/AVFoundation.h>

using namespace pg;
using namespace pg::art;
using K=Key;
using B=PadKey;
using S=Screen;
namespace {
void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
int bounds(){
    int tested=0;
    for(int ratio=0;ratio<5;ratio++)for(int size:clip::sizes){
        photo::Setup s;s.ratio=ratio;
        auto [w,h]=s.size(size);
        require(w%2==0&&h%2==0&&max(w,h)==size&&abs(double(w)/h-s.aspect())<1.e-6,"Video aperture");
    }
    for(int length=0;length<int(std::size(clip::lengths));length++)
    for(int method=0;method<3;method++)for(int rate=0;rate<4;++rate){
        clip::Options mode{length,method,rate};
        for(int limit:{0,1,7,10,101,500,1749,8192,127597,450000}){
            for(int at=0;at<=limit;at+=max(1,limit/221)){
                auto span=mode.plan(at,limit);
                require(span.frames>0&&span.first>=0&&span.last()<=limit&&span.frames<=clip::fps*clip::lengths[length],"Invalid clip extent");
                require(span.first<=at&&span.last()>=at&&(at-span.first)%span.step==0,"Selected tick skipped");
                require((method!=1||span.first==at)&&(method!=2||span.last()==at),"Wrong trim direction");
                require(abs(span.speed()-std::array{.1,.2,.5,1.}[rate])<1.e-12,"Incorrect rate");
                ++tested;
            }
        }
    }
    return tested;
}
void verifyMovie(const fs::path& path,int frames,int w,int h,bool audio,std::ostream& report){
    require(fs::is_regular_file(path)&&fs::file_size(path)>3500,"Movie data missing");
    NSURL* url=[NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
    AVURLAsset* asset=[AVURLAsset URLAssetWithURL:url options:@{AVURLAssetPreferPreciseDurationAndTimingKey:@YES}];
    auto video=[asset tracksWithMediaType:AVMediaTypeVideo];
    auto sound=[asset tracksWithMediaType:AVMediaTypeAudio];
    require(video.count==1&&sound.count==NSUInteger(audio),"Unexpected track count");
    auto track=video.firstObject;
    require(track.naturalSize.width==w&&track.naturalSize.height==h,"Wrong dimensions");
    auto format=(__bridge CMFormatDescriptionRef)track.formatDescriptions.firstObject;
    require(format&&CMFormatDescriptionGetMediaSubType(format)==kCMVideoCodecType_H264,"Expected H.264");
    NSError* error=nil;
    auto reader=[[AVAssetReader alloc]initWithAsset:asset error:&error];
    auto out=[AVAssetReaderTrackOutput assetReaderTrackOutputWithTrack:track
        outputSettings:@{(id)kCVPixelBufferPixelFormatTypeKey:@(kCVPixelFormatType_32BGRA)}];
    require(reader&&out&&[reader canAddOutput:out],"Movie reader setup");
    [reader addOutput:out];
    require([reader startReading],"Movie read failed");
    int n=0;
    double average=0.,delta=0.;
    std::vector<uint8_t> previous;
    while(auto frame=[out copyNextSampleBuffer]){
        auto time=CMTimeGetSeconds(CMSampleBufferGetPresentationTimeStamp(frame));
        require(abs(time-n/double(clip::fps))<.00001,"Missing or late video frame");
        auto image=CMSampleBufferGetImageBuffer(frame);
        require(image&&CVPixelBufferGetWidth(image)==size_t(w)&&CVPixelBufferGetHeight(image)==size_t(h),"Bad decoded size");
        CVPixelBufferLockBaseAddress(image,kCVPixelBufferLock_ReadOnly);
        auto data=static_cast<uint8_t*>(CVPixelBufferGetBaseAddress(image));
        auto stride=CVPixelBufferGetBytesPerRow(image);
        size_t k=0;
        for(int y=4;y<h;y+=12)for(int x=4;x<w;x+=12){
            uint8_t sample=data[y*stride+4*x+1];
            if(!n)previous.push_back(sample);
            else{delta+=abs(int(sample)-int(previous[k]));previous[k]=sample;}
            average+=sample;++k;
        }
        CVPixelBufferUnlockBaseAddress(image,kCVPixelBufferLock_ReadOnly);
        CFRelease(frame);++n;
    }
    require(reader.status==AVAssetReaderStatusCompleted&&frames==n&&n>1,"Decoded frame count");
    require(average>8.*previous.size()*n&&average<250.*previous.size()*n,"Unexpected mean brightness");
    require(delta>.05*previous.size()*(n-1),"No motion in video");
    require(abs(CMTimeGetSeconds(track.timeRange.duration)-n/double(clip::fps))<.002,"Duration");
    int samples=0;double peak=0.;
    if(audio){
        auto music=sound.firstObject;
        auto encoding=(__bridge CMFormatDescriptionRef)music.formatDescriptions.firstObject;
        require(encoding&&CMFormatDescriptionGetMediaSubType(encoding)==kAudioFormatMPEG4AAC,"AAC soundtrack");
        auto a=[[AVAssetReader alloc]initWithAsset:asset error:&error];
        auto b=[AVAssetReaderTrackOutput assetReaderTrackOutputWithTrack:music
            outputSettings:@{AVFormatIDKey:@(kAudioFormatLinearPCM),AVLinearPCMIsFloatKey:@YES,AVLinearPCMBitDepthKey:@32,
                             AVLinearPCMIsNonInterleaved:@NO,AVLinearPCMIsBigEndianKey:@NO}];
        [a addOutput:b];require([a startReading],"Read audio");
        while(auto sample=[b copyNextSampleBuffer]){
            auto desc=CMAudioFormatDescriptionGetStreamBasicDescription(CMSampleBufferGetFormatDescription(sample));
            require(desc->mChannelsPerFrame==2&&desc->mSampleRate==clip::rate,"Stereo 48 kHz");
            auto data=CMSampleBufferGetDataBuffer(sample);
            size_t count=CMBlockBufferGetDataLength(data);
            std::vector<float> bytes(count/sizeof(float));
            require(bytes.size()*sizeof(float)==count&&CMBlockBufferCopyDataBytes(data,0,count,bytes.data())==noErr,"Decode sound");
            for(auto v:bytes){require(std::isfinite(v),"Nonfinite audio");peak=max(peak,abs(double(v)));}
            samples+=int(CMSampleBufferGetNumSamples(sample));CFRelease(sample);
        }
        require(a.status==AVAssetReaderStatusCompleted&&abs(samples-n*clip::samples)<=1024&&peak>.0001,"Movie sound or length");
    }
    report<<"| "<<w<<" × "<<h<<" | "<<n<<" | "<<CMTimeGetSeconds(track.timeRange.duration)<<" | "
          <<delta/(previous.size()*(n-1))<<" | "<<samples<<" | "<<peak<<" |\n";
    report.flush();
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            [NSApplication sharedApplication];
            fs::path dir=argc>=2?argv[1]:"runs/movie";
            fs::create_directories(dir);
            auto profile=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::ofstream out(dir/"report.md");
            out<<"# Replay clips\n\n";
            auto check=[&](bool ok,const char* why){require(ok,why);out<<"- "<<why<<".\n";out.flush();};
            out<<bounds()<<" trim combinations kept the selected 2 ms sample. All 15 crops and output sizes have even dimensions.\n\n";
            auto owner=std::make_unique<Pilot>(profile);
            auto& p=*owner;auto& m=p.photo;auto& g=p.game;
            Renderer render(MTLCreateSystemDefaultDevice(),"client/road.metal");
            auto capture=[&](std::string title=""){
                @autoreleasepool{
                    int w=1280,h=800;
                    auto frozen=g.shown().hash();
                    auto f=p.frame(double(w)/h);
                    p.present(render,w,h);
                    auto pixels=render.capture(g,f,w,h);
                    if(f.still)m.complete(p,render,f);
                    if(!title.empty())pixels.png(dir/(title+".png"));
                    require(frozen==g.shown().hash(),"Display changed the car");
                    for(auto& hit:p.hits)
                        require(hit.area.x>-.1&&hit.area.y>-.1&&hit.area.x+hit.area.w<=p.width+.1&&hit.area.y+hit.area.h<=p.height+.1,
                            "Off-screen hit");
                }
            };
            auto click=[&](Click kind,int index){
                for(auto& h:p.hits)if(h.kind==kind&&h.index==index){
                    auto a=h.area;p.mouse(a.x+a.w*.5,a.y+a.h*.5,1);p.release();return;
                }
                throw std::runtime_error("Missing mouse target");
            };
            Gamepad pad;PadState input;pad.apply(p,input);
            auto press=[&](B k){input[k]=true;pad.apply(p,input);input[k]=false;pad.apply(p,input);};
            auto spin=[&]{
                int frames=0;
                for(int i=0;i<20000&&m.film;++i){
                    p.tick(.016);
                    if(!m.film)break;
                    if(m.step<m.samples()){capture(++frames==2?"progress":"");}
                    else std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                require(!m.film&&!m.printing,"Encoder timeout");
                std::cerr<<m.status<<" ("<<frames<<" render passes)\n";
            };
            p.launch();p.tap(K::Photo);p.tap(K::PaintMinus);p.tap(K::PaintMinus);p.tap(K::Accept);
            check(!m.film&&m.clipPage()&&!m.printing,"A still car with no recording cannot start a movie");
            p.tap(K::Back);
            auto launch=timing::tour[12];launch.stage(g);p.driveStart();
            int hit=-1;
            for(int k=0;k<6000&&(hit<0||g.run.size()<hit+99);k++){
                p.step(launch.drive(g,k*spec::tick));
                if(hit<0&&g.car.state.shell.impactFrame.hit())hit=g.run.size();
            }
            require(hit>300,"Missing contact");
            auto live=g.car.hash();auto flags=g.flags;
            p.tap(K::Back);p.gamepad=p.usingPad=true;press(B::Right);press(B::LB);
            require(m.tab==int(photo::Tab::Moments),"Missing Time");
            m.row=photo::Moments::Hit;press(B::Right);
            int point=m.tick;
            m.preset(-1);press(B::LB);
            check(m.clipPage()&&m.setup.patch>=0&&m.setup.subject==int(photo::Target::Hit),"Controller selects the point of first contact");
            m.options.length=0;m.options.place=1;m.options.size=0;
            m.row=2;press(B::Right);m.row=6;press(B::Right);press(B::Right);
            int n=m.span().frames;
            check(n==100&&m.span().step==1&&m.span().first==point,"A 10% speed clip starts exactly on the chosen tick");
            capture("setup");press(B::X);
            for(int i=0;i<7;++i)p.tick(.02);
            require(m.film&&m.film->preview()&&m.tick>point,"Preview did not play");
            capture("preview");press(B::X);
            check(!m.film&&m.tick==point&&m.stage->car.hash()!=live,"A silent preview returns to the selected impact");
            press(B::A);require(m.printing&&m.film,"Movie did not start");
            auto file=m.film->writer;
            capture();capture();press(B::B);spin();
            check(file->state==clip::Writer::Stopped&&!fs::exists(file->file)&&m.tick==point,"Cancellation removes the working file and restores the camera");
            press(B::A);spin();
            auto first=m.saved;
            check(fs::is_regular_file(first)&&m.tick==point&&m.stage->car.state.shell.impactFrame.hit(),"The movie finishes on disk and the camera returns to the impact");
            m.setup.ratio=4;m.setup.speed=3;m.setup.distance*=16./9.;m.aim();
            m.options.quality=1;m.options.sound=2;m.options.speed=1;m.options.display=3;m.options.shot=1;
            int vertical=m.span().frames;
            p.gamepad=p.usingPad=false;capture("portrait");
            click(Click::KeyAction,int(K::Accept));spin();
            auto second=m.saved;
            check(second!=first&&fs::is_regular_file(second)&&g.flags==flags&&g.car.hash()==live,
                  "A portrait export with four lens passes leaves the first file and the original drive intact");
            p.tap(K::Back);
            check(p.screen==S::Pause&&g.car.hash()==live,"Back returns to the unmodified pause screen");
            auto bad=profile/"blocked";
            std::ofstream(bad)<<"keep";
            auto rejected=clip::Writer::start(bad,960,540,2,{});
            rejected->wait();
            check(rejected->state==clip::Writer::Failed&&fs::file_size(bad)==4,"An unavailable folder cannot overwrite an existing file");
            int files=0;
            for(auto& e:fs::directory_iterator(first.parent_path())){
                require(e.path()==first||e.path()==second,"Unfinished movie left on disk");++files;
            }
            require(files==2,"File count");
            out<<"\nThe H.264 files were reopened in the system decoder. Every 50 fps timestamp, frame size and duration was checked. Mean change compares consecutive green channel samples on a 0 to 255 scale. The first file includes a stereo 48 kHz AAC track. The second is silent.\n\n"
                 "| Size | Frames | Duration s | Mean change | Audio samples per channel | Peak |\n"
                 "|---|---:|---:|---:|---:|---:|\n";
            verifyMovie(first,n,960,540,true,out);
            verifyMovie(second,vertical,540,960,false,out);
            fs::copy_file(first,dir/"impact.mp4",fs::copy_options::overwrite_existing);
            fs::copy_file(second,dir/"portrait.mp4",fs::copy_options::overwrite_existing);
            if(argc>2&&std::string(argv[2])=="--long"){
                coach::exampleStart(coach::loopBase+1).stage(g);
                p.driveStart();
                for(int k=0;k<5100;++k)p.step({});
                int top=g.stunt.firstCrown;
                auto last=g.car.hash();
                require(top>1000&&top<g.run.size()-750,"Missing arch");
                p.tap(K::Photo);p.tap(K::PaintMinus);p.tap(K::PaintMinus);
                require(m.clipPage(),"Movie tab");
                m.setup.level=true;m.setup.azimuth=95.;m.setup.elevation=-4.;
                m.setup.lens=48;m.setup.distance=15.8;m.setup.light=1;m.setup.ev=4;
                m.options={5,0,0,3,2,0,2,1};
                m.seek(top);
                p.tap(K::Space);
                auto eyeOffset=m.anchor.position-m.centre;
                auto sightline=m.anchor.target-m.anchor.position;
                for(int k=0;k<200;++k){
                    p.tick(.08);
                    require(m.film&&norm(m.anchor.target-m.anchor.position-sightline)<1.e-10&&
                            norm(m.anchor.position-m.centre-eyeOffset)<1.e-10,"Dolly lost the pose through the loop");
                }
                p.tap(K::Space);
                auto range=m.span();
                require(range.frames==1500&&range.step==1,"Maximum duration");
                p.tap(K::Accept);
                require(m.film&&m.film->writer,"Full length export");
                auto writer=m.film->writer;
                auto now=std::chrono::steady_clock::now();spin();
                std::cerr<<"Elapsed "<<std::chrono::duration<double>(std::chrono::steady_clock::now()-now).count()<<" s.\n";
                require(writer->state==clip::Writer::Complete&&writer->written==1500&&
                        g.car.hash()==last&&m.tick==top,"Complete, undisturbed long replay");
                verifyMovie(m.saved,1500,1920,1080,true,out);
                fs::copy_file(m.saved,dir/"loop.mp4",fs::copy_options::overwrite_existing);
                for(int i:{1,2,3}){
                    m.setup.ratio=i;m.setup.speed=3;m.setup.distance=i==1?11.:15.;
                    m.options={0,0,0,i%3,1,i==1?2:0,i==1?1:4,i==2?2:0};
                    m.seek(top);p.tap(K::Accept);spin();
                    auto [w,h]=m.setup.size(1440);
                    require(m.tick==top&&m.stage->car.hash()!=last&&g.car.hash()==last,"Restore from crop");
                    verifyMovie(m.saved,100,w,h,i!=2,out);
                    fs::copy_file(m.saved,dir/("shape-"+std::to_string(i)+".mp4"),fs::copy_options::overwrite_existing);
                }
                p.tap(K::Back);
            }
            fs::remove_all(profile);
        }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
    return 0;
}
