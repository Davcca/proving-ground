#include "clip.hpp"
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>
#import <AVFoundation/AVFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>
#import <AudioToolbox/AudioToolbox.h>
#include <stdio.h>

namespace pg::art::clip {
Plan Options::plan(int selected,int limit)const{
    const int stride=strides[speed];
    selected=clamp(selected,0,max(0,limit));
    int left=place==1?0:selected/stride;
    int right=place==2?0:max(0,limit-selected)/stride;
    int n=min(left+right,lengths[length]*fps-1);
    int prior=clamp(n/2,max(0,n-right),min(left,n));
    return {selected-prior*stride,n+1,stride};
}
void Options::change(int row,int d){
    auto cycle=[&](int& n,int count){n=((n+d)%count+count)%count;};
    switch(row){
        case 0:cycle(length,std::size(lengths));break;
        case 1:cycle(place,3);break;
        case 2:cycle(speed,std::size(strides));break;
        case 3:cycle(shot,4);break;
        case 4:cycle(size,std::size(sizes));break;
        case 5:cycle(quality,std::size(passes));break;
        case 6:cycle(display,5);break;
        case 7:cycle(sound,3);break;
    }
}
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Cancelled{};
template<class T> struct Ref {
    T item=nullptr;
    ~Ref(){if(item)CFRelease(item);}
};
struct Encoder {
    AVAssetWriter *asset=nil;
    AVAssetWriterInput *video=nil,*audio=nil;
    AVAssetWriterInputPixelBufferAdaptor *source=nil;
    Ref<CMAudioFormatDescriptionRef> format;
    int w,h;
    Encoder(const fs::path& path,int width,int height,bool sound):w(width),h(height){
        NSURL* url=[NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
        NSError* error=nil;
        asset=[[AVAssetWriter alloc]initWithURL:url fileType:AVFileTypeMPEG4 error:&error];
        require(asset!=nil,"Could not create an MP4 file");
        NSDictionary* picture=@{
            AVVideoCodecKey:AVVideoCodecTypeH264,
            AVVideoWidthKey:@(w),AVVideoHeightKey:@(h),
            AVVideoCompressionPropertiesKey:@{
                AVVideoAverageBitRateKey:@(clamp(10*w*h,5000000,36000000)),
                AVVideoExpectedSourceFrameRateKey:@(fps),
                AVVideoMaxKeyFrameIntervalKey:@(fps),
                AVVideoAllowFrameReorderingKey:@NO,
                AVVideoProfileLevelKey:AVVideoProfileLevelH264HighAutoLevel
            },
            AVVideoColorPropertiesKey:@{
                AVVideoColorPrimariesKey:AVVideoColorPrimaries_ITU_R_709_2,
                AVVideoTransferFunctionKey:AVVideoTransferFunction_ITU_R_709_2,
                AVVideoYCbCrMatrixKey:AVVideoYCbCrMatrix_ITU_R_709_2
            }
        };
        require([asset canApplyOutputSettings:picture forMediaType:AVMediaTypeVideo],"Unsupported movie size");
        video=[AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeVideo outputSettings:picture];
        video.expectsMediaDataInRealTime=NO;
        source=[AVAssetWriterInputPixelBufferAdaptor assetWriterInputPixelBufferAdaptorWithAssetWriterInput:video
             sourcePixelBufferAttributes:@{
                 (id)kCVPixelBufferPixelFormatTypeKey:@(kCVPixelFormatType_32BGRA),
                 (id)kCVPixelBufferWidthKey:@(w),(id)kCVPixelBufferHeightKey:@(h),
                 (id)kCVPixelBufferIOSurfacePropertiesKey:@{}
             }];
        require(source&&[asset canAddInput:video],"The video encoder is unavailable");
        [asset addInput:video];
        if(sound){
            AudioStreamBasicDescription asbd{};
            asbd.mSampleRate=rate;asbd.mFormatID=kAudioFormatLinearPCM;
            asbd.mFormatFlags=kAudioFormatFlagsNativeFloatPacked;
            asbd.mBytesPerPacket=asbd.mBytesPerFrame=sizeof(float)*2;
            asbd.mFramesPerPacket=1;asbd.mChannelsPerFrame=2;asbd.mBitsPerChannel=32;
            require(CMAudioFormatDescriptionCreate(kCFAllocatorDefault,&asbd,0,nullptr,0,nullptr,nullptr,&format.item)==noErr,"Could not configure stereo audio");
            NSDictionary* song=@{AVFormatIDKey:@(kAudioFormatMPEG4AAC),AVSampleRateKey:@(rate),
                                 AVNumberOfChannelsKey:@2,AVEncoderBitRateKey:@192000};
            audio=[AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeAudio outputSettings:song sourceFormatHint:format.item];
            require(audio&&[asset canAddInput:audio],"The audio encoder is unavailable");
            audio.expectsMediaDataInRealTime=NO;
            [asset addInput:audio];
        }
        asset.shouldOptimizeForNetworkUse=YES;
        require([asset startWriting],"Could not start the video encoder");
        [asset startSessionAtSourceTime:kCMTimeZero];
    }
    void picture(const Bitmap& shot,int index){
        require(shot.width==size_t(w)&&shot.height==size_t(h)&&shot.bytes.size()==size_t(w)*h*4,"Movie frame size changed");
        Ref<CVPixelBufferRef> frame;
        auto pool=source.pixelBufferPool;
        require(pool&&CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault,pool,&frame.item)==kCVReturnSuccess,"Video frame allocation failed");
        require(CVPixelBufferLockBaseAddress(frame.item,0)==kCVReturnSuccess,"Cannot access movie buffer");
        auto data=static_cast<uint8_t*>(CVPixelBufferGetBaseAddress(frame.item));
        size_t pitch=CVPixelBufferGetBytesPerRow(frame.item);
        const size_t count=4*size_t(w);
        bool valid=data&&pitch>=count;
        if(valid)for(int y=0;y<h;y++)std::memcpy(data+y*pitch,shot.bytes.data()+y*count,count);
        CVPixelBufferUnlockBaseAddress(frame.item,0);
        require(valid&&[source appendPixelBuffer:frame.item withPresentationTime:CMTimeMake(index,fps)],"Video frame could not be saved");
    }
    void stereo(const Samples& pcm,int index){
        Ref<CMBlockBufferRef> memory;
        const size_t count=sizeof(pcm);
        require(CMBlockBufferCreateWithMemoryBlock(kCFAllocatorDefault,nullptr,count,kCFAllocatorDefault,nullptr,0,count,0,&memory.item)==kCMBlockBufferNoErr&&
                CMBlockBufferReplaceDataBytes(pcm.data(),memory.item,0,count)==kCMBlockBufferNoErr,"Audio allocation failed");
        Ref<CMSampleBufferRef> buffer;
        CMSampleTimingInfo timing{CMTimeMake(1,rate),CMTimeMake(int64_t(index)*samples,rate),kCMTimeInvalid};
        const size_t stride=2*sizeof(float);
        require(CMSampleBufferCreateReady(kCFAllocatorDefault,memory.item,format.item,samples,1,&timing,1,&stride,&buffer.item)==noErr&&
                [audio appendSampleBuffer:buffer.item],"Could not encode the soundtrack");
    }
    void finish(int n){
        [asset endSessionAtSourceTime:CMTimeMake(n,fps)];
        auto done=dispatch_semaphore_create(0);
        [asset finishWritingWithCompletionHandler:^{dispatch_semaphore_signal(done);}];
        require(!dispatch_semaphore_wait(done,dispatch_time(DISPATCH_TIME_NOW,30*NSEC_PER_SEC))&&
                asset.status==AVAssetWriterStatusCompleted,"MP4 could not be finalized");
    }
    ~Encoder(){if(asset.status==AVAssetWriterStatusWriting)[asset cancelWriting];}
};
}
bool Writer::push(std::unique_ptr<Packet>& p){
    if(!p||stop||state!=Open)return false;
    std::lock_guard lock(guard);
    if(queue.size()>=3)return false;
    queue.push_back(std::move(p));
    changed.notify_one();
    return true;
}
void Writer::cancel(){
    std::lock_guard lock(guard);
    stop=true;
    changed.notify_one();
}
std::unique_ptr<Packet> Writer::pop(){
    std::unique_lock lock(guard);
    changed.wait(lock,[&]{return stop||!queue.empty();});
    if(stop)throw Cancelled{};
    auto packet=std::move(queue.front());queue.pop_front();return packet;
}
std::shared_ptr<Writer> Writer::start(fs::path folder,int width,int height,int count,Soundtrack audio){
    auto w=std::make_shared<Writer>();
    std::thread([=]{
        @autoreleasepool{w->run(folder,width,height,count,audio);}
    }).detach();
    return w;
}
void Writer::run(fs::path folder,int width,int height,int count,const Soundtrack& audio){
    Status result=Failed;
    fs::path partial;
    try{
        require(width>0&&height>0&&width<=1920&&height<=1920&&width%2==0&&height%2==0&&
                count>=2&&count<=lengths[std::size(lengths)-1]*fps,"Invalid clip duration or size");
        std::error_code ec;
        require(!fs::is_symlink(fs::symlink_status(folder,ec)),"The captures folder is a link");
        fs::create_directories(folder,ec);
        require(!ec&&fs::is_directory(folder),"Could not open the captures folder");
        auto id=std::string(NSUUID.UUID.UUIDString.UTF8String);
        partial=folder/(".working-"+id+".mp4");
        file=folder/("Drive-"+id.substr(0,8)+".mp4");
        Encoder encoder(partial,width,height,bool(audio));
        // AVFoundation applies back pressure independently to each track.
        // On this Mac H.264 can stop at frame 56 until more AAC arrives.
        // Drive both from their integer frame index. Never wait for one
        // while the other can still progress, and close each at its end.
        using namespace std::chrono;
        auto deadline=steady_clock::now()+seconds(15);
        int picture=0,stereo=audio?0:count;
        while(picture<count||stereo<count){
            @autoreleasepool{
                if(stop)throw Cancelled{};
                require(encoder.asset.status==AVAssetWriterStatusWriting,"MP4 encoding failed. Check free space.");
                bool advanced=false;
                if(picture<count&&encoder.video.readyForMoreMediaData){
                    auto frame=pop();
                    encoder.picture(frame->image,picture++);
                    if(picture==count)[encoder.video markAsFinished];
                    written=picture;
                    advanced=true;
                }
                if(stereo<count&&encoder.audio.readyForMoreMediaData&&(stereo<picture||!advanced)){
                    Samples block;
                    audio(block,stereo);
                    encoder.stereo(block,stereo++);
                    if(stereo==count)[encoder.audio markAsFinished];
                    advanced=true;
                }
                if(advanced)deadline=steady_clock::now()+seconds(15);
                else{
                    require(steady_clock::now()<deadline,"The movie encoder stopped responding");
                    std::this_thread::sleep_for(milliseconds(2));
                }
            }
        }
        if(stop)throw Cancelled{};
        encoder.finish(count);
        if(stop)throw Cancelled{};
        // Only a finalized file is visible. Never replace a previous export.
        require(!renamex_np(partial.c_str(),file.c_str(),RENAME_EXCL),"Could not move the finished clip into place");
        message="MP4 saved in Screenshots";
        result=Complete;
    }catch(const Cancelled&){
        result=Stopped;message="Clip cancelled";
    }catch(const std::exception& e){message=e.what();}
    catch(...){message="Could not encode this clip";}
    if(result!=Complete&&!partial.empty()){
        std::error_code ec;fs::remove(partial,ec);
    }
    state.store(result,std::memory_order_release);state.notify_all();
}
} // namespace pg::art::clip
