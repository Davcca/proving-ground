#include "playback.hpp"
#import <AVFoundation/AVFoundation.h>
#include <cstring>

namespace pg::audio {
namespace {
// A new ticket invalidates every earlier start request immediately.
// Only odd tickets can play. A stale completion cannot unmute a paused
// game, even if the device took several frames to finish starting.
struct Stream {
    Synth synth;
    std::atomic<uint64_t> request{0},live{0},failed{0};
    std::atomic<uint64_t> buffers{0},starts{0},pauses{0},connections{0};
    std::atomic<uint64_t> route{0},attachedRoute{0};
    bool active()const{
        auto tick=request.load(std::memory_order_acquire);
        return (tick&1)&&live.load(std::memory_order_acquire)==tick&&
               route.load(std::memory_order_acquire)==attachedRoute.load(std::memory_order_acquire);
    }
};
}
struct Playback::Service {
    std::shared_ptr<Stream> io=std::make_shared<Stream>();
    dispatch_queue_t queue=dispatch_queue_create("proving-ground.sound",DISPATCH_QUEUE_SERIAL);
    // Only the serial queue touches these objects. The render block
    // retains the stream alone. It never waits on or owns the graph.
    AVAudioEngine* engine=nil;
    AVAudioSourceNode* source=nil;
    id observer=nil;

    void close(){
        io->live.store(0,std::memory_order_release);
        if(observer)[NSNotificationCenter.defaultCenter removeObserver:observer];
        observer=nil;
        @try{
            [engine stop];
            if(source)[engine detachNode:source];
        }@catch(NSException* e){NSLog(@"Audio shutdown: %@",e.reason);}
        source=nil;engine=nil;
    }
    bool connect(){
        if(engine)return true;
        auto stream=io;
        engine=[AVAudioEngine new];
        AVAudioFormat* output=[engine.outputNode outputFormatForBus:0];
        double hz=output.sampleRate;
        if(hz<16000||!output.channelCount)return false;
        AVAudioFormat* format=[[AVAudioFormat alloc] initStandardFormatWithSampleRate:hz channels:2];
        source=[[AVAudioSourceNode alloc] initWithFormat:format renderBlock:^OSStatus(BOOL* silence,const AudioTimeStamp*,AVAudioFrameCount count,AudioBufferList* b){
            if(!stream->active()||b->mNumberBuffers<2||!b->mBuffers[0].mData||!b->mBuffers[1].mData){
                for(UInt32 i=0;i<b->mNumberBuffers;i++)if(auto* p=b->mBuffers[i].mData)
                    std::memset(p,0,b->mBuffers[i].mDataByteSize);
                *silence=YES;
                return noErr;
            }
            stream->synth.render((float*)b->mBuffers[0].mData,(float*)b->mBuffers[1].mData,int(count),hz);
            stream->buffers.fetch_add(1,std::memory_order_relaxed);*silence=NO;return noErr;
        }];
        [engine attachNode:source];
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 270000
        if(@available(macOS 27.0,*)){
            NSError* err=nil;
            if(![engine connect:source to:engine.mainMixerNode format:format error:&err]){NSLog(@"Audio routing: %@",err);return false;}
        }else
#endif
        {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
            [engine connect:source to:engine.mainMixerNode format:format];
#pragma clang diagnostic pop
        }
        // Never stop or release an engine on the notification thread.
        observer=[NSNotificationCenter.defaultCenter addObserverForName:AVAudioEngineConfigurationChangeNotification
            object:engine queue:nil usingBlock:^(NSNotification*){
                stream->route.fetch_add(1,std::memory_order_release);
            }];
        [engine prepare];
        io->connections.fetch_add(1);
        return true;
    }
    void apply(uint64_t ticket){
        if(io->request.load()!=ticket)return;
        @try{
            if(ticket&&!(ticket&1)){
                io->live=0;
                if(engine.running)[engine pause];
                io->pauses.fetch_add(1);
                return;
            }
            auto route=io->route.load(std::memory_order_acquire);
            if(io->attachedRoute.load()!=route){
                close();
                io->attachedRoute.store(route,std::memory_order_release);
            }
            if(connect()){
                // Ticket zero prepares the graph in the garage. It never
                // starts the output device or makes a noise.
                if(!ticket||io->request.load()!=ticket)return;
                NSError* error=nil;
                if(engine.running||[engine startAndReturnError:&error]){
                    io->starts.fetch_add(1);
                    io->live.store(ticket,std::memory_order_release);
                    return;
                }
                NSLog(@"Audio unavailable: %@",error);
            }
        }@catch(NSException* e){NSLog(@"Audio device error: %@",e.reason);}
        close();
        io->failed.store(ticket,std::memory_order_release);
    }
};
Playback::Playback():worker(std::make_shared<Service>()){
    auto work=worker;
    dispatch_async(work->queue,^{@autoreleasepool{work->apply(0);}});
}
Playback::~Playback(){
    suspend();
    auto work=worker;
    dispatch_async(work->queue,^{@autoreleasepool{work->close();}});
}
Synth& Playback::synth(){return worker->io->synth;}
void Playback::routeChanged(){worker->io->route.fetch_add(1,std::memory_order_release);}
void Playback::update(bool listen,double now){
    auto& io=*worker->io;
    uint64_t previous=io.request.load();
    // Coalesce updates while the serial queue is busy closing a route.
    // The generation invalidates its audio gate before the next game tick.
    uint64_t route=io.route.load(std::memory_order_acquire);
    if(listen==wanted){
        if(!listen)return;
        bool retrying=io.failed.load()==previous&&now>=retry;
        if(!retrying&&requestedRoute==route)return;
    }
    requestedRoute=route;
    uint64_t next=previous+(wanted==listen?2:1);
    wanted=listen;
    io.request.store(next,std::memory_order_release);
    if(!listen)io.synth.publish({});
    retry=now+3.;
    auto work=worker;
    dispatch_async(work->queue,^{@autoreleasepool{work->apply(next);}});
}
void Playback::suspend(){update(false,0.);}
Playback::Stats Playback::status()const{
    auto& io=*worker->io;
    uint64_t prepared=io.connections.load();
    return {io.buffers.load(),io.starts.load(),io.pauses.load(),prepared,io.active(),prepared>0,
            wanted&&io.failed.load()==io.request.load()};
}
} // namespace pg::audio
