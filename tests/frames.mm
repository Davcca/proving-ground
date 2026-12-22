// Play one hard rollover through the normal draw callback's variable
// elapsed-time and input queue. No audio, controller output or scanout.
#include "pilot.hpp"
#include "driveclock.hpp"
#include "sound.hpp"
#include <mach/mach_time.h>
#include <pthread.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <sstream>
using namespace pg;
using namespace pg::art;
namespace {
constexpr int width=1920,height=1080;
constexpr int lead=1600,steps=5000;
constexpr double target=1./60.;
struct Clock {
    mach_timebase_info_data_t base{};
    double unit;
    uint64_t origin;
    Clock(){
        mach_timebase_info(&base);
        unit=1.e-9*base.numer/base.denom;
        origin=mach_absolute_time();
    }
    double now()const{return double(mach_absolute_time()-origin)*unit;}
    void wait(double seconds)const{
        auto t=origin+uint64_t(seconds/unit);
        while(mach_absolute_time()<t&&mach_wait_until(t)==KERN_ABORTED){}
    }
};
Driver input(int tick){return {0.,tick<lead?.47:0.,0.,0.,true};}
void scenario(Game& g){
    g.restart(Mode::Free,Location::Ditch,true);
    g.flags=Controls::Raw;
}
uint64_t headless(){
    auto g=std::make_unique<Game>();scenario(*g);
    for(int k=0;k<steps;k++)g->tick(input(k));
    return g->car.hash();
}
void trial(const fs::path& dir,Renderer& render,id<MTLTexture> tex,int number,
           int timing,bool heartbeat,uint64_t expected,std::ostream& report){
    auto ctl=std::make_unique<Pilot>();auto& p=*ctl;
    p.gamepad=p.usingPad=true;
    p.config.view=1;
    auto& g=p.game;
    p.launch(Mode::Free,Location::Ditch,true);
    g.flags=Controls::Raw;
    p.device=input(0);
    for(int frame=0;frame<192;frame++)p.tick(target);
    while(!p.commands.empty())p.tick(0.);
    if(g.run.size()!=lead)throw std::runtime_error("Wrong pre-roll length");
    p.device=input(lead);
    audio::Synth sound;
    touch::Synth haptics;
    float l[800],r[800];
    std::array<touch::Samples,67> pulse{};
    auto draw=[&](bool fence){
        auto frame=p.frame(double(width)/height);
        p.present(render,width,height);
        render.render(g,frame,tex,nil,fence);
    };
    int audioSamples=0,touchSamples=0;
    auto feedback=[&](double arrival){
        sound.publish(p.acoustics.take(g.car,true,.66));
        int wave=int(lround(48000.*arrival));
        while(audioSamples<wave){
            int n=std::min(wave-audioSamples,800);
            sound.render(l,r,n,48000);
            audioSamples+=n;
        }
        auto input=p.feel.pickup.take();input.scale(p.config.tactile);
        haptics.feed(input);
        int actuator=int(lround(touch::rate*arrival));
        while(touchSamples<actuator){
            int n=std::min(actuator-touchSamples,int(pulse.size()));
            haptics.render(pulse.data(),n);
            touchSamples+=n;
        }
        haptics.takePad(0);haptics.takePad(1);
    };
    for(int k=0;k<6;k++)draw(true);
    std::string name=std::string(timing==0?"queue-":timing==1?"refresh-":"jitter-")+
        std::to_string(number)+(heartbeat?"-4ms":"-draw");
    std::ofstream trace(dir/(name+".csv"));
    trace<<"arrival_s,sim_s,interval_ms,physics_ms,scene_ms,last_gpu_ms,max_tick_ms,steps,queued,lag_ms,through_submit_ms,contact_N,draw_callback,submitted\n";
    if(!trace)throw std::runtime_error("No trace file");
    double prior=0.,maxLag=0.,start=-1.,recovery=0.,peakAge=0.,gap=0.;
    int frames=0,slot=0,late=0,pulses=0,skips=0;
    constexpr double duration=(steps-lead)*spec::tick,offset=lead*spec::tick;
    DriveClock schedule{offset,offset};
    Clock clock;
    double next=target,timer=DriveClock::period,maxUpdate=0.;
    auto nextSlot=[&]{
        ++slot;
        if(timing)slot=std::max(slot,int(ceil(clock.now()/target)));
        next=slot*target+(timing==2?.0021*(1.+std::sin(slot*252.1619)):0.);
    };
    nextSlot();
    while(prior<duration)@autoreleasepool{
        clock.wait(heartbeat?std::min(next,timer):next);
        double begin=clock.now(),arrival=std::min(duration,begin);
        bool due=begin>=next-1.e-8||arrival>=duration;
        if(heartbeat&&timer<=begin)timer=DriveClock::period*(1.+floor(begin/DriveClock::period));
        if(!due&&!schedule.heartbeat(offset+arrival))continue;
        if(!due)++pulses;
        double elapsed=schedule.consume(offset+arrival);
        maxUpdate=max(maxUpdate,elapsed);
        p.tick(elapsed,heartbeat);
        double solve=clock.now()-begin;
        double sim=spec::tick*g.run.size();
        double lag=offset+arrival-sim;
        if(!p.commands.empty()&&start<0.)start=arrival;
        if(p.commands.empty()&&start>=0.){recovery=max(recovery,arrival-start);start=-1.;}
        feedback(arrival);
        bool submit=due&&(!heartbeat||!schedule.defer(offset+arrival,p.commands.size())||arrival>=duration);
        if(submit){
            gap=max(gap,offset+arrival-schedule.drawn);
            p.dt=schedule.draw(offset+arrival);
            draw(false);++frames;
        }else if(due)++skips;
        double work=clock.now()-begin;
        if(submit)peakAge=max(peakAge,lag+work);
        maxLag=max(maxLag,lag);
        if(work>target)late++;
        trace<<offset+arrival<<','<<sim<<','<<elapsed*1000<<','<<solve*1000<<','<<(work-solve)*1000
             <<','<<render.stats().gpu<<','<<p.maxStepMS<<','<<p.lastSteps<<','<<p.commands.size()<<','
             <<lag*1000<<','<<(lag+work)*1000<<','<<g.car.state.shell.contact<<','<<due<<','<<submit<<'\n';
        prior=arrival;
        if(due)nextSlot();
        if(p.screen!=Screen::Drive)throw std::runtime_error("Callback interrupted or unexpectedly paused");
    }
    for(int n=0;n<100&&!p.commands.empty();n++)p.tick(0.);
    if(start>=0.)recovery=max(recovery,clock.now()-start);
    bool ok=g.run.size()==steps&&g.car.hash()==expected&&p.commands.empty();
    std::ostringstream line;
    line<<std::fixed<<std::setprecision(2)<<"| "<<name<<" | "<<frames<<" | "<<late
        <<" | "<<1000*gap<<" | "<<1000*maxLag<<" | "<<1000*recovery<<" | "<<1000*peakAge
        <<" | "<<1000*maxUpdate<<" | "<<pulses<<" | "<<skips<<" | "<<g.run.size()<<" | "<<(ok?"Match":"Mismatch")<<" |\n";
    std::cout<<line.str()<<std::flush;
    report<<line.str()<<std::flush;
    draw(true);
    if(!ok||g.run.verify()!=-1)throw std::runtime_error("Callback run differs from the direct 500 Hz drive");
}
}
int main(int argc,char** argv){
    @autoreleasepool{
        try{
            pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE,0);
            [NSApplication sharedApplication];
            fs::path dir=argc>1?argv[1]:"runs/frames";
            int pairs=argc>2?clamp(atoi(argv[2]),1,60):3;
            fs::create_directories(dir);
            auto device=MTLCreateSystemDefaultDevice();
            Renderer render(device,"client/road.metal");
            auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                width:width height:height mipmapped:NO];
            desc.storageMode=MTLStorageModePrivate;desc.usage=MTLTextureUsageRenderTarget;
            auto tex=[device newTextureWithDescriptor:desc];
            if(!tex)throw std::runtime_error("No off-screen texture");
            uint64_t expected=headless();
            std::ofstream out(dir/"report.md");
            out<<"# Rollover with variable draw intervals\n\n"<<device.name.UTF8String
               <<", 1920 × 1080 off-screen Metal at 60 Hz. The car enters a ditch with 47% throttle for 3.2 s, then coasts to 10 s. "
               <<"The last 6.8 s use measured wall time. Audio and haptic signals run silently at 48 and 4 kHz. "
               <<"Queue runs request the next late callback immediately. Refresh runs skip missed display slots. Jitter adds a sinusoidal delay of 0–4.2 ms to those slots. The 4 ms runs use the driving timer and the draw runs update only when a frame is requested. These test schedules use measured computation times with no display scanout.\n\n"
               <<"Lag is time due at callback entry less simulated time after the solve. Recovery is the longest interval until the pending command queue empties. "
               <<"Age includes rendering work up to submission. Late counts callbacks needing more than 16.67 ms of work. Interval is the largest span between submitted draw starts. Update is the largest span between physics callbacks. Pulses counts interleaved timer updates. Deferred counts drawing requests returned early. All times are in milliseconds. "
               <<"Every run is checked against the direct 500 Hz state `"<<std::hex<<expected<<std::dec<<"` and its own replay.\n\n"
               <<"| Run | Draws | Late | Max interval | Max lag | Recovery | Max age | Update | Pulses | Deferred | Ticks | State |\n"
               <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n";
            for(int i=1;i<=pairs;i++)for(int timing=0;timing<3;timing++)@autoreleasepool{
                for(int j=0;j<2;j++)trial(dir,render,tex,i,timing,(i+j+timing)%2,expected,out);
            }
            return 0;
        }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    }
}
