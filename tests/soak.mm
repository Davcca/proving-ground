#include "pilot.hpp"
#include "sound.hpp"
#include "tour.hpp"
#include "soak_detail.hpp"
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <chrono>
#include <time.h>
#include <thread>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <numeric>
using namespace pg;
using namespace pg::art;
using Clock=std::chrono::steady_clock;
using namespace std::chrono;
namespace {
double millis(Clock::time_point from,Clock::time_point to=Clock::now()){return duration<double,std::milli>(to-from).count();}
double secondsNow(Clock::time_point origin){return millis(origin)*.001;}
struct Distribution {
    std::vector<double> samples;
    void push(double x){samples.push_back(x);}
    void line(std::ostream& out,string what)const{
        if(samples.empty())return;
        auto list=samples;std::sort(list.begin(),list.end());
        out<<'|'<<what<<"|"<<samples.size();
        for(double q:{.5,.95,.99,1.})out<<"|"<<list[std::min(list.size()-1,size_t(std::ceil(q*list.size())-1))];
        out<<"|\n";
    }
    double percentile(double q){auto list=samples;if(list.empty())return 0;size_t n=std::min(list.size()-1,size_t(list.size()*q));std::nth_element(list.begin(),list.begin()+n,list.end());return list[n];}
};
struct Memory {
    double footprint=0,resident=0,metal=0;
};
Memory memory(id<MTLDevice> d){
    task_vm_info_data_t info{};mach_msg_type_number_t n=TASK_VM_INFO_COUNT;
    if(task_info(mach_task_self(),TASK_VM_INFO,(task_info_t)&info,&n)!=KERN_SUCCESS)return {};
    return {double(info.phys_footprint)/(1<<20),double(info.resident_size)/(1<<20),double(d.currentAllocatedSize)/(1<<20)};
}
struct FrameReport {
    Distribution physics,impact,cpu,gpu,work,physicsFrame,hud,backlog,interval,substeps,headless;
    size_t over=0,late=0,ticks=0,contacts=0,frames=0;
    bool pipelined=false;
    double contactDebt=0;
    Distribution ordinary,excited;
    double residual=0,external=0;
    double maxFootprint=0,maxResident=0,maxMetal=0;
    int highThermal=0;
    void sample(Memory m,int th){
        maxFootprint=max(maxFootprint,m.footprint);maxResident=max(maxResident,m.resident);maxMetal=max(maxMetal,m.metal);highThermal=max(highThermal,th);
    }
    void addTick(double t,const Car& c){
        physics.push(t);ticks++;substeps.push(c.state.substeps);
        auto& shell=c.state.shell;
        auto& hit=shell.impactFrame;
        bool contact=shell.contact>0;
        for(auto& w:c.state.wheels)contact|=w.impact>2500.;
        for(auto& p:hit.parts)contact|=p.load>100.;
        if(contact){impact.push(t);contacts++;}
        if(hit.awake||contact)excited.push(t);
        else ordinary.push(t);
        double balance=hit.external-(hit.tyreWork+hit.spring+hit.modal+hit.work+hit.loss+hit.ruptureWork+hit.carriedEnergy+shell.frictionWork);
        residual=max(residual,abs(balance));external=max(external,abs(hit.external));
        if(t>2)late++;
    }
    void frame(double frameTime,double dynamics,double canvas,double submit,double debt,double spacing){
        frames++;cpu.push(submit);work.push(frameTime);hud.push(canvas);physicsFrame.push(dynamics);
        if(frameTime>1000./60)over++;
        backlog.push(debt);if(spacing>0)interval.push(spacing);
    }
    void report(std::ostream& out,string label)const{
        if(!frames)return;
        out<<"\n## "<<label<<"\n\n|Metric|Count|p50|p95|p99|Maximum|\n|---|---:|---:|---:|---:|---:|\n";
        physics.line(out,"Tick ms");ordinary.line(out,"Ordinary tick ms");impact.line(out,"Contact tick ms");substeps.line(out,"Substeps per tick");
        excited.line(out,"Active collision and settling tick ms");
        physicsFrame.line(out,"Dynamics per frame ms");hud.line(out,"Instruments, audio and haptics ms");
        cpu.line(out,"CPU work incl. encode ms");gpu.line(out,"GPU ms");work.line(out,pipelined?"Through submission ms":"Total with GPU fence ms");
        backlog.line(out,"Debt at deadline ms");interval.line(out,"Paced frame interval ms");
        out<<"\n"<<ticks<<" steps, "<<frames<<" frames. "<<late<<" ticks above 2 ms. "<<over<<" frames over 16.67 ms. "<<contacts<<" contact ticks. Worst debt during contact and rebound "<<contactDebt<<" ms. Peak physical footprint "<<maxFootprint<<" MiB, resident "<<maxResident<<" MiB, Metal resources "<<maxMetal<<" MiB (overlapping measurements). Peak macOS thermal state "<<highThermal<<".\n";
        out<<"Peak absolute structural work residual "<<residual<<" J. Largest absolute external work "<<external<<" J. These maxima can occur at different times.\n";
    }
};
using timing::Scene;
struct Tape {
    std::span<const Scene> course;
    int cycleTicks;
    Tape(bool tour,bool custom=false,bool beds=false):course(beds?std::span<const Scene>(timing::beds):custom?std::span<const Scene>(timing::lanes):tour?std::span<const Scene>(timing::tour):std::span<const Scene>(timing::classic)),
                    cycleTicks(timing::durationTicks(course)){}

    std::vector<Driver> input;
    std::vector<int> which;
    std::vector<uint64_t> hashes;
    Distribution tick;
    void record(){
        Game g;
        int n=0;
        for(auto s:course){
            s.stage(g);
            for(int i=0;i<500*s.length;i++){
                auto u=s.drive(g,i*spec::tick);
                input.push_back(u);which.push_back(n);
                auto begin=Clock::now();g.tick(u);tick.push(millis(begin));
                if(!g.car.healthy()||g.loc!=s.loc)throw std::runtime_error("invalid reference simulation");
            }
            hashes.push_back(g.car.hash());
            std::cerr<<s.label()<<" final "<<g.car.frame().p.x<<" "<<g.car.frame().p.y<<" damage "<<g.car.damage()<<"\n";
            n++;
        }
        if(input.size()!=size_t(cycleTicks))throw std::runtime_error("wrong cycle duration");
    }
};
}
int main(int argc,char** argv){
    @autoreleasepool{
        // Run exactly the same controls without opening a display or an
        // audio device. The tuning script compares every scene boundary.
        if(argc==2&&(string(argv[1])=="--headless"||string(argv[1])=="--tour"||string(argv[1])=="--lanes"||string(argv[1])=="--beds")){
            Tape tape(string(argv[1])=="--tour",string(argv[1])=="--lanes",string(argv[1])=="--beds");
            tape.record();
            for(size_t i=0;i<tape.hashes.size();i++)
                std::cout<<tape.course[i].label()<<" "<<std::hex<<tape.hashes[i]<<"\n";
            return 0;
        }
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/soak";
        int durationSec=argc>2?atoi(argv[2]):1800;
        int warmup=argc>3?atoi(argv[3]):300;
        int width=argc>4?atoi(argv[4]):1920,height=argc>5?atoi(argv[5]):1080;
        bool accelerated=argc>6&&string(argv[6])=="fast";
        bool tour=argc>6&&string(argv[6])=="tour";
        bool beds=argc>6&&string(argv[6])=="beds";
        bool custom=beds||(argc>6&&string(argv[6])=="lanes");
        bool pipeline=custom||tour||(argc>6&&(string(argv[6])=="pipe"||string(argv[6])=="impacts"));
        int level=argc>7?atoi(argv[7]):2;
        if(level<0||level>=4||durationSec<=0||warmup<0||width<1||height<1)return 2;
        bool impacts=argc>6&&string(argv[6])=="impacts";
        // Start on a checkpoint at the beginning of the curb lane.
        const int offset=impacts?227*500:0;
        fs::create_directories(dir);
        try{
            auto device=MTLCreateSystemDefaultDevice();
            Tape tape(tour,custom,beds);tape.record();
            int cycleTicks=tape.cycleTicks;
            Renderer r(device,"client/road.metal");
            auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:width height:height mipmapped:NO];
            desc.storageMode=MTLStorageModePrivate;desc.usage=MTLTextureUsageRenderTarget;
            auto texture=[device newTextureWithDescriptor:desc];
            Pilot p;auto& g=p.game;
            audio::Synth synth;float ll[800],rr[800];
            p.gamepad=p.usingPad=true;
            p.config.video.quality=levels[level];
            touch::Synth tactile;
            uint64_t touchFrames=0,touchNotes=0,interventions[2]{};
            double touchPeak=0.;
            double soundPeak=0;uint64_t audioCount=0;
            FrameReport all,first,last;int checked=0;
            timing::WorkLog log(size_t(durationSec)*60);
            all.pipelined=first.pipelined=last.pipelined=pipeline;
            std::ofstream cost(dir/"slow.csv");
            cost<<"time,scene,view,elapsed,frame_ms,physics_ms,hud_ms,last_gpu_ms,debt_ms,contact_N,active,steps,energy_balance_J,external_J\n";
            std::ofstream trace(dir/"progress.csv");
            trace<<"elapsed,frames,ticks,phys_footprint_MiB,resident_MiB,metal_MiB,thermal,hash,peak_audio,scene,view,late_frames\n";
            auto program=Clock::now();int frame=0;uint64_t steps=0,nextReport=0;
            // Dispatch using the monotonic host clock. A std::sleep_until
            // can be coalesced with other idle timers when the panel sleeps.
            mach_timebase_info_data_t tb{};mach_timebase_info(&tb);
            uint64_t host=mach_absolute_time();
            auto timed=[&](int i){
                uint64_t target=host+uint64_t(i*(1e9/60.)*tb.denom/tb.numer);
                while(mach_absolute_time()<target&&mach_wait_until(target)==KERN_ABORTED){}
            };
            Clock::time_point prior=program,measured=program;
            double peakDebt=0,lagSince=-1,recovery=0;
            int firstSeconds=min(durationSec,300);
            double frameStep=1./60;
            while(frame<(durationSec+warmup)*60)@autoreleasepool{
                int activeFrame=frame-60*warmup;
                auto deadline=program+duration_cast<Clock::duration>(duration<double>(frame*frameStep));
                if(!accelerated)timed(frame);
                auto begin=Clock::now();
                auto processing=clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
                if(activeFrame==0)measured=begin;
                double interval=millis(prior,begin);prior=begin;
                bool scoring=activeFrame>=0;
                bool inA=scoring&&activeFrame<60*firstSeconds,inB=activeFrame>=60*(durationSec-firstSeconds);
                p.dt=frameStep;p.time=frame*frameStep;p.since+=frameStep;p.driveTime+=frameStep;
                size_t targetTicks=(frame+1)*500ull/60;
                int scene=0;
                while(steps<targetTicks){
                    int point=(steps+offset)%cycleTicks;
                    scene=tape.which[point];
                    if(point==0||scene!=tape.which[point-1]){
                        tape.course[scene].stage(g);
                        p.driveStart();
                        tactile.clear();
                    }
                    auto tick=Clock::now();p.raw=tape.input[point];p.step(p.raw);
                    double t=millis(tick);
                    if(scoring)all.addTick(t,g.car);
                    if(inA)first.addTick(t,g.car);
                    if(inB)last.addTick(t,g.car);
                    steps++;
                    if((steps+offset)%cycleTicks==0||tape.which[(steps+offset)%cycleTicks]!=scene){
                        if(g.car.hash()!=tape.hashes[scene])throw std::runtime_error("Headless / full state mismatch");
                        checked++;
                    }
                }
                p.accumulator=((frame+1)*500ull%60)/60.*spec::tick;
                double physicsMS=millis(begin);
                auto dynamicsCPU=clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
                p.config.view=(tour||custom)?tape.course[scene].view:std::array{0,1,2,0,3,1,0,4,0,1}[(frame/600)%10];
                p.diagnostics=frame%3600<360?(frame/3600)%3+1:0;
                synth.publish(p.acoustics.take(g.car,p.config.view==1,.66));synth.render(ll,rr,800,48000);
                for(int i=0;i<800;i++)soundPeak=max(soundPeak,double(abs(ll[i])));
                audioCount+=800;
                auto sceneFeel=p.feel.pickup.take();
                for(int s=0;s<2;s++)interventions[s]+=sceneFeel.pedals[s].intervention();
                sceneFeel.scale(p.config.tactile);tactile.feed(sceneFeel);
                std::array<touch::Samples,67> vibration{};
                int count=int((frame+1)*uint64_t(touch::rate)/60-touchFrames);
                tactile.render(vibration.data(),count);touchFrames+=count;
                for(int j=0;j<count;j++)for(float a:vibration[j]){
                    if(!std::isfinite(a)||abs(a)>.963f)throw std::runtime_error("invalid haptic signal");
                    touchPeak=max(touchPeak,double(abs(a)));
                }
                for(int s=0;s<2;s++)if((frame&1)==s||tactile.urgent(s))
                    touchNotes+=tactile.takePad(s).shape!=touch::Pad::Quiet;
                auto f=p.frame(double(width)/height);
                p.present(r,width,height);
                double overlay=millis(begin)-physicsMS;
                auto drawCPU=clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
                bool wait=!pipeline||frame+1==(durationSec+warmup)*60;
                auto ticket=scoring?std::make_shared<FrameClock>():nullptr;
                r.render(g,f,texture,nil,wait,ticket);
                auto stats=r.stats();double total=millis(begin),cpu=wait?max(physicsMS+overlay,total-stats.gpu):total;
                double debt=accelerated?0:max(0.,millis(deadline)-1000./60);
                if(scoring){
                    auto done=clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
                    if(!(processing&&processing<=dynamicsCPU&&dynamicsCPU<=drawCPU&&drawCPU<=done))
                        throw std::runtime_error("Thread CPU clock unavailable");
                    timing::Execution active{accelerated?0.:max(0.,millis(deadline,begin)),
                       (dynamicsCPU-processing)*1.e-6,(drawCPU-dynamicsCPU)*1.e-6,(done-drawCPU)*1.e-6};
                    log.add(std::move(ticket),scene,p.config.view,total,physicsMS,overlay,debt,stats,active);
                    peakDebt=max(peakDebt,debt);
                    if(debt>0&&lagSince<0)lagSince=p.time;
                    if(debt<=.001&&lagSince>=0){recovery=max(recovery,p.time-lagSince);lagSince=-1;}
                    const auto& shell=g.car.state.shell;
                    const auto& hit=shell.impactFrame;
                    bool contact=hit.awake||shell.contact>0;
                    if(contact||debt>0||physicsMS>3.){
                        double balance=hit.external-(hit.tyreWork+hit.spring+hit.modal+hit.work+hit.loss+hit.ruptureWork+hit.carriedEnergy+shell.frictionWork);
                        cost<<p.time<<','<<tape.course[scene].label()<<','<<p.config.view<<','<<interval<<','<<total<<','<<physicsMS<<','<<overlay<<','<<stats.gpu<<','<<debt<<','<<shell.contact<<','<<hit.awake<<','<<g.car.state.substeps<<','<<balance<<','<<hit.external<<'\n';
                    }
                    auto reportFrame=[&](FrameReport& a){
                        a.frame(total,physicsMS,overlay,cpu,debt,interval);
                        if(contact)a.contactDebt=max(a.contactDebt,debt);
                    };
                    reportFrame(all);if(inA)reportFrame(first);if(inB)reportFrame(last);
                }
                if(steps>=nextReport){
                    auto mem=memory(device);
                    int th=NSProcessInfo.processInfo.thermalState;
                    if(scoring)all.sample(mem,th);if(inA)first.sample(mem,th);if(inB)last.sample(mem,th);
                    trace<<frame/60.<<","<<frame<<","<<steps<<","<<mem.footprint<<","<<mem.resident<<","<<mem.metal<<","<<th<<","<<g.car.hash()<<","<<soundPeak<<","<<scene<<","<<p.config.view<<","<<all.over<<"\n";trace.flush();
                    nextReport+=500*5;
                    if(frame==0||frame%1800>1797)std::cerr<<"elapsed "<<frame/60.<<" s, RSS "<<mem.resident<<", GPU "<<stats.gpu<<" ms, "<<all.over<<" over budget\n";
                }
                frame++;
            }
            double elapsed=secondsNow(measured);
            if(!accelerated&&elapsed<durationSec)std::this_thread::sleep_until(measured+duration_cast<Clock::duration>(duration<double>(durationSec)));
            elapsed=secondsNow(measured);
            std::ofstream report(dir/"report.md");
            report<<std::fixed<<std::setprecision(4);
            report<<"# Single-car endurance run\n\n"<<device.name.UTF8String<<" · "<<width<<" × "<<height<<" off-screen Metal, "<<levelNames[level]<<" quality. "<<warmup<<" s warm-up, "<<durationSec<<" s scored. "<<(accelerated?"Unpaced throughput test.":pipeline?"60 Hz CPU and GPU overlap with the game’s limit of three in-flight buffers. The last frame waits for the GPU.":"60 Hz pacing with a GPU fence every frame.")<<" No monitor scanout or end-to-end latency measurement.\n\n";
            if(impacts)report<<"This shorter run starts at 227 s in the cycle.\n\n";
            if(beds)report<<"A 104 s cycle covers fresh snow, a repeat in the same tracks, deeper mud and a split shoulder. ";
            else if(custom)report<<"A 180 s cycle drives the nine fixed layouts. The first cycle includes any cold contact mesh creation. ";
            else if(tour)report<<"A 150 s input cycle covers pooled water, rain inside the car, the snow pad, freezing fog, a bowling lane, rough ground, a jump, the loop, moving steel and impacts. ";
            else report<<"A 300 s input cycle covers the circuit, dry straight, wet slalom, split stop, washboard, curb, full and offset barriers, pole, ramp, rollover ditch and deformable target. It rotates five cameras and three overlays. ";
            report<<"Signal generation is stereo at 48 kHz with audio sent to a scratch buffer. Peak "<<soundPeak<<", "<<audioCount<<" stereo sample frames incl. warm-up.\n\n";
            report<<"The direct controls use the same commands in both runs. A 500 Hz pickup and 4 kHz tactile mixer generated "
                  <<touchFrames<<" four-channel sample frames including warm-up, "<<touchNotes<<" trackpad notes, "
                  <<interventions[0]<<" ABS and "<<interventions[1]<<" traction cues. Peak "<<touchPeak
                  <<". This exercises the synthesis on the main test thread with no physical controller I/O.\n\n";
            report<<"|Headless|Count|p50|p95|p99|Maximum|\n|---|---:|---:|---:|---:|---:|\n";tape.tick.line(report,"Tick ms");
            log.write(report,dir,tape.course,all,first,last,firstSeconds);
            all.report(report,"Entire scored interval");
            if(durationSec>300){first.report(report,"First five minutes");last.report(report,"Last five minutes");}
            report<<"\n"<<checked<<" completed scene boundaries matched the corresponding headless state hash including the warm-up. "<<elapsed<<" s wall time, "<<(durationSec/elapsed)<<" simulated seconds per wall second. Peak debt "<<peakDebt<<" ms, longest recovery "<<1000*recovery<<" ms. Steps lost "<<(500ull*durationSec-all.ticks)<<".\n";
            std::cerr<<std::fixed<<std::setprecision(4)<<"Done. Physics p99 "<<all.physics.percentile(.99)<<" ms. GPU p95 "<<all.gpu.percentile(.95)<<". Work p95 "<<all.work.percentile(.95)<<" ms, "<<checked<<" checksums\n";
            if(500ull*durationSec!=all.ticks||soundPeak<=0||soundPeak>1||
               touchFrames!=uint64_t(durationSec+warmup)*touch::rate||touchPeak<=0.)return 1;
            return 0;
        }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    }
}

