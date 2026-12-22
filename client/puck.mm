#include "puck.hpp"
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDManager.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <pthread.h>
#include <mach/mach_time.h>
namespace pg::touch {
using namespace triton;
namespace {
double seconds(){
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}
// A synchronous output write can keep the worker busy while inputs
// arrive. Retain the interrupt time even for a burst of callbacks.
double inputTime(uint64_t stamp){
    static const double scale=[]{
        mach_timebase_info_data_t info{};
        mach_timebase_info(&info);
        return 1.e-9*double(info.numer)/info.denom;
    }();
    auto arrival=mach_absolute_time();
    double now=seconds();
    return stamp&&stamp<=arrival?now-double(arrival-stamp)*scale:now;
}
int property(IOHIDDeviceRef d,CFStringRef key){
    int result=-1;
    auto n=(CFNumberRef)IOHIDDeviceGetProperty(d,key);
    if(n&&CFGetTypeID(n)==CFNumberGetTypeID())CFNumberGetValue(n,kCFNumberIntType,&result);
    return result;
}
bool outputs(io_service_t service){
    auto d=IORegistryEntryCreateCFProperty(service,CFSTR("ReportDescriptor"),kCFAllocatorDefault,0);
    if(!d)return false;
    bool ok=false;
    if(CFGetTypeID(d)==CFDataGetTypeID()){
        auto data=(CFDataRef)d;
        ok=supports({CFDataGetBytePtr(data),size_t(CFDataGetLength(data))});
    }
    CFRelease(d);
    return ok;
}
void match(CFMutableDictionaryRef m,CFStringRef key,int value){
    auto n=CFNumberCreate(nullptr,kCFNumberIntType,&value);
    CFDictionarySetValue(m,key,n);CFRelease(n);
}
struct Slot {
    IOHIDDeviceRef device=nullptr;
    unsigned char data[128]{};
    bool cable=false,removed=false;
    bool sensor=false;
    GripCheck* observer=nullptr;
    double time=0;
    Axes axes{};
    History history{};
    Trigger trigger[2]{};
    Pedals edges{};
    double stamp[2]{};
    Neutral neutral{};
    unsigned seen=0;
    unsigned accepted=0,ended=0,stopping=0;
    double until=0;
    uint8_t flags=0;
    bool waiting=false;
    StreamStats* stats=nullptr;
    static void report(void* context,IOReturn result,void*,IOHIDReportType type,uint32_t id,uint8_t* b,CFIndex n,uint64_t stamp){
        if(result||type!=kIOHIDReportTypeInput||n<=0||*b!=id)return;
        auto& s=*static_cast<Slot*>(context);
        if(s.removed)return;
        Bytes bytes{b,size_t(n)};
        Axes axes;
        if(axes.read(bytes)){
            double at=inputTime(stamp);
            if(at<s.time||seconds()-at>.105)return;
            s.sensor=!s.cable&&n==54&&id==0x42;
            if(s.sensor&&s.observer)s.observer->sample(at,bytes);
            s.axes=axes;
            s.neutral.observe(s.axes.stick);
            s.time=at;s.seen++;s.stats->inputs++;
            s.history.add(at,axes,s.neutral.center(axes.stick));
            for(int i=0;i<2;++i){
                auto edge=s.trigger[i].update(i?s.axes.gas:s.axes.brake,s.axes.click[i],s.time);
                if(edge){s.edges[i].add(edge);s.stamp[i]=s.time;}
            }
            return;
        }
        Acknowledgement ack;
        if(!ack.read(bytes)||ack.channel>1)return;
        unsigned bit=1u<<ack.channel;
        if((ack.flags&Acknowledgement::End)&&(s.stopping&bit)){
            s.stopping&=~bit;s.stats->ends++;
            return;
        }
        if(!s.waiting&&!s.accepted)return;
        auto& stat=*s.stats;
        uint8_t f=ack.flags;
        if(f&Acknowledgement::OK){
            if(s.waiting)s.accepted|=1u<<ack.channel;
            stat.acks++;
        }
        if(f&Acknowledgement::End){s.ended|=1u<<ack.channel;stat.ends++;}
        if(f&Acknowledgement::High)stat.high++;
        if(f&Acknowledgement::Low)stat.low++;
        if(f&Acknowledgement::Dropped)stat.overruns++;
        if(f&(Acknowledgement::Invalid|Acknowledgement::Busy))stat.rejected++;
        s.flags|=f;
    }
    static void remove(void* context,IOReturn,void*){
        static_cast<Slot*>(context)->removed=true;
    }
    void close(){
        if(!device)return;
        IOHIDDeviceUnscheduleFromRunLoop(device,CFRunLoopGetCurrent(),kCFRunLoopDefaultMode);
        IOHIDDeviceClose(device,kIOHIDOptionsTypeNone);
        CFRelease(device);
        *this={};
    }
    bool open(io_service_t service,StreamStats& meter){
        auto d=IOHIDDeviceCreate(kCFAllocatorDefault,service);
        if(!d)return false;
        int pid=property(d,CFSTR(kIOHIDProductIDKey));
        if(property(d,CFSTR(kIOHIDVendorIDKey))!=vendor||(pid!=puck&&pid!=wired)||
           property(d,CFSTR(kIOHIDMaxOutputReportSizeKey))!=64||!outputs(service)||
           IOHIDDeviceOpen(d,kIOHIDOptionsTypeNone)!=kIOReturnSuccess){
            CFRelease(d);return false;
        }
        cable=pid==wired;device=d;stats=&meter;
        IOHIDDeviceRegisterInputReportWithTimeStampCallback(device,data,sizeof(data),report,this);
        IOHIDDeviceRegisterRemovalCallback(device,remove,this);
        IOHIDDeviceScheduleWithRunLoop(device,CFRunLoopGetCurrent(),kCFRunLoopDefaultMode);
        return true;
    }
    bool live(double now)const{return device&&!removed&&seen>=4&&now-time<.105;}
};
} // namespace

struct Puck::Impl {
    // Shared only during a small copy. The lock is never held across an
    // IOKit call, a packet deadline, or a call to the synthesizer.
    std::mutex guard;
    Scene mailbox{};
    double submitted=0,trim=1.,triggerGain=0.;
    bool crispTrigger=true;
    bool requested=false,fresh=false;
    unsigned generation=0;
    unsigned requestedCheck=0;
    double checkGain=0.;
    Status published{};
    History axes{};
    SignalTrace trace{};
    bool requestedTrace=false;
    std::atomic<bool> done=false;

    // The following state belongs exclusively to the worker thread.
    const Output mode;
    std::array<Slot,12> ports{};
    Slot* current=nullptr;
    StreamStats stats{};
    Synth synth;
    GripCheck check;
    // At most one stereo packet, two paired accents and one ordinary
    // note can be submitted per update. Publish them under the same
    // lock as the input history, only when the driver opens the scope.
    std::array<SignalTrace::Packet,4> batch{};
    int captured=0;
    bool observing=false,profile=true;
    void trackPad(double at,int side){
        if(!observing)return;
        auto& row=batch[captured++];
        row={};row.at=at;row.crisp=profile;
        row.side[side].pad=true;
    }
    Startup startup;
    Accents accents{};
    double pacing=0,scanAt=0,armedAt=0,lastActivity=0,retry=0,lastAdjust=0,prevWrite=0;
    double resumeFrom=0,nextRecovery=0,withheldUntil=0;
    double nextPad[2]{},padEnd[2]{},padGain=1.,padPeak[2]{},padTime[2]{};
    uint64_t writes=0;
    unsigned epoch=0;
    bool running=false,writing=false,muted=false;
    unsigned testStops=0;
    int failures=0;
    std::thread worker;

    explicit Impl(Output output):mode(output),worker([this]{loop();}){}
    ~Impl(){done=true;worker.join();}
    void search(){
        for(auto& d:ports)d.close();
        unsigned count=0;
        for(int product:{puck,wired}){
            auto dict=IOServiceMatching(kIOHIDDeviceKey);
            if(!dict)continue;
            match(dict,CFSTR(kIOHIDVendorIDKey),vendor);
            match(dict,CFSTR(kIOHIDProductIDKey),product);
            io_iterator_t iter;
            if(IOServiceGetMatchingServices(kIOMainPortDefault,dict,&iter))continue;
            while(auto service=IOIteratorNext(iter)){
                if(count<ports.size()&&ports[count].open(service,stats))count++;
                IOObjectRelease(service);
            }
            IOObjectRelease(iter);
        }
        stats.slots=count;
    }
    bool send(Report report){
        if(!current||current->removed||!report.valid())return false;
        auto& d=report.data;
        if(mode!=Output::Game){
            if(d[0]==0x88)std::fill(d.begin()+2,d.end(),uint8_t(255));
            else if(d[0]!=0x86){
                // Exercise pad cadence with zero-gain, zero-duration notes.
                report=quiet(d[1]);
            }
        }
        double startAt=seconds();
        // This is the only write site. In particular, never put the
        // stream opcode inside a feature report.
        IOReturn result=IOHIDDeviceSetReport(current->device,kIOHIDReportTypeOutput,d[0],d.data(),report.length);
        double dt=seconds()-startAt;
        stats.averageWrite+=(dt-stats.averageWrite)/double(++writes);
        stats.longestWrite=max(stats.longestWrite,dt);
        if(result){stats.lastError=result;stats.writeErrors++;return false;}
        if(d[0]==0x88){
            if(!stats.packets)stats.firstWrite=startAt;
            if(prevWrite)stats.largestGap=max(startAt-prevWrite,stats.largestGap);
            if(resumeFrom){
                stats.recovered++;
                stats.recoveryGap=max(stats.recoveryGap,startAt-resumeFrom);
                resumeFrom=0.;
            }
            stats.lastWrite=prevWrite=startAt;stats.packets++;
        }else if(d[0]!=0x86)stats.tones++;
        return true;
    }
    void silence(){
        accents={};
        testStops=0;
        if(check.result.running())check.cancel();
        if(!current)return;
        current->observer=nullptr;
        double now=seconds();
        for(int i=0;i<2;i++)if(padEnd[i]>now)send(quiet(i));
        for(auto& v:padEnd)v=0.;
        for(auto& v:padPeak)v=0.;
        if(current->accepted){
            current->stopping=current->accepted;
            current->until=seconds()+.086;
            if(send(triton::stop(current->accepted)))stats.stops++;
        }
        current->accepted=0;current->waiting=false;current->flags=0;current->ended=0;
        running=writing=false;prevWrite=resumeFrom=0.;
        synth.clear();
    }
    void failed(){
        silence();
        failures++;
        retry=seconds()+(failures<2?.34:5.);
    }
    void underrun(double now){
        ++stats.drops;
        // A confirmed end during playback can follow a single stalled
        // transaction. Close both channels and wait for their stop acks,
        // then restart from current input. No belated click or simultaneous
        // fallback rumble. Never keep retrying a contested endpoint.
        if(!prevWrite||now<nextRecovery){failed();return;}
        double last=prevWrite;
        silence();
        resumeFrom=last;
        nextRecovery=now+1.;
    }
    void submit(){
        Scene m;bool have=false,active=false,crisp=true;
        double finger=0.;
        unsigned gen,session;
        double compareGain;
        {
            std::lock_guard lock(guard);
            gen=generation;
            session=requestedCheck;
            compareGain=checkGain;
            double now=seconds();
            active=requested&&now-submitted<.095;
            padGain=trim;
            finger=triggerGain;crisp=crispTrigger;
            observing=requestedTrace;
            if(fresh){
                std::swap(m,mailbox);
                fresh=false;have=true;
            }
        }
        captured=0;profile=crisp;
        bool reset=epoch!=gen;
        if(reset){
            lastActivity=0;epoch=gen;synth.clear();
            accents={};
            testStops=0;
        }
        // The player deliberately started a short, isolated A/B test.
        // Silence the pads, prevent trigger travel from adding a second
        // source and never continue a test across a lost controller.
        if(session){
            if(check.result.session!=session)check.begin(session,seconds(),compareGain);
            if(!active||!current||!current->sensor||current->axes.gas>.06||current->axes.brake>.06)
                check.cancel();
            if(current){
                current->observer=check.result.running()?&check:nullptr;
                current->edges[0]={};current->edges[1]={};
            }
            lastActivity=0.;padGain=0.;muted=!check.result.running();
            return;
        }
        if(check.result.session){
            if(current)current->observer=nullptr;
            check={};
        }
        if(current)for(int i=0;i<2;i++){
            Tap t=current->edges[i];current->edges[i]={};
            double moved=current->trigger[i].movedAt();
            if(!reset&&active&&finger>0.&&moved>lastActivity&&seconds()-moved<.024)
                lastActivity=moved;
            // These edges originate on this run loop. They don't have
            // to cross the graphics thread or wait for the next scene.
            if(!reset&&active&&finger>0.&&t&&seconds()-current->stamp[i]<.024){
                t.gain*=finger;
                synth.trigger(i,t,crisp);lastActivity=seconds();
            }
        }
        if(!active){lastActivity=0;muted=true;return;}
        if(have){
            synth.feed(m);
            if(mode!=Output::Game){
                for(int i=0;i<2;++i)if(m.tires[i].attack[Limit]>m.tires[1-i].attack[Limit])testStops|=1u<<i;
                for(int i=0;i<2;++i)if(m.pedals[i]){
                    auto& tap=stats.testStroke[i];
                    ++tap.received;
                    if(synth.waiting(i))++tap.deferred;
                    else if(!synth.urgent(i))tap.suppressedAt=synth.strokeAge(i);
                }
            }
            if(m.peak()>.0015)lastActivity=seconds();
        }
        muted=seconds()-lastActivity>.37;
    }
    void activate(double now){
        current->waiting=true;current->accepted=0;current->flags=0;current->ended=0;
        stats.starts++;armedAt=now;
        if(!send(triton::start())){failed();return;}
        running=true;writing=false;
    }
    void advance(double now){
        if(!running){
            if(current->stopping&&now>=current->until)current->stopping=0;
            if(!muted&&now>=retry&&!current->stopping)activate(now);
            return;
        }
        auto& c=*current;
        if(c.flags&(Acknowledgement::Busy|Acknowledgement::Invalid)){failed();return;}
        if(!writing){
            if(c.accepted!=3){
                if(now-armedAt>.095)failed();
                return;
            }
            c.waiting=false;writing=true;
            startup.begin(!c.cable);
            pacing=now;lastAdjust=now;
            nextPad[0]=now;nextPad[1]=now+period;
        }
        if(muted){silence();return;}
        if(c.ended){underrun(now);return;}
        if(mode==Output::SilentGapCheck&&!stats.drops&&stats.packets==120){
            // Withhold only silent output. Keep the input loop running.
            if(!withheldUntil)withheldUntil=now+.085;
            if(now<withheldUntil){pacing=withheldUntil;return;}
        }
        // Feedback arrives for each grip. Adjust the common stream
        // clock at most once per buffer interval to avoid double skips.
        if(now-lastAdjust>.04){
            if(c.flags&Acknowledgement::Dropped){pacing+=2*period;lastAdjust=now;}
            else if(c.flags&Acknowledgement::High){pacing+=period;lastAdjust=now;}
            else if(c.flags&Acknowledgement::Low){pacing-=period;lastAdjust=now;}
            c.flags=0;
        }
        if(now>=accents.packetTime(pacing,prevWrite,startup)){
            if(now-pacing>1.8*period){stats.late++;pacing=now-period;}
            std::array<Samples,block> buffer;
            bool measuring=check.ready(now);
            if(measuring){
                auto click=check.pulse();
                synth.trigger(click.side,{click.cue,check.gain()},click.crisp);
            }
            synth.render(buffer.data(),block);
            auto wire=stereo(buffer);
            if(!send(wire)){failed();return;}
            if(measuring)check.written(prevWrite);
            if(observing)batch[captured++].read(prevWrite,wire,synth,profile);
            pacing+=period;
            if(now-armedAt>1.)failures=0;
            if(mode!=Output::Game){
                for(int i=0;i<2;++i)stats.testLock[i]+=(testStops>>i)&1u;
                testStops=0;
                for(int i=0;i<2;++i)if(synth.urgent(i)){
                    auto& stroke=stats.testStroke[i];
                    stroke.when=prevWrite;stroke.count++;stroke.crisp+=synth.crispPulse(i);
                    stroke.kind=synth.stroke(i).kind;
                }
            }
            auto notes=accents.pair(synth,prevWrite,!c.cable,startup,stats.unpaired,stats.wheelSkipped);
            for(int i=0;i<2;++i){
                auto due=notes[i];
                if(!due)continue;
                auto packet=note(i,due.cue,padGain);
                if(!packet.length)continue;
                double at=seconds();
                if(!due.ready(at,pacing)){
                    if(due.retry(at,pacing)){
                        accents.queue[i].pending=due;
                        ++stats.postponed;
                        continue;
                    }
                    ++stats.expired;
                    if(accents.wheels)++stats.wheelSkipped;else ++stats.unpaired;
                    continue;
                }
                if(!send(packet)){failed();return;}
                trackPad(at,i);
                double lag=at-due.stroke;
                if(due.shifted&&Accent::shaped(due.cue)){
                    stats.meanShapedLag+=(lag-stats.meanShapedLag)/double(++stats.shaped);
                    stats.maxShapedLag=max(stats.maxShapedLag,lag);
                }
                if(accents.wheels){
                    stats.meanWheelLag+=(lag-stats.meanWheelLag)/double(++stats.wheelPaired);
                    stats.maxWheelLag=max(stats.maxWheelLag,lag);
                    stats.wheelShifted+=due.shifted;
                }else{
                    stats.meanAccentLag+=(lag-stats.meanAccentLag)/double(++stats.paired);
                    stats.maxAccentLag=max(stats.maxAccentLag,lag);
                    if(due.shifted)stats.meanShiftedLag+=(lag-stats.meanShiftedLag)/double(++stats.shifted);
                    else stats.maxImmediateLag=max(stats.maxImmediateLag,lag);
                }
                padEnd[i]=seconds()+due.cue.milliseconds*.001;
                padPeak[i]=sat(due.cue.level*padGain);padTime[i]=seconds();
                nextPad[i]=at+period*4.;
            }
            // Anchor steady playback to the actual third write so a slow
            // start doesn't cost us a packet later in the sequence.
            if(startup.remaining){
                pacing=startup.after(prevWrite,pacing);
                if(!startup.remaining){
                    double span=prevWrite-startup.first;
                    stats.meanOpening+=(span-stats.meanOpening)/double(++stats.openings);
                    stats.maxOpening=max(stats.maxOpening,span);
                }
            }
        }
        // Other finite notes alternate trackpads. A newly arrived
        // trigger edge stays queued until the next grip write above.
        now=seconds();
        int i=nextPad[1]<nextPad[0]?1:0;
        if(!synth.urgent(i)&&!synth.frontHit(i)&&!accents.waiting(i)&&now>=nextPad[i]&&pacing-now>Accent::reserve){
            auto cue=synth.takePad(i);
            auto packet=note(i,cue,padGain);
            if(packet.length){
                if(!send(packet)){failed();return;}
                trackPad(now,i);
                padEnd[i]=seconds()+cue.milliseconds*.001;
                padPeak[i]=sat(cue.level*padGain);padTime[i]=seconds();
            }else if(padEnd[i]>now){
                send(quiet(i));padEnd[i]=0.;
            }
            nextPad[i]=max(nextPad[i]+period*4.,now+period*2.);
        }
    }
    void loop(){
        pthread_setname_np("Proving Ground tactile output");
        pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE,0);
        while(!done){
            @autoreleasepool {
                double now=seconds();
                if(!current&&now>=scanAt){
                    search();scanAt=now+1.6;
                }
                Slot* pick=nullptr;
                int active=0;
                for(auto& s:ports)if(s.live(now)){active++;pick=&s;}
                if(active!=1)pick=nullptr; // ambiguous pad assignment
                if(current!=pick){
                    silence();current=pick;retry=now;lastActivity=0.;nextRecovery=0.;failures=0;
                }
                submit();
                if(current)advance(now);
                Status status;
                status.stats=stats;
                status.check=check.result;
                if(current){
                    status.mode=writing?Mode::Running:running?Mode::Starting:now<retry?Mode::Fallback:Mode::Ready;
                    status.axes=current->axes;status.sampledAt=current->time;status.wired=current->cable;
                    status.sensor=current->sensor;
                    status.centered=current->neutral.center(current->axes.stick);
                    if(writing){
                        status.display=synth.display();
                        for(int i=0;i<2;++i)
                            status.display.levels[i]=float(padPeak[i]*smooth(.10,.019,now-padTime[i]));
                    }
                }else if(active>1)status.mode=Mode::Ambiguous;
                {
                    std::lock_guard lock(guard);
                    if(current&&published.sampledAt!=current->time)axes=current->history;
                    else if(!current)axes.size=0;
                    if(requestedTrace){
                        for(int i=0;i<captured;++i)trace.add(batch[i]);
                    }
                    published=status;
                }
                double due=accents.packetTime(pacing,prevWrite,startup);
                double wait=writing?clamp(due-seconds(),.00003,.0078):current?.005:.024;
                auto state=CFRunLoopRunInMode(kCFRunLoopDefaultMode,wait,true);
                if(state==kCFRunLoopRunFinished)std::this_thread::sleep_for(std::chrono::duration<double>(wait));
            }
        }
        // A start operation can still be in flight as an app closes.
        if(current&&current->waiting)CFRunLoopRunInMode(kCFRunLoopDefaultMode,.061,false);
        silence();
        for(auto& slot:ports)slot.close();
    }
};
Puck::Puck(Output mode):impl(std::make_unique<Impl>(mode)){}
Puck::~Puck()=default;
Status Puck::status()const{
    std::lock_guard lock(impl->guard);
    auto latest=impl->published;
    if(latest.sampledAt>0.)latest.inputAge=seconds()-latest.sampledAt;
    return latest;
}
Status Puck::status(triton::History* axes,triton::SignalTrace* trace)const{
    std::lock_guard lock(impl->guard);
    auto latest=impl->published;
    auto now=seconds();
    if(latest.sampledAt>0.)latest.inputAge=now-latest.sampledAt;
    if(axes){
        if(latest.hasAxes()){
            *axes=impl->axes;
            axes->readAt=now;
        }else axes->readAt=0.;
    }
    impl->requestedTrace=trace&&latest.direct();
    if(impl->requestedTrace){
        *trace=impl->trace;
        trace->now=now;
    }else impl->trace.clear();
    return latest;
}
void Puck::play(const Scene& scene,double padGain,double triggerGain){
    std::lock_guard lock(impl->guard);
    if(impl->requestedCheck){impl->requestedCheck=0;++impl->generation;}
    impl->mailbox.combine(scene);
    impl->trim=clamp(padGain,0.,1.5);
    impl->triggerGain=clamp(triggerGain,0.,2.25);
    impl->crispTrigger=scene.crisp;
    impl->submitted=seconds();impl->requested=impl->fresh=true;
}
void Puck::compare(unsigned session,double gain){
    if(!session){stop();return;}
    std::lock_guard lock(impl->guard);
    if(impl->requestedCheck!=session){
        ++impl->generation;
        impl->mailbox={};
        impl->fresh=false;
        impl->checkGain=gain;
        impl->requestedCheck=session;
    }
    impl->submitted=seconds();impl->requested=true;
}
void Puck::stop(){
    std::lock_guard lock(impl->guard);
    if(impl->requested){
        impl->generation++;
        impl->requestedCheck=0;
        impl->mailbox={};
        impl->requested=impl->fresh=false;
    }
}
} // namespace pg::touch
