#include "devices.hpp"
#import "boot_screen.hpp"
#include "draw.hpp"
#include "driveclock.hpp"
#include "drivecheck.hpp"
#include "driver_log.hpp"
#include <iostream>
#include <fstream>
#include <mutex>
#include <chrono>
#include <numeric>
#include <future>
using namespace pg;
using namespace pg::art;
namespace {
fs::path smokePath;
Location paceStation=Location::Count;
bool timedPace=false;
enum class BootCheck { None, Start, Close, Quit };
BootCheck checkBoot=BootCheck::None;
// Thread ownership transfers exactly once. The UI only polls the atomic
// phase and can request cancellation. Newly built objects, timings and
// errors are only consumed after dispatch back to the main queue.
struct Opening {
    ScenePrep prep;
    std::unique_ptr<Renderer> render;
    std::unique_ptr<Pilot> pilot;
    std::string failure;
    bool worker=false;
    void load(id<MTLDevice> device,const fs::path& shader,const fs::path& dir){
        worker=![NSThread isMainThread];
        try{
            auto survey=std::async(std::launch::async,directions::prepare);
            // The font and map bitmap has its own graphics context. Only
            // this worker will upload it, after the renderer is complete.
            ui::PaintList ink;
            auto atlas=std::async(std::launch::async,[&ink]{
                @autoreleasepool{return ink.rasterize(Pilot::mapSheet);}
            });
            render=std::make_unique<Renderer>(device,shader,&prep);
            prep.begin(ScenePrep::Final);
            survey.get();
            prep.check();
            pilot=std::make_unique<Pilot>(dir);
            pilot->asynchronous=true;
            ink.upload(*render,atlas.get());
            pilot->overlay=std::move(ink);
            prep.begin(ScenePrep::Ready);
        }catch(std::exception& e){failure=e.what();}
    }
};
struct LaunchTimes {
    double start=0,illustrated=0,resumed=0,last=0,maxGap=0,loaded=0,closed=0;
    int turns=0;
    bool worker=false;
    std::array<double,ScenePrep::Count> stamps{};
    void pulse(){
        double now=CACurrentMediaTime();
        if(turns++)maxGap=std::max(maxGap,now-last);
        last=now;
    }
    bool report(PGLaunchView* view,bool cancel,bool attached,bool end=false)const{
        auto now=CACurrentMediaTime();
        std::ofstream out(smokePath/"loading.md");
        bool ok=worker&&view.paints>0&&view.firstPaint>0.&&view.firstPaint<=loaded&&turns>=2&&
                (cancel?(!attached&&end):attached);
        out<<"# Native startup\n\n"<<(ok?"PASS":"FAIL")<<"\n\n"
           <<"First paint "<<(view.firstPaint-start)*1.e3<<" ms. Worker completed "<<(loaded-start)*1.e3
           <<" ms. "<<(cancel?"Closed":"First draw")<<" "<<(now-start)*1.e3<<" ms.\n\n"
           <<"Illustration ready "<<(illustrated-start)*1.e3<<" ms. Starting atlas "<<(resumed-start)*1.e3<<" ms.\n\n"
           <<turns<<" main loop checks, largest gap "<<maxGap*1.e3<<" ms. "<<view.paints<<" paints. "
           <<"Background worker "<<worker<<", entered game "<<attached<<", cancellation "<<cancel<<".\n\n";
        if(closed>0.)out<<"Close requested "<<(closed-start)*1.e3<<" ms. Cleanup "<<(loaded-closed)*1.e3<<" ms.\n\n";
        for(int i=0;i<ScenePrep::Count&&stamps[i]>0.;++i)
            out<<"- "<<launchLabel(ScenePrep::Step(i))<<" at "<<(stamps[i]-start)*1.e3<<" ms\n";
        return ok;
    }
};
int exitCode=0;
struct PresentationTimes{
    std::mutex guard;
    std::vector<double> times,starts;
    std::vector<std::pair<double,double>> history;
    void finish(double sample,double timestamp){
        std::lock_guard lock(guard);
        if(timestamp>0.)times.push_back(timestamp);
        history.emplace_back(sample,timestamp);
    }
    void report(std::ostream& out){
        std::lock_guard lock(guard);
        std::sort(times.begin(),times.end());
        auto& t=times.size()>=10?times:starts;
        if(t.size()<10)return;
        std::vector<double> intervals;
        for(size_t i=6;i<t.size();i++)intervals.push_back((t[i]-t[i-1])*1000.);
        std::sort(intervals.begin(),intervals.end());
        auto q=[&](double x){return intervals[size_t((intervals.size()-1)*x)];};
        out<<t.size()<<(times.size()>=10?" presentation callbacks. Display intervals p50 ":" draw callbacks. Positive display timestamps unavailable. Draw intervals p50 ")<<q(.50)<<" ms, p95 "<<q(.95)<<" ms, p99 "<<q(.99)<<" ms, peak "<<q(1)<<" ms.\n";
        if(paceStation==Location::Count)return;
        std::sort(history.begin(),history.end());
        std::ofstream csv(smokePath/"presentation.csv");
        csv<<"sample_s,presented_s\n"<<std::setprecision(16);
        std::vector<double> lag;
        for(auto [sample,d]:history){
            csv<<sample<<','<<d<<"\n";
            if(sample>=starts[std::min(size_t(6),starts.size()-1)]&&d>=sample)lag.push_back((d-sample)*1000.);
        }
        if(lag.size()<10)return;
        std::sort(lag.begin(),lag.end());
        auto over=std::count_if(intervals.begin(),intervals.end(),[](double ms){return ms>20.;});
        out<<"\n"<<(timedPace?"Timed":"Immediate")<<" presentation. Sample to reported presentation p50 "
           <<lag[(lag.size()-1)/2]<<" ms, p95 "<<lag[size_t(.95*(lag.size()-1))]<<" ms. "
           <<over<<" of "<<intervals.size()<<" display intervals exceeded 20 ms. Excludes hardware input and scanout.\n";
    }
};
fs::path storage(){
    if(!smokePath.empty())return smokePath/"state";
    NSURL* dir=[NSFileManager.defaultManager URLsForDirectory:NSApplicationSupportDirectory inDomains:NSUserDomainMask].firstObject;
    if(!dir)return fs::path(NSHomeDirectory().fileSystemRepresentation)/"Library/Application Support/Proving Ground";
    return fs::path(dir.fileSystemRepresentation)/"Proving Ground";
}
fs::path shaderFile(){
#if PG_BAKED_SHADERS
    NSURL* path=[NSBundle.mainBundle URLForResource:@"road" withExtension:@"metallib"];
    if(!path)throw std::runtime_error("Missing Resources/road.metallib");
#else
    NSURL* path=[NSBundle.mainBundle URLForResource:@"road" withExtension:@"metal"];
    if(!path)throw std::runtime_error("Missing Resources/road.metal");
#endif
    return fs::path(path.fileSystemRepresentation);
}
void failure(std::string details){
    std::cerr<<details<<"\n";exitCode=1;
    if(smokePath.empty()){
        NSAlert* error=[NSAlert new];error.messageText=@"Proving Ground couldn’t start the renderer";
        error.informativeText=[NSString stringWithUTF8String:details.c_str()];
        [error runModal];
    }else std::ofstream(smokePath/"error.txt")<<details;
    [NSApp terminate:nil];
}
}
@interface PGCanvas : MTKView <MTKViewDelegate>
- (void)start:(NSWindow*)window;
- (void)focus:(BOOL)value;
- (void)command:(Key)key;
- (void)closeGame;
- (BOOL)deferTermination;
- (void)fullscreenTransition:(BOOL)busy;
@end
@implementation PGCanvas {
    PGLaunchView* _openingView;
    std::shared_ptr<Opening> _opening;
    LaunchTimes _loadTimes;
    NSTimer* _poll;
    bool _closed,_replyAfterLoad,_fullscreenDuringLaunch;
    std::unique_ptr<Pilot> _pilot;
    std::unique_ptr<Renderer> _render;
    std::unique_ptr<Devices> _devices;
    std::shared_ptr<PresentationTimes> _presentation;
    std::shared_ptr<DisplayHistory> _history;
    Cadence _cadence;
    bool _timed;
    std::unique_ptr<DriveCheck> _pace;
    NSTrackingArea* _tracking;
    dispatch_source_t _heartbeat,_development;
    id<MTLTexture> _preview;
    int _passiveFrames;
    DriveClock _clock;
    double _last;
    double _scroll;
    double _pausedAt;
    bool _smoke,_saved,_changingMode;
    NSInteger _rateApplied,_limitApplied;
    int _number,_timerDraws,_archivePhase,_saveChecks,_testChecks,_dayChecks,_pairChecks,_apronChecks,_logChecks,_laneChecks,_highlightChecks;
    int _flightTicks,_photoChecks,_stopTick,_movieChecks,_tireChecks,_retryChecks,_bindingChecks,_lessonChecks,_tourChecks,_directionsChecks,_rearChecks;
    uint64_t _stageHash;
    double _maxSpeed,_maxTurn,_afterStop;
    size_t _pauses;
    int _viewChecks,_graphChecks,_lowWidth,_highWidth,_lowSamples,_highSamples;
    uint64_t _pauseHash;
}
- (BOOL)acceptsFirstResponder{return YES;}
- (BOOL)becomeFirstResponder{return YES;}
- (BOOL)acceptsFirstMouse:(NSEvent*)e{(void)e;return YES;}
- (void)start:(NSWindow*)window{
    _loadTimes.start=CACurrentMediaTime();
    self.paused=YES;
    self.framebufferOnly=YES;
    self.colorPixelFormat=MTLPixelFormatBGRA8Unorm;
    self.preferredFramesPerSecond=60;
    self.autoResizeDrawable=NO;
    self.enableSetNeedsDisplay=NO;
    self.delegate=self;
    _smoke=!smokePath.empty();
    if(_smoke){
        _presentation=std::make_shared<PresentationTimes>();
        _presentation->times.reserve(500);
        if(checkBoot==BootCheck::None){std::error_code e;fs::remove(storage()/"driver.cfg",e);}
    }
    if(!self.device)throw std::runtime_error("This Mac does not have a Metal device.");
    _openingView=[[PGLaunchView alloc] initWithFrame:self.bounds];
    // Keep the Metal view detached until it can submit its first frame.
    window.contentView=_openingView;
    _loadTimes.illustrated=CACurrentMediaTime();
    [self beginLoad];
}
- (void)beginLoad{
    auto device=self.device;
    auto shader=shaderFile(),dir=storage();
    _loadTimes.resumed=CACurrentMediaTime();
    _opening=std::make_shared<Opening>();
    auto state=_opening;
    NSThread* job=[[NSThread alloc] initWithBlock:^{
        @autoreleasepool{
            state->load(device,shader,dir);
            dispatch_async(dispatch_get_main_queue(),^{[self finishLoad];});
        }
    }];
    job.name=@"Build proving ground";
    job.qualityOfService=NSQualityOfServiceUserInitiated;
    job.stackSize=8*1024*1024;
    [job start];
    __weak PGCanvas* weak=self;
    _poll=[NSTimer timerWithTimeInterval:1./30. repeats:YES block:^(NSTimer* timer){
        PGCanvas* view=weak;
        if(!view||!view->_opening){[timer invalidate];return;}
        [view progress];
    }];
    [NSRunLoop.mainRunLoop addTimer:_poll forMode:NSRunLoopCommonModes];
}
- (void)progress{
    _loadTimes.pulse();
    ScenePrep::Step now=_opening->prep.stage.load();
    if(_openingView.step!=now)_openingView.step=now;
    if(checkBoot!=BootCheck::None&&!_closed){
        if(_loadTimes.turns==1&&checkBoot==BootCheck::Start){
            // Exercise a live resize and attempts to start a drive while
            // the front end still belongs to the loading view.
            NSSize size=_openingView.bounds.size;size.width=std::max(960.,size.width-48.);
            [_openingView.window setContentSize:size];
            [self command:Key::Map];[self syntheticKey:13 down:YES];[self syntheticKey:13 down:NO];
        }
        if(_loadTimes.turns==4){
            if(checkBoot==BootCheck::Close)[_openingView.window performClose:nil];
            if(checkBoot==BootCheck::Quit)[NSApp terminate:nil];
        }
    }
}
- (BOOL)deferTermination{
    if(!_opening)return NO;
    _replyAfterLoad=YES;
    [self closeGame];
    [_openingView.window orderOut:nil];
    return YES;
}
- (void)finishLoad{
    [_poll invalidate];_poll=nil;
    auto state=std::move(_opening);
    if(!_closed)_loadTimes.pulse();
    _loadTimes.loaded=CACurrentMediaTime();
    _loadTimes.worker=state->worker;
    _loadTimes.stamps=state->prep.stamps;
    if(_closed){
        if(_smoke){
            bool ok=_loadTimes.report(_openingView,true,!!(_render||_devices||_pilot),state->prep.cancelled.load());
            std::ofstream(smokePath/"window.md")<<(ok?"PASS\n":"FAIL\n");
            if(!ok)exitCode=1;
        }
        if(_replyAfterLoad)[NSApp replyToApplicationShouldTerminate:YES];
        return;
    }
    if(!state->failure.empty()){failure(state->failure);return;}
    try{
        _openingView.step=ScenePrep::Ready;
        auto window=_openingView.window;
        self.frame=_openingView.bounds;
        window.contentView=self;
        [self addSubview:_openingView];
        [window makeFirstResponder:self];
        _render=std::move(state->render);
        _pilot=std::move(state->pilot);
        _devices=std::make_unique<Devices>();
        if(_fullscreenDuringLaunch)_pilot->config.video.full=(self.window.styleMask&NSWindowStyleMaskFullScreen)!=0;
        [self startGame];
    }catch(std::exception& e){failure(e.what());}
}
- (void)firstDraw{
    if(!_openingView||_closed)return;
    BOOL valid=YES;
    if(_smoke){
        valid=_loadTimes.report(_openingView,false,!!(_render&&_devices&&_pilot));
        if(!valid)exitCode=1;
    }
    [_openingView removeFromSuperview];_openingView=nil;
    if(checkBoot!=BootCheck::None){
        self.paused=YES;
        bool clean=_pilot->screen==Screen::Home&&_pilot->game.run.size()==0;
        if(!valid||checkBoot!=BootCheck::Start||!clean)exitCode=1;
        std::ofstream(smokePath/"window.md")<<(exitCode?"FAIL\n":"PASS\n");
        dispatch_async(dispatch_get_main_queue(),^{[NSApp terminate:nil];});
    }
}
- (void)startGame{
    [self sizeGame];
    if(_smoke){_pilot->config.mute=true;_pilot->config.view=0;}
    if(paceStation!=Location::Count){
        _pace=std::make_unique<DriveCheck>(paceStation);
        _pace->startCar(*_pilot);
        _pilot->config.video.timed=timedPace;
    }
    _last=_smoke?CACurrentMediaTime():0;
    self.paused=NO;
    if(!_smoke&&!self.window.isKeyWindow)[self focus:NO];
    if(_smoke){
        // Display links can stop when the test window is occluded or the
        // display sleeps. Exercise the same MTKView and NSWindow without
        // waking a display or taking keyboard focus from another process.
        [NSTimer scheduledTimerWithTimeInterval:1./60. repeats:YES block:^(NSTimer* timer){
            if(self.paused){[timer invalidate];return;}
            double elapsed=CACurrentMediaTime()-self->_last;
            if(elapsed>(self->_timerDraws?.014:.10)){
                ++self->_timerDraws;
                [self draw];
            }
        }];
    }
}
- (void)stopHeartbeat{
    if(_heartbeat){dispatch_source_cancel(_heartbeat);_heartbeat=nil;}
}
- (void)advance:(double)now timer:(BOOL)timer{
    auto& p=*_pilot;
    double elapsed=_clock.consume(now);
    if(_pace)_pace->advance(p,elapsed,timer);
    else{
        _devices->poll(p);
        p.tick(elapsed,p.screen==Screen::Drive);
    }
    _devices->feedback(p);
}
- (void)heartbeat{
    @autoreleasepool{
        if(!_heartbeat)return;
        double now=CACurrentMediaTime();
        if(self.paused||!_pilot->active||!_pilot->needsHeartbeat()||now-_clock.drawn>=.10){
            [self stopHeartbeat];return;
        }
        if(!_clock.heartbeat(now))return;
        try{
            [self advance:now timer:YES];
            if(!_pilot->needsHeartbeat())[self stopHeartbeat];
        }catch(std::exception& e){[self stopHeartbeat];self.paused=YES;failure(e.what());}
    }
}
- (void)startHeartbeat{
    if(_heartbeat||self.paused||!_pilot->active||(_smoke&&!_pace))return;
    _heartbeat=dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER,0,0,dispatch_get_main_queue());
    __weak PGCanvas* canvas=self;
    dispatch_source_set_event_handler(_heartbeat,^{[canvas heartbeat];});
    uint64_t interval=uint64_t(NSEC_PER_SEC*DriveClock::period);
    dispatch_source_set_timer(_heartbeat,dispatch_time(DISPATCH_TIME_NOW,interval),interval,interval/40);
    dispatch_activate(_heartbeat);
}
// A paused or covered MTKView cannot supply drawable textures reliably.
// A pending photo/clip owns the camera until it restores the drive. While
// inactive finish only that job on the same thread, without polling input
// or resuming physics. The print surface retains its full export size.
- (void)endDevelopment{
    if(_development){dispatch_source_cancel(_development);_development=nil;}
    _preview=nil;
}
- (void)develop{
    @autoreleasepool{
        if(!_development||!_pilot||!_render)return;
        auto& p=*_pilot;
        if(p.active||p.screen!=Screen::Photo){[self endDevelopment];return;}
        auto& m=p.photo;
        try{
            m.update(p);
            if(m.printing&&!m.writing&&m.step<m.samples()){
                if(!_preview){
                    auto spec=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
                              width:256 height:144 mipmapped:NO];
                    spec.storageMode=MTLStorageModePrivate;
                    spec.usage=MTLTextureUsageRenderTarget;
                    _preview=[self.device newTextureWithDescriptor:spec];
                    if(!_preview)throw std::runtime_error("No offscreen preview texture");
                }
                auto f=p.frame(16./9.);f.hud=false;
                _render->render(p.game,f,_preview,nil,false);
                m.complete(p,*_render,f);
                ++_passiveFrames;
            }
        }catch(const std::exception& e){
            NSLog(@"Export interrupted: %s",e.what());
            m.cancel();m.message("Exposure failed. Try a smaller image size.",p.time);
        }
        if(!m.printing){
            [self endDevelopment];
            if(_smoke)p.focus(true);
        }
    }
}
- (void)startDevelopment{
    if(_development||!_pilot||_pilot->screen!=Screen::Photo||!_pilot->photo.printing)return;
    _development=dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER,0,0,dispatch_get_main_queue());
    __weak PGCanvas* canvas=self;
    dispatch_source_set_event_handler(_development,^{[canvas develop];});
    uint64_t interval=NSEC_PER_SEC/60;
    dispatch_source_set_timer(_development,dispatch_time(DISPATCH_TIME_NOW,0),interval,interval/8);
    dispatch_activate(_development);
}
- (void)closeGame{
    _closed=true;
    [_poll invalidate];_poll=nil;
    if(_opening&&!_opening->prep.cancelled.exchange(true))_loadTimes.closed=CACurrentMediaTime();
    [self endDevelopment];
    [self stopHeartbeat];
    self.paused=YES;
    if(_pilot)_pilot->photo.finish();
    if(_pilot&&!_smoke&&!_saved){_pilot->finishTransfer();_pilot->savePreferences();_saved=true;}
    if(_devices)_devices->suspend();
}
- (void)sizeGame{
    if(!self.window)return;
    NSSize native=[self convertSizeToBacking:self.bounds.size];
    if(native.width<10||native.height<10)return;
    if(!_pilot)return;
    const auto& prefs=_pilot->config.video;
    auto [w,h]=prefs.drawableSize(native.width,native.height);
    _limitApplied=prefs.resolution;
    if(w!=self.drawableSize.width||h!=self.drawableSize.height)self.drawableSize=CGSizeMake(w,h);
}
- (void)fullscreenTransition:(BOOL)busy{
    _changingMode=busy;
    if(!_pilot)_fullscreenDuringLaunch=true;
    if(!_pilot||busy)return;
    // Keep the green window button and the menu shortcut in sync with
    // the in-game setting, including a failed macOS transition.
    _pilot->config.video.full=(self.window.styleMask&NSWindowStyleMaskFullScreen)!=0;
    [self sizeGame];
}
- (void)updateDisplay{
    const auto& prefs=_pilot->config.video;
    if(_limitApplied!=prefs.resolution)[self sizeGame];
    if(_timed!=prefs.timed||_rateApplied!=prefs.fps()){
        _timed=prefs.timed;_cadence={};_history.reset();_pilot->shownTimes={};
    }
    if(_rateApplied!=prefs.fps()){
        self.preferredFramesPerSecond=prefs.fps();_rateApplied=prefs.fps();
    }
    bool full=(self.window.styleMask&NSWindowStyleMaskFullScreen)!=0;
    if(!_smoke&&!_changingMode&&self.window.isKeyWindow&&full!=prefs.full){
        _changingMode=true;
        dispatch_async(dispatch_get_main_queue(),^{
            if(self.window&&_changingMode)[self.window toggleFullScreen:nil];
        });
    }
}
- (void)setFrameSize:(NSSize)size{
    [super setFrameSize:size];
    if(_pilot)[self sizeGame];
}
- (void)viewDidChangeBackingProperties{
    [super viewDidChangeBackingProperties];
    if(_pilot)[self sizeGame];
}
- (void)mtkView:(MTKView*)v drawableSizeWillChange:(CGSize)size{(void)v;(void)size;}
- (void)updateTrackingAreas{
    if(_tracking)[self removeTrackingArea:_tracking];
    [super updateTrackingAreas];
    _tracking=[[NSTrackingArea alloc]initWithRect:NSZeroRect options:NSTrackingMouseMoved|NSTrackingActiveInKeyWindow|NSTrackingInVisibleRect owner:self userInfo:nil];
    [self addTrackingArea:_tracking];
}
- (NSPoint)mousePosition:(NSEvent*)event{
    NSPoint pos=[self convertPoint:event.locationInWindow fromView:nil];
    return NSMakePoint(pos.x*_pilot->width/self.bounds.size.width,(self.bounds.size.height-pos.y)*_pilot->height/self.bounds.size.height);
}
- (void)mouseDown:(NSEvent*)event{
    if(!_pilot)return;
    _pilot->padGuide=false;
    NSPoint pos=[self mousePosition:event];_pilot->mouse(pos.x,pos.y,1);
}
- (void)rightMouseDown:(NSEvent*)event{
    if(!_pilot||_pilot->screen!=Screen::Photo){[super rightMouseDown:event];return;}
    _pilot->padGuide=false;
    NSPoint pos=[self mousePosition:event];_pilot->mouse(pos.x,pos.y,2);
}
- (void)rightMouseUp:(NSEvent*)event{
    if(!_pilot||_pilot->screen!=Screen::Photo){[super rightMouseUp:event];return;}
    _pilot->release();
}
- (void)rightMouseDragged:(NSEvent*)event{
    if(!_pilot||_pilot->screen!=Screen::Photo){[super rightMouseDragged:event];return;}
    [self mouseDragged:event];
}
- (void)mouseMoved:(NSEvent*)event{
    if(!_pilot)return;NSPoint pos=[self mousePosition:event];_pilot->mouse(pos.x,pos.y);
}
- (void)mouseUp:(NSEvent*)event{(void)event;if(_pilot)_pilot->release();}
- (void)mouseDragged:(NSEvent*)event{
    if(!_pilot)return;NSPoint pos=[self mousePosition:event];_pilot->drag(pos.x,pos.y,event.deltaX,event.deltaY);
}
- (void)scrollWheel:(NSEvent*)event{
    if(!_pilot)return;
    _pilot->padGuide=false;
    double value=event.scrollingDeltaY*(event.hasPreciseScrollingDeltas?.07:1.);
    if(_pilot->screen==Screen::Stations||_pilot->screen==Screen::Repeat||_pilot->picker.active()){
        _scroll+=value;
        while(abs(_scroll)>=1){int s=pg::sign(_scroll);_scroll-=s;_pilot->scroll(s);}
    }else _pilot->scroll(value);
}
- (void)keyDown:(NSEvent*)event{
    if(event.modifierFlags&(NSEventModifierFlagCommand|NSEventModifierFlagControl)){[super keyDown:event];return;}
    if(_pilot){
        _pilot->padGuide=false;
        _pilot->bindings.physical(*_pilot,event.keyCode,true,event.isARepeat);
    }
}
- (void)keyUp:(NSEvent*)event{if(_pilot)_pilot->bindings.physical(*_pilot,event.keyCode,false,false);}
- (void)cancelOperation:(id)sender{(void)sender;if(_pilot)_pilot->tap(Key::Back);}
- (void)command:(Key)key{if(_pilot)_pilot->tap(key);}
- (void)focus:(BOOL)value{
    if(!_pilot||_smoke||_closed)return;
    [self stopHeartbeat];_clock={};_cadence={};_history.reset();
    _pilot->shownTimes={};_pilot->focus(value);_last=0;
    if(!value){_devices->suspend();[self startDevelopment];}
    else [self endDevelopment];
    self.paused=!value;
}
- (void)syntheticKey:(unsigned short)code down:(BOOL)down{
    auto window=self.window?self.window:_openingView.window;
    NSEvent* event=[NSEvent keyEventWithType:down?NSEventTypeKeyDown:NSEventTypeKeyUp
             location:NSZeroPoint modifierFlags:0 timestamp:NSProcessInfo.processInfo.systemUptime
             windowNumber:window.windowNumber context:nil characters:@" " charactersIgnoringModifiers:@" " isARepeat:NO keyCode:code];
    [window sendEvent:event];
}
- (void)smokeInput{
    auto tap=[&](int code){[self syntheticKey:code down:YES];[self syntheticKey:code down:NO];};
    auto& p=*_pilot;
    if(_number==8)[self syntheticKey:13 down:YES];
    if(_number==38)[self syntheticKey:0 down:YES];
    if(_number==51)[self syntheticKey:0 down:NO];
    if(_number==72||_number==109||_number==146){tap(8);_viewChecks|=1<<p.config.view;}
    if(_number==170){[self syntheticKey:13 down:NO];[self syntheticKey:1 down:YES];}
    if(_number==181){tap(53);_pauseHash=p.game.car.hash();}
    if(_number==187){
        if(p.screen==Screen::Pause&&p.game.car.hash()==_pauseHash)_pauses++;
        tap(53);
    }
    if(_number==260){
        _afterStop=p.game.car.speed();[self syntheticKey:1 down:NO];tap(15);
    }
    if(_number==261){
        tap(46);
        if(p.navigator.available(p))_directionsChecks|=1;
        _stageHash=p.game.car.hash();
        tap(125);tap(31);
    }
    if(_number==262){
        if(p.navigator.planning&&p.navigator.preview.valid())_directionsChecks|=2;
        tap(15);tap(36);
        if(p.navigator.active()&&!p.navigator.current.marks&&p.game.car.hash()==_stageHash)_directionsChecks|=4;
    }
    if(_number==265){
        if(p.screen==Screen::Drive&&p.navigator.active()&&p.navigator.fix.metres>50.)_directionsChecks|=8;
        tap(46);tap(31);
    }
    if(_number==266){
        tap(49);
        if(p.screen==Screen::Drive&&!p.navigator.active())_directionsChecks|=16;
    }
    if(_number==267)tap(46);
    // The map remembers the Dry straight selected for the route above.
    if(_number==270)tap(36);
    if(_number==271){
        tap(5);
        if(p.game.gear<0&&p.parkingInset())_rearChecks|=1;
    }
    if(_number==272){
        if(_render->stats().rearPixels>0)_rearChecks|=2;
        tap(19);
    }
    if(_number==273){
        auto v=_render->stats();
        if(p.config.view==1&&!p.parkingInset()&&v.rearPixels>0)_rearChecks|=4;
        if((v.mirrorMask&3)==3)_rearChecks|=8;
        tap(5);
    }
    if(_number==274){
        if(p.game.gear>0&&!_render->stats().rearPixels)_rearChecks|=16;
        tap(21);
    }
    if(_number==275)tap(34);
    if(_number==276){
        if(p.screen==Screen::Inspect&&!p.tires.active)_tireChecks|=1;
        tap(15);
    }
    if(_number==277){
        if(p.tires.showing(p)&&p.tires.cutaway)_tireChecks|=2;
        tap(124);tap(124); // Tread slip
    }
    if(_number==278){
        if(p.tires.page==tires::Page::Slip)_tireChecks|=4;
        tap(34);
    }
    if(_number==279){
        if(p.screen==Screen::Drive&&p.tires.showing(p))_tireChecks|=8;
        tap(9);tap(34); // Standard cameras, inspect again
    }
    if(_number==280){
        if(p.screen==Screen::Inspect&&!p.tires.active)_tireChecks|=16;
        tap(49);
    }
    if(_number==284){tap(34);tap(53);}
    if(_number==287){
        _pauseHash=p.game.car.hash();tap(35);tap(48); // P, Tab
    }
    if(_number==290){tap(30);tap(5);} // Next group, largest excursion
    if(_number==292){
        if(p.screen==Screen::Replay&&p.plot.open&&p.plot.group==telemetry::Travel&&
           p.game.playHead==p.plot.peak&&!p.game.playing)_graphChecks|=1;
        tap(9);tap(47); // Pin, advance 2 ms
    }
    if(_number==294){
        if(p.plot.pin==p.plot.peak&&p.game.playHead==min(p.game.run.size(),p.plot.pin+1)&&
           p.game.car.hash()==_pauseHash)_graphChecks|=2;
        tap(48);tap(35);tap(53); // Close, return, pause
    }
    if(_number==296){
        tap(31);tap(33);tap(33); // Setup > Graphics
        tap(123);tap(123);tap(49); // High to Low, preview
    }
    if(_number==301){
        auto v=_render->stats();_lowWidth=v.width;_lowSamples=v.msaa;
        if(p.fullPreview&&p.picture()&&p.config.video.preset()==0&&v.msaa==1)_graphChecks|=4;
        tap(49);tap(15); // Leave preview and restore defaults
    }
    if(_number==306){
        auto v=_render->stats();_highWidth=v.width;_highSamples=v.msaa;
        if(p.page==6&&p.config.video.preset()==2&&v.width>_lowWidth&&v.msaa>=_lowSamples)_graphChecks|=8;
        tap(30);
        for(int i=0;i<6;i++)tap(125);
        tap(124); // Display > performance monitor
    }
    if(_number==310){
        if(p.page==7&&p.config.video.monitor==1)_graphChecks|=16;
        tap(123);tap(53);
    }
    // Let file workers finish naturally. Keep drawing their progress
    // screens without timing the checks by the speed of the disk.
    if(_number<312||p.shelf.busy()||p.experiment.running())return;
    if(_archivePhase==0){
        tap(40); // Quick save
    }else if(_archivePhase==1){
        tap(97); // F6
        if(p.screen==Screen::Library&&p.shelf.entries[0].steps==p.game.run.size())_saveChecks|=1;
        p.cursor=0;
    }else if(_archivePhase==3){
        tap(9); // Compare
    }else if(_archivePhase==5){
        if(p.screen==Screen::Replay&&p.plot.open&&p.game.match.drive&&p.game.match.drive->finalHash()==_pauseHash)
            _saveChecks|=2;
        tap(53);
    }else if(_archivePhase==6){
        if(p.screen==Screen::Library&&!p.shelf.watching()&&p.game.car.hash()==_pauseHash)_saveChecks|=4;
        tap(53);
    }else if(_archivePhase==7){
        tap(35);tap(13); // Replay, then What if?
        if(p.screen==Screen::Repeat&&p.experiment.source.fresh)_testChecks|=1;
    }else if(_archivePhase==9){
        tap(126);tap(36); // Select ABS and run the test.
    }else if(_archivePhase==11){
        if(p.screen==Screen::Repeat&&p.experiment.ready()&&p.experiment.request.factor==variation::ABS&&
           p.experiment.job->result.original==_pauseHash){
            _testChecks|=2;
            tap(36);
        }
    }else if(_archivePhase==13){
        if(p.screen==Screen::Replay&&p.experiment.watching()&&p.plot.open&&p.game.match.drive&&
           p.game.playHead==p.experiment.job->result.focus.tick){
            _testChecks|=4;
            if(p.paired()&&_render->stats().views==2&&p.experiment.job->original->playHead==p.game.playHead)
                _pairChecks|=1;
            tap(16); // Overlay the original as a ghost.
        }
    }else if(_archivePhase==15){
        if(!p.paired()&&_render->stats().views==1&&p.game.ghostOn)_pairChecks|=2;
        tap(16);
    }else if(_archivePhase==17){
        if(!p.paired()&&_render->stats().views==1&&!p.game.ghostOn)_pairChecks|=4;
        tap(47);tap(16);tap(49); // One step, rejoin, play.
    }else if(_archivePhase==23){
        if(p.paired()&&_render->stats().views==2&&p.game.playHead==p.experiment.job->original->playHead){
            auto control=std::make_unique<Car>();
            p.game.match.drive->seek(*control,p.game.savedTick());
            if(p.experiment.job->original->shown().hash()==control->hash())_pairChecks|=8;
        }
        tap(48); // Both cameras without the graph.
    }else if(_archivePhase==26){
        if(p.paired()&&!p.plot.open&&_render->stats().views==2)_pairChecks|=16;
        tap(53);
    }else if(_archivePhase==27){
        tap(53);
        if(p.screen==Screen::Replay&&!p.experiment.watching()&&p.game.car.hash()==_pauseHash){
            _testChecks|=8;
            tap(35);tap(53); // Back to the car, then Pause before the next tick.
        }
    }else if(_archivePhase==28){
        tap(46);tap(124);tap(124);tap(47); // Station entry at 11 km/h
    }else if(_archivePhase==30){
        bool fixed=p.screen==Screen::Stations&&p.entrySpeed()==11;
        tap(53);
        if(fixed&&p.screen==Screen::Pause&&!p.game.entryKmh&&p.game.car.hash()==_pauseHash)_testChecks|=16;
    }else if(_archivePhase==31){
        if(p.screen==Screen::Pause&&p.game.loc==Location::Straight&&p.xray)_dayChecks|=1;
        tap(38);tap(49);tap(125);tap(125);
    }else if(_archivePhase==33){
        if(p.screen==Screen::Events&&p.showDays&&p.dayRow==2&&p.game.car.hash()==_pauseHash)_dayChecks|=2;
        tap(53);
        if(p.screen==Screen::Pause&&p.game.car.hash()==_pauseHash)_dayChecks|=4;
        tap(38);tap(49);tap(36);
    }else if(_archivePhase==35){
        if(p.screen==Screen::Drive&&p.game.onDay()&&p.game.day.id==2&&p.game.day.stage()==0&&
           p.game.car.spec.road.air==-8.&&p.game.run.size()==0)_dayChecks|=8;
        tap(15);tap(53);
    }else if(_archivePhase==37){
        if(p.screen==Screen::Pause&&p.game.onDay()&&p.game.progress.resetCount==1&&
           p.game.run.size()==0&&p.game.car.hash()==p.game.day.start->hash())_dayChecks|=16;
    }
    if(_archivePhase==38){
        tap(21);tap(125);tap(125); // 4, down twice to Spot kick
        if(p.canAim()&&p.flying&&stations[p.station].loc==Location::Kick)_apronChecks|=1;
        for(int i=0;i<12;i++)tap(2); // D rotates the run-up to the right.
    }else if(_archivePhase==40){
        if(p.shotAngle()==-12)_apronChecks|=2;
        tap(36);
    }else if(_archivePhase>40&&_archivePhase<780){
        auto& round=p.game.round;
        if(p.screen==Screen::Drive&&round.id==int(apron::Event::Kick)&&p.game.launchAngle==-12){
            if(_render->stats().insetWidth>0&&round.first>=0)_apronChecks|=4;
            if(round.age()>=.20&&!p.held[int(Key::S)])[self syntheticKey:1 down:YES];
            if(round.done()){
                [self syntheticKey:1 down:NO];
                apron::Book read;
                if(round.finished()&&round.value<=.5&&round.persisted&&read.load(p.game.data)&&
                   read.best[round.id]==p.game.arcade.best[round.id])_apronChecks|=8;
                _archivePhase=780;
                tap(15);tap(53);
            }
        }
    }else if(_archivePhase==782){
        if(!p.game.car.state.markers.count&&p.game.round.first<0&&
           p.game.launchAngle==-12&&p.game.car.state.tick==0)_apronChecks|=16;
        _pauseHash=p.game.car.hash();tap(26); // Driver log
    }else if(_archivePhase==784){
        auto score=logbook::read(p.game,{logbook::apronPage,int(apron::Event::Kick)});
        if(p.screen==Screen::Log&&score.complete&&score.gold())_logChecks|=1;
        tap(123);tap(123);tap(123);tap(123); // Precision back to The Apron
        tap(125);tap(125);
    }else if(_archivePhase==786){
        if(p.screen==Screen::Log&&p.logPage==logbook::apronPage&&p.cursor==2)_logChecks|=2;
        tap(36);
    }else if(_archivePhase==788){
        if(p.screen==Screen::Stations&&stations[p.station].loc==Location::Kick&&p.shotAngle()==0)_logChecks|=4;
        tap(53);
    }else if(_archivePhase==790){
        if(p.screen==Screen::Log&&p.logPage==logbook::apronPage&&p.cursor==2)_logChecks|=8;
        tap(25);
        if(p.screen==Screen::Highlights&&p.album.parent==Screen::Log)_highlightChecks|=1;
    }else if(_archivePhase==791){
        for(int i=0;i<highlights::Count&&p.album.choice!=highlights::Float;++i)tap(125);
        if(p.album.choice==highlights::Float)_highlightChecks|=2;
        tap(36);
        if(p.screen==Screen::Stations&&stations[p.station].loc==Location::Weightless&&p.entrySpeed()==131)_highlightChecks|=4;
        tap(53);
        if(p.screen==Screen::Highlights&&p.album.choice==highlights::Float)_highlightChecks|=8;
        tap(53);
        if(p.screen==Screen::Log&&p.cursor==2&&p.game.car.hash()==_pauseHash)_highlightChecks|=16;
        tap(53);
    }else if(_archivePhase==792){
        if(p.screen==Screen::Pause&&p.game.car.hash()==_pauseHash&&p.game.launchAngle==-12)_logChecks|=16;
        tap(28); // Build a lane
    }else if(_archivePhase==794){
        if(p.building()&&p.editor.preview)_laneChecks|=1;
        tap(124);tap(124);tap(124);tap(2);tap(49); // Jump, second bay, copy
        if(p.editor.draft.plan.track.bays[2].level==2)_laneChecks|=2;
        tap(6); // Undo
    }else if(_archivePhase==796){
        if(p.editor.draft.plan==builder::preset(3)&&p.game.car.hash()==_pauseHash)_laneChecks|=4;
        tap(36);
    }else if(_archivePhase>796&&_archivePhase<1400){
        auto& m=p.game.passage;
        if(p.onLane()&&m.state==builder::Pass::Completed){
            _flightTicks=m.total.air;
            if(_flightTicks>=140&&m.peakSection>=1&&m.total.peak>16000.)_laneChecks|=8;
            _pauseHash=p.game.car.hash();_stopTick=p.game.run.size();tap(53);tap(98);
            _archivePhase=1400;
        }
    }else if(_archivePhase==1402){
        if(p.screen==Screen::Photo&&p.photo.tick==_stopTick&&p.photo.stage&&
           p.photo.stage->car.hash()==_pauseHash)_photoChecks|=1;
        tap(124);tap(124);tap(43); // Follow the car one tick earlier
    }else if(_archivePhase==1404){
        if(p.photo.setup.speed==5&&p.photo.tick==_stopTick-1)_photoChecks|=2;
        tap(48);tap(48); // Output
        tap(125);tap(123);tap(123);tap(125);tap(123); // 1920 × 1080 at 16 samples
        tap(36);
    }else if(_archivePhase>1404&&_archivePhase<1660){
        if(p.photo.printing){
            if(p.photo.step>=4&&p.game.car.hash()==_pauseHash)_photoChecks|=4;
        }else if(p.screen==Screen::Photo){
            auto& file=p.photo.saved;
            if(!file.empty()&&fs::is_regular_file(file)){
                auto img=[NSBitmapImageRep imageRepWithData:[NSData dataWithContentsOfFile:[NSString stringWithUTF8String:file.c_str()]]];
                if(img&&img.pixelsWide==1920&&img.pixelsHigh==1080)_photoChecks|=8;
            }
            tap(48);tap(123); // Clip, 2 seconds
            if(p.photo.clipPage()&&p.photo.span().frames==100)_movieChecks|=1;
            tap(32); // Preview
            _archivePhase=3000;
        }
    }else if(_archivePhase==3004){
        if(p.photo.film&&p.photo.film->preview()&&p.photo.tick<_stopTick-1)_movieChecks|=2;
        tap(32);tap(36); // Restore, then export
    }else if(_archivePhase==3008){
        if(p.photo.film&&p.photo.printing&&p.game.car.hash()==_pauseHash)_movieChecks|=4;
        tap(53);
    }else if(_archivePhase>3008&&_archivePhase<3160){
        if(!p.photo.film){
            if(!p.photo.printing&&p.photo.tick==_stopTick-1&&p.photo.saved.extension()==".png")_movieChecks|=8;
            tap(36);
            p.focus(false);[self startDevelopment];
            _archivePhase=3160;
        }
    }else if(_archivePhase>3160&&_archivePhase<3910){
        if(!p.photo.film){
            auto& file=p.photo.saved;
            if(file.extension()==".mp4"&&fs::is_regular_file(file)&&fs::file_size(file)>15000&&
               p.photo.tick==_stopTick-1&&_passiveFrames==100)_movieChecks|=16;
            tap(53);
            if(p.screen==Screen::Pause&&p.game.run.size()==_stopTick&&p.game.car.hash()==_pauseHash)_photoChecks|=16;
            _archivePhase=1660;tap(46);
        }
    }else if(_archivePhase==3160||_archivePhase>=3910){
        _archivePhase=2550; // Emit a failed check on a stalled encoder.
    }else if(_archivePhase==1662){
        if(p.building()&&p.editor.recent.n&&p.editor.recent.plans[0]==builder::preset(3)&&
           p.editor.draft.plan==builder::preset(3)&&!p.game.setup.road.track.enabled)_laneChecks|=16;
        tap(53);tap(51); // Back to Pause, open Retry point
    }else if(_archivePhase>=1663&&_archivePhase<1750){
        if(p.picker.active()&&p.picker.preview&&p.picker.chart){
            if(p.picker.position==_stopTick-1500&&p.game.car.hash()==_pauseHash)_retryChecks|=1;
            tap(47);tap(36); // One step later, use this point
            _archivePhase=1750;
        }
    }else if(_archivePhase>=1751&&_archivePhase<1840){
        if(p.game.retry&&p.awaitingStart()){
            if(p.screen==Screen::Drive&&p.game.run.size()==_stopTick-1499)_retryChecks|=2;
            _stageHash=p.game.car.hash();
            tap(36);
            _archivePhase=1840;
        }
    }else if(_archivePhase==1846){
        if(p.game.run.size()>_stopTick-1480&&p.game.car.hash()!=_stageHash)_retryChecks|=4;
        tap(15);
        if(p.game.retry&&p.awaitingStart()&&p.game.car.hash()==_stageHash)_retryChecks|=8;
        tap(53);tap(51);
    }else if(_archivePhase==1848){
        if(p.screen==Screen::Pause&&!p.game.retry&&p.game.run.size()==_stopTick&&p.game.car.hash()==_pauseHash)_retryChecks|=16;
        tap(31);
        for(int i=0;i<8&&p.page!=2;i++)tap(30);
        tap(49);
    }else if(_archivePhase==1850){
        if(p.bindings.open&&p.bindings.tab==1)_bindingChecks|=1;
        tap(36);tap(8); // Move accelerate from W to C
        if(!p.bindings.waiting&&p.bindings.edit.drivingKey(8)==Key::W&&
           p.bindings.edit.drivingKey(13)==Key::Camera)_bindingChecks|=2;
        tap(53);
    }else if(_archivePhase==1852){
        pg::art::controls::Layout cold;
        if(!p.bindings.open&&cold.load(p.game.data)&&cold==p.bindings.current&&cold.drivingKey(8)==Key::W)_bindingChecks|=4;
        tap(53);tap(15);
        auto before=p.config.view;
        tap(13); // W now changes camera
        if(p.screen==Screen::Drive&&p.config.view!=before&&!p.pressed(Key::W))_bindingChecks|=8;
        [self syntheticKey:8 down:YES];
    }else if(_archivePhase==1866){
        auto power=p.game.car.state.inputs.power;
        [self syntheticKey:8 down:NO];
        if(power>.15&&!p.pressed(Key::W))_bindingChecks|=16;
        tap(53);
    }else if(_archivePhase==1868){
        _pauseHash=p.game.car.hash();tap(38);
        for(int i=0;i<9&&p.book!=1;++i)tap(30);
        for(int i=0;i<5&&p.cursor;++i)tap(126);
        tap(5);
        if(p.screen==Screen::Coach&&p.lesson.id==0)_lessonChecks|=1;
    }else if(_archivePhase>1868&&_archivePhase<2400){
        auto& m=p.lesson;
        if(m.notes.complete()&&m.source){
            if(m.playing)tap(49);
            tap(8);tap(30);
            if(!m.playing&&m.view==1&&m.position>0)_lessonChecks|=2;
            _archivePhase=2400;
        }
    }else if(_archivePhase>2400&&_archivePhase<2550){
        auto& m=p.lesson;
        if(m.source&&m.display>0&&!m.seeking()){
            if(m.example->playHead==m.display&&m.example->reviewing)_lessonChecks|=4;
            tap(53);
            if(p.screen==Screen::Events&&p.game.car.hash()==_pauseHash)_lessonChecks|=8;
            tap(5);tap(15);
            if(p.screen==Screen::Drive&&p.game.chasing()&&p.awaitingStart()&&!p.game.run.size())_lessonChecks|=16;
            tap(53);_archivePhase=2550;
        }
    }
    // Exercise the bundled drives through the same window and key
    // events as a player. Run in an empty working directory in the
    // release check, so a missing resource cannot be masked by assets/.
    if(_archivePhase==2551){
        tap(16);
        auto& m=p.mountains;
        if(p.screen==Screen::Tour&&m.pace&&m.list&&m.list->path.is_absolute())_tourChecks|=1;
        tap(125);tap(125);tap(124);tap(124);
    }else if(_archivePhase==2553){
        tap(49);tap(30);
        auto& m=p.mountains;
        if(m.watch&&m.selected==12&&m.pace&&m.sector()==1)_tourChecks|=2;
    }else if(_archivePhase==2555){
        tap(15);
        if(p.awaitingStart()&&p.game.stage.practice==1&&p.game.loc==Location::Timber)_tourChecks|=4;
    }else if(_archivePhase==2557){
        if(!p.game.run.size())tap(36);
    }else if(_archivePhase==2561){
        if(p.game.coastingStart&&p.game.run.size()>20&&!p.game.opponent())_tourChecks|=8;
        tap(53);tap(16);tap(36);
        auto& g=p.game;
        if(p.screen==Screen::Drive&&g.stage.car&&g.stage.car->race.id==12&&
           g.stage.practice==-1&&g.car.spec.load.ballast==150.)_tourChecks|=16;
        tap(53);
    }
    if(++_archivePhase==2563){
        uint64_t audioCount=_devices->playback.status().buffers;
        bool ok=_maxSpeed>14&&_maxTurn>.04&&_afterStop<_maxSpeed*.66&&_viewChecks==14&&_pauses>0&&
            p.screen==Screen::Pause&&_directionsChecks==31&&_rearChecks==31&&_movieChecks==31&&_tireChecks==31&&_lessonChecks==31&&_tourChecks==31&&_bindingChecks==31&&_retryChecks==31&&_photoChecks==31&&_laneChecks==31&&_highlightChecks==31&&_logChecks==31&&_apronChecks==31&&_dayChecks==31&&_graphChecks==31&&_saveChecks==7&&_testChecks==31&&_pairChecks==31;
        std::ofstream out(smokePath/"window.md");
        out<<"# Native window\n\n"<<(ok?"PASS":"FAIL")<<"\n\n"
           <<"Views mask "<<_viewChecks<<", pause state preserved "<<_pauses<<", peak "<<_maxSpeed*3.6
           <<" km/h, after braking "<<_afterStop*3.6<<" km/h, peak steering "<<_maxTurn
           <<". Audio callback buffers (muted test) "<<audioCount<<".\n\n";
        out<<"Replay and graphics checks "<<_graphChecks<<"/31. Low scene "<<_lowWidth<<" px at "<<_lowSamples
           <<" sample(s), High "<<_highWidth<<" px at "<<_highSamples<<" sample(s).\n\n";
        out<<"Save, compare and restore checks "<<_saveChecks<<"/7.\n\n";
        out<<"Input repeat, comparison replay and station checks "<<_testChecks<<"/31.\n\n";
        out<<"Paired cameras, overlay, test only, synchronized playback and full view "<<_pairChecks<<"/31.\n\n";
        out<<"Test day selection, cancellation, cold start and retry "<<_dayChecks<<"/31.\n\n";
        out<<"Highlights, loop suggestion at 131 km/h, return to Driver log and untouched car "<<_highlightChecks<<"/31.\n\n";
        out<<"Driver log, earned medal, station brief, return and untouched car "<<_logChecks<<"/31.\n\n";
        out<<"Apron selection, angled start, live tracking camera, gold on disk and restaging "<<_apronChecks<<"/31.\n\n";
        out<<"Build, copy, undo, twin jumps and lane history "<<_laneChecks<<"/31. All tires airborne "
           <<_flightTicks*spec::tick<<" s.\n\n";
        out<<"Clip preview, cancellation and 100-frame MP4 "<<_movieChecks<<"/31. Background render passes "<<_passiveFrames<<".\n\n";
        out<<"Tire cutaway, slip vectors, drive and return "<<_tireChecks<<"/31.\n\n";
        out<<"Photo mode, previous tick, shutter, PNG and untouched drive "<<_photoChecks<<"/31.\n\n";
        out<<"Retry preview, exact tick, coast, retry and restore "<<_retryChecks<<"/31.\n\n";
        out<<"Key assignment, disk, swapped camera and accelerator "<<_bindingChecks<<"/31.\n\n";
        out<<"Mountain Tour bundle, watch, sector start, coast and loaded race "<<_tourChecks<<"/31.\n\n";
        out<<"Watch gold, camera, next cue, cancel, reopen and chase "<<_lessonChecks<<"/31.\n\n";
        out<<"Reverse, rear feed, cockpit screen, mirrors and drive "<<_rearChecks<<"/31.\n\n";
        out<<"Map, route preview, road arrows, same drive and clear "<<_directionsChecks<<"/31.\n\n";
        out<<"Additional test timer draw requests "<<_timerDraws<<".\n\n";
        _presentation->report(out);out.close();exitCode=ok?0:1;
        self.paused=YES;
        dispatch_async(dispatch_get_main_queue(),^{[NSApp terminate:nil];});
    }
}
- (void)drawInMTKView:(MTKView*)v{
    @autoreleasepool{
        if(!_pilot||!_render||self.paused||_development)return;
        try{
            [self updateDisplay];
            auto drawable=v.currentDrawable;
            if(!drawable)return;
            double current=CACurrentMediaTime();
            _last=current;
            auto& p=*_pilot;
            if(_smoke&&!_pace){
                [self smokeInput];
                if(_development)return;
                // The window check uses a deterministic 60 Hz input trace.
                p.tick(1./60.);
                _maxSpeed=max(_maxSpeed,p.game.car.speed());
                _maxTurn=max(_maxTurn,abs(p.game.car.state.inputs.steer));
                _devices->feedback(p);
            }else{
                [self advance:current timer:NO];
                if(p.needsHeartbeat()){
                    [self startHeartbeat];
                    if(p.screen==Screen::Drive&&!p.requestShot&&!p.quit&&_clock.defer(current,p.commands.size())){
                        if(_pace)++_pace->deferred;
                        return;
                    }
                }else [self stopHeartbeat];
                p.dt=_clock.draw(current);
            }
            if(_smoke){
                _presentation->starts.push_back(current);
                auto times=_presentation;
                [drawable addPresentedHandler:^(id<MTLDrawable> d){times->finish(current,d.presentedTime);}];
            }
            if(p.config.video.monitor==2){
                if(!_history)_history=std::make_shared<DisplayHistory>();
                auto history=_history;
                [drawable addPresentedHandler:^(id<MTLDrawable> d){history->finish(current,d.presentedTime);}];
                p.shownTimes=history->read(current);
            }else if(_history){_history.reset();p.shownTimes={};}
            auto tex=drawable.texture;int w=int(tex.width),h=int(tex.height);
            auto f=p.frame(double(w)/h);
            auto gpu=p.measureScene(f,w,h);
            p.present(*_render,w,h);
            if(_timed&&!f.still){
                f.earliestDisplay=_cadence.request(current,int(_rateApplied),int(self.window.screen.maximumFramesPerSecond),true);
            }
            if(f.still){
                try{
                    _render->render(p.game,f,tex,drawable,false);
                    p.photo.complete(p,*_render,f);
                }catch(const std::exception& e){
                    NSLog(@"Photo interrupted: %s",e.what());
                    _render->releasePrint();
                    if(p.photo.printing){
                        p.photo.cancel();
                        p.photo.message("Exposure failed. Try a smaller image size.",p.time);
                    }else{
                        p.photo.close(p);
                        if(p.screen==Screen::Drive)p.enter(Screen::Pause);
                        p.notify("Photo mode could not start");
                    }
                    return;
                }
            }else _render->render(p.game,f,tex,drawable,false,gpu);
            if(_openingView)[self firstDraw];
            if(_pace){
                ++_pace->draws;
                // First-use texture uploads happen before the timed drive.
                if(_pace->draws==1)_clock.drawn=_clock.sampled=_last=CACurrentMediaTime();
                if(_pace->done(p)){
                    [self stopHeartbeat];self.paused=YES;
                    std::ofstream out(smokePath/"window.md");
                    bool ok=_pace->check(p,out,smokePath);
                    out<<"Additional test timer draw requests "<<_timerDraws<<".\n\n";
                    _presentation->report(out);out.close();exitCode=ok?0:1;
                    dispatch_async(dispatch_get_main_queue(),^{[NSApp terminate:nil];});
                }
            }
            if(p.requestShot){
                auto path=p.game.data/"Screenshots"/ui::fmt("Drive-%lld.png",(long long)(NSDate.date.timeIntervalSince1970*1000));
                _render->capture(p.game,f,w,h).png(path);
                p.requestShot=false;p.notify("Screenshot saved");_last=CACurrentMediaTime();
                _clock.drawn=_clock.sampled=_last;
            }
            if(p.openScreenshots){
                p.openScreenshots=false;
                auto shots=p.game.data/"Screenshots";
                std::error_code ec;
                if(fs::is_directory(shots,ec)&&!fs::is_symlink(shots,ec))
                    [NSWorkspace.sharedWorkspace openURL:[NSURL fileURLWithPath:[NSString stringWithUTF8String:shots.c_str()]]];
                else p.photo.message("Take your first photo to make this folder",p.time);
            }
            if(p.openFolder){p.openFolder=false;[NSWorkspace.sharedWorkspace openURL:[NSURL fileURLWithPath:[NSString stringWithUTF8String:p.game.data.c_str()]]];}
            if(p.quit)[NSApp terminate:nil];
            ++_number;
        }catch(std::exception& e){self.paused=YES;failure(e.what());}
    }
}
@end
@interface PGApplication : NSObject <NSApplicationDelegate,NSWindowDelegate>
@property(strong) NSWindow* window;
@property(strong) PGCanvas* canvas;
@end
@implementation PGApplication
- (void)menuAction:(NSMenuItem*)item{[self.canvas command:Key(item.tag)];}
- (void)createMenus{
    NSMenu* menu=[NSMenu new];
    auto submenu=[&](NSString* title){
        NSMenuItem* item=[menu addItemWithTitle:title action:nil keyEquivalent:@""];
        item.submenu=[[NSMenu alloc] initWithTitle:title];return item.submenu;
    };
    NSMenu* app=submenu(@"Proving Ground");
    NSMenuItem* about=[app addItemWithTitle:@"About Proving Ground" action:@selector(menuAction:) keyEquivalent:@""];
    about.target=self;about.tag=int(Key::About);
    [app addItem:NSMenuItem.separatorItem];
    [app addItemWithTitle:@"Hide Proving Ground" action:@selector(hide:) keyEquivalent:@"h"];
    [app addItem:NSMenuItem.separatorItem];
    [app addItemWithTitle:@"Quit Proving Ground" action:@selector(terminate:) keyEquivalent:@"q"];
    NSMenu* game=submenu(@"Drive");
    auto command=[&](NSString* title,Key key,NSString* shortcut=@""){
        NSMenuItem* item=[game addItemWithTitle:title action:@selector(menuAction:) keyEquivalent:shortcut];
        item.target=self;item.tag=int(key);
    };
    command(@"Pause or return",Key::Back);
    command(@"Test areas",Key::Map);
    command(@"Crash lab or reveal comparison",Key::Reveal);
    command(@"Challenges",Key::Events);
    command(@"Driver log",Key::Log,@"j");
    command(@"Highlights",Key::Highlights,@"9");
    command(@"Build a lane",Key::Build,@"b");
    command(@"Copy lane code",Key::CopyLane,@"c");
    command(@"Paste lane code",Key::PasteLane,@"v");
    command(@"Undo lane edit",Key::UndoLane,@"z");
    command(@"Redo lane edit",Key::RedoLane,@"Z");
    [game addItem:NSMenuItem.separatorItem];
    command(@"Retry point",Key::Rewind);
    command(@"Quick save",Key::Save,@"s");
    command(@"Saved drives",Key::Library,@"l");
    command(@"Setup",Key::Options,@",");
    command(@"Controls",Key::Help);
    command(@"Photo mode",Key::Photo,@"P");
    command(@"Take screenshot",Key::Shot,@"p");
    NSMenu* win=submenu(@"Window");
    [win addItemWithTitle:@"Minimize" action:@selector(performMiniaturize:) keyEquivalent:@"m"];
    [win addItemWithTitle:@"Zoom" action:@selector(performZoom:) keyEquivalent:@""];
    NSMenuItem* full=[win addItemWithTitle:@"Enter Full Screen" action:@selector(toggleFullScreen:) keyEquivalent:@"f"];
    full.keyEquivalentModifierMask=NSEventModifierFlagControl|NSEventModifierFlagCommand;
    NSApp.windowsMenu=win;NSApp.mainMenu=menu;
}
- (void)applicationDidFinishLaunching:(NSNotification*)notification{
    (void)notification;
    [self createMenus];
    auto bounds=NSScreen.mainScreen.visibleFrame;
    double h=std::min({950.,bounds.size.height*.845,bounds.size.width*.85*9./16});
    NSRect rect=NSMakeRect(0,0,int(h*16/9),int(h));
    auto style=NSWindowStyleMaskTitled|NSWindowStyleMaskClosable|NSWindowStyleMaskMiniaturizable|NSWindowStyleMaskResizable;
    self.window=[[NSWindow alloc] initWithContentRect:rect styleMask:style backing:NSBackingStoreBuffered defer:NO];
    self.window.delegate=self;self.window.title=@"Proving Ground";
    self.window.releasedWhenClosed=NO;self.window.acceptsMouseMovedEvents=YES;
    self.window.contentMinSize=NSMakeSize(960,535);
    self.window.collectionBehavior=NSWindowCollectionBehaviorFullScreenPrimary;
    self.window.appearance=[NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
    self.canvas=[[PGCanvas alloc] initWithFrame:rect device:MTLCreateSystemDefaultDevice()];
    [self.window center];
    try{[self.canvas start:self.window];}
    catch(std::exception& e){failure(e.what());return;}
    if(smokePath.empty()){
        [self.window makeKeyAndOrderFront:nil];
        if(@available(macOS 14.0,*))[NSApp activate];
        else [NSApp activateIgnoringOtherApps:YES];
    }else [self.window orderFront:nil];
    [self.window makeFirstResponder:self.window.contentView];
    if(!smokePath.empty())dispatch_after(dispatch_time(DISPATCH_TIME_NOW,int64_t(NSEC_PER_SEC)*45),dispatch_get_main_queue(),^{
        if(!fs::exists(smokePath/"window.md"))failure("The window did not finish its frame sequence.");
    });
}
- (void)windowWillEnterFullScreen:(NSNotification*)n{(void)n;[self.canvas fullscreenTransition:YES];}
- (void)windowWillExitFullScreen:(NSNotification*)n{(void)n;[self.canvas fullscreenTransition:YES];}
- (void)windowDidEnterFullScreen:(NSNotification*)n{(void)n;[self.canvas fullscreenTransition:NO];}
- (void)windowDidExitFullScreen:(NSNotification*)n{(void)n;[self.canvas fullscreenTransition:NO];}
- (void)windowDidFailToEnterFullScreen:(NSWindow*)window{(void)window;[self.canvas fullscreenTransition:NO];}
- (void)windowDidFailToExitFullScreen:(NSWindow*)window{(void)window;[self.canvas fullscreenTransition:NO];}
- (void)windowDidBecomeKey:(NSNotification*)n{(void)n;[self.canvas focus:YES];}
- (void)windowDidResignKey:(NSNotification*)n{(void)n;[self.canvas focus:NO];}
- (void)windowWillClose:(NSNotification*)n{(void)n;[self.canvas closeGame];}
- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication*)app{
    (void)app;
    return [self.canvas deferTermination]?NSTerminateLater:NSTerminateNow;
}
- (void)applicationWillTerminate:(NSNotification*)n{(void)n;[self.canvas closeGame];}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication*)application{(void)application;return YES;}
@end
int main(int argc,char** argv){
    @autoreleasepool{
        std::string mode=argc>2?argv[1]:"";
        timedPace=mode=="--check-pace-timed"||mode=="--check-road-timed";
        if(mode=="--check-pace"||mode=="--check-pace-timed")paceStation=Location::Ditch;
        else if(mode=="--check-road"||mode=="--check-road-timed")paceStation=Location::Straight;
        else if(mode=="--check-offset")paceStation=Location::Offset;
        else if(mode=="--check-wall")paceStation=Location::Wall;
        else if(mode=="--check-pole")paceStation=Location::Pole;
        if(mode=="--check-load")checkBoot=BootCheck::Start;
        if(mode=="--check-close")checkBoot=BootCheck::Close;
        if(mode=="--check-quit")checkBoot=BootCheck::Quit;
        if(paceStation!=Location::Count||checkBoot!=BootCheck::None||mode=="--check-window"){
            smokePath=fs::absolute(argv[2]);fs::create_directories(smokePath);
            fs::remove(smokePath/"window.md");fs::remove(smokePath/"error.txt");fs::remove(smokePath/"loading.md");
        }
        [NSApplication sharedApplication];
        [NSApp setActivationPolicy:NSApplicationActivationPolicyRegular];
        PGApplication* delegate=[PGApplication new];NSApp.delegate=delegate;
        [NSApp run];
    }
    return exitCode;
}

