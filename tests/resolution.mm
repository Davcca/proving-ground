#include "pilot.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
using Ticket=std::shared_ptr<FrameClock>;
void complete(const Ticket& q,double ms,bool valid=true){
    static double next=5.;
    q->start=next;q->end=next+ms*.001;q->valid=valid;
    next=q->end+.001;
    q->ready.store(true,std::memory_order_release);
}
void exercises(std::ostream& out){
    for(std::string suffix:{""," 8"," -1"," nope"}){
        std::istringstream prior("100 2 2 2 2 0 0 0 1 1 1 25 1 0 100 1"+suffix);
        Video a;a.adaptive=3;
        require(a.load(prior,true)&&a.timed&&!a.adaptive,"Previous display preferences");
    }
    out<<"| FPS | Limit | Minimum | Heavy frames to minimum | Easy frames to ceiling |\n|---:|---:|---:|---:|---:|\n";
    for(int rate=0;rate<3;++rate)for(int mode=1;mode<=3;++mode){
        Video v;v.adaptive=mode;v.rate=rate;
        double target=1000./v.fps();
        Resolution r;
        auto sample=[&](double effort,bool ok=true){
            auto frame=v;auto ticket=r.prepare(frame,true,1920,1080);
            require(bool(ticket),"Active measurement");complete(ticket,target*effort,ok);
            int k=frame.quality.scale;
            require(k>=v.floorScale()&&k<=v.quality.scale&&k%5==0,"Scale escaped requested range");
            frame.quality.scale=v.quality.scale;
            require(frame==v,"Scene scale changed another option");
            return k;
        };
        for(int i=0;i<121;++i)require(sample(i%31==0?4.:.72)==100,"Single spike lowered detail");
        for(int i=0;i<20;++i)require(sample(1.7,false)==100,"Invalid timer lowered detail");
        int down=0,up=0;
        while(r.percent()!=v.floorScale()&&down<180){sample(1.7);++down;}
        require(r.percent()==v.floorScale()&&down<=40,"Heavy load response");
        for(int i=0;i<2*v.fps();++i)require(sample(.81)==v.floorScale(),"Oscillation at equilibrium");
        while(r.percent()<100&&up<18*v.fps()){sample(.295);++up;}
        require(r.percent()==100,"Scale did not recover");
        out<<"| "<<v.fps()<<" | 100 | "<<v.floorScale()<<" | "<<down<<" | "<<up<<" |\n";
    }
    int checks=0;
    for(int scale=50;scale<=150;scale+=5)for(int mode=0;mode<=3;++mode){
        Resolution r;Video v;v.adaptive=mode;v.quality.scale=scale;
        std::stringstream save;v.save(save);Video loaded;
        require(loaded.load(save,true)&&loaded==v,"Range did not survive reload");
        bool active=v.adaptive&&v.floorScale()<scale;
        for(int i=0;i<270;++i){
            auto f=v;auto q=r.prepare(f,true,1538,900);
            require(active==bool(q),"Unneeded command measurement");
            if(q)complete(q,61.);
            require(f.quality.scale<=scale&&f.quality.scale>=v.floorScale(),"Exceeded user limits");
            if(i==269)require(f.quality.scale==v.floorScale(),"Missed scale floor");
            ++checks;
        }
        auto still=v;require(!r.prepare(still,false,1538,900)&&still==v,"Menu followed the drive scale");
        auto resized=v;r.prepare(resized,true,1120,920);require(resized==v,"Stale data on resize");
    }
    // Three 36 ms commands in flight at a time. Throughput is one
    // completion per 12 ms, then one per 21 ms under heavier load.
    for(double interval:{.012,.021}){
        Video v;v.adaptive=2;
        Resolution r;
        for(int i=0;i<145;++i){
            auto f=v;auto q=r.prepare(f,true,1920,1080);
            q->start=10.+interval*i;q->end=q->start+3.*interval;
            q->valid=true;q->ready.store(true,std::memory_order_release);
            if(interval==.012)require(f==v,"Overlapping GPU work counted twice");
        }
        if(interval==.021)require(r.percent()==v.floorScale(),"Heavy pipelined load ignored");
    }
    Resolution sync;Video v;v.adaptive=2;
    std::array<Ticket,17> skipped;
    for(auto& q:skipped){auto f=v;q=sync.prepare(f,true,1920,1080);}
    // The first half completed after the queue rolled over.
    for(int i=0;i<9;++i)complete(skipped[i],100.);
    auto menu=v;sync.prepare(menu,false,1920,1080);
    for(int i=9;i<17;++i)complete(skipped[i],100.);
    for(int i=0;i<60;++i){
        auto f=v;auto q=sync.prepare(f,true,1920,1080);
        require(q&&f==v,"Late results affected the next drive");
        complete(q,4.);
    }
    out<<"\n"<<checks<<" scale checks and 290 pipelined frames. A single slow frame, stale, invalid and missing results, old preferences, pause and window resize all passed.\n";
}
struct Case{const char* name;bool timber;double along;int view;Weather weather;};
constexpr Case scenes[]={
    {"Pines",false,305.,0,Weather::Clear},{"Seat",true,140.,1,Weather::Frost},
    {"Crest",true,5180.,1,Weather::Snow},{"Full",false,305.,0,Weather::Clear}
};
struct Metric{const char* name;int index,scale,width,height;Ticket timer;};
void drive(const fs::path& dir,Renderer& r,id<MTLDevice> device,std::ostream& out,int n,int level,int adaptive){
    bool check=n==0;
    int w=check?1040:1920,h=check?650:1080;
    auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm width:w height:h mipmapped:NO];
    desc.storageMode=MTLStorageModePrivate;desc.usage=MTLTextureUsageRenderTarget;
    auto texture=[device newTextureWithDescriptor:desc];
    auto p=std::make_unique<Pilot>();
    auto& g=p->game;
    auto& prefs=p->config.video;
    prefs.quality=levels[level];prefs.light=4;prefs.adaptive=adaptive;prefs.monitor=2;
    Video original=prefs;
    if(check){
        p->enter(Screen::Settings);p->page=6;p->cursor=8;
        auto f=p->frame(double(w)/h);p->present(r,w,h);
        r.capture(g,f,w,h);
        p->present(r,w,h);
        r.capture(g,f,w,h).png(dir/"range.png");
    }
    std::vector<Metric> frames;
    for(auto& scene:scenes)@autoreleasepool{
        if(check&&std::string_view(scene.name)!="Seat")continue;
        g.setup.road.weather=scene.weather;
        g.restart(Mode::Free,scene.timber?Location::Timber:Location::NorthPass);
        auto put=[&](auto& road){
            auto q=road.at(scene.along);
            g.car.placeOnRoad(q.at.flat(),angle(q.dir),11.);
        };
        if(scene.timber)put(timber::road());else put(alpine::pass());
        g.car.state.lighting.beam=Lighting::High;
        g.run.begin(g.car);
        p->driveStart();p->gamepad=true;p->config.view=scene.view;p->rig.cut=true;
        int k=0;
        for(int i=0;i<(check?41:n);i++)@autoreleasepool{
            p->time+=1./60;p->dt=1./60;p->since+=p->dt;p->driveTime+=p->dt;
            while(k<(i+1)*500/60){g.tick({0.,.078});++k;}
            p->accumulator=((i+1)*500%60)/60.*spec::tick;
            auto hash=g.car.hash();
            auto f=p->frame(double(w)/h);auto timer=p->measureScene(f,w,h);p->present(r,w,h);
            require(bool(timer)==bool(adaptive),"Drive measurement not armed");
            if(check){
                complete(timer,34.);
                if(i==0||i==40){
                    r.capture(g,f,w,h).png(dir/(i?"lower.png":"upper.png"));
                    auto s=r.stats();
                    require(s.width==(i?728:1040)&&s.height==(i?454:650)&&s.displayW==w&&s.displayH==h&&s.msaa==4,"Wrong Metal dimensions");
                    require(p->scenePixels==std::pair{s.width,s.height},"Overlay dimensions lagged the scene");
                }
            }else{
                if(!timer)timer=std::make_shared<FrameClock>();
                r.render(g,f,texture,nil,i==n-1,timer);
                auto s=r.stats();
                frames.push_back({scene.name,i,f.video.quality.scale,s.width,s.height,timer});
            }
            require(g.car.hash()==hash&&prefs==original,"Renderer changed the car or saved preferences");
        }
        out<<"\n"<<scene.name<<", "<<g.run.size()<<" steps, end hash "<<g.car.hash()<<".\n"<<std::flush;
        if(check){
            auto no=[&](){
                auto f=p->frame(double(w)/h);
                require(!p->measureScene(f,w,h)&&f.video.quality.scale==100,"Temporary scale leaked");
            };
            p->requestShot=true;no();p->requestShot=false;
            p->enter(Screen::Pause);no();p->enter(Screen::Drive);
            auto back=p->frame(double(w)/h);
            require(p->measureScene(back,w,h)&&back.video.quality.scale==70,"Lost active scale on pause");
            p->enter(Screen::Settings);no();
            out<<"\n1040 × 650 output held through a change to 728 × 454 with 4× MSAA. The paused view, screenshot and settings used the full resolution.\n";
        }
    }
    if(!check){
        std::ofstream csv(dir/"frames.csv");
        double lastEnd=0.;
        csv<<"shot,frame,scale,width,height,gpu_ms,duration_ms,delta_ms\n"<<std::fixed<<std::setprecision(5);
        for(auto& a:frames){
            auto& t=*a.timer;
            require(t.ready.load(std::memory_order_acquire)&&t.valid,"Missing GPU timing");
            csv<<a.name<<','<<a.index<<','<<a.scale<<','<<a.width<<','<<a.height<<','<<(t.end-std::max(t.start,lastEnd))*1000.<<','
               <<(t.end-t.start)*1000.<<','<<(lastEnd?(t.end-lastEnd)*1000.:0.)<<'\n';
            lastEnd=t.end;
        }
    }
}
}
int main(int argc,char** argv)try{
    @autoreleasepool{
        [NSApplication sharedApplication];
        fs::path dir=argc>1?argv[1]:"runs/resolution";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Dynamic resolution\n\nControl response to supplied GPU measurements. Warm up at the selected limit, then apply sustained load at 170% of budget. Hold near equilibrium before returning to light load. Counts are rendered frames.\n\n";
        exercises(out);
        int n=argc>2?clamp(atoi(argv[2]),1,420):0;
        auto device=MTLCreateSystemDefaultDevice();
        Renderer r(device,"client/road.metal");
        drive(dir,r,device,out,n,n&&argc>3?clamp(atoi(argv[3]),0,3):2,n&&argc>4?clamp(atoi(argv[4]),0,3):2);
        out<<"\nPASS\n";
    }
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
