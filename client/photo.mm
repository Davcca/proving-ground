#include "pilot.hpp"
#include "crash.hpp"
#include "draw.hpp"
#include <utility>
#include <stdexcept>
#include <system_error>
#include <thread>

namespace pg::art::photo {
namespace {
double inverseBase(int index,int base){
    double s=0.,scale=1.;
    for(;index;index/=base){
        scale/=base;
        s+=(index%base)*scale;
    }
    return s;
}
int wrapIndex(int i,int length){return ((i%length)+length)%length;}
uint64_t sequence(){static std::atomic<uint64_t> counter=0;return ++counter;}
}
Ray Ray::sample(int index){
    // Antipodal pairs keep both the aperture and the pixel sample centred.
    int n=index/2+1;
    double sign=index%2?-1.:1.;
    double radius=sign*sqrt(inverseBase(n,2));
    double angle=pi*n*.618033988749894848;
    return {radius*cos(angle),radius*sin(angle),sign*(inverseBase(n,3)-.5),sign*(inverseBase(n,5)-.5)};
}
Camera Ray::lens(Camera c,double aspect,double focus,double radius,int w,int h)const{
    V f=unit(c.target-c.position),r=unit(cross(f,c.up),Y),up=unit(cross(r,f),Z);
    V offset=(r*x+up*y)*radius;
    // Translate rather than toeing the lens in. Every point on the focus
    // plane must stay still, including the corners of a portrait frame.
    c.position+=offset;c.target+=offset;
    double scale=focus*tan(c.fov*.5*deg);
    c.shift+=x*radius/(scale*aspect)+2.*jx/w;
    c.raise+=y*radius/scale+2.*jy/h;
    return c;
}
TimeRange TimeRange::from(int tick,int length,int denominator){
    if(!denominator||!length)return {double(tick),double(tick)};
    double steps=min(double(length),1./(spec::tick*denominator));
    // At a recording boundary slide the exposure inside the available
    // interval. Never extrapolate through the next collision.
    double low=clamp(tick-steps*.5,0.,length-steps);
    return {low,low+steps};
}
double TimeRange::at(int index,int total)const{
    return first+(last-first)*(index+.5)/total;
}
std::pair<int,int> Setup::size(int edge)const{
    auto [x,y]=ratios[ratio];
    return {int(round(edge*double(x)/max(x,y))),int(round(edge*double(y)/max(x,y)))};
}
const char* Setup::subjectName()const{
    constexpr const char* names[]={"Car","Front left tire","Front right tire","Rear left tire","Rear right tire","First impact"};
    return subject<=int(Target::Hit)?names[subject]:panelName(Panel(subject-int(Target::Hit)));
}
V Setup::point(const Car& c)const{
    auto body=c.frame();
    auto& hit=c.state.shell.impactFrame;
    if(subject==0)return body*V{1.405,0.,.642};
    if(subject<=4){
        int i=subject-1;
        auto& w=c.state.wheels[i];
        return w.detached?w.freePos:body*geometry(w,i,c.state.rack.travel).point;
    }
    if(subject==int(Target::Hit)){
        int node=hit.hit()?hit.firstNode:patch;
        if(node>=0&&node<int(frameDef().patch.size()))return worldPatch(hit,node,body);
        return body*V{3.52,0.,.431};
    }
    int j=subject-int(Target::Hit);
    auto& part=hit.parts[j];
    if(part.moving)return part.pose.p;
    constexpr V at[]={
        {},{1.71,.89,.76},{1.71,-.89,.76},{.624,.87,.807},{.624,-.87,.807},
        {2.931,0.,.745},{-.542,0.,1.029},{3.624,0.,.451},{-.856,0.,.445},
        {2.882,.865,.66},{2.882,-.865,.66},{3.43,.67,.637},{3.43,-.67,.637},
        {-.678,.67,.849},{-.678,-.67,.849}};
    static_assert(std::size(at)==panelCount);
    return body*at[j];
}
Camera Setup::aim(const Car& c)const{
    V centre=point(c);
    auto body=c.frame().r;
    M axes=level?rz(angle(body.a)):body;
    V ray=axes*(heading(azimuth*deg)*cos(elevation*deg)+Z*sin(elevation*deg));
    V right=unit(cross(-ray,axes.c),Y),up=unit(cross(right,-ray),Z);
    V target=centre+right*pan+up*height;
    V eye=target+ray*distance;
    // A low tracking shot can follow a crest or a depression. Keep the
    // eye above the actual road, including a hand-built jump.
    eye.z=max(eye.z,c.state.soil.height(c.spec.road,eye)+.045);
    if(norm2(eye-target)<.0025)eye+=ray*.065;
    Camera camera{eye,target,up*cos(roll*deg)+right*sin(roll*deg),fov()};
    camera.view=3;camera.near=.023;
    return camera;
}

std::shared_ptr<PrintJob> PrintJob::save(Bitmap shot,fs::path folder){
    auto job=std::make_shared<PrintJob>();
    std::thread([job,bitmap=std::move(shot),folder=std::move(folder)]{
        @autoreleasepool{
            fs::path temp;
            try{
                std::error_code ec;
                if(fs::is_symlink(fs::symlink_status(folder,ec)))throw std::runtime_error("Screenshots is a link");
                fs::create_directories(folder);
                std::string id=NSUUID.UUID.UUIDString.UTF8String;
                temp=folder/(".part-"+id+".png");
                bitmap.png(temp);
                auto name=ui::fmt("Photo-%lld-%s.png",(long long)(NSDate.date.timeIntervalSince1970*1000),id.substr(0,8).c_str());
                auto path=folder/name;
                fs::rename(temp,path);
                job->file=path;
                job->message=ui::fmt("Saved  %d × %d",int(bitmap.width),int(bitmap.height));
                job->state.store(1,std::memory_order_release);
            }catch(...){
                std::error_code ec;
                if(!temp.empty())fs::remove(temp,ec);
                job->message="Could not save this photo";
                job->state.store(-1,std::memory_order_release);
            }
            job->state.notify_all();
        }
    }).detach();
    return job;
}


// Interpolate only a disposable copy. In particular a fast-spinning
// loose wheel, a flying door, a tilting deck and the wrinkles of a
// deforming panel must not move in 2 ms stair steps during an exposure.
// Changes of topology happen on solved ticks. Never interpolate a mount
// break across two different reference frames.
void develop(Car& model,const Car& a,const Car& b,const PoseSample& pose,double t){
    model=a;
    State& x=model.state;
    auto& y=b.state;
    x.clock=mix(x.clock,y.clock,t);
    x.body={pose.pose.p+pose.pose.r*model.sprung.center,pose.pose.r};
    x.v=mix(x.v,y.v,t);x.w=mix(x.w,y.w,t);
    x.rack.travel=mix(x.rack.travel,y.rack.travel,t);
    for(int i=0;i<4;i++){
        auto& m=x.wheels[i];auto& n=y.wheels[i];
        m.q=pose.travel[i]+m.kit.lift();m.phase=pose.spin[i];
        m.angle=pose.angle[i];m.camber=pose.camber[i];
        m.compression=mix(m.compression,n.compression,t);
        m.contact=mix(m.contact,n.contact,t);
        if(m.detached&&n.detached){
            m.freePos=mix(m.freePos,n.freePos,t);
            auto axes=ortho(mix(m.freeFront,n.freeFront,t),mix(m.freeAxis,n.freeAxis,t));
            m.freeFront=axes.a;m.freeAxis=axes.b;
        }
    }
    for(int i=0;i<tilt::count;i++){
        auto& m=x.bridges.at[i];
        m.q=mix(m.q,y.bridges.at[i].q,t);
        m.w=mix(m.w,y.bridges.at[i].w,t);
    }
    for(auto g:{&State::markers,&State::posts})if((x.*g).count)for(int i=0;i<Markers::limit;i++){
        if(!(x.*g).displaced(i)||!(y.*g).displaced(i))continue;
        auto& m=(x.*g).bodies[i];auto& n=(y.*g).bodies[i];
        auto axes=ortho(mix(m.along.value(),n.along.value(),t),mix(m.across.value(),n.across.value(),t));
        m.along=MarkerMotion::Vec::pack(axes.a);m.across=MarkerMotion::Vec::pack(axes.b);
        m.offset=MarkerMotion::Vec::pack(mix(m.offset.value(),n.offset.value(),t));
    }
    x.trolley.center=mix(x.trolley.center,y.trolley.center,t);
    x.trolley.yaw+=t*wrap(y.trolley.yaw-x.trolley.yaw);
    x.shell.barrierCrush=mix(x.shell.barrierCrush,y.shell.barrierCrush,t);
    auto& m=x.shell.impactFrame;
    auto& n=y.shell.impactFrame;
    for(int i=1;i<panelCount;i++)if(m.parts[i].moving&&n.parts[i].moving)
        m.parts[i].pose=interpolate(m.parts[i].pose,n.parts[i].pose,t);
    for(int i=0;i<2;i++)if(m.housings[i].released&&n.housings[i].released)
        m.housings[i].frame=interpolate(m.housings[i].frame,n.housings[i].frame,t);
    if(!n.hit()&&!n.moving)return;
    for(int i=0;i<nFlex;i++)m.flex.x[i]=mix(m.flex.x[i],n.flex.x[i],t);
    for(size_t i=0;i<m.hood.size();++i){
        m.hood[i].rise=mix(m.hood[i].rise,n.hood[i].rise,t);
        m.hood[i].shortening=mix(m.hood[i].shortening,n.hood[i].shortening,t);
    }
    for(int i=0;i<pointLimit;i++)if(m.shed[i]==n.shed[i])
        m.point[i].displacement=mix(V(m.point[i].displacement),V(n.point[i].displacement),t);
    for(int i=0;i<maxNodes;i++){
        auto& joint=x.shell.node[i];auto& next=y.shell.node[i];
        joint.elastic=mix(joint.elastic,next.elastic,t);
        joint.set=mix(joint.set,next.set,t);
    }
}

void Moments::read(const Recording& run,int original){
    *this={};at.fill(-1);at[Start]=original;
    int air=-1;bool supported=false;
    for(int t=0;t<=run.size();++t){
        auto loads=run.channels(t,telemetry::Load);
        auto strike=run.channels(t,telemetry::Strike);
        auto spin=run.channels(t,telemetry::Spin);
        auto lateral=run.channels(t,telemetry::Scrub);
        bool contact=false;
        for(int i=0;i<4;++i){
            if(loads[i]<=.06f)continue;
            contact=true;
            if(loads[i]>load){load=loads[i];at[Load]=t;}
            double speed2=sq(spin[i])+sq(lateral[i]);
            if(speed2>slide&&speed2>.25){slide=speed2;at[Slide]=t;}
        }
        if(contact)supported=true;
        if(supported&&!contact&&air<0)air=t;
        if(air>=0&&(contact||t==run.size())){
            int n=t-air+int(!contact);
            if(n>=5&&n>flight){
                at[Jump]=air;at[Lift]=air+(n-1)/2;at[Landing]=contact?t:-1;
                flight=n;
            }
            air=-1;
        }
        if(strike[0]>.15){
            if(at[Hit]<0)at[Hit]=t;
            if(strike[0]>impact){impact=strike[0];at[Peak]=t;}
        }
    }
    slide=sqrt(slide);
    ready=true;
}
void CameraMode::page(int index){
    tab=wrapIndex(index,int(Tab::Count));row=0;
    if(tab==int(Tab::Moments)&&!moments.ready)moments.read(stage->run,original);
}
void CameraMode::moment(Pilot& p){
    int goal=moments.at[row];
    if(goal<0){message("This drive has no matching moment",p.time);return;}
    seek(goal);
}

void CameraMode::message(std::string msg,double when){
    status=std::move(msg);expires=when+3.;
}
void CameraMode::open(Pilot& p){
    auto& g=p.game;
    if(p.screen!=Screen::Drive&&p.screen!=Screen::Pause&&p.screen!=Screen::Replay&&p.screen!=Screen::Result){
        p.notify("Start a drive or replay for Photo mode");return;
    }
    if(g.blind()){p.notify("Reveal the cars before taking a photo");return;}
    if(p.shelf.opening())return;
    *this=CameraMode{};
    entered=g.shown().state.clock;
    source=p.screen;returnSince=p.since;
    stage=std::make_shared<Game>();
    stage->loc=g.loc;stage->car=g.shown();stage->ghostOn=false;
    stage->run=g.run;
    stage->flags=g.flags;
    tick=g.reviewing?g.playHead:g.run.size();
    if(!g.run.size()||tick<0||tick>g.run.size()||g.run.initial().tick+tick!=g.shown().state.tick||
        (tick==g.run.size()&&g.run.finalHash()&&g.run.finalHash()!=g.shown().hash())){
        stage->run.begin(stage->car);tick=0;
    }
    original=prepared=tick;
    p.screen=Screen::Photo;p.since=0.;p.lastMenu=-1;
    p.axes.readAt=0;p.held.fill(false);p.carActions=false;p.resumeProgress=0;
    p.feel.clear();p.acoustics.clear();p.release();p.hits.clear();p.requestShot=false;
    reset(p);
}
void CameraMode::close(Pilot& p){
    if(film){
        if(film->preview())restore(p,{});
        else film->writer->cancel();
        return;
    }
    if(writing)return;
    if(printing){cancel();return;}
    p.screen=source;p.since=returnSince;p.lastMenu=-1;p.rig.cut=true;
    p.held.fill(false);p.axes.readAt=0;p.feel.clear();p.acoustics.clear();
    p.release();p.hits.clear();stage.reset();display.reset();low.reset();
}
void CameraMode::reset(Pilot& p){
    setup={};options={};expires=0;status.clear();
    setup.light=p.config.video.light;setup.ev=p.config.video.ev;
    setup.bloom=p.config.video.bloom;setup.vignette=p.config.video.vignette;
    clean=false;group=0;tab=row=0;
    seek(original);
    if(stage->car.frame().r.c.z<.4){setup.level=false;aim();}
}
void CameraMode::prepare(int t){
    if(prepared==t)return;
    if(t<prepared||t-prepared>250){
        stage->run.seek(stage->car,t);prepared=t;
    }else{
        while(prepared<t)stage->run.play(stage->car,prepared++);
    }
}
void CameraMode::seek(int target){
    tick=clamp(target,0,length());
    prepare(tick);
    aim();
}
void CameraMode::invalidate(){
    age=0.;step=0;pairUpper=-1;steady=false;revision=sequence();
}
void CameraMode::cancel(){
    if(film&&film->writer){film->aborted=true;film->writer->cancel();return;}
    printing=false;status.clear();invalidate();
    prepare(tick);
}
void CameraMode::aim(){
    prepare(tick);
    auto& hit=stage->car.state.shell.impactFrame;
    if(hit.hit()&&hit.firstNode<int(frameDef().patch.size()))setup.patch=hit.firstNode;
    centre=setup.point(stage->car);
    anchor=setup.aim(stage->car);
    invalidate();
}
void CameraMode::preset(int direction){
    group=wrapIndex(group+direction,setup.patch>=0?7:6);
    auto& s=setup;
    s.pan=s.height=s.roll=s.focus=0.;s.subject=s.speed=0;s.iris=3;s.track=1;s.level=true;
    switch(group){
        case 0:s.azimuth=35;s.elevation=9;s.distance=9.10;s.lens=50;break;
        case 1:s.azimuth=147;s.elevation=4;s.distance=10.4;s.lens=70;break;
        case 2:s.azimuth=80;s.elevation=6;s.distance=16.95;s.lens=94;s.speed=length()?5:0;break;
        case 3:s.azimuth=64;s.elevation=8;s.distance=1.89;s.lens=48;s.subject=1;s.iris=2;break;
        case 4:s.azimuth=90;s.elevation=89.9;s.distance=16;s.lens=45;break;
        case 5:s.azimuth=-146;s.elevation=17;s.distance=10.5;s.lens=55;s.level=false;break;
        case 6:{
            auto& at=frameDef().patch.at(s.patch);
            double yaw=angle(at.normal)/deg;
            s.azimuth=yaw+(at.at.y>0.?49.:-49.);
            s.elevation=28;s.distance=3.08;s.lens=48;s.level=false;s.subject=int(Target::Hit);
            break;
        }
    }
    s.distance/=min(1.,s.aspect());
    aim();
}
TimeRange CameraMode::range()const{return TimeRange::from(tick,length(),speeds[setup.speed]);}
int CameraMode::samples()const{
    if(film)return film->preview()?1:clip::passes[options.quality];
    return printing?passes[setup.quality]:(steady?(clean?32:16):1);
}
void CameraMode::arrange(double w,double h){
    Rect room=clean?Rect{0,0,w,h}:Rect{386,105,w-424,h-238};
    double a=setup.aspect();
    double width=min(room.w,room.h*a);
    image={room.x+(room.w-width)*.5,room.y+(room.h-width/a)*.5,width,width/a};
    rail={room.x,h-91,room.w,32};
}
void CameraMode::frame(Pilot& p,Frame& f){
    arrange(p.width,p.height);
    int edge=printing?(film?clip::sizes[options.size]:edges[setup.resolution]):clean?1920:1280;
    auto [w,h]=setup.size(edge);
    const int count=samples();
    f.still=ExposurePass{{image.x/p.width,image.y/p.height,image.w/p.width,image.h/p.height},
                         w,h,step,count,revision,setup.chroma*.1f,printing&&step+1==count};
    f.camera=anchor;
    f.now=entered+(tick-original)*spec::tick;
    f.preview=stage;f.hud=!clean||printing||writing||expires>p.time;
    f.video.light=setup.light;f.video.ev=setup.ev;
    f.video.bloom=setup.bloom;f.video.vignette=setup.vignette;
    f.video.quality={100,0,3,3,3};
    f.mirror=false;f.cabinPage=0;f.lamps=p.rig.lights;
    if(step>=count)return;
    double t=count==1?double(tick):range().at(step,count);
    int upper=std::min(int(ceil(t)),length());
    f.now=entered+(t-original)*spec::tick;
    if(upper>0&&double(upper)!=t){
        if(pairUpper!=upper||upper!=prepared){
            prepare(upper-1);before=sample(stage->car);
            if(!low)low=std::make_shared<Car>();
            *low=stage->car;
            prepare(upper);pairUpper=upper;
        }
        double x=t-(upper-1);
        f.interpolated=blend(before,sample(stage->car),x);
        if(!display){
            display=std::make_shared<Game>();
            display->run=stage->run;display->loc=stage->loc;
            display->flags=stage->flags;display->ghostOn=false;
        }
        develop(display->car,*low,stage->car,*f.interpolated,x);
        f.preview=display;
        auto at=setup.point(display->car);
        if(setup.track==1)f.camera.position+=at-centre;
        if(setup.track!=0)f.camera.target+=at-centre;
    }else{
        prepare(upper);
        f.interpolated=sample(stage->car);
        auto at=setup.point(stage->car);
        if(setup.track==1)f.camera.position+=at-centre;
        if(setup.track!=0)f.camera.target+=at-centre;
    }
    if(count>1){
        double radius=setup.iris?double(setup.lens)*.0005/apertures[setup.iris]:0.;
        double focus=setup.focus!=0.?setup.focalPlane():max(.08,dot(centre-anchor.position,unit(anchor.target-anchor.position)));
        f.camera=Ray::sample(step).lens(f.camera,double(w)/h,focus,radius,w,h);
    }
}
void CameraMode::complete(Pilot& p,Renderer& r,const Frame& f){
    if(!f.still||f.still->revision!=revision||f.still->index!=step)return;
    if(step>=samples())return;
    ++step;
    if(f.still->save){
        try{
            if(film)capture(p,r.takePrint());
            else writing=PrintJob::save(r.takePrint(),p.game.data/"Screenshots");
        }catch(...){cancel();message("Could not save this photo",p.time);}
    }
}


void CameraMode::dial(Pilot& p,int d){
    if(!d||printing||writing)return;
    auto& s=setup;
    switch(Tab(tab)){
        case Tab::Camera:
            switch(row){
                case 0:preset(d);return;
                case 1:
                    s.subject=wrapIndex(s.subject+d,subjects);
                    s.focus=s.pan=s.height=0.;
                    if(s.subject==int(Target::Hit)){
                        prepare(tick);
                        if(s.patch<0)message("No contact yet. Aiming at the nose.",p.time);
                    }
                    break;
                case 2:s.azimuth=std::remainder(s.azimuth+2*d,360.);break;
                case 3:s.elevation=clamp(s.elevation+d,-89.9,89.9);break;
                case 4:s.distance=clamp(s.distance*exp(.048*d),.145,130.);break;
                case 5:s.pan=clamp(s.pan+.022*s.distance*d,-30.,30.);break;
                case 6:s.height=clamp(s.height+.022*s.distance*d,-15.,30.);break;
                case 7:s.level=!s.level;break;
            }
            break;
        case Tab::Lens:
            switch(row){
                case 0:s.lens=clamp(s.lens+d*((s.lens>=80&&d>0)||(s.lens>80&&d<0)?5:1),16,200);break;
                case 1:s.iris=wrapIndex(s.iris+d,int(std::size(apertures)));break;
                case 2:s.focus=clamp(s.focus+d,-90.,90.);break;
                case 3:
                    if(!length()){message("Drive a little to record some motion",p.time);return;}
                    s.speed=wrapIndex(s.speed+d,int(std::size(speeds)));break;
                case 4:s.track=wrapIndex(s.track+d,3);break;
                case 5:s.roll=clamp(s.roll+d,-90.,90.);break;
                case 6:s.light=wrapIndex(s.light+d,int(std::size(lightNames)));break;
                case 7:s.ev=clamp(s.ev+d,-8,8);break;
            }
            break;
        case Tab::Print:
            switch(row){
                case 0:{
                    // Preserve the horizontal composition of a landscape
                    // shot when switching to a taller, narrower sensor.
                    double a=min(1.,s.aspect());
                    s.ratio=wrapIndex(s.ratio+d,int(ratios.size()));
                    s.distance=clamp(s.distance*a/min(1.,s.aspect()),.145,130.);
                    break;
                }
                case 1:s.resolution=wrapIndex(s.resolution+d,int(std::size(edges)));break;
                case 2:s.quality=wrapIndex(s.quality+d,int(std::size(passes)));break;
                case 3:s.chroma=clamp(s.chroma+d,0,15);break;
                case 4:s.bloom=wrapIndex(s.bloom+d,4);break;
                case 5:s.vignette=wrapIndex(s.vignette+d,3);break;
                case 6:s.grid=wrapIndex(s.grid+d,3);return;
            }
            break;
        case Tab::Movie:options.change(row,d);break;
        case Tab::Moments:moment(p);return;
        default:return;
    }
    aim();
}
void CameraMode::key(Pilot& p,Key k){
    if(k==Key::Back||k==Key::Photo){close(p);return;}
    if(film){
        if(film->preview()&&(k==Key::Overlay||k==Key::Space))restore(p,{});
        return;
    }
    if(writing||printing||!stage)return;
    int d=k==Key::Left||k==Key::Up||k==Key::PaintMinus||k==Key::FrameBack?-1:1;
    switch(k){
        case Key::Up:case Key::Down:row=wrapIndex(row+d,rows[tab]);break;
        case Key::PaintMinus:case Key::PaintPlus:case Key::Strip:
            page(tab+d);break;
        case Key::FrameBack:case Key::FrameNext:
            if(!length()){message("Start driving to record a timeline",p.time);break;}
            seek(tick+d);break;
        case Key::Slower:case Key::Faster:seek(tick+(k==Key::Slower?-25:25));break;
        case Key::Left:case Key::Right:dial(p,d);break;
        case Key::Reset:reset(p);break;
        case Key::Zero:setup.focus=0;aim();break;
        case Key::Space:case Key::Overlay:
            if(clipPage()&&!clean){record(p,true);break;}
            clean=!clean;p.hits.clear();status.clear();expires=0;aim();break;
        case Key::Export:case Key::FileLocation:p.openScreenshots=true;break;
        case Key::Accept:case Key::Shot:
            p.release();status.clear();expires=0;
            if(clipPage()&&k==Key::Accept)record(p,false);
            else{aim();printing=true;}
            break;
        default:break;
    }
}
void CameraMode::analogue(double yaw,double tilt,double horizontal,double vertical,double zoom,double dt){
    if(film||printing||writing||!stage||drag||strip||!dt)return;
    if(!yaw&&!tilt&&!horizontal&&!vertical&&!zoom)return;
    auto& s=setup;
    double m=s.distance*dt*36./s.lens;
    s.azimuth=std::remainder(s.azimuth+yaw*dt*99.,360.);
    s.elevation=clamp(s.elevation+tilt*dt*66.,-89.9,89.9);
    s.pan=clamp(s.pan+m*horizontal*.66,-30.,30.);
    s.height=clamp(s.height+m*vertical*.66,-15.,30.);
    s.distance=clamp(s.distance*exp(-zoom*dt*1.35),.145,130.);
    aim();
}
void CameraMode::update(Pilot& p){
    if(film){pump(p);return;}
    if(writing){
        if(int result=writing->state.load(std::memory_order_acquire)){
            if(result==1)saved=writing->file;
            message(writing->message,p.time);writing.reset();
            printing=false;aim();
        }
        return;
    }
    if(!p.active||printing)return;
    analogue(int(p.pressed(Key::A))-int(p.pressed(Key::D)),
             int(p.pressed(Key::W))-int(p.pressed(Key::S)),0.,0.,0.,p.dt);
    if(!steady&&(age+=p.dt)>=.115){
        step=0;steady=true;revision=sequence();pairUpper=-1;
    }
}
void CameraMode::press(Pilot& p,double x,double y,int button){
    if(!stage)return;
    for(int i=int(p.hits.size())-1;i>=0;i--){
        auto h=p.hits[i];
        if(!h.area.contains(x,y))continue;
        if(!button)return;
        if(h.kind==Click::KeyAction){p.tap(Key(h.index));return;}
        if(film||printing||writing)return;
        if(h.kind==Click::Tab){page(h.index);}
        else if(h.kind==Click::Seek){strip=true;motion(x,y,0.,0.);}
        else if(h.kind==Click::Row||h.kind==Click::Minus||h.kind==Click::Plus){
            row=h.index;
            if(tab==int(Tab::Moments))moment(p);
            else if(h.kind!=Click::Row)dial(p,h.kind==Click::Plus?1:-1);
        }
        return;
    }
    if(button&&image.contains(x,y)&&!printing&&!writing&&!film){
        drag=true;slide=button==2;
    }
}
void CameraMode::motion(double x,double,double dx,double dy){
    if(film||!stage||printing||writing)return;
    if(strip){
        int next=int(round(sat((x-rail.x)/max(1.,rail.w))*length()));
        if(next!=tick)seek(next);
        return;
    }
    if(!drag||(!dx&&!dy))return;
    if(slide){
        double m=setup.distance*36./(max(1.,max(image.w,image.h))*setup.lens);
        setup.pan=clamp(setup.pan-dx*m,-30.,30.);
        setup.height=clamp(setup.height+dy*m,-15.,30.);
    }else{
        setup.azimuth=std::remainder(setup.azimuth-dx*.29,360.);
        setup.elevation=clamp(setup.elevation+dy*.23,-89.9,89.9);
    }
    aim();
}
void CameraMode::scroll(double delta){
    if(film||!delta||!stage||printing||writing)return;
    setup.distance=clamp(setup.distance*exp(-delta*.05),.145,130.);
    aim();
}
} // namespace pg::art::photo
