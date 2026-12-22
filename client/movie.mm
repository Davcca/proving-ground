#include "pilot.hpp"
#include "draw.hpp"
#include "telemetry.hpp"

namespace pg::art::photo {
// Lens exposures can move backward and forward across a tick. The sound
// and numeric overlays instead sample one continuous, integer-time drive.
struct Film::Sound {
    Car car;
    int tick=0;
    audio::Pickup mic;
    audio::Synth synth;
    void start(const Recording& source,int first){
        tick=first;
        source.seek(car,first);
        mic.sample(car);
    }
    void next(const Recording& source,int target){
        while(tick<target){
            source.play(car,tick++);
            mic.sample(car);
        }
    }
    void mix(clip::Samples& output,int index,clip::Plan plan,bool inside,audio::Mixer levels){
        constexpr int n=clip::samples;
        float l[n],r[n];
        synth.publish(mic.take(car,inside,.70,plan.speed()),levels);
        synth.render(l,r,n,clip::rate);
        for(int i=0;i<n;++i){
            double t=index+double(i)/n;
            double fade=min(1.,plan.frames*.2);
            double volume=smooth(0.,fade,t)*(1.-smooth(plan.frames-fade,double(plan.frames),t));
            output[i*2]=float(volume*l[i]);
            output[2*i+1]=float(volume*r[i]);
        }
    }
};
void CameraMode::finish(){
    if(writing)writing->finish();
    if(film&&film->writer){
        if(film->frame<film->plan.frames)film->writer->cancel();
        film->writer->wait();
    }
}
void CameraMode::record(Pilot& p,bool preview){
    if(film||!stage||printing||writing)return;
    clip::Plan plan=span();
    if(plan.frames<2){
        message(length()?"Move away from the end or change placement":"Drive first to record a clip",p.time);
        return;
    }
    if(!preview&&p.game.data.empty()){message("No capture folder available",p.time);return;}
    status.clear();expires=0;clean=false;
    p.release();p.hits.clear();
    aim();
    film=std::make_shared<Film>();
    film->selected=tick;film->plan=plan;film->key=anchor;
    film->setup=setup;film->reference=centre;
    if(!preview){
        try{
            auto [w,h]=setup.size(clip::sizes[options.size]);
            clip::Soundtrack audio;
            if(options.sound!=2){
                auto source=stage->run.fileSnapshot();
                auto sound=std::make_shared<Film::Sound>();
                bool inside=options.sound==1;
                auto levels=p.config.mixer;
                audio=[source,sound,plan,inside,levels](clip::Samples& samples,int index){
                    if(!index)sound->start(*source,plan.first);
                    sound->next(*source,plan.tick(index));
                    sound->mix(samples,index,plan,inside,levels);
                };
            }
            film->writer=clip::Writer::start(p.game.data/"Screenshots",w,h,plan.frames,std::move(audio));
            printing=true;
        }catch(...){
            restore(p,"Could not start the clip");
            return;
        }
    }
    moveToFrame(0);
}
void CameraMode::moveToFrame(int index){
    film->frame=index;
    seek(film->plan.tick(index));
    if(options.display)film->data=ClipReadings(stage->car);
    // The chosen moment defines the tripod position and pan offset.
    // Follow uses the same camera placement as the still at every tick.
    if(options.shot){
        anchor=film->key;
        if(options.shot==1||options.shot==3)anchor.target+=centre-film->reference;
        if(options.shot==3)anchor.position+=centre-film->reference;
        if(norm2(anchor.target-anchor.position)<1.e-6)
            anchor.target=anchor.position+unit(film->key.target-film->key.position)*.01;
    }
    setup.track=std::array{1,2,0,1}[options.shot];
}
void CameraMode::restore(Pilot& p,const std::string& note){
    if(!film)return;
    int point=film->selected;
    setup=film->setup;
    film.reset();printing=false;
    seek(point);
    p.release();p.hits.clear();
    if(!note.empty())message(note,p.time);
}
void CameraMode::capture(Pilot& p,Bitmap shot){
    auto& clip=*film;
    if(clip.writer->stopping())return;
    clip.pending=std::make_unique<clip::Packet>(std::move(shot));
    if(options.display){
        auto& b=clip.pending->image;
        b.draw([&]{stripDisplay(clip.data,{0.,0.,double(b.width),double(b.height)});},false);
    }
    pump(p);
}
void CameraMode::pump(Pilot& p){
    auto& job=*film;
    if(job.preview()){
        if(!p.active)return;
        job.elapsed+=clamp(p.dt,0.,.10);
        int index=int(job.elapsed*clip::fps);
        if(index>=job.plan.frames){restore(p,{});return;}
        if(index!=job.frame)moveToFrame(index);
        return;
    }
    auto& file=*job.writer;
    int result=file.state.load(std::memory_order_acquire);
    if(result!=clip::Writer::Open){
        if(result==clip::Writer::Complete)saved=file.file;
        std::string note=job.aborted?"Rendering failed. Try a smaller clip.":file.message;
        restore(p,note);
        return;
    }
    if(job.pending&&file.push(job.pending)){
        int next=job.frame+1;
        if(next<job.plan.frames)moveToFrame(next);
        else job.frame=next;
    }
}
ClipReadings::ClipReadings(const Car& subject){
    auto& a=subject.state;
    auto& u=a.inputs;
    input={u.steer*100.,u.power*100.,u.brake*100.,u.park*100.};
    speed=norm(a.v)*3.6;
    auto point=telemetry::measure(a);
    for(int i=0;i<4;i++){
        detached[i]=a.wheels[i].detached;
        lost[i]=detached[i]||a.wheels[i].load<1.;
        grip[i]=point[telemetry::Grip][i];load[i]=point[telemetry::Load][i];
    }
}
void CameraMode::stripDisplay(const ClipReadings& data,Rect image)const{
    using namespace ui;
    if(!options.display)return;
    double scale=min(image.w,image.h)/540.;
    bool extra=options.display>1;
    const double w=(extra?422.:118.)*scale,h=63.*scale;
    double x=image.x+25.*scale,y=image.y+image.h-26.*scale-h;
    constexpr RGB ink=0x060d15,soft=0xc4d1d9;
    rect(x,y,w,h,ink,.88,7.*scale);
    text(fmt("%.1f",data.speed),x+13.*scale,y+24.*scale,25.*scale,white,Digits,0,-.8*scale,1,93.*scale);
    text("km/h",x+14.*scale,y+47.*scale,12.*scale,soft,Medium);
    text(fmt("%g×",span().speed()),x+100.*scale,y+47.*scale,12.*scale,ice,Bold,1);
    if(!extra)return;
    rect(x+113.*scale,y+12.*scale,scale,39.*scale,white,.23);
    bool inputs=options.display==3,grip=options.display==4;
    for(int i=0;i<4;i++){
        double l=x+(127.+73.*i)*scale;
        string label=inputs?std::array{"STEER","POWER","BRAKE","PARK"}[i]:wheelName(i);
        bool lost=!inputs&&data.lost[i];
        double value=inputs?data.input[i]:grip?data.grip[i]:data.load[i];
        RGB col=lost?accent:grip&&value>=95.?0xffcc66:ice;
        string reading=lost?(data.detached[i]?"OFF":"LIFT"):inputs&&i==0?
            fmt("%.0f%%%s",abs(value),abs(value)<.5?"":value>0?" L":" R"):
            (inputs||grip)?fmt("%.0f%%",value):fmt("%.1f kN",value);
        text(label,l,y+15.*scale,10.*scale,soft,Bold,0,1.1*scale);
        text(reading,l,y+34.*scale,15.*scale,col,Digits,0,-.35*scale,1,63.*scale);
        rect(l,y+48.*scale,58.*scale,3.*scale,white,.22);
        double fill=sat(abs(value)/(inputs||grip?100.:12.));
        if(!lost&&fill>.005)rect(l,y+48.*scale,58.*fill*scale,3.*scale,col);
    }
}
} // namespace pg::art::photo
