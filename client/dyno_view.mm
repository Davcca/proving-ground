#include "dyno_view.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include <chrono>
#include <ctime>

namespace pg::art {
using namespace ui;
namespace {
namespace d=dyno;
using K=Key;
using G=PowerBench;
using S=dyno::Sample;
constexpr RGB back=0x10171e,graph=0x09131a,cool=0x8dbdff,amber=0xffbc53,hot=0xff8758,dim=0x8699a4;
constexpr std::array<int,7> masses={608,1000,1500,1900,2500,3500,5000};
constexpr std::array modes={"Power sweep","Free pedals","Hold the line"};
constexpr std::array labels={"Test","Limit","Equivalent mass","Grade","Drive","Charge","Battery","Traction control","ABS","Regeneration"};
constexpr std::array graphs={"Power at the belts","Speed & target","Motor output","Front & rear belts","Pull & restraint","Pedal input","Battery","Temperature","Motor torque","Power vs km/h"};
constexpr std::array stages={"Ready","Full power","Under load","Lift off","Full brake","On the pedals","Result","Cut short"};
constexpr std::array units={"kW","km/h","kW","kW","kN","%","A  /  V","°C","Nm","kW"};
constexpr const char* names[G::Pages][3]={{"Belts","Motors","Pack"},{"Belts","Target",""},{"Front","Rear",""},{"Front","Rear",""},
    {"Traction","Highest tie",""},{"Power","Brake",""},{"Current","Volts",""},{"Front motor","Rear motor","Pack"},
    {"Front","Rear",""},{"Belts","Motors","Pack"}};
constexpr RGB colors[3]={ice,amber,cool};
int channels(int page){return page==G::Power||page==G::Curve||page==G::Temperature?3:2;}
double field(const S& s,int page,int i){
    switch(page){
        case G::Torque:return s.torque[i];
        case G::Curve:case G::Power:return !i?s.contactMean:i==1?s.shaftMean:s.packMean;
        case G::Velocity:return i?s.demand:s.kmh;
        case G::MotorsPlot:return s.motor[i];
        case G::Axles:return s.axle[i];
        case G::Forces:return .001*(i?s.restraint:s.forceMean);
        case G::Pedals:return (i?s.brake:s.power)*100.;
        case G::Electrics:return i?s.voltage:s.amps;
        case G::Temperature:return i==2?s.cell:s.heat[i];
        default:return 0.;
    }
}
string rowValue(const d::Setup& opt,int i){
    switch(i){
        case G::Program:return modes[int(opt.mode)];
        case G::Speed:return opt.mode==d::Mode::Hold?"65–90 km/h":fmt("%d km/h",opt.speed);
        case G::Mass:return fmt("%d kg",opt.mass);
        case G::Slope:return opt.mode==d::Mode::Hold?"0–14%":fmt("%d%%",opt.grade);
        case G::Drive:return DriveKit::name(opt.motors);
        case G::Charge:return fmt("%d%%",opt.charge);
        case G::Pack:return fmt("%d °C",opt.pack);
        default:return (i==G::Slip?opt.traction:i==G::Abs?opt.abs:opt.regen)?"On":"Off";
    }
}
int curvePoint(const d::Run& r,int at){
    if(r.crossing.empty())return 0;
    return max(0,int(std::upper_bound(r.crossing.begin(),r.crossing.end(),at)-r.crossing.begin())-1);
}
int best(const d::Run& r,int page){
    if(page==G::Curve){
        int top=-1;
        for(int i:r.crossing)if(i>=d::Run::window-1&&(top<0||r.samples[i].contactMean>r.samples[top].contactMean))top=i;
        return top;
    }
    auto& t=r.stats;
    return page==G::Velocity?t.first100-1:page==G::Forces?t.topForce:page==G::MotorsPlot?t.topShaft:
        page==G::Electrics?t.topPack:t.topWheel;
}
}
PowerBench::PowerBench(Pilot& p){
    preview=std::make_shared<Game>();
    auto& base=p.game.setup;
    options.motors=base.load.drive.motors();
    options.traction=!(p.game.flags&Controls::NoTC);
    options.abs=!(p.game.flags&Controls::NoABS);
    options.regen=!(p.game.flags&Controls::Coast);
    options.charge=clamp(int(std::round(base.initialSOC*20.))*5,5,100);
    options.pack=clamp(int(std::round(base.packC*.2))*5,-20,50);
    p.noticeLeft=0.;p.scrub=p.rig.drag=false;reset(p);
}
void PowerBench::pause(Pilot& p){
    running=false;credit=0.;p.feel.clear();p.acoustics.clear();
}
void PowerBench::reset(Pilot& p){
    pause(p);at=0;p.hits.clear();
    if(!run||run.use_count()!=1)run=std::make_shared<d::Run>();
    run->reset(preview->car,p.game.setup,options);
}
void PowerBench::configure(Pilot& p,int row,int direction){
    if(row<0||row>=Rows||running||run->ticks()||!enabled(row))return;
    selected=row;
    if(!direction)return;
    auto& s=options;
    auto cycle=[&](int& n,int a,int b,int step){
        n=a+step*wrapI((n-a)/step+direction,(b-a)/step+1);
    };
    switch(row){
        case Program:s.mode=d::Mode(wrapI(int(s.mode)+direction,int(d::Mode::Count)));
            page=s.mode==d::Mode::Hold?Velocity:Power;break;
        case Speed:cycle(s.speed,40,200,5);break;
        case Mass:{
            int index=int(std::find(masses.begin(),masses.end(),s.mass)-masses.begin());
            s.mass=masses[wrapI(index+direction,int(masses.size()))];break;
        }
        case Slope:cycle(s.grade,0,20,1);break;
        case Drive:s.motors=Motors(wrapI(int(s.motors)+direction,int(Motors::Count)));break;
        case Charge:cycle(s.charge,5,100,5);break;
        case Pack:cycle(s.pack,-20,50,5);break;
        case Slip:s.traction=!s.traction;break;
        case Abs:s.abs=!s.abs;break;
        case Regen:s.regen=!s.regen;break;
    }
    reset(p);
}
void PowerBench::key(Pilot& p,K k){
    auto& r=*run;
    if(k==K::Accept){
        if(running)pause(p);
        else if(p.active){
            if(r.done())reset(p);
            at=max(0,run->ticks()-1);p.scrub=false;running=true;
            p.feel.pickup.sample(preview->car);
        }
    }else if(k==K::Reset){
        if(!r.done()&&r.ticks()){
            pause(p);r.stage=d::Stage::Finish;
        }else reset(p);
    }else if(k==K::Space){
        if(r.done()){
            pinned=run;reset(p);
        }else if(!running&&!r.ticks())pinned.reset();
    }else if(k==K::PaintPlus||k==K::PaintMinus||k==K::Telemetry){
        page=wrapI(page+(k==K::PaintMinus?-1:1),Pages);
        if(page==Curve&&r.ticks()&&!running)at=r.crossing[curvePoint(r,at)];
    }else if(k==K::Export&&r.done()&&!writing.valid()){
        auto now=std::chrono::system_clock::now();
        auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
        file=fmt("Dyno-%lld.csv",static_cast<long long>(ms));
        auto target=p.game.data/file;
        try{
            writing=std::async(std::launch::async,[capture=std::shared_ptr<const d::Run>(run),target]{
                try{return capture->csv(target);}catch(...){return false;}
            });
        }catch(...){message="Couldn’t save readings";messageTime=4.;}
    }else if(k==K::Service||k==K::FileLocation)p.openFolder=true;
    else if(r.ticks()){
        if(k==K::Reverse||k==K::Left||k==K::Right||k==K::FrameBack||k==K::FrameNext||k==K::Down||k==K::Up){
            if(running)pause(p);
            int step=k==K::Left||k==K::Right?50:k==K::Up||k==K::Down?500:1;
            if(k==K::Reverse)at=best(r,page);
            else if(page==Curve){
                int advance=k==K::Up||k==K::Down?10:1;
                at=r.crossing[clamp(curvePoint(r,at)+((k==K::Left||k==K::FrameBack||k==K::Down)?-advance:advance),0,r.crossed())];
            }else at+=(k==K::Left||k==K::FrameBack||k==K::Down)?-step:step;
            at=clamp(at,0,r.ticks()-1);
        }
    }else if(k==K::Up||k==K::Down){
        do selected=wrapI(selected+(k==K::Down?1:-1),Rows);while(!enabled(selected));
    }else if(k==K::Left||k==K::Right)configure(p,selected,k==K::Right?1:-1);
    p.hits.clear();
}
int PowerBench::span()const{
    if(page==Curve){
        int n=max(run->crossed(),pinned?pinned->crossed():0);
        if(!run->done())n=max(n,options.mode==d::Mode::Hold?120:options.speed);
        return max(40,(n+19)/20*20);
    }
    int n=max(run->ticks(),pinned?pinned->ticks():0);
    if(!run->done()){
        n=max(n,options.mode==d::Mode::Sweep?10000:options.mode==d::Mode::Hold?12500:5000);
    }
    return max(500,((n+499)/500)*500);
}
void PowerBench::pick(Pilot& p,double t){
    if(!run->ticks())return;
    if(running)pause(p);
    int q=int(std::round(sat(t)*span()));
    at=page==Curve?run->crossing[clamp(q,0,run->crossed())]:clamp(q-1,0,run->ticks()-1);
}
void PowerBench::orbit(double x,double y){
    yaw=wrap(yaw+x);pitch=clamp(pitch+y,.033,1.52);
}
void PowerBench::update(Pilot& p){
    if(writing.valid()&&writing.wait_for(std::chrono::seconds(0))==std::future_status::ready){
        message=writing.get()?"Saved   "+file:"Couldn’t save readings";messageTime=4.;
    }else messageTime=max(0.,messageTime-p.dt);
    if(!running)return;
    auto& r=*run;
    credit+=p.dt;
    auto response=p.game.response;
    auto u=response.shape(p.device,1,Controls::Raw,0.);
    if(p.pressed(K::W))u.power=1.;
    if(p.pressed(K::S))u.brake=1.;
    auto& car=preview->car;
    while(credit+1.e-10>=spec::tick&&!r.done()){
        if(!r.step(car,u.power,u.brake))break;
        if(p.gamepad&&!p.wheel&&p.config.vibrate)p.feel.pickup.sample(car);
        if(!p.config.mute&&p.config.volume)p.acoustics.sample(car);
        credit-=spec::tick;
    }
    at=max(0,r.ticks()-1);
    if(r.done()){pause(p);p.hits.clear();if(page==Curve&&r.ticks())at=r.crossing.back();}
}
void PowerBench::frame(Pilot& p,Frame& f,double aspect)const{
    auto& car=preview->car;
    f.preview=preview;f.interpolated=sample(car);
    f.inspection=true;f.mirror=f.lamps=false;
    auto& cam=f.camera;
    cam.view=5;cam.fov=39;
    cam.target={rollerStart+1.38,builder::center,.53};
    cam.position=cam.target+(heading(yaw)*cos(pitch)+Z*sin(pitch))*(10.9*zoom*max(1.,1.62/aspect));
    cam.shift=382./p.width;cam.raise=267./p.height;
    auto& rig=f.rigging.emplace();
    for(int i=0;i<4;i++){
        auto& tie=run->rig.ties[i];
        rig.tie[i]=car.frame()*tie.at;rig.anchor[i]=tie.anchor;
    }
}
namespace {
void history(Pilot& p,const G& view,double y){
    const auto& r=*view.run;
    bool pad=p.padHints(),have=r.ticks()>0;
    int page=view.page,n=view.span();
    bool curve=page==G::Curve;
    int cursor=curve?curvePoint(r,view.at):view.at;
    auto sampleAt=[&](const d::Run& u,int i)->const S&{
        return u.samples[curve?u.crossing[i]:i];
    };
    rect(24,y,p.width-48,232,graph,.968,14);
    double x=46;
    auto arrow=[&](bool next){
        rect(x,y+14,60,32,slate,1.,6);
        text(pad?next?"RB":"LB":next?"]  ›":"‹  [",x+30,y+30,17,white,Bold,.5);
        p.hit(x,y+14,60,32,Click::KeyAction,int(next?K::PaintPlus:K::PaintMinus));
        x+=66;
    };
    arrow(false);arrow(true);
    text(graphs[page],x+8,y+30,21,white,Bold);
    x+=209;
    text(units[page],x,y+30,17,dim,Medium);
    x+=70.;
    for(int i=channels(page)-1;i>=0;i--){
        double q=have?field(sampleAt(r,cursor),page,i):0.;
        auto value=have?fmt("%.1f",abs(q)<.05?0.:q):"—";
        circle(x,y+30.,4.,colors[i]);x+=13.;
        x+=text(names[page][i],x,y+30.,16,muted,Medium)+9.;
        text(value,x,y+30.,17,colors[i],Digits);x+=81.;
    }
    const auto* ref=view.pinned.get();
    double width=p.width-137.,left=95.,top=y+61.,bottom=y+196.,right=left+width;
    if(ref){
        string pin=have&&cursor<(curve?ref->crossed()+1:ref->ticks())?fmt("Pinned   %s   %.1f",names[page][0],field(sampleAt(*ref,cursor),page,0)):
            string("Pinned   ")+names[page][0];
        text(pin,right,y+30.,16,white,Digits,1.,0.,1.,max(102.,right-x));
    }else if(curve)text("First crossing    /    km/h",right,y+30.,16,dim,Medium,1.);
    else if(page==G::Power||page==G::Forces)
        text(page==G::Power?"100 ms average":"100 ms average pull",right,y+30.,16,dim,Medium,1.);
    double high=1.,low=0.;
    std::array<double,G::Pages> base={300.,120.,160.,175.,16.,100.,600.,50.,320.,300.};
    high=base[page];
    // Choose the same axes for both runs. Include short events even if
    // the whole 120 second trace is reduced to a small window.
    auto range=[&](const d::Run& u,int count){
        int total=curve?u.crossed()+1:u.ticks();
        for(int i=0;i<total;i++)for(int c=0;c<count;c++){
            double v=field(sampleAt(u,i),page,c);
            high=max(high,v);low=min(low,v);
        }
    };
    range(r,channels(page));if(ref)range(*ref,1);
    double step=std::pow(10.,std::floor(std::log10((high-low)/4.)));
    for(double multiple:{1.,1.5,2.,2.5,3.,4.,5.,6.,8.,10.}){
        if(step*multiple>=(high-low)/4.){step*=multiple;break;}
    }
    high=std::ceil(high/step)*step;
    low=std::floor(low/step)*step;
    auto xpos=[&](int i){return left+width*(curve?i:i+1)/n;};
    auto ypos=[&](double v){return bottom-(v-low)/(high-low)*(bottom-top);};
    for(double value=low;value<=high+.1*step;value+=step){
        double y=ypos(value);
        rect(left,y,width,1,white,value?.12:.35);
        text(fmt("%g",value),left-12.,y,14,muted,Digits,1.);
    }
    int dx=curve?(n>=160?20:10):n>30000?10:n>15000?5:n>5000?2:1;
    for(int t=0;t<=n/(curve?1:500);t+=dx){
        double x=xpos(curve?t:t*500-1);
        rect(x,top,1.,bottom-top,white,.1);
        text(fmt(curve?"%d":"%d s",t),x,bottom+17.,14,muted,Digits,.5);
    }
    if(page==G::Velocity&&r.setup.mode==d::Mode::Hold&&r.stats.limitAt>=0){
        for(int i=0;i<d::Run::sections;i++){
            int t=i*d::Run::sectionTicks;
            double v=r.targetAt(t),x=xpos(r.stats.limitAt+t-1);
            if(x<right)rect(x,ypos(v+2.),min(right-x,width*d::Run::sectionTicks/n),ypos(v-2.)-ypos(v+2.),ice,.35);
        }
    }
    auto plot=[&](const d::Run& data,int c,bool ghost){
        int total=curve?data.crossed()+1:data.ticks(),chunk=max(1,int(ceil(n/min(1320.,width))));
        std::vector<V> points;
        auto point=[&](int i){
            points.push_back({xpos(i),ypos(field(sampleAt(data,i),page,c))});
        };
        for(int i=0;i<total;i+=chunk){
            int end=min(total,i+chunk);
            if(ghost&&(i/chunk)%(curve?5:9)==(curve?3:7)){
                point(i);
                stroke(points,white,1.65,.78);points.clear();
                continue;
            }
            int a=i,b=i;
            double l=field(sampleAt(data,i),page,c),h=l;
            for(int j=i+1;j<end;j++){
                double v=field(sampleAt(data,j),page,c);
                if(v<l){l=v;a=j;}
                if(v>h){h=v;b=j;}
            }
            point(min(a,b));
            if(a!=b)point(max(a,b));
        }
        if(total>0&&(!ghost||!points.empty())&&(points.empty()||points.back().x<xpos(total-1)))point(total-1);
        stroke(points,ghost?white:colors[c],ghost?1.8:2.,ghost?.72:1.);
    };
    if(ref)plot(*ref,0,true);
    if(!have&&!ref){
        string clue=r.setup.mode==d::Mode::Sweep?"Start a sweep to see the power curve":
            r.setup.mode==d::Mode::Manual?"Use both pedals to explore braking and regeneration":
            "Stay within 2 km/h as the load changes";
        double cx=p.width*.5;
        rect(cx-246.,top+42.,492.,49.,back,1.,8.);
        text(clue,cx,top+66.,17.,white,Medium,.5);
    }
    for(int c=channels(page)-1;c>=0;--c)plot(r,c,false);
    if(have){
        double x=xpos(cursor);
        rect(x-.5,top,1.5,bottom-top,white,.75);
        for(int j=channels(page)-1;j>=0;--j)circle(x,ypos(field(sampleAt(r,cursor),page,j)),3.6,colors[j]);
        p.scrubX=left;p.scrubW=width;
        p.hit(left,top,width,bottom-top+8.,Click::Seek);
    }
}
}
void PowerBench::draw(Pilot& p)const{
    const auto& r=*run;
    const auto& opt=r.setup;
    const auto& stat=r.stats;
    const auto* ref=pinned.get();
    bool pad=p.padHints(),have=r.ticks()>0,ready=!have&&!running,match=opt.mode==d::Mode::Hold;
    S s=have?r.samples[at]:S{};
    double W=p.width,H=p.height,y=H-325,L=397;
    rect(24,22,357.,y-36,back,.955,15);
    text("Dynamometer",47.,57.,29.,white,Bold,0,-.8);
    text("4WD",357.,57.,16.,ice,Bold,1.,1.);
    double v=102.,dy=min(45.,(y-167.)/double(Rows));
    if(ready){
        for(int i=0;i<Rows;i++){
            bool active=enabled(i),focus=i==selected;
            if(focus)rect(36.,v-dy*.48,333.,dy-1,ice,1.,7.);
            text(labels[i],48.,v,17.,focus?night:active?muted:dim,Medium);
            text(rowValue(opt,i),277.,v,17.,focus?night:active?white:dim,Bold,.5,0.,1.,116.);
            if(active){
                text("‹",206.,v-1.,23.,focus?night:muted,Medium,.5);
                text("›",350.,v-1.,23.,focus?night:muted,Medium,.5);
                p.hit(36,v-dy*.48,148,dy-1,Click::Dyno,i*3+1);
                p.hit(184,v-dy*.48,40,dy-1,Click::Dyno,i*3);
                p.hit(224,v-dy*.48,145,dy-1,Click::Dyno,i*3+2);
            }
            v+=dy;
        }
        text("↑ ↓   Choose      ‹ ›   Adjust",47,y-45.,16.,muted,Medium);
    }else{
        auto result=[&](string label,string value,RGB tint=white){
            text(label,48,v,16,muted,Medium);
            text(value,357,v,19,tint,Digits,1.,0.,1.,154.);
            v+=dy;
        };
        auto peak=[&](int i,double S::*channel){return i>=0?fmt("%.1f kW",r.samples[i].*channel):"—";};
        result("Peak at the pack",peak(stat.topPack,&S::packMean),cool);
        result("Motor shafts",peak(stat.topShaft,&S::shaftMean),amber);
        result("At the belts",peak(stat.topWheel,&S::contactMean),ice);
        result("Peak pull",stat.topForce>=0?fmt("%.2f kN",.001*r.samples[stat.topForce].forceMean):"—");
        result("0–100 km/h",stat.first100>=0?fmt("%.3f s",stat.first100*spec::tick):"—");
        result("Top belt speed",fmt("%.1f km/h",stat.peakSpeed));
        result("Net battery use",fmt("%.1f Wh",stat.net/3.6));
        result("Recovered",fmt("%.1f Wh",stat.returned/3.6));
        result("Tire slip heat",fmt("%.1f kJ",stat.tireHeat));
        if(match)result("Best streak",fmt("%.3f s",stat.longest*spec::tick),ice);
        else result("Charge left",fmt("%.2f%%",have?r.samples.back().charge:opt.charge*1.));
        text("Peaks over 100 ms",48,y-45,16,muted,Medium);
    }
    rect(L,22,W-L-24,98.,back,.946,15);
    double cell=(W-L-58)*.25;
    auto readout=[&](int slot,string label,string value,RGB tint=white){
        double x=L+22.+cell*slot;
        text(label,x,49,15,muted,Bold,0,.7,1.,cell-8);
        text(value,x,87,29,tint,Digits,0,-.6,1.,cell-10.);
    };
    readout(0,have&&!running?"GRAPH TIME":"TIME",fmt("%.3f s",s.clock));
    readout(1,"BELT SPEED",fmt("%.1f km/h",abs(s.kmh)<.05?0.:s.kmh),match&&abs(s.kmh-s.demand)<=2?ice:white);
    if(match){
        readout(2,"AIM FOR",fmt("%d km/h",have?int(s.demand):80),amber);
        readout(3,"ON TARGET",fmt("%.2f%%",r.score()),ice);
    }else{
        readout(2,"BELT POWER",fmt("%.1f kW",abs(s.contactMean)<.05?0.:s.contactMean),ice);
        readout(3,"MOTOR SPEED",fmt("%.0f rpm",max(abs(s.rpm[0]),abs(s.rpm[1]))));
    }
    if(match&&running){
        // Mirror the scoring window exactly, including its inclusive edges.
        double x=L+cell+21.,width=cell*2.-12.,t=clamp(s.kmh-s.demand,-10.,10.);
        rect(x-12.,106.,width+24.,50.,back,.97,9.);
        rect(x,128.,width,4.,dim,.42,2.);
        rect(x+.40*width,123.,.2*width,14.,ice,.52,3.);
        for(int i=-5;i<=5;i++)
            rect(x+(.5+.1*i)*width-.6,122.,1.2,16.,white,i?.46:1.);
        circle(x+width*(.5+.05*t),130.,7.,abs(t)<=2.?ice:hot);
        text("−",x+5.,113.,14,muted,Medium);
        text("+",x+width-6.,113.,14,muted,Medium,1.);
    }
    double cy=y-50;
    rect(L,cy-36,W-L-24,72,back,.96,12.);
    string status=ready?modes[int(opt.mode)]:r.done()||running?stages[int(r.stage)]:"Paused";
    if(match&&running)status=r.stats.limitAt<0?"Reach 80":fmt("Grade   %d%%",int(s.grade));
    text(status,L+21,cy,20,r.stage==d::Stage::Stopped?hot:ice,Bold,0,-.2,1.,158.);
    string detail;
    if(messageTime>0.)detail=message;
    else if(writing.valid())detail="Saving all 500 readings per second…";
    else if(ref&&(!match||!running)){
        string line=fmt("Pinned    %s    %d%%    %d °C    %d kg    %d%% grade",DriveKit::name(ref->setup.motors),
            ref->setup.charge,ref->setup.pack,ref->setup.mass,ref->setup.grade);
        if(have&&ref->stats.first100>=0&&stat.first100>=0)line+=fmt("      0–100    %+.3f s",(stat.first100-ref->stats.first100)*spec::tick);
        else if(ref->stats.topWheel>=0)line+=fmt("      %.1f kW",ref->samples[ref->stats.topWheel].contactMean);
        detail=line;
    }else if(r.done()){
        if(match)detail=fmt("Within 2 km/h for %.3f of 20 seconds",stat.inBand*spec::tick);
        else detail=fmt("Belt travel   %.1f m      Load   %.1f kJ      F opens local files",r.rig.travel,
            (r.rig.absorbed+r.rig.resistance)*.001);
    }else if(opt.mode==d::Mode::Sweep)
        detail=fmt("Full power to %d km/h or 20 s    /    Hold if reached    /    Lift    /    Brake",opt.speed);
    else if(opt.mode==d::Mode::Manual)
        detail=fmt("%s      %s      %d km/h limit      Up to 120 seconds",pad?"RT power":"W power",pad?"LT brake":"S brake",opt.speed);
    else if(!running||stat.limitAt<0)
        detail=fmt("%s      Stay within 2 km/h for 20 seconds. Scoring begins at 78 km/h or 10 s.",pad?"RT  /  LT":"W  /  S");
    else{
        int elapsed=r.holdAt(),next=(elapsed/d::Run::sectionTicks+1)*d::Run::sectionTicks;
        detail=next>=d::Run::holdTicks?fmt("Finish in %.1f s",(d::Run::holdTicks-elapsed)*spec::tick):
            fmt("Next   %d km/h   ·   %d%% grade   in   %.1f s",r.targetAt(next),r.gradeAt(next),(next-elapsed)*spec::tick);
    }
    text(detail,L+195,cy,17,white,Medium,0,0,1.,W-L-238);
    history(p,*this,y);
    rect(24,H-80,W-48,59.,back,.972,12.);
    double x=36.;
    auto control=[&](K key,string token,string name,double w,bool active=true,bool primary=false){
        rect(x,H-71,w,41,primary?ice:slate,active?1.:.6,7.);
        text(token+"   "+name,x+w*.5,H-50.,16,primary?night:active?white:dim,Bold,.5,0.,1.,w-11.);
        if(active)p.hit(x,H-71,w,41,Click::KeyAction,int(key));
        x+=w+9.;
    };
    control(K::Accept,pad?"A":"Return",running?"Pause":r.done()?"Again":have?"Resume":"Start",141.,true,true);
    if(!ready)control(K::Reset,pad?"Y":"R",r.done()?"Setup":"Finish",131.);
    if(r.done()||ref)control(K::Space,pad?"X":"Space",r.done()?"Pin & tune":"Unpin",172.,r.done()||ready);
    if(have){
        control(K::Reverse,pad?"L3":"G",page==Velocity?"0–100":"Peak",118.,best(r,page)>=0);
        control(K::Export,pad?"R3":"E","CSV",104.,r.done()&&!writing.valid());
        text(page==Curve?"‹ ›   1 km/h     ↑ ↓   10 km/h":pad?"‹ ›   100 ms      ↑ ↓   1 s":"‹ ›   100 ms     ↑ ↓   1 s     , .   2 ms",x+12,H-50.,16.,muted,Medium);
    }else text(pad?"Right stick   Orbit      Left stick   Zoom":"Drag to orbit      Scroll to zoom",x+16.,H-50.,16.,muted,Medium);
    x=W-166.;
    control(K::Back,pad?"B":"Esc","Back",129.);
}
} // namespace pg::art
