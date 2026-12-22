#include "mountain_tour.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include "weather.hpp"
#include "timber.hpp"
#include <filesystem>

namespace pg::art {
using namespace ui;
namespace {
namespace r=rally;
using S=Screen;
using K=Key;
constexpr RGB shade=0x0a141b,amber=0xffcb71,tourMuted=0xa7bdc8;
fs::path resource(){
    auto file=[NSBundle.mainBundle URLForResource:@"MountainTour" withExtension:@"pgc"];
    if(file)return fs::path(file.fileSystemRepresentation);
    return fs::path("assets")/r::fileName;
}
}

void MountainTour::open(Pilot& p){
    if(p.screen!=S::Home&&p.screen!=S::Pause)return;
    previous=p.cursor;parent=p.screen;
    if(p.screen==S::Pause&&p.game.stage.car)selected=p.game.stage.car->race.id;
    p.noticeLeft=0.;
    p.enter(S::Tour);
    select(p,selected);
}
void MountainTour::close(Pilot& p){
    if(watch){
        paused=watch=false;p.hits.clear();return;
    }
    p.enter(parent,previous);
}
void MountainTour::reset(){
    preview.reset();pace.reset();paused=watch=false;
}
void MountainTour::select(Pilot& p,int id){
    p.hits.clear();warning.clear();
    if(id<0||id>=r::count)return;
    selected=id;paused=watch=false;drift=0.;view=0;
    if(!list||list->path.empty()){
        list=std::make_shared<r::Catalogue>();
        if(!list->open(resource())){warning="The reference drives could not be opened.";return;}
    }
    pace=list->read(selected);
    if(!pace){warning="This drive is unavailable. Try another stage.";return;}
    if(!preview)preview=std::make_shared<Game>();
    preview->setup=pace->race.setup();
    preview->restart(Mode::Free,pace->race.start());
    preview->ghostOn=false;
    // A sliding preview of a real sector. Watching starts at the line.
    elapsed=pace->race.down()?16.:pace->race.trail()?4.:12.;
}
int MountainTour::sector()const{
    if(!pace)return 0;
    int k=0;
    while(k<alpine::sectors-1&&elapsed>=pace->target.fast.gates[k].seconds)++k;
    return k;
}
void MountainTour::key(Pilot& p,K k){
    if(k==K::Back){close(p);return;}
    if(!list||list->path.empty())return;
    if(watch&&pace){
        int shift=(k==K::Right)-(k==K::Left);
        int page=(k==K::PaintPlus)-(k==K::PaintMinus);
        if(shift){elapsed=clamp(elapsed+5.*shift,0.,pace->line.duration);paused=true;}
        if(page){
            int next=wrapI(sector()+page,alpine::sectors);
            elapsed=next?pace->target.fast.gates[next-1].seconds:0.;
        }
        if(k==K::Accept){
            if(elapsed>=pace->line.duration){elapsed=0.;paused=false;}
            else paused=!paused;
        }
        if(k==K::Up||k==K::Down)view=wrapI(view+(k==K::Up?1:-1),3);
        if(k==K::Space||k==K::Reset){
            int section=k==K::Reset?sector():-1;
            p.game.startStage(pace,section);p.driveStart();
        }
        return;
    }
    int row=selected/r::conditions,col=selected%r::conditions;
    if(k==K::Up||k==K::Down)select(p,wrapI(row+(k==K::Down?1:-1),r::courses)*r::conditions+col);
    if(k==K::Left||k==K::Right||k==K::PaintMinus||k==K::PaintPlus)
        select(p,row*r::conditions+wrapI(col+(k==K::Right||k==K::PaintPlus?1:-1),r::conditions));
    if(k==K::Reset&&list&&!list->path.empty()){
        for(int i=1;i<=r::count;i++){
            int next=(selected+i)%r::count;
            if(p.game.tour.best[next].earned(list->entries[next].pb)!=7){select(p,next);return;}
        }
        select(p,(selected+1)%r::count);
    }
    if(!pace)return;
    if(k==K::Space){watch=true;paused=false;elapsed=0.;view=0;p.hits.clear();}
    if(k==K::Accept){p.game.startStage(pace);p.driveStart();}
}
void MountainTour::update(Pilot& p){
    if(!p.active||paused||!pace)return;
    auto dt=clamp(p.dt,0.,.08);
    drift+=dt;
    elapsed+=dt;
    if(elapsed>=pace->line.duration){
        if(watch){elapsed=pace->line.duration;paused=true;}
        else elapsed=0.;
    }
}
void MountainTour::frame(Pilot& p,Frame& f,double aspect){
    if(!pace||!preview){f.garage=true;return;}
    auto q=pace->line.at(elapsed);
    auto& car=preview->car;
    auto& a=car.state;
    auto& pose=q.car;
    a.body.p=pose.pose*car.sprung.center;a.body.r=pose.pose.r;
    a.v=pose.pose.r.a*pose.velocity;a.clock=elapsed;
    a.inputs.power=q.power;a.inputs.brake=q.brake;
    a.ev.regen=q.lamps?1700.:0.;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        w.phase=pose.spin[i];w.angle=pose.angle[i];w.camber=pose.camber[i];
        w.q=pose.travel[i]+w.kit.lift();
    }
    f.preview=preview;f.interpolated=pose;f.inspection=true;f.undamaged=true;
    f.lamps=true;f.hud=true;f.mirror=false;
    auto& c=f.camera;
    c.view=5;
    c.raise=watch?(view==0?.133:view==1?.093:.246):clamp(.24+(aspect-1.6)*.084,.15,.323);
    c.fov=watch?52.:clamp(38.*1.72/aspect,34.,62.);
    auto focus=pose.pose*V{1.37,0.,.7};
    // Keep an eye on the line ahead through hairpins.
    auto next=pace->line.at(elapsed+.37);
    double yaw=angle(mix(pose.pose.r.a,next.car.pose.r.a,.32));
    V eye;
    if(!watch){
        c.shift=clamp(688./p.width,.29,.58);
        eye={-9.7,1.05*sin(drift*.34),2.79};
    }else if(view==1)eye={-12.,0.,12.8};
    else if(view==2)eye={-4.9,-2.62,1.45};
    else eye={-7.7,0.,2.46};
    c.position=focus+rz(yaw)*eye;
    c.position.z=max(c.position.z,elevation(car.spec.road,c.position)+1.2);
    c.target=focus+pose.pose.r.a*(watch?2.54:1.55);
    c.target.z+=watch?.47:.17;
}

} // namespace pg::art

namespace pg::art {
namespace {
void tag(string title,double x,double y,RGB color=tourMuted,double align=0.,double size=12.8){
    text(title,x,y,size,color,Bold,align,1.32);
}
void button(Pilot& p,double x,double y,double w,string cap,string label,K k,bool main=false){
    rect(x,y-24.,w,48.,main?accent:shade,main?1.:.88,8.);
    if(!main)border(x+.5,y-23.5,w-1.,47.,white,.15,7.5);
    double width=max(33.,14.+cap.size()*8.);
    rect(x+10.,y-15.,width,30.,white,main?.25:.12,5.);
    text(cap,x+10.+width*.5,y,14.,white,Bold,.5);
    text(label,x+20.+width,y,18.,white,Bold,0,-.17,1.,w-width-30.);
    p.hit(x,y-24.,w,48.,Click::KeyAction,int(k));
}
void award(double x,double y,int index,bool earned,double size=9.,bool light=false){
    RGB color=earned?std::array<RGB,3>{0x86ddcb,amber,0x88c8ff}[index]:0x667987;
    std::array<V,10> rim{};
    for(int i=0;i<10;i++)rim[i]=V{x,y}+size*(i%2?.48:1.)*heading(-pi*.5+pi*.2*i);
    if(light)color=earned?std::array<RGB,3>{0x0d786e,0xb55a00,0x195996}[index]:0x627381;
    if(!earned)stroke({rim.begin(),rim.end()},color,1.44,.94,true);
    else for(int i=0;i<10;i++)polygon({{x,y},rim[i],rim[(i+1)%10]},color);
}
void timebar(Pilot& p,const MountainTour& tour){
    auto& pace=*tour.pace;
    auto r=pace.race;
    auto& line=pace.line;
    double W=p.width,H=p.height,t=tour.elapsed,d=line.duration;
    int sec=tour.sector();
    bool pad=p.padHints();
    auto current=line.at(t);
    {
        Background deep;
        gradient(0.,0.,W,198.,shade,shade,.93,0.,true);
        gradient(0.,H-284.,W,284.,shade,shade,0.,1.,true);
        gradient(0.,H-168.,W,168.,shade,shade,.64,.99,true);
    }
    text(r::names[r.row()],54.,56.,32.,white,Bold,0.,-.84);
    tag("RECORDED LINE",55.,98.,ice);
    text(fmt("%s   /   %s",weather::name(r.sky()),tour.view==0?"Chase":tour.view==1?"Overhead":"Rear quarter"),
         249.,98.,17.,white,Medium);
    button(p,W-395.,56.,194.,pad?"Y":"R","Practice sector",K::Reset);
    button(p,W-187.,56.,133.,pad?"B":"Esc","Board",K::Back);
    double v=H-168.;
    tag(fmt("%02d / 06",sec+1),54.,v-37.,ice);
    text(r.trail()?timber::section(sec,r.down()):alpine::section(sec,r.down()),54.,v,27.,white,Bold,0.,-.52);
    text(stamp(t)+"   /   "+stamp(d),W-54.,v,20.8,white,Digits,1.);
    text(fmt("%.0f km/h",current.car.velocity*3.6),W-54.,v-38.,23.,white,Digits,1.);
    double centre=W*.5;
    auto input=[&](double x,double amount,const char* label,RGB color){
        text(label,x,v-18.,17.,white,Bold);
        rect(x+59.,v-23.,111.,10.,white,.2,5.);
        if(amount>.01)rect(x+59.,v-23.,111.*amount,10.,color,1.,3.);
    };
    input(centre-192.,current.power,"Drive",ice);
    input(centre+14.,current.brake,"Brake",0xff9167);
    auto point=[&](double sec){return 54.+(W-108.)*sec/d;};
    double b=H-119.;
    rect(54.,b-3.,W-108.,6.,white,.29,3.);
    rect(54.,b-3.,(W-108.)*t/d,6.,ice,1.,3.);
    for(const auto& gate:pace.target.fast.gates)circle(point(gate.seconds),b,5.,gate.seconds<=t?ice:tourMuted);
    circle(point(t),b,8.,white);
    p.hit(54.,b-20.,W-108.,40.,Click::TourTime);
    button(p,54.,H-57.,167.,pad?"A":"Return",tour.paused?"Play":"Pause",K::Accept);
    text(pad?"←  →   5 s      LB  RB   Sector      ↑  ↓   Camera":
             "←  →   5 s      [  ]   Sector      ↑  ↓   Camera",246.,H-57.,17.8,white,Medium,0.,-.16,1.,W-543.);
    button(p,W-279.,H-57.,225.,pad?"X":"Space","Race from start",K::Space,true);
}
}
void MountainTour::draw(Pilot& p)const{
    const double W=p.width,H=p.height,left=54.;
    const bool pad=p.padHints();
    if(watch&&pace){timebar(p,*this);return;}
    const double width=clamp(W*.489,696.,835.),labels=186.,col=(width-labels)/r::conditions;
    {
        Background deep;
        gradient(0,0,width+465.,H,shade,shade,1.,0.);
        gradient(0,0,width+300.,H,shade,shade,.91,0.);
        gradient(0,0,W,260.,shade,shade,1.,0.,true);
        gradient(0,H-375.,W,375.,shade,shade,0.,1.,true);
        gradient(0,H-175.,W,175.,shade,shade,.22,.93,true);
    }
    for(int i=0;i<3;i++){
        double x=left+10.*i;
        polygon({{x,69.},{x+15.,40.},{x+22.,40.},{x+7.,69.}},accent);
    }
    text("Mountain Tour",left+62.,54.,36,white,Bold,0,-1.15);
    button(p,W-187.,54.,133.,pad?"B":"Esc","Back",K::Back);
    if(!list||list->path.empty()){
        text(warning,left,H*.45,22.,white,Bold);return;
    }
    int stars=p.game.tour.total(*list);
    int completed=0;
    for(auto& run:p.game.tour.best)completed+=run.finishes>0;
    text(fmt("%d / 20 stages",completed),left+355.,55.,18.,tourMuted,Medium);
    award(left+540.,55.,1,true,11.);
    text(fmt("%d / 60",stars),left+562.,55.,18.,amber,Digits);
    button(p,W-421.,54.,220.,pad?"Y":"R",stars==60?"Next stage":"Next unfinished",K::Reset);
    double top=H*.5-282.;
    constexpr double stride=80.;
    tag("CHOOSE A STAGE",left,top,ice);
    double sx=left+labels;
    auto race=r::Race{selected};
    for(int i=0;i<r::conditions;i++)
        text(weather::name(Weather(i)),sx+(i+.5)*col,top,16.3,int(race.sky())==i?white:tourMuted,Bold,.5,-.32,1.,col-11.);
    for(int i=0;i<r::courses;i++){
        double y=top+29.+stride*i;
        bool active=race.row()==i;
        rect(left,y,width,72.,shade,.72,8.);
        text(r::code[i],left+13.,y+23.,14.,active?ice:tourMuted,Digits);
        text(r::names[i],left+46.,y+23.,18.,white,Bold,0.,-.38,1.,labels-53.);
        text(i>=2?"5.29 km   Gravel":"8.53 km   Asphalt",left+46.,y+49.,14.6,tourMuted,Medium);
        for(int k=0;k<r::conditions;k++){
            int id=i*r::conditions+k;
            const auto& goal=list->entries[id].pb;
            double x=sx+k*col;
            bool pick=id==selected;
            auto bits=p.game.tour.best[id].earned(goal);
            rect(x+2.,y+2.,col-4.,68.,white,pick?.98:.056,6.);
            if(pick)rect(x+9.,y+64.,col-18.,4.,accent,1.,2.);
            text(stamp(goal.fast.elapsed()),x+col*.5,y+22.,17.,pick?shade:white,Digits,.5,-.29);
            for(int j=0;j<3;j++)award(x+col*.5+(j-1)*21.,y+47.,j,bits&(1<<j),8.35,pick);
            p.hit(x+2.,y+2.,col-4.,68.,Click::TourCell,id);
        }
    }
    double v=top+365.;
    text("Finish all six sectors. Earn the other stars together or on separate drives.",left,v,17.2,white,Medium,0.,-.19,1.,width);
    if(!pace){text(warning,left,v+80.,23.,amber,Bold);return;}
    const auto& goal=pace->target;
    auto& row=p.game.tour.best[selected];
    const unsigned earned=row.earned(goal);
    double info=v+36.;
    rect(left,info,width,164.,shade,.84,9.);
    const double right=left+width-19.,target=left+width*.57;
    tag("GOALS",left+19.,info+23.);
    tag("TARGET",target,info+23.,tourMuted,1.);
    tag("PERSONAL BEST",right,info+23.,tourMuted,1.);
    auto detail=[&](int i,string name,string line,string best){
        double y=info+58.+i*40.;
        award(left+28.,y,i,earned&(1<<i),11.);
        text(name,left+51.,y,17.6,white,Medium);
        text(line,target,y,18.,white,Digits,1.,-.24);
        text(best,right,y,18.,(earned&(1<<i))?ice:tourMuted,Digits,1.,-.24);
    };
    auto distance=race.trail()?timber::distance():alpine::distance();
    detail(0,"Finish",fmt("%.2f km",distance*.001),row.finishes?fmt("%d complete",int(row.finishes)):
           row.furthest>0.?fmt("%.2f km",row.furthest*.001):"—");
    detail(1,"Match the time",stamp(goal.fast.elapsed()),row.fast?stamp(row.fast):"—");
    detail(2,"Meet energy target",fmt("%+.3f kWh",goal.fast.final().adjusted),row.eco?fmt("%+.3f kWh",row.charge):"—");
    text("Energy counts by "+stamp(r::deadline(goal))+". A negative number means charge recovered.",
         left,info+189.,16.8,tourMuted,Medium,0.,-.19,1.,width);
    double side=left+width+43.,box=W-side-54.,b=H-247.;
    rect(side,b,box,138.,shade,.80,10.);
    auto setup=race.setup();auto& load=setup.load;
    tag(fmt("%s    /    %s",r::code[race.row()],weather::name(race.sky())),side+21.,b+23.,ice);
    text(r::names[race.row()],side+20.,b+60.,33.,white,Bold,0.,-.84,1.,box-42.);
    string extra=load.ballast>0.?"    /    +225 kg":load.drive.bits?"    /    Limited slip":"";
    text(fmt("%s tires    /    %s%s",rubber::name(load.tires.wheel(0)),race.trail()?"Raised":"Road",extra.c_str()),
         side+20.,b+103.,17.,white,Medium,0.,-.17,1.,box-40.);
    text(pad?"↑  ↓   Road       ←  →   Weather       X   Watch or practice":
             "↑  ↓   Road       ←  →   Weather       Space   Watch or practice",
         left,H-58.,17.3,white,Medium,0.,-.17,1.,width);
    auto gap=(box-10.)*.5;
    button(p,side,H-58.,gap,pad?"X":"Space","Watch line",K::Space);
    button(p,side+gap+10.,H-58.,gap,pad?"A":"Return","Race",K::Accept,true);
}
} // namespace pg::art
