#include "pilot.hpp"
#include "draw.hpp"
#include <ctime>
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB ink=0x0b1216,dim=0x9aaeb8,surface=0x1c262c,amber=0xffbb60;
std::string slotNumber(int i){return i?fmt("%02d",i):"Q";}
std::string slotName(int i){return i?fmt("Drive %02d",i):"Quick save";}
std::string when(int64_t at){
    std::time_t clock=at;std::tm wall{};
    char stamp[64]{};
    if(!localtime_r(&clock,&wall)||!std::strftime(stamp,sizeof stamp,"%d %b %Y    %H:%M",&wall))return "";
    return stamp;
}
std::string duration(int steps){
    int cs=steps/5;
    return fmt("%01d:%02d.%02d",cs/6000,cs/100%60,cs%100);
}
std::string label(const library::Card& c){
    auto& q=c.label;
    return q.trial<0?start(q.loc).label:series::task(q.trial).title;
}
void action(Pilot& p,Key code,std::string key,std::string caption,double x,double y,double w,
            bool primary=false,bool enabled=true){
    if(!enabled)return;
    rect(x,y,w,49,primary?accent:white,primary?1.:.09,7);
    double cap=key.size()<=1?29:key=="RETURN"?70:41;
    rect(x+10,y+10,cap,29,primary?ink:white,primary?.18:.1,5);
    text(key,x+10+cap*.5,y+24,14.,white,Bold,.5);
    text(caption,x+cap+21,y+24,17,white,Bold,0,-.17,1,w-cap-31);
    p.hit(x,y,w,49,Click::KeyAction,int(code));
}
void chart(const library::Card& c,double t,double x,double y,double w,double h){
    double gap=12.,span=.42*w;
    rect(x,y,span,h,ink,.68,8);
    rect(x+span+gap,y,w-span-gap,h,ink,.68,8);
    double x0=1.e7,y0=1.e7,x1=-1.e7,y1=-1.e7;
    for(auto& q:c.path){
        x0=min(x0,double(q.x));x1=max(x1,double(q.x));
        y0=min(y0,double(q.y));y1=max(y1,double(q.y));
    }
    auto scale=min((span-75)/max(4.,x1-x0),(h-92)/max(4.,y1-y0));
    std::vector<V> path,line;
    int pos=clamp(int(sat(std::fmod(t/7.,1.4))*double(c.path.size()-1)),0,int(c.path.size())-1);
    double vx=x+span+gap+25,vy=y+h-24,vw=w-span-gap-50,vh=h-82;
    for(int i=0;i<5;i++){
        rect(vx-2,vy-vh*i/4.,vw+4,1,white,.095);
        rect(vx+vw*i/4.,vy-vh,1,vh,white,.09);
    }
    for(int i=0;i<int(c.path.size());i++){
        auto& q=c.path[i];
        path.push_back({x+span*.5+scale*(q.x-(x0+x1)*.5),y+h*.5+14-scale*(q.y-(y0+y1)*.5)});
        line.push_back({vx+vw*i/(c.path.size()-1),vy-vh*sat(q.speed/max(1.f,c.speed))});
    }
    text("ROUTE",x+22,y+25,14,dim,Bold,0,1.35);
    text(fmt("%.0f m",c.km*1000),x+span-21,y+25,16,white,Digits,1);
    text("SPEED",vx,y+25,14,dim,Bold,0,1.35);
    text(fmt("%.1f km/h",c.path[pos].speed),vx+vw,y+25,16,white,Digits,1);
    stroke(path,ice,3.,.85);stroke(line,accent,2.4,.98);
    rect(line[pos].x,vy-vh,1.,vh,white,.39);
    for(auto dot:{path.front(),path.back()}){
        circle(dot.x,dot.y,5,ink);circle(dot.x,dot.y,3,ice);
    }
    for(auto dot:{path[pos],line[pos]}){
        circle(dot.x,dot.y,8,white,.17);circle(dot.x,dot.y,4,white);
    }
}
}
void DriveShelf::draw(Pilot& p)const{
    const double W=p.width,H=p.height,L=max(55.,(W-1640)*.5),R=W-L;
    const bool pad=p.padHints();
    auto& slot=entry(p.cursor);
    bool write=p.canStore()&&!previous;
    const double top=.5*(H-900),y=top+143.;
    const double list=min(463.,(R-L)*.354),x=L+list+47,w=R-x;
    {
        ui::Background shadeLayer;
        gradient(0,0,W,H,ink,ink,.98,.90);
    }
    text("PROVING GROUND     /     LOCAL FILES",L,top+43,14,ice,Bold,0,1.6);
    text("Saved drives",L-2,top+92,49,white,Bold,0,-1.62);
    text(pad?"LB   RB":"←   →",R-335,top+89,17,dim,Bold,1);
    for(int i=0;i<2;i++){
        bool on=i==previous;double sx=R-311+i*158;
        rect(sx,top+67,153,44,on?white:surface,on?1.:.92,7);
        text(i?"Previous":"Current",sx+76,top+89,18,on?ink:muted,Bold,.5);
        if(!on)p.hit(sx,top+67,153,44,Click::KeyAction,int(Key::Strip));
    }
    double row=78.;
    for(int i=0;i<library::slots;i++){
        auto& s=entry(i);bool sel=i==p.cursor;
        double yy=y+i*row;
        if(sel)rect(L,yy,list,row-5,white,1.,8);
        else rect(L,yy,list,row-5,white,s.present()?.077:.033,8);
        RGB tint=sel?ink:s.present()?white:muted;
        if(s.status==library::Slot::Unreadable&&!sel)tint=amber;
        text(slotNumber(i),L+30,yy+34,19,sel?ink:s.present()?ice:dim,Bold,.5);
        auto title=s.status==library::Slot::Recorded?label(s.info):s.good()?"Earlier drive":
            s.present()?"Unreadable":previous?"No previous save":"Empty";
        text(title,L+62,yy+(s.present()?23:35),20,tint,Bold,0,-.45,1,list-172);
        if(s.good())text(duration(s.steps),L+list-19,yy+24,17,tint,Digits,1);
        if(s.present())text(s.status==library::Slot::Recorded?when(s.info.date):
            s.good()?"Open to rebuild charts":"Check the other version",
            L+63,yy+49,15.5,sel?0x49585e:dim,Medium);
        p.hit(L,yy,list,row-5,Click::Select,i);
    }
    bool ready=slot.status==library::Slot::Recorded;
    bool newSlot=!slot.present()&&write;
    if(ready||newSlot){
        auto& c=ready?slot.info:current;
        auto& u=c.label;
        int steps=ready?slot.steps:p.game.run.size();
        text(newSlot?"SAVE CURRENT DRIVE":previous?"PREVIOUS VERSION":"SAVED RUN",x,y+11,14,ice,Bold,0,1.35);
        text(duration(steps),R,y+51,27,white,Digits,1,-.3);
        text(label(c),x,y+50,35,white,Bold,0,-.91,1,w-165);
        text(string(u.trial<0?"Free drive":start(u.loc).label)+"     /     "+(u.gear<0?"Reverse":u.gear?"Drive":"Neutral"),
             x+1,y+87,17,dim,Medium,0,0,1,w-289);
        auto chip=[&](int i,Controls::Flag mask,const char* name){
            double sx=R-255+i*86;bool off=u.flags&mask;
            rect(sx,y+71,82,30,off?amber:ice,.11,5);
            text(string(name)+(off?" OFF":" ON"),sx+41,y+86,14,off?amber:ice,Bold,.5);
        };
        chip(0,Controls::NoTC,"TC");chip(1,Controls::NoABS,"ABS");chip(2,Controls::NoESC,"ESC");
        chart(c,p.since,x,y+123,w,215);
        auto metric=[&](int i,const char* label,double n,const char* units){
            double sx=x+(i%3)*w/3,sy=y+368+79*(i/3);
            text(label,sx,sy,16,dim,Medium);
            text(fmt("%.1f %s",n,units),sx,sy+31,24,white,Digits,0,-.49,1,w/3-14.);
        };
        metric(0,"Top speed",c.speed,"km/h");metric(1,"Peak tire load",c.load,"kN");metric(2,"Peak wheel slip",c.slip,"m/s");
        metric(3,"Highest point above start",c.height,"m");metric(4,"All tires unloaded",c.air,"s");metric(5,"Peak body contact",c.contact,"kN");
        rect(x,y+507,w,1,white,.16);
        text(newSlot?"Keep this run in "+slotName(p.cursor)+". The current drive will stay paused.":
            "Watch returns here. Race starts from the saved car with your current assists.",x,y+541,17,muted,Medium,0,0,1,w);
        text(newSlot?"You can race the saved car or compare its graphs with another drive.":
            "Resume continues at the end. Race and Resume replace the current drive.",x,y+571,17,muted,Medium,0,0,1,w);
    }else{
        double middle=y+260.;
        text(slotName(p.cursor),x,middle-65,34,white,Bold,0,-.76);
        text(slot.good()?"This earlier recording has no preview. Open it to rebuild the graphs.":
            slot.present()?"This file could not be read. The other version may still work.":
            previous?"The previous version will appear here after you replace a save.":
            "Drive first, then choose Saved drives from the pause menu.",x,middle,19,muted,Medium,0,0,1,w);
        if(!previous)text("Q is the quick save. The numbered slots stay separate.",x,middle+35,17,dim,Medium);
    }
    double bottom=y+653;
    rect(L,bottom-26,R-L,1,white,.19);
    double bx=L;
    auto option=[&](Key code,string key,string title,double size,bool on,bool main=false){
        if(!on)return;
        action(p,code,key,title,bx,bottom,size,main);bx+=size+9;
    };
    option(Key::Accept,pad?"A":"RETURN","Watch",159,slot.good()&&slot.steps>=2,true);
    option(Key::Ghost,pad?"X":"Y","Race",124,slot.good()&&slot.steps>=2);
    option(Key::Telemetry,pad?"L3":"V","Compare",168,p.canCompare()&&slot.good()&&slot.steps>=2);
    option(Key::Load,pad?"R3":"L","Resume",153,slot.good());
    option(Key::Save,pad?"Y":"K",slot.present()?"Replace":"Save here",169,write,!slot.good());
    if(!pad)option(Key::FileLocation,"F","Local files",169,true);
    action(p,Key::Back,pad?"B":"ESC","Back",R-132,bottom,132);
    if(replace>=0){
        p.hits.clear();
        rect(0,0,W,H,ink,.83);
        double cx=(W-604)*.5,cy=(H-271)*.5;
        rect(cx,cy,604,271,surface,1.,16);
        border(cx,cy,604,271,white,.14,16);
        text("Replace "+slotName(replace)+"?",cx+36,cy+48,30,white,Bold,0,-.75);
        text(slot.good()?"The existing drive will move to Previous.":"The current file could not be verified.",cx+36,cy+97,18,muted,Medium);
        text(slot.good()?"That will replace the earlier copy in this slot.":"Saving keeps any intact previous copy.",cx+36,cy+125,18,muted,Medium);
        action(p,Key::Back,pad?"B":"ESC","Cancel",cx+35,cy+187,192);
        action(p,Key::Accept,pad?"A":"RETURN","Replace drive",cx+322,cy+187,247,true);
    }
}
void DriveShelf::status(Pilot& p)const{
    if(!job)return;
    const double w=p.width,h=p.height;
    if(!opening()){
        if(p.time<.001)return;
        double x=.5*w-161.;
        rect(x,22,322,43,ink,.94,7);
        auto fraction=job->progress.fraction();
        text(job->exportFile()?job->progress.cancel?"Cancelling export":fmt("Exporting   %d%%     E  Cancel",int(fraction*100.)):"Saving drive",x+161,43,17,white,Medium,.5);
        if(job->exportFile())rect(x+4,62,314*sat(fraction),3,ice);
        return;
    }
    p.hits.clear();
    rect(0,0,w,h,ink,.88);
    double x=(w-560)*.5,y=(h-203)*.5;
    rect(x,y,560,203,surface,1.,12);
    text(resumeAfterSave?"Finishing quick save":"Verifying drive",x+32,y+46,27,white,Bold,0,-.62);
    double fraction=sat(job->progress.fraction());
    text(fmt("%d%%",int(fraction*100.)),x+529,y+46,22,ice,Digits,1);
    rect(x+32,y+80,496,6,white,.13,3);
    rect(x+32,y+80,496*fraction,6,ice,1,3);
    action(p,Key::Back,p.padHints()?"B":"ESC",job->progress.cancel?"Cancelling":"Cancel",x+33,y+119,194);
}
} // namespace pg::art
