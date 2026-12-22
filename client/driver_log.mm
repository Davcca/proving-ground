#include "driver_log.hpp"
#include "pilot.hpp"
#include "playground.hpp"
#include "highloop.hpp"
#include "works_view.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace lb=logbook;

void Pilot::openLog(){
    if(screen!=Screen::Home&&screen!=Screen::Pause)return;
    logOriginRow=cursor;origin=screen;
    auto first=lb::Summary(game).first();
    logPage=first.page;
    enter(Screen::Log,first.index);
}
void Pilot::logSection(int group){
    logPage=wrapI(group,lb::pages);
    cursor=lb::Summary(game).first(logPage);
    hits.clear();
}
void Pilot::logKey(Key k){
    if(k==Key::Accept){logBrief();return;}
    if(k==Key::Up||k==Key::Down){cursor=wrapI(cursor+(k==Key::Down?1:-1),rowCount());return;}
    if(k==Key::Left||k==Key::Right||k==Key::Strip||k==Key::Telemetry||k==Key::PaintPlus||k==Key::PaintMinus){
        logSection(logPage+(k==Key::Left||k==Key::PaintMinus?-1:1));return;
    }
    if(k==Key::Space||k==Key::Reset||k==Key::Seven){
        auto goal=k==Key::Space?lb::Find::Open:k==Key::Reset?lb::Find::Improve:lb::Find::Saved;
        auto at=lb::Summary(game).find({logPage,cursor},goal);
        if(at){logPage=at->page;cursor=at->index;hits.clear();}
    }
}
void Pilot::logBrief(){
    if(screen!=Screen::Log)return;
    LogReturn saved{{cursor,station,book,event,flying,loopChoice,approachAngles},dayRow,
                    lastFull,lastQuarry,lastApron,lastLoop,lastWorks,lastNorth,beforeApron};
    auto parent=origin;
    if(logPage<lb::apronPage){
        book=1+logPage;event=cursor;
        enter(Screen::Events);
    }else if(logPage==lb::dayPage){
        dayRow=cursor;enter(Screen::Events);dayMenu(true);
    }else{
        chooseStation((logPage==lb::apronPage?apronFirst:logPage==lb::loopPage?loopFirst:worksFirst)+cursor);
        enter(Screen::Stations);
        flying=!fixedStart();
        if(packageMenu())loopChoice=0;
        if(canAim())approachAngles[station-apronFirst]=0;
    }
    origin=parent;logReturn=saved;
}

namespace {
constexpr RGB ink=0x0b1014,dim=0x98a9af,gold=0xffd06a;
constexpr RGB awardColors[]={dim,0xf5a567,0xc0d5df,gold};
void cap(string line,double x,double y,RGB color=dim,double align=0.,double size=12.8){
    text(line,x,y,size,color,Bold,align,1.35);
}
void ribbon(double x,double y,RGB tint,double size=11){
    polygon({{x-.84*size,y+.45*size},{x,y+.25*size},{x-.15*size,y+1.63*size},
             {x-.59*size,y+1.20*size},{x-1.11*size,y+1.39*size}},tint,.72);
    polygon({{x+.84*size,y+.45*size},{x,y+.25*size},{x+.15*size,y+1.63*size},
             {x+.59*size,y+1.20*size},{x+1.11*size,y+1.39*size}},tint,.72);
    circle(x,y,size,tint);circle(x,y,size*.71,ink,.44);circle(x,y,size*.56,tint);
}
void arrowAt(double x,double y,RGB color=white){
    stroke({{x-4,y-6},{x+2,y},{x-4,y+6}},color,2.1);
}
double capKey(string s,double x,double y,double w=0.,RGB color=white){
    if(w==0.)w=max(30.,s.size()*8.+16.);
    rect(x,y-13,w,26,color,.09,5);border(x+.5,y-12.5,w-1,25,color,.26,4.5);
    text(s,x+w*.5,y,13.3,color,Bold,.5);
    return x+w;
}
struct Info {
    string title,goal,best,next;
    int target=0;
};
// Reuse the official score formatters on the individual briefs. A completed
// test below the first threshold is a finish, even if it won no medal.
Info rowInfo(const Game& game,lb::Position at,lb::Score s){
    auto [p,i]=at;
    Info info;
    info.target=min(3,s.rank()+1);
    auto& [title,goal,best,next,target]=info;
    if(p<lb::apronPage){
        auto& t=series::task(p*series::perPage+i);
        title=t.title;goal=t.goal;
        if(s.complete)best=t.format(s.best);
        next=t.format(t.medals[target-1]);
    }else if(p==lb::dayPage){
        auto& trip=days::plan(i);
        auto& entry=game.calendar.entries[i];
        title=trip.title;goal=trip.brief;
        if(s.complete)best=fmt("%d / %d",s.medals,3*s.stages);
        next=fmt("%d / %d",target*s.stages,3*s.stages);
        if(s.checkpoint)goal=fmt("Continue at test %d of %d     /     %s",s.checkpoint+1,s.stages,trip.task(s.checkpoint).title);
        else if(s.complete)goal=fmt("Best day   %s      /      %s      /      %d of %d medals",stamp(s.best).c_str(),
             entry.best.service>=0?"One service":"No service",s.medals,3*s.stages);
    }else{
        auto site=[&](int first,const auto& thresholds,auto name,auto format){
            title=start(stations[first+i].loc).label;
            goal=name(i);
            if(s.complete)best=format(i,s.best,false);
            next=format(i,target==3?thresholds.gold:target==2?thresholds.silver:thresholds.bronze,true);
        };
        if(p==lb::apronPage)site(apronFirst,apron::goals[i],playground::objective,playground::scoreText);
        if(p==lb::loopPage)site(loopFirst,loop::goals[i],highloop::objective,highloop::scoreText);
        if(p==lb::worksPage)site(worksFirst,works::goals[i],plant::objective,plant::scoreText);
    }
    return info;
}
}

void Pilot::logButton(double x,double y){
    auto all=lb::Summary(game).all;
    if(screen==Screen::Pause){
        rect(x,y-27,164,54,ink,.88,10);
        border(x+.5,y-26.5,163,53,white,.16,9.5);
        capKey(padHints()?"RT":"7",x+13,y,34);
        text("Driver log",x+58,y,18,white,Bold);
        hit(x,y-27,164,54,Click::KeyAction,int(Key::Seven));
        album.button(*this,x+176,y,true);
        return;
    }
    double w=352.;
    rect(x,y-27,w,54,ink,.88,10);
    border(x+.5,y-26.5,w-1,53,white,.16,9.5);
    capKey(padHints()?"RT":"7",x+15,y,37);
    text("Driver log",x+66,y,18,white,Bold);
    if(all.saved)text(fmt("%d saved %s",all.saved,all.saved>1?"days":"day"),x+w-52,y,16,ice,Medium,1);
    else if(!all.gold&&all.done)
        text(fmt("%d / %d finished",all.done,lb::count),x+w-46,y,16,ice,Medium,1);
    else{
        ribbon(x+w-159,y-2,gold,8.2);
        text(fmt("%d / %d gold",all.gold,lb::count),x+w-49,y,16,all.gold?gold:muted,Medium,1);
    }
    arrowAt(x+w-22,y);
    hit(x,y-27,w,54,Click::KeyAction,int(Key::Seven));
}

void Pilot::drawLog(){
    const lb::Summary sheet(game);
    auto all=sheet.all;
    bool pad=padHints();
    double H=height,W=width,margin=max(58.,(W-1700.)*.5),edge=W-margin;
    double sw=clamp(.26*W,335.,414.),x=margin+sw+49,w=edge-x;
    {
        ui::Background shadeLayer;
        rect(0,0,W,H,ink,.94);
        gradient(0,0,W,H,0x26373e,ink,.29,.12,true);
    }
    emblem(margin,41,38);
    text("PROVING GROUND",margin+52,60,17,white,Heavy,0,2.1);
    album.button(*this,edge-415.,60.);
    capKey(pad?"B":"ESC",edge-105,60,46);
    text("Back",edge,60,16,white,Medium,1);
    hit(edge-122,34,136,51,Click::Back);
    rect(margin,99,edge-margin,1,white,.12);
    text("Driver log",margin,157,48,white,Bold,0,-1.74);
    auto stat=[](string label,double left,int value,int total,RGB tint){
        cap(label,left,133);
        double width=text(fmt("%d",value),left,166,30,tint,Digits);
        text(fmt(" / %d",total),left+width+4,167,19,muted,Digits);
    };
    stat("FINISHED",x,all.done,lb::count,white);
    stat("MEDALS",x+.252*w,all.earned,lb::medals,ice);
    stat("GOLD",x+.51*w,all.gold,lb::count,gold);
    auto& progress=sheet.sections[logPage];
    double ringX=edge-33;
    circle(ringX,155,33,white,.145);circle(ringX,155,28,0x142127);
    double target=double(all.earned)/lb::medals;
    std::vector<V> arc;
    if(all.earned){
        for(int i=0;i<=96;++i){
            double a=target*2*pi*i/96.;
            arc.push_back({ringX+30.5*std::sin(a),155.-30.5*std::cos(a)});
        }
        stroke(arc,all.earned==lb::medals?gold:ice,5);
    }
    text(fmt("%d%%",int(std::floor(100.*target))),ringX,155,14.5,white,Digits,.5);
    double top=243.,bottom=H-101.,step=(bottom-top)/lb::pages;
    cap("SECTION",margin+2,218);
    cap("MEDALS",margin+sw-15,218,dim,1.);
    for(int p=0;p<lb::pages;++p){
        auto t=sheet.sections[p];
        bool here=p==logPage;
        double y=top+step*(p+.5)-2;
        RGB tint=t.earned==t.available?gold:ice;
        if(here)rect(margin,top+step*p,sw,step-5,white,.95,7);
        else if(p==lb::apronPage||p==lb::dayPage)rect(margin,top+step*p-3,sw,1,white,.19);
        text(fmt("%02d",p+1),margin+17,y,14,here?0xbb4415:dim,Digits);
        text(lb::title(p),margin+55,y,18,here?ink:white,here?Bold:Medium,0,-.2,1.,sw-190);
        if(t.saved)circle(margin+sw-116,y,4.2,here?0x03886c:ice);
        text(fmt("%d / %d",t.earned,t.available),margin+sw-16,y,15,here?ink:t.earned?tint:dim,Digits,1);
        hit(margin,top+step*p,sw,step-5,Click::Tab,p);
    }

    bool day=logPage==lb::dayPage;
    const auto& group=sheet.results[logPage];
    int n=rowCount();
    double name=x+61.,best=x+.603*w,goal=x+.87*w;
    cap(lb::title(logPage),x+1,218,white,0,16.5);
    cap("PERSONAL BEST",best,218,dim,1);
    cap("NEXT MEDAL",goal+8,218,dim,1);
    double block=clamp((bottom-top)*.232,123.,174.);
    double line=(bottom-top-block-16)/n;
    for(int i=0;i<n;++i){
        auto score=group[i];
        auto info=rowInfo(game,{logPage,i},score);
        bool picked=cursor==i;
        double a=top+i*line,h=line-5,cy=a+h/2;
        RGB tint=awardColors[score.rank()];
        rect(x,a,w,h,picked?0x2b3a42:white,picked?.98:.052,7);
        if(picked){rect(x,a+4,4,h-8,accent,1.,2);border(x+.5,a+.5,w-1,h-1,white,.16,6.5);}
        if(score.rank())ribbon(x+32,cy-2,tint);
        else if(score.complete){
            circle(x+32,cy,12,ice,.13);
            stroke({{x+26,cy},{x+30,cy+4},{x+38,cy-5}},ice,2.2);
        }else text(fmt("%02d",i+1),x+32,cy,15,dim,Digits,.5);
        double end=text(info.title,name,cy,19,white,picked?Bold:Medium,0,-.27,1.,.345*w);
        if(score.checkpoint){
            double px=name+end+15;
            rect(px,cy-12,65,24,ice,.145,5);
            text(fmt("%d / %d",score.checkpoint,score.stages),px+32,cy,13.2,ice,Digits,.5);
        }
        text(score.complete?info.best:"—",best,cy,16.4,score.complete?white:dim,Digits,1.,0.,1.,.164*w);
        if(score.gold())text("Gold",goal,cy,17,gold,Bold,1);
        else{
            text(info.next,goal,cy,16.1,awardColors[info.target],Digits,1.,0.,1.,.206*w);
            ribbon(goal+23,cy-2,awardColors[info.target],8.);
        }
        arrowAt(edge-22,cy,picked?white:dim);
        hit(x,a,w,h,Click::Row,i);
    }
    auto selected=group[cursor];
    auto info=rowInfo(game,{logPage,cursor},selected);
    double a=bottom-block-5,b=a+block-34;
    rect(x,a,w,block,ink,.73,9);border(x+.5,a+.5,w-1,block-1,white,.11,8.5);
    cap(day&&selected.checkpoint?"DAY IN PROGRESS":selected.complete?
        selected.rank()==0?"FINISHED":selected.gold()?"GOLD EARNED":selected.rank()==2?"SILVER EARNED":"BRONZE EARNED":"OBJECTIVE",
        x+21,a+24,selected.checkpoint?ice:selected.complete?awardColors[selected.rank()]:dim);
    text(fmt("%d / %d finished   ·   %d gold",progress.done,n,progress.gold),edge-22,a+24,15,muted,Medium,1);
    text(info.goal,x+21,a+53,18.3,white,Medium,0,-.18,1.,w-43);
    string status;
    if(day){
        status=selected.checkpoint?
            fmt("Saved after %d of 5   /   %d medals so far",selected.checkpoint,game.calendar.entries[cursor].session.medals(cursor)):
            "One car across five tests. Gold takes all 15 medals.";
    }else if(selected.gold()){
        status=all.gold==lb::count?"All tests at gold.":"Try to beat your personal best.";
    }else status=fmt("%s target     /     %s",series::rank(info.target),info.next.c_str());
    text(status,x+21,b,16.8,ice,Medium,0,0,1,w-310.);
    double bw=241.;
    rect(edge-bw-14,b-23,bw,46,accent,1.,7);
    capKey(pad?"A":"RETURN",edge-bw,b,pad?32:75);
    text(day?"Open test day":logPage<lb::apronPage?"View brief":"Open test area",
         edge-40,b,17,white,Bold,1,0.,1.,pad?158.:122.);
    hit(edge-bw-14,b-23,bw,46,Click::KeyAction,int(Key::Accept));

    double left=margin,fy=H-54;
    auto hint=[&](string k,string label,int size,Key action=Key::None){
        double next=capKey(k,left,fy,size)+10;
        next+=text(label,next,fy,15.7,white,Medium);
        if(action!=Key::None)hit(left,fy-20,next-left,40,Click::KeyAction,int(action));
        left=next+31;
    };
    hint(pad?"LB  RB":"←  →","Section",pad?70:61);
    hint("↑  ↓","Select",51);
    if(all.done<lb::count)hint(pad?"X":"SPACE","Next unfinished",pad?33:66,Key::Space);
    if(all.done>all.gold)hint(pad?"Y":"R","Improve a finish",33,Key::Reset);
    if(all.saved)hint(pad?"RT":"7","Saved day",42,Key::Seven);
}
} // namespace pg::art
