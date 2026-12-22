#include "circuit_view.hpp"
#include "draw.hpp"
namespace pg::art::lapview {
using namespace ui;
using circuit::Section;
string range(Section s){
    if(s.width==1)return fmt("Gate %02d",s.last());
    return fmt("Gates %02d–%02d",s.first+1,s.last());
}
string timeText(int ticks){
    if(ticks<0)return "—";
    auto ms=std::llround(ticks*spec::tick*1000.);
    return fmt("%lld:%02lld.%03lld",ms/60000,ms/1000%60,ms%1000);
}
namespace {
constexpr RGB ink=0x0b1115,field=0x141e25,soft=0xa2b4be,amber=0xffb562,sky=0x98cdff;
constexpr int count=circuit::gates;
RGB advantage(double delta){return std::abs(delta)<.001?white:delta<0?ice:amber;}
string signedTime(double delta){return std::abs(delta)<.001?"0.000":fmt("%+.3f",delta);}
string lengthText(double x){return x>=1000?fmt("%.2f km",x/1000.):fmt("%.0f m",x);}
double distance(int i){return i*site().length/count;}
void caption(string label,double x,double y,RGB tint=soft,double align=0){
    text(label,x,y,14,tint,Bold,align,.84);
}
}
void readout(Pilot& p){
    auto& g=p.game;
    auto& c=g.timing;
    auto& run=g.progress;
    auto span=c.range;
    double mid=p.width*.5;
    bool started=run.running;
    double y=22,x=28;
    bool split=started&&c.recent>span.first&&run.ticks-c.actual[c.recent].ticks<1175;
    auto d=c.delta;
    bool target=!c.path.empty();
    double width=target?376.:244.;
    rect(x,y,width,split?126:86,ink,.81,10);
    caption(g.drill?"PRACTICE":fmt("CIRCUIT    /    S%d",(run.gate-1)/8+1),x+18,y+23,ice);
    text(timeText(run.ticks),x+17,y+56,33,white,Digits,0,-.8,1,175);
    if(target){
        rect(x+207,y+16,1,55,white,.16);
        if(d.available&&started){
            caption(std::abs(d.seconds)<.005?"LEVEL":d.seconds<0?"AHEAD":"BEHIND",x+225,y+23,soft);
            text(signedTime(d.seconds),x+225,y+55,28,advantage(d.seconds),Digits,0,-.6,1,137);
        }else{
            caption(g.drill?"TARGET":"BEST LAP",x+225,y+23);
            text(timeText(c.reference[span.last()].ticks),x+225,y+55,23,white,Digits,0,-.43,1,135);
        }
    }
    if(split){
        int i=c.recent;
        auto at=c.actual[i],against=c.reference[i];
        rect(x+17,y+84,width-34,1,white,.17);
        text(fmt("Gate %02d",i),x+18,y+104,16,soft,Bold);
        text(timeText(at.ticks),x+107,y+104,18,white,Digits);
        if(against.reached()){
            double v=3.6*(at.speed-against.speed);
            text(fmt("%+.1f km/h",v),x+225,y+104,17,v>=0?ice:amber,Digits);
        }
    }
    if(c.staged){
        rect(mid-198,20,396,84,ink,.88,10);
        text(range(span)+"   ·   "+fmt("%.0f km/h",g.car.speed()*3.6),mid,46,22,white,Bold,.5);
        auto action=p.releasePedals?"Release both pedals to get ready":p.padHints()?
            "RT / LT to start    ·    A to coast":"Gas or brake to start    ·    Return to coast";
        text(action,mid,78,17,ice,Medium,.5);
        return;
    }
    auto& a=g.shown();
    V pos=a.frame().p;
    V goal=g.nextTarget()-pos;
    double bearing=wrap(angle(goal)-angle(a.state.body.r.a));
    auto point=[&](V d){return V{mid-95,54}+rz(-bearing)*d;};
    polygon({point({0,-18}),point({14,14}),point({0,8}),point({-14,14})},accent);
    bool last=span.last()==run.gate;
    text(last?"Finish":fmt("Gate %02d / %02d",run.gate,span.last()),mid,42,24,white,Bold,.5,-.4);
    text(fmt("%.0f m",norm(goal)),mid,73,17,last?ice:white,Medium,.5);
    if(!started&&!p.diagnostics&&!p.monitor&&!p.carActions)
        text("Cross the gates in order. Pick a section to practice at the finish.",mid,p.height-48,
             18,white,Medium,.5,0,1,p.width-710);
}
namespace {
// Use the same spline as the gate test and the live position comparison.
void traceMap(Pilot& p,Section span,double x,double y,double w,double h){
    auto& clock=p.game.timing;
    auto convert=[&](V pos){
        double scale=min((w-24)/1716.,(h-22.)/631.);
        return V{x+w*.5+(pos.x-1056)*scale,y+h*.5-(pos.y-696)*scale};
    };
    rect(x,y,w,h,ink,.72,8);
    for(int pass=0;pass<2;pass++)for(int i=0;i<count;i++){
        bool selected=i>=span.first&&i<span.last();
        if(selected!=bool(pass))continue;
        std::vector<V> points;
        for(int k=0;k<=11;k++)points.push_back(convert(site().at(mix(distance(i),distance(i+1),k/11.)).p));
        bool seen=clock.actual[i+1].reached();
        auto tint=selected?accent:seen?0x839da8u:0x43515cu;
        stroke(points,tint,selected?5.5:3.1);
        auto at=points.back();
        circle(at.x,at.y,selected?4.1:3.2,tint);
        if(!p.game.drill)p.hit(at.x-9,at.y-9,18,18,Click::Section,span.width*1000+i);
    }
    auto pin=[&](double s,RGB color,double r){
        V q=convert(site().at(s).p);
        circle(q.x,q.y,r+2,ink);circle(q.x,q.y,r,color);
    };
    pin(distance(span.last()),accent,6);
    pin(distance(span.first),white,5.7);
    if(p.game.drill)pin(mix(distance(span.first),distance(span.last()),p.marker*.01),ice,4.4);
}

void sectors(Pilot& p,Section span,double x,double y,double w){
    auto& c=p.game.timing;
    bool compared=!c.path.empty();
    for(int k=0;k<3;k++){
        Section s{k*8,8};
        double top=y+57*k;
        bool current=span.first/8==k;
        auto t=circuit::duration(c.actual,s);
        auto ref=circuit::duration(c.reference,s);
        rect(x,top,w,51,current?accent:white,current?.12:.04,6);
        if(current)rect(x+1,top+7,3,37,accent,1,1.5);
        text(fmt("S%d",k+1),x+14,top+25,20,current?accent:white,Bold);
        text(timeText(t),x+53,top+25,20,white,Digits,0,-.4,1,w*.37);
        if(compared&&t>=0&&ref>=0){
            double difference=(t-ref)*spec::tick;
            text(signedTime(difference),x+w-15,top+25,18,advantage(difference),Digits,1,-.38,1,w*.34);
        }else text(range(s),x+w-15,top+25,15,soft,Medium,1,0,1,w*.34);
        p.hit(x,top,w,51,Click::Section,8000+s.first);
    }
}
void gateBars(Pilot& p,Section span,double x,double y,double w){
    auto& c=p.game.timing;
    bool compare=!c.path.empty();
    auto measure=[&](int i){
        Section s{i,1};
        if(!c.actual[i+1].reached())return 0.;
        if(compare)return spec::tick*(circuit::duration(c.actual,s)-circuit::duration(c.reference,s));
        return c.actual[i+1].speed*3.6;
    };
    double peak=compare?.01:1.;
    for(int i=0;i<count;i++)peak=max(peak,abs(measure(i)));
    caption(compare?"TIME PER GATE":"SPEED AT EACH GATE",x,y);
    text(compare?"Above is faster   /   Below is slower":"km/h",x+w,y,15,soft,Medium,1);
    double top=y+21,h=99,z=top+(compare?h*.5:h);
    double step=w/count;
    rect(x+step*span.first,top,step*span.width,h+26,accent,.13,4);
    rect(x+step*span.first,top+h+25,step*span.width,2,accent,1,1.);
    for(int j=0;j<=2;j++)rect(x,top+h*.5*j,w,1,white,j==int(compare?1:2)?.27:.10);
    for(int i=0;i<count;i++){
        auto v=measure(i);
        double value=(compare?v*.5:-v)*(h-9)/peak;
        double a=x+i*step;
        if(c.actual[i+1].reached()){
            if(std::abs(value)<1.)value=value<0?-1.:1.;
            rect(a+step*.19,z+min(0.,value),step*.62,abs(value),compare?advantage(v):sky,1,1);
        }
        bool active=i>=span.first&&i<span.last();
        text(fmt("%02d",i+1),a+step*.5,top+h+14,14,active?white:soft,Digits,.5,-.34);
        p.hit(a,top,step,h+27,Click::Section,span.width*1000+i);
    }
}
void option(Pilot& p,Section s,int width,double x,double y,double w){
    bool selected=s.width==width;
    rect(x,y,w,38,white,selected?.96:.067,6);
    text(width==1?"1 gate":fmt("%d gates",width),x+w*.5,y+19,16,selected?ink:white,Bold,.5);
    p.hit(x,y,w,38,Click::Section,width*1000+s.first);
}
void sectionInfo(Pilot& p,Section s,double x,double y,double w){
    auto& g=p.game;
    auto& c=g.timing;
    double step=w*.25;
    bool ready=g.startsAt(s);
    int now=circuit::duration(c.actual,s),ref=circuit::duration(c.reference,s);
    auto a=c.actual[s.first],b=c.actual[s.last()];
    text(range(s),x,y+6,25,white,Bold,0,-.55);
    text(lengthText(distance(s.width)),x+step*1.14,y+6,20,soft,Digits);
    double button=82.;
    for(auto count:{8,4,1}){
        option(p,s,count,x+w-(button+5)*(count==8?3:count==4?2:1)+5,y-14,button);
    }
    auto stat=[&](int i,const char* key,string value,RGB tint=white){
        caption(key,x+step*i,y+51);
        text(value,x+step*i,y+80,21,tint,Digits,0,-.37,1,step-7);
    };
    auto speed=[](auto& point){return point.reached()?fmt("%.1f km/h",point.speed*3.6):"—";};
    stat(0,"ENTRY",speed(a));stat(1,"EXIT",speed(b));
    stat(2,"TIME",timeText(now));
    auto record=std::find_if(g.sections.begin(),g.sections.end(),[&](auto& t){return t.section==s&&!t.ghost.empty();});
    if(record!=g.sections.end())stat(3,"PRACTICE BEST",timeText(circuit::duration(record->splits,s)),ice);
    else if(now>=0&&ref>=0){
        double diff=(now-ref)*spec::tick;
        stat(3,"VS BEST LAP",signedTime(diff)+" s",advantage(diff));
    }else if(ref>=0)stat(3,"ON BEST LAP",timeText(ref));
    else{
        double peak=0.;
        for(auto& d:c.lineTrace)
            if(d.distance>=distance(s.first)&&d.distance<=distance(s.last()))peak=max(peak,d.speed);
        stat(3,"PEAK SPEED",peak>0.?fmt("%.1f km/h",peak*3.6):"—");
    }
    auto line=ready?"Practice starts with your car as it crossed the white dot.":
        a.reached()?"This start is older than the recording. Choose a later gate.":"Reach this start on the full lap to practice it.";
    text(line,x,y+121,17,ready?soft:amber,Medium,0,0,1,w);
}

void compareSection(Pilot& p,Section span,double x,double y,double w){
    auto& g=p.game;
    auto& c=g.timing;
    auto& initial=g.drill->timing;
    auto entry=c.actual[span.first],exit=c.actual[span.last()];
    double start=distance(span.first),length=distance(span.width);
    double base=x+w*.54+19,space=x+w-base;
    auto row=[&](int i,string name,string value,RGB tint){
        double t=y+47+i*52;
        text(name,base,t,17,soft,Medium);
        text(value,x+w,t,22,tint,Digits,1,-.38,1,space*.52);
        if(i<2)rect(base,t+25,space,1,white,.14);
    };
    row(0,"From your lap",timeText(circuit::duration(initial.actual,span)),white);
    row(1,"Target",timeText(circuit::duration(c.reference,span)),sky);
    row(2,"This attempt",timeText(circuit::duration(c.actual,span)),ice);
    caption("SPEED   /   KM/H",x,y+217);
    auto legend=[&](double right,string label,RGB tint){
        rect(x+w-right-22,y+216,16,2.4,tint,1.,1.);
        text(label,x+w-right,y+217,16,tint,Medium);
    };
    legend(304,"Target",sky);legend(207,"You",ice);legend(130,"Gas",white);legend(48,"Brake",amber);
    double plot=y+240,h=133,left=x+41,width=w-41;
    double peak=20.;
    for(auto line:{&c.lineTrace,&c.path})for(const auto& r:*line)peak=max(peak,3.6*r.speed);
    peak=std::ceil(peak/30.)*30.;
    rect(left,plot,width,h+49,ink,.72,5);
    for(int i=0;i<4;i++){
        double t=plot+h*i/3.;
        text(fmt("%.0f",peak*(3-i)/3),left-10,t,14,soft,Digits,1);
        rect(left,t,width,1,white,.12);
    }
    for(int i=1;i<span.width;i++)rect(left+width*i/span.width,plot,1,h+49,white,.12);
    for(int kind=0;kind<4;kind++){
        std::vector<V> coords;
        auto& history=kind==0?c.path:c.lineTrace;
        for(int i=0;i<=320;i++){
            double f=i/320.;
            auto point=circuit::read(history,start+length*f);
            if(!point)break;
            double level=kind<2?plot+h*(1-sat(3.6*point->speed/peak)):
                plot+h+44.-35.*(kind==2?point->throttle:point->brake);
            coords.push_back({left+width*f,level});
        }
        if(coords.size()>1)stroke(coords,kind==0?sky:kind==1?ice:kind==2?white:amber,kind==1?2.9:1.75,kind==0?.82:1.);
    }
    const double s=start+length*p.marker*.01;
    auto before=circuit::read(c.path,s);
    auto now=circuit::read(c.lineTrace,s);
    double sx=left+width*p.marker*.01;
    rect(sx-.7,plot-3,1.4,h+56,white,.72);
    auto dot=[&](auto& reading,RGB tint){
        if(!reading)return;
        double level=plot+h*(1-sat(3.6*reading->speed/peak));
        circle(sx,level,5.7,ink);circle(sx,level,3.8,tint);
    };
    dot(before,sky);dot(now,ice);
    for(int i=0;i<=100;i++){
        double delta=width*.01;
        p.hit(left+delta*(i-.5),plot,delta+.02,h+49,Click::Section,1000+i);
    }
    auto stat=[&](int i,string key,string value,RGB tint=white){
        double at=x+w*i/4.;
        caption(key,at,y+469);
        text(value,at,y+502,23,tint,Digits,0,-.5,1,w*.25-6.);
    };
    stat(0,"FROM START",fmt("%.0f m",s-start));
    stat(1,"YOUR SPEED",now?fmt("%.1f km/h",3.6*now->speed):"—",ice);
    stat(2,"TARGET SPEED",before?fmt("%.1f km/h",3.6*before->speed):"—",sky);
    double gap=before&&now?now->time-before->time:0.;
    stat(3,"TIME GAP",before&&now?signedTime(gap)+" s":"—",advantage(gap));
    caption("←  →   MOVE ALONG TRACK",x,y+576);
    text(entry.reached()&&exit.reached()?fmt("%.1f km/h in    ·    %.1f km/h out",entry.speed*3.6,exit.speed*3.6):
         "Clock stopped before the end",x+w,y+576,17,soft,Medium,1);
}
}
void analysis(Pilot& p){
    auto& g=p.game;
    auto& c=g.timing;
    auto& result=g.progress.result;
    bool shortRun=bool(g.drill);
    Section s=shortRun?c.range:p.lapSelection;
    double W=p.width,y=p.height*.5-308,l=62;
    caption(shortRun?"PRACTICE    /    "+range(s):"TIMED CIRCUIT    /    "+lengthText(site().length),l,y,accent);
    text(result.message,l,y+66,51,white,Bold,0,-1.62,1,439);
    text(timeText(g.progress.ticks),l,y+150,51,result.valid?ice:amber,Digits,0,-1.52,1,430);
    text(fmt("Peak speed    %.1f km/h",g.progress.peak),l,y+210,18,white,Medium);
    int target=circuit::duration(c.reference,c.range);
    string status;
    double delta=target>0?(g.progress.ticks-target)*spec::tick:0;
    if(!result.valid)status=fmt("CLEARED   %d OF %d GATES",c.recent-c.range.first,c.range.width);
    else if(result.newBest)status=shortRun?"PRACTICE BEST":"PERSONAL BEST";
    else if(target>0)status=shortRun?"VS TARGET":"VS BEST LAP";
    if(target>0&&result.valid)status+="    /    "+signedTime(delta)+" s";
    caption(status,l,y+255,!result.valid?amber:result.newBest?ice:advantage(delta));
    double w=min(W-627.,905.),x=W-59-w;
    rect(x-30,y-39,w+30,674,field,.966,15);
    x-=1;w-=30;
    caption(shortRun?"SECTION    /    "+lengthText(distance(s.width)):"LAP BREAKDOWN",x,y,white);
    caption(!shortRun&&c.path.empty()?"NO PREVIOUS LAP":shortRun?"PRACTICE ONLY":"VS PREVIOUS BEST",x+w,y,soft,1);
    traceMap(p,s,x,y+26,w*.54,165);
    if(shortRun){
        compareSection(p,s,x,y,w);
    }else{
        sectors(p,s,x+w*.54+19,y+26,w*.46-19);
        gateBars(p,s,x,y+224,w);
        sectionInfo(p,s,x,y+419,w);
        rect(x,y+571,w,1,white,.13);
        caption("←  →   CHOOSE SECTION",x,y+598);
        caption(p.padHints()?"LB  RB    LENGTH":"[   ]    LENGTH",x+w,y+598,soft,1);
    }
}
}
