#include "highloop.hpp"
#include "medal_card.hpp"

namespace pg::art::highloop {
using namespace ui;
namespace {
using Event=loop::Event;
using Stage=loop::Stage;
constexpr RGB coal=0x10181e,field=0x22303a,graph=0x152129,blue=0x98afb9,orange=0xff9949,
              danger=0xff7966,ranks[]={0xabc1cb,0xf5a567,0xc0d5df,0xffd06a};
constexpr const char* objectives[]={
    "Keep all four tires loaded through the loop","Stay airborne upside down, then land cleanly",
    "Carry the most speed over the crown","Launch, loop and stop on the center mark",
    "Turn around and take the loop in both directions"};
constexpr const char* detail[]={
    "Any finish earns bronze. Clear the deck without a scrape for silver.",
    "Only time with all four tires off the deck counts. A scrape voids the run.",
    "Cross the top, then return to the pad without the body touching the deck.",
    "Hold still for 0.35 s inside the box. Your distance from the center decides the score.",
    "Drive 90 m beyond the loop before turning back. The clock runs through both passes."};
void cap(string line,double x,double y,RGB color=blue,double align=0.,double size=12.3){
    text(line,x,y,size,color,Bold,align,1.3);
}
string metric(int i,double value,bool table=false){
    switch(Event(i)){
        case Event::Four:return std::array{"Finish","Finish","No scrape","No lift or scrape"}[clamp(int(value),0,3)];
        case Event::Float:return fmt(table?"%.2f s in air":"%.3f s in air",value);
        case Event::Speed:return fmt(table?"%.0f km/h":"%.2f km/h",value);
        case Event::Stop:return fmt(table?"Within %g m":"%.3f m off",value);
        case Event::Twice:return fmt(table?"Within %g s":"%.3f s",value);
        default:return "";
    }
}
void chevron(V tip,V direction,double size,RGB color){
    V t=direction*size,n=left(t)*.67;
    stroke({tip-t-n,tip,tip-t+n},color,size*.415);
}
struct Elevation {
    double x,y,scale;
    V pos(V p)const{return {x+(p.x-arch::sections()[180].at.x)*scale,y-p.z*scale};}
    void draw(double width,bool inset,Event event,double arc=-1.,bool back=false)const{
        auto& sections=arch::sections();
        RGB main=inset?0x77929e:0x9db0b9;
        V a=pos(arch::start),b=pos(loop::exit());
        double thick=inset?3.3:5.5;
        for(int angle:{13,25,40,58})for(int i:{angle,360-angle}){
            auto p=pos(sections[i].at);
            stroke({p,{p.x,y}},blue,inset?1.:2.2,.53);
        }
        stroke({{x-width*.5,y},a},main,thick,.76);
        stroke({b,{x+width*.5,y}},main,thick,.76);
        // Keep the crossing legs visually distinct on the side elevation.
        for(int half:{1,0}){
            std::vector<V> line;
            for(int i=180*half;i<=180*(half+1);i+=3)line.push_back(pos(sections[i].at));
            stroke(line,graph,thick*2.35,.93);
            stroke(line,main,thick);
        }
        if(arc>=0.){
            std::vector<V> line;
            for(int i=0;i<360;i+=4){
                auto& q=sections[back?360-i:i];
                if((back?arch::length()-q.s:q.s)>arc)break;
                line.push_back(pos(q.at));
            }
            line.push_back(pos(arch::sample(back?arch::length()-arc:arc).at));
            if(line.size()>1)stroke(line,ice,thick);
        }else{
            int lo=event==Event::Float?148:event==Event::Speed?171:0;
            int hi=360-lo;
            if(event!=Event::Stop){
                std::vector<V> line;
                for(int i=lo;i<=hi;i++)line.push_back(pos(sections[i].at));
                stroke(line,accent,thick+.9);
            }
            for(int i:{31,98,220,292}){
                V p=pos(sections[i].at),dir=sections[i].along;
                chevron(p,{dir.x,-dir.z},8.9,white);
            }
            for(int i:{1,2})chevron({a.x-21.*i,y},X,8.,ice);
            if(event==Event::Twice){
                for(int i:{1,2})chevron({b.x+21.*i,y},-X,8.,ice);
            }else if(event==Event::Stop){
                rect(x+width*.5-56,y-21,42,30,ice,.24,2);
                border(x+width*.5-56,y-21,42,30,ice,.96,2,2);
                stroke({{x+width*.5-35,y-26},{x+width*.5-35,y+11}},ice,2);
            }
        }
    }
};
}
const char* objective(int id){return objectives[id];}
string scoreText(int id,double value,bool goal){return metric(id,value,goal);}
void results(Pilot& p,double x,double y,double w){
    int i=p.station-loopFirst;
    medalCard(x,y,w,i,p.game.loops,loop::goals[i],metric);
}
void diagram(Pilot& p,double x,double y,double w){
    int i=p.station-loopFirst;auto e=Event(i);
    double h=.6*w,dx=x+w*.5,top=y+89,dy=y+h-102;
    auto crown=arch::sections()[180];
    Elevation shape{dx,dy,(dy-top-30.)/crown.at.z};
    double speed=p.flying?(p.entrySpeed()?p.entrySpeed():start(loop::location(i)).flying*3.6):0.;
    rect(x,y,w,h,field,1.,9);border(x,y,w,h,white,.13,9);
    cap("OBJECTIVE",x+22,y+26,ice);
    text("90 s",x+w-22,y+26,15,blue,Digits,1);
    text(objectives[i],x+21,y+59,25.,white,Bold,0,-.4,1,w-42);
    rect(x+17,top,w-34,dy+24-top,graph,1.,6.);
    for(int j=1;j*32<w-37;j++)rect(x+17+32*j,top+2.,1.,dy+20.-top,white,.045);
    for(double height:{0.,10.,20.,30.,40.,50.,crown.at.z}){
        double yy=dy-height*shape.scale;
        rect(x+19,yy,w-38,1,white,height>57?.17:.063);
    }
    shape.draw(w-82,false,e);
    V peak=shape.pos(crown.at);
    circle(peak.x,peak.y,6.,white);
    double left=x+w*.233,right=x+w*.772;
    double level=top+(dy-top)*.455;
    stroke({{dx+9,peak.y}, {right+41,peak.y}},white,1.2,.25);
    cap("APPROACH",left,level-15,ice,.5);
    text(speed?fmt("%.0f km/h",speed):"Standing",left,level+13,20,white,Digits,.5);
    cap("HEIGHT",right,level-15,ice,.5);
    text(fmt("%.2f m",crown.at.z),right,level+13,20,white,Digits,.5);
    int kit=p.trialKit().value_or(p.game.setup.load.kit).height();
    auto tip=kit<40?"Low clearance     /     Try Raised to avoid a scrape":
             i==3?"110 m braking lane     /     Stop on the cross":
             i==4?"Two passes     /     One car":
             "8 m wide     /     16 m radius at the top";
    text(tip,x+22,y+h-52,16.,kit<40?orange:ice,Medium,0,0,1,w-45);
    text(detail[i],x+22,y+h-23,15.4,white,Medium,0,0,1,w-45);
}


namespace {
string ruling(loop::Outcome reason){
    using O=loop::Outcome;
    switch(reason){
        case O::Edge:return "Over the edge";
        case O::Fall:return "Lost the loop";
        case O::TurnedBack:return "Rolled back";
        case O::Timeout:return "Time up";
        case O::Scrape:return "Body touched deck";
        default:return "Missed the finish";
    }
}
}
void score(Pilot& p){
    if(p.monitor)return;
    const auto& g=p.game;
    const auto& r=g.stunt;const auto& c=g.car;
    bool shortForm=p.diagnostics||p.carActions;
    double x=32,y=25,w=421,h=shortForm?83.:121.;
    rect(x,y,w,h,coal,.84,9);
    string name=start(loop::location(r.id)).label;
    cap("H"+std::to_string(r.id+1)+"    /    "+name,x+18,y+23,ice,0,13.);
    text(fmt("%.3f s",r.seconds()),x+w-18,y+23,16,muted,Digits,1);
    string headline,tip,rank;
    RGB shade=white,badge=ice;
    if(r.done()){
        if(r.finished()){
            int k=loop::award(r.id,r.value);
            headline=metric(r.id,r.value);
            rank=k?series::rank(k):"Finish";badge=ranks[k];
            tip=!r.persisted?"Score in memory only":r.newBest?"Personal best":
                r.event()==Event::Float&&!k?"Try a slower approach":"Try for a new best";
        }else{
            headline=ruling(r.outcome);shade=danger;
            tip=r.outcome==loop::Outcome::Fall?"Try more speed":r.outcome==loop::Outcome::Scrape?
                "Go taller or slow down":"Retry the same start";
        }
    }else if(r.stage==Stage::Park){
        double range=dot(loop::stop()-c.state.body.p,unit(X+Y*arch::pitch));
        headline=abs(range)<5.?fmt("%.2f m from center",r.distance):
            fmt(range<0?"%.1f m past box":"%.1f m to stop",abs(range));
        tip=r.parked?"Hold still":"Stop inside the mint box";
    }else if(r.stage==Stage::Turn){
        double remain=loop::exit().x+loop::turnLine-c.state.body.p.x;
        headline=!r.turnClear?fmt("%.0f m to turn line",max(0.,remain)):"Turn and go back";
        tip=!r.turnClear?"Pass the amber line":"Line up on the same road";
    }else if(r.stage==Stage::Approach){
        auto kit=c.spec.load.kit;
        headline=fmt("%s   %+d mm",kit.tune().name,kit.height());
        tip=g.coastingStart?"Release the pedals to coast":r.returning?"Return through the loop":
            "Line up at the foot of the loop";
    }else{
        loop::Loads loads(c);
        rank=loads.planted?fmt("%d / 4",loads.planted):"AIR";
        if(loads.planted<4)badge=orange;
        headline=r.event()==Event::Float?fmt("%.3f s in air",r.airtime()):r.topSpeed?
            fmt("%.1f km/h at top",r.topSpeed):fmt("%.1f m high",c.state.body.p.z);
        tip=r.scraped?"Body touched deck":r.event()==Event::Twice?(r.returning?"Pass 2 of 2":"Pass 1 of 2"):
            r.event()==Event::Four&&r.lifted?"Tire lifted":
            r.stage==Stage::Climb?"Climbing":"Bring it home";
    }
    text(headline,x+18,y+58,25,shade,Bold,0,-.52,1,w-128);
    if(!rank.empty())text(rank,x+w-18,y+58,21.,badge,Bold,1);
    if(shortForm)return;
    text(tip,x+18,y+95,16.3,muted,Medium,0,0,1,w-160);
    if(r.done()){
        rect(x+w-120,y+79,104,31,white,.16,5.);
        text(p.padHints()?"Y    Retry":"R    Retry",x+w-68,y+94,15.,white,Bold,.5);
        p.hit(x+w-128,y+74,120,40,Click::KeyAction,int(Key::Reset));
    }else text(fmt("Peak %.2f×",max(r.peak,loop::Loads(c).weight)),x+w-17,y+95,16.,white,Digits,1);
}
void gauge(Pilot& p){
    if(p.monitor||p.diagnostics||p.carActions)return;
    auto& g=p.game;auto& c=g.car;auto& r=g.stunt;
    loop::Loads loads(c);
    double x=32.,y=p.height-202.,w=298.,h=161.;
    rect(x,y,w,h,coal,.80,10.);
    V pos=c.state.body.p;
    if(r.stage==Stage::Park||(r.finished()&&r.event()==Event::Stop)){
        cap("STOP BOX",x+17,y+23,ice);
        V along=unit(X+Y*arch::pitch),d=pos-loop::stop();
        V target{x+94.,y+92.};
        double length=18.;
        rect(target.x-length*3.7,target.y-length*2.36,length*7.4,length*4.72,ice,.12,3);
        border(target.x-length*3.7,target.y-length*2.36,length*7.4,length*4.72,ice,.88,3,2);
        stroke({target-Y*42,target+Y*42},white,1.3);
        stroke({target-X*66,target+X*66},white,1.3);
        auto point=target+V{clamp(dot(along,d)*length,-77.,77.),clamp(-dot(left(along),d)*length,-51.,51.)};
        circle(point.x,point.y,7.,white);
        circle(point.x,point.y,4.,accent);
    }else{
        cap(r.returning?"RETURN":"HIGH LOOP",x+17,y+23,ice);
        Elevation shape{x+103,y+136,1.53};
        shape.draw(166.,true,r.event(),r.arc,r.returning);
        V at=shape.pos(pos);
        at.x=clamp(at.x,x+22.,x+185.);
        at.y=clamp(at.y,y+20.,y+136.);
        circle(at.x,at.y,8.,coal);
        circle(at.x,at.y,5.7,white);
        circle(at.x,at.y,3.8,accent);
    }
    rect(x+200.,y+17,1,h-34,white,.16);
    cap("LOAD",x+249,y+23,blue,.5,11.4);
    text(fmt("%.2f×",loads.weight),x+249,y+52,21,white,Digits,.5);
    for(int i=0;i<4;i++){
        auto& wheel=c.state.wheels[i];
        double xx=x+222+(i%2)*30,yy=y+78+33*(i/2);
        bool inAir=wheel.load<1.||wheel.detached;
        double level=clamp(wheel.load/18500.,0.,1.);
        rect(xx,yy,23.,27.,white,.16,4.);
        if(inAir)text("–",xx+11.5,yy+11,20,orange,Bold,.5);
        else rect(xx,yy+(1.-level)*27.,23.,27.*level,level>.85?orange:ice,1,3.);
    }
}
std::optional<Camera> actionCamera(const Game& game){
    const auto& c=game.shown();
    if(!archOpen(c.spec.road))return {};
    V point=c.state.body.p;
    if(!arch::paved(point))return {};
    arch::SurfacePoint q;
    bool moving=arch::query(point,5.,q);
    Camera camera;
    if(moving&&q.s>1.&&q.s<arch::length()-1.){
        double sign=q.s<arch::sections()[226].s?-1.:1.;
        V focus=point+q.up*1.35;
        V eye=focus+Y*(sign*23.)+q.up*7.;
        camera={eye,focus,Z,31.};
    }else if(point.x>loop::exit().x+13.){
        // Keep the stop box in frame on the final approach.
        double near=smooth(36.,3.,gap(point,loop::stop()));
        V focus=mix(point,loop::stop(),near*.49);
        V eye=focus+V{3.,-17.+near*15.,7.+near*14.};
        camera={eye,focus,Z,35.};
    }else{
        auto& a=arch::sections()[180];
        V mid=a.at-Z*28.;
        camera={mid-Y*116.,mid,Z,35.};
    }
    return camera;
}
std::optional<SpotView> spot(const Pilot& p,bool replay){
    if(!replay&&(!p.showStunt()||p.game.stunt.after()>4.5))return {};
    auto lens=actionCamera(p.game);
    if(!lens)return {};
    double w=clamp(p.width*.268,334.,468.),h=.558*w;
    double y=!replay&&p.config.video.monitor?200.:103.;
    return SpotView{*lens,{(p.width-w-42.)/p.width,y/p.height,w/p.width,h/p.height}};
}
void cameraLabel(Pilot& p,double x,double y,double w){
    const auto& c=p.game.shown();
    rect(x+w-200,y+10,190,23,coal,.86,4.);
    text(fmt("%.1f km/h    %.2f× load",norm(c.state.v)*3.6,loop::Loads(c).weight),
         x+w-105,y+21.5,14.,white,Digits,.5,0,1,177.);
}
} // namespace pg::art::highloop
