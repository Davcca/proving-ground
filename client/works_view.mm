#include "works_view.hpp"
#include "medal_card.hpp"
namespace pg::art::plant {
using namespace ui;
namespace {
using Event=works::Event;
constexpr RGB coal=0x10181e,field=0x17252f,dusk=0xa7bcc7,orange=0xff9949,
              danger=0xff7966,ranks[]={0xabc1cb,0xf5a567,0xc0d5df,0xffd06a};
constexpr const char* objectives[]={
    "Hold the bridge as close to level as possible",
    "Cross both rails with the least body roll",
    "Cross three bridges with the lightest touch",
    "Tip all twelve plates as fast as possible",
    "Jump as far as you can and land softly"};
constexpr const char* detail[]={
    "The weight of the car must balance the return spring. Watch the signed distance.",
    "The left pivot comes first. Both rails must rock past horizontal.",
    "The steepest bridge comes last. Every tire counts, including the rear pair.",
    "Each plate counts once. The clock stops at the checkered line.",
    "Touch down on the far deck. A load above 30 kN on any tire ends the attempt."};
void cap(string line,double x,double y,RGB color=dusk,double align=0.,double size=12.3){
    text(line,x,y,size,color,Bold,align,1.27);
}
string metric(int i,double value,bool table=false){
    switch(Event(i)){
        case Event::Center:return fmt(table?"%.1f° from level":"%.2f° from level",value);
        case Event::Twin:return fmt(table?"%.1f° roll":"%.2f° roll",value);
        case Event::Steps:return fmt(table?"%.0f kN":"%.2f kN",value);
        case Event::Keys:return fmt(table?"%.1f s":"%.3f s",value);
        case Event::Flight:return fmt(table?"%.1f m":"%.2f m",value);
        default:return {};
    }
}
struct Elevation {
    double x,y,width,height;
    void draw(int lane,const tilt::Bank* bank=nullptr,const Car* car=nullptr)const{
        int lo=tilt::first[lane],hi=tilt::first[lane+1];
        const auto& d=tilt::decks[lo];const auto& last=tilt::decks[hi-1];
        double a=d.pin.y-d.half.y,b=last.pin.y+last.half.y,maximum=0.;
        bool twin=lane==1||lane==3;
        for(int i=lo;i<hi;i++){
            auto& o=tilt::decks[i];maximum=max(maximum,2.*o.half.y*sin(o.limit)+.004);
        }
        double scale=(width-12)/(b-a),rise=(height*(twin?.31:.67))/maximum;
        auto map=[&](V p,int row=0){
            return V{x+6.+(p.y-a)*scale,y+height*(twin?(row?.97:.42):.90)-rise*p.z};
        };
        for(int j=0;j<=int(twin);j++){
            auto u=map(V{0,a},j),v=map(V{0,b},j);
            stroke({u,v},white,1.2,.26);
        }
        for(int i=lo;i<hi;i++){
            const auto& r=tilt::decks[i];
            int row=twin?(i-lo)%2:0;
            RGB paint=row||r.direction<0.?ice:orange;
            V fulcrum=map(r.pin,row),base=map(r.pin.flat(),row);
            V pad=X*min(11.,scale*.68);
            polygon({base-pad,fulcrum,base+pad},dusk,.59);
            if(!bank){
                auto other=r.pose(-2.*r.limit);
                V q=map(other*V{0,-r.half.y,r.half.z},row),v=map(other*V{0,r.half.y,r.half.z},row);
                stroke({q,v},dusk,1.45,.29);
            }
            auto pose=bank?bank->pose(i):r.pose(0.);
            V p=map(pose*V{0,-r.half.y,r.half.z},row),q=map(pose*V{0,r.half.y,r.half.z},row);
            double thick=min(6.,height*.035);
            stroke({p,q},paint,thick,.95);
            circle(fulcrum.x,fulcrum.y,thick*.96,field);
            circle(fulcrum.x,fulcrum.y,thick*.61,paint);
            if(bank&&car){
                for(int k=0;k<4;k++){
                    auto& w=car->state.wheels[k];
                    if(w.detached||w.load<80.||abs(w.contact.x-r.pin.x)>r.half.x||
                       abs(w.contact.y-r.pin.y)>r.half.y)continue;
                    V foot=map(w.contact,row);
                    stroke({foot,foot-Y*min(23.,w.load*.002)},white,2.);
                    circle(foot.x,foot.y,3.8,white);
                }
            }
        }
        if(car){
            double at=car->state.body.p.y;
            if(at>a&&at<b){
                double px=map(car->state.body.p).x;
                stroke({{px,y-3},{px,y+height}},white,1.,.51);
            }
        }
    }
};
}
const char* objective(int id){return objectives[id];}
string scoreText(int id,double value,bool goal){return metric(id,value,goal);}
void results(Pilot& p,double x,double y,double w){
    int i=p.station-worksFirst;
    medalCard(x,y,w,i,p.game.machinery,works::goals[i],metric);
}
void diagram(Pilot& p,double x,double y,double w){
    int i=p.station-worksFirst;
    double h=.6*w,dx=x+w*.5;
    rect(x,y,w,h,field,.93,9);border(x,y,w,h,white,.16,9);
    cap("THE WORKS     /     W"+std::to_string(i+1),x+23,y+24,ice);
    cap(i==4?"LAUNCH  +  CATCH":works::number(i)==1?"1 PIVOT":fmt("%d PIVOTS",works::number(i)),x+w-22,y+24,dusk,1);
    text(objectives[i],x+22,y+58,25,white,Bold,0,-.55,1,w-43);
    for(int k=0;k<4;k++)rect(x+28,y+95+k*(h-212)*.3333,w-56,1,white,.052);
    Elevation{x+26,y+86,w-52,h-196}.draw(i);
    double base=y+h-71;
    double speed=p.flying?(p.entrySpeed()?p.entrySpeed():start(works::location(i)).flying*3.6):0.;
    const auto& d=tilt::decks[tilt::first[i]];
    string caption=i==3?"EACH PLATE":i==4?"GAP":"SPAN";
    double span=i==4?tilt::decks[19].pin.y-tilt::decks[19].half.y*cos(tilt::decks[19].limit)-
                         d.pin.y-d.half.y*cos(d.limit):2.*d.half.y;
    auto mark=[&](double u,string which,string value){
        cap(which,u,base-15,dusk,.5);
        text(value,u,base+10,19,white,Digits,.5);
    };
    mark(x+.18*w,"APPROACH",speed?fmt("%.0f km/h",speed):"Standing");
    mark(dx,caption,fmt("%.2f m",span));
    mark(x+.82*w,i>=2&&i!=4?"STEEPEST":"ENTRY",fmt("%.1f°",tilt::decks[i==4?18:tilt::first[i+1]-1].limit/deg));
    rect(x+20,y+h-41,w-40,1,white,.095);
    text(detail[i],x+22,y+h-21,15.4,white,Medium,0,0,1,w-45);
}

void score(Pilot& p){
    auto& r=p.game.crossing;
    const auto& c=p.game.car;
    bool shortForm=p.diagnostics||p.carActions;
    double x=32.,y=25.,w=422.,h=shortForm?82.:121.;
    rect(x,y,w,h,coal,.84,9.);
    string label=start(works::location(r.id)).label;
    cap("W"+std::to_string(r.id+1)+"    /    "+label,x+18,y+23,ice,0,13.);
    text(fmt("%.3f s",r.seconds()),x+w-18,y+23,16,muted,Digits,1);
    string main,tip,rank;
    RGB shade=white,badge=ice;
    if(r.done()){
        if(r.finished()){
            int k=works::award(r.id,r.value);
            main=metric(r.id,r.value);
            rank=k?series::rank(k):"Finish";badge=ranks[k];
            tip=!r.persisted?"Score in memory only":r.newBest?"Personal best":"Try for a new best";
        }else{
            shade=danger;
            switch(r.outcome){
                case works::Outcome::Edge:main="Outside the lane";tip="Stay centered between the rails";break;
                case works::Outcome::Broken:main="Car disabled";tip="Try a slower approach";break;
                case works::Outcome::Overload:main=fmt("%.1f kN   /   over limit",r.peak);tip="Keep each tire under 30 kN";break;
                case works::Outcome::Timeout:main="Time up";tip="Finish within 90 seconds";break;
                default:
                    if(r.event()==Event::Center){main="Past the pivot";tip="Brake sooner and hold still";}
                    else if(r.event()==Event::Flight){main="Missed the landing";tip="Aim for the far deck";}
                    else{main=fmt("%d / %d tipped",r.crossed(),works::number(r.id));tip="Tip every deck past level";}
            }
        }
    }else if(r.event()==Event::Center){
        double angle=c.state.bridges.angle(0)/deg;
        main=fmt("%+.2f°     %.2f / 1.50 s",angle,r.held*spec::tick);
        if(!r.ticks)tip="Move to the balance point";
        else if(r.held)tip="Hold still";
        else if(abs(r.offset)<.045)tip="On target   /   Hold the brake";
        else if(r.offset>0.)tip=fmt("Forward   %.2f m",r.offset);
        else tip=fmt("Reverse   %.2f m",-r.offset);
    }else if(r.event()==Event::Flight){
        main=r.air>0.?fmt("%.2f m   /   %s",r.air,r.landed?"landed":"airborne"):
            fmt("%.0f m to takeoff",max(0.,207.-c.state.body.p.y));
        tip=r.landed?"Keep straight to the line":"Stay under 30 kN per tire";
        rank=fmt("%.1f kN",r.peak);badge=r.peak>26.?orange:ice;
    }else{
        main=r.event()==Event::Twin?fmt("%.2f° peak roll",r.roll):r.event()==Event::Steps?
            fmt("%.2f kN peak",r.peak):fmt("%d / 12 tipped",r.crossed());
        tip=r.event()==Event::Keys?"Cross the checkered line":
            fmt("%d / %d past level",r.crossed(),works::number(r.id));
        rank=fmt("%.1f m",max(0.,r.distance));
    }
    text(main,x+18,y+59,26,shade,Bold,0,-.55,1,w-(rank.empty()?32:142));
    if(!rank.empty())text(rank,x+w-18,y+59,18,badge,Bold,1);
    if(shortForm)return;
    text(tip,x+18,y+95,16.3,muted,Medium,0,0,1,w-160);
    if(r.done()){
        rect(x+w-120,y+79,104,31,white,.16,5.);
        text(p.padHints()?"Y    Retry":"R    Retry",x+w-68,y+94,15.,white,Bold,.5);
        p.hit(x+w-128,y+74,120,40,Click::KeyAction,int(Key::Reset));
    }else text(fmt("%.1f km/h",norm(c.state.v)*3.6),x+w-17,y+95,16,white,Digits,1);
}
void gauge(Pilot& p){
    if(p.monitor||p.diagnostics||p.carActions)return;
    auto& c=p.game.car;auto& r=p.game.crossing;
    auto& bank=c.state.bridges;
    double x=32.,y=p.height-202.,w=307.,h=161.;
    rect(x,y,w,h,coal,.85,10.);
    auto label=r.event()==Event::Center?"BALANCE":r.event()==Event::Twin?"LEFT  /  RIGHT":
               r.event()==Event::Keys?"TWELVE PLATES":r.event()==Event::Flight?"TAKEOFF  /  LANDING":"THREE DECKS";
    cap(label,x+16,y+22,ice);
    text(fmt("%.1f kN",r.peak),x+w-14,y+22,15.,white,Digits,1);
    Elevation{x+13.,y+41.,w-26.,76.}.draw(r.id,&bank,&c);
    double line=y+136.;
    if(r.event()==Event::Center){
        double center=x+w*.5;
        rect(x+18,line-2,w-36,4,white,.16,2);
        rect(center-10,line-3,20,6,ice,.85,3);
        double px=center+clamp(r.offset,-.52,.52)*245.;
        circle(px,line,7.,coal);
        circle(px,line,5.,abs(r.offset)<.04?ice:white);
    }else{
        int n=works::number(r.id);double step=(w-32.)/n;
        for(int i=0;i<n;i++){
            int index=tilt::first[r.id]+i;
            double u=x+16+i*step;
            if(n<=3){
                double speed=bank.angle(index)/deg;
                text(fmt("%+.1f°",speed),u+step*.5,line,16.,white,Digits,.5);
            }else{
                bool tipped=r.tipped&(1u<<i);
                rect(u+2,line-5,step-4,9.,tipped?ice:white,tipped?.98:.22,2.);
            }
        }
    }
}
std::optional<Camera> actionCamera(const Game& g){
    const auto& c=g.shown();const auto& bank=c.state.bridges;
    auto pos=c.state.body.p;
    if(!bank.near(c.spec.road,pos,24.))return {};
    auto id=works::index(g.loc);
    if(id<0||id>=works::count||abs(pos.x-tilt::track[id])>5.||pos.y>works::finish(id)+17.)return {};
    const auto& d=tilt::decks[tilt::first[id]];
    double toward=smooth(d.half.y+6.,.8,abs(d.pin.y-pos.y));
    V focus=pos-Z*.1;
    Camera camera;
    if(id==0){
        focus.y=mix(pos.y+1.,d.pin.y+.37,toward);
        camera={focus+V{10.7,-2.5+toward*2.5,2.1-toward*1.6},focus,Z,31.};
    }else if(id==4){
        V target=d.pin+V{0.,17.,1.};
        double near=smooth(15.,3.,abs(target.y-pos.y));
        focus=mix(focus+Y*1.45,target,.62*near);
        camera={focus+V{12.,-1.,2.},focus,Z,38.};
    }else{
        focus.y+=.97;
        camera={focus+V{8.45,3.8,2.43},focus,Z,36.};
    }
    return camera;
}
std::optional<SpotView> spot(const Pilot& p,bool replay){
    if(!replay&&(!p.showCrossing()||p.game.crossing.after()>4.5))return {};
    auto lens=actionCamera(p.game);
    if(!lens)return {};
    double w=clamp(p.width*.276,334.,468.),h=.558*w;
    double y=!replay&&p.config.video.monitor?200.:103.;
    return SpotView{*lens,{(p.width-w-42.)/p.width,y/p.height,w/p.width,h/p.height}};
}
void cameraLabel(Pilot& p,double x,double y,double w){
    const auto& c=p.game.shown();auto& bank=c.state.bridges;
    int id=works::index(p.game.loc);
    int index=tilt::first[id];
    for(int k=index+1;k<tilt::first[id+1];k++)
        if(abs(c.state.body.p.y-tilt::decks[k].pin.y)<abs(c.state.body.p.y-tilt::decks[index].pin.y))index=k;
    rect(x+w-204,y+10,194,23,coal,.86,4.);
    text(fmt("%+.1f°    %+.1f kNm",bank.angle(index)/deg,bank.at[index].moment*.001),
         x+w-107,y+21.5,14.,white,Digits,.5,0,1,183.);
}
} // namespace pg::art::plant
