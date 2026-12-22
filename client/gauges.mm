#include "pilot.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
using SV=SheetView;
using D=Zone;
constexpr RGB coal=0x090d11,soft=0xa9bbc5,ink=0x12202b,beam=0x6891ad,amber=0xffac57;
void label(string s,double x,double y,RGB color=soft,double align=0){
    text(s,x,y,12.5,color,Bold,align,1.35);
}
string spanDelta(double n){
    return abs(n)<.005?"0.00":fmt("%+.2f",n);
}
V project(SV v,V p){
    switch(v){
        case SV::Top:case SV::Floor:return {-p.x,p.y};
        case SV::LeftDoor:return {-p.x,-p.z};
        case SV::RightDoor:return {p.x,-p.z};
        case SV::Front:return {p.y,p.x};
        default:return {-p.y,-p.z};
    }
}
bool visible(SV v,const PatchDef& at){
    auto z=at.zone;auto p=at.at;
    switch(v){
        case SV::Floor:
            return p.z<.52&&z!=D::DoorBar&&z!=D::DoorInner&&z!=D::DoorEnd&&!powerUnit(z);
        case SV::Top:return z==D::RoofRail||z==D::Bow||((z==D::APost||z==D::BPost||z==D::CPost)&&p.z>1.17);
        case SV::LeftDoor:case SV::RightDoor:
            return p.y*(v==SV::LeftDoor?1.:-1.)>0.&&(z==D::APost||z==D::BPost||z==D::Sill||
                    z==D::RockerLip||z==D::RoofRail||z==D::LowerRocker||z==D::WheelHouse);
        case SV::Front:
            return p.x>2.36&&(z==D::FrontRail||z==D::UpperRail||z==D::Tower||z==D::CrashBox||
                    z==D::WheelHouse||z==D::Cooling||z==D::Reinforcement);
        case SV::Rear:
            return z==D::EndPanel||z==D::TrunkFloor||z==D::RearBeam||z==D::RearRail||z==D::RearShelf;
        case SV::Dash:return z==D::APost||z==D::DashBar||z==D::ToeBoard;
        default:return false;
    }
}
// The projection can be oblique to a gauge. Always use its true spatial
// length for the readout, even if the ends overlap in this view.
struct RulerPlane {
    double l,t,r,b,scale;
    V center{},offset{};
    SV view;
    RulerPlane(SV v,double x,double y,double x2,double y2):l(x),t(y),r(x2),b(y2),view(v){
        auto ext=[&](V at,double w,double h){
            center=project(v,at);
            scale=min((r-l-70.)/w,(b-t-65.)/h);
        };
        switch(v){
            case SV::Floor:ext({1.373,0,0},4.41,1.76);break;
            case SV::LeftDoor:case SV::RightDoor:ext({1.725,0,.759},1.664,1.274);break;
            case SV::Top:ext({1.196,0,0},1.426,1.283);break;
            case SV::Front:ext({2.937,0,0},1.543,1.135);break;
            case SV::Rear:ext({0.,0.,.61},1.458,.747);break;
            default:ext({0.,0.,.696},1.715,.787);break;
        }
        offset=V{.5*(l+r),.5*(t+b)}-scale*center;
    }
    V operator()(V p)const{return offset+scale*project(view,p);}
    bool inside(V p,double margin=0.)const{return p.x>l+margin&&p.x<r-margin&&p.y>t+margin&&p.y<b-margin;}
    void line(V p,V q,RGB color,double w,double alpha=1.)const{
        for(int i=0;i<2;i++){
            double lo=(i?t:l)+w*.5,hi=(i?b:r)-w*.5;
            if(max(p[i],q[i])<lo||min(p[i],q[i])>hi)return;
            if(p[i]<lo||p[i]>hi)p=mix(p,q,(clamp(p[i],lo,hi)-p[i])/(q[i]-p[i]));
            if(q[i]<lo||q[i]>hi)q=mix(q,p,(clamp(q[i],lo,hi)-q[i])/(p[i]-q[i]));
        }
        if(norm2(q-p)>.05)stroke({p,q},color,w,alpha);
    }
    void backdrop(const ImpactFrame& f)const{
        rect(l,t,r-l,b-t,ink,.91,6);
        double size=scale*(view==SV::Floor?.25:.10);
        for(double x=l+std::fmod(abs(offset.x-l),size);x<r;x+=size)rect(x,t,1,b-t,soft,.09);
        for(double y=t+std::fmod(abs(offset.y-t),size);y<b;y+=size)rect(l,y,r-l,1,soft,.09);
        auto& d=frameDef();
        for(size_t j=0;j<d.links.size();j++){
            auto& m=d.links[j];
            if(m.kind!=JointType::Beam&&m.kind!=JointType::Spot)continue;
            auto& a=d.patch[m.a];auto& u=d.patch[m.b];
            bool joint=m.kind==JointType::Spot;
            if(joint&&a.zone==u.zone)continue;
            if(!visible(view,a)||!visible(view,u))continue;
            V p=(*this)(a.at),q=(*this)(u.at);
            V current=(*this)(a.at+travel(f,m.a)),end=(*this)(u.at+travel(f,m.b));
            line(p,q,soft,1.5,.30);
            if(f.failure[j]<255){
                double w=clamp(scale*min(a.radius,u.radius)*1.32,3.,22.);
                if(!joint)line(current,end,beam,w,.24);
                line(current,end,beam,joint?2.2:1.5,joint?.24:.55);
            }else{
                for(auto at:{current,end})if(inside(at,5.))circle(at.x,at.y,3.8,accent,.55);
            }
        }
        rect(r-19-size*2,b-15,size*2,2,white,.84);
        for(int j:{0,2})rect(r-19-j*size,b-20,2,8,white,.84);
        text(view==SV::Floor?"500 mm":"200 mm",r-19-size,b-31,13.,white,Digits,.5);
    }
};
}
void LabDisplay::Measure::step(int direction){
    if(!active())return;
    auto& g=bodyGrid();
    int n=int(g.spans.size());
    auto view=plane();
    do{selected=wrapI(selected+direction,n);}while(g.spans[selected].view!=view);
}
void Pilot::drawRuler(){
    auto& lab=*game.lab;auto& m=bench.ruler;const auto& g=bodyGrid();
    int k=m.selected;auto view=m.plane();const auto& s=g.spans[k];auto& row=m.series();
    auto& f=lab.view.state.shell.impactFrame;
    double L=342,T=221,R=width-307,B=height-270;
    double y=384,x=38.;
    label("SELECTED SPAN",x,y);
    text(g.marks[s.a].id+"   –   "+g.marks[s.b].id,x,y+34,25.,white,Bold,0,-.45);
    double now=row.changes[lab.index];
    auto value=[&](double pos,string name,double value,RGB shade=white,bool difference=false){
        text(name,x,pos,15.7,muted,Medium);
        text((difference?spanDelta(value):fmt("%.2f",value))+" mm",x+269,pos,16.3,shade,Digits,1);
    };
    value(y+79,"Published",s.nominal);
    value(y+111,"Model at rest",g.length(k));
    value(y+143,"Start of clip",row.start);
    value(y+175,"Current length",row.start+now,ice);
    rect(x,y+199,269,1,white,.18);
    value(y+224,"Peak change",row.changes[row.peak],amber,true);
    value(y+256,"End change",row.remaining,white,true);
    bool severed=f.failure[g.marks[s.a].member]==255||f.failure[g.marks[s.b].member]==255;
    text(severed?"Supporting beam torn":"Measured in 3D",x,y+289,15,severed?accent:soft,Medium);
    text("Body dimensions",L,119,27,white,Bold,0,-.52);
    if(width>1420)text("Fitted reference points",L+244,119,15.7,soft,Medium);
    double tab=(width-L-36)/sheetCount;
    for(int i=0;i<sheetCount;i++){
        bool selected=i==int(view);
        double x0=L+i*tab;
        bool hover=abs(pointerY-177)<22&&pointerX>x0&&pointerX<x0+tab;
        auto& d=m.data.readings[m.data.strongest(SV(i))];
        if(selected||hover)rect(x0+2,155,tab-4,44,white,selected?.105:.055,5);
        if(selected)rect(x0+9,197,tab-18,2,ice);
        text(viewLabel(SV(i)),x0+tab*.5,177,16.,selected?white:soft,selected?Bold:Medium,.5,0,1,tab-29);
        if(abs(d.remaining)>10.)circle(x0+tab-10,165,3.,amber);
        hit(x0+2,155,tab-4,44,Click::Sheet,i);
    }
    RulerPlane paper(view,L,T,R,B);
    paper.backdrop(f);
    std::vector<int> rows;
    for(int i=0;i<int(g.spans.size());i++)if(g.spans[i].view==view)rows.push_back(i);
    double edge=width-38,col=R+22,step=min(45.,(B-T+9.)/rows.size());
    int hover=-1;
    auto pos=[&](int i){return paper(g.marks[i].position(f));};
    std::vector<bool> used(g.marks.size());
    for(size_t j=0;j<rows.size();j++){
        int id=rows[j];const auto& r=g.spans[id];double y0=T+step*(.5+j)-3.;
        bool active=id==k,focus=pointerX>=col&&pointerX<edge&&abs(pointerY-y0)<.5*step;
        if(focus)hover=id;
        used[r.a]=used[r.b]=true;
        double v=m.data.readings[id].changes[lab.index];
        if(active||focus)rect(col,y0-.5*step+1.,edge-col,step-2.,active?ice:white,active?.144:.078,4);
        text(g.marks[r.a].id+"   –   "+g.marks[r.b].id,col+10,y0,15.3,active?ice:white,Digits);
        text(spanDelta(v),edge-9,y0,15.4,active?ice:abs(v)>10.?amber:muted,Digits,1);
        hit(col,y0-step*.5,edge-col,step,Click::Span,id);
        if(!active)paper.line(pos(r.a),pos(r.b),focus?white:beam,focus?2.45:1.55,focus?1.:.64);
    }
    for(int i=0;i<int(used.size());i++)if(used[i]){
        auto p=pos(i);
        if(!paper.inside(p,6))continue;
        circle(p.x,p.y,5.5,coal);circle(p.x,p.y,3.7,soft);
    }
    V a=pos(s.a),b=pos(s.b);
    V first=paper(g.marks[s.a].position(lab.clip.frames.front().shell.impactFrame));
    V last=paper(g.marks[s.b].position(lab.clip.frames.front().shell.impactFrame));
    paper.line(first,last,white,1.5,.8);
    paper.line(a,b,ice,3.1);
    for(int i:{s.a,s.b}){
        V p=pos(i),o=i==s.a?first:last;
        paper.line(o,p,amber,2.);
        if(paper.inside(o,3))circle(o.x,o.y,3.,white);
        if(!paper.inside(p,5.))continue;
        circle(p.x,p.y,11,ice,.32);
        circle(p.x,p.y,7.6,coal);circle(p.x,p.y,5.1,ice);
        double xx=clamp(p.x,L+29,R-29);
        double yy=p.y<.5*(T+B)?p.y-25:p.y+25;
        if(yy<T+11)yy=p.y+24;
        if(yy>B-11)yy=p.y-24;
        rect(xx-25,yy-12,50,24,coal,.93,4);
        text(g.marks[i].id,xx,yy,15.,ice,Bold,.5);
    }
    rect(L,B+29,23,2,white,.76);text("Start",L+31,B+30,15,muted,Medium);
    rect(L+100,B+29,23,3,ice);text("Now",L+131,B+30,15,muted,Medium);
    rect(L+194,B+29,23,2,amber);text("Travel",L+225,B+30,15,muted,Medium);
    text(fmt(padHints()?"%s   /   LS":"%s   /   K  L",hover<0?s.name:g.spans[hover].name),R,B+30,15.3,white,Medium,1);
    label("CHANGE    /    MM",edge-9,B+30,soft,1);
}
void Pilot::drawSpanChart(double x,double y,double w,double h){
    auto& lab=*game.lab;
    auto& clip=lab.clip;
    int n=lab.end();if(n<=0)return;
    scrubX=x;scrubW=w;
    auto move=[&](int i){return bench.footwell>=0?clip.intrusion.history[i].movement[bench.footwell]:
        bench.ruler.series().changes[i];};
    auto contact=[&](int i){return bench.footwell>=0?clip.intrusion.force[i]:clip.trace[i].load;};
    double force=5000.,low=-.05,high=.05;
    for(int i=0;i<=n;++i){
        low=min(low,move(i));high=max(high,move(i));force=max(force,contact(i));
    }
    double scale=(h-4)/(high-low);
    auto dy=[&](double change){return y+2+scale*(high-change);};
    rect(x,y+1,w,h,white,.04,4);
    rect(x,dy(0),w,1,ice,.42);
    std::vector<V> load,values;
    int lastTick=-9000;
    for(int i=0;i<=n;i++){
        auto& m=clip.trace[i];double xx=x+w*i/n;
        int tick=int(std::round(m.ms/50.));
        if(tick>lastTick&&abs(m.ms-tick*50.)<1.01){
            lastTick=tick;
            rect(xx,y-1,tick?1:1.67,h+6,white,tick?.14:.46);
            if(xx>x+12&&xx<x+w-12)text(fmt("%d",tick*50),xx,y+h+16,12.2,tick?soft:white,Mono,.5);
        }
        load.push_back({xx,y+h*(1.-contact(i)/force)});
        values.push_back({xx,dy(move(i))});
    }
    stroke(load,accent,2.1,.86);stroke(values,ice,2.5);
    V a=values[lab.index];
    rect(a.x-.85,y-6,1.7,h+12,white,.95);circle(a.x,y-6,4.2,white);
    circle(a.x,a.y,6.,coal);circle(a.x,a.y,4.42,ice);
    text("ms",x+w,y+h+16,12.4,muted,Medium,1.);
    hit(x-6,y-9,w+12,h+36,Click::Seek);
}
}
