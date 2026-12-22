#include "pilot.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
using D=Zone;
using Room=Compartment;
constexpr RGB coal=0x090d11,soft=0xa9bbc5,ink=0x11202b,beam=0x77a5c2,amber=0xffac57;
void label(string s,double x,double y,RGB color=soft,double align=0){
    text(s,x,y,12.5,color,Bold,align,1.35);
}
struct View {
    double l,t,r,b,scale;
    V pivot{},u{},v{};
    View(double x,double y,double x2,double y2,int hand,int view):l(x),t(y),r(x2),b(y2){
        V line=view?V{.281,hand*.888,.377}:V{.851,hand*.407,.343};
        u=-unit(left(line));
        v=unit(cross(line,u));
        pivot={2.199,hand*.485,.65};
        scale=min((r-l-51.)/(view?1.235:1.027),(b-t-39.)/1.055);
    }
    V operator()(V p)const{
        V x=p-pivot;
        return {.5*(l+r)+scale*dot(u,x),.5*(t+b)+scale*dot(v,x)};
    }
    bool inside(V p,double margin=0.)const{return p.x>l+margin&&p.x<r-margin&&p.y>t+margin&&p.y<b-margin;}
    void line(V p,V q,RGB color,double w,double alpha=1.)const{
        for(int i=0;i<2;++i){
            double lo=(i?t:l)+w*.5,hi=(i?b:r)-w*.5;
            if(max(p[i],q[i])<lo||min(p[i],q[i])>hi)return;
            if(p[i]<lo||p[i]>hi)p=mix(p,q,(clamp(p[i],lo,hi)-p[i])/(q[i]-p[i]));
            if(q[i]<lo||q[i]>hi)q=mix(q,p,(clamp(q[i],lo,hi)-q[i])/(p[i]-q[i]));
        }
        if(norm2(q-p)>.05)stroke({p,q},color,w,alpha);
    }
};
}
void Pilot::drawFootwell(){
    auto& lab=*game.lab;auto& side=lab.clip.intrusion;
    auto& marks=Room::sideOf(side.hand);
    auto& now=side.history[lab.index];
    auto& end=side.history.back();
    auto& f=lab.view.state.shell.impactFrame;
    auto& first=lab.clip.frames.front().shell.impactFrame;
    auto& d=frameDef();
    int id=bench.footwell,hand=side.hand;
    int peak=side.peak(id);
    double L=342,T=162,R=width-455,B=height-266;
    double y=384,x=38.;
    label("MOVEMENT",x,y);
    text(Room::names[id],x,y+34,25.,white,Bold,0,-.45);
    auto measure=[&](double pos,string name,double value,RGB shade=white){
        text(name,x,pos,15.7,muted,Medium);
        text(fmt("%.1f mm",value),x+269,pos,16.3,shade,Digits,1);
    };
    measure(y+74,"Current",now.movement[id],ice);
    measure(y+104,"Peak",side.history[peak].movement[id],amber);
    measure(y+134,"End of clip",end.movement[id]);
    rect(x,y+156,269,1,white,.18);
    label("FLOOR FOLD",x,y+178);
    auto& web=f.web[hand<0];
    measure(y+208,"Travel",web.x*1000.);
    measure(y+238,"Permanent fold",web.set*1000.);
    text("Plastic work",x,y+268,15.7,muted,Medium);
    text(fmt("%.2f kJ",web.work*.001),x+269,y+268,16.3,white,Digits,1);
    text("Footwell intrusion",L,119,27,white,Bold,0,-.52);
    if(width>1400)text(hand<0?"Right seat":"Left seat",L+258,119,16,soft,Medium);
    View view(L,T,R,B,hand,bench.projection);
    rect(L,T,R-L,B-T,ink,.91,6);
    for(double x=L+14;x<R;x+=.1*view.scale)rect(x,T,1,B-T,soft,.068);
    for(double y=T+12;y<B;y+=.1*view.scale)rect(L,y,R-L,1,soft,.068);
    Room::Origin start{},current{};
    for(int j=0;j<Room::anchors;++j){
        start[j]=marks.rear[j].position(first);current[j]=marks.rear[j].position(f);
    }
    Pose ref=Room::align(start,current);
    // Project the same spinning wheel and crush planes as the 3D view.
    // The amber cross is a pressure-weighted centre for this 2 ms bin.
    int corner=hand<0;
    auto& w=lab.view.state.wheels[corner];
    auto& tr=w.transfer;
    auto& prev=lab.clip.frames[max(0,lab.index-1)].wheels[corner].transfer;
    Pose root=lab.view.frame();
    V hub=root.local(lab.view.hub(corner));
    M spin=(w.detached?ortho(w.freeFront,w.freeAxis):root.r*rz(w.angle)*rx(-hand*w.camber))*ry(w.phase);
    double impulse=tr.impulse-prev.impulse;
    auto project=[&](V p){
        p-=w.form.axis*(max(0.,dot(p,w.form.axis)-WheelForm::root)*w.form.stroke/(spec::radius-WheelForm::root));
        V v=spin*p;
        if(w.form.face>0.)v+=w.form.normal*(.981*max(0.,-dot(v,w.form.normal)-w.form.face));
        return view(ref.local(hub+root.r.inv(v)));
    };
    for(int rim=0;rim<3;++rim){
        V previous{};
        for(int j=0;j<=96;++j){
            double a=2.*pi*j/96.;
            V radial{cos(a),0.,sin(a)};
            V p=project(radial*(rim==2?spec::rim:w.rad)+Y*((rim==0?-.088:.088)*hand));
            if(j)view.line(previous,p,amber,rim==1?2.45:1.55,rim==0?.23:impulse>.1?.88:.51);
            if(j<96&&rim==2&&j%16==0)view.line(project(Y*.07),p,amber,1.35,.27);
            previous=p;
        }
    }
    auto visible=[&](int i){
        V at=d.patch[i].at;D z=d.patch[i].zone;
        return at.y*hand>=.0&&at.x>=1.55&&at.z<1.23&&
            (z==D::WheelHouse||z==D::Sill||z==D::RockerLip||z==D::InnerSill||
             z==D::APost||z==D::ToeBoard||z==D::FloorBeam||z==D::DashBar);
    };
    for(int pass=0;pass<2;++pass){
        for(int j=0;j<int(d.links.size());++j){
            auto& m=d.links[j];
            if(!visible(m.a)||!visible(m.b))continue;
            bool weld=m.kind==JointType::Spot;
            if(weld&&d.patch[m.a].zone==d.patch[m.b].zone)continue;
            if(m.kind!=JointType::Beam&&!weld)continue;
            auto p=[&](int i){
                V a=d.patch[i].at;
                return pass?view(ref.local(a+travel(f,i))):view(a+travel(first,i));
            };
            V a=p(m.a),b=p(m.b);
            if(!pass){
                if(!weld)view.line(a,b,soft,2.,.39);
            }else if(f.failure[j]<255){
                if(!weld)view.line(a,b,beam,view.scale*.044,.21);
                view.line(a,b,beam,weld?1.7:2.1,weld?.31:.74);
            }else if(!weld){
                for(auto at:{a,b})if(view.inside(at,5.))circle(at.x,at.y,3.8,accent,.65);
            }
        }
    }
    for(int pass=0;pass<2;++pass)for(int j=0;j<Room::count;++j){
        auto g=Room::group(j);
        bool active=g==id;
        if(pass!=int(active))continue;
        V a=view(marks.mark[j].position(first)),b=view(ref.local(marks.mark[j].position(f)));
        RGB tint=now.disconnected[j]?accent:active?ice:white;
        if(view.inside(a,6))circle(a.x,a.y,4.7,soft,.48);
        view.line(a,b,tint,active?3.:1.8);
        if(!view.inside(b,10))continue;
        if(active)circle(b.x,b.y,13,ice,.24);
        circle(b.x,b.y,active?9.:7.,coal);
        circle(b.x,b.y,active?6.6:4.7,tint);
        if(view.inside(b,40)&&active){
            string value=marks.mark[j].id;
            double x=b.x+(hand<0?27.:-27.);
            rect(x-15,b.y-10,30,20,coal,.91,3);
            text(value,x,b.y,13.2,tint,Digits,.5);
        }
        hit(b.x-11,b.y-11,22,22,Click::Footwell,int(g));
    }
    if(impulse>.01){
        V p=view(ref.local((tr.firstMoment-prev.firstMoment)/impulse));
        if(view.inside(p,16)){
            circle(p.x,p.y,14,accent,.33);circle(p.x,p.y,9,coal);
            for(V d:{X,Y})view.line(p-d*6,p+d*6,amber,2.7);
        }
    }
    double tick=.2*view.scale;
    rect(R-19-tick,B-15,tick,2,white,.84);
    for(int j:{0,1})rect(R-19-j*tick,B-20,2,8,white,.84);
    text("200 mm",R-19-.5*tick,B-31,13.,white,Digits,.5);
    text(bench.projection?"Side view":"Cabin view",L+19,T+23,15.2,white,Bold);
    text(fmt("%s   /   %s   /   %.1f mm dent",wheelName(corner),w.detached?"Released":"Attached",w.form.stroke*1000.),
         R-19,T+23,15.,amber,Digits,1);
    text(now.valid?fmt("Rear reference fit    %.2f mm",now.error):"Rear reference detached",L,B+29,15.7,now.valid?muted:accent,Medium);
    text("K  L    Select",R,B+29,15.7,soft,Medium,1.);
    double col=R+25,edge=width-38;
    label("LOCATION",col,T+12);
    label("NOW",edge-176,T+12,ice,1);
    label("END",edge-98,T+12,white,1);
    label(side.reference?"IIHS":"PEAK",edge-9,T+12,amber,1);
    double maxMM=80.;
    for(int i=0;i<Room::Count;++i)maxMM=max(maxMM,side.history[side.peak(i)].movement[i]);
    double step=min(65.,(B-T-121)/int(Room::Count));
    for(int i=0;i<Room::Count;++i){
        double y=T+39+step*(.5+i);
        bool hover=abs(pointerY-y)<step*.49&&pointerX>col-9&&pointerX<edge;
        bool selected=i==id;
        if(selected||hover)rect(col-9,y-.48*step,edge-col+9,step*.96,white,selected?.113:.051,5);
        double value=now.movement[i];
        text(Room::names[i],col,y-5,16.,selected?white:muted,selected?Bold:Medium);
        text(fmt("%.1f",value),edge-176,y-5,16.3,ice,Digits,1.);
        text(fmt("%.1f",end.movement[i]),edge-98,y-5,16.3,white,Digits,1.);
        double a=side.reference?(hand<0?rightTest[0].mm[i]:leftTest[0].mm[i]):side.history[side.peak(i)].movement[i];
        double b=side.reference&&hand<0?rightTest[1].mm[i]:a;
        string range=!side.reference?fmt("%.1f",a):a<0?"—":a==b?fmt("%.0f",a):fmt("%.0f–%.0f",min(a,b),max(a,b));
        text(range,edge-9,y-5,16,amber,Digits,1);
        double s=(edge-col-11)/maxMM;
        rect(col,y+12,edge-col-11,3,white,.125);
        rect(col,y+12,s*value,3,ice,.93);
        for(double q:{a,b})if(q>=0.)rect(col+q*s-.75,y+9,1.5,9,amber);
        hit(col-7,y-.49*step,edge-col+7,step*.98,Click::Footwell,i);
    }
    double footer=T+45+step*int(Room::Count);
    rect(col,footer,edge-col,1,white,.16);
    text("All values in millimetres",col,footer+23,15.1,white,Medium);
    text(side.reference?(hand<0?"IIHS    CEP2501   /   VTP2510":"IIHS    VTN2510"):"Your drive    /    Section measurements",col,footer+53,15.1,amber,Medium);
    text(side.reference?"Published post-test values, rounded to 10 mm":"Peak movement during this clip",col,footer+79,15.1,soft,Medium);
    text(id<=Room::Upper?"Largest of three points":id==Room::Rocker?"Mean inward movement, three points":"One point on the toe board",col,B+29,15.5,muted,Medium);
}
}
