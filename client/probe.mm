#include "panelview.hpp"
#include "pilot.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB coal=0x090d11,soft=0xa9bbc5;
struct Project {
    V position,front,right,up;
    Pose body;
    double focal,cx,cy,near;
    Project(const Frame& f,double width,double height){
        auto& cam=f.camera;
        auto& pose=f.interpolated->pose;
        // Apply the same off-axis view as the Metal projection, in the
        // vehicle frame. The camera may stay still while the shell rebounds.
        body=pose;
        position=pose.local(cam.position);
        front=pose.r.inv(unit(cam.target-cam.position));
        right=unit(cross(front,pose.r.inv(cam.up)),Y);up=unit(cross(right,front),Z);
        focal=.5*height/std::tan(.5*cam.fov*deg);
        cx=.5*width*(1.+cam.shift);cy=.5*height;near=cam.near;
    }
    V operator()(V at)const{
        V d=at-position;
        double z=dot(d,front);
        if(z<=near)return {-1.e6,-1.e6,-1};
        return {cx+dot(d,right)*focal/z,cy-dot(d,up)*focal/z,z};
    }
};
int fitting(const PatchDef& d){
    auto i=int(d.at.y<0);
    switch(d.zone){
        case Zone::Lamp:return mountIndex(Fitting::Headlamp,i);
        case Zone::TailLamp:return mountIndex(Fitting::RearLight,i);
        case Zone::Nose:return mountIndex(Fitting::Fascia,i);
        case Zone::Apron:return mountIndex(Fitting::RearCover,i);
        default:return -1;
    }
}
struct Connections {
    std::array<int,3> link{-1,-1,-1};
    std::array<int,3> pickup{};
    std::array<const char*,3> names{};
    explicit operator bool()const{return link[0]>=0;}
};
Connections group(int patch){
    const auto& d=frameDef();
    const auto& g=d.patch[patch];
    int part=fitting(g),door=doorOf(g.zone,g.at);
    if(part>=0){
        const auto& a=d.assemblies[part];
        return {a.link,a.pickup,{"Inner","Lower","Outer"}};
    }
    Connections r;
    if(powerUnit(g.zone)){
        r.link=d.isolators[g.zone==Zone::FrontDrive?0:1];
        r.names={"Left","Right",g.zone==Zone::FrontDrive?"Front":"Rear"};
    }else if(g.zone==Zone::Hood||g.zone==Zone::LockCarrier){
        r.link=d.closures[4];
        r.names={"Left","Right","Latch"};
    }else if(door>=0){
        r.link=d.closures[door];
        r.names={"Upper","Lower","Latch"};
    }else return r;
    for(int j=0;j<3;j++){
        auto& b=d.links[r.link[j]];
        Zone z=d.patch[b.a].zone;
        r.pickup[j]=z==Zone::DoorEnd||z==Zone::Hood||powerUnit(z)?b.a:b.b;
    }
    return r;
}
string jointName(int id,int k){
    const auto& link=frameDef().links[k];
    auto components=group(id);
    for(int j=0;j<3;j++)if(components.link[j]==k){
        if(link.kind==JointType::Latch)return frameDef().patch[id].zone==Zone::Hood?"Hood latch":"Door latch";
        return string(components.names[j])+(link.kind==JointType::Hinge?" hinge":
               link.kind==JointType::Isolator?" mount":" lug");
    }
    return "Attachment";
}
int selectAt(const Project& proj,const ImpactFrame& f,bool original,int layer,int strip,V pixel){
    const auto& d=frameDef();
    PanelView part{f,proj.body};
    // A structural view exposes the internal sections. Test their projected
    // spans first so the fine skin cage does not intercept every click.
    int id=-1;
    double best=1.e30;
    if(layer==LabDisplay::bearingLayer){
        for(int i=0;i<int(d.patch.size());i++)if(f.bearing[i].peak){
            V p=proj(part.at(i));
            if(p.z<=0)continue;
            double distance=norm2(p.flat()-pixel);
            if(distance>sq(proj.focal*.018/p.z+11.))continue;
            double score=distance+.45*p.z;
            if(score<best){best=score;id=i;}
        }
        if(id>=0)return id;
    }
    if(layer>=3)for(auto& b:d.links){
        if(b.kind!=JointType::Beam||!part.connected(b.a,b.b))continue;
        V a=proj(part.at(b.a)),z=proj(part.at(b.b));
        if(min(a.z,z.z)<=0)continue;
        V line=(z-a).flat();
        double t=sat(dot(pixel-a,line)/max(1.e-7,norm2(line)));
        V test=mix(a,z,t);
        double r=proj.focal*d.patch[b.a].radius*.76/test.z+6;
        double distance=norm2(test.flat()-pixel);
        if(distance>sq(r))continue;
        double score=test.z+.113*distance/sq(r);
        if(score<best){best=score;id=t<.5?b.a:b.b;}
    }
    if(id>=0)return id;
    // The sample spacing varies by projection face. Select a visible
    // neighbour, preferring the closest layer over the far door or wheel.
    for(int i=0;i<(strip>=2?int(d.patch.size()):d.outer);++i){
        if(!original&&!f.visible(i))continue;
        auto& g=d.patch[i];
        if(strip){
            using Z=Zone;
            if(g.zone==Z::Hood)continue;
            if(strip>=3&&(g.zone==Z::Nose||g.zone==Z::Wing||g.zone==Z::Lamp))continue;
            if(strip>=5&&(g.zone==Z::Reinforcement||g.zone==Z::LowerBeam||g.zone==Z::LockCarrier))continue;
            if(i>=d.outer&&g.at.x<2.34)continue;
            if(i>=d.outer&&original&&f.shed[i]==ImpactFrame::absent)continue;
        }
        V p=proj(part.at(i,original));
        if(p.z<=0)continue;
        double r=proj.focal*max(.069,1.51*g.radius)/p.z+3;
        double d2=norm2(p.flat()-pixel)/sq(r);
        if(d2>1.)continue;
        double score=p.z+.205*d2;
        if(score<best){id=i;best=score;}
    }
    return id;
}
void locator(Pilot& pilot,const Project& proj,const ImpactLab& lab,const GaugeTrace& t,bool original,bool layers,double W,double H){
    int id=t.id;
    auto& hit=lab.view.state.shell.impactFrame;
    auto& origin=lab.clip.frames.front().shell.impactFrame;
    auto& g=t.samples[lab.index];
    PanelView part{hit,proj.body};
    V displaced=proj(part.at(id,original));
    V initial=proj(PanelView{origin,lab.clip.frame(0)}.at(id));
    auto visible=[&](V q){return q.z>0&&q.x>332&&q.x<W-12&&q.y>84&&q.y<H-241;};
    if(!visible(displaced))return;
    V pos=displaced.flat();
    auto ring=[&](V a,RGB color,double r){
        border(a.x-r,a.y-r,r*2,r*2,coal,.93,r,4.);
        border(a.x-r,a.y-r,r*2,r*2,color,1,r,1.8);
    };
    if(!original&&visible(initial)&&norm(pos-initial.flat())>19){
        V from=initial.flat();
        double length=norm(pos-from);
        V d=unit(pos-from);
        int n=max(1,int((length-17.)/9.));
        for(int i=0;i<n;++i){
            V a=from+d*mix(6.,length-11.,i*1./n);
            V b=from+d*mix(6.,length-11.,(i+.66)/n);
            stroke({a,b},coal,4.2,.96);stroke({a,b},white,1.9);
        }
        ring(from,white,5.1);
    }
    // Expose the three attachment pairs on the selected side. Small
    // squares are anchors on the car, circles are lugs on the part.
    Connections m=layers?Connections{}:group(id);
    if(!original&&layers&&hit.bearing[id].peak){
        V b=proj(part.at(hit.bearing[id].other));
        if(visible(b)){
            stroke({pos,b.flat()},coal,5.2,.92);
            stroke({pos,b.flat()},0xffbf43,2.4);
            ring(b,0xffbf43,7.4);
        }
    }
    if(m&&!original){
        for(int j=0;j<3;j++){
            auto& link=frameDef().links[m.link[j]];
            int n=m.pickup[j],k=link.a==n?link.b:link.a;
            V a=proj(part.at(n)),b=proj(part.at(k));
            if(!visible(a)||!visible(b))continue;
            bool lost=hit.failure[m.link[j]]==255;
            bool active=t.joint==m.link[j];
            RGB tint=lost?accent:active?0xffce68:ice;
            pilot.hit(a.x-11,a.y-11,22,22,Click::Fastener,m.link[j]);
            auto segment=[&](V x,V z){
                stroke({x,z},coal,3.8,.82);stroke({x,z},tint,1.6);
            };
            if(lost){segment(a,mix(a,b,.36));segment(mix(a,b,.64),b);}
            else segment(a,b);
            rect(b.x-4,b.y-4,8,8,coal,.93,1);rect(b.x-2.7,b.y-2.7,5.4,5.4,tint,1,1);
            if(norm(pos-a.flat())>13.)ring(a,tint,5.6);
            if(active)ring(b,tint,8.);
        }
    }
    ring(pos,ice,9.3);
    circle(pos.x,pos.y,4.7,coal);circle(pos.x,pos.y,3.3,ice);
    if(original)return;
    string sectionName=t.joint<0?section(frameDef().patch[id].zone).name:jointName(id,t.joint);
    double labelW=clamp(sectionName.size()*8.+99.,153.,246.);
    double signX=pos.x>W-labelW-65?-1:1;
    double signY=pos.y<216?1:-1;
    V a=pos+V{signX*9,signY*9},b=pos+V{signX*47,signY*47};
    double x=b.x+(signX<0?-labelW:0);
    stroke({a,b},coal,3);stroke({a,b},ice,1.3);
    rect(x,b.y-18,labelW,36,coal,.922,6);
    text(sectionName,x+12,b.y,14.4,white,Medium,0,0,1,labelW-91.);
    text(fmt("%.0f mm",g.travel*1.e3),x+labelW-12,b.y,15.2,ice,Digits,1);
}
}
void Pilot::measurePanel(int id){
    auto& lab=*game.lab;
    bench.probe=lab.clip.probe(id);
    if(bench.probe)lab.playing=false;
}
void Pilot::measureFastener(int link){
    if(!bench.probe||bench.bearings())return;
    auto mounts=group(bench.probe.id);
    if(!mounts)return;
    for(int j=0;j<3;j++)if(mounts.link[j]==link){
        auto& lab=*game.lab;
        lab.playing=false;
        bench.probe=lab.clip.probe(mounts.pickup[j],bench.probe.joint==link?-1:link);
        return;
    }
}
void Pilot::pickPanel(double x,double y){
    if(bench.sectionView){pickSection(x,y);return;}
    const auto& f=frame(width/height);
    Project projector(f,width,height);
    int id=selectAt(projector,game.lab->view.state.shell.impactFrame,bench.original,f.damageView,f.strip,{x,y});
    measurePanel(bench.probe.id==id?-1:id);
}
void Pilot::drawPickups(){
    auto& lab=*game.lab;
    auto& data=lab.clip.signals;
    Project project(frame(width/height),width,height);
    auto& f=lab.view.state.shell.impactFrame;
    std::array<V,stationLimit> placed{};
    int total=0;
    // Leader lines end at the moving pickups. Numbered discs are shifted
    // only in screen space, to keep closely stacked locations selectable.
    for(int id=3;id<data.count;id++){
        bool active=id==bench.channel;
        if(!active&&!bench.pickups)continue;
        const auto& p=*data.station(id);
        V base=project(bench.original?p.at:p.position(f));
        if(base.z<=0||base.x<329||base.x>width-14||base.y<92||base.y>height-260)continue;
        V a=base.flat();
        int j=id-3;
        V outward=j<2?X:j<4?-X:j==4?X+Z:j==5?X-Y:j==6?-Y:j==7?X:-X;
        double preferred=angle(outward.flat());
        double best=1.e12;V v{};
        for(double r:{38.,54.,72.,97.,126.,157.})for(int dir=0;dir<16;dir++){
            double theta=dir*pi/8.;
            V b=a+r*heading(preferred+theta);
            if(b.x<353||b.x>width-29||b.y<194||b.y>height-327)continue;
            double score=(r-38.)*.77+27.*(1.-cos(theta));
            for(int i=0;i<total;i++)
                score+=100.*sq(max(0.,47.-norm(b-placed[i])));
            for(int k=3;k<data.count&&bench.pickups;k++)if(k!=id){
                auto& tap=*data.station(k);
                V t=project(bench.original?tap.at:tap.position(f));
                if(t.z>0.)score+=2.*sq(max(0.,25.-norm(t.flat()-b)));
            }
            if(score<best){best=score;v=b;}
        }
        if(best>1.e7)continue;
        placed[total++]=v;
        bool hover=norm2(v-V{pointerX,pointerY})<sq(21.);
        RGB tint=active?accent:hover?white:ice;
        stroke({a,v},coal,4.0);stroke({a,v},tint,1.8);
        circle(a.x,a.y,6.,coal);circle(a.x,a.y,4.,tint);
        circle(v.x,v.y,19.,coal);
        circle(v.x,v.y,17.,tint);
        if(!active&&!hover)circle(v.x,v.y,15.2,0x101921);
        text(fmt("%d",p.number),v.x,v.y,15.,active?white:hover?coal:ice,Bold,.5);
        hit(v.x-21,v.y-21,42,42,Click::Pickup,id);
    }
}
void Pilot::drawMeasurement(double x,double y,double w){
    const auto& lab=*game.lab;
    const auto& t=bench.probe;
    Project projector(frame(width/height),width,height);
    if(!bench.sectionView)locator(*this,projector,lab,t,bench.original,bench.bearings(),width,height);
    auto& g=t.samples[lab.index];
    const auto& def=frameDef();
    const auto& d=def.patch[t.id];auto& s=section(d.zone);
    text(fmt("%s   /   %04d",t.joint>=0?"JOINT":isSkin(d.zone)?"PANEL":"STRUCTURE",t.joint>=0?t.joint:t.id),x,y,12.7,ice,Bold,0,1.36);
    rect(x+w-75,y-14,75,29,white,.115,6);
    text("I   Clear",x+w-37,y,14.,white,Medium,.5);
    hit(x+w-76,y-17,78,35,Click::KeyAction,int(Key::Inspect));
    int part=fitting(d);
    text(t.joint>=0?jointName(t.id,t.joint):part<0?s.name:fmt("%s   /   %s",s.name,part%2?"R":"L"),x,y+34,22.,white,Bold);
    text(t.joint>=0?fmt("%s   /   %s",s.name,abs(d.at.y)<.037?"Centre":d.at.y<0?"R":"L"):
         fmt("%s   /   %.2f mm",s.metal().name,s.gauge),x,y+61,15.5,muted,Medium);
    auto row=[&](double yy,string title,string display,RGB tint=white){
        text(title,x,yy,15.4,muted,Medium);text(display,x+w,yy,16.,tint,Digits,1);
    };
    auto mounts=group(t.id);
    const auto& state=lab.view.state.shell.impactFrame;
    if(mounts&&!bench.bearings()){
        for(int j=0;j<3;j++){
            int link=mounts.link[j];double w2=(w-10.)/3.,left=x+j*(w2+5.);
            auto failure=state.failure[link];
            RGB color=failure==255?accent:failure?0xffce68:ice;
            rect(left,y+76,w2,28,color,t.joint==link?.31:.11,4.);
            if(t.joint==link)border(left,y+76,w2,28,color,.86,4.,1.);
            text(mounts.names[j],left+w2*.5,y+90,14.6,color,Bold,.5);
            if(failure==255)rect(left+9,y+90,w2-18,1.3,color);
            hit(left,y+76,w2,28,Click::Fastener,link);
        }
    }else if(bench.bearings()){
        auto b=lab.view.state.shell.impactFrame.bearing[t.id];
        if(b.peak){
            text(fmt("Touches   %s",section(def.patch[b.other].zone).name),x,y+90,15.4,0xffce68,Medium,0,0,1,w-39);
            rect(x+w-30,y+76,30,27,white,.14,4);
            text("J",x+w-15,y+90,14.4,white,Bold,.5);
            hit(x,y+76,w,28,Click::KeyAction,int(Key::Events));
        }else text("No inner contact yet",x,y+90,15.4,muted,Medium);
    }else row(y+90,"Est. yield stress",fmt("%.0f MPa",s.metal().yield));
    rect(x,y+111,w,1,white,.214);
    for(int i=0;i<3;i++){
        double col=x+i*(w+9)/3.;
        text(std::array{"X  mm","Y  mm","Z  mm"}[i],col,y+131,13.2,soft,Medium);
        double mm=g.shift[i]*1000;
        text(fmt("%+.1f",abs(mm)<.05?0.:mm),col,y+157,19.5,ice,Digits);
    }
    rect(x,y+179,w,1,white,.214);
    if(t.joint>=0){
        const auto& b=def.links[t.joint];
        bool released=state.failure[t.joint]==255;
        row(y+202,"Connection",released?"Released":state.failure[t.joint]?"Damaged":"Attached",released?accent:ice);
        row(y+230,"Plastic slip",fmt("%.1f mm",1000*norm(g.set)));
        row(y+258,"Est. shear yield",fmt("%.2f kN",b.tension*lab.clip.spec.yield*.001));
        if(released&&t.release>=0)row(y+286,"First open",fmt("%+.1f ms",lab.clip.trace[t.release].ms),accent);
        else row(y+286,"Damage",fmt("%.0f%%",100.*state.failure[t.joint]/255.));
        return;
    }
    row(y+202,"Permanent set",fmt("%.1f mm",1000*norm(g.set)));
    row(y+230,"Plastic work",fmt("%.1f J",g.work));
    if(!bench.bearings()&&d.zone==Zone::Cooling){
        const auto& core=lab.view.state.shell.cooler;
        row(y+258,"Fan / bow",fmt("%s   %.1f mm",core.jammed?"Seized":"Free",1000*core.bow),core.jammed?accent:ice);
        row(y+286,"Coolant leak",core.flow>0.?fmt("%.1f mL/s",1.e6*core.flow):
            core.fill<.01?"Empty":"Sealed",core.hole>0.?accent:ice);
    }else if(!bench.bearings()&&powerUnit(d.zone)){
        int unit=d.zone==Zone::FrontDrive?0:1;
        for(int j:{0,1}){
            auto& u=lab.view.state.shell.impactFrame.joints[unit*2+j];
            row(y+258+j*28,j?"Right shaft":"Left shaft",u.failed?"Open":fmt("%+.1f mm",1000.*u.plunge),u.failed?accent:white);
        }
    }else if(bench.bearings()){
        auto b=lab.view.state.shell.impactFrame.bearing[t.id];
        row(y+258,"Inner impulse",fmt("%.1f N s",g.bearingImpulse));
        row(y+286,"Peak pair load",fmt("%.2f kN",b.load()*.001),b.peak?0xffce68:white);
    }else if(mounts){
        int held=0;for(int link:mounts.link)held+=state.failure[link]!=255;
        int pad=-1;
        if(part>=4)for(int j=0;j<int(def.foam.size());j++)if(def.foam[j].a==t.id){pad=j;break;}
        if(part>=0&&part<4)row(y+258,"Lamp circuit",state.mounts[part].disconnected?"Open":"Connected",
                                state.mounts[part].disconnected?accent:ice);
        else if(pad>=0){
            float strain=state.foam[pad].strain;
            row(y+258,"Absorber",strain>=float(Absorber::release)?"Expelled":fmt("%.0f%% strain",100.*strain),strain>.5?accent:ice);
        }else row(y+258,"Contact impulse",fmt("%.1f N s",g.impulse));
        row(y+286,"Mounts retained",fmt("%d / 3",held),held==3?ice:accent);
    }else{
        row(y+258,"Contact impulse",fmt("%.1f N s",g.impulse));
        row(y+286,"Failed links",fmt("%d / %d",g.lost,int(def.adjacency[t.id].size())),g.lost?accent:white);
    }
}
}
