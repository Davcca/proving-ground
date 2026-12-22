#include "pilot.hpp"
#include "draw.hpp"
#include <cmath>

namespace pg::art {
namespace tires {
Reading::Reading(const Car& c,int i){
    auto& a=c.state;
    auto& w=a.wheels[i];
    at=hub=c.hub(i);
    if(w.detached){status=Status::Off;return;}
    if(w.load<1.){status=Status::Air;return;}
    load=w.load;
    at=w.contact;
    // Car::place supplies an initial static load but no contact solve.
    // In particular a staged car has yet to determine its road surfaces.
    if(w.tire.band[0].load+w.tire.band[1].load+w.tire.band[2].load<1.)return;
    status=Status::OnRoad;
    normal=unit(w.normal,Z);
    V axis=a.body.r*rz(w.angle)*rx(-side(i)*w.camber)*Y;
    forward=unit(cross(axis,normal),a.body.r*heading(w.angle));
    left=cross(normal,forward);
    road=w.force;
    // fx, fy are the sum of the three band readings in tire coordinates.
    // Resolve these in the mean contact plane for display. Sidewall,
    // water drag and the individual band normals remain in 'road'.
    shear=forward*w.fx+left*w.fy;
    limit=w.grip;
    used=limit>.01?norm(shear)/limit:0.;
    // Positive spin is excess belt speed. The rubber at the bottom of
    // a spinning drive tire moves BACKWARD relative to the surface.
    spin=w.slip*max(1.25,abs(w.surfaceSpeed));
    sliding=left*w.sideSpeed-forward*spin;
}
Projection::Projection(const Camera& c,double width,double height){
    position=c.position;front=unit(c.target-c.position);
    right=unit(cross(front,c.up),Y);up=unit(cross(right,front),Z);
    lens=.5*height/std::tan(.5*deg*c.fov);
    cx=width*.5*(1.+c.shift);cy=height*.5*(1.-c.raise);near=c.near;
}
std::optional<V> Projection::pixel(V p)const{
    V delta=p-position;
    double z=dot(delta,front);
    if(z<near)return {};
    return V{cx+dot(delta,right)*lens/z,cy-dot(delta,up)*lens/z};
}
} // namespace tires
// Colour measures the extra radius lost in one casing sector. Keep
// the range fixed across cars, sessions and the two ends of the tire.
uint32_t tires::wearColor(double meters){
    constexpr double levels[]={0.,22.,65.,125.,205.};
    constexpr RGB ink[]={0x46dfd0,0xffe684,0xff943f,0xff405d,0xff42bd};
    double um=meters*1.e6;
    int k=0;
    while(k<3&&um>levels[k+1])++k;
    double f=smooth(levels[k],levels[k+1],um);
    RGB hue=0;
    for(int bits:{0,8,16}){
        auto channel=[&](int i){return double((ink[i]>>bits)&255);};
        hue|=RGB(mix(channel(k),channel(k+1),f)+.5)<<bits;
    }
    return hue;
}
using Page=tires::Page;
void TireView::change(int step){
    page=Page((int(page)+step+int(Page::Count))%int(Page::Count));
}
void TireView::toggle(Pilot& p){
    active=!active;
    p.rig.reset();
    if(active){
        p.hideHUD=false;
        if(p.screen==Screen::Inspect){p.rig.orbit=2.58;p.rig.incline=.72;p.rig.inspectZoom=1.;}
    }else if(p.screen==Screen::Inspect){
        p.rig.orbit=.82;p.rig.incline=.235;p.rig.inspectZoom=1.;
    }
}
bool TireView::showing(const Pilot& p)const{
    if(!active||p.game.blind())return false;
    if(p.screen==Screen::Inspect)return true;
    if(p.hideHUD||p.rig.rear||p.monitor||p.picker.active())return false;
    return p.screen==Screen::Drive||(p.screen==Screen::Replay&&!p.plot.open&&!p.experiment.watching());
}
void TireView::setup(const Pilot& p,Frame& f,double aspect){
    auto& car=p.game.shown();
    f.interpolated=sample(car);
    f.xray=cutaway;
    f.thermogram=page==Page::Heat;
    f.flatView=page==Page::Wear;
    // Show beams and drive units from the first tick. Otherwise they pop
    // in the first time a wheel or the underside moves the impact frame.
    f.service=cutaway;
    f.inspectionLight=.64;
    const auto body=car.frame();
    V center=body*V{1.37,0,.49};
    bool inspecting=p.screen==Screen::Inspect;
    // In the loop, move with the local road instead of inverting the
    // view twice. On the flat, keep the horizon in a rollover.
    M basis=rz(angle(body.r.a));
    arch::SurfacePoint deck;
    if(archOpen(car.spec.road)&&arch::near(car.spec.road,center,6.)&&arch::query(center,5.,deck)&&deck.face&&
       dot(deck.up,body.r.c)>.4)basis=ortho(body.r.a,cross(deck.up,body.r.a));
    double tilt=inspecting?p.rig.incline:(page==Page::Grip||page==Page::Slip?.99:.67);
    double yaw=inspecting?p.rig.orbit:pi-.49;
    double length=inspecting?7.46*p.rig.inspectZoom:8.33;
    if(!inspecting){
        tilt=clamp(tilt+p.rig.pitchOffset-.57*p.rig.lookY,.12,1.51);
        yaw+=p.rig.headingOffset-p.rig.lookX*pi;
        length*=clamp(p.rig.zoom,.73,1.65);
    }
    V ray=basis*(heading(yaw)*cos(tilt)+Z*sin(tilt));
    const double correction=clamp((inspecting?1.64:1.41)/aspect,1.,1.4);
    camera={center+ray*(length*correction),center,basis.c,inspecting?37.:43.};
    if(inspecting){
        camera.shift=clamp(.304*1.72/aspect,.19,.39);
        if(page==Page::Slip)camera.raise=.083;
    }
    else if(p.screen==Screen::Replay)camera.raise=.09;
    camera.view=3;
    f.camera=camera;
}


namespace {
using namespace ui;
using tires::Status;
constexpr RGB back=0x07121b,green=0x6ef2c7,blue=0x71c8ff,hot=0xff813e,
              yellow=0xffcf6d,off=0xf77174,light=0xadbfcc;
constexpr std::array names={"Road force","Grip used","Tread slip","Tread bands","Flat spots","Tire heat"};
static_assert(names.size()==int(Page::Count));
constexpr std::array<RGB,3> bands={blue,green,yellow};
constexpr std::array ribs={"Inner","Middle","Outer"};
constexpr double forceScale=1./5000.,slipScale=.215,bandScale=1./2500.;
constexpr double forceCap=1.53,slipCap=1.31,ringR=.545;
// Primary numbers come directly from the three tread strips. Use a
// fixed scale so the same colour means the same temperature on any set.
constexpr std::array<RGB,11> scale={0x927eff,0x569bff,0x36d8ff,0x48eda4,0xd3f453,0xffbb41,0xff6354,0xff3861,0xff3995,0xff61d5,0xffbbf4};
RGB heatColor(double c){
    double t=clamp(1.+c/20.,0.,10.);
    int step=min(9,int(t));
    RGB result=0;
    for(int bits:{0,8,16}){
        double a=double((scale[step]>>bits)&255),b=double((scale[step+1]>>bits)&255);
        result|=RGB(std::lround(mix(a,b,t-step)))<<bits;
    }
    return result;
}
int peakStrip(const Tire& t){
    return int(std::max_element(t.band.begin(),t.band.end(),[](auto& a,auto& b){return a.skin<b.skin;})-t.band.begin());
}
void heatLegend(double x,double y,double width){
    for(int i=0;i<50;++i)rect(x+width*i/50.,y,width/50.+.4,6,heatColor((i+.5)*4.-20.));
    for(int i:{-20,20,60,100,140,180}){
        double cx=x+width*(i+20)/200.;
        rect(cx-.5,y+6,1,3,white,.48);
        text(fmt("%d°",i),cx,y+19,13,light,Digits,i==-20?0:i==180?1:.5);
    }
}
void thermalCard(const Corner& wheel,double x,double y,double width,Status status){
    auto& t=wheel.tire;
    int peak=peakStrip(t);
    const auto& hi=t.band[peak];
    auto state=status==Status::Off?"Detached":status==Status::Air?"Unloaded":
               status==Status::Start?"Staged":material(wheel.material).name;
    text(rubber::name(wheel.compound),x,y+267,29,white,Bold,0,-.7,1,155);
    text(state,x+width,y+268,17,light,Medium,1,0,1,177);
    for(int j=0;j<3;++j){
        auto& b=t.band[j]; double w=(width-12)/3.;
        double left=x+j*(w+6),cx=left+w*.5;
        RGB color=heatColor(b.skin);
        rect(left,y+298,w,93,color,.095,6);
        rect(left+5,y+299,w-10,4,color,1,2);
        text(ribs[j],cx,y+320,14,light,Medium,.5);
        text(fmt("%.1f°",b.skin),cx,y+347,23,color,Digits,.5,-.35,1,w-5);
        text(fmt("%.2f mm",b.depth*1e3),cx,y+375,15,white,Digits,.5);
    }
    heatLegend(x,y+405,width);
    auto pair=[&](int row,string title,string value,RGB shade=white){
        double cy=y+456+row*28.;
        text(title,x,cy,16,light,Medium,0,0,1,162);
        text(value,x+width,cy,16,shade,Digits,1,-.2,1,174);
    };
    double best=rubber::temperature(wheel.compound,rubber::sweetSpot(wheel.compound));
    pair(0,"Pressure and gas",fmt("%d kPa    %.1f°C",int(std::lround(t.kPa)),t.gas),t.kPa<190?off:white);
    pair(1,"Carcass and rim",fmt("%.1f°    %.1f°C",t.carcass,t.rimC));
    pair(2,"Heat effect",fmt("%.1f%%   %s",100.*rubber::temperature(wheel.compound,hi.skin)/best,ribs[peak]),heatColor(hi.skin));
    double flat=t.flatSpot();
    if(t.leak>0)pair(3,t.kPa>.05?"Losing pressure":"Flat tire",fmt("%.1f g/s",t.outflow()*1000.),off);
    else pair(3,"Deepest flat spot",fmt("%.3f mm",flat*1000),flat>.00015?yellow:white);
    text("Heat effect compares the hottest strip with",x,y+565,14,light,Medium,0,0,1,width);
    text("this compound at its best temperature.",x,y+583,14,light,Medium,0,0,1,width);
}
using tires::wearColor;
string microns(double m){return fmt("%.0f µm",m*1.e6);}
void wearCard(const Corner& wheel,double x,double y,double width,Status status){
    auto& tire=wheel.tire;
    int k=Tire::sectorAt(wheel.phase);
    double peak=tire.flatSpot(),loss=tire.flats[k];
    bool contact=status==Status::OnRoad;
    text(microns(peak),x,y+268,30,wearColor(peak),Digits,0,-.8,1,160);
    text("Deepest flat spot",x+width,y+268,17,light,Medium,1,0,1,172);
    // Rotate the individual bars with the tire. The mark at six
    // o'clock coincides with the sector selected by the contact model.
    double cx=x+88,cy=y+387;
    auto radial=[&](double angle,double r){return V{cx+r*sin(angle),cy+r*cos(angle)};};
    for(int i=0;i<Tire::sectors;++i){
        double angle=Tire::sectorCenter(i)-wheel.phase;
        RGB color=wearColor(tire.flats[i]);
        double end=65.+18.*sat(tire.flats[i]/.0002);
        stroke({radial(angle,53.),radial(angle,83.)},white,9.,.072);
        stroke({radial(angle,53.),radial(angle,end)},color,9.,.99);
        if(k==i&&contact)stroke({radial(angle,48.),radial(angle,52.)},white,7.);
    }
    text(contact?microns(loss):status==Status::Off?"Off":status==Status::Start?"Staged":"Lift",cx,cy-7,18,contact?wearColor(loss):white,Digits,.5,-.35,1,91);
    text(contact?"at road":"no load",cx,cy+13,13,light,Medium,.5);
    if(contact)stroke({{cx-5,cy+89},{cx,cy+84},{cx+5,cy+89}},white,2.4);
    double left=x+192;
    auto pair=[&](int i,string key,string value,RGB shade){
        text(key,left,y+313+i*60,14,light,Medium);
        text(value,left,y+337+i*60,18,shade,Digits,0,-.25,1,width-191);
    };
    pair(0,"Rotation",fmt("%.1f rev/s",abs(wheel.omega)/(2*pi)),white);
    pair(1,"Sector at road",contact?fmt("%02d / 32",k+1):"—",white);
    pair(2,"Rim runout",fmt("%.2f mm",tire.runout*1000.),tire.runout>.0007?yellow:white);
    for(int j=0;j<80;++j)
        rect(x+width*j/80.,y+497,width/80.+.4,6,wearColor(j*.0002/79.));
    for(int j:{0,50,100,150,200})
        text(fmt("%d%s",j,j==200?"+ µm":""),x+width*j/200.,y+518,14,light,Digits,j==0?0:j==200?1:.5);
    text("A locked wheel wears one part of the tire.",x,y+557,14,light,Medium,0,0,1,width);
    text("Each bar shows the extra rubber lost there.",x,y+577,14,light,Medium,0,0,1,width);
}
RGB tone(Page page,const tires::Reading& w){
    if(w.status!=Status::OnRoad)return w.status==Status::Off?off:w.status==Status::Air?yellow:light;
    if(page==Page::Slip)return norm(w.sliding)>2.?hot:yellow;
    if(page==Page::Grip)return w.used>.96?hot:w.used>.82?yellow:green;
    if(page==Page::Tread||page==Page::Heat||page==Page::Wear)return white;
    return w.load>10000.?hot:green;
}
string scaleText(Page page){
    switch(page){
    case Page::Load:return "Arrow    1 m per 5 kN";
    case Page::Grip:return "Ring    100% of grip";
    case Page::Slip:return "Ring    2 m/s";
    case Page::Wear:return "Deepest flat spot    µm";
    case Page::Heat:return "Hottest tread strip   °C";
    default:return "Bar    1 m per 2.5 kN";
    }
}
string shortText(Page page,const tires::Reading& w){
    switch(w.status){
        case Status::Off:return "DETACHED";
        case Status::Air:return "LIFT";
        case Status::Start:return "STAGED";
        default:break;
    }
    switch(page){
        case Page::Grip:return w.limit<.01?"—":fmt("%.0f%%",w.used*100.);
        case Page::Slip:return fmt("%.2f m/s",norm(w.sliding));
        case Page::Load:return fmt("%.2f kN",.001*norm(w.road));
        default:return fmt("%.2f kN",.001*w.load);
    }
}
struct Outline {
    const tires::Projection& pr;
    double width,height,top,bottom;
    bool valid(V p)const{return p.x>=-65.&&p.y>=-65.&&p.x<=width+65.&&p.y<=height+65.;}
    void vector(V base,V dir,RGB color,double size,bool cropped=false)const{
        auto a=pr.pixel(base),b=pr.pixel(base+dir);
        if(!a||!b||!valid(*a))return;
        // Hold the arrowhead and truncation mark inside the usable view,
        // including a slipping rear tire that points into the scrub bar.
        V d=*b-*a;
        double reach=1.;
        auto clip=[&](double pos,double v,double lo,double hi){
            if(pos<lo||pos>hi)return;
            if(v>1.e-6)reach=min(reach,(hi-pos)/v);
            if(v< -1.e-6)reach=min(reach,(lo-pos)/v);
        };
        clip(a->x,d.x,20.,width-20.);clip(a->y,d.y,top,bottom);
        if(reach<1.){*b=*a+d*reach;cropped=true;}
        if(!valid(*b))return;
        double span=norm(*b-*a);
        if(span<3.)return;
        V ray=(*b-*a)/span;
        double h=min(.65*span,12.+size);
        auto draw=[&](RGB hue,double margin){
            V middle=*b-ray*(h+margin);
            V wing=left(ray)*(.42*h+margin);
            stroke({*a,middle+ray*(h*.22)},hue,size+margin*2.);
            polygon({*b+ray*margin,middle-wing,middle+wing},hue);
        };
        draw(back,2.);
        draw(color,0.);
        if(cropped&&span>25.){
            V stop=*b-ray*(h+6.),wing=left(ray)*(size*.84);
            stroke({stop-wing,stop+wing},back,6.);stroke({stop-wing,stop+wing},white,2.4);
        }
    }
    void ring(const tires::Reading& w,double radius,RGB color)const{
        std::vector<V> points;points.reserve(36);
        for(int i=0;i<36;++i){
            double a=pi*i/18.;
            auto p=pr.pixel(w.at+(w.forward*cos(a)+w.left*sin(a))*radius);
            if(!p||!valid(*p))return;
            points.push_back(*p);
        }
        polygon(points,back,.45);
        stroke(points,back,4.7,.88,true);
        stroke(points,color,1.9,.95,true);
        // The small white mark is at the forward edge of each tire.
        circle(points[0].x,points[0].y,4.2,back);
        circle(points[0].x,points[0].y,2.7,white);
    }
};
}
void TireView::plot(const Pilot& p)const{
    using namespace ui;
    auto& c=p.game.shown();
    const bool inspect=p.screen==Screen::Inspect;
    const bool replay=p.screen==Screen::Replay;
    tires::Projection pr(camera,p.width,p.height);
    Outline line{pr,p.width,p.height,inspect?160.:94.,p.height-(inspect?86.:replay?168.:55.)};
    auto frame=c.frame();
    struct Tag {V start,end;string value;RGB color;int index;};
    std::array<Tag,4> tags;
    int count=0;
    bool heat=page==Page::Heat,wear=page==Page::Wear,expanded=heat||wear;
    for(int i=0;i<4;i++){
        tires::Reading w(c,i);
        auto& wheel=c.state.wheels[i];
        RGB shade=tone(page,w);
        auto& t=wheel.tire;
        double temp=t.band[peakStrip(t)].skin;
        if(heat)shade=heatColor(temp);
        if(wear)shade=wearColor(t.flatSpot());
        auto marker=pr.pixel(expanded?w.hub:w.at);
        if(!marker||!line.valid(*marker))continue;
        V dot=*marker;
        if(w.loaded()&&!expanded){
            if(page==Page::Load){
                V total=w.road*forceScale;
                // Both arrows have a common scale. The blue one is the
                // normal support at the tread, green the net reaction.
                line.vector(w.at,cap(w.normal*(w.load*forceScale),forceCap),blue,3.8,w.load*forceScale>forceCap);
                line.vector(w.at,cap(total,forceCap),shade,6.4,norm(total)>forceCap);
            }else if(page==Page::Tread){
                for(int j=0;j<3;++j){
                    auto& b=wheel.tire.band[j];
                    if(b.load<1.)continue;
                    double center=(wheel.tire.band[2].load-wheel.tire.band[0].load)/w.load;
                    V start=w.at+w.left*((j-1-center)*side(i)*.0775);
                    double height=b.load*bandScale;
                    line.vector(start,w.normal*min(forceCap,height),bands[j],6.,height>forceCap);
                }
            }else if(page==Page::Grip){
                line.ring(w,ringR,shade);
                if(w.limit>.01)line.vector(w.at,cap(w.shear*(ringR/w.limit),.83),shade,5.);
            }else{
                line.ring(w,2.*slipScale,light);
                V tip=w.sliding*slipScale;
                line.vector(w.at,cap(tip,slipCap),shade,5.,norm(tip)>slipCap);
            }
        }
        circle(dot.x,dot.y,inspect&&p.corner==i?9.:7.,back);
        circle(dot.x,dot.y,inspect&&p.corner==i?6.:4.4,shade);
        if(!w.loaded())circle(dot.x,dot.y,2.4,back);
        // Pull the four readouts outward in projected vehicle space.
        auto sidePoint=pr.pixel((expanded?w.hub:w.at)+frame.r.b*side(i)*.67);
        V outward=unit(sidePoint?*sidePoint-dot:V{},V{double(-side(i))});
        double sign=outward.x<0?-1.:1.;
        V end=dot+outward*83.+X*(sign*77.);
        double lo=(inspect?415.:8.)+66.,hi=p.width-74.;
        double top=inspect?174.:110.,bottom=p.height-(inspect?111.:replay?192.:179.);
        if(expanded){top+=16;bottom-=16;}
        end.x=clamp(end.x,lo,hi);end.y=clamp(end.y,top,bottom);
        // At extreme angles different hubs can overlap in projection.
        for(int k=0;k<8;++k){
            bool taken=false;
            for(int j=0;j<count;++j)if(abs(tags[j].end.x-end.x)<138.&&abs(tags[j].end.y-end.y)<(expanded?68.:39.))
                taken=true;
            if(!taken)break;
            double step=expanded?69.:43.;
            end.y+=end.y<bottom-step&&k<4?step:-step;
        }
        if(end.y>=top&&end.y<=bottom)tags[count++]={dot,end,wear?microns(t.flatSpot()):heat?fmt("%.1f°C",temp):shortText(page,w),shade,i};
    }
    for(int j=0;j<count;++j){
        auto& t=tags[j];
        stroke({t.start,t.end},back,4.1,.86);
        stroke({t.start,t.end},t.color,2.4,.91);
    }
    for(int j=0;j<count;++j){
        auto& t=tags[j];
        double x=t.end.x-65.,y=t.end.y;
        bool selected=inspect&&t.index==p.corner;
        if(expanded){
            const auto& wheel=c.state.wheels[t.index];
            const auto& rt=wheel.tire;
            rect(x,y-30.,130,60,back,.95,7);
            border(x,y-30.,130,60,selected?white:t.color,selected?.98:.56,7,selected?2.:1.);
            text(wheelName(t.index),x+10,y-14,15,white,Bold);
            text(t.value,x+120,y-14,17,t.color,Digits,1,-.28,1,80);
            if(wear){
                double cell=112./Tire::sectors;
                for(int k=0;k<Tire::sectors;k++)rect(x+9+cell*k,y,cell-.43,5,wearColor(rt.flats[k]));
                if(wheel.load>=1.&&!wheel.detached)
                    rect(x+9+cell*Tire::sectorAt(wheel.phase),y-2,cell,9,white);
                text(wheel.detached?"Off":wheel.load<1.?"Lift":fmt("%.1f rev/s",abs(wheel.omega)/(2*pi)),x+9,y+17,13,light,Digits,0,0,1,112.);
                continue;
            }
            // Driver's left to right on both sides of the car.
            for(int k=0;k<3;++k)rect(x+9+38*k,y,36,5,heatColor(rt.band[1+(1-k)*side(t.index)].skin),1,1);
            bool leak=rt.leak>0.,bad=leak||rt.kPa<190.;
            string status=wheel.detached?"Off":leak?"Leak":wheel.load<1?"Lift":rubber::name(wheel.compound);
            text(status,x+9,y+17,13,wheel.detached||leak?off:light,Medium,0,0,1,48);
            text(fmt("%.0f kPa",rt.kPa),x+121,y+17,13,bad?off:white,Digits,1,0,1,64);
            continue;
        }
        rect(x,y-16.5,130,33,back,.94,7);
        border(x,y-16.5,130,33,selected?white:t.color,selected?.98:.55,7,selected?2.:1.);
        text(wheelName(t.index),x+11,y,14,white,Bold);
        text(t.value,x+119,y,16,t.color,Digits,1,-.2,1,80);
    }
}


void TireView::card(Pilot& p)const{
    using namespace ui;
    const auto& c=p.game.shown();
    const auto& tire=c.state.wheels[p.corner];
    tires::Reading w(c,p.corner);
    double x=48.,y=p.height*.5-338.,width=346.;
    RGB hue=tone(page,w);
    double mid=x+width*.5;
    rect(x,y+187,width,43,white,.10,6);
    auto step=[&](double at,int s,Key k){
        double i=at+23;
        stroke({{i-s*3.,y+201},{i+s*4.,y+208},{i-s*3.,y+215}},white,2.4);
        p.hit(s<0?x:mid,y+187,.5*width,43,Click::KeyAction,int(k));
    };
    step(x,-1,Key::Left);
    step(x+width-46,1,Key::Right);
    text(fmt("%d / %d      %s",int(page)+1,int(Page::Count),names[int(page)]),mid,y+208,18,white,Bold,.5);
    if(page==Page::Wear){wearCard(tire,x,y,width,w.status);return;}
    if(page==Page::Heat){thermalCard(tire,x,y,width,w.status);return;}
    text(shortText(page,w),x,y+269,32,hue,Digits,0,-.8,1,173);
    string surface=w.loaded()?material(tire.material).name:w.status==Status::Start?"First step pending":
         w.status==Status::Air?"No tread load":"Free wheel";
    text(surface,x+width,y+270,17,light,Medium,1,0,1,158);
    int line=0;
    auto row=[&](string name,string value,RGB shade=white){
        double top=y+317+line++*35;
        text(name,x,top,16,light,Medium);
        text(value,x+width,top,17,shade,Digits,1,-.2,1,156);
    };
    auto kN=[](double n){return fmt("%.2f kN",abs(n)<5.?0.:n*.001);};
    auto metres=[](double n){return abs(n)<.005?string("0.00 m/s"):fmt("%+.2f m/s",n);};
    if(!w.loaded()){
        row("Tread load",kN(w.load));
        row("Pressure",fmt("%.0f kPa",tire.tire.kPa));
        row("Spin rate",fmt("%.0f rpm",tire.omega*30./pi));
        row("Wheel speed",fmt("%.1f km/h",norm(c.hubVelocity(p.corner))*3.6));
    }else if(page==Page::Load){
        row("Normal load",kN(w.load),blue);
        row("Forward shear",kN(tire.fx));
        row("Side shear",kN(tire.fy));
        row("Suspension stroke",fmt("%+.1f mm",tire.q*1000.));
    }else if(page==Page::Grip){
        row("Grip limit",kN(w.limit));
        row("Combined shear",kN(norm(w.shear)),hue);
        row("Longitudinal",kN(tire.fx));
        row("Lateral",kN(tire.fy));
    }else if(page==Page::Slip){
        row("Belt speed",metres(tire.surfaceSpeed+w.spin));
        row("Road speed",metres(tire.surfaceSpeed));
        row("Excess spin",metres(w.spin));
        row("Sideways",metres(tire.sideSpeed));
    }else{
        for(int i=0;i<3;i++){
            auto& b=tire.tire.band[i];
            row(fmt("%s   %s",ribs[i],material(b.surface).name),
                fmt("%.2f kN   %2.0f%%",b.load*.001,100.*b.load/w.load),bands[i]);
        }
        row("Tire pressure",fmt("%.0f kPa",tire.tire.kPa));
    }
    rect(x,y+451,width,1,white,.15);
    text(scaleText(page),x,y+478,17,green,Bold);
    auto explain=[&](string a,string b,string d){
        int n=0;
        for(auto& txt:{a,b,d})text(txt,x,y+511+27*n++,16,white,Medium,0,0,1,width);
    };
    if(w.status==Status::Start)explain("The car is waiting at the start.","Drive a little to measure forces at each","tire on the current surface.");
    else if(w.status==Status::Air)explain("The wheel carries less than 1 N.","Follow the empty ring at the hub until","the tire touches down again.");
    else if(w.status==Status::Off)explain("This wheel has come off the car.","Its motion continues, but there is no","load through the suspension.");
    else if(page==Page::Load)explain("The arrow shows the total road force.","Blue shows the tread load alone.","A crossbar marks a shortened arrow.");
    else if(page==Page::Grip)explain("The arrow shows tread force inside the","available grip. The dot shows forward.","Watch for slip as you reach the rim.");
    else if(page==Page::Slip)explain("Follow the rubber across the road.","Wheelspin points back, braking forward.","A crossbar marks a shortened arrow.");
    else explain("The bars show load across the tire.","Blue is inside, green is the middle and","yellow is outside. Try a split surface.");
    text("←    →     Change reading",mid,y+596,14,light,Medium,.5);
}
void TireView::badge(Pilot& p)const{
    using namespace ui;
    const bool replay=p.screen==Screen::Replay;
    double x=37.,y=p.height-(replay?284.:153.),w=277.;
    rect(x,y,w,106,back,.90,9);
    text(names[int(page)],x+15,y+25,20,white,Bold);
    text(fmt("%d / %d",int(page)+1,int(Page::Count)),x+w-15,y+25,15,light,Digits,1);
    if(page==Page::Heat)heatLegend(x+15,y+42,w-30);
    else text(scaleText(page),x+15,y+54,16,green,Medium);
    string key=replay?(p.padHints()?"LB":"I"):p.driveBinding(Key::Inspect,PadKey::Down);
    string end=replay?(p.padHints()?"RB":"C"):p.driveBinding(Key::Telemetry,PadKey::Up);
    text(key+"   Inspect       "+end+"   Exit",x+15,y+83,15,white,Bold,0,0,1,w-30);
    p.hit(x,y,w*.55,106,Click::KeyAction,int(Key::Inspect));
    p.hit(x+w*.55,y,w*.45,106,Click::KeyAction,int(replay?Key::Camera:Key::Telemetry));
}
} // namespace pg::art

