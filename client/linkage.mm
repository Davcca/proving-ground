#include "pilot.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr int minTravel=-100,maxTravel=110;
constexpr RGB soft=0x9caab2,ink=0x0d1318,edge=0x354047,warm=0xff994f;
constexpr double panel=495.;
double offset(double width){return panel/width;}
// Displace only one wheel. This retains anti-roll bar reaction and the
// true rebound stop. Zero velocity eliminates damping and bushing drag.
void press(Car& c,int i,int mm){
    auto& w=c.state.wheels[i];
    w.q=mm*.001;
    auto g=geometry(w,i,c.state.rack.travel);
    w.angle=g.yaw;w.camber=g.camber;
    w.spring=springForce(c,i,w.damperW,w.stop);
}
}
void Pilot::standKey(Key k){
    auto& s=*testStand;
    if(k==Key::Back||k==Key::Space||k==Key::Options){back();return;}
    if(tireRow()){
        if(k==Key::Overlay){back();return;}
        if(k==Key::Up||k==Key::Down){s.corner=2-s.corner;s.rack=0.;}
        if(k==Key::Left||k==Key::Right)
            workshop.select(*this,front(s.corner)?TireBench::FrontPair:TireBench::RearPair,k==Key::Left?-1:1);
        if(k==Key::PaintPlus||k==Key::PaintMinus)
            workshop.select(*this,TireBench::Depth,k==Key::PaintPlus?1:-1);
        if(k==Key::Accept)s.spinning=!s.spinning;
        if(k==Key::Reset){s.travel=0;s.phase=s.rack=0.;s.yaw=.63;s.pitch=.24;s.spinning=false;}
        if(k==Key::A||k==Key::D)s.yaw=wrap(s.yaw+(k==Key::A?.22:-.22));
        if(k==Key::W||k==Key::S)s.pitch=clamp(s.pitch+(k==Key::W?.17:-.17),-.16,1.52);
        return;
    }
    if(k==Key::Up||k==Key::Down){s.corner=2-s.corner;s.rack=0.;}
    if(k==Key::Left||k==Key::Right)s.travel=clamp(s.travel+(k==Key::Right?5:-5),minTravel,maxTravel);
    if(k==Key::Accept)s.tire=!s.tire;
    if(k==Key::Reset){s.travel=0;s.rack=0.;s.yaw=-2.52;s.pitch=.275;}
    if(k==Key::Telemetry||k==Key::PaintPlus||k==Key::PaintMinus){
        int saved=cursor;
        cursor=SuspensionRow;updateSetting(k==Key::PaintMinus?-1:1);cursor=saved;
    }
    if((k==Key::A||k==Key::D)&&front(s.corner))s.rack=clamp(s.rack+(k==Key::A?.125:-.125),-1.,1.);
    if(k==Key::W||k==Key::S)s.pitch=clamp(s.pitch+(k==Key::W?.17:-.17),-.16,1.52);
}
static void linkageFrame(Frame& f,Pilot::Linkage& s,Setup config,double dt,double width,bool tireView,double aspect){
    auto& c=s.preview->car;
    config.road.layout=Fixture::Level;
    if(!s.initialized||c.spec!=config){
        s.initialized=true;
        c.spec=config;c.place({},0.);
        c.state.body={c.sprung.center,M{}};
        for(auto& w:c.state.wheels){w.q=w.compression=0.;}
    }
    c.state.rack.travel=front(s.corner)?s.rack*spec::rackLimit:0.;
    press(c,2-s.corner,0);
    press(c,s.corner,s.travel);
    f.interpolated=sample(c);
    f.preview=s.preview;f.garage=true;f.inspection=true;
    f.xray=true;f.standWheel=s.corner;f.standTire=s.tire;f.lamps=f.mirror=false;
    if(tireView){
        if(s.spinning)s.phase=wrap(s.phase+clamp(dt,0.,.05)*.61);
        f.interpolated->spin[s.corner]=s.phase;
        V aim=geometry(c.state.wheels[s.corner],s.corner,c.state.rack.travel).point;
        V eye=aim+(heading(s.yaw)*cos(s.pitch)+Z*sin(s.pitch))*1.29;
        f.camera={eye,aim,Z,35.};f.camera.shift=offset(width);
        f.inspectionLight=.86;
        return;
    }
    V aim=hub0(s.corner)+V{-.026,-.321,-.012-.65*c.spec.load.kit.lift()};
    double zoom=max(1.,1.02/(aspect*(1.-offset(width))));
    V eye=aim+(heading(s.yaw)*cos(s.pitch)+Z*sin(s.pitch))*(s.tire?2.45:2.17)*zoom;
    f.camera={eye,aim,Z,37.};f.camera.shift=offset(width);
    f.inspectionLight=.52;
}

void Pilot::standFrame(Frame& f,double aspect){
    linkageFrame(f,*testStand,game.setup,dt,width,tireRow(),aspect);
}
void Discover::equipment(Pilot& p,Frame& f,double aspect,bool tire)const{
    Pilot::Linkage motion{preview};
    Setup setup;
    motion.initialized=true;
    motion.tire=tire;
    if(tire){
        setup.load.tires=TireSet::all(Compound::Studded);
        motion.yaw=1.1+.44*cos(elapsed*.84);
        motion.phase=elapsed*.72;motion.pitch=.143;
    }else{
        motion.travel=int(std::round(5.-105.*cos(elapsed*1.72)));
        motion.yaw=-2.52+.44*sin(elapsed*.87);
    }
    linkageFrame(f,motion,setup,0.,p.width,tire,aspect);
    auto& c=f.camera;
    c.position=c.target+(c.position-c.target)*(tire?1.67:1.26);
    c.shift=472./p.width;c.raise=.024;
}
void Pilot::drawStand(){
    if(tireRow()){workshop.inspection(*this);return;}
    auto& stand=*testStand;
    auto& car=stand.preview->car;
    auto& wheel=car.state.wheels[stand.corner];
    auto kit=wheel.kit;
    constexpr double x=39.,right=panel-39.,w=right-x;
    double y=(height-900.)*.5;
    bool pad=padHints();
    auto action=[&](Key k,double left,double center,double size,double h){
        hit(left,center-h*.5,size,h,Click::KeyAction,int(k));
    };
    rect(0,0,panel,height,ink,.988);
    rect(panel,0,1,height,edge);
    text("WORKSHOP     /     STATIC TEST",x,y+54,14,accent,Bold,0,1.3);
    text("Suspension bench",x,y+104,38,white,Bold,0,-1.23);
    auto selector=[&](double v,const char* label,string value,Key a,Key b){
        v+=y;
        text(label,x,v,16,soft,Medium);
        double mid=right-128.;
        rect(right-256,v-22,256,44,white,.065,7);
        text("‹",mid-106,v-3,27,ice,Medium,.5);
        text(value,mid,v,19,white,Bold,.5);
        text("›",mid+106,v-3,27,ice,Medium,.5);
        action(a,right-256.,v,128.,44.);
        action(b,right-128.,v,128.,44.);
    };
    selector(175,pad?"LB   RB":"TAB",kit.tune().name,Key::PaintMinus,Key::PaintPlus);
    selector(231,"↑   ↓",front(stand.corner)?"Front left":"Rear left",Key::Up,Key::Down);
    rect(x,y+278,w,1,edge);
    text("WHEEL TRAVEL",x,y+315,13,soft,Bold,0,1.16);
    text(fmt("%+d mm",stand.travel),right,y+313,26,white,Digits,1);
    auto chartX=[&](double q){return x+w*(q-minTravel)/(maxTravel-minTravel);};
    double x0=chartX(0),here=chartX(stand.travel);
    rect(x,y+351,w,5,white,.12,2.5);
    rect(min(x0,here),y+351,abs(x0-here),5,ice);
    rect(x0-1,y+346,2,15,white);
    circle(here,y+354,9,ice);
    text("−100   Droop",x,y+385,15,soft,Medium);
    text("Bump   +110",right,y+385,15,soft,Medium,1);
    scrubX=x;scrubW=w;
    hit(x-11,y+329,w+22,50,Click::Seek,0);
    hit(x-11,y+468,w+22,110,Click::Seek,0);
    bool turning=front(stand.corner)&&stand.rack!=0.;
    text(turning?"TURN THROUGH TRAVEL":"TOE THROUGH TRAVEL",x,y+442,13,soft,Bold,0,1.16);
    double toe=(turning?1.:-1.)*wheel.angle/deg;
    text(fmt("%+.3f°",toe),right,y+440,23,warm,Digits,1);
    // Shared range for all kits on this axle. A flatter line means
    // less change in heading when a bump compresses the suspension.
    std::array<std::vector<V>,2> lines;
    double floor=turning?toe-.7:-.7,top=turning?toe+.7:.7;
    Corner link;
    for(int k=0;k<2;k++){
        if(k)link.kit=kit;
        for(int mm=minTravel;mm<=maxTravel;mm+=2){
            link.q=mm*.001;
            double angle=(turning?1.:-1.)*geometry(link,stand.corner,car.state.rack.travel).yaw/deg;
            floor=min(floor,angle);top=max(top,angle);
            lines[k].push_back({chartX(mm),angle});
        }
    }
    auto chartY=[&](double u){return y+477.+(top-u)*91./(top-floor);};
    rect(x,y+468,w,110,white,.035,5);
    if(top>=0.&&floor<=0.)rect(x,chartY(0.),w,1,white,.24);
    rect(x0,y+468,1,110,white,.14);
    rect(here,y+468,1,110,white,.47);
    for(int k=0;k<2;k++){
        for(auto& q:lines[k])q.y=chartY(q.y);
        stroke(lines[k],k?warm:soft,k?2.9:1.75);
    }
    circle(here,chartY(toe),5.5,warm);
    text("Road",x,y+602,15,soft,Medium);
    text("Selected",x+63,y+602,15,warm,Medium);
    text(turning?(toe>=0.?"Turns left":"Turns right"):(toe>=0.?"Toes in":"Toes out"),right,y+602,16,white,Medium,1);
    auto stat=[&](double t,string label,string value,RGB col){
        text(label,x,y+t,17,muted,Medium);
        text(value,right,y+t,18,col,Digits,1);
    };
    stat(657,"Camber",fmt("%+.2f°",wheel.camber/deg),white);
    stat(694,"Suspension force",fmt("%+.2f kN",wheel.spring*.001),white);
    stat(731,wheel.stop<0.?"Rebound stop":"Bump stop",fmt("%.2f kN",abs(wheel.stop)*.001),wheel.stop?warm:soft);
    stat(768,"Body offset",fmt("%+d mm",kit.height()),ice);
    rect(x,y+803,w,1,edge);
    text(pad?"B   Back to setup":"ESC   Back to setup",x,y+848,18,white,Bold);
    action(Key::Back,x-10,y+848,240,64);
    // Stand controls stay aligned with the assembly, even on wide screens.
    double mid=(width+panel)*.5;
    auto control=[&](double px,double v,double width,string title,Key k){
        rect(px-width*.5,v-23,width,46,ink,.87,8);
        text(title,px,v,16,white,Medium,.5);
        action(k,px-width*.5,v,width,46);
    };
    control(mid-104,height-52,213,"←   Travel   →",Key::Right);
    action(Key::Left,mid-211,height-52,105,46);
    control(mid+64,height-52,106,pad?"Y   Zero":"R   Zero",Key::Reset);
    control(mid+233,height-52,210,fmt("%s   %s tire",pad?"A":"RETURN",stand.tire?"Hide":"Show"),Key::Accept);
    text(pad?"RS   Rotate":"Drag to rotate",mid-292,height-52,16,white,Medium,.5);
    rect(mid-246,29,492,45,ink,.70,8);
    auto controls=front(stand.corner)?
        (pad?"LT   Droop       /       RT   Bump       /       LS   Steering":"A D   Steer       /       R   Center       /       Drag to orbit"):
        (pad?"LT   Droop      /      RT   Bump      /      Opposite wheel fixed":
        "Drag across the plot to move one wheel. The other stays fixed.");
    text(controls,mid,51,16,white,Medium,.5);
    if(turning){
        rect(mid-112,86,224,40,ink,.74,6);
        text(fmt("Rack     %+.2f mm",car.state.rack.travel*1000),mid,106,16,ice,Digits,.5);
    }
}
}

