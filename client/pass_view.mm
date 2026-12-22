#include "pass_view.hpp"
#include "pass_map.hpp"
#include "valley.hpp"
#include "weather.hpp"

namespace pg::art::passview {
using namespace ui;
namespace {
constexpr RGB ink=0x0b141a,stone=0x9cbbb8,snow=0xd6e8ed,amber=0xffc36e;
void cap(string line,double x,double y,RGB color=muted,double align=0.,double size=12.){
    text(line,x,y,size,color,Bold,align,1.4);
}
// Sample the collision height field, including cuttings, cambers and the
// saddle. Shade once in a fixed geographic light and generate contour
// lines from the local derivatives, so a metre of relief means the same
// thing throughout the map. This cache contains no player or weather data.
class Relief {
    static constexpr int pitch=3,nx=768,ny=1344;
    static constexpr double west=-152.,north=pitch*ny;
    Bitmap sheet{nx,ny};
    CGImageRef img=nullptr;
public:
    Relief(){
        auto& road=alpine::pass();
        std::vector<float> samples((nx+2)*(ny+2));
        auto at=[&](int i,int j)->float&{return samples[(j+1)*(nx+2)+i+1];};
        for(int j=-1;j<=ny;++j){
            double y=north-(j+.5)*pitch;
            for(int i=-1;i<=nx;++i)
                at(i,j)=y>=1200.?float(road.ground(west+(i+.5)*pitch,y)):0.f;
        }
        for(int j=0;j<ny;++j)for(int i=0;i<nx;++i){
            double z=at(i,j),dx=at(i+1,j)-at(i-1,j),dy=at(i,j+1)-at(i,j-1);
            double shade=clamp(.89+.91*(dx+.85*dy)/std::sqrt(4.*pitch*pitch+dx*dx+dy*dy),.51,1.38);
            double h=clamp((z-5.)/517.,0.,1.);
            RGB soil=colorMix(0x19312e,0x446257,sat(h*2.35));
            RGB color=colorMix(soil,0x92a6ac,smooth(.39,1.,h));
            double contour=abs(z-25.*std::round(z/25.));
            double width=min(3.,.18+.41*std::sqrt(dx*dx+dy*dy));
            double line=(1.-smooth(width*.25,width*1.35,contour))*smooth(6.,46.,z);
            color=tint(color,shade*(1.-line*.38));
            auto p=&sheet.bytes[4*(j*nx+i)];
            p[0]=color&255;p[1]=(color>>8)&255;p[2]=(color>>16)&255;p[3]=255;
        }
        auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        auto cg=CGBitmapContextCreate(sheet.bytes.data(),nx,ny,8,nx*4,space,
                 uint32_t(kCGImageAlphaPremultipliedFirst)|uint32_t(kCGBitmapByteOrder32Little));
        CGColorSpaceRelease(space);
        if(cg){img=CGBitmapContextCreateImage(cg);CGContextRelease(cg);}
    }
    void draw()const{
        if(!img)return;
        Scope s(west,1200.);
        CGContextScaleCTM(ctx(),1.,-1.);
        CGContextDrawImage(ctx(),CGRectMake(0,0,pitch*nx,north),img);
    }
    ~Relief(){if(img)CGImageRelease(img);}
};
inline RGB lane(Weather weather){return weather>=Weather::Snow?snow:weather==Weather::Clear?white:ice;}
V geo(V p){return {p.x,1200.-p.y};}
void northArrow(double x,double y){
    rect(x-32.,y-15.,65.,30.,ink,.79,15.);
    cap("N",x-17.,y,white,.5,13.);
    polygon({{x-4.,y-6.},{x+21.,y},{x-4.,y+6.},{x+1.,y}},ice);
}
} // namespace
void relief(double scale,Weather weather){
    static const Relief heights;
    heights.draw();
    std::vector<V> line;
    const auto& road=alpine::pass();
    for(double s=8.;s<road.length();s+=5.)line.push_back(geo(road.at(s).at));
    line.push_back(geo(alpine::upper));
    stroke(line,ink,8.5/scale,.76);
    stroke(line,lane(weather),4.3/scale,.85);
    line.clear();
    auto& track=timber::road();
    for(double s=0.;s<track.length();s+=4.)line.push_back(geo(track.at(s).at));
    stroke(line,ink,6.1/scale,.67);
    stroke(line,amber,2.85/scale,.86);
}
namespace {
struct Course {
    bool trail,down;
    explicit Course(const Pilot& p):trail(p.trailMenu()),down(stations[p.station].loc==
        (trail?Location::TimberBack:Location::Summit)){}
    auto at(double s)const{return trail?timber::road().at(s):alpine::pass().at(s);}
    auto& turns()const{return trail?timber::road().turns():alpine::pass().turns();}
    double line(int gate)const{return trail?timber::line(gate,down):alpine::line(gate,down);}
    const char* section(int i)const{return trail?timber::section(i,down):alpine::section(i,down);}
};
void trailChart(Pilot& p,double x,double y,double w){
    const auto& road=timber::road();
    bool back=stations[p.station].loc==Location::TimberBack;
    Scope scale(x,y,w/770.);
    rect(0.,0.,770.,462.,ink,.95,9.);
    text("Foothills",22.,31.,25.,white,Bold,0.,-.56);
    text(fmt("%d bends    /    %s",int(road.turns().size()),back?"Return":"Outward"),746.,31.,16.,stone,Medium,1.);
    constexpr double zoom=.512;
    auto pixel=[](V q){return V{12.+q.x*zoom,323.-(q.y-1200.)*zoom};};
    {
        Scope clip;
        CGContextClipToRect(ctx(),CGRectMake(0.,58.,770.,307.));
        {
            Scope base(12.,323.,zoom);
            relief(zoom,p.stationWeather);
            rect(0.,0.,1580.,95.,ink,.54);
        }
        auto tone=[](Surface s){
            return s==Surface::Rock?RGB(0xd4e0ea):s==Surface::Mud?RGB(0xb5794c):
                s==Surface::Water?RGB(0x56c2fe):RGB(0xffcf80);
        };
        std::vector<V> line;
        for(auto& q:road.knots())line.push_back(pixel(q.at));
        stroke(line,ink,10.,.79);
        for(auto& part:road.sections()){
            line.clear();
            for(double m=part.start;m<part.end;m+=2.)line.push_back(pixel(road.at(m).at));
            line.push_back(pixel(road.at(part.end).at));
            auto color=tone(part.terrain);
            stroke(line,color,5.1,.98);
        }
        for(double s=302.;s<road.length()-152.;s+=385.){
            auto a=road.at(s);
            auto pt=pixel(a.at);
            auto d=V{a.dir.x,-a.dir.y}*(back?-1.:1.);
            auto wing=left(d)*4.3;
            stroke({pt-d*4.-wing,pt+d*1.7,pt-d*4.+wing},ink,2.4);
        }
        for(int i=1;i<alpine::sectors;++i){
            auto a=pixel(road.at(timber::line(i,back)).at);
            circle(a.x,a.y,11.,ink);circle(a.x,a.y,9.5,ice);
            text(fmt("%d",i),a.x,a.y,12.,ink,Bold,.5);
        }
        for(int hand:{0,1}){
            auto a=pixel(road.at(hand?road.finish():timber::lead).at);
            V label=a+Y*(hand?-31.:32.);
            RGB color=back==bool(hand)?accent:ice;
            circle(a.x,a.y,12.,ink);circle(a.x,a.y,8.5,color);circle(a.x,a.y,4.1,ink);
            rect(label.x-25.,label.y-13.,50.,26.,ink,.93,6.);
            cap(hand?"T2":"T1",label.x,label.y,color,.5,14.);
        }
        cap("N",22.,82.,white,.5,12.);
        polygon({{22.,97.},{16.,113.},{22.,110.},{28.,113.}},ice);
        int i=0;
        for(auto surface:{Surface::Gravel,Surface::Mud,Surface::Water,Surface::Rock}){
            double x=24.+i++*135.;
            circle(x,345.,4.,tone(surface));
            text(surface==Surface::Water?"Spring":material(surface).name,x+12.,345.,14.,white,Bold);
        }
    }
    bool iceRoad=p.stationWeather==Weather::Frost;
    text(back?"From the wind farm":"Into the foothills",22.,393.,19.,white,Bold);
    text(iceRoad?"Frozen rock":p.stationWeather==Weather::Snow?"Snow on gravel":
         p.stationWeather==Weather::Clear?"Gravel stage":"Mud stage",742.,393.,17.5,amber,Bold,1.);
    text("Cross the checkerboard. Keep the rear axle on the track through all six sectors.",22.,433.,17.,snow,Medium,0.,-.19,1.,730.);
    border(0.,0.,770.,462.,white,.15,9.);
}
}
void chart(Pilot& p,double x,double y,double w,double h,void (*infield)(double,bool,Weather)){
    if(p.trailMenu()){trailChart(p,x,y,w);return;}
    auto& road=alpine::pass();
    bool down=stations[p.station].loc==Location::Summit;
    double scale=h/2190.;
    V middle{x+w*.5,y+h*.5};
    V focus{1000.,2250.};
    auto pixel=[&](V v){return middle+V{v.y-focus.y,v.x-focus.x}*scale;};
    rect(x,y,w,h,0x19312e);
    {
        Scope clip;
        CGContextClipToRect(ctx(),CGRectMake(x,y,w,h));
        {
            Scope base(middle.x,middle.y,scale);
            CGContextRotateCTM(ctx(),pi*.5);
            Scope shift(-focus.x,focus.y-1200.);
            relief(scale,p.stationWeather);
            infield(scale,true,p.stationWeather);
            rect(0.,0.,2000.,1200.,ink,.61);
        }
        for(int i=-1;i<12;i++){
            double u=pixel({0.,i*500.}).x,v=pixel({i*500.,0.}).y;
            rect(u,y,.75,h,white,.079);rect(x,v,w,.75,white,.079);
        }
        for(double s=339.;s<road.topLine()-123.;s+=579.){
            auto a=road.at(s);
            auto pt=pixel(a.at);
            auto d=V{a.dir.y,a.dir.x}*(down?-1.:1.);
            auto wing=left(d)*5.;
            std::vector<V> chevron{pt-d*4.-wing,pt+d*1.7,pt-d*4.+wing};
            stroke(chevron,ink,6.1);
            stroke(chevron,amber,2.7);
        }
        auto station=[&](double s,bool start,const char* tag,int hand){
            V at=pixel(road.at(s).at),tip=at+X*(41.*hand);
            RGB color=start?accent:ice;
            circle(at.x,at.y,12.,ink);
            circle(at.x,at.y,8.8,color);
            circle(at.x,at.y,4.1,start?white:ink);
            rect(tip.x-23.,tip.y-15.,46.,30.,ink,.97,6.);
            cap(tag,tip.x,tip.y,start?white:ice,.5,14.);
        };
        for(int i=1;i<alpine::sectors;++i){
            auto at=pixel(road.at(alpine::line(i,down)).at);
            circle(at.x,at.y,12.,ink);
            circle(at.x,at.y,9.5,ice);
            text(fmt("%d",i),at.x,at.y,12.4,ink,Bold,.5);
        }
        station(alpine::lowLine,!down,"N1",-1);
        station(road.topLine(),down,"N2",1);
    }
    border(x,y,w,h,white,.23,0,1.2);
    northArrow(x+w-56.,y+33.);
    rect(x+18,y+18,158.,31.,ink,.85,5.);
    cap("25 M CONTOURS",x+97.,y+33.,white,.5,11.8);
    double bar=scale*500.;
    rect(x+18.,y+h-47.,bar+86.,30.,ink,.85,6.);
    stroke({{x+33.,y+h-36.},{x+33.,y+h-30.},{x+33.+bar,y+h-30.},{x+33.+bar,y+h-36.}},white,1.6);
    text("500 m",x+45.+bar,y+h-32.,14.5,white,Digits);
}
namespace {
const alpine::PB& reference(const Pilot& p){
    Course c(p);
    auto& book=c.trail?p.game.forest:p.game.mountains;
    return book.best[alpine::board(p.stationWeather,c.down)];
}
void rule(double y){rect(20.,y,730.,1.,white,.15);}
}
void sheet(Pilot& p,double x,double y,double w){
    Course road(p);
    const auto& book=reference(p);
    bool down=road.down;
    bool records=book.fast.elapsed()>0.;
    const bool frost=p.stationWeather==Weather::Frost;
    Scope scale(x,y,w/770.);
    rect(0.,0.,770.,462.,ink,.95,9.);
    border(0.,0.,770.,462.,white,.16,9.);
    auto label=[&](string line,double u,double v,double align=1.,RGB tone=stone){
        cap(line,u,v,tone,align,11.3);
    };
    if(records){
        auto badge=[&](const alpine::Card& c,double at,bool economy){
            auto& g=c.final();
            RGB color=economy?ice:amber;
            label(economy?"LOWEST ENERGY":"FASTEST TIME",at,29.,0.,color);
            text(economy?fmt("%+.2f kWh",g.adjusted):stamp(g.seconds),at,65.,33.,white,Digits,0.,-.7);
            text(economy?stamp(g.seconds):fmt("%+.2f kWh",g.adjusted),at+323.,38.,18.,color,Digits,1.);
            text(fmt("Peak disc   %.0f °C",g.hot),at+323.,67.,16.,stone,Digits,1.);
        };
        badge(book.fast,28.,false);badge(book.efficient,416.,true);
        rect(384.,18.,1.,67.,white,.20);
    }else{
        cap(frost?"ICE DISTANCE":"ROUTE NOTES",28.,29.,ice);
        text(frost?"How far can you go?":"Six sectors",28.,65.,30.,white,Bold,0.,-.76);
        text(frost?fmt("Best   %.0f m",book.longest):"Time and energy",742.,36.,20.,amber,Bold,1.);
        text(frost?"A full run also gets both records.":"Complete a run to fill both records.",742.,67.,16.,stone,Medium,1.);
    }
    rule(103.);
    label("SECTOR",27.,128.,0.);
    label("RISE",307.,128.);
    label(records?"SPLIT":"BENDS",433.,128.,1.,records?amber:stone);
    label(records?"DISC":"TIGHTEST",552.,128.,1.,records?amber:stone);
    label(records?"ENERGY":"MAX GRADE",742.,128.,1.,records?ice:stone);
    for(int i=0;i<alpine::sectors;++i){
        double start=road.line(i),end=road.line(i+1);
        double z=road.at(end).at.z-road.at(start).at.z;
        double t=166.+i*39.;
        if(!(i%2))rect(16.,t-18.,738.,36.,white,.041,4.);
        text(fmt("%02d",i+1),28.,t,14.,ice,Digits);
        text(road.section(i),65.,t,18.,white,Bold);
        auto digit=[&](string value,double x,RGB color){
            text(value,x,t,18.,color,Digits,1.,-.24);
        };
        digit(fmt("%+.0f m",z),307.,stone);
        if(records){
            auto& a=book.fast.gates;
            auto& b=book.efficient.gates;
            digit(stamp(a[i].seconds-(i?a[i-1].seconds:0.)),433.,white);
            digit(fmt("%.0f °C",a[i].hot),552.,amber);
            digit(fmt("%+.3f kWh",b[i].adjusted-(i?b[i-1].adjusted:0.)),742.,ice);
        }else{
            int count=0;double radius=1.e6,greatest=0.;
            for(auto& turn:road.turns())if(turn.apex>=min(start,end)&&turn.apex<max(start,end)){
                ++count;radius=min(radius,turn.radius);
            }
            for(double s=min(start,end);s<=max(start,end);s+=4.){
                double grade=.1*(road.at(s+5.).at.z-road.at(s-5.).at.z)*(down?-1.:1.);
                if(abs(grade)>abs(greatest))greatest=grade;
            }
            digit(fmt("%d",count),433.,white);
            digit(count?fmt("%.0f m",radius):"—",552.,stone);
            digit(fmt("%+.1f%%",greatest*100.),742.,ice);
        }
    }
    rule(388.);
    text(records?"Split and peak disc temperature come from your fastest run.":"Records cover all car setups for this direction and weather.",
         28.,412.,16.,stone,Medium);
    text("Energy includes speed at each line. Negative values mean recovery.",28.,438.,16.,stone,Medium);
}
void summary(Pilot& p,double x,double y,double w){
    Course road(p);bool down=road.down;
    double start=road.line(0),finish=road.line(alpine::sectors);
    double length=abs(finish-start);
    double change=road.at(finish).at.z-road.at(start).at.z;
    double mass=ledger(p.game.setup.load).kg+4*spec::wheelMass;
    double potential=mass*gravity*change/3.6e6;
    cap(road.trail?(down?"RETURN":"GRAVEL STAGE"):down?"DOWNHILL":"HILL CLIMB",x,y+27.,ice);
    text(fmt("%.2f km",length*.001),x+w,y+26.,21,white,Digits,1);
    double rise=road.trail?100.:alpine::pass().rise();
    int interval=road.trail?50:250;
    const double upper=y+70.,bottom=y+143.;
    auto at=[&](double f,double elevation){
        return V{x+52.+(w-66.)*f,bottom-(bottom-upper)*elevation/rise};
    };
    for(int i=0;i<3;i++){
        auto a=at(0.,double(interval*i)),b=at(1.,double(interval*i));
        text(fmt("%d",interval*i),x+38.,a.y,14,muted,Digits,1);
        stroke({a,b},white,1.,.18);
    }
    std::vector<V> path;
    double grade=0.;
    for(int i=0;i<=384;i++){
        double f=i/384.,s=mix(start,finish,f);
        grade=max(grade,abs(road.at(s+5.).at.z-road.at(s-5.).at.z)*.1);
        path.push_back(at(f,road.at(s).at.z));
    }
    auto fill=path;fill.push_back(at(1.,0.));fill.push_back(at(0.,0.));
    polygon(fill,ice,.13);
    stroke(path,ice,2.7);
    for(int i=1;i<alpine::sectors;++i){
        auto a=path[384*i/alpine::sectors];
        stroke({a,{a.x,bottom}},stone,1.,.43);
        circle(a.x,a.y,3.8,ice);circle(a.x,a.y,1.9,ink);
    }
    for(double f:{0.,1.}){
        V a=f>0.?path.back():path.front();
        circle(a.x,a.y,6.,f>0.?ice:accent);
        circle(a.x,a.y,2.6,ink);
    }
    cap("ELEVATION   /   M",x+52.,y+54.,stone,0.,10.8);
    auto value=[&](int i,string name,string str,RGB color){
        double t=bottom+32.+i*31.;
        text(name,x,t,18.,muted,Medium);
        text(str,x+w,t,18.3,color,Digits,1);
    };
    value(0,"Elevation change",fmt("%+.0f m",change),white);
    value(1,road.trail?"Steepest grade":down?"Steepest descent":"Steepest climb",fmt("%.1f%%",grade*100.),white);
    value(2,"Potential energy",fmt("%+.2f kWh",potential),ice);
    rect(x,y+257.,w,1,white,.16);
    const auto& best=reference(p);
    if(best.fast.elapsed()||best.longest>0.){
        cap("PERSONAL BESTS",x,y+281.,amber);
        if(best.fast.elapsed()){
            text("Fastest",x,y+313.,18.,muted,Medium);
            text(stamp(best.fast.elapsed()),x+w,y+313.,19.,white,Digits,1);
            text("Lowest energy",x,y+346.,18.,muted,Medium);
            text(fmt("%+.3f kWh",best.efficient.final().adjusted),x+w,y+346.,19.,ice,Digits,1);
        }else{
            text("Clean distance",x,y+313.,18.,muted,Medium);
            text(fmt("%.0f m",best.longest),x+w,y+313.,19.,ice,Digits,1);
            text("Keep moving to extend your run.",x,y+346.,17.,white,Medium);
        }
        return;
    }
    cap("TRY THIS",x,y+283.,amber);
    bool iceRoad=p.stationWeather==Weather::Frost;
    auto first=road.trail?(down?"Find a way back with less charge.":"Can you land all five crests?"):iceRoad?"How far can you get on ice?":down?"How much charge can you recover?":"Can you hold a constant speed?";
    auto second=road.trail?(down?"Watch the energy at each split.":"Try 60 km/h, then 80 km/h."):iceRoad?"Stay on the road and keep moving.":down?"Lift early. Compare with a full battery.":"Find the dip and watch the power reverse.";
    text(first,x,y+317.,19.,white,Bold,0,-.2,1.,w);
    text(second,x,y+346.,17.,muted,Medium,0,-.08,1.,w);
}
namespace {
void clockPanel(Pilot& p,const alpine::Reading& road,double top){
    bool trail=road.trail||p.game.gravel.running()||(!road.active()&&p.game.gravel.resultCard());
    const auto& trip=trail?p.game.gravel:p.game.summit;
    const auto& nav=p.navigator;
    bool route=nav.active(),second=nav.arrival>=0.||nav.alerts[0].label||nav.alerts[1].label;
    double x=route?35.:32.,y=route?(second?167.:121.):top,w=route?386.:350.;
    if(p.game.reviewing||p.game.lab||p.game.retry||p.game.match.drive||p.diagnostics||p.monitor)return;
    const auto& cup=p.game.stage;
    if(cup.car&&cup.practice>=0){
        auto r=cup.car->race;
        bool wait=p.game.practiceStart();
        rect(x,y,w,wait?76.:41.,ink,.83,7.);
        if(wait)text(p.releasePedals?"Release both pedals to start":
                     p.padHints()?"A   Coast      or use either pedal":"Return   Coast      or use either pedal",
                     x+16.,y+53.,16.,amber,Bold,0.,-.16,1.,w-32.);
        cap("PRACTICE",x+16.,y+21.,ice);
        text(fmt("%s   /   %02d   %s",rally::code[r.row()],cup.practice+1,
             r.trail()?timber::section(cup.practice,r.down()):alpine::section(cup.practice,r.down())),
             x+w-16.,y+21.,16.,white,Bold,1.,-.14,1.,w-140.);
        return;
    }
    if(!trip.running()&&!trip.resultCard()){
        if(!road.active())return;
        double d=trail?(road.down?road.fix.s-timber::road().finish():timber::lead-road.fix.s):
            (road.down?road.fix.s-alpine::pass().topLine():alpine::lowLine-road.fix.s);
        if(d>0.&&d<220.){
            rect(x,y,w,cup.car?74.:38.,ink,.83,7.);
            cap(trail?(road.down?"TIMBER RETURN":"TIMBER RUN"):road.down?"SUMMIT DESCENT":"FOREST ASCENT",x+16.,y+19.,ice);
            text(fmt("Start in %.0f m",std::ceil(d)),x+w-15.,y+19.,16.,white,Digits,1);
            if(cup.car){
                auto& target=cup.car->target.fast.final();
                cap("TOUR",x+16.,y+52.,amber);
                text(stamp(target.seconds)+fmt("   /   %+.3f kWh",target.adjusted),x+w-15.,y+52.,16.8,white,Digits,1.);
            }
        }
        return;
    }
    bool done=trip.resultCard();
    auto rival=p.game.opponent();
    const bool chase=cup.matches(trip)&&cup.started;
    const bool limit=trip.ice()&&!trip.finished()&&!trip.previousBest&&!chase;
    if(chase&&done){
        bool full=trip.finished();
        auto& target=cup.car->target.fast.final();
        rect(x,y,w,full?206.:125.,ink,.91,9.);
        cap(full?"TOUR FINISH":alpine::reason(trip.result),x+16.,y+21.,full?ice:amber,0.,13.4);
        auto label=!cup.stored?"Not saved":!full?"Clock stopped":
            cup.firsts?fmt("%d new stars",rally::medals(cup.firsts)):fmt("%d / 3 stars",rally::medals(cup.won));
        if(cup.stored&&rally::medals(cup.firsts)==1)label="1 new star";
        text(label,x+w-16.,y+21.,16.6,cup.firsts?amber:stone,Bold,1.);
        text(full?stamp(trip.seconds):fmt("%.2f km",trip.furthest*.001),x+16.,y+53.,26.,white,Digits);
        text(full?fmt("%+.2f s",cup.delta):stamp(trip.seconds),x+w-16.,y+53.,19.,cup.delta<=0.?ice:stone,Digits,1.);
        double row=y+95.;
        if(full){
            auto goal=[&](int i,string message,string value){
                double t=y+88.+i*26.;
                bool won=cup.won&(1<<i);
                circle(x+22.,t,5.,won?amber:stone,won?1.:.35);
                text(message,x+38.,t,15.2,won?white:stone,Medium);
                text(value,x+w-16.,t,15.2,won?ice:stone,Digits,1.);
            };
            goal(0,"Net at finish",fmt("%+.3f kWh",trip.net));
            goal(1,"Pace target",stamp(target.seconds));
            if(trip.seconds>rally::deadline(cup.car->target)+.005)goal(2,"Energy cutoff",stamp(rally::deadline(cup.car->target)));
            else goal(2,"Energy target",fmt("%+.3f kWh",target.adjusted));
            row=y+179.;
        }
        text(p.padHints()?"Y   Retry       Pause + R3   Tour":"R   Retry       Pause + Y   Tour",
             x+16.,row,15.3,stone,Bold,0.,-.12,1.,w-32.);
        return;
    }
    RGB status=done&&!trip.finished()&&!trip.farthest?amber:ice;
    rect(x,y,w,done?123.:rival?132.:91.,ink,.84,9.);
    if(done){
        cap(alpine::reason(trip.result),x+16.,y+21.,status,0,14.4);
        const char* message=!trip.persisted?"Not saved":trip.farthest&&!trip.finished()?"Distance record":
            trip.fastest&&trip.efficient?"Two new bests":trip.fastest?"Fastest run":trip.efficient?"Energy record":
            trip.finished()?(trail?"Stage complete":"Clean run"):limit?"On ice":"Clock stopped";
        text(message,x+w-16.,y+21.,16.,status,Bold,1);
    }else{
        cap(fmt("%02d / 06",trip.cleared+1),x+16.,y+20.,ice,0.,12.);
        text(trail?timber::section(trip.cleared,trip.down):alpine::section(trip.cleared,trip.down),x+94.,y+20.,15.4,white,Bold);
        if(chase)text(fmt("%+.2f s",cup.delta),x+w-16.,y+20.,16.,cup.delta<=0.?ice:amber,Digits,1.);
        else if(limit&&trip.previousDistance)
            text(fmt("Best %.0f m",trip.previousDistance),x+w-16.,y+20.,15.,amber,Digits,1.);
        else if(trip.previousBest)
            text(fmt("%+.2f s",trip.delta),x+w-16.,y+20.,16.,trip.delta<=0.?ice:amber,Digits,1);
        else text(fmt("%.2f km",trip.metres*.001),x+w-16.,y+20.,16.,stone,Digits,1);
    }
    double v=y+51.;
    string metric=limit?fmt("%.0f m",trip.furthest):stamp(trip.seconds);
    text(metric,x+16.,v,28.,white,Digits,0.,-.84,1.,164.);
    if(chase&&trip.cleared>0&&trip.sinceSplit<6.){
        text(fmt("%+.3f kWh",cup.energy),x+w-16.,v-7.,16.,cup.energy<=0.?ice:amber,Digits,1.);
        text("vs tour at split",x+w-16.,v+11.,12.8,stone,Medium,1.);
    }else if(!done&&trip.sinceSplit<4.2&&trip.cleared>0){
        auto& split=trip.card.gates;
        double t=split[trip.cleared-1].seconds-(trip.cleared>1?split[trip.cleared-2].seconds:0.);
        text("Split   "+stamp(t),x+w-16.,v,17.,ice,Digits,1.);
    }else{
        auto value=limit?stamp(trip.seconds):fmt("%+.2f kWh",trip.net);
        text(value,x+w-16.,v,19.,trip.net<0.?ice:white,Digits,1.);
    }
    if(done){
        auto a=trip.previousBest?fmt("%+.2f s   vs best",trip.delta):"First finish";
        string info=trip.finished()?a:fmt("%.2f km",trip.furthest*.001);
        text(info,x+16.,y+86.,16.,trip.finished()&&trip.delta<=0.?ice:stone,Digits);
        text(fmt("Peak disc   %.0f °C",trip.hot),x+w-16.,y+86.,16.,stone,Digits,1.);
    }
    if(rival){
        auto at=rival->line.at(rival->here);
        double t=y+107.;
        text(rival->official?"Tour here":"Best here",x+16.,t,15.4,0x88d4fc,Bold);
        text(fmt("%.0f km/h",at.car.velocity*3.6),x+188.,t,16.,white,Digits,1.,-.51);
        // Keep both pedals distinct, even if they overlap.
        auto pedal=[&](double v,double amount,const char* label,RGB color){
            text(label,x+210.,v,12.4,color,Bold);
            rect(x+250.,v-3.,w-266.,6.,white,.16,3.);
            if(amount>.01)rect(x+250.,v-3.,(w-266.)*amount,6.,color,1.,2.);
        };
        pedal(t-8.,at.power,"Drive",ice);
        pedal(t+8.,at.brake,"Brake",0xff9167);
    }
    double extent=(w-32.+4.)/alpine::sectors;
    double f=alpine::sectors*trip.metres/(trail?timber::distance():alpine::distance());
    for(int i=0;i<alpine::sectors;++i){
        double u=x+16.+i*extent,b=y+(done?105.:74.);
        rect(u,b,extent-4.,4.,white,.21,2.);
        if(f>i)rect(u,b,(extent-4.)*sat(f-i),4.,status,1.,2.);
    }
}
}
namespace {
void pictogram(const pace::Call& cue,V at,double radius,RGB hue){
    using T=pace::Type;
    auto& m=cue.note;
    auto point=[&](double x,double y){return at+V{x*radius/30.,y*radius/30.};};
    auto path=[&](std::initializer_list<V> line,double width=3.4){
        std::vector<V> list;
        for(auto v:line)list.push_back(point(v.x,v.y));
        routeStroke(list,hue,max(1.7,width*radius/30.));
    };
    if(m.type==T::Jump||m.type==T::Triple||m.type==T::Rock||m.type==T::Mud){
        if(m.type==T::Jump){
            path({{-18,10},{1,-5},{16,9}});
            path({{6,-14},{15,-10},{12,-2}});
            path({{-12,-2},{-6,-10},{1,-13},{9,-12},{14,-10}});
        }else if(m.type==T::Triple)path({{-19,6},{-13,-3},{-7,6},{0,-8},{7,6},{13,-3},{19,6}});
        else if(m.type==T::Rock){
            path({{-18,9},{-11,-5},{-4,-6},{2,-13},{9,-8},{17,9},{-18,9}});
            path({{-4,-6},{2,2},{10,2},{17,9}},2.);
        }else for(int d:{-1,1}){
            double x=d*8.;
            path({{x-2,15},{x+1,7},{x-1,-1},{x+2,-15}},4.5);
            for(double y:{-10.,1.,11.})path({{x-4,y},{x+4,y-2.}},2.7);
        }
        return;
    }
    if(m.type==T::Spring){
        for(int i:{-8,1,10})path({{-17.,i+1.},{-9.,i-3.},{0.,i+1.},{9.,i-3.},{17.,i+1.}},3.);
        return;
    }
    if(m.type==T::Grade){
        double h=m.grade>0.?1.:-1.;
        path({{-17,11*h},{17,-7*h},{17,11*h},{-17,11*h}});
        path({{-16,1.-h*5.},{15,1.-h*21.}},2.8);
        return;
    }
    if(m.type==T::Finish){
        for(int i=0;i<4;i++)for(int j=0;j<3;j++)if(!((i+j)%2)){
            auto p=point(-14+i*7.,-13+j*7.);rect(p.x,p.y,radius*7./30.,radius*7./30.,hue);
        }
        path({{-15,-13},{-15,15}},2.);
        return;
    }
    int severity=m.type==T::Turn?4:m.severity,hand=m.type==T::Turn?1:pg::sign(m.turn);
    double angle=severity==4?pi:severity==3?pi*.5:severity==2?.97:severity==1?.58:0.;
    std::vector<V> line;
    V pivot=point(severity==4?11.*hand:0.,severity==4?0.:1.);
    double unit=radius/30.;
    line.push_back(pivot+Y*15.*unit);line.push_back(pivot);
    for(int k=1;k<=10&&severity;k++){
        double t=angle*k/10.;
        line.push_back(pivot+V{-11.*hand*(1.-cos(t)),-11.*sin(t)}*unit);
    }
    V dir{-hand*sin(angle),-cos(angle)},perp=left(dir);
    V tip=line.back()+dir*(severity==4?13.:severity==0?18.:10.)*unit;
    line.push_back(tip-dir*6.*unit);
    routeStroke(line,hue,max(1.8,4.*unit));
    polygon({tip,tip+(-dir*10.+perp*7.)*unit,tip-(dir*10.+perp*7.)*unit},hue);
}
double notePanel(const Car& car,const alpine::Reading& r,pace::Mode mode){
    auto card=pace::read(car,r,mode);
    constexpr double x=32.,y=23.,w=350.;
    if(!card.count)return y;
    const auto& cue=card.next[0];
    const auto* target=coaching(card);
    bool shoulder=r.fix.gap>(r.trail?timber::road().halfWidth(r.fix.s)+1.2:alpine::pass().halfWidth(r.fix.s)+2.);
    bool slow=mode==pace::Mode::Single&&slowForSummit(car,r);
    auto important=[](const pace::Call& c){
        return c.note.type!=pace::Type::Finish&&(c.note.type!=pace::Type::Bend||c.note.severity>=3);
    };
    RGB hue=shoulder||slow||important(cue)?amber:ice;
    double second=card.count>1?45.:0.;
    rect(x,y,w,88.+second,ink,.87,10.);
    V base{x+43.,y+44.};
    circle(base.x,base.y,29.,hue,.13);
    pictogram(cue,base,29.,hue);
    text(slow?"Slow for turn":word(cue),x+85.,y+29.,23.,slow?amber:white,Bold,0,-.51,1.,153.);
    text(range(cue.metres),x+w-17.,y+29.,19.,hue,Digits,1);
    auto grade=abs(r.grade)<.0005?"0.0%":fmt("%+.1f%%",r.grade*100.);
    text(fmt("%.0f m",r.elevation),x+85.,y+61.,17.,stone,Digits);
    text(grade,x+165.,y+61.,17.,stone,Digits);
    double hot=rotor(car);
    if(shoulder)text("Off road",x+w-17.,y+61.,16.,amber,Bold,1);
    else if(r.trail&&hot<=375.)text(material(surfaceAt(car.spec.road,car.frame().p)).name,x+w-17.,y+61.,16.8,ice,Bold,1.,0.,1.,97.);
    else text(fmt("Disc %.0f°",hot),x+w-17.,y+61.,16.8,hot>375.?amber:stone,Digits,1);
    double bottom=y+88.+second;
    if(second){
        auto& next=card.next[1];
        RGB tint=important(next)?amber:stone;
        rect(x+18,y+86,w-36,1.,white,.16);
        pictogram(next,{x+43.,y+109.},19.,tint);
        text("Then",x+85.,y+109.,15.2,stone,Medium);
        text(word(next),x+132.,y+109.,17.,snow,Bold,0,-.31,1.,119.);
        text(range(next.metres),x+w-17.,y+109.,16.6,tint,Digits,1);
    }
    if(target){
        double top=bottom+6.;
        auto tint=card.urgent()?0xff9063:card.slowing?amber:ice;
        rect(x,top,w,55.,ink,.92,9.);
        rect(x,top+6,4.,43.,tint,.94,2.);
        text(action(card),x+17.,top+17.5,17.4,tint,Bold,0,-.26,1.,175.);
        text(word(*target),x+17.,top+38.5,14.7,snow,Medium,0,0.,1.,181.);
        text(fmt("%d",target->kmh),x+w-74.,top+27.,30.,white,Digits,1.,-1.);
        text("km/h",x+w-17.,top+29.,16.,stone,Medium,1.);
        bottom=top+55.;
    }
    return bottom+7.;
}
}
bool readout(Pilot& p){
    const Car& car=p.game.shown();
    auto r=read(car);
    auto y=r.active()&&!p.navigator.active()?notePanel(car,r,p.config.mountainNotes):23.;
    clockPanel(p,r,y);
    return (!p.navigator.active()&&r.active())||p.game.summit.resultCard()||p.game.gravel.resultCard();
}
void bestLine(const Game& game,V center,V at,double yaw,double scale,double radius){
    auto race=game.opponent();
    if(!race)return;
    const auto& line=race->line;
    M compass=rz(yaw-pi*.5);
    auto here=[&](const alpine::Picture& car){
        V d=car.car.pose.p-at;
        return compass*V{d.x,-d.y}*scale+V{0,32};
    };
    constexpr RGB blue=0x75c7fc;
    // Keep the path on the current pieces of road. The marker alone
    // follows the elapsed time. It can leave the map or the stage.
    double progress=race->here;
    const double end=min(line.duration,progress+10.);
    auto last=here(line.at(max(0.,progress-2.)));
    for(double t=max(0.,progress-2.)+.2;t<=end;t+=.2){
        auto ref=line.at(t);
        auto next=here(ref);
        if(norm2(last)<sq(radius-4.)&&norm2(next)<sq(radius-4.)&&norm2(next-last)>.02)
            stroke({center+last,center+next},ref.brake>.08?0xff9167:blue,2.7,t<progress?.31:.89);
        last=next;
    }
    if(auto pose=race->view()){
        V q=here(*pose);
        if(norm2(q)>sq(radius-7.))return;
        auto p=center+q;
        circle(p.x,p.y,6.,ink);
        circle(p.x,p.y,4.2,pose->lamps?0xff9167:blue);
    }
}
bool radar(const Car& car,V center,V at,double yaw,double scale,double radius){
    if(at.y<1100.||!passOpen(car.spec.road.layout))return false;
    auto& road=alpine::pass();
    auto fix=road.locate(at);
    auto gravel=hasTrail(car.spec.road.layout)?timber::road().locate(at):alpine::Fix{};
    bool onTrail=gravel.s>4.5&&gravel.gap<fix.gap;
    if(!onTrail&&!fix.near(48.))return false;
    roads(onTrail?gravel:fix,center,at,yaw,scale,{radius,radius},32.,true,onTrail,hasTrail(car.spec.road.layout));
    return true;
}
} // namespace pg::art::passview
