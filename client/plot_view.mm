#include "pilot.hpp"
#include "draw.hpp"
#include "contact_patch.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB ink=0x0b1115,grid=0x48565e,pale=0xeef3f5,dim=0x9eb0ba,gold=0xffbf57;
constexpr RGB lane[]={0x6ee5ca,0xff884e,0x93baff,0xead8a4};
std::string when(int k){
    int ms=k*2;
    return fmt("%01d:%02d.%03d",ms/60000,ms/1000%60,ms%1000);
}
std::string number(double v,int places,bool delta=false){
    if(abs(v)<.5*std::pow(10.,-places))v=0.;
    return fmt(delta?"%+.*f":"%.*f",places,v);
}
}
void TracePlot::wheelData(const State& state,double center,double bottom)const{
    if(!wheelSelected()||distance>.72)return;
    const auto& w=state.wheels[solo];
    double y=bottom-30;
    bool suspension=group==telemetry::Toe||group==telemetry::Heading||group==telemetry::Camber||group==telemetry::Travel;
    bool thermal=group==telemetry::Skin||group==telemetry::Inflation;
    if(group==telemetry::FlatSpots&&!w.detached){
        auto& t=w.tire;auto k=Tire::sectorAt(w.phase);
        double peak=t.flatSpot(),u=y-81.;
        bool loaded=w.load>=1.;
        rect(center-297.,u-2,594,103,ink,.88,7);
        text("Deepest flat spot",center-275.,u+18,15,muted,Medium);
        text(fmt("%.1f µm",peak*1.e6),center+275.,u+18,17,tires::wearColor(peak),Digits,1);
        for(int i=0;i<Tire::sectors;++i){
            double x=center+17.25*(i-Tire::sectors*.5);
            double height=8.+20.*sat(t.flats[i]/.0002);
            rect(x,u+32.,15,28.,white,.09,1);
            rect(x,u+60.-height,15,height,tires::wearColor(t.flats[i]),1,1);
            if(i==k&&loaded)rect(x,u+63,15,3,white,1,1);
        }
        text(loaded?fmt("At road   %02d / 32     %.1f µm",k+1,t.flats[k]*1.e6):"No ground contact",
             center-275.,u+82.,16,white,Digits);
        text(fmt("%.1f rev/s",abs(w.omega)/(2*pi)),center+275.,u+82.,16,ice,Digits,1);
        return;
    }
    if(w.detached||(!suspension&&!thermal&&group!=telemetry::Tread&&w.load<1.)){
        rect(center-121.,y-17.,242,34,ink,.84,7);
        text(w.detached?"Wheel detached":"No ground contact",center,y,17,gold,Medium,.5);
        return;
    }
    if(!suspension&&group<telemetry::DeckTorque){
        // Keep the summary below the bands. The same row is also
        // evaluated separately for each car in the paired viewer.
        double yy=y-54.;
        rect(center-297.,yy-28.,594,56.,ink,.88,7);
        auto portions=patch::percentages(w);
        for(int column=0;column<3;column++){
            patch::Sample sample(w,solo,column);
            auto& b=sample.data;
            double x=center+192.*(column-1);
            if(column)rect(x-96,yy-18,1,36,white,.16);
            text(patch::edges[sample.index],x-81.,yy-11,14,muted,Medium);
            text(sample.planted?sample.road():patch::pending(w)?"–":"Air",x+80.,yy-11,14,sample.planted?pale:gold,Bold,1);
            string left,right;
            switch(group){
                case telemetry::Grip:
                    left=fmt("μ %.2f",b.mu);
                    right=fmt("%.0f%%",100.*sample.used);
                    break;
                case telemetry::Film:
                case telemetry::Hydro:{
                    double gas=clamp(w.tire.kPa/290.,0.,1.65);
                    left=fmt("%.2f mm",b.waterMM());
                    right=fmt("−%.1f%%",76.5*b.hydro(abs(w.surfaceSpeed),gas,w.compound));
                    break;
                }
                case telemetry::Skin:
                case telemetry::Inflation:
                case telemetry::Tread:
                    left=fmt("%.2f mm",b.depth*1.e3);
                    right=fmt("%.1f °C",b.skin);break;
                case telemetry::Spin:
                case telemetry::Scrub:
                case telemetry::Brakes:
                    left=fmt("%+.2f kN",(group==telemetry::Scrub?b.fy:b.fx)*.001);
                    right=fmt("%.1f kW",b.slipW*.001);break;
                default:
                    left=fmt("%.2f kN",b.load*.001);
                    right=fmt("%d%%",portions[sample.index]);
            }
            if(sample.planted||thermal||group==telemetry::Tread){
                text(left,x-81.,yy+11,16,white,Digits,0,0.,1.,88);
                text(right,x+80.,yy+11,16,sample.used>.96?gold:ice,Digits,1,0.,1.,72);
            }else text("–",x,yy+11,16,dim,Medium,.5);
        }
    }
    // Use the velocities at force evaluation. Wheel speed has already
    // been integrated by the end of the step, particularly on ABS release.
    double ground=w.surfaceSpeed,slip=w.slip*max(1.25,abs(ground)),belt=ground+slip;
    rect(center-297.,y-20.,594,40.,ink,.83,7);
    auto datum=[&](int i,const char* name,double value,const char* unit,RGB color){
        double x=center+192.*(i-1);
        if(i)rect(x-96,y-9,1,18,white,.16);
        text(name,x-81.,y,15,muted,Medium);
        text(fmt("%.2f %s",value,unit),x+80.,y,16,color,Digits,1,0.,1.,103.);
    };
    if(group>=telemetry::Rut){
        auto& tire=state.soil.tires[solo];
        if(!tire.loss){
            text("Tire off the soft bed",center,y,17,gold,Medium,.5);
            return;
        }
        datum(0,"Depth",1000.*tire.depth,"mm",tire.depth<0.?gold:white);
        datum(1,"Packed",100.*tire.packing,"%",white);
        datum(2,"Drag",100.*tire.loss,"%",white);
        return;
    }
    if(group>=telemetry::DeckTorque){
        telemetry::DeckPoint point(state.bridges,w);
        if(point.id<0){
            text("Tire off the moving decks",center,y,17,gold,Medium,.5);
            return;
        }
        datum(0,"Pitch",point.degrees,"°",white);
        datum(1,"Rise",point.speed,"m/s",abs(point.speed)>.5?gold:white);
        datum(2,"Torque",point.kNm,"kN·m",white);
        return;
    }
    if(thermal){
        auto& t=w.tire;
        datum(0,"Pressure",t.kPa,"kPa",t.kPa<190?gold:white);
        datum(1,"Gas",t.gas,"°C",white);
        if(t.leak>0.)datum(2,"Leak",1000*t.outflow(),"g/s",gold);
        else datum(2,"Carcass",t.carcass,"°C",white);
        return;
    }
    if(group==telemetry::Film||group==telemetry::Hydro||group==telemetry::Tread){
        telemetry::ContactWater wet(w);
        datum(0,"Film",wet.film,"mm",white);
        datum(1,"Loss",wet.loss,"%",wet.loss>20.?gold:white);
        datum(2,"Depth",wet.tread,"mm",white);
        return;
    }
    if(suspension){
        datum(0,"Travel",1000.*w.q,"mm",white);
        datum(1,"Turn",w.angle/deg,"°",white);
        datum(2,"Stop",w.stop*.001,"kN",w.stop?gold:white);
        return;
    }
    datum(0,"Road",ground,"m/s",white);
    datum(1,"Tread",belt,"m/s",abs(slip)>1.&&abs(w.slip)>.12?gold:white);
    datum(2,"Load",w.load*.001,"kN",white);
}
void TracePlot::draw(Pilot& p){
    auto& g=p.game;
    const auto& run=primary(g);
    const bool reference=&run!=&g.run;
    prepare(run,g.playHead,p.scrub);
    const auto& scale=telemetry::scales[group];
    auto now=run.channels(g.playHead,group);
    auto pinned=pin<0?now:run.channels(pin,group);
    const auto* saved=reference?&g.run:g.match.drive.get();
    auto& other=p.comparisonPlot;
    int offset=g.savedTick(0),savedHead=g.savedTick();
    bool hasSample=saved&&savedHead>=0&&savedHead<=saved->size();
    auto baseline=hasSample?saved->channels(savedHead,group):telemetry::Values{};
    bool overlay=solo>=0&&saved&&from+offset<=saved->size()&&to+offset>=0;
    double bottom=lo,ceiling=hi;
    if(overlay){
        int first=max(0,from+offset),last=min(to+offset,saved->size());
        if(other.dirty||other.from!=first||other.to!=last||other.group!=group||other.solo!=solo){
            other.solo=solo;other.group=group;
            other.scan(*saved,first,last);
        }
        bottom=min(lo,other.lo);ceiling=max(hi,other.hi);
        if(bottom<0&&ceiling>0&&-bottom*4!=ceiling&&-bottom!=ceiling*4){
            ceiling=max(-bottom,ceiling);bottom=-ceiling;
        }
    }
    bool pad=p.padHints()||p.resumeProgress>0.;
    double W=p.width,H=p.height;
    double L=36,R=W-L,base=H-345;
    auto option=[&](Key key,string glyph,string label,double x,double y,double cap=35.){
        rect(x,y-14,cap,28,white,.115,5);
        border(x,y-14,cap,28,white,.24,5);
        text(glyph,x+cap*.5,y,13.2,pale,Bold,.5);
        double tx=x+cap+9;
        tx+=text(label,tx,y,16,pale,Medium);
        p.hit(x-4,y-20,tx-x+12,40,Click::KeyAction,int(key));
        return tx+23;
    };
    gradient(0,base-56,W,56,ink,ink,0.,.965,true);
    gradient(0,0,W,148,ink,ink,.88,0.,true);
    if(p.paired())p.experiment.title(p,base);
    else{
        text(p.experiment.watching()?"TEST    /    "+p.experiment.setting():"REPLAY    /    500 Hz",L,37,14,accent,Bold,0,1.52);
        text(when(g.playHead),L-1,74,34,white,Digits,0,-.8);
        text(fmt("%.1f km/h",norm(g.shown().state.v)*3.6),R,46,29,white,Digits,1);
        auto& a=g.shown().state;
        int lifted=0;
        for(auto& wh:a.wheels)lifted+=!wh.detached&&wh.load<1.;
        if(lifted)text(lifted==4?"AIRBORNE":fmt("%d UNLOADED",lifted),R,80,14,ice,Bold,1,1.1);
        else if(a.shell.contact>800.)text(fmt("CONTACT   %.1f kN",.001*a.shell.contact),R,80,14,accent,Bold,1,.9);
        if(inspect)wheelData(a,W*.5,base);
        if(pin>=0)text(fmt("Δt  %+.3f s",(g.playHead-pin)*spec::tick),L,111,18,gold,Digits);
    }
    // Keep the 3D view legible. The graph occupies the bottom strip and
    // uses the overlay resolution, independent of the scene render scale.
    rect(0,base,W,H-base,ink,.965);
    double x=L,y=base+22;
    text(fmt("%02d / %02d",index(g)+1,groups(g)),x,y,15,ice,Digits);
    text(scale.title,x+83,y,25,white,Bold,0,-.6,1,286);
    double xx=R-426;
    const char* note=saved?(solo<0?"Isolate a line to compare it against the saved drive.":overlay?
        "White line shows the saved drive at the same elapsed time.":"Outside the saved interval."):scale.note;
    if(p.experiment.watching())note=solo<0?"Isolate a line to compare with the original.":"The white line follows your original drive.";
    if(reference)note=p.experiment.watching()?
        (solo<0?"Original traces. The test has no movement here.":"The white line follows the test."):
        (solo<0?"Traces from the saved drive.":"The white line follows your drive.");
    text(note,L+392,y,16,saved?white:muted,Medium,0,0,1,xx-L-409);
    auto title=[&](int k,std::string label,double sx,Key act,double span=109.){
        bool sel=k>0;
        rect(sx,y-18,span,36,sel?ice:white,sel?.165:.083,6);
        text(label,sx+span*.5,y,16,sel?ice:pale,Bold,.5,-.1);
        p.hit(sx,y-21,span,43,Click::KeyAction,int(act));
    };
    title(0,pad?"LB   Prev":"[   Prev",xx,Key::PaintMinus,95.);
    title(0,pad?"RB   Next":"]   Next",xx+104,Key::PaintPlus,95.);
    title(pin>=0,pin<0?(pad?"Options   Pin":"V   Pin"):(pad?"Options   Clear":"V   Clear"),xx+208,Key::Telemetry,122.);
    title(0,pad?"X   Close":"Tab   Close",xx+339,Key::Strip,87.);
    double top=base+81,bot=base+227,h=bot-top;
    double x0=L+409,x1=R-6,width=x1-x0;
    p.scrubX=x0;p.scrubW=width;
    double side=L+310;
    text(scale.unit,L+4,top-14,16,ice,Bold);
    text(reference?(p.experiment.watching()?"Original":"Saved"):"Now",L+211,top-14,15,dim,Medium,1);
    text(pin<0?(reference?(p.experiment.watching()?"Test":"Now"):saved?(p.experiment.watching()?"Original":"Saved"):minimum()?"Low":"Peak"):"Change",side,top-14,15,pin<0?dim:gold,Medium,1);
    rect(L,top+2,310,1,grid,.71);
    for(int i=0;i<4;i++){
        double cy=top+24+i*36.;
        bool active=displayed(i);
        RGB tint=active?lane[i]:grid;
        if(solo==i)rect(L-9,cy-16,330.,33,tint,.085,6);
        circle(L+9,cy,5,tint);
        text(scale.labels[i],L+24,cy,17,active?white:dim,Medium,0,-.12,1,110);
        text(number(now[i],scale.decimals),L+211,cy,17,tint,Digits,1,0,1,76);
        if(active){
            if(pin<0&&saved)
                text(hasSample?number(baseline[i],scale.decimals):"—",side,cy,16,white,Digits,1,0,1,82);
            else if(pin<0){
                double value=lines[i].empty()?0.:lines[i].front().y;
                for(auto& v:lines[i])if(moreExtreme(v.y,value))value=v.y;
                text(number(value,scale.decimals),side,cy,16,pale,Digits,1,0,1,82);
            }else text(number(now[i]-pinned[i],scale.decimals,true),side,cy,16,gold,Digits,1,0,1,82);
        }
        p.hit(L-10,cy-16,330.,33,Click::Isolate,i);
    }
    auto px=[&](double k){return x0+(k-from)*width/max(1,to-from);};
    auto py=[&](double v){return bot-h*sat((v-bottom)/(ceiling-bottom));};
    int steps=ceiling>0&&bottom<0?(ceiling==-bottom?4:5):3;
    auto tickLabel=[&](double d){
        return number(d,ceiling-bottom>120?0:ceiling-bottom>5?1:2);
    };
    for(int i=0;i<=steps;i++){
        double v=mix(bottom,ceiling,double(i)/steps);if(abs(v)<1.e-9)v=0.;double z=py(v);
        rect(x0,z,width,v==0?1.5:1.,v==0?muted:grid,v==0?.58:.57);
        text(tickLabel(v),x0-14,z,14,dim,Digits,1);
    }
    int divs=min(6,max(1,to-from));
    for(int i=0;i<=divs;i++){
        int k=tickAt(double(i)/divs);
        double center=px(k);
        rect(center,top,1,h,grid,.48);
        text(when(k),center,bot+21,14.5,dim,Digits,i==0?0.:i==divs?1.:.5);
    }
    if(pin>=0&&pin>=from&&pin<=to){
        double r=px(pin),q=px(g.playHead);
        rect(min(r,q),top,abs(r-q),h,gold,.058);
        rect(r-1,top-6,2,h+6,gold,.81);
        polygon({{r-5,top-6},{r+5,top-6},{r,top+3}},gold);
    }
    std::vector<V> points;points.reserve(1750);
    if(overlay){
        for(auto& q:other.lines[solo])points.push_back({px(q.x-offset),py(q.y)});
        stroke(points,white,2.,.84);
        if(hasSample){
            circle(px(g.playHead),py(baseline[solo]),5.,white);
            circle(px(g.playHead),py(baseline[solo]),2.8,ink);
        }
    }
    for(int i=3;i>=0;i--)if(displayed(i)){
        points.clear();
        for(auto& v:lines[i])points.push_back({px(v.x),py(v.y)});
        stroke(points,lane[i],solo==i?2.45:1.75,.97);
    }
    if(minimum()||peakValue!=0.){
        double r=px(peak),y=py(peakValue);
        polygon({{r,y-5},{r+5,y},{r,y+5},{r-5,y}},lane[channel]);
    }
    double needle=px(g.playHead);
    rect(needle-1,top-9,2,h+14,white,.88);
    for(int i=0;i<4;i++)if(displayed(i)){
        circle(needle,py(now[i]),5.8,ink);
        circle(needle,py(now[i]),3.8,lane[i]);
    }
    p.hit(x0-8,top-12,width+16,h+43,Click::Seek);
    text(pad? "Left stick   Isolate trace":"R   Isolate trace",L,bot+21,14,dim,Medium);
    text((minimum()?"Low   ":"Peak   ")+when(peak),side,bot+21,14,lane[channel],Digits,1);
    rect(L,base+275,W-2*L,1,white,.14);
    x=L;y=base+308;
    x=option(Key::Space,pad?"A":"SPACE",g.playing?"Pause":"Play",x,y,pad?32:61);
    x=option(Key::Right,"←  →","Seek",x,y,49.);
    x=option(Key::Faster,"↑  ↓",fmt("%g×",g.playback),x,y,48.);
    x=option(Key::FrameNext,pad?"LT  RT":",   .","2 ms",x,y,pad?64:48);
    x=option(Key::Reverse,pad?"R3":"G",minimum()?"Go to low":"Go to peak",x,y);
    x=option(Key::Rear,pad?"L3":"Z",std::array{"Zoom","6 s","1 s","200 ms"}[zoom],x,y);
    if(!pad)x=option(Key::Export,"E","CSV",x,y);
    if(!p.experiment.watching()){
        double prev=x;
        x=option(Key::Accept,pad?"HOLD Y":"RETURN","Drive from here",x,y,73);
        if(p.resumeProgress>0.)rect(prev,y+18,(x-prev-22.)*p.resumeProgress,4,gold);
    }else x=option(Key::Ghost,"Y",p.experiment.nextView(g),x,y);
    x=option(Key::Replay,pad?"B":"P","Return",x,y);
    if(pad)text(wheelSelected()?"RS  Orbit     LS ↑ ↓  Zoom to wheel":"RS  Orbit     LS ↑ ↓  Distance",R,y,15,dim,Medium,1,0,1,R-x);
    else if(x+102<R){
        x=option(Key::Camera,"C",inspect?"Drive view":"Orbit",x,y);
        if(inspect&&wheelSelected()&&R-x>110)text("Scroll to wheel",R,y,15,dim,Medium,1,0,1,R-x);
    }
}
} // namespace pg::art

