#include "pilot.hpp"
#include "tirelab.hpp"
#include "draw.hpp"
#include "playground.hpp"
#include "lane_objects.hpp"
namespace pg::art {
using namespace ui;
namespace v=variation;
namespace {
constexpr RGB ink=0x0b1216,dim=0x9aaeb8,surface=0x1c262c,gold=0xffbc62,blue=0x91bfff;
constexpr const char* tabNames[]={"Drive","Grip","Ride","Impact","Braking","Alignment","Water","Decks","Ground","Objects","Stacks","Target","Axles","Tires","Skid","Belts","Wind"};
static_assert(std::size(tabNames)==Experiment::tabs);

void chip(Pilot& p,Key k,std::string key,std::string name,double x,double y,double w,bool bright=false){
    rect(x,y,w,53,bright?accent:white,bright?1.:.09,7);
    double cap=key.size()<=1?29:key=="RETURN"?70:key=="ESC"?45:60;
    rect(x+11,y+12,cap,29,bright?ink:white,bright?.18:.1,5);
    text(key,x+11+cap*.5,y+26,14.,white,Bold,.5);
    text(name,x+cap+25,y+26,18,white,Bold,0,-.17,1,w-cap-38);
    p.hit(x,y,w,53,Click::KeyAction,int(k));
}
void metric(const char* label,const char* unit,double a,double b,int dp,double x,double y,double w,
            double factor=1.,bool optional=false){
    auto print=[&](double v){return !std::isfinite(v)||(optional&&v<0)?"—":fmt("%.*f",dp,v*factor);};
    bool both=std::isfinite(a)&&std::isfinite(b)&&(!optional||min(a,b)>=0.);
    double diff=(b-a)*factor;
    bool same=abs(diff)<.5*std::pow(10.,-dp);
    text(label,x,y,17,muted,Medium,0,-.1,1,w*.244);
    text(unit,x+w*.385,y,15,dim,Medium,1);
    text(print(a),x+w*.59,y,18,white,Digits,1);
    text(print(b),x+w*.801,y,18,ice,Digits,1);
    text(!both?"—":fmt(same?"%.*f":"%+.*f",dp,same?0.:diff),x+w,y,17,same||!both?dim:white,Digits,1);
}
void measures(Pilot& p,const v::StudyResult& r,int tab,double x,double y,double w){
    int pages=p.experiment.pages();
    for(int i=0;i<pages;i++){
        double bw=(w+7.)/pages-7,bx=x+(bw+7.)*i;
        rect(bx,y,bw,40,i==tab?white:surface,i==tab?1.:.86,6);
        text(tabNames[p.experiment.kind(i)],bx+bw*.5,y+20,17,i==tab?ink:muted,Bold,.5,0.,1.,bw-7.);
        p.hit(bx,y,bw,40,Click::Measure,i);
    }
    tab=p.experiment.kind(tab);
    y+=65;
    text("MEASUREMENT",x,y,13,dim,Bold,0,1.3);
    text("ORIGINAL",x+w*.59,y,13,white,Bold,1,1.1);
    text("TEST",x+w*.801,y,13,ice,Bold,1,1.1);
    text("CHANGE",x+w,y,13,dim,Bold,1,1.1);
    auto& a=r.a;auto& b=r.b;
    auto row=[&](const char* key,const char* unit,double u,double v,int places,double multiplier=1.,bool optional=false){
        rect(x,y+14.5,w,1,white,.09);y+=29.5;
        metric(key,unit,u,v,places,x,y,w,multiplier,optional);
    };
    if(tab==16){
        const auto& u=a.lane;const auto& v=b.lane;
        builder::Goals goals(p.experiment.source.spec.road.track);
        row("Peak side force","kN",u.lateral,v.lateral,2,.001);
        row("Side impulse","N·s",u.lateralImpulse,v.lateralImpulse,1);
        row("Peak yaw torque","N·m",u.yawTorque,v.yawTorque,0);
        if(goals.balls){
            row("Ball travel","m",a.tally.longest,b.tally.longest,2);
            if(goals.singlePair()){
                row("Left pin down","",bool(a.tally.tipped&0x5555),bool(b.tally.tipped&0x5555),0);
                row("Right pin down","",bool(a.tally.tipped&0xaaaa),bool(b.tally.tipped&0xaaaa),0);
            }else{
                row("Pins down","",a.tally.pins(),b.tally.pins(),0);
                row("Clean gates","",a.tally.gates(),b.tally.gates(),0);
            }
            row("Drums hit","",a.tally.drums(),b.tally.drums(),0);
        }else{
            row("Off centre","m",u.side,v.side,3);
            row("Airborne in wind","s",u.windFlight,v.windFlight,3,spec::tick);
            row("Clean gates","",a.tally.gates(),b.tally.gates(),0);
            row("Entry to end","s",u.ticks,v.ticks,3,spec::tick);
        }
    }else if(tab==15){
        row("First 8 m","s",a.eight,b.eight,3,1.,true);
        row("Peak belt","km/h",a.beltPeak,b.beltPeak,1);
        row("To belts","kJ",a.beltWork,b.beltWork,2,.001);
        row("Still spinning","kJ",a.beltWork-a.beltLoss,b.beltWork-b.beltLoss,2,.001);
        row("Bearing loss","kJ",a.beltLoss,b.beltLoss,2,.001);
        row("Peak shaft","rpm",a.axleRPM,b.axleRPM,0);
        row("Distance","m",a.path,b.path,2);
    }else if(tab==14&&v::timing(p.experiment.request.factor)){
        row("Entry speed","km/h",a.kickSpeed,b.kickSpeed,1,1.,true);
        row("First input","ms",a.initialMove,b.initialMove,0,1000.,true);
        row("Time to save","s",a.saveTime,b.saveTime,3,1.,true);
        row("Peak heading","°",a.selectedPeak,b.selectedPeak,1,1.,true);
        row("Centre error","m",a.selectedOffset,b.selectedOffset,3,1.,true);
        row("Saves","",a.slideSaves,b.slideSaves,0);
        row("Clean gates","",a.tally.gates(),b.tally.gates(),0);
    }else if(tab==14){
        row("Entry speed","km/h",a.kickSpeed,b.kickSpeed,1,1.,true);
        row("Rear impulse","N·s",a.kickImpulse,b.kickImpulse,1);
        row("Plate work","kJ",a.kickJ,b.kickJ,3,.001);
        row("Time to save","s",a.saveTime,b.saveTime,3,1.,true);
        row("Peak yaw","°",a.maxHeading,b.maxHeading,1);
        row("Saves","",a.slideSaves,b.slideSaves,0);
        row("Clean gates","",a.tally.gates(),b.tally.gates(),0);
    }else if(tab==13){
        for(int i=0;i<4;i++)row(wheelName(i),"kPa",a.endKPa[i],b.endKPa[i],1);
        row("Hottest strip","°C",a.peakSkin,b.peakSkin,1);
        row("Peak leak","g/s",a.leak,b.leak,1,1000.);
        row("Deepest flat","mm",a.flat,b.flat,3,1000.);
    }else if(tab==12){
        row("Distance","m",a.path,b.path,2);
        row("End speed","km/h",a.exit,b.exit,1);
        row("Front transfer","N·m",a.clutchNm[0],b.clutchNm[0],1);
        row("Rear transfer","N·m",a.clutchNm[1],b.clutchNm[1],1);
        row("Front spread","rpm",a.axleSpread[0],b.axleSpread[0],0);
        row("Rear spread","rpm",a.axleSpread[1],b.axleSpread[1],0);
        row("Net energy","Wh",a.energy,b.energy,2);
    }else if(tab==0){
        row("Distance","m",a.path,b.path,2);
        row("Top speed","km/h",a.top,b.top,1);
        row("End speed","km/h",a.exit,b.exit,1);
        if(a.launchTime>=0.||b.launchTime>=0.)row("0–100 km/h","s",a.launchTime,b.launchTime,3,1.,true);
        else row("Peak power","kW",a.peakPower,b.peakPower,1);
        row("Net energy","Wh",a.energy,b.energy,2);
        row("Recovered","Wh",a.regen,b.regen,2);
        row("Peak shaft","rpm",a.axleRPM,b.axleRPM,0);
    }else if(tab==1){
        row("Wheel slip","m/s",a.peakSpin,b.peakSpin,2);
        row("Side slip","m/s",a.peakScrub,b.peakScrub,2);
        row("Grip used","%",a.peakGrip,b.peakGrip,1);
        row("Traction cut","s",a.cut,b.cut,3,spec::tick);
        row("ABS relief","s",a.relief,b.relief,3,spec::tick);
        row("Stability aid","s",a.stability,b.stability,3,spec::tick);
        row("Peak tire load","kN",a.field.peakLoad,b.field.peakLoad,2,.001);
    }else if(tab==2){
        auto& m=a.field;auto& n=b.field;
        row("Peak tire load","kN",m.peakLoad,n.peakLoad,2,.001);
        row("Travel","mm",m.worstTravel,n.worstTravel,1,1000.);
        row("Peak roll","°",m.peakBank,n.peakBank,1,1./deg);
        row("Seat force","g",a.peakSeat,b.peakSeat,2);
        row("2+ unloaded","s",m.twoTicks,n.twoTicks,3,spec::tick);
        row("Longest flight","s",m.longest,n.longest,3,spec::tick);
        row("Flight distance","m",m.longestDistance,n.longestDistance,2);
    }else if(tab==3){
        row("First contact","s",a.firstHit,b.firstHit,3,1.,true);
        row("Impact speed","km/h",a.firstHit<0?-1.:a.impactSpeed,b.firstHit<0?-1.:b.impactSpeed,1,1.,true);
        row("Peak contact","kN",a.force,b.force,1);
        row("Impulse","N s",a.impulse,b.impulse,0);
        row("Displacement","mm",a.crush,b.crush,1);
        row("Seat force","g",a.peakSeat,b.peakSeat,2);
        row("Damage","%",a.damage,b.damage,1);
    }else if(tab==4&&v::timing(p.experiment.request.factor)){
        row("Brake applied","s",a.appliedAt,b.appliedAt,3,1.,true);
        row("Braking from","km/h",a.appliedAt<0?-1.:a.brakeFrom,b.appliedAt<0?-1.:b.brakeFrom,1,1.,true);
        row("Before brake","m",a.beforeBrake,b.beforeBrake,2,1.,true);
        row("Under braking","m",a.stop,b.stop,2,1.,true);
        row("Total to stop","m",a.stop<0?-1.:a.beforeBrake+a.stop,b.stop<0?-1.:b.beforeBrake+b.stop,2,1.,true);
        row("Time braking","s",a.stopTime,b.stopTime,3,1.,true);
        row("Side drift","m",a.stop<0?-1.:a.swerve,b.stop<0?-1.:b.swerve,2,1.,true);
    }else if(tab==4){
        row("Braking from","km/h",a.brakeFrom?a.brakeFrom:-1.,b.brakeFrom?b.brakeFrom:-1.,1,1.,true);
        row("Stop distance","m",a.stop,b.stop,2,1.,true);
        row("Time to stop","s",a.stopTime,b.stopTime,3,1.,true);
        row("Side drift","m",a.stop<0?-1.:a.swerve,b.stop<0?-1.:b.swerve,2,1.,true);
        row("ABS relief","s",a.relief,b.relief,3,spec::tick);
        row("Peak disc","°C",a.peakRotor,b.peakRotor,1);
        row("Peak regen","kW",a.peakBraking,b.peakBraking,1);
    }else if(tab==11){
        row("Target mass","kg",a.targetKg,b.targetKg,2);
        row("Top target speed","km/h",a.targetSpeed,b.targetSpeed,1);
        row("Target squeeze","mm",a.squeeze,b.squeeze,1,1000.);
        row("Work into target","kJ",a.targetWork,b.targetWork,2,.001);
        row("Normal impulse","N s",a.targetImpulse,b.targetImpulse,0);
        row("Peak contact","kN",a.force,b.force,1);
        row("Body displacement","mm",a.crush,b.crush,1);
    }else if(tab==10){
        row("Peak contact","kN",a.force,b.force,1);
        row("Body movement","mm",a.crush,b.crush,1);
        row("Max tire shift","mm",a.stackTravel,b.stackTravel,1,1000.);
        row("Max layer shear","mm",a.stackShear,b.stackShear,1,1000.);
        row("Net work","kJ",a.stackWork,b.stackWork,2,.001);
        row("Damping","kJ",a.stackLoss,b.stackLoss,2,.001);
        row("Stop losses","kJ",a.stackStop,b.stackStop,2,.001);
    }else if(tab==9){
        row("Clean gates","",a.tally.gates(),b.tally.gates(),0);
        row("Missed gates","",std::popcount(a.tally.passed^a.tally.clean),std::popcount(b.tally.passed^b.tally.clean),0);
        row("Pins down","",a.tally.pins(),b.tally.pins(),0);
        row("Orange drums hit","",a.tally.drums(),b.tally.drums(),0);
        row("Longest ball","m",a.tally.longest,b.tally.longest,2);
        row("Objects moved","",a.moved,b.moved,0);
        row("First object moved","s",a.firstObject,b.firstObject,3,1.,true);
    }else if(tab==8){
        row("Front rut","mm",a.meanDepth(0),b.meanDepth(0),1,1000.);
        row("Rear rut","mm",a.meanDepth(1),b.meanDepth(1),1,1000.);
        row("Deepest rut","mm",a.rut,b.rut,1,1000.);
        row("Highest bank","mm",a.bank,b.bank,1,1000.);
        row("Settled volume","L",a.settled,b.settled,1);
        row("Distance","m",a.path,b.path,2);
        row("End speed","km/h",a.exit,b.exit,1);
    }else if(tab==7){
        row("Vertical speed","m/s",a.floorSpeed,b.floorSpeed,2);
        row("Pivot torque","kN·m",a.shaftTorque,b.shaftTorque,1);
        row("Damper work","kJ",a.dissipated,b.dissipated,3,.001);
        row("Stop losses","kJ",a.stops,b.stops,3,.001);
        row("Peak tire load","kN",a.field.peakLoad,b.field.peakLoad,2,.001);
        row("Peak roll","°",a.field.peakBank,b.field.peakBank,1,1./deg);
        row("Seat force","g",a.peakSeat,b.peakSeat,2);
    }else if(tab==6){
        row("Min tread","mm",a.minTread>99.?NAN:a.minTread,b.minTread>99.?NAN:b.minTread,3);
        row("Peak film","mm",a.film,b.film,2);
        row("Deep water","s",a.flooded,b.flooded,3,spec::tick);
        row("Peak grip loss","%",a.waterLoss,b.waterLoss,1);
        row("Front imbalance","pt",a.waterSplit,b.waterSplit,1);
        row("Stop distance","m",a.stop,b.stop,2,1.,true);
        row("Side drift","m",a.stop<0?-1.:a.swerve,b.stop<0?-1.:b.swerve,2,1.,true);
    }else{
        const char* wheel[]={"Toe · front left","Toe · front right","Toe · rear left","Toe · rear right"};
        for(int i=0;i<4;i++)row(wheel[i],"°",a.attached[i]?a.toe[i]:NAN,b.attached[i]?b.toe[i]:NAN,3);
        for(int i=0;i<2;i++)row(i?"Right tie rod":"Left tie rod","mm",a.attached[i]?a.tie[i]:NAN,b.attached[i]?b.tie[i]:NAN,3);
        row("End offset","m",a.sideOffset,b.sideOffset,2);
    }
}
void paths(Pilot& p,const v::StudyResult& r,double x,double y,double w,bool shots){
    const bool ball=shots&&!r.flight.empty();
    const auto* line=ball?r.flight.data():r.line.data();
    const double peak=ball?r.flightGap:r.separation;
    const int tick=ball?r.flightTick:r.separatedAt;
    double span=(w-12.)*.48;
    rect(x,y,span,142,surface);rect(x+span+12,y,w-span-12,142,surface);
    double x0=1.e9,y0=1.e9,x1=-1.e9,y1=-1.e9;
    for(int i=0;i<r.points;++i)for(auto v:{line[i].a,line[i].b}){
        x0=min(x0,v.x);x1=max(x1,v.x);y0=min(y0,v.y);y1=max(y1,v.y);
    }
    double v=min((span-57)/max(.5,x1-x0),84./max(.5,y1-y0));
    auto map=[&](V root){return V{x+span*.5+v*(root.x-.5*(x0+x1)),y+86.-v*(root.y-.5*(y0+y1))};};
    double x2=x+span+30,w2=w-span-48;
    int pos=clamp(int(sat(std::fmod(p.time/5.,1.24))*(r.points-1)),0,r.points-1);
    std::vector<V> a,b,delta;
    for(int j=0;j<r.points;++j){
        auto& q=line[j];a.push_back(map(q.a));b.push_back(map(q.b));
        double t=double(j)/(r.points-1);
        delta.push_back({x2+w2*t,y+121-73*sat(gap(q.a,q.b)/max(.001,peak))});
    }
    text(ball?"BALL PATHS":"PATHS",x+17,y+21,13,dim,Bold,0,1.25);
    for(int i=0;i<2;++i){
        double label=x+span-17-i*81.;
        circle(label-(i?66.:42.),y+21,4,i?white:ice);
        text(i?"Original":"Test",label,y+21,14,i?white:ice,Medium,1);
    }
    stroke(a,white,3.8,.87);stroke(b,ice,2.,.95);
    circle(a[pos].x,a[pos].y,6,white);circle(b[pos].x,b[pos].y,4,ice);
    for(int i=0;i<5;i++)rect(x2+w2*.25*i,y+45,1,77,white,.08);
    for(int i=0;i<3;i++)rect(x2,y+48+36.5*i,w2,1,white,.11);
    text(ball?"BALL GAP":"MAX GAP",x2,y+21,13,dim,Bold,0,1.25);
    text(fmt("%.2f m   /   %.3f s",peak,tick*spec::tick),x2+w2,y+21,16,white,Digits,1);
    stroke(delta,gold,2.4);
    circle(delta[pos].x,delta[pos].y,4,gold);
}
void shiftedInputs(const Experiment& ex,const Recording& recording,double x,double y,double w){
    const auto& src=ex.source;
    auto factor=ex.request.factor;
    bool steer=factor==v::SteerTime;
    int delay=int(ex.request.value/2.),begin=src.timingFrom;
    // Keep an individual correction legible even in a long recording.
    // The full-length graph remains available in paired playback.
    int n=std::min(1500,src.ticks);
    int target=src.firstChange(factor);
    bool nearCursor=begin>0&&target-begin<n-460;
    int start=clamp(nearCursor?begin-150:target-410,0,src.ticks-n);
    int end=start+n;
    double left=x+139,right=x+w-25,width=right-left;
    auto at=[&](double i){return left+width*(i-start)/(n-1);};
    rect(x,y,w,248,surface,.94,9);
    text("INPUT PREVIEW",x+22,y+26,14.,dim,Bold,0,1.3);
    auto label=[&](double u,const char* name,RGB color){
        rect(u,y+25,20,2.4,color);
        text(name,u+29,y+26,16.3,color,Medium);
    };
    label(x+218,"Original",white);label(x+346,"Test",ice);
    text(fmt("%.3f – %.3f s",start*spec::tick,(end-1)*spec::tick),right,y+26,16.3,muted,Digits,1);
    double top=y+57.,h=143.;
    if(begin>start){
        double stop=at(begin);
        rect(left,top,stop-left,h,white,.044);
        rect(stop,top,1.5,h,gold,.78);
    }
    for(int j=0;j<=5;++j){
        double t=mix(double(start),double(end-1),j/5.);
        rect(at(t),top,1,h,white,.09);
        text(fmt("%.3f",t*spec::tick),at(t),top+h+22,14.4,dim,Digits,.5);
    }
    for(int row=0;row<(steer?1:2);++row){
        double base=top+(steer?h*.5:row?h:h*.445);
        double amp=h*(steer?.5:.43);
        text(steer?"Steering":row?"Brake":"Accelerator",x+21,steer?base:base-amp*.5,16.6,muted,Medium);
        if(steer){
            text("Left",x+21,top+9,14.,dim,Medium);
            text("Right",x+21,top+h-9,14.,dim,Medium);
        }
        rect(left,base,width,1,white,.22);
        for(int variant=0;variant<2;++variant){
            std::vector<V> line;
            line.reserve(n);
            int last=-1;
            double previous=0.;
            for(int i=start;i<end;++i){
                auto u=recording.applied(variant?v::inputIndex(i,begin,src.ticks,delay):i);
                double value=steer?u.steer:row?u.brake:u.power;
                if(i!=start&&value==previous&&i!=end-1)continue;
                if(i>start&&value!=previous&&last<i-1)line.push_back({at(i-1),base-amp*previous});
                last=i;
                line.push_back({at(i),base-amp*value});
                previous=value;
            }
            stroke(line,variant?ice:white,variant?2.45:2.,variant?1.:.83);
        }
    }
}
void inputs(const TracePlot& commands,double x,double y,double w,int n){
    rect(x,y,w,248,surface,.94,9);
    text("RECORDED INPUTS",x+23,y+27,14,dim,Bold,0,1.25);
    text(fmt("%.3f s    /    %d steps",n*spec::tick,n),x+w-23,y+27,16,white,Digits,1);
    double first=x+128.,width=w-158.;
    for(int i=0;i<3;i++){
        std::vector<V> line;
        RGB color=i==0?blue:i==1?ice:accent;
        double top=y+61+59*i;
        text(std::array{"Steering","Accelerator","Brake"}[i],x+23,top+22,16,white,Medium);
        for(int j=0;j<6;j++)rect(first+j*width*.2,top,1,44,white,.08);
        rect(first,i==0?top+22:top+44,width,1,white,.13);
        // Use the same extrema-preserving scan as the replay graphs.
        // A quick pedal tap can be shorter than a single screen pixel.
        for(auto point:commands.lines[std::array{2,0,1}[i]]){
            double v=i==0?.5+point.y*.005:point.y*.01;
            line.push_back({first+width*(point.x-1.)/max(1,n-1),top+44.-44.*v});
        }
        stroke(line,color,2.3,.96);
    }
}
}
void Experiment::title(const Pilot& p,double end)const{
    const auto& g=p.game;
    const auto& base=*job->original;
    double mid=p.width*.5;
    rect(mid-1.6,0,3.2,end,ink,.68);
    rect(mid-.55,0,1.1,end,white,.47);
    int ms=g.playHead*2;
    rect(mid-80.,22,160,40,ink,.95,6);
    text(fmt("%d:%02d.%03d",ms/60000,ms/1000%60,ms%1000),mid,42,21,white,Digits,.5);
    if(p.plot.open&&p.plot.pin>=0){
        rect(mid-80.,65,160,31,ink,.84,5);
        text(fmt("Δt  %+.3f s",(g.playHead-p.plot.pin)*spec::tick),mid,80,16,gold,Digits,.5);
    }
    const bool shooting=!p.plot.open&&objects()&&(playground::flight(g.shown())||playground::flight(base.shown()));
    auto& d=v::dial(request.factor);
    auto initial=source.worked&&request.factor==v::LaneShape?std::string("Used tracks"):(source.varied&d.bit)?std::string("Mixed"):value(request.factor,source.original(request.factor));
    for(int i=0;i<2;++i){
        auto& car=i?g:base;
        const auto& a=car.shown().state;
        double x=i?mid+110:35;
        auto tone=i?ice:white;
        std::string setting=std::string(d.name)+"   "+(i?value(request.factor,request.value):initial);
        text(i?"TEST":"ORIGINAL",x,38,15,tone,Bold,0,1.75);
        text(setting,x+113,38,19,tone,Medium,0,0,1,mid-256);
        if(shooting){
            text(playground::objects(car.shown()),x,77,20,tone,Medium,0,0,1,mid-162);
            continue;
        }
        text(fmt("%.1f km/h",norm(a.v)*3.6),x,77,25,white,Digits);
        p.plot.wheelData(a,mid*(i+.5),end);
        int track=p.plot.solo;
        if(track>=0){
            auto& s=telemetry::scales[p.plot.group];
            auto v=car.run.channels(car.playHead,p.plot.group)[track];
            text(fmt("%s   %.*f %s",s.labels[track],s.decimals,v,s.unit),x+187,77,19,tone,Medium,0,0,1,mid-336);
        }
    }
}
void Experiment::draw(Pilot& p)const{
    const double W=p.width,H=p.height,L=max(55.,(W-1640.)*.5),R=W-L,y=(H-900.)*.5;
    const bool pad=p.padHints();
    const auto f=request.factor;
    auto& d=v::dial(f);
    bool busy=running(),known=ready();
    {
        ui::Background shadeLayer;
        gradient(0,0,W,H,ink,ink,.988,.917);
    }
    const auto* tireTest=weatherRow==Pilot::TireRow?&rubber::trials[p.workshop.trial]:nullptr;
    text(tireTest?"PROVING GROUND     /     TIRE WORKSHOP":driveRow>=0?"PROVING GROUND     /     AXLE TEST":weatherRow>=0?"PROVING GROUND     /     BRAKE TEST":guideIndex>=0?"PROVING GROUND     /     DRIVER GUIDE":"PROVING GROUND     /     REPLAY",L,y+42,14,ice,Bold,0,1.55);
    text("What if?",L-2,y+91,49,white,Bold,0,-1.62);
    text(tireTest?tireTest->name:weatherRow>=0?"Straight   /   100 km/h":pg::start(location).label,R,y+53,25,white,Bold,1,-.55);
    if(pendingLesson()){
        text(d.name+std::string("    /    ")+value(f,request.value),L,y+352,38,white,Bold);
        text(job->progress.cancel.load()?"Stopping…":"Running both cars with the same inputs",L,y+425,22,dim,Medium);
        rect(L,y+461,R-L,5,white,.1,2.5);
        auto fraction=sat(job->progress.fraction());
        if(fraction>0.)rect(L,y+461,(R-L)*fraction,5,ice,1.,2.5);
        chip(p,Key::Back,pad?"B":"ESC","Cancel",L,y+721,266);
        return;
    }
    text(fmt("%d inputs    /    %.3f s    /    500 Hz",source.ticks,source.ticks*spec::tick),
         R,y+90,16,dim,Digits,1);
    double list=min(431.,(R-L)*.345),x=L+list+47,w=R-x;
    text("CHANGE ONE SETTING",L+17,y+143,13,dim,Bold,0,1.2);
    text("ORIGINAL",L+list-19,y+143,13,dim,Bold,1,1.15);
    int row=0;
    // Only show course-specific controls and timing dials when they
    // have a target. Leave fixed setup rows in place on older drives.
    auto visible=[&](int i){
        return i<v::LineOffset||source.available(v::Factor(i));
    };
    int rows=0;
    for(int i=0;i<v::Count;++i)rows+=visible(i);
    double step=624./rows;
    for(int i=0;i<v::Count;i++){
        if(!visible(i))continue;
        double top=y+164+row++*step;
        bool active=f==i,allowed=source.available(v::Factor(i));
        if(active||row%2==1)rect(L,top,list,step-3,active?accent:white,active?1.:.04,5);
        text(v::dial(v::Factor(i)).name,L+17,top+step*.46,17,active?white:allowed?white:dim,
             active?Bold:Medium,0,0,allowed?1.:.47,list*.63);
        std::string initial=(source.varied&v::dial(v::Factor(i)).bit)?"Mixed":
            allowed?(source.worked&&i==v::LaneShape?"Used tracks":value(v::Factor(i),source.original(v::Factor(i)))):"—";
        text(initial,L+list-19,top+step*.46,16,active?white:dim,Digits,1);
        if(allowed&&!active&&!busy)p.hit(L,top,list,step,Click::Variable,i);
    }
    text(d.name,x,y+149,28,white,Bold,0,-.55);
    double slider=252;
    rect(R-slider,y+124,slider,50,white,.095,6);
    text(value(f,request.value),R-slider*.5,y+149,22,ice,Bold,.5);
    const bool worked=f==v::LaneShape&&source.worked;
    if(!worked)for(int s:{0,1}){
        double center=R-slider+(s?slider-25:25);
        text(s?"›":"‹",center,y+147,29,white,Medium,.5);
        if(!busy)p.hit(R-slider+s*slider*.5,y+124,slider*.5,50,Click::KeyAction,int(s?Key::Right:Key::Left));
    }
    const char* note=worked?"Refill the same lane. Choose Starting line to try another path through the existing ruts.":
        f==v::LaneShape&&request.value==v::lockPlates?"Lock all kick plates. Keep the driver, obstacles and grip changes exactly the same.":
        f==v::LaneShape&&request.value==v::reverseKicks?"Reverse every kick without swapping the left and right surfaces.":
        f==v::LaneShape&&request.value==v::halfTravel?"Halve the stroke of each kick plate, rounding up to the nearest 85 mm.":
        f==v::LaneShape&&request.value==v::firmBeds?"Keep the same height and surface. The test beds resist compaction and have no extra drag from loose material.":d.note;
    if(f==v::Puncture){
        auto when=fmt("At %.3f s    /    ",source.event*spec::tick);
        text(when+"Only the selected tire gets a new leak. Steering and pedals stay the same.",x,y+200,17,muted,Medium,0,0,1,w);
    }else if(v::timing(f)){
        auto start=source.timingFrom?fmt("From %.3f s",source.timingFrom*spec::tick):std::string{"Whole drive"};
        text(start+"    /    "+note,x,y+200,17,muted,Medium,0,0,1,w);
    }else text(note,x,y+200,17,muted,Medium,0,0,1,w);
    if(known){
        auto& r=job->result;
        paths(p,r,x,y+229,w,kind(tab)==16);
        measures(p,r,tab,x,y+390,w);
        auto note=std::array{
            "Net energy uses battery output, including recovered energy.",
            "Peak slip is the speed across the ground at a loaded tire. Aid times count demand above 0.5%.",
            "An attached tire is unloaded below 1 N. Flight ends at the first touchdown.",
            "Simulated body contact over 1 kN. Displacement is the largest local sheet motion.",
            "First brake ≥10% above 3 m/s to 1 km/h. Peaks and ABS time cover the full drive.",
            "Toe with steering centered. Tie rod change from stock. Offset from start heading, left positive.",
            "Deep water starts at 2 mm while moving above 1 m/s. Imbalance compares grip loss at the front tires.",
            "Speed and torque are peaks under a loaded tire. Work and losses cover every deck for the whole drive.",
            "Axle depths average loaded samples on the beds. Peaks and settled volume include earlier passes.",
            "Both posts must stay in place until the rear clears the gate. Ball distance is measured along the lane.",
            "Shear is the difference between adjacent tires. Work and losses are summed across the stacks.",
            "One target. Work and impulse include panel and tire contact during hard hits.",
            "Transfer is peak clutch torque. Spread is the largest left to right wheel speed difference.",
            "Final gauge pressure per wheel. Hottest strip, leak rate and permanent flat spot are peaks across the car.",
            "First kick, positive toward the left. Peak yaw, saves and clean gates cover the whole lane.",
            "First 8 m from a standing rig start at 5% throttle. Energy and speed cover every belt.",
            "Forces on the car. Impulse adds both directions. Air time counts four unloaded tires in a gust above 1 m/s."};
        if(source.spec.road.track.windy()&&builder::Goals(source.spec.road.track).balls)
            note[16]="Forces on the car. Impulse adds both directions. Travel measures the farthest ball along the lane.";
        auto& focus=r.focus;
        auto& group=telemetry::scales[focus.group];
        auto message=focus.difference<=1.e-6?std::string("No change in ")+group.title+" for these inputs.":
            fmt("Largest change at %.3f s    /    %s    /    %s",focus.tick*spec::tick,group.title,group.labels[focus.channel]);
        if(kind(tab)==11&&r.a.squeezePeak)message=fmt("Compare opens at %.3f s, when the original target is most compressed.",r.a.squeezePeak*spec::tick);
        if(job!=nullptr&&job->firstKnock()&&(kind(tab)==9||kind(tab)==16))message=fmt("Compare opens at the first %s at %.3f s. Open Graphs to follow the cars.",job->drumFirst()?"drum hit":"pin fall",job->firstKnock()*spec::tick);
        if(v::timing(f)){
            note[4]=source.timingFrom?
                "Distance from cursor. First brake ≥10% above 3 m/s until 1 km/h. Application time uses the replay clock.":
                "Distance from start. First brake ≥10% above 3 m/s until 1 km/h. Application time uses the replay clock.";
            note[14]="First kick in the shifted interval. Steering above 6% at contact reads 0 ms. Saves and gates cover the full lane.";
            if(r.firstChanged>=0)message=fmt("First change at %.3f s    /    %d edited inputs    /    Replay opens at %.3f s",
                r.firstChanged*spec::tick,r.movedSamples,r.focus.tick*spec::tick);
        }
        text(note[kind(tab)],x,y+687,15,dim,Medium,0,0,1,w);
        text(message,x,y+710,15,focus.difference<=1.e-6?gold:ice,Medium,0,0,1,w);
    }else{
        if(v::timing(f))shiftedInputs(*this,sample?*sample:p.game.run,x,y+239,w);
        else inputs(commands,x,y+239,w,source.ticks);
        if(busy){
            double t=sat(job->progress.fraction());
            text(job->progress.cancel.load()?"Stopping…":"Replaying both cars",x,y+550,23,white,Bold);
            text(fmt("%.0f%%",100.*t),R,y+550,22,ice,Digits,1);
            rect(x,y+584,w,5,white,.1,2.5);
            if(t>.001)rect(x,y+584,w*t,5,ice,1.,2.5);
        }else if(v::timing(f)){
            auto mark=source.timingFrom?fmt("From the cursor at %.3f s",source.timingFrom*spec::tick):std::string{"Whole drive"};
            text(mark,x,y+542,23.5,white,Bold,0,-.35);
            if(source.event>0&&source.event<source.lastChange(f)){
                chip(p,Key::Space,pad?"X":"SPACE",source.timingFrom?"Use whole drive":"From cursor",x+w-237,y+514,237);
            }
            text(source.timingFrom?"The cars share every input before the cursor. Only later commands can move.":
                 "For a single correction, position the replay cursor just before it and select From cursor.",
                 x,y+596,17.8,muted,Medium,0,0,1,w);
            text("The recording stays the same length. At either edge, the nearest value is held.",
                 x,y+628,17.8,muted,Medium,0,0,1,w);
            text(pad?"LT    RT    Adjust by 2 ms":"Comma    Period    Adjust by 2 ms",x,y+671,16.9,ice,Bold);
            if(!error.empty())text(error,x,y+700,16.3,gold,Medium,0,0,1,w);
        }else{
            text("Run the same inputs again",x,y+550,24,white,Bold,0,-.36);
            text(tireTest?tireTest->note:driveRow>=0?"From rest with assists on, clear weather and fixed accelerator input.":weatherRow>=0?"One second of coasting, then full braking with ABS.":sample?"The test repeats the guide driver’s inputs with one change.":"The test repeats your steering, pedals and shifts with one change.",x,y+592,19,muted,Medium,0,0,1,w);
            text("Your drive, settings and challenge records stay as they were.",x,y+623,19,muted,Medium,0,0,1,w);
            if(f==v::Puncture&&(source.ticks-source.event)*spec::tick<(request.value>4?5.:2.))
                text("For a longer test, move the replay cursor earlier before opening What if?",x,y+665,17,gold,Medium,0,0,1,w);
            else if(!source.fresh)text("Start from a fresh car to unlock the grayed settings.",x,y+665,17,gold,Medium,0,0,1,w);
            if(!error.empty())text(error,x,y+696,17,gold,Medium,0,0,1,w);
        }
    }
    double a=y+730,left=(w-14.)*.44;
    chip(p,Key::Back,pad?"B":"ESC",busy?"Cancel":(weatherRow>=0||driveRow>=0)?"Back to setup":sample?"Driver guide":"Original replay",x,a,left);
    if(!busy)chip(p,Key::Accept,pad?"A":"RETURN",known?"Compare in replay":"Run test",x+left+14,a,w-left-14,true);
    rect(L,y+814,R-L,1,white,.14);
    text("↑  ↓    Setting",L,y+850,16,muted,Medium);
    text("←  →    Adjust",L+165,y+850,16,muted,Medium);
    text(pad?"Y    Suggested value":"R    Suggested value",L+330,y+850,16,muted,Medium);
    if(known)text(pad?"LB   RB    Measurements":"TAB    Measurements",L+554,y+850,16,muted,Medium);
    text(d.switchable()?"The test holds this switch for the whole drive.":"One change per test.",R,y+850,16,dim,Medium,1);
}
} // namespace pg::art
