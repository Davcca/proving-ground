#include "trials.hpp"
#include "weather.hpp"
#include "telemetry.hpp"
#include "draw.hpp"
#include "course.hpp"
namespace pg::art::trials {
using namespace ui;
namespace {
using series::Task;
using E=series::Event;
using R=series::Rule;
using U=series::Unit;
constexpr RGB ink=0x0b1014,dim=0x9caab1,amber=0xffb767,bronze=0xeb9f6b,silver=0xd4e1ec,gold=0xffcf54;
constexpr RGB awards[]={muted,bronze,silver,gold};
constexpr const char* metric[]={"Elapsed time","Position error","Slowest speed","Flight distance","Peak tire load","Speed error","Sliding time"};
int selected(const Pilot& p){return (p.book-1)*series::perPage+p.event;}
void tag(string title,double x,double y,RGB col=dim,double align=0){
    text(title,x,y,13,col,Bold,align,1.34);
}
void medal(double x,double y,int index,bool earned=true,double size=9.){
    RGB tint=earned?awards[index]:dim;
    double a=earned?1.:.34;
    polygon({{x-.86*size,y+.38*size},{x,y+size*.23},{x-.19*size,y+size*1.72},{x-.54*size,y+size*1.32},{x-1.11*size,y+size*1.48}},tint,a*.72);
    polygon({{x+.86*size,y+.38*size},{x,y+size*.23},{x+.19*size,y+size*1.72},{x+.54*size,y+size*1.32},{x+1.11*size,y+size*1.48}},tint,a*.72);
    circle(x,y,size,ink);circle(x,y,size,tint,a);circle(x,y,size*.67,ink,.33);circle(x,y,size*.54,tint,a);
}
std::string span(double m){return m>=1000?fmt("%.2f km",m*.001):fmt("%.0f m",m);}
RGB ground(Surface s){
    constexpr RGB palette[]={0x6a8290,0x597c9f,0x7d8f99,0xbca773,0x869caf,0xa2835d,0x6e844e,
        0x7c7774,0x94dafe,0xd4e4eb,0x7f5235,0x387fa6,0xb3a38f};
    return palette[int(s)];
}
// The menu uses the Cocoa canvas. Bake each of the two straight lanes
// once, independently of the size and aspect ratio of the score card.
NSBitmapImageRep* waterSheet(E event){
    static NSBitmapImageRep* tiles[2]{};
    auto index=event==E::Wake?1:0;
    if(tiles[index])return tiles[index];
    auto& t=series::task(event);
    constexpr int width=1280,height=96;
    auto image=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:width pixelsHigh:height bitsPerSample:8
        samplesPerPixel:4 hasAlpha:YES isPlanar:NO colorSpaceName:NSCalibratedRGBColorSpace bytesPerRow:4*width bitsPerPixel:32];
    auto* out=image.bitmapData;
    if(!out)return nil;
    for(int j=0;j<height;j++)for(int i=0;i<width;i++){
        V q{mix(t.spawn.p.x,t.route.back().at.x,(i+.5)/width),t.spawn.p.y+t.corridor*(1.-2.*(j+.5)/height)};
        double amount=.84*sat((weather::depth(q)-.85)/6.15);
        *out++=uint8_t(mix(32.,145.,amount));*out++=uint8_t(mix(54.,225.,amount));
        *out++=uint8_t(mix(69.,255.,amount));*out++=255;
    }
    tiles[index]=image;
    return image;
}
void diagram(int id,double x,double y,double w,double h,Weather sky){
    const auto& t=series::task(id);
    E event=E(id);
    rect(x,y,w,h,0x18272e,.98,9);
    for(double i=x+32;i<x+w-12;i+=32)rect(i,y+10,1,h-20,white,.04);
    for(double i=y+31;i<y+h-12;i+=32)rect(x+10,i,w-20,1,white,.04);
    double lo=t.spawn.p.y,hi=lo,l=t.spawn.p.x,r=l;
    for(const auto& g:t.route){
        lo=min(lo,g.at.y);hi=max(hi,g.at.y);l=min(l,g.at.x);r=max(r,g.at.x);
    }
    const bool prof=(hi-lo<.1&&(
          event==E::Rock||event==E::Axle||event==E::Ruts||event==E::Crests||event==E::Tempo||
          t.rule==R::Landing||t.rule==R::Jump||t.rule==R::Leap||course::compact(t.area)));
    tag(prof?"WHEEL PATHS":event==E::Breakwater||event==E::Wake?"WATER DEPTH":event==E::Park?"REVERSE APPROACH":"ROUTE",x+22,y+24,ice);
    string meta=event==E::Slide?"Winter strip":event==E::Park?"Loading bay":span(t.distance());
    if(event==E::Rally||event==E::Tour)meta+="    /    3 laps";
    if(t.speed>0)meta+=fmt("    /    %.0f km/h start",3.6*t.speed);
    if(event==E::Upstream)meta+="    /    2 laps";
    if(t.rule!=R::Drift&&t.rule!=R::Links)meta+="    /    "+stamp(t.limit)+" limit";
    else meta+="    /    30 s";
    text(meta,x+w-21,y+24,16,white,Medium,1,0,1,w-219);
    double x0=x+42,x1=x+w-42,y0=y+53,y1=y+h-37;
    if(t.rule==R::Water||event==E::Breakwater){
        auto sheet=waterSheet(event);
        [sheet drawInRect:NSMakeRect(x0,y0,x1-x0,y1-y0) fromRect:NSZeroRect operation:NSCompositingOperationSourceOver
                  fraction:1. respectFlipped:YES hints:nil];
        for(int j=0;j<int(t.route.size());j++){
            double u=x0+(x1-x0)*(t.route[j].at.x-l)/(r-l);
            rect(u-1,y0,2,y1-y0,white,.49);
        }
        double center=.5*(y0+y1);
        for(int i=0;i<23;i++)rect(x0+(x1-x0)*i/23.,center-1,(x1-x0)*.021,2,white,.56);
        circle(x0,center,9.,accent);circle(x0,center,4.,white);
        text("Shallow",x0,y1+18,13,muted,Medium);
        for(int i=0;i<12;i++)rect(x0+68+i*8,y1+14,8,7,0x91e1ff,.12+i*.07);
        text("7 mm",x0+174,y1+18,13,white,Medium);
        text(t.rule==R::Water?"Finish":"Stop box",x1,y1+18,13,white,Medium,1);
        return;
    }
    if(prof){
        std::vector<V> paths[2];
        double high=-100.,low=100.;
        for(int i=0;i<=540;i++){
            double u=double(i)/540,at=mix(l,r,u);
            for(int j:{0,1}){
                double z=site().height(at,lo+(j?1.:-1.)*spec::half);
                low=min(low,z);high=max(high,z);
                paths[j].push_back({mix(x0,x1,u),z});
            }
        }
        for(int j:{0,1}){
            for(auto& q:paths[j])q.y=y1-(y1-y0)*(q.y-low)/max(.001,high-low);
            stroke(paths[j],j?ice:amber,j?2.3:4.);
        }
        tag(fmt("%.2f M  RISE / FALL",high-low),x+23,y+h-17,dim);
        text("Left",x+w-108,y+h-17,14,ice,Bold,1);
        text("Right",x+w-26,y+h-17,14,amber,Bold,1);
        return;
    }
    double dx=(x1-x0)/max(1.,r-l),dy=(y1-y0)/max(1.,hi-lo);
    if(hi-lo>28.||event==E::Park)dx=dy=min(dx,dy);
    dy=min(dy,7.);
    if(event==E::Needle||(event==E::Elk||event==E::SnowElk)||(event==E::Weave||event==E::ReverseSlalom))dy=min(dy+2.,(y1-y0)/max(6.,hi-lo+3.));
    if((event==E::Elk||event==E::SnowElk)||event==E::Freight||event==E::Gravel)dy=(y1-y0)/max(1.,hi-lo+8.);
    auto at=[&](V p){return V{(x0+x1)*.5+(p.x-(r+l)*.5)*dx,(y0+y1)*.5-(p.y-(lo+hi)*.5)*dy};};
    auto start=at(t.spawn.p);
    std::vector<V> pts={start};
    if(event==E::Park){
        for(int i=0;i<=14;i++){
            double u=i/14.*pi*.5;
            pts.push_back(at({1710.+6.*sin(u),296.+6.*cos(u)}));
        }
    }
    for(auto& g:t.route)pts.push_back(at(g.at));
    if(event==E::Tour||event==E::Rally)pts.resize(1+(pts.size()-1)/3);
    if(event==E::Upstream)pts.resize(1+(pts.size()-1)/2);
    const V stop=pts.back();
    if(hi-lo<.6){
        for(int k=0;k<200;++k){
            double s=k/200.,at=mix(l,r,s);
            for(int side:{-1,1}){
                double center=t.spawn.p.y+side*spec::half;
                RGB color=ground(weather::apply(sky,site().surface(at,center),{at,center}).type);
                rect(mix(x0,x1,s),start.y+(side==1?-22:0),(x1-x0)/200.+.7,22,color,.75);
            }
        }
    }else{
        stroke(pts,0x344953,15.);stroke(pts,0x6c8894,12.,.47);
    }
    stroke(pts,ice,3.);
    if((event==E::Weave||event==E::ReverseSlalom)){
        for(int i=1;i<=12;++i){auto q=pts[i];circle(q.x,start.y,4.7,accent);}
    }else if(event==E::Needle||(event==E::Elk||event==E::SnowElk)||event==E::Freight||event==E::Gravel){
        for(int i=0;i<int(t.route.size())-1;++i){
            auto& g=t.route[i];double width=(g.radius+.76)*dy;
            for(int s:{-1,1})circle(pts[i+1].x,pts[i+1].y+s*width,4.,accent);
        }
    }else if(pts.size()<36&&event!=E::Park){
        for(auto q:pts)circle(q.x,q.y,3.8,ice);
    }
    if(t.rule==R::Impact){
        if(event==E::Crush)rect(stop.x-6,stop.y-36,15,72,amber,1,2);
        else circle(stop.x,stop.y-.45*dy,9,amber);
    }else if(event==E::Park){
        border(stop.x-dx*1.9,stop.y-dy*3,dx*3.8,dy*6,ice,1,2,2);
    }else if(t.rule==R::Stop||t.rule==R::Pedal){
        rect(stop.x-3,stop.y-29,6,58,white);
    }
    if(gap(start,stop)>14){circle(stop.x,stop.y,8,ink);circle(stop.x,stop.y,5.,white);}
    circle(start.x,start.y,10,ink);circle(start.x,start.y,7.,accent);circle(start.x,start.y,3.3,white);
    if(pts.size()>1){
        const int every=max(1,int(pts.size()/5));
        for(size_t i=1;i<pts.size();i+=every){
            V q=pts[i],a=pts[i-1];
            if(gap(a,q)<26.)continue;
            V d=unit(q-a),m=(a+q)*.5;
            polygon({m+d*8.,m-d*6.+left(d)*5.,m-d*6.-left(d)*5.},white);
        }
    }
}
} // namespace
void calendar(Pilot& p,double x,double y,double tw,double h,double mx,double w){
    const auto& cal=p.game.calendar;
    for(int i=0;i<days::count;i++){
        double top=y+i*(h+11)/days::count,rh=(h+11)/days::count-11.;
        bool active=i==p.dayRow;
        const auto& e=cal.entries[i];
        double cy=top+rh*.5;
        rect(x,top,tw,rh,active?accent:white,active?1.:.064,8);
        text(fmt("%02d",i+1),x+28,cy,17,active?white:dim,Digits,.5);
        bool compact=rh<53;
        text(days::plan(i).title,x+62,cy-(compact?9:13),compact?18:22,white,Bold,0,-.55,1,tw-126.);
        string sub=e.saved()?fmt("Resume at test %d",e.session.done+1):
                   e.best.done?fmt("Best   %d / 15   ·   ",e.best.medals(i))+stamp(e.best.elapsed()):"Five tests";
        text(sub,x+62,cy+(compact?10:15),compact?14:16,active?white:muted,Medium,0,0,1,tw-147.);
        if(int award=e.best.rank(i))medal(x+tw-58,cy-3,award,true,11);
        stroke({{x+tw-26,cy-6},{x+tw-20,cy},{x+tw-26,cy+6}},white,2,active?1.:.53);
        p.hit(x,top,tw,rh,Click::Row,i);
    }
    const int id=p.dayRow;
    const auto& day=days::plan(id);
    const auto& e=cal.entries[id];auto& r=e.session;
    text(day.title,mx,y+13,31,white,Bold,0,-.8,1,w*.46);
    std::string conditions=day.conditions;
    if(e.saved()&&day.test[0]==E::Breakwater){
        double worn=7.1;
        for(auto& wheel:e.start->state.wheels)worn=min(worn,telemetry::ContactWater(wheel).tread);
        auto& current=e.start->spec.road;
        conditions=fmt("%s   /   %.0f °C   /   %.2f mm tread",weather::name(current.weather),current.air,worn);
    }
    text(conditions,mx+w,y+15,17,ice,Medium,1,0,1,w*.54);
    auto brief=e.saved()&&day.test[0]==E::Breakwater&&r.service>=0?
        "Service complete. Use the same tires for the remaining tests.":day.brief;
    text(brief,mx,y+56,18,white,Medium,0,-.14,1,w);
    double sy=y+106,step=(h-337.)/days::stages;
    tag("TEST",mx+12,sy);
    tag("GOLD",mx+w*.646,sy,gold,1);
    tag("BEST DAY",mx+w*.814,sy,dim,1);
    tag("THIS DAY",mx+w-15,sy,ice,1);
    for(int i=0;i<days::stages;i++){
        double v=sy+22+i*step;
        bool active=r.done==i;
        const auto& t=day.task(i);
        rect(mx,v,w,step-4,active?ice:white,active?.116:.05,6);
        if(active)rect(mx,v+2,3,step-8,ice,1,2);
        double b=v+(step-4)*.5;
        text(fmt("%02d",i+1),mx+14,b,15,active?ice:dim,Digits);
        text(t.title,mx+50,b,18,white,active?Bold:Medium,0,-.3,1,w*.49-48);
        text(t.format(t.medals[2]),mx+w*.646,b,16,gold,Digits,1,-.3,1,w*.144);
        auto score=[&](const days::Sheet& s,double col,bool playing){
            bool set=i<s.done;
            int a=set?t.award(s.result[i].value):0;
            text(set?t.format(s.result[i].value):playing&&active?"Next":"—",mx+w*col,b,16,
                set?awards[a]:playing&&active?ice:dim,Digits,1,-.3,1,w*.145);
        };
        score(e.best,.814,false);score(r,1-15./w,true);
    }
    double v=y+h-177.;
    string a,b;
    if(e.saved()){
        a=fmt("%.1f%% charge    /    %.2f%% damage    /    %d medals    /    %s",e.start->state.ev.soc*100.,e.start->damage()*100.,r.medals(id),stamp(r.elapsed()).c_str());
        b=r.service<0?"One service left. Repairs and fresh tires keep your current charge.":fmt("Serviced before test %d. No more repairs this day.",r.service+1);
    }else{
        a="Use one service between tests for repairs, fresh tires and brakes.";
        b="Most medals wins. Ties favor no service, then the quicker drive.";
    }
    if(id==2&&!e.saved())a="One service available. Try 30% throttle on snow, then full past 22 km/h.";
    if(id==3&&!e.saved())a="One service available. Try 12–15 km/h over the deep hollows.";
    if(e.changed)b="Changes in memory only. Check space in your save folder.";
    else if(e.recovered)b="Recovered an earlier checkpoint from the backup.";
    text(a,mx,v,18,white,Medium,0,-.16,1,w);
    text(b,mx,v+31,16,e.changed||e.recovered?amber:muted,Medium,0,0,1,w);
    text("Bronze   5 medals         Silver   10         Gold   15",mx,v+67,16,ice,Bold,0,0,1,w*.68);
    if(e.best.done)text(e.best.service<0?"Best without service":"Best with service",mx+w,v+67,16,muted,Medium,1,0,1,w*.32);
}
void condition(const Pilot& p,double y){
    const auto& g=p.game;
    const auto& d=g.day;
    const auto& result=g.progress.result;
    const auto& a=g.car.state;const auto& b=d.start->state;
    const auto sheet=result.valid?d.score(result.value,result.seconds):d.prior;
    const bool success=result.valid&&d.last();
    const double w=clamp(p.width*.356,495.,601.),x=p.width-w-62.;
    rect(x,y-20,w,611,ink,.90,13);
    tag("TEST DAY",x+25,y+11,ice);
    text(fmt("%d / 5",sheet.done),x+w-25,y+11,17,muted,Digits,1);
    text(d.schedule().title,x+25,y+52,30,white,Bold,0,-.8,1,w-212.);
    text(stamp(sheet.elapsed()),x+w-25,y+52,21,white,Digits,1,-.35);
    for(int i=0;i<days::stages;i++){
        double u=x+25+i*(w-42.)/days::stages;
        int tier=i<sheet.done?d.schedule().task(i).award(sheet.result[i].value):0;
        rect(u,y+89,(w-42.)/days::stages-8.,6,awards[tier],i<sheet.done?1.:.2,3);
    }
    tag("CAR CONDITION",x+25,y+127);
    tag("START",x+w-164,y+127,dim,1);
    tag("FINISH",x+w-25,y+127,dim,1);
    auto reading=[&](int i,string name,const char* pattern,double before,double after,bool warn=false){
        double cy=y+163+i*32;
        text(name,x+25,cy,17,white,Medium);
        text(fmt(pattern,before),x+w-164,cy,16,muted,Digits,1,-.4);
        text(fmt(pattern,after),x+w-25,cy,16,warn?amber:white,Digits,1,-.4);
    };
    auto peak=[](const State& s,auto stat){
        double best=-1.e6;
        for(auto& c:s.wheels)best=max(best,stat(c));
        return best;
    };
    auto tire=[](const Corner& c){return c.tire.carcass;};
    auto disc=[](const Corner& c){return c.brake.rotor;};
    auto wear=[](const Corner& c){return c.tire.totalWear*1.e6;};
    reading(0,"Charge","%.2f%%",b.ev.soc*100.,a.ev.soc*100.,a.ev.soc<.1);
    reading(1,"Battery","%.1f °C",b.ev.pack,a.ev.pack);
    reading(2,"Warmest tire","%.1f °C",peak(b,tire),peak(a,tire));
    reading(3,"Hottest disc","%.1f °C",peak(b,disc),peak(a,disc),peak(a,disc)>400.);
    if(d.schedule().test[0]==E::Breakwater){
        auto remaining=[](const Corner& c){return -telemetry::ContactWater(c).tread;};
        double finish=-peak(a,remaining);
        reading(4,"Tread left","%.2f mm",-peak(b,remaining),finish,finish<2.);
    }else reading(4,"Most tread lost","%.2f µm",peak(b,wear),peak(a,wear));
    reading(5,"Damage","%.2f%%",100.*d.initialDamage(),100.*g.car.damage(),g.car.damage()>.05);
    rect(x+25,y+351,w-50,1,white,.16);
    bool need=result.valid&&!success&&days::Day::needsService(g.car);
    bool use=p.dayAction(p.cursor)==Pilot::Choice::Service;
    RGB tint=success?awards[sheet.rank(d.id)]:need||!result.valid?amber:ice;
    string heading=success?(sheet.rank(d.id)?fmt("%s   /   Day complete",series::rank(sheet.rank(d.id))):"Day complete"):
        !result.valid?"Test unfinished":need?"Car disabled":"Next test";
    string title=success?fmt("%d / 15 medals",sheet.medals(d.id)):
        d.schedule().task(clamp(sheet.done,0,days::stages-1)).title;
    string detail=success?(result.newBest?"New personal best":"Day finished"):
        !result.valid?"Retry to restore the car to the start of this test.":
        need?(d.canService()?"Use your service or retry this test.":"Retry this test to finish with a drivable car."):
        d.schedule().task(sheet.done).goal;
    string hint=success?(sheet.service<0?"Completed without service":fmt("Serviced before test %d",sheet.service+1)):
        d.prior.service>=0?fmt("Service used before test %d",d.prior.service+1):
        d.last()?"Last test   /   Service unused":use?"Service selected   /   Keeps charge and motor heat":"One service available   /   Repairs, tires and brakes";
    if(d.schedule().test[0]==E::Breakwater&&d.canService()&&result.valid&&!need)
        hint=use?"Service selected   /   7.1 mm tires, same charge":"Service available   /   Fit 7.1 mm tires";
    text(heading,x+25,y+386,16,tint,Bold);
    text(title,x+25,y+425,26,white,Bold,0,-.47,1,w-50.);
    text(detail,x+25,y+462,17,muted,Medium,0,-.1,1,w-50.);
    rect(x+25,y+495,w-50,1,white,.16);
    text(hint,x+25,y+527,16,use?ice:white,Medium,0,0,1,w-50.);
    string foot=success?"Ties favor no service, then the quicker drive.":
        !result.valid?"The attempt does not count toward your total.":
        use?"Your next start is saved with a fresh car.":"Advance to save the next start. Retry to improve.";
    if(!d.stored)foot="Playing in memory. Check space in your save folder.";
    text(foot,x+25,y+559,15,d.stored?dim:amber,Medium,0,0,1,w-50.);
}
void rows(Pilot& p,double x,double y,double w,double h){
    int base=(p.book-1)*series::perPage;
    for(int i=0;i<series::perPage;++i){
        double top=y+i*(h+11)/series::perPage,rh=(h+11)/series::perPage-11;
        int id=base+i;
        const Task& t=series::task(id);
        const auto& pb=p.game.journal.entries[id];
        bool active=i==p.event;
        double cy=top+rh*.5;
        rect(x,top,w,rh,active?accent:white,active?1.:.064,8);
        text(fmt("%02d",id+1),x+28,cy,17,active?white:dim,Digits,.5);
        text(t.title,x+63,cy-14,22,white,Bold,0,-.55,1,w-104);
        string sub=pb.finishes?"Best   "+t.format(pb.value):metric[int(t.unit)];
        text(sub,x+63,cy+16,16,active?white:muted,Medium,0,0,1,w-175);
        if(pb.finishes){
            for(int j=1;j<=3;j++)medal(x+w-97+j*19,cy+14,j,j<=pb.award(id),7);
        }
        stroke({{x+w-26,cy-6},{x+w-20,cy},{x+w-26,cy+6}},white,2,active?1.:.53);
        p.hit(x,top,w,rh,Click::Row,i);
    }
}
void card(Pilot& p,double x,double y,double w,double h){
    int id=selected(p);
    auto& t=series::task(id);
    const auto& pb=p.game.journal.entries[id];
    text(t.title,x,y+14,30,white,Bold,0,-.8,1,w-228);
    auto prepared=t.prepare(p.game.setup);
    auto sky=prepared.road.weather;
    string road=sky==Weather::Clear?start(t.area).label:weather::name(sky);
    if(t.worn>=0)road+=fmt("    /    %.1f mm",prepared.load.tenths()*.1);
    text(road,x+w,y+15,17,sky==Weather::Clear?muted:ice,Medium,1,0,1,215);
    text(t.goal,x,y+56,21,white,Medium,0,-.23,1,w);
    text(t.guide,x,y+86,17,muted,Medium,0,0,1,w);
    diagram(id,x,y+115,w,h-115-139,sky);
    string label=string(metric[int(t.unit)])+(t.higher()?"    /    Higher wins":"    /    Lower wins");
    if(t.rule==R::Water)label="Time with penalties    /    Lower wins";
    if(t.rule==R::Links)label="Paired slide time    /    Higher wins";
    text(label,x,y+h-111,16,white,Medium);
    if(pb.finishes)text(fmt("%u finish%s",pb.finishes,pb.finishes==1?"":"es"),x+w,y+h-111,15,dim,Medium,1);
    else text("First attempt",x+w,y+h-111,15,dim,Medium,1);
    for(int j=0;j<3;j++){
        double u=x+(w+12)/3*j,sw=(w+12)/3.-12,sy=y+h-80;
        RGB color=awards[j+1];
        bool got=pb.award(id)>j;
        rect(u,sy,sw,80,color,got?.16:.053,7);
        if(got)border(u+.5,sy+.5,sw-1,79,color,.64,7);
        medal(u+sw-27,sy+23,j+1,true,9.5);
        text(series::rank(j+1),u+16,sy+23,15,color,Bold);
        text(t.format(t.medals[j]),u+16,sy+55,22,white,Digits,0,-.72,1,sw-32);
    }
}
// The forward lane is compressed longitudinally. Draw in fixed world
// coordinates so the exact shapes under each wheel scroll past smoothly.
// The two dotted lines extrapolate the velocity measured at each hub.
bool waterLine(const Game& g,V center){
    const auto& t=g.attempt.goal();
    if(t.rule!=R::Water&&E(g.attempt.selected)!=E::Breakwater)return false;
    auto& c=g.shown();
    if(c.spec.road.weather!=Weather::Downpour)return false;
    const auto p=c.frame().p;
    const double x=center.x-110,y=center.y-111,left=x+12,top=y+36,
        width=154.,height=169.,span=2*t.corridor,scale=height/65.,last=t.route.back().at.x;
    const double lane=t.spawn.p.y;
    auto col=[&](double world){return left+width*(.5-(world-lane)/span);};
    auto row=[&](double world){return top+(p.x+58.-world)*scale;};
    rect(x,y,220,222,ink,.86,10);
    text("Water ahead",left,y+18,15,white,Bold);
    for(int i=0;i<8;i++)rect(x+121+i*5,y+15,5,7,0x91e1ff,.15+i*.104);
    text("7 mm",x+207,y+18,13,white,Digits,1);
    rect(left,top,width,height,0x203645);
    if(stream)stream->filmMap({left,top},{width,height},{p.x,lane},t.corridor,last);
    for(int k=0;k<=50;k+=25){
        double r=row(p.x+k);
        rect(left,r-.5,width,1,white,.28);
        text(fmt("%d m",k),x+209,r,12,k?muted:white,Digits,1);
    }
    for(auto& gate:t.route)if(gate.at.x-p.x<=58&&gate.at.x-p.x>=-7){
        bool end=gate.at.x==last;
        rect(left,row(gate.at.x)-1,width,end?3:2,end?accent:white,end?.98:.61);
    }
    for(int i=0;i<4;i++){
        V q=c.hub(i),delta=c.hubVelocity(i);
        if(c.state.wheels[i].detached)continue;
        if(front(i)&&delta.x>2.)for(int j=1;j<=16;++j){
            V dot=q+delta*(.078125*j);
            if(dot.x>min(last,p.x+58.)||abs(dot.y-lane)>t.corridor)break;
            circle(col(dot.y),row(dot.x),1.6,ink,.58);
            circle(col(dot.y),row(dot.x),1.1,white,.94);
        }
        double u=clamp(col(q.y),left+2,left+width-2);
        double v=row(q.x);
        rect(u-3.1,v-3.9,6.2,7.8,ink,1.,1.);
        rect(u-2.,v-3.,4.,6.,telemetry::ContactWater(c.state.wheels[i]).loss>20.?amber:white,1.,1.);
    }
    circle(clamp(col(p.y),left,left+width),row(p.x)-4.,3.2,accent);
    return true;
}
void radar(const Game& g,V center,double radius,double scale){
    const auto& run=g.attempt;
    auto& t=run.goal();
    const auto& c=g.shown();const auto pos=c.frame().p;
    const auto rotation=rz(angle(c.state.body.r.a)-pi*.5);
    auto at=[&](V p){
        auto d=p-pos;
        return rotation*V{d.x,-d.y}*scale+V{0,32};
    };
    if(t.rule==R::Reverse){
        V q=center+at(run.target().at);
        border(q.x-5,q.y-5,10,10,ice,1,1,2.4);
        return;
    }
    V prev=at(run.next?t.route[run.next-1].at:t.spawn.p);
    double far=0;
    for(int i=run.next;i<int(t.route.size());i++){
        auto q=at(t.route[i].at);
        V d=unit(q-prev);
        double along=dot(prev,d);
        double span=sq(radius-5)-norm2(prev-d*along);
        if(span>0){
            double enter=max(0.,-along-sqrt(span)),leave=min(gap(prev,q),-along+sqrt(span));
            if(leave>enter){
                V a=center+prev+d*enter,b=center+prev+d*leave;
                stroke({a,b},ink,5,.82);stroke({a,b},ice,2.7,.98);
            }
        }
        far+=gap(q,prev);prev=q;
        if(far>3.5*radius)break;
    }
    auto dot=center+cap(at(run.target().at),radius-8);
    circle(dot.x,dot.y,7,ink);circle(dot.x,dot.y,5.5,ice);circle(dot.x,dot.y,2.4,ink);
}
void goldReadout(Pilot& p){
    using pg::gold::Pedal;
    if(!p.showsLine()||p.config.goldGuide!=2||p.diagnostics||p.carActions||p.monitor||p.tires.showing(p))return;
    auto& g=p.game;
    auto f=p.racingLine.sample(g);
    if(!f.valid)return;
    const auto& goal=f.here;
    auto foot=goal.foot();
    bool reverse=goal.gear<0;
    bool off=f.gap>6.;
    bool change=g.gear!=goal.gear;
    bool slow=foot==Pedal::Brake||foot==Pedal::Park;
    auto tint=off?amber:change?white:slow?accent:foot==Pedal::Power?ice:white;
    // The line reports what the example did, at this point on the
    // road. It is advisory even when the driver uses a different setup.
    string action=off?fmt("%.0f m off line",f.gap):
           change?reverse?"Select reverse":"Select drive":
           foot==Pedal::Brake?fmt("Brake  %.0f%%",100.*goal.brake):
           foot==Pedal::Park?"Parking brake":
           foot==Pedal::Power?fmt("%s  %.0f%%",reverse?"Reverse":"Throttle",100.*goal.power):"Lift";
    double actual=abs(g.car.speed()),display=3.6*goal.speed;
    double gap=3.6*actual-display;
    double w=min(563.,p.width-658.),x=(p.width-w)*.5,y=p.height-119;
    rect(x,y,w,85,ink,.87,10);
    text("GOLD LINE",x+22,y+25,13,amber,Bold,0,1.4);
    text(fmt("%.0f km/h",display),x+21,y+55,22,white,Digits);
    rect(x+148,y+15,1.,54,white,.18);
    text(action,x+169,y+27,21,tint,Bold,0,-.4,1,w-360.);
    auto& u=g.car.state.inputs;
    bool park=foot==Pedal::Park;
    double level=park?goal.park:slow?goal.brake:goal.power;
    double mine=park?u.park:slow?u.brake:u.power;
    double len=w-364.;
    rect(x+170,y+54,len,9,white,.21,4);
    if(!off&&!change){
        if(level>.006)rect(x+170,y+54,len*level,9,tint,.95,min(4.,.5*len*level));
        double tip=x+170+len*mine;
        rect(tip-3,y+49,6,19,ink,.9,2.);
        rect(tip-1.6,y+50,3.2,17,white,1.,1.);
    }
    text(fmt("%+.0f km/h",abs(gap)<.5?0.:gap),x+w-21,y+26,16,gap>5?amber:white,Digits,1);
    bool next=f.toChange>=0.&&f.toChange<max(25.,4.*actual)&&!off&&!change;
    string word=f.shift?(reverse?"Drive":"Reverse"):f.next==Pedal::Brake?"Brake":f.next==Pedal::Coast?"Lift":"Park brake";
    text(next?word+(f.toChange<1.5?" now":fmt(" in %.0f m",f.toChange)):off?"Find the line":change?"Stop to shift":"Speed gap",x+w-21,y+55,
         16,next?(f.next==Pedal::Brake||f.next==Pedal::Park?accent:white):muted,Medium,1,0,1,156.);
}
void readout(Pilot& p){
    auto& g=p.game;
    const auto& r=g.attempt;const auto& t=r.goal();
    auto& prog=g.progress;
    auto& c=g.car;auto& a=c.state;
    const double W=p.width,H=p.height,time=prog.ticks*spec::tick;
    const auto& f=prog.field;
    const V car=series::Attempt::center(c);
    auto target=r.target();
    int n=int(t.route.size());
    const bool split=r.next&&size_t(r.next)<=r.splits.size()&&t.unit==U::Time&&time-r.lastGate<3.6;
    text(fmt("%02d    /    %s",r.selected+1,t.title),41,40,17,white,Bold,0,-.1,1,split?204:339);
    text(stamp(t.rule==R::Water?r.score:time),41,76,36,t.rule==R::Water&&r.on?amber:white,Digits,0,-.8);
    if(g.onDay()){
        text(fmt("%s   ·   %d/5",g.day.schedule().title,g.day.stage()+1),207,68,16,ice,Bold,0,-.12,1,187);
        const int n=g.day.prior.medals(g.day.id);
        text(fmt("%d %s   /   %.1f%%",n,n==1?"medal":"medals",a.ev.soc*100),207,89,14,white,Medium,0,0,1,187);
    }
    else if(g.chasing())text(g.ghostOn?"Gold ghost":t.unit==U::Time?"Gold splits":"Gold ghost off",220,76,16,amber,Bold,0,0,1,191);
    else if(r.before.finishes)text("PB   "+t.format(r.before.value),220,76,16,ice,Digits,0,0,1,191);
    if(split){
        text(fmt(t.rule==R::Water?"Raw %+.2f s":"%+.2f s",r.splitDelta),259,40,16,r.splitDelta<=0.?ice:amber,Digits,0,0,1,129);
    }
    if(!prog.running){
        rect(.5*W-204,31,408,57,ink,.83,8);
        string action=p.padHints()?"RT to start":"Accelerate to start";
        if(t.speed)action+=fmt("    /    %.0f km/h",3.6*t.speed);
        text(action,W*.5,60,21,white,Bold,.5);
        if(!p.diagnostics&&!p.monitor){
            double w=min(W-655.,880.);
            rect(.5*(W-w),H-121,w,87,ink,.87,10);
            text(t.goal,W*.5,H-94,19,white,Bold,.5,0,1,w-34);
            auto advice=g.onDay()&&g.day.schedule().test[g.day.stage()]==E::Snow?"Open to about 30% throttle. Add power past 22 km/h.":t.guide;
            text(advice,W*.5,H-62,16,muted,Medium,.5,0,1,w-34);
        }
        return;
    }
    string line,info;
    RGB tint=white;
    int passed=min(n,r.next+1);
    const int event=r.selected;
    const auto id=E(event);
    const double v=norm(a.v)*3.6;
    auto gate=fmt("Gate %d / %d",passed,n);
    int laps=(id==E::Rally||id==E::Tour)?3:id==E::Upstream?2:1;
    auto step=fmt("%.0f m",gap(car,target.at));
    switch(t.rule){
    case R::Stop:case R::Pedal:
        line=abs(r.error)<15.?fmt("%.2f m  %s",abs(r.error),r.error>0?"past":"short"):fmt("%.0f m to line",-r.error);
        if(!prog.entered)info=fmt("Reach %.0f km/h",t.pace);
        else if(v<1.)info="Hold still";
        else if(t.rule==R::Pedal){
            double distance=.5*norm2(a.v)/1.9;
            info=distance>-r.error-2.?"Lift off    /    No brakes":"One pedal    /    No brakes";
        }else info="Stop the nose on the band";
        if(abs(r.error)<t.medals[1])tint=ice;
        break;
    case R::Reverse:
        line=fmt("Bay   %.2f m    /    %+.0f°",r.delta,r.error);
        info=(!r.on?(g.gear>0?(p.padHints()?"X to reverse    /    LB rear view":"G to reverse    /    Z rear view"):
                "Center in the bay    /    Within 12°"):"Hold still");
        if(r.on)tint=ice;
        break;
    case R::Speed:
        line=r.next?fmt("Minimum   %.1f km/h",r.score):"Build entry speed";
        info=gate+"    /    "+step;
        break;
    case R::Water:
        line=fmt("Grip loss   %.0f%%     /     %s",r.error,r.on?"3× time":"1× time");
        info=fmt("%.0f m to finish    /    +%.2f s",t.route.back().at.x-car.x,2.*r.held*spec::tick);
        if(r.on)tint=amber;
        break;
    case R::Landing:
        line=f.flightTicks?fmt("%.2f m in flight",gap(f.departed,a.body.p)):r.struck?
                fmt("Longest    %.2f m",f.longestDistance):"Target   6.50 m in flight";
        info=r.struck?fmt("%+.2f m from target    /    ",r.error)+step:"Gold within "+t.format(t.medals[2]);
        if(r.struck&&r.score<=t.medals[2])tint=ice;
        break;
    case R::Links:
        line=fmt("Tail L  %.1f s    /    R  %.1f s",r.sides[0]*spec::tick,r.sides[1]*spec::tick);
        info=fmt("Score  %.2f s    /    %.1f s left    /    %.0f°",r.score,t.limit-time,abs(r.error));
        tint=r.on?ice:white;
        break;
    case R::Drift:
        line=fmt("%.2f s banked    /    %.0f°",r.score,abs(r.error));tint=r.on?ice:white;
        info=fmt("%.1f s left    /    ",t.limit-time)+(r.on?"Sliding":v<15.?"Above 15 km/h":"Hold 10–65° on ice or snow");
        break;
    case R::Load:case R::Line:
        line=string(t.rule==R::Line?"Max offset   ":"Peak load   ")+t.format(r.score);
        info=fmt("%.1f s left    /    %.0f m",t.limit-time,max(0.,t.route.back().at.x-car.x));break;
    case R::Constant:
        line=r.next?"RMS error   "+t.format(r.score):"Hold 45 km/h";
        info=r.next?fmt("%+.1f km/h    /    %.0f m",r.error,t.route.back().at.x-car.x):"Start in "+step;break;
    case R::Axle:
        line=fmt("Two up   %.2f / %.0f s",f.twoTicks*spec::tick,t.minimum);
        info=fmt("%s   %.1f / %.0f%%    /    %.0f m",g.onDay()?"Added damage":"Damage",
                 100.*max(0.,c.damage()-r.damageAtStart),100.*t.damage,t.route.back().at.x-car.x);
        if(f.twoTicks*spec::tick>=t.minimum)tint=ice;
        break;
    case R::Leap:case R::Jump:
        if(f.flightTicks){line=fmt("%.1f m in flight",gap(f.departed,a.body.p));tint=ice;}
        else if(f.longestDistance>1.)line=fmt("%.1f m jump",f.longestDistance);
        else line=step+(t.rule==R::Leap?" to summit":" to takeoff");
        info=t.rule==R::Leap?"Longest jump    /    Damage allowed":
             fmt("%.0f m required    /    %.1f kN peak",t.minimum,f.peakLoad*.001);break;
    case R::Impact:
        line=r.struck?fmt("Contact   %.1f km/h",r.contactSpeed):fmt("Target   %.0f km/h    /    %+.1f",t.pace,v-t.pace);
        info=fmt("Aim   %+.0f cm    /    ±%.0f cm",100.*(r.struck?r.contactOffset:r.error),100.*target.radius);
        if(abs(v-t.pace)<=t.medals[2]&&abs(r.error)<=target.radius)tint=ice;
        break;
    default:
        bool circle=id==E::Skate||id==E::Pad;
        line=laps>1?fmt("Lap %d / %d    /    Gate %d",(passed-1)/(n/laps)+1,laps,(passed-1)%(n/laps)+1):gate;
        info=step+"    /    "+(circle?(id==E::Skate?"Clockwise":"Counterclockwise"):
                id==E::Rock?fmt("%s  %.1f / 8%%",g.onDay()?"Added damage":"Damage",100.*max(0.,c.damage()-r.damageAtStart)):
                id==E::Ruts?fmt("Offset  %+.0f / 55 cm",r.lateral(car)*100.):
                "Gold   "+t.format(t.medals[2]));
        break;
    }
    goldReadout(p);
    text(line,W*.5,42,24,tint,Bold,.5,-.4,1,W-820.);
    text(info,W*.5,72,17,white,Medium,.5,0,1,W-820.);
    if(n>1){
        rect(W*.5-125,93,250,3,ink,.46);
        if(r.next)rect(W*.5-125,93,250.*r.next/n,3,ice);
    }
}
void summary(Pilot& p,double x,double y){
    const auto& g=p.game;
    const auto& a=g.attempt;
    const auto& t=a.goal();const auto& r=g.progress.result;
    const auto& stats=g.progress.field;
    int award=r.valid?t.award(r.value):0;
    RGB tint=r.valid?awards[award]:amber;
    if(g.onDay())tag(fmt("TEST %d OF 5    /    %s",g.day.stage()+1,g.day.schedule().title),x,y,ice);
    else tag(fmt("%02d    /    %s",a.selected+1,series::sections[a.selected/series::perPage]),x,y,ice);
    text(t.title,x,y+51,43,white,Bold,0,-1.23,1,min(p.width*.435,685.));
    if(r.valid){
        int w=text(t.format(r.value),x,y+119,50,tint,Digits,0,-1.23);
        if(award)medal(x+w+37,y+116,award,true,15.);
        text(series::rank(award),x+w+(award?65:26),y+119,23,tint,Bold);
    }else text(r.message,x,y+115,32,tint,Bold,0,-.8,1,p.width*.4);
    string detail=stamp(r.seconds)+fmt("    /    %.1f km/h peak    /    %.1f%% damage",g.progress.peak,100.*g.car.damage());
    if(t.rule==R::Reverse)detail=fmt("Center error %.2f m     /     Angle error %.1f°",a.delta,abs(a.error));
    if(t.rule==R::Impact&&a.struck)detail=fmt("Impact   %.1f km/h     /     %.0f cm off target",a.contactSpeed,100*abs(a.contactOffset));
    if(t.rule==R::Jump||t.rule==R::Leap)detail=fmt("%.2f m flight    /    %.2f s    /    %.1f kN peak",stats.longestDistance,stats.longest*spec::tick,stats.peakLoad*.001);
    if(t.rule==R::Axle||t.rule==R::Load)detail=fmt("Two tires up   %.2f s    /    %.1f kN peak    /    %.1f%% damage",stats.twoTicks*spec::tick,stats.peakLoad*.001,100*g.car.damage());
    if(t.rule==R::Stop||t.rule==R::Pedal)detail=fmt("%.2f m %s    /    %.1f km/h peak",abs(a.error),a.error>0?"past the line":"short of the line",g.progress.peak);
    if(t.rule==R::Constant||t.rule==R::Line)detail=string(metric[int(t.unit)])+"    /    "+stamp(r.seconds)+" elapsed";
    if(t.rule==R::Drift)detail=fmt("%.2f seconds sliding    /    %.1f km/h peak",a.score,g.progress.peak);
    if(t.rule==R::Links)detail=fmt("Tail left   %.2f s    /    Tail right   %.2f s",a.sides[0]*spec::tick,a.sides[1]*spec::tick);
    if(t.rule==R::Landing&&a.struck)detail=fmt("Longest flight   %.2f m    /    %+.2f m from target",t.minimum+a.error,a.error);
    if(t.rule==R::Water)detail=fmt("%.2f s driving    /    +%.2f s for grip loss",r.seconds,2.*a.held*spec::tick);
    text(detail,x,y+171,18,white,Medium,0,0,1,p.width*.42);
    string next=t.guide;
    if(r.valid){
        if(g.onDay()){
            if(award<3)next=string(series::rank(award+1))+"    "+t.format(t.medals[award]);
            else next="Gold target    "+t.format(t.medals[2]);
        }
        else if(!a.persisted)next="Could not save your score or ghost to disk.";
        else if(award<3)next=string(series::rank(award+1))+"    "+t.format(t.medals[award]);
        else next=fmt("Collection    %d / %d medals",g.journal.medals(),3*series::count);
        if(a.before.finishes)next+="    /    Previous best   "+t.format(a.before.value);
    }
    text(next,x,y+209,17,muted,Medium,0,0,1,p.width*.44);
    if(!r.valid)tag("ATTEMPT ENDED",x,y+251,amber);
    else if(g.onDay())tag(fmt("%d / 15 MEDALS",g.day.score(r.value,r.seconds).medals(g.day.id)),x,y+251,ice);
    else if(r.newBest)tag("PERSONAL BEST",x,y+251,ice);
    else tag(fmt("%d / %d MEDALS",g.journal.medals(),3*series::count),x,y+251,ice);
}
} // namespace pg::art::trials
