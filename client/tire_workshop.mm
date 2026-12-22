#include "pilot.hpp"
#include "draw.hpp"
#include "tirelab.hpp"
#include "weather.hpp"

namespace pg::art {
using namespace ui;
namespace {
constexpr RGB panel=0x20292e,shade=0x0d1216,dull=0x86979e,orange=0xff7946;
constexpr std::array descriptions={
    "Start here for dry asphalt and rain.",
    "Soft tread with extra edges for snow.",
    "Metal pins bite on ice and cost grip on asphalt.",
    "Deep open blocks for mud, shale and rock.",
    "Best on warm, dry pavement. Slow to clear water."
};
const char* detail(Compound c){return descriptions[int(c)];}
void label(string s,double x,double y,RGB color=muted,double width=0.){
    text(s,x,y,14,color,Bold,0,1.35,1,width);
}
void button(Pilot& p,Key code,string key,string title,double x,double y,double w,bool primary=false){
    rect(x,y-25,w,50,primary?white:panel,1,7);
    double pad=key.size()>2?62.:34.;
    RGB ink=primary?shade:white;
    rect(x+10,y-15,pad,30,ink,.12,4);
    text(key,x+10+pad*.5,y,14,ink,Bold,.5);
    text(title,x+24+pad,y,18,ink,Bold,0,-.25,1,w-pad-34);
    p.hit(x,y-25,w,50,Click::KeyAction,int(code));
}
// An unrolled, lit tread strip. Sipes, open shoulders, stud rows and
// circumferential grooves are drawn at the selected remaining depth.
void print(Compound c,double depth,double x,double y,double w,double h){
    const bool snow=rubber::soft(c),trail=c==Compound::Trail,sport=c==Compound::Track;
    const double shadow=.23+.77*rubber::blocks(depth);
    const int rows=trail?7:sport?6:snow?12:10;
    auto u=[&](double k){return x+k*w;};
    auto v=[&](double k){return y+k*h/rows;};
    rect(x-4,y-2,w+8,h+4,0x080c0f,1.,9);
    rect(x,y,w,h,0x344047,1.,8);
    rect(x+w*.08,y,w*.84,h,0x434e54,1.,3);
    gradient(x+w*.13,y,w*.74,h,0x89969d,0x364146,.39,.18);
    auto groove=[&](double l,double a,double r,double b,double width){
        stroke({{u(l),v(a)+1},{u(r),v(b)+1}},white,width*w+1.4,.15*shadow);
        stroke({{u(l),v(a)},{u(r),v(b)}},0x070b0e,width*w,shadow);
    };
    for(int i=0;i<rows;i++){
        for(int side:{0,1}){
            auto e=[&](double k){return side?1.-k:k;};
            double step=i+.07+side*.11;
            if(trail){
                double a=(i&1)?.19:.25;
                groove(e(.02),step,e(a),step+.34,.076);
                groove(e(a),step+.34,e(.29),step+.12,.071);
                groove(e(.29),step+.12,e(.53),step+.54,.078);
                groove(e(a),step+.35,e(a+.055),step+.94,.043);
                groove(e(.45),step+.48,e(.4),step+.94,.043);
            }else if(c==Compound::Studded){
                double a=i+.05+side*.37;
                groove(e(.02),a+.24,e(.18),a+.54,.045);
                groove(e(.18),a+.54,e(.39),a+.39,.039);
                groove(e(.39),a+.39,e(.5),a,.038);
                double p=e((i+side)&1?.09:.282),q=a+((i+side)&1?.81:.91);
                circle(u(p),v(q),w*.034,shade);
                circle(u(p),v(q),w*.022,white,.7*shadow+.2);
            }else if(snow){
                groove(e(.02),step+.69,e(.24),step+.50,.038);
                groove(e(.24),step+.50,e(.50),step,.037);
                for(double l:{.06,.28})for(double a:{.0,.22}){
                    double s=step+a+(l<.1?.23:-.03);
                    groove(e(l),s,e(l+.052),s-.089,.009);
                    groove(e(l+.052),s-.089,e(l+.114),s,.009);
                    groove(e(l+.114),s,e(l+.163),s-.13,.009);
                }
            }else if(sport){
                groove(e(.02),step+.15,e(.203),step+.61,.016);
            }else{
                groove(e(.02),step+.2,e(.21),step+.44,.033);
                groove(e(.26),step+.11,e(.39),step+.37,.021);
            }
        }
    }
    if(sport)for(double p:{.212,.5,.788})groove(p,.02,p,rows-.02,.026);
    else if(c==Compound::Studded)for(double p:{.17,.39,.5,.61,.83})groove(p,.02,p,rows-.02,.027);
    else if(snow)for(double p:{.192,.36,.5,.64,.808})groove(p,.02,p,rows-.02,.018);
    else if(!trail)for(double p:{.223,.397,.603,.777})groove(p,.02,p,rows-.02,.05);
    gradient(x,y,w,h,0x0a1014,0x0a1014,.01,.46,true);
}
double mu(const Setup& s,Compound c,Surface surface,double temp){
    Band b;b.depth=s.load.tread();b.surface=surface;b.skin=temp;
    return b.coefficient(material(surface),c,60./3.6,s.coldKPa/290.,spec::curbN,0.,s.grip,false);
}
} // namespace
void Pilot::TireBench::select(Pilot& p,int row,int d){
    if(row<0||row>=Count)return;
    selected=row;
    if(!d)return;
    const auto before=p.game.setup;
    auto& set=p.game.setup.load.tires;
    auto advance=[&](Compound c){return Compound(wrapI(int(c)+d,TireSet::count));};
    if(row==BothAxles)set=TireSet::all(advance(set.front));
    if(row==FrontPair)set.front=advance(set.front);
    if(row==RearPair)set.rear=advance(set.rear);
    if(row>=Depth&&row<=Temperature){
        int saved=p.cursor;
        p.cursor=row==Depth?int(TreadRow):row==Temperature?6:1;
        p.updateSetting(d);p.cursor=saved;
    }
    if(row==Trial)trial=wrapI(trial+d,int(std::size(rubber::trials)));
    if(row<=RearPair)p.applySetup(before);
}
void Pilot::TireBench::key(Pilot& p,Key k){
    if(k==Key::Back||k==Key::Options){p.back();return;}
    if(k==Key::Down||k==Key::Up)selected=wrapI(selected+(k==Key::Up?-1:1),Count);
    if(k==Key::Left||k==Key::Right)select(p,selected,k==Key::Left?-1:1);
    if(k==Key::PaintMinus||k==Key::PaintPlus)select(p,Trial,k==Key::PaintMinus?-1:1);
    if(k==Key::Overlay){
        open=false;p.hits.clear();
        p.testStand=std::make_unique<Linkage>();
        auto& s=*p.testStand;
        s.corner=selected==RearPair?2:0;
        s.tire=true;s.yaw=.63;s.pitch=.24;
        return;
    }
    if(k==Key::Accept){p.experiment.fromTires(p);return;}
    if(k==Key::Space){
        auto& test=rubber::trials[trial];
        test.stage(p.game,true);p.driveStart();
        return;
    }
    if(k==Key::Reset){
        auto& s=p.game.setup;
        const auto before=s;
        s.load.tires={};s.load.worn=0;s.coldKPa=290.;
        p.applySetup(before);
    }
}
void Pilot::TireBench::notes(Pilot& p,double x,double y,double w)const{
    const auto& s=p.game.setup;
    auto fit=s.load.tires;
    label(string(p.setupLabel())+"     /     FRONT  +  REAR",x,y+20,ice,w);
    const double span=min(118.,w*.28);
    for(int i=0;i<2;++i){
        double centre=x+w*(i?.76:.24);
        auto type=fit.wheel(2*i);
        print(type,s.load.tread(),centre-span*.5,y+59,span,187.);
        text(rubber::name(type),centre,y+277,22,white,Bold,.5,-.4);
    }
    rect(x,y+311,w,1,white,.15);
    text(fit.matched()?detail(fit.front):"Different sets can shift the balance in a turn.",x,y+342,18,white,Medium,0,0,1,w);
    text("Test each axle or drive the same course yourself.",x,y+378,17,muted,Medium,0,0,1,w);
    button(p,Key::Space,p.padHints()?"X":"SPACE","Tire workshop",x,y+450,w,true);
}
void Pilot::TireBench::draw(Pilot& p)const{
    const auto& s=p.game.setup;
    const auto& t=s.load.tires;
    const auto& test=rubber::trials[trial];
    const bool pad=p.padHints();
    const double L=max(55.,(p.width-1640.)*.5),R=p.width-L,y=(p.height-900.)*.5;
    const double w=(R-L)*.362,x=L+w+55.,span=R-x;
    {
        ui::Background shadeLayer;
        gradient(0,0,p.width,p.height,shade,0x101b20,.99,.96);
    }
    label("PROVING GROUND     /     SETUP",L,y+46,ice);
    text("Tire workshop",L-2,y+97,45,white,Bold,0,-1.45);
    text(p.fixedCar()?"Event car uses its own tires":"Changes apply immediately",R,y+89,18,muted,Medium,1);
    rect(L,y+143,R-L,1,white,.16);
    constexpr std::array names={"All four","Front axle","Rear axle","Tread depth","Cold pressure","Air and pavement","Test"};
    const std::array<std::string,Count> values={
        t.matched()?rubber::name(t.front):"Mixed",rubber::name(t.front),rubber::name(t.rear),
        fmt("%.1f mm",s.load.tenths()*.1),fmt("%.0f kPa",s.coldKPa),fmt("%.0f °C",s.road.air),test.name};
    for(int i=0;i<Count;i++){
        bool on=i==selected;
        double mid=y+199+i*59+(i>=Depth?14:0)+(i==Trial?21:0);
        RGB tint=on?shade:white;
        rect(L,mid-26,w,52,on?white:panel,on?1.:.76,6);
        text(names[i],L+20,mid,18,tint,on?Bold:Medium,0,-.22,1,w-251);
        if(i==FrontPair||i==RearPair)rect(L+6,mid-15,3,30,i==FrontPair?orange:ice);
        text(values[i],L+w-121,mid,19,tint,Bold,.5,-.35,1,164.);
        for(int d:{-1,1}){
            double a=L+w-121+d*96.;
            stroke({{a-d*4,mid-7},{a+d*3,mid},{a-d*4,mid+7}},tint,2.4,.94);
            p.hit(a-24,mid-26,48.,52.,Click::TireOption,i*3+d+1);
        }
        p.hit(L,mid-26,w-242,52.,Click::TireOption,i*3+1);
        p.hit(L+w-193,mid-26,144.,52.,Click::TireOption,i*3+2);
    }
    text(test.note,L,y+642,17,muted,Medium,0,0,1,w);
    const auto other=test.versus(t);
    label("SAME INPUTS",L,y+699,ice);
    text(test.lock?"ABS on   vs   ABS off":test.fault?"Sealed   vs   "+Experiment::value(variation::Puncture,test.fault):
         Experiment::value(variation::Fitment,t.index())+"   vs   "+rubber::name(other.front),
         L,y+736,25,white,Bold,0,-.56,1,w);
    text(test.lock?"Brake for 5.8 s, coast for 0.4 s, then accelerate":test.fault?"Coast from 100 km/h for 3.5 s, then brake":test.climb()?"Full accelerator from rest":fmt("Coast from %d km/h for 1 s, then brake",test.entry),
         L,y+770,17,muted,Medium,0,0,1,w);
    double card=(span-16)*.5;
    for(int i=0;i<2;++i){
        auto kind=t.wheel(i*2);auto tint=i?ice:orange;
        double a=x+i*(card+16.);
        rect(a,y+173,card,201,panel,.80,9);
        print(kind,s.load.tread(),a+18,y+192,84.,163.);
        label(i?"REAR":"FRONT",a+124,y+207,tint);
        p.hit(a,y+173,card,201,Click::TireOption,(i?RearPair:FrontPair)*3+1);
        text(rubber::name(kind),a+124,y+247,29,white,Bold,0,-.66,1,card-138);
        text(fmt("%.1f mm",s.load.tenths()*.1),a+124,y+301,19,white,Digits);
        text(fmt("%.0f kPa",s.coldKPa),a+124,y+330,19,muted,Digits);
    }
    label("PEAK GRIP     /     FRICTION COEFFICIENT",x,y+416,white,span*.64);
    text("60 km/h   ·   4.47 kN per tire",R,y+416,16,muted,Digits,1);
    double graph=span*.43,curves=x+graph+60.,area=R-curves;
    const auto road=test.surface;
    const auto temp=s.road.air;
    int k=0;
    for(auto surface:{Surface::Dry,Surface::Water,Surface::Snow,Surface::Ice,Surface::Gravel,Surface::Mud,Surface::Rock}){
        double cy=y+469.+k++*41.;
        text(surface==Surface::Water?"Pool":surface==Surface::Dry?"Dry":material(surface).name,x,cy,17,
             surface==road?white:muted,surface==road?Bold:Medium,0,-.2,1,77.);
        if(surface==road)rect(x-9,cy-10,2,20,white);
        for(int i=0;i<2;i++){
            double m=mu(s,t.wheel(i*2),surface,temp);
            double b=cy-8+i*10;
            rect(x+88,b,graph-143,6,white,.09,2);
            rect(x+88,b,sat(m/1.35)*(graph-143),6,i?ice:orange,.96,2);
            if(!t.matched()||i==0)
                text(fmt("%.2f",m),x+graph,cy+(t.matched()?0.:(i?8:-8)),t.matched()?17:14,t.matched()?white:i?ice:orange,Digits,1);
        }
    }
    label("SKIN TEMPERATURE",curves,y+469,muted,area*.63);
    text(material(road).name,R,y+469,17,white,Bold,1,-.28,1,area*.41);
    double lo=1.e6,hi=0.;
    std::array<std::vector<V>,2> lines;
    for(int i:{0,1})for(int c=-20;c<=120;c++){
        double m=mu(s,t.wheel(i*2),road,c);
        lo=min(lo,m);hi=max(hi,m);
        lines[i].push_back({double(c),m});
    }
    double vmin=max(0.,std::floor(lo*20.)*.05-.025),vmax=std::ceil(hi*20.)*.05+.025;
    auto sx=[&](double c){return mix(curves+44.,R-15.,(c+20.)/140.);};
    auto sy=[&](double m){return mix(y+662.,y+516.,(m-vmin)/(vmax-vmin));};
    for(double value:{vmin,mix(vmin,vmax,.5),vmax}){
        double b=sy(value);
        rect(curves+44.,b,area-59.,1,white,.14);
        text(fmt("%.2f",value),curves+34.,b,14,dull,Digits,1);
    }
    for(int c:{-20,20,60,100}){
        rect(sx(c),sy(vmax),1,146.,white,.12);
        text(fmt("%d°",c),sx(c),y+686,14,dull,Digits,.5);
    }
    rect(sx(temp)-.75,sy(vmax),1.5,146,white,.56);
    for(int i:{0,1}){
        if(i&&t.matched())continue;
        auto& points=lines[i];
        RGB tint=t.matched()?white:i?ice:orange;
        for(auto& q:points)q={sx(q.x),sy(q.y)};
        stroke(points,tint,2.8);
        double value=mu(s,t.wheel(2*i),road,temp);
        circle(sx(temp),sy(value),6.2,shade);
        circle(sx(temp),sy(value),4.4,tint);
    }
    text(fmt("Start at %.0f °C",temp),curves,y+735,17,white,Bold);
    text(t.matched()?detail(t.front):"Mixed axles can shift the balance in a turn.",curves,y+764,16,muted,Medium,0,0,1,area);
    rect(L,y+798,R-L,1,white,.16);
    button(p,Key::Back,pad?"B":"ESC","Setup",L,y+847,164.);
    button(p,Key::Reset,pad?"Y":"R","Fresh road set",L+179.,y+847,226.);
    button(p,Key::Overlay,pad?"R3":"U","Inspect",L+420.,y+847,179.);
    button(p,Key::Space,pad?"X":"SPACE","Start new drive",R-516.,y+847,239.);
    button(p,Key::Accept,pad?"A":"RETURN",test.lock?"Compare ABS":test.fault?"Test a leak":"Compare sets",R-260.,y+847,260.,true);
}
void Pilot::TireBench::inspection(Pilot& p)const{
    const auto& stand=*p.testStand;
    const auto& s=p.game.setup;
    Compound kind=s.load.tires.wheel(stand.corner);
    double y=(p.height-900.)*.5,x=39.,w=417.;
    bool pad=p.padHints();
    auto tint=front(stand.corner)?orange:ice;
    rect(0,0,495,p.height,shade,.99);
    rect(494,0,1,p.height,white,.16);
    label("TIRE WORKSHOP     /     INSPECTION",x,y+53,ice);
    text(rubber::name(kind),x,y+112,46,white,Bold,0,-1.3);
    text(detail(kind),x,y+161,18,muted,Medium,0,0,1,w);
    rect(x,y+196,w,1,white,.13);
    auto adjust=[&](double v,string label,string value,string a,string b,Key less,Key more){
        text(label,x,y+v,18,muted,Medium);
        text(value,x+251,y+v,21,tint,Bold,.5);
        for(int i:{0,1}){
            double left=x+(i?367:92);
            rect(left,y+v-21,50,42,panel,1,5);
            text(i?b:a,left+25,y+v,18,white,Bold,.5);
            p.hit(left,y+v-21,50,42,Click::KeyAction,int(i?more:less));
        }
    };
    adjust(246,"Axle",front(stand.corner)?"Front":"Rear","↑","↓",Key::Up,Key::Down);
    adjust(309,"Set",rubber::name(kind),"‹","›",Key::Left,Key::Right);
    adjust(372,"Depth",fmt("%.1f mm",s.load.tenths()*.1),pad?"LB":"[",pad?"RB":"]",Key::PaintMinus,Key::PaintPlus);
    rect(x,y+418,w,1,white,.13);
    label("PEAK GRIP     /     TEST CONDITIONS",x,y+463,muted);
    auto road=rubber::trials[trial].surface;
    text(material(road).name,x,y+511,23,white,Bold);
    text(fmt("µ  %.3f",mu(s,kind,road,s.road.air)),x+w,y+511,24,tint,Digits,1);
    text(fmt("%.0f °C   /   %.0f kPa   /   60 km/h",s.road.air,s.coldKPa),x,y+557,18,muted,Digits);
    rect(x,y+598,w,1,white,.13);
    text(pad?"Right stick to orbit":"Drag or use W A S D to orbit",x,y+647,20,white,Bold);
    text(pad?"LT / RT move the suspension.":"Use the arrow keys to change axle and set.",x,y+686,17,muted,Medium,0,0,1,w);
    button(p,Key::Accept,pad?"A":"RETURN",stand.spinning?"Pause rotation":"Spin the wheel",x,y+761,w,true);
    button(p,Key::Back,pad?"B":"ESC","Workshop",x,y+836,208.);
    button(p,Key::Reset,pad?"Y":"R","Reset view",x+223,y+836,w-223);
}
} // namespace pg::art
