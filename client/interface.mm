#include "pilot.hpp"
#include "weather.hpp"
#include "arch.hpp"
#include "trials.hpp"
#include "guide.hpp"
#include "playground.hpp"
#include "highloop.hpp"
#include "works_view.hpp"
#include "pass_view.hpp"
#include "circuit_view.hpp"
#include "interventions.hpp"
#include "tirefeel.hpp"
#include "contact_patch.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB ink=0x0b1014,dim=0x99a8af,line=0x48535a,amber=0xffac54,red=0xff6046,blue=0x65b7fe,pale=0xeef3f5;
constexpr const char* zoneNames[]={"Circuit","Straight","Handling","Ride lanes","Grades","Surfaces","Impact yard"};
constexpr std::array<V,7> zones={V{1085,1010},{345,1090},{300,649},{874,730},{1605,700},{440,216},{1340,240}};
RGB gripColor(touch::TireReadout::Phase phase){
    using Status=touch::TireReadout;
    if(phase==Status::Airborne)return dim;
    if(phase==Status::Rolling)return ice;
    return phase==Status::Loading?amber:accent;
}
void fine(string title,double x,double y,RGB col=dim,double align=0,double size=13){
    text(title,x,y,size,col,Bold,align,1.58);
}
void arrow(double x,double y,double direction,double size,RGB tint){
    stroke({{x-3*direction*size,y-size*6},{x+direction*3*size,y},{x-3*direction*size,y+size*6}},tint,2*size);
}
double keycap(string s,double x,double y,double w=0,bool highlight=false){
    if(w==0)w=max(28.,15.+s.size()*8.);
    rect(x,y-13,w,26,highlight?accent:white,highlight?1:.115,5);
    border(x+.5,y-12.5,w-1,25,highlight?accent:white,.26,4.5);
    text(s,x+w*.5,y,13.2,white,Bold,.5);
    return x+w;
}
double hint(string key,string label,double x,double y,double capWidth=0){
    double p=keycap(key,x,y,capWidth);
    return p+9+text(label,p+9,y,15.2,pale,Medium)+24;
}
void brand(double x,double y){
    emblem(x,y-19,38);text("PROVING GROUND",x+53,y,17,white,Heavy,0,2.1);
}
void surface(Pilot& p){
    double W=p.width,H=p.height;
    {
        ui::Background shadeLayer;
        if(p.building()){
            rect(0,0,486,H,ink,.96);
            gradient(486,0,67,H,ink,ink,.84,0);
            rect(486,0,W-486,96,ink,.94);
            gradient(486,96,W-486,82,ink,ink,.7,0.,true);
            rect(486,H-345,W-486,345,ink,.97);
        }else if(p.picture()){
            double edge=74+min(W*.53,817.);
            rect(0,0,edge,H,ink,.944);
            gradient(edge,0,164,H,ink,ink,.944,0.);
            gradient(edge,0,W-edge,165,ink,ink,.82,0.,true);
        }else{
            rect(0,0,W,H,ink,.85);
            gradient(0,0,W*.96,H,ink,ink,.8,0);
        }
        gradient(0,H-180,W,180,ink,ink,0,.7,true);
    }
    brand(60,55);
    double x=W-133;
    keycap(p.padHints()?"B":"ESC",x,55,47);text("Back",x+57,55,16,white,Medium);
    p.hit(x-12,31,133,48,Click::Back);
    rect(60,95,W-120,1,white,.16);
}
void button(Pilot& p,string s,double x,double y,double w,double h,Click c,int i=0,bool selected=true){
    rect(x,y,w,h,selected?accent:white,selected?1:.105,7);
    text(s,x+20,y+h*.5,19,white,Bold,0,-.32,1,w-62);arrow(x+w-24,y+h*.5,1,1.06,white);
    p.hit(x,y,w,h,c,i);
}
void menuItem(Pilot& p,int i,string label,double x,double y,double w,double h,string shortcut="",bool strong=false){
    bool sel=i==p.cursor;
    if(sel){
        rect(x,y,w,h,strong?accent:white,1,7);
        arrow(x+w-23,y+h*.5,1,1.1,strong?white:ink);
    }else if(!strong)rect(x,y,w,h,white,.058,7);
    RGB tint=sel&&!strong?ink:white;
    text(label,x+20,y+h*.5,strong?22:19,tint,sel?Bold:Medium,0,-.25);
    if(!sel&&!shortcut.empty())text(shortcut,x+w-20,y+h*.5,14,muted,Medium,1);
    p.hit(x,y,w,h,Click::Row,i);
}
void swatches(Pilot& p,double x,double y){
    for(int i=0;i<finishCount;i++){
        double e=x+44*i;
        circle(e,y,16,ink,.7);circle(e,y,13,finishes[i].paint);
        auto hi=finishes[i].paint;
        circle(e-2,y-5,6,colorMix(hi,white,.22),.6);
        if(i==p.config.paint){
            border(e-17.5,y-17.5,35,35,white,1,18,2);
            stroke({{e-5,y},{e-1.6,y+3.4},{e+5.8,y-4}},i==1?ink:white,2.35);
        }
        p.hit(e-20,y-22,40,44,Click::Paint,i);
    }
}
void buildButton(Pilot& p,double x,double y){
    constexpr double w=216.;
    rect(x,y-27,w,54,ink,.86,10);
    border(x+.5,y-26.5,w-1,53,white,.16,9.5);
    keycap(p.padHints()?"←":"8",x+15,y,37);
    text("Build a lane",x+66,y,18,white,Bold);
    arrow(x+w-24,y,1,.95,ice);
    p.hit(x,y-27,w,54,Click::KeyAction,int(Key::Eight));
}
void title(Pilot& p){
    double W=p.width,H=p.height,x=68;
    {
        ui::Background shadeLayer;
        gradient(0,0,min(W*.71,1090.),H,ink,ink,.96,0);
        gradient(0,0,min(W*.46,690.),H,ink,ink,.79,0);
        gradient(0,H-243,W,243,ink,ink,0,.9,true);
        gradient(0,0,W,144,ink,ink,.37,0,true);
    }
    brand(x,66);
    struct Shortcut {const char* title;const char* pad;const char* key;Key action;};
    constexpr Shortcut places[]={
        {"Explore car","X","I",Key::Inspect},{"The Quarry","Y","3",Key::Three},
        {"The Apron","L3","4",Key::Four},{"High Loop","R3","5",Key::Five},{"The Works","LT","6",Key::Six},{"North Pass","RS ↕","0",Key::Zero}};
    double step=min(193.,(W-394.)/std::size(places));
    for(int i=0;i<int(std::size(places));i++){
        auto& q=places[i];double left=W-56.-step*(i+1),w=step-12.;
        rect(left,41,w,49,ink,.58,24);
        bool arrowTip=w>=164.;
        double cap=p.padHints()&&q.action==Key::Zero?44.:31.;
        double inset=w<154.?8.:12.;
        keycap(p.padHints()?q.pad:q.key,left+inset,65,cap);
        text(q.title,left+inset+7.+cap,65,w<154.?15.5:17,white,Medium,0,-.18,1.,w-cap-2.*inset-(arrowTip?27.:7.));
        if(arrowTip)arrow(left+w-21,65,1,.91,white);
        p.hit(left,41,w,49,Click::KeyAction,int(q.action));
    }
    p.album.button(p,W-902.,H-132.);
    buildButton(p,W-640.,H-132.);
    p.logButton(W-410.,H-132.);
    double baseline=H*.247;
#if defined(PG_PUBLIC_BUILD)
    fine("TEST VEHICLE",x+3,baseline-34,accent,0,16);
    text("EV 01",x-3,baseline+18,79,white,Bold,0,-3.8);
    text(p.game.setup.load.drive.bits?"Experimental setup":"Twin motor AWD",x+2,baseline+81,22,pale,Medium,0,-.33);
#else
    fine("TESLA",x+3,baseline-34,accent,0,16);
    text("Model 3",x-3,baseline+18,79,white,Bold,0,-3.8);
    text("Premium Long Range AWD",x+2,baseline+81,22,pale,Medium,0,-.33);
#endif
    auto drive=p.game.setup.load.drive;
    if(drive.bits){
        const auto* motors=drive.motors()==Motors::Both?"Both motors":drive.motors()==Motors::Front?"Front motor":"Rear motor";
        const auto* packs=std::array{"Open differentials","Two clutches","Rear clutch","Front clutch"}[int(drive.clutches())];
        text(fmt("%s   /   %s",motors,packs),x+2,baseline+115,16,ice,Medium,0,.18,1.,359.);
    }else text("2026    /    18″ wheels",x+2,baseline+115,16,muted,Medium,0,.38);
    double y=baseline+170;
    const char* labels[]={"Free drive","Test areas","Discover","Crash lab","Challenges","Mountain Tour","Setup",
                          p.hasDrive?"Saved drives":"Driver guide","Driver guide"};
    const char* shortcuts[]={"","M","Tab","Q","J","Y","O",p.hasDrive?"F6":"H","H"};
    double lineH=min(56.,(H-y-106.)/p.rowCount());
    for(int i=0;i<p.rowCount();i++){
        double t=y+lineH*i;
        string shortcut=i==2?"":p.padHints()?"":shortcuts[i];
        if(i==2&&p.cursor!=i)rect(x,t,355,lineH-4,ice,.105,7);
        menuItem(p,i,labels[i],x,t,355,lineH-4,shortcut,true);
        if(i==5&&p.cursor!=i)text("20 stages",x+200.,t+lineH*.5-2.,15.6,0xffcb71,Medium);
        if(i==2){
            auto accentColor=p.cursor==1?white:ice;
            text(fmt("%d picks",Discover::count),x+157,t+lineH*.5-2.,16,accentColor,Medium);
            if(p.cursor!=i)text(p.padHints()?"MENU":"TAB",x+335,t+lineH*.5-2.,14,accentColor,Bold,1.,.4);
        }
    }
    double f=H-62;
    if(p.padHints()){
        x=hint("↑ ↓","Navigate",x,f,45);x=hint("A","Select",x,f);
        x=hint("OPTIONS","Setup",x,f,83);x=hint("LB  RB","Paint",x,f,65);
    }else{
        x=hint("↑ ↓","Navigate",x,f,45);x=hint("RETURN","Select",x,f,73);x=hint("W","Drive",x,f);
    }
    double edge=hint(p.padHints()?"B":"Esc","Quit",x,f,p.padHints()?33:44);
    p.hit(x,f-24,edge-x-8,48,Click::KeyAction,int(Key::Back));
    text(finishes[p.config.paint].name,W-351,f,17,white,Medium,1,0,1,W-375.-edge);
    swatches(p,W-308,f);
    if(p.quitPrompt){
        p.hits.clear();
        rect(0,0,W,H,ink,.68);
        double l=W*.5-289,t=H*.5-115;
        rect(l,t,578,230,ink,.98,14);
        border(l+.5,t+.5,577,229,white,.16,13);
        text("Quit Proving Ground?",l+32,t+52,30,white,Bold,0,-.7);
        text("Your settings and saved drives stay on this Mac.",l+32,t+99,18,muted,Medium);
        button(p,p.padHints()?"B    Stay":"Esc    Stay",l+32,t+141,244,56,Click::KeyAction,int(Key::Back),false);
        button(p,p.padHints()?"A    Quit":"Return    Quit",l+302,t+141,244,56,Click::KeyAction,int(Key::Accept));
    }
}
void studioMenu(Pilot& p){
    double W=p.width,H=p.height,y=H-62;
    {
        ui::Background shadeLayer;
        gradient(0,0,W,146,ink,ink,.73,0,true);
        gradient(0,H-162,W,162,ink,ink,0,.91,true);
    }
    brand(58,58);
    auto k=hint(p.padHints()?"X":"SPACE",p.rig.lights?"Lights on":"Lights off",W-380,58,63);
    (void)k;
    p.hit(W-393,33,178,50,Click::KeyAction,int(Key::Space));
    hint(p.padHints()?"B":"ESC","Back",W-154,58,43);
    p.hit(W-168,33,142,50,Click::Back);
    const char* labels[]={"Exterior","Driver","Cabin","Wheel","Lights","Frunk","Hardware","Panels","Open"};
    double x=58;
    for(int j=0;j<9;j++){
        bool selected=p.rig.showcase==j;
        double w=(j==0?110:j==6?130:96)-(W<1390?4.:0.);
        if(selected)rect(x,y-23,w,46,white,.16,8);
        text(std::to_string(j+1),x+19,y,14,selected?accent:muted,Bold,.5);
        text(labels[j],x+35,y,17,white,selected?Bold:Medium);
        p.hit(x,y-25,w,50,Click::KeyAction,int(Key::One)+j);
        x+=w+5;
    }
    std::string help="Drag to look     ·     Scroll to zoom     ·     U to hide";
    if(p.rig.showcase>=7)help+=p.rig.showcase==7?"     ·     8 to assemble or separate":"     ·     9 to open or close";
    if(p.padHints()){
        help="← →  View      RS  Orbit      LS  Zoom      LB  RB  Paint      R3  Hide";
        if(p.rig.showcase>=7)help+=p.rig.showcase==7?"      L3  Assemble or separate":"      L3  Open or close";
        help+="      A  Drive";
    }
    text(help,59,y-64,15,white,Medium,0,0,1,W<1480?W-552:W-110);
    text(finishes[p.config.paint].name,W-355,W<1480?y-64:y,17,white,Medium,1);
    swatches(p,W-308,y);
}
const char* siteName(Location l,Weather sky){
    if(sky!=Weather::Clear){
        if(l==Location::Straight)return "Main straight";
        if(l==Location::Wet&&sky>=Weather::Snow)return "North straight";
        if(l==Location::Split&&sky>=Weather::Snow)return "Far straight";
    }
    return start(l).label;
}
void pauseMenu(Pilot& p){
    double W=p.width,H=p.height,x=65,y=H*.5-222;
    {
        ui::Background shadeLayer;
        rect(0,0,W,H,ink,.38);
        gradient(0,0,890,H,ink,ink,.94,0);
        gradient(0,H-134,W,134,ink,ink,0,.75,true);
    }
    if(p.game.canRetry()&&W<1390.){
        emblem(x,37,38);text("PROVING GROUND",x+53,56,16,white,Heavy,0,1.2,1,W-1175.);
    }else brand(x,56);
    text("Paused",x,y-72,56,white,Bold,0,-1.7);
    rect(x+232.,y-94.,182.,50.,ink,.88,10.);
    bool tour=bool(p.game.stage.car);
    keycap(p.padHints()?"R3":tour?"Y":"TAB",x+245.,y-69.,45.);
    text(tour?"Tour":"Discover",x+302.,y-69.,18.,ice,Bold);
    p.hit(x+232.,y-94.,182.,50.,Click::KeyAction,int(tour?Key::Ghost:Key::Strip));
    bool day=p.game.onDay();
    auto mode=day?fmt("%s   /   Test %d of 5",p.game.day.schedule().title,p.game.day.stage()+1):string(modeName(p.game.mode));
    auto weatherNow=p.game.car.spec.road.weather;
    string delimiter="   /   ";
    string setup=mode+delimiter+siteName(p.game.loc,weatherNow);
    if(weatherNow!=Weather::Clear)setup+=delimiter+weather::name(weatherNow);
    text(setup,x,y-24,18,pale,Medium,0,0,1,W-143);
    if(p.game.canRetry()){
        const double a=W-1034.;
        rect(a,49,180,54,ink,.86,10);
        border(a+.5,49.5,179,53,ice,.34,9.5);
        keycap(p.padHints()?"LT":"Del",a+13,76,39);
        text("Retry point",a+63,76,18,ice,Bold);
        p.hit(a,49,180,54,Click::KeyAction,int(Key::Rewind));
    }
    if(p.game.retry){
        const auto& original=*p.game.retry->original;
        const double a=W-594.,b=H*.5-122.;
        rect(a,b,532,244,ink,.92,12);
        border(a+.5,b+.5,531,243,ice,.19,11.5);
        text("FREE DRIVE    /    PRACTICE",a+26,b+30,14,ice,Bold,0,1.3);
        text("Retry at "+lapview::timeText(p.game.retry->point->prefix.size()),a+26,b+67,30,white,Bold);
        text("Original drive    /    "+lapview::timeText(original.size())+
             fmt("    /    %.1f km/h",original.speedAt(original.size())*3.6),a+26,b+105,17,muted,Medium);
        text("Starting another drive clears this point.",a+26,b+138,16,muted,Medium);
        auto action=[&](double l,const char* cap,const char* title,Key k,bool bright){
            rect(l,b+165,232,54,white,bright?.12:.05,8);
            keycap(cap,l+15,b+192,45);
            text(title,l+72,b+192,17,bright?white:muted,Bold);
            p.hit(l,b+165,232,54,Click::KeyAction,int(k));
        };
        action(a+26,p.padHints()?"LT":"Del","Restore original",Key::Rewind,true);
        action(a+274,p.padHints()?"R3":"\\","Keep this drive",Key::KeepDrive,!p.game.match.staged);
    }
    if(!p.game.blind()){
        double bx=W-840.;
        rect(bx,49,186,54,ink,.86,10);
        border(bx+.5,49.5,185,53,white,.16,9.5);
        keycap(p.padHints()?"→":"F7",bx+15,76,37);
        text("Photo mode",bx+65,76,18,white,Bold);
        p.hit(bx,49,186,54,Click::KeyAction,int(Key::Photo));
    }
    buildButton(p,W-640.,76.);
    p.logButton(W-410.,76.);
    if(day){
        rect(W-520,H-184,462,92,ink,.87,10);
        text("Repair or tow leaves the test day.",W-497,H-153,19,white,Bold);
        text("Choose service between tests to stay in the day.",W-497,H-123,16,muted,Medium);
    }
    const char* labels[]={"Resume",day?"Retry this test":p.game.drill?"Retry section":p.game.retry?"Retry from point":"Restart","Inspect car","Replay",p.game.blind()?"Reveal comparison":p.game.stageImpact(p.game.car)?"Review impact":"Crash lab","Test areas",day?"Test days":p.game.drill?"Return to full lap":"Challenges","Setup","Controls","Saved drives","Main menu"};
    const char* shortcuts[]={"Esc","R","I","P","Q","M","J","O","H","F6",""};
    const bool tracks=p.game.canRepeatBed();
    if(tracks){labels[1]="Restart on fresh ground";p.editor.showTracks(p);}
    for(int i=0;i<p.rowCount();i++){
        const int j=i-int(i>2&&tracks);
        const bool repeat=tracks&&i==2;
        menuItem(p,i,repeat?"Retry on these tracks":labels[j],x,y+(tracks?45:49)*i,355,44,
            p.padHints()||repeat||(p.game.drill&&j==6)?"":shortcuts[j],true);
    }
    double f=H-58;
    if(p.padHints()){
        x=hint("A","Select",x,f);x=hint("B","Resume",x,f);x=hint("X","Repair at rest",x,f);
        x=hint("Y","Restart",x,f);x=hint("LB","Saved drives",x,f,44);
        x=hint("RB","Quick save",x,f,44);hint("OPTIONS","Setup",x,f,83);
    }else for(auto [key,label,action]:{std::tuple{"K","Save",Key::Save},{"L","Load",Key::Load},{"E","Export CSV",Key::Export},{"T","Tow",Key::Tow},{"F","Repair",Key::Service}}){
        double b=hint(key,label,x,f);p.hit(x,f-21,b-x-7,42,Click::KeyAction,int(action));x=b;
    }
    if(p.changed)text(p.fixedCar()?"Event car uses its own setup":"Required test conditions stay fixed",W-65,f,16,amber,Medium,1);
}
RGB landColor(Surface surface){
    switch(surface){
        case Surface::Ice:return 0x7dc6e9;
        case Surface::Snow:return 0xe7eff5;
        case Surface::Mud:return 0x996547;
        case Surface::Rock:return 0x7a8388;
        case Surface::Gravel:return 0xb48f65;
        case Surface::Water:return 0x3086ab;
        case Surface::Wet:return 0x3c7587;
        case Surface::Dry:return 0x485561;
        case Surface::Cobbles:return 0x787777;
        case Surface::Concrete:return 0x849097;
        case Surface::Grass:return 0x43534a;
        default:return 0x4c6984;
    }
}
void quarryMap(Pilot& p,double x,double y,double w,Location l){
    double h=w*.60;
    const auto lane=approachLine::approach(l,p.selectedCM());
    rect(x,y,w,h,0x19262c,.94,7);
    double scale=(h-34.)/320.;
    auto xy=[&](V a){return V{x+24.+(a.x-723)*scale,y+17.+(354.-a.y)*scale};};
    double mx=xy({1003.,0}).x+26.;
    auto line=[&](V f,V b,double width,RGB c,double alpha=1.){stroke({xy(f),xy(b)},c,width*scale,alpha);};
    for(int k=0;k<8;k++)line({726,51.+k*42.},{992.,51.+k*42.},.66,white,.1);
    for(auto i=site().patches.rbegin();i!=site().patches.rend();++i){
        Rect a=i->area;
        if(a.x<720.||a.x>=1000.||a.y>351.)continue;
        V q=xy({a.x,a.y+a.h});
        rect(q.x,q.y,a.w*scale,a.h*scale,landColor(weather::apply(p.stationWeather,i->type,{},true).type),.90,i->oval?scale*min(a.w,a.h)*.5:0.);
    }
    for(auto& d:course::climbs)line({744,d.y()-6},{958,d.y()-6},.74,ink,.68);
    for(int k=0;k<9;k++){
        double t=k/8.;
        for(int s:{-1,1}){
            double u=861.+s*(71.-62.*t);
            line({u,244.},{u,316.},.82,ink,.19);
        }
    }
    for(auto& d:course::rough)line({770,d.y()},{928,d.y()},1.,ink,.33);
    for(const auto& f:site().features)if(f.type==Feature::Stone){
        V q=xy({f.x+f.length*.5,f.y});
        circle(q.x,q.y,min(f.width,f.length)*.59*scale,f.height<0?ink:white,.5);
    }
    V center=xy(course::bowl);
    double r=course::bowlLine*scale;
    border(center.x-r,center.y-r,r*2,r*2,ink,.55,r,1.55);
    for(auto id:site().equipment){
        auto& o=site().objects[id];if(!course::quarry.contains(o.center))continue;
        V q=xy(o.center);rect(q.x-o.half.x*scale,q.y-1,o.half.x*2*scale,2,ink,.8);
    }
    auto chosen=xy(lane.p);
    double range=l==Location::Descent?89.:l==Location::Ford||l==Location::ShortCourse?111.:l==Location::Basin?2*pi*course::bowlLine:197.;
    auto at=[&](double d){
        if(l==Location::Basin)return course::bowl+heading(pi*.5-d/course::bowlLine)*course::bowlLine;
        return lane.p+heading(lane.yaw)*d;
    };
    std::vector<V> route;
    for(int i=0;i<=120;++i)route.push_back(xy(at(range*i/120.)));
    stroke(route,ink,5,.85);stroke(route,accent,2.4);
    for(int i=quarryFirst;i<apronFirst;++i){
        auto pt=xy(start(stations[i].loc).p);
        circle(pt.x,pt.y,5.25,ink);circle(pt.x,pt.y,3.38,white);
        double h=min(17.,scale*12.);
        p.hit(pt.x-9,pt.y-h*.5,18,h,Click::Place,i);
    }
    circle(chosen.x,chosen.y,13,accent,.37);circle(chosen.x,chosen.y,8.5,white);
    circle(chosen.x,chosen.y,6.,accent);
    V forward=heading(-lane.yaw);
    polygon({chosen+forward*21,chosen+forward*12+left(forward)*4,chosen+forward*12-left(forward)*4},accent);
    fine("N",x+13,y+20,white,.5,11);
    // Exported directly from the contact surface under the two tire paths.
    // The pair is particularly useful on the articulation rig.
    rect(mx-19,y+27,1,h-54,white,.125);
    double width=x+w-mx-27;
    bool split=l==Location::SplitGrade;
    bool hill=l>=Location::DryGrade&&l<=Location::Descent;
    Road road=p.game.setup.road;road.weather=p.stationWeather;
    auto a=surfaceAt(road,at(range*.38));
    string label=material(a).name;
    if(split&&road.weather!=Weather::Frost)
        label=road.weather==Weather::Snow?"Ice / snow":road.weather==Weather::Clear?"Ice / asphalt":"Ice / wet asphalt";
    if(l==Location::ShortCourse&&road.weather<Weather::Snow)
        label=road.weather==Weather::Clear?"Gravel / cobbles":"Mud / wet stones";
    if(l==Location::Ford)
        label=road.weather==Weather::Frost?"Snow / ice":road.weather==Weather::Snow?"Snow / water":"Mud / water";
    if(l==Location::Basin)label="Ice / snow";
    fine("SURFACE",mx,y+40,dim,0,12);
    rect(mx,y+61,6,25,landColor(a),1,2);
    text(label,mx+17,y+73,24,white,Bold,0,-.55,1,width-18);
    fine(l==Location::Basin?"GUIDE CIRCLE":"DISTANCE",mx,y+126,dim,0,12);
    text(l==Location::Basin?"32 m radius":fmt("%.0f m",range),mx,y+159,26,white,Bold,0,-.6);
    double gy=y+h*.495,gh=h*.268;
    fine(hill?"20% GRADE":"TIRE PATHS",mx,gy,dim,0,12);
    double top=gy+29;
    std::array<std::vector<V>,2> profile;
    double hi=-1.e6,lo=1.e6;
    for(int j=0;j<2;j++)for(int i=0;i<=580;++i){
        double dist=i*range/580.;
        V point=at(dist);
        V along=unit(at(dist+.04)-point);
        point+=left(along)*((j?1.:-1.)*.792);
        double z=site().height(point.x,point.y);
        hi=max(hi,z);lo=min(lo,z);profile[j].push_back({mx+width*i/580.,z});
    }
    for(int i=0;i<=4;++i)rect(mx,top+gh*i/4.,width,1,white,.095);
    for(int j=0;j<2;j++){
        for(auto& q:profile[j])q.y=top+gh*.5-(q.y-(hi+lo)*.5)*(gh-7.)/max(.18,hi-lo);
        stroke(profile[j],j?amber:ice,2.12);
    }
    text(fmt("%.2f m vertical span",hi-lo),mx,top+gh+22,15,pale,Medium,0,0,1,width);
    for(int j=0;j<2;j++){
        double left=mx+j*width*.47;
        rect(left,y+h-30,14,3,j?amber:ice);
        text(j?"Right":"Left",left+21,y+h-29,14,dim,Medium);
    }
}
void mapRoads(double scale,bool small,Weather sky=Weather::Clear){
    auto xy=[](V p){return V{p.x,1200-p.y};};
    auto lane=[&](V a,V b,RGB c,double w,double v=1.){stroke({xy(a),xy(b)},c,w,v);};
    double px=1/scale;
    // Draw the same paved areas that the tires use. Cache horizontal
    // spans so zoomed maps and the rotating radar share the footprint.
    static const std::vector<Rect> paving=[]{
        std::vector<Rect> rows;
        auto& world=site();
        for(int y=0;y<1200;y+=4){
            int first=-1;
            for(int x=0;x<=2000;x+=4){
                bool paved=x<2000&&(world.surface(x+2.,y+2.)==Surface::Dry||arch::paved({x+2.,y+2.}));
                if(paved&&first<0)first=x;
                if(!paved&&first>=0){
                    rows.push_back({double(first),1196.-y,double(x-first),4.});
                    first=-1;
                }
            }
        }
        return rows;
    }();
    if(small)rect(0,0,2000,1200,0x16332f,.89);
    {
        Scope s;
        CGContextSetShouldAntialias(ctx(),false);
        for(auto& q:paving)rect(q.x,q.y,q.w,q.h,small?0x394751:0x34434c,.94);
    }
    for(auto i=site().patches.rbegin();i!=site().patches.rend();++i){
        auto r=i->area;
        rect(r.x,1200-r.y-r.h,r.w,r.h,landColor(weather::apply(sky,i->type,{},true).type),.86,i->oval?min(r.w,r.h)*.5:0.);
    }
    for(auto& d:course::climbs)lane({746,d.y()},{955,d.y()},pale,1.3,.51);
    for(auto& d:course::rough)lane({746,d.y()},{955,d.y()},white,1.55,.47);
    for(auto& j:course::jumps)lane({625,j.y},{885,j.y},white,4,.63);
    for(double y:{465.,492.})lane({138,y},{399,y},pale,3.8,.56);
    for(auto id:site().equipment){
        auto& o=site().objects[id];if(o.kind!=Solid::Container)continue;
        V q=xy(o.center);rect(q.x-1.6,q.y-6.1,3.2,12.2,amber);
    }
    for(double y:{1060.,1090.,1120.})lane({100,y},{1900,y},y==1090?blue:pale,6,.45);
    for(double y:{610.,670.,730.,790.,820.})lane({565,y},{1200,y},pale,4,.27);
    for(double y:{570.,650.,730.,810.})lane({1340,y},{1810,y},pale,5,.3);
    for(double r:{15.,30.,50.,100.,156.})border(300-r,550-r,2*r,2*r,pale,.28,r,2.8);
    for(double y:{110.,150.,190.,230.,270.,310.,350.,390.})lane({1050,y},{y==390?1570.:1380.,y},pale,3.8,.26);
    for(auto& o:site().objects)if(o.kind==Solid::Building||o.kind==Solid::Wall||o.kind==Solid::Foam)
        rect(o.center.x-o.half.x,1200-o.center.y-o.half.y,max(6.,o.half.x*2),o.half.y*2,0x82919c,.8);
    for(auto& d:tilt::decks){
        V q=xy(d.pin);
        rect(q.x-d.half.x,q.y-d.half.y,2.*d.half.x,2.*d.half.y,0x64ced5,.85);
    }
    V base=arch::start;
    lane(base-X*90-Y*8,base+X*216+Y*28,0xffbc66,6.,.73);
    for(auto& o:site().objects){
        if(o.kind==Solid::Trunk||o.kind==Solid::Fence||o.kind==Solid::Building||
           o.kind==Solid::Container||o.center.z-o.half.z>2.3||beyond(o.center))continue;
        V q=xy(o.center),a=heading(-o.yaw);
        double h=max(o.half.x,small?1.9:1.);
        stroke({q-a*h,q+a*h},0xe3af82,max(small?3.5:2.,2.*o.half.y),small?.83:.68);
    }
    static auto route=[&]{
        std::vector<V> out;for(size_t i=0;i<site().route.size();i+=5)out.push_back(xy(site().route[i].p));return out;
    }();
    stroke(route,ink,px*(small?7:10),.8,true);
    stroke(route,small?0xeef3f5:0xbac7ce,px*(small?3.7:5),.95,true);
    if(!small)for(auto& gate:site().gates){auto pt=xy(gate.p);circle(pt.x,pt.y,px*3,ink);circle(pt.x,pt.y,px*1.65,white);}
    border(2,2,1996,1196,muted,.38,0,2*px);
}
void drawMap(Pilot& p,double x,double y,double w,Location l,bool stationPick,bool main=false){
    if(course::compact(l)&&stationPick){quarryMap(p,x,y,w,l);return;}
    if(loop::contains(l)&&stationPick){highloop::diagram(p,x,y,w);return;}
    if(works::contains(l)&&stationPick){plant::diagram(p,x,y,w);return;}
    if(apron::contains(l)&&stationPick){playground::diagram(p,x,y,w);return;}
    double scale=w/2000.,h=1200*scale;
    rect(x,y,w,h,0x19262c,.93,6);
    for(int i=1;i<10;i++)rect(x+w*i/10,y,1,h,white,.045);
    for(int i=1;i<6;i++)rect(x,y+h*i/6,w,1,white,.045);
    {Scope s(x,y,scale);mapRoads(scale,false,stationPick?p.stationWeather:Weather::Clear);}
    if(stationPick){
        for(int i=0;i<quarryFirst;i++){
            auto pos=start(stations[i].loc).p;
            double X=x+scale*pos.x,Y=y+h-scale*pos.y;
            circle(X,Y,5,ink);circle(X,Y,3.5,white);
            p.hit(X-8,Y-7,16,14,Click::Place,i);
        }
    }
    if(!main){
        if(stationPick){
            double a=x+scale*860,b=y+h-scale*187;
            border(a-130*scale,b-151*scale,260*scale,302*scale,ice,.87,5,1.6);
            rect(a-36,b-12,72,24,ink,.95,4);text("Quarry",a,b,14.2,ice,Bold,.5);
            p.hit(a-130*scale,b-151*scale,260*scale,302*scale,Click::Place,p.lastQuarry);
            double bx=x+(builder::begin+builder::end)*.5*scale,by=y+h-builder::center*scale;
            rect(bx-31,by-11,62,22,ink,.96,4);
            border(bx-31,by-11,62,22,ice,.87,4,1.3);
            text("Build",bx,by,13.7,ice,Bold,.5);
            p.hit(bx-32,by-12,64,24,Click::Place,buildFirst);
            double ax=x+435*scale,ay=y+h-140*scale;
            border(ax-245*scale,ay-20*scale,490*scale,40*scale,amber,.86,4,1.45);
            rect(ax-40,ay-12,80,24,ink,.95,4);text("Apron",ax,ay,14.2,amber,Bold,.5);
            p.hit(ax-245*scale,ay-13,490*scale,26,Click::Place,p.lastApron);
            double lx=x+1580*scale,ly=y+h-475*scale;
            border(lx-106*scale,ly-13,212*scale,26,amber,.93,4,1.5);
            rect(lx-31,ly-11,62,22,ink,.96,4);text("Loop",lx,ly,13.7,amber,Bold,.5);
            p.hit(lx-33,ly-13,66,26,Click::Place,p.lastLoop);
            double nx=x+alpine::gate*scale;
            rect(nx-61.,y-13.,122.,26.,ink,.98,5.);
            border(nx-61.,y-13.,122.,26.,ice,.83,5.,1.4);
            polygon({{nx-50.,y+4.},{nx-45.,y-6.},{nx-40.,y+4.},{nx-45.,y+2.}},ice);
            text("North Pass",nx+8.,y,14.,ice,Bold,.5);
            p.hit(nx-62.,y-14.,124.,28.,Click::Place,p.lastNorth);
            double wx=x+1036*scale,wy=y+h-180*scale;
            rect(wx-11,wy-23,22,46,ink,.98,4);
            border(wx-11,wy-23,22,46,ice,.92,4,1.6);
            text("W",wx,wy,14.,ice,Bold,.5);
            p.hit(wx-12,wy-24,24,48,Click::Place,p.lastWorks);
        }
        for(int i=1;i<=6;i++){
            auto q=zones[i];double X=x+q.x*scale,Y=y+h-q.y*scale;
            if(i==1){X+=w*.18;Y+=3;}
            string label=string(1,'A'+i-1)+"   "+zoneNames[i];
            rect(X-60,Y-13,120,26,ink,.84,4);
            text(label,X,Y,14,pale,Bold,.5);
        }
    }
    if(!main){
        for(int j:{0,1}){
            double bx=x+(j?.909:.536)*w;
            double by=y+(j?.698:.245)*h;
            rect(bx-44,by-11,88,22,ink,.88,4);
            text(j?"H   Docks":"G   Jumps",bx,by,13.3,pale,Bold,.5);
            if(stationPick)p.hit(bx-44,by-11,88,22,Click::Place,stationIndex(j?Location::Dock:Location::Flight));
        }
    }
    auto pos=approachLine::approach(l,stationPick?p.selectedCM():0).p;
    double X=x+scale*pos.x,Y=y+h-scale*pos.y;
    V pin{X,Y,-start(l).yaw};
    if(p.savePin)p.mapPin=pin;
    else p.drawPin(pin);
    fine("N",x+w-21,y+26,white,.5,12);stroke({{x+w-21,y+39},{x+w-21,y+54}},white,1.5);
}
void laneGuide(Pilot& p,double x,double y,double w,Location l){
    Setup setup=p.game.setup;
    setup.road.weather=p.stationWeather;
    double speed=p.flying?(p.entrySpeed()?p.entrySpeed()/3.6:start(l).flying):0.;
    p.preview.read(setup,l,p.selectedCM(),speed);
    const bool wet=setup.road.weather==Weather::Downpour;
    const double lead=min(144.,w*.223),span=(w-lead-15.)*.5,cell=(span-30.)/3.;
    text(wet?"Water, mm":"Front tread",x,y+21,16,white,Bold);
    text("At launch",x,y+43,14,muted,Medium);
    for(int i=0;i<2;++i){
        double xx=x+lead+i*(span+15.);
        text(i?"R":"L",xx+10.,y+33,17,pale,Bold,.5);
        for(int col=0;col<3;++col){
            auto& b=p.preview.front[i][col];
            auto surface=b.surface;
            auto shade=surface==Surface::Polish?0x9caec9:landColor(surface);
            double center=xx+27.+cell*(col+.5);
            rect(center-cell*.5+2,y+14,cell-4,38,white,.07,5);
            rect(center-cell*.5+4,y+14,cell-8,6,shade,1.,2);
            text(wet?fmt("%.2f",b.waterMM()):patch::surfaces[int(surface)],center,y+35,15,white,
                 wet?Digits:Medium,.5,0,1,cell-9);
        }
    }
}
void routeSheet(Pilot& p){
    auto& nav=p.navigator;
    auto& trip=nav.preview;
    auto& route=trip.route;
    auto& car=p.game.car;
    auto& state=car.state;
    auto loc=trip.field->place;
    bool pad=p.padHints(),valid=trip.valid();
    double W=p.width,H=p.height,base=H*.5-265.;
    constexpr double leftEdge=60.;
    double tw=min(445.,W*.312),mx=leftEdge+tw+54,mw=min(W-mx-60.,(H-353.)/.60),mh=mw*.6;
    double my=H*.5-.5*mh+5.;
    mx+=(W-mx-60.-mw)*.5;
    fine("FREE DRIVE    /    NAVIGATION",leftEdge,base-6.,ice);
    text(start(loc).label,leftEdge-2,base+49,38,white,Bold,0,-1.2,1.,tw);
    text(valid?fmt("%.0f m",route.length()):"No approach",leftEdge,base+104,27.,valid?ice:amber,Digits);
    rect(leftEdge,base+144,tw,1,white,.16);
    fine("KEEP THIS CAR",leftEdge,base+178);
    auto value=[&](int i,string name,string str,RGB color=white){
        double y=base+218.+i*37.;
        text(name,leftEdge,y,19,muted,Medium);
        text(str,leftEdge+tw,y,19,color,Digits,1);
    };
    value(0,"Charge",fmt("%.1f%%",state.ev.soc*100.));
    value(1,"Damage",fmt("%.1f%%",car.damage()*100.),car.damage()>.05?amber:white);
    value(2,"Weather",weather::name(car.spec.road.weather));
    rect(leftEdge,base+327.,tw,1,white,.16);
    double top=base+370.;
    string a="Follow the line on the map in your current drive.";
    string b="Starts, scores and setup stay as they are.";
    string c="Use Drive on the station page for a fresh start.";
    if(!valid){
        a="There is no clear line from here.";
        b="Drive away from the obstacle or return to";
        c="open pavement, then try setting a route again.";
    }else if(loc==Location::Custom){
        b="The lane stays as it is in this drive.";
        c="Use Drive lane to load the editor setup.";
    }else if(apron::contains(loc)||loop::contains(loc)||works::contains(loc)){
        b="Arriving will leave the score as it is.";
        c="Choose Drive on the station page to compete.";
    }
    for(auto& line:{a,b,c}){
        text(line,leftEdge,top,17.,pale,Medium,0,-.08,1,tw);top+=28.;
    }
    rect(leftEdge,base+469,tw,52,white,.08,7);
    keycap(pad?"Y":"R",leftEdge+12,base+495.,43);
    text("Road arrows",leftEdge+72,base+495.,18.5,pale,Bold);
    text(trip.marks?"On":"Off",leftEdge+tw-21.,base+495.,18.5,trip.marks?ice:dim,Bold,1);
    p.hit(leftEdge,base+469,tw,52,Click::KeyAction,int(Key::Reset));
    V here=(car.frame()*V{1.37,0.,0.}).flat(),goal=trip.field->goal;
    V lo=goal,hi=goal;
    auto include=[&](V a){
        lo.x=min(lo.x,a.x);lo.y=min(lo.y,a.y);hi.x=max(hi.x,a.x);hi.y=max(hi.y,a.y);
    };
    include(here);for(auto pt:route.line)include(pt);
    bool north=hi.y>1200.||alpine::contains(loc);
    double span=north?max(420.,max(hi.y-lo.y,(hi.x-lo.x)/.6)*1.12+118.):
                      clamp(max(hi.x-lo.x,(hi.y-lo.y)/.6)*1.25+128.,360.,2000.);
    double xmin=north?0.:clamp((hi.x+lo.x-span)*.5,0.,2000.-span);
    double ymax=north?0.:clamp((hi.y+lo.y+span*.6)*.5,span*.6,1200.);
    double scale=mw/span;
    auto pixel=[&](V point){
        if(!north)return V{mx+scale*(point.x-xmin),my+scale*(ymax-point.y)};
        V delta=point-(hi+lo)*.5;
        return V{mx+mw*.5+scale*delta.y,my+mh*.5+scale*delta.x};
    };
    fine("YOUR ROUTE",mx,my-30,white);
    double barLength=scale<.62?200.:scale<1.6?75.:40.;
    double meter=barLength*scale;
    text(fmt("%.0f m",barLength),mx+mw-meter-14,my-30,15,pale,Digits,1.);
    stroke({{mx+mw-meter,my-35.},{mx+mw-meter,my-30.},{mx+mw-meter+meter,my-30.},{mx+mw-meter+meter,my-35.}},white,1.9);
    rect(mx,my,mw,mh,0x1b2c2d,1.,6);
    {
        Scope clip;
        CGContextClipToRect(ctx(),CGRectMake(mx,my,mw,mh));
        {
            V origin=pixel({0.,1200.});
            Scope view(origin.x,origin.y,scale);
            if(north){
                CGContextRotateCTM(ctx(),pi*.5);
                passview::relief(scale,car.spec.road.weather);
            }
            mapRoads(scale,false,car.spec.road.weather);
        }
        if(!north){
            for(double x=0;x<=2000.;x+=100.)rect(pixel({x,0.}).x,my,1.,mh,white,.05);
            for(double y=0;y<=1200.;y+=100.)rect(mx,pixel({0.,y}).y,mw,1.,white,.05);
        }
        if(valid){
            std::vector<V> points;
            for(auto pt:route.line)points.push_back(pixel(pt));
            stroke(points,ink,10.,.94);stroke(points,ice,5.2);
            for(double d=60./scale;d<route.length()-31./scale;d+=73./scale){
                V a=pixel(route.at(d)),v=unit(a-pixel(route.at(d+1.)));
                stroke({a-v*6.+left(v)*5.,a+v*2.,a-v*6.-left(v)*5.},ink,5.);
                stroke({a-v*6.+left(v)*5.,a+v*2.,a-v*6.-left(v)*5.},white,2.1);
            }
        }
    }
    V to=pixel(goal),at=pixel(here);
    for(int i=0;i<2;++i){
        V q=i?at:to;
        circle(q.x,q.y,15.,ink);
        if(i){
            V d=heading((north?pi*.5:0.)-angle(car.frame().r.a));
            polygon({q+d*12.,q-d*9.+left(d)*8.,q-d*5.,q-d*9.-left(d)*8.},accent);
        }else{circle(q.x,q.y,11.,ice);circle(q.x,q.y,6.,ink);}
    }
    border(mx,my,mw,mh,white,.17,6);
    double y=my+mh+31.;
    circle(mx+7,y,5,accent);text("You",mx+23,y,17,white,Medium);
    circle(mx+112,y,6,ice);circle(mx+112,y,3,ink);
    text("Destination",mx+128,y,17,white,Medium);
    text(north?"North to the right":"North up",mx+mw,y,16,muted,Medium,1.);
    double foot=H-82;
    rect(60,foot-60,W-120,1,white,.16);
    if(nav.active()){
        keycap(pad?"X":"SPACE",60,foot,pad?42:66);
        text("Clear current route",pad?115:140,foot,19,white,Bold);
        p.hit(55,foot-27.,304,54,Click::KeyAction,int(Key::Space));
    }
    if(valid){
        string key=pad?"A":"RETURN";
        button(p,key+"     "+(p.origin==Screen::Pause?"Set route":"Follow route"),W-390,foot-30,330,60,Click::KeyAction,int(Key::Accept));
    }
}
void stationMenu(Pilot& p){
    surface(p);
    if(p.navigator.planning){routeSheet(p);return;}
    double W=p.width,H=p.height,x=60;

    double y=H*.5-239;int n=13;
    bool compact=course::compact(stations[p.station].loc);
    bool games=p.area()==2,arch=p.loopMenu(),bridges=p.worksMenu();
    bool north=p.passMenu();
    int base=north?northFirst:bridges?worksFirst:arch?loopFirst:games?apronFirst:compact?quarryFirst:0;
    int count=north?stationCount-northFirst:bridges?works::count:arch?loop::count:games?apron::count:compact?apronFirst-base:quarryFirst;
    n=min(n,count);
    int first=clamp(p.station-n/2,base,base+count-n);
    double dx=clamp((W-553.)/areas,100.,146.),tx=max(295.,W*.5-.5*areas*dx);
    for(int j=0;j<areas;j++){
        bool selected=p.area()==j;
        double bx=tx+dx*j,a=dx-7.;
        if(selected){rect(bx,31,a,49,white,.09,7);rect(bx+11,92,a-22,3,accent);}
        text(std::array{"Full site","The Quarry","The Apron","High Loop","The Works","Build","North Pass"}[j],bx+a*.5,55,dx<130.?16:18,selected?white:dim,Bold,.5);
        if(!selected)p.hit(bx,27,a,61,Click::Place,p.areaStart(j));
    }
    keycap(p.padHints()?"LB  RB":"TAB",tx+areas*dx+12,55,p.padHints()?64:51);
    if(p.building()){p.editor.draw(p);return;}
    double tw=min(432.,W*.315),step=north?43.:p.packageMenu()?53.:games?48.:43.;
    for(int i=0;i<n;i++){
        int id=i+first;auto s=stations[id];bool sel=id==p.station;
        double top=y+i*step;
        if(sel)rect(x,top,tw,39,accent,1,6);
        else if(i%2==0)rect(x,top,tw,39,white,.032,5);
        text(s.zone,x+21,top+19,14,sel?white:dim,Bold,.5);
        text(siteName(s.loc,p.stationWeather),x+49,top+19,18.3,sel?white:pale,sel?Bold:Medium);
        if(games||arch||bridges){
            int marks=bridges?p.game.machinery.best[id-base].medals(id-base):arch?p.game.loops.best[id-base].medals(id-base):p.game.arcade.best[id-base].medals(id-base);
            for(int j=0;j<3;j++)circle(x+tw-84+17*j,top+19,5.1,
                j<marks?(sel?white:std::array<RGB,3>{0xe9995f,0xc0d5df,0xffcf53}[j]):white,j<marks?1.:.22);
        }
        if(sel)arrow(x+tw-23,top+19,1,1,white);
        // Keep the list static while the mouse travels along it.
        p.hit(x,top,tw,step,Click::Place,id);
    }
    if(north)passview::summary(p,x,y+n*step+10,tw);
    else if(bridges)plant::results(p,x,y+n*step+6,tw);
    else if(arch)highloop::results(p,x,y+n*step+6,tw);
    else if(games)playground::results(p,x,y+n*step+6,tw);
    else{
        rect(x+tw+13,y,3,n*step-4,white,.1,1);
        rect(x+tw+13,y+(n*step-4)*(first-base)/count,3,(n*step-4)*n/count,white,.67,1);
    }
    if(north){
        const double top=y+557;
        rect(x,top,tw,43,ice,.13,7);
        border(x,top,tw,43,ice,.42,7);
        keycap(p.padHints()?"RS ↕":"G",x+13,top+21,59);
        text(p.passBook?"Road map":"Sectors & records",x+85,top+21,18,ice,Bold);
        arrow(x+tw-23,top+21,p.passBook?-1:1,.86,ice);
        p.hit(x,top,tw,43,Click::KeyAction,int(Key::Reverse));
    }else if(games||arch||bridges){
        const double top=y+557;
        rect(x,top,tw,43,0xffce73,.155,7);
        border(x,top,tw,43,0xffce73,.4,7);
        keycap(p.padHints()?"RS ↕":"G",x+13,top+21,59);
        text(GoldView::scoredStation(p)?"Compare with gold":"Watch gold",x+85,top+21,18,0xffce73,Bold);
        arrow(x+tw-23,top+21,1,.86,0xffce73);
        p.hit(x,top,tw,43,Click::KeyAction,int(Key::Reverse));
    }
    auto& s=stations[p.station];auto m=start(s.loc);
    double w=min((H-434)/.60,W-tw-215),mx=(x+tw+W-w)*.5+10,my=H*.5-242;
    if(w<540)w=540;
    text("Test areas",x,y-68,39,white,Bold,0,-1.35,1,tw-188.);
    fine(fmt("START  %02d   /   %02d",p.station+1-base,count),x,y-31,dim,0,12);
    {
        double width=min(218.,tw*.51),left=x+tw-width,top=y-89;
        bool edit=p.stationWeather!=p.game.setup.road.weather;
        rect(left,top,width,66,edit?ice:white,edit?.12:.07,8);
        keycap(p.padHints()?"RS ↔":"S  W",left+12,top+18,57);
        fine(p.oneDrive()?"THIS RUN":"WEATHER",left+80,top+18,edit?ice:dim,0,11);
        arrow(left+21,top+45,-1,.78,pale);arrow(left+width-21,top+45,1,.78,pale);
        text(weather::name(p.stationWeather),left+width*.5,top+45,17.5,edit?ice:white,Bold,.5,0.,1.,width-56);
        p.hit(left,top,width*.5,66,Click::KeyAction,int(Key::S));
        p.hit(left+width*.5,top,width*.5,66,Click::KeyAction,int(Key::W));
    }
    text(siteName(s.loc,p.stationWeather),mx,my-40,29,white,Bold,0,-.75,1.,p.packageMenu()?w-350.:p.lineMenu()?w-317.:0.);
    if(p.packageMenu()){
        double u=mx+w-336;
        rect(u,my-63,336,48,white,.088,7);
        keycap(p.padHints()?"LS  ↔":"A  D",u+12,my-39,61);
        arrow(u+97,my-39,-1,.91,white);arrow(u+310,my-39,1,.91,white);
        auto kit=p.trialKit().value_or(p.game.setup.load.kit);
        string label=fmt("%s%s  %+d mm",p.loopChoice==3?"My ":"",kit.tune().name,kit.height());
        text(label,u+204,my-39,17.4,p.loopChoice?ice:white,Digits,.5,0,1,178);
        p.hit(u+77,my-63,127,48,Click::KeyAction,int(Key::A));
        p.hit(u+204,my-63,132,48,Click::KeyAction,int(Key::D));
    }else if(p.lineMenu()){
        double u=mx+w-304;
        rect(u,my-63,304,48,white,.088,7);
        keycap(p.padHints()?"LS  ↔":"A  D",u+10,my-39,61);
        text("Line",u+81,my-39,16.5,muted,Medium);
        arrow(u+136,my-39,-1,.91,white);arrow(u+283,my-39,1,.91,white);
        int cm=p.selectedCM();
        const auto label=s.loc==Location::Dock?(cm>0?"Left stack":cm<0?"Right stack":"Slalom"):
            cm?fmt("%d cm %s",abs(cm),cm>0?"left":"right"):"Centered";
        text(label,u+210,my-39,17.6,cm?ice:white,Digits,.5,0.,1.,118);
        p.hit(u+112,my-63,98,48,Click::KeyAction,int(Key::A));
        p.hit(u+210,my-63,94,48,Click::KeyAction,int(Key::D));
    }else if(p.curbStation()){
        double u=mx+w-359;
        rect(u,my-63,359,48,white,.088,7);
        keycap(p.padHints()?"LS  ↔":"A  D",u+12,my-39,61);
        text("Height",u+85,my-39,17,muted,Medium);
        arrow(u+181,my-39,-1,.91,white);arrow(u+334,my-39,1,.91,white);
        text(p.insertMM?fmt("%d mm",p.insertMM):"Flush",u+257,my-39,20,p.insertMM==97?white:ice,Digits,.5);
        p.hit(u+155,my-63,102,48,Click::KeyAction,int(Key::A));
        p.hit(u+257,my-63,102,48,Click::KeyAction,int(Key::D));
    }else if(p.canAim()){
        double u=mx+w-352;
        rect(u,my-63,352,48,white,.088,7);
        keycap(p.padHints()?"LS  ↔":"A  D",u+12,my-39,61);
        text("Aim",u+89,my-39,17,muted,Medium);
        arrow(u+146,my-39,-1,.91,white);arrow(u+329,my-39,1,.91,white);
        int step=p.shotAngle();
        text(step?fmt("%.2f°   %s",abs(step)*.25,step>0?"left":"right"):"Straight",u+237,my-39,18.3,step?ice:white,Digits,.5);
        p.hit(u+125,my-63,113,48,Click::KeyAction,int(Key::A));
        p.hit(u+238,my-63,114,48,Click::KeyAction,int(Key::D));
    }else fine(north?"NORTH PASS":games?"490 × 40 M":compact?"264 × 317 M":"2.0 × 1.2 KM",mx+w,my-38,muted,1);
    if(north&&p.passBook)passview::sheet(p,mx,my,w);
    else if(north)passview::chart(p,mx,my,w,w*.6,mapRoads);
    else drawMap(p,mx,my,w,s.loc,true);
    double bottom=my+w*.6;
    auto tip=p.curbStation()?"Roll straight across the edge. In replay, try What if? to change its height.":s.tip;
    if(p.stationWeather>=Weather::Snow&&(s.loc==Location::Split||s.loc==Location::Straight||s.loc==Location::Wet))
        tip=p.stationWeather==Weather::Snow?"Packed snow across the lane. Try the same stop in freezing fog.":"The lane is all ice. Use the distance boards to measure the stop.";
    if((p.stationWeather==Weather::Rain||p.stationWeather==Weather::Downpour)&&s.loc==Location::Split)
        tip="The left tires run on polished paving. Watch the difference in brake pressure.";
    if(p.stationWeather==Weather::Downpour&&s.loc==Location::Wet)
        tip="Aim for a shallow line. Check film depth in the contact panel or the replay graphs.";
    if(p.stationWeather==Weather::Downpour&&s.loc==Location::Straight)
        tip="Roll at 100 km/h. The left tires reach deep water first. Brake and check the water graph.";
    if(p.stationWeather==Weather::Frost&&arch)
        tip="Ice on the entire loop. Coast from a rolling start and use small corrections.";
    if(p.selectedCM()){
        if(s.loc==Location::Pole)tip=p.selectedCM()>0?"The pole is now right of center. Compare the hit with a centered run.":"The pole is now left of center. Compare the hit with a centered run.";
        else if(compact)tip="The profiles follow your new line. Check which wheel unloads first.";
        else if(s.loc!=Location::Wet&&s.loc!=Location::Straight)tip="Coast without steering. In What if? run the same inputs on a different line.";
    }
    if(s.loc==Location::Dock)tip=p.selectedCM()?
        "Coast into the tire stack. In Replay, open What if? to bolt it to the ground.":
        "Weave between the containers, or change Line to hit a tire stack.";
    if(s.loc==Location::Split||s.loc==Location::SplitGrade||
       (p.stationWeather==Weather::Downpour&&(s.loc==Location::Straight||s.loc==Location::Wet)))
        laneGuide(p,mx,bottom,w,s.loc);
    else if(north){
        if(p.trailMenu()){
            if(p.passBook)tip="Stay within the gravel. Bottoming out costs speed but the clock keeps running.";
            else if(p.stationWeather==Weather::Snow)tip="Try Winter tires with limited slip on both axles for the rocky climb.";
            else if(p.stationWeather==Weather::Frost)tip="Bedrock freezes to ice. Try studded tires and carry speed uphill.";
            else if(p.stationWeather!=Weather::Clear)tip="Rain turns gravel into mud. Try Trail tires and Raised suspension.";
        }else if(p.passBook)tip=p.stationWeather==Weather::Frost?
            "Set a distance record before you stop, hit something or leave the road.":
            "Cross the lines in order. A collision, shortcut or U-turn ends the attempt.";
        else if(p.stationWeather==Weather::Frost)tip="The road is ice. Carry speed uphill. Start braking well before a bend.";
        else tip="Cross the checkerboard to start the clock. Stop anywhere to explore.";
        text(tip,mx,bottom+34,18,pale,Medium,0,-.18,1,w);
    }
    else text(tip,mx,bottom+34,18,pale,Medium,0,-.18,1,w);
    double bw=(w-20)*.50;
    if(p.fixedStart()){
        rect(mx,bottom+70,bw,55,white,.06,7);
        text("Standing start",mx+bw*.5,bottom+97.5,18,pale,Bold,.5);
    }else{
    rect(mx,bottom+70,bw,55,white,.12,7);arrow(mx+22,bottom+97.5,-1,1,muted);arrow(mx+bw-22,bottom+97.5,1,1,muted);
    std::string approach=p.entrySpeed()?fmt("Custom   %d km/h",p.entrySpeed()):
        p.flying?fmt("Rolling   %.0f km/h",m.flying*3.6):"Standing start";
    text(approach,mx+bw*.5,bottom+97.5,18,p.entrySpeed()?ice:white,Bold,.5,0,1,bw-88);
    p.hit(mx+44,bottom+70,bw-88,55,Click::Toggle);
    p.hit(mx,bottom+70,44,55,Click::KeyAction,int(Key::Left));
    p.hit(mx+bw-44,bottom+70,44,55,Click::KeyAction,int(Key::Right));
    }
    if(p.navigator.available(p)){
        double startX=mx+bw+20,navW=clamp(bw*.455,110.,168.);
        rect(startX,bottom+70,navW,55,ice,.165,7);
        text(p.padHints()?"OPTIONS   Route":"O    Route",startX+.5*navW,bottom+97.5,16.,ice,Bold,.5,-.4,1.,navW-12.);
        p.hit(startX,bottom+70,navW,55,Click::KeyAction,int(Key::Options));
        button(p,p.applyStation()?"Apply":"Drive",startX+navW+10,bottom+70,bw-navW-10,55,Click::Launch);
    }else button(p,p.applyStation()?"Apply and drive":"Drive",mx+bw+20,bottom+70,bw,55,Click::Launch);
    bool pad=p.padHints();
    double k=hint("↑ ↓","Station",x,H-54,46);
    if(!p.fixedStart()){
    k=hint("← →","5 km/h",k,H-54,46);
    k=hint(pad?"LT  RT":",  .","1 km/h",k,H-54,pad?65:46);
    k=hint(pad?"X":"SPACE","Start type",k,H-54,pad?35:63);
    }else k=hint(pad?"LS ↔":"A  D","Suspension",k,H-54,62);
    k=hint(pad?"Y":"R","Suggested",k,H-54,35);
    auto options=p.game.flags^p.stationChanges;
    for(int i=0;i<2;++i){
        int bit=i?Controls::NoTC:Controls::NoABS;
        double a=k;
        const char* key=pad?(i?"R3":"L3"):(i?"2":"1");
        string label=string(i?"TC":"ABS")+((options&bit)?" off":" on");
        k=hint(key,label,k,H-54,38);
        if(p.stationChanges&bit)rect(a+46,H-40,k-a-70,2,accent);
        p.hit(a-6,H-76,k-a-6,44,Click::KeyAction,int(i?Key::Two:Key::One));
    }
    hint(pad?"A":"RETURN",p.applyStation()?"Apply and drive":"Drive",k,H-54,pad?33:76);
}

void challengeMenu(Pilot& p){
    static_assert(eventCount==series::perPage);
    surface(p);double W=p.width,H=p.height,x=60;
    double right=W-60;
    bool days=p.showDays;
    text(days?"Test days":"Challenges",x,145,44,white,Bold,0,-1.5);
    bool pad=p.padHints();
    double toggle=337;
    rect(toggle,122,222,46,ice,.115,7);
    double q=keycap(pad?"X":"SPACE",toggle+10,145,pad?34:66);
    text(days?"Single tests":"Test days",q+12,145,18,ice,Bold);
    p.hit(toggle,122,222,46,Click::Toggle);
    if(days){
        const auto& cal=p.game.calendar;
        text(fmt("%d / %d complete",cal.complete(),pg::days::count),right-222,145,18,muted,Medium,1);
        text(fmt("%d / %d medals",cal.medals(),3*pg::days::count*pg::days::stages),right,145,21,ice,Bold,1);
        rect(right-202,131,1,29,white,.24);
        text("Keep the same car for five tests. Heat, wear, damage and battery charge carry over.",x,199,21,white,Medium,0,-.4,1,W-125);
        double tw=min(455.,W*.306),y=242,h=min(H-347.,662.),mx=x+tw+45,w=right-mx;
        trials::calendar(p,x,y,tw,h,mx,w);
        const auto& record=cal.entries[p.dayRow];
        bool saved=record.saved();
        button(p,saved?fmt("Resume at test %d",record.session.done+1):"Start test day",mx,y+h-57,saved?w-202:w,57,Click::Launch);
        if(saved)button(p,"Start over",right-189,y+h-57,189,57,Click::KeyAction,int(Key::Reset),false);
        double k=hint("↑ ↓","Test day",60,H-54,46);
        k=hint(pad?"A":"RETURN",saved?"Resume":"Start",k,H-54,pad?33:76);
        if(saved)k=hint(pad?"Y":"R","Start over",k,H-54);
        hint(pad?"X":"SPACE","Single tests",k,H-54,pad?33:66);
        text("Advance to save the next start",right,H-54,16,muted,Medium,1);
        return;
    }
    auto& j=p.game.journal;
    text(fmt("%d / %d complete",j.complete(),series::count),right-222,145,18,muted,Medium,1);
    text(fmt("%d / %d medals",j.medals(),series::count*3),right,145,21,ice,Bold,1);
    rect(right-202,131,1,29,white,.24);
    double width=(W-120)/double(series::pages+1);
    for(int k=0;k<=series::pages;++k){
        double u=x+width*k;
        bool active=p.book==k;
        if(active){
            rect(u,186,width,49,white,.081,6);
            rect(u+9,233,width-18,3,accent);
        }
        text(k?series::sections[k-1]:"Classic",u+width*.5,210,18,active?white:muted,active?Bold:Medium,.5,-.4,1,width-18);
        p.hit(u,186,width,50,Click::Tab,k);
    }
    double tw=min(455.,W*.317),y=264,h=min(H-369.,659.);
    double mx=x+tw+45,w=right-mx;
    if(p.book){
        trials::rows(p,x,y,tw,h);
        trials::card(p,mx,y,w,h-78);
    }else{
        for(int i=0;i<eventCount;i++){
            double rh=(h+11)/eventCount-11,t=y+i*(rh+11);
            bool sel=p.event==i;auto& m=events[i];
            rect(x,t,tw,rh,sel?accent:white,sel?1:.063,7);
            text(fmt("%02d",i+1),x+27,t+rh*.5,17,sel?white:dim,Digits,.5);
            text(modeName(m.mode),x+65,t+rh*.5-14,22,white,Bold,0,-.55);
            text(m.subtitle,x+65,t+rh*.5+15,16,sel?white:muted,Medium);
            arrow(x+tw-27,t+rh*.5,1,.92,sel?white:muted);
            p.hit(x,t,tw,rh,Click::Row,i);
        }
        auto& e=events[p.event];
        auto l=e.mode==Mode::Lap?Location::Loop:e.mode==Mode::Return?Location::Curb:Location::Straight;
        double mapW=min(w,(h-173.)/.6);
        drawMap(p,mx+(w-mapW)*.5,y,mapW,l,false,true);
        text(e.task,mx,y+h-140,22,white,Bold,0,-.48,1,w);
        text(e.hint,mx,y+h-104,18,muted,Medium,0,0,1,w);
    }
    double extra=p.book?min(249.,w*.47):0.;
    button(p,"Start challenge",mx,y+h-57,w-extra,57,Click::Launch);
    if(p.book)button(p,pad?"R3    Watch gold":"G    Watch gold",mx+w-extra+12,y+h-57,extra-12,57,Click::KeyAction,int(Key::Reverse),false);
    double k=hint("↑ ↓","Challenge",60,H-54,46);
    k=hint(pad?"LB  RB":"←  →","Category",k,H-54,pad?65:51);
    k=hint(pad?"A":"RETURN","Start",k,H-54,pad?33:76);
    hint(pad?"X":"SPACE","Test days",k,H-54,pad?33:66);
    if(p.book)text(fmt("%s   /   %d of 15 medals",series::sections[p.book-1],j.medals(p.book-1)),right,H-54,16,muted,Medium,1);
    else text(fmt("%d more tests across %d categories",series::count,series::pages),right,H-54,16,ice,Medium,1);
}
void paragraph(string s,double x,double y,double w,RGB tint=muted,double size=17.5){
    if(stream){
        // Keep the text in the instrument atlas over moving previews.
        // Measuring here uses exactly the glyph advances used to draw.
        while(!s.empty()){
            size_t end=s.size();
            while(end&&text(s.substr(0,end),x,y,size,tint,Regular,0,0,0)>w){
                auto blank=s.rfind(' ',end-1);
                if(blank==string::npos)break;
                end=blank;
            }
            text(s.substr(0,end),x,y+size*.61,size,tint,Regular,0,0,1,w);
            if(end==s.size())break;
            s.erase(0,end+1);y+=size*1.28;
        }
        return;
    }
    auto attrs=@{NSFontAttributeName:font(size,Regular),NSForegroundColorAttributeName:color(tint)};
    [[NSString stringWithUTF8String:s.c_str()] drawInRect:NSMakeRect(x,y,w,194) withAttributes:attrs];
}
void bar(double x,double y,double w,double a,RGB col,double h=6){
    rect(x,y,w,h,white,.16,h*.5);
    if(a>.001)rect(x,y,max(h,sat(a)*w),h,col,1,h*.5);
}
void gripComparison(Pilot& p,double x,double y,double w){
    using Check=touch::GripResult;
    const auto& test=p.feel.check;
    bool running=test.running(),done=test.phase==Check::Phase::Complete;
    bool failed=test.phase==Check::Phase::Interrupted;
    bool pad=p.padHints(),crisp=p.config.tactile.crisp;
    fine("GRIP TEST",x,y+20,ice);
    if(running)text(fmt("%d / %d",test.count,Check::total),x+w,y+20,18,pale,Digits,1);
    else{
        double sx=x+w-141.;
        rect(sx,y+1,141,38,slate,.98,7);
        keycap(pad?"R3":"C",sx+9,y+20,39);
        text(crisp?"Crisp":"Classic",sx+61,y+20,16,crisp?ice:white,Bold);
        p.hit(sx,y+1,141,38,Click::KeyAction,int(Key::Camera));
    }
    if(done){
        text("Grip motion",x,y+69,29,white,Bold,0,-.55);
        text("Initial hit and remaining vibration in milli-g RMS",x,y+107,16,muted,Medium,0,0,1,w);
        double hi=1.;
        for(auto& hand:test.hands)for(auto& r:hand.profile)hi=max({hi,r.initial,r.tail});
        for(int i=0;i<2;i++){
            auto& hand=test.hands[i];
            double top=y+151+i*113;
            text(i?"Right":"Left",x,top,17,pale,Bold);
            text(fmt("%d / %d",hand.accepted,Check::pairs),x+58,top,14,muted,Digits);
            if(!hand.usable()){
                paragraph("Too few clean pairs. Rest your hands and try again.",x,top+24,w,amber,16.);
                continue;
            }
            text("Initial",x+w*.64,top,15,muted,Medium,1);
            text("Tail",x+w,top,15,muted,Medium,1);
            for(int j=0;j<2;j++){
                double yc=top+33.+31.*j;
                auto& r=hand.profile[j];
                RGB tint=j?ice:pale;
                text(j?"Crisp":"Classic",x,yc,16,tint,Medium);
                for(int k=0;k<2;k++){
                    double value=k?r.tail:r.initial;
                    double right=x+w*(k?1.:.64),width=w*.32-54.;
                    bar(right-width-49.,yc-2.,width,value/hi,tint,4);
                    text(fmt("%.1f",value),right,yc,16,tint,Digits,1);
                }
            }
            rect(x,top+91,w,1,line,.86);
        }
        bool usable=test.hands[0].usable()||test.hands[1].usable();
        text(usable?"A lower tail means less motion after the click.":"No reliable comparison. Your profile is unchanged.",
             x,y+389,16,usable?muted:amber,Medium,0,0,1,w);
    }else{
        text(failed?"Test interrupted":running?"Keep holding still":"Compare the clicks",x,y+79,30,white,Bold,0,-.65,1,w);
        string intro=failed?"Check the Puck connection. Release both triggers and hold the controller still.":
            running?"Leave both triggers released. The grips will alternate between Classic and Crisp.":
            "Hold the controller as you drive, with both triggers released. You'll feel 24 quiet clicks in about seven seconds.";
        paragraph(intro,x,y+114,w);
        for(int side=0;side<2;side++){
            double cy=y+221+53*side;
            text(side?"Right":"Left",x,cy,17,white,Bold);
            double span=(w-80.)/Check::pairs;
            int j=0;
            for(int i=0;i<Check::total;i+=2){
                if(touch::GripCheck::step(i).side!=side)continue;
                double start=x+80+j++*span;
                for(int k=0;k<2;k++){
                    bool hit=i+k<test.count;
                    rect(start+k*(span-6)*.5,cy-7,(span-10)*.5,14,hit?(side?ice:accent):line,hit?.96:.63,3);
                }
            }
        }
        rect(x,y+311,w,1,line,.86);
        paragraph("The controller's motion sensor measures each click. Only the results appear here. No motion recording is saved.",
                  x,y+333,w,muted,16.);
    }
    double b=floor((w-10.)*.53);
    rect(x,y+420,b,52,0x21413f,.98,8);
    double edge=keycap(pad?"X":"SPACE",x+13,y+446,pad?32:67);
    text(running?"Stop":done||failed?"Try again":"Start test",edge+14,y+446,17,white,Bold,0,0,1,x+b-edge-21.);
    p.hit(x,y+420,b,52,Click::KeyAction,int(Key::Space));
    rect(x+b+10,y+420,w-b-10,52,slate,.98,8);
    edge=keycap(pad?"L3":"M",x+b+23,y+446,38);
    text("Back",edge+14,y+446,17,white,Bold);
    p.hit(x+b+10,y+420,w-b-10,52,Click::KeyAction,int(Key::Map));
}
void hapticSetup(Pilot& p,double x,double y,double width){
    const auto& f=p.feel;
    if(f.check.open()){gripComparison(p,x,y,width);return;}
    bool test=f.test>=0;
    const auto& trial=f.trial;
    bool tires=!test&&p.cursor==touch::Tires;
    auto labelTop=trial.side>=0?(trial.complete()?"RELEASE TO RESET":tires?"TIRE TEST":"PEDAL TEST"):
                  test?(f.live?"TEST IN PROGRESS":"SIGNAL PREVIEW"):"CONTROLLER";
    fine(labelTop,x,y+20,test?ice:accent);
    // Keep this available during a pedal run, including the full tour.
    bool crisp=p.config.tactile.crisp;
    double sw=width>391?203:148,sx=x+width-sw;
    rect(sx,y+1,sw,38,slate,.98,7);
    double key=keycap(p.padHints()?"R3":"C",sx+9,y+20,p.padHints()?39:32);
    string feeling=crisp?"Crisp":"Classic";
    text(feeling+(sw>150?" feedback":""),key+10,y+20,15,crisp?ice:white,Bold,0,-.22,1,x+width-key-19);
    p.hit(sx,y+1,sw,38,Click::KeyAction,int(Key::Camera));
    string status=f.transport.empty()?"Connect a controller":f.transport;
    text(status,x,y+61,24,white,Bold,0,-.6,1,width);
    bool steam=f.steam||(!f.routes&&test);
    auto label=steam?"Trackpad":f.routes==4?"Trigger":"Front";
    auto grip=f.routes==4&&!steam?"Handle":"Grip";
    {
        double scale=min(1.,width/520.);
        Scope stage(x+width*.5,y+198,scale);
        for(int i=0;i<2;++i){
            Scope half;
            int hand=i?1:-1;
            CGContextScaleCTM(ctx(),hand,1);
            // Silhouette and shoulder, mirrored about the center.
            double trigger=sat(f.meters.pedals[i].gain);
            rect(58,-96,63,44,line,1,15);
            rect(58,-96,63,44,i?ice:accent,trigger,15);
            stroke({{102,-87},{146,-87},{166,-72}},i?ice:accent,1.3,.52+.48*trigger);
            auto body=[&]{
                auto c=ctx();
                CGContextBeginPath(c);
                CGContextMoveToPoint(c,-.4,-72);
                CGContextAddCurveToPoint(c,57,-72,100,-97,131,-61);
                CGContextAddCurveToPoint(c,155,-35,167,63,151,82);
                CGContextAddCurveToPoint(c,121,112,102,61,72,48);
                CGContextAddCurveToPoint(c,56,41,23,42,-.4,42);
            };
            body();[color(0x1d272e) setFill];CGContextFillPath(ctx());
            body();[color(0x64737e) setStroke];CGContextSetLineWidth(ctx(),1.45);CGContextStrokePath(ctx());
            double pulse=sqrt(sat(1.7*f.meters.levels[i]));
            double hit=sqrt(sat(1.7*f.meters.levels[i+2]));
            for(int j=4;j>0;j--)circle(126,53,20+6*j,accent,hit*.076);
            {
                Scope handle(126,47);
                CGContextRotateCTM(ctx(),-.34);
                rect(-14,-29,28,63,0x35434d,.9,14);
                rect(-14,-29,28,63,accent,hit,14);
                for(int j=-1;j<2;j++)rect(-8,2+j*8,16,2,pale,.28+.69*hit,1);
            }
            {
                Scope pad(65,13);
                CGContextRotateCTM(ctx(),.22);
                for(int j=2;j>0;j--)rect(-29-6*j,-24-6*j,58+12*j,48+12*j,ice,pulse*.075,10);
                rect(-29,-25,58,50,ink,1,9);
                border(-28,-24,56,48,pulse>.1?ice:line,1.,9,1.3);
                rect(-25,-21,50,42,ice,pulse*.77,6);
                for(int b=-2;b<=2;b++)for(int a=-3;a<=3;a++)circle(a*6,b*6,1,ice,.25+.75*pulse);
            }
            double lever=!i&&trial.side>=0?trial.steer:0.;
            double at=49+lever*11;
            circle(49,-40,24,ink);circle(at,-40,19,0x37434c);circle(at,-40,16,slate);
            border(at-18,-58,36,36,abs(lever)>.95?ice:muted,.28+.62*abs(lever),18);
            if(i)for(int j=0;j<4;j++){
                double a=j*pi*.5;
                circle(104+16*cos(a),-37+16*sin(a),7,dim,.74);
                circle(104+16*cos(a),-37+16*sin(a),5.5,ink);
            }else{
                rect(99,-57,12,42,dim,.6,3);rect(84,-42,42,12,dim,.6,3);
                rect(100,-56,10,40,ink,1,2);rect(85,-41,40,10,ink,1,2);
            }
            stroke({{90,10},{118,-5},{177,-5}},ice,1.2,.35+.65*pulse);
            stroke({{132,50},{168,61},{177,61}},accent,1.2,.38+.62*hit);
        }
        circle(0,-29,10,ink);circle(0,-29,4,f.live?ice:line);
        if(trial.side>=0){
            double travel=clamp(trial.rack,-1.,1.);
            bool lock=abs(travel)>.99999;
            auto color=lock?ice:pale;
            string value=lock?(travel>0.?"Left lock":"Right lock"):
                         abs(travel)<.005?"Steer to test":fmt("%s  %.0f%%",travel>0.?"L":"R",100.*abs(travel));
            text(value,0,63,15,color,Bold,.5);
            rect(-66,82,132,3,line,.96,1.5);
            if(abs(travel)>.004)rect(min(0.,-travel*66),82,abs(travel)*66,3,color,.95,1.5);
            rect(-1,79,2,9,muted,.8,1);
            circle(-trial.steer*66,83.5,4,white);
        }
        for(int i=0;i<2;i++){
            double align=i?1:0;
            double xx=i?259:-259;
            auto color=i?ice:accent;
            double travel=sat(i?p.device.power:p.device.brake);
            double tap=sat(f.meters.pedals[i].gain);
            const char* action=tires?(i?"RT   Spin":"LT   Corner"):(i?"RT   Traction":"LT   ABS");
            text(action,xx,-81,14.,tap>.05?color:white,Bold,align);
            double b=xx-78*align;
            bar(b,-65,78,test?tap:travel,color,4);
            if(tap>.02)circle((i?1.:-1.)*167,-66,3.8,color,tap);
            text(label,xx,-14,14.2,ice,Medium,align);
            text(grip,xx,52,14.2,pale,Medium,align);
            bar(b,2,78,sqrt(sat(f.meters.levels[i])),ice,4);
            bar(b,68,78,sqrt(sat(f.meters.levels[i+2])),accent,4);
        }
    }
    rect(x,y+307,width,1,line,.85);
    if(test){
        auto cue=touch::example(f.test);
        text(cue,x,y+345,24,white,Bold,0,-.4,1,width-113);
        text(fmt("%.1f / 8 s",f.test),x+width,y+345,15,muted,Mono,1);
        bar(x,y+376,width,f.test/touch::demoTime,ice);
    }else if(trial.side>=0){
        auto tint=trial.side?ice:accent;
        if(tires){
            auto status=touch::TireReadout::name(trial.condition);
            RGB color=gripColor(trial.condition);
            text(trial.side?"Ice  ·  TC off":"Dry corner",x,y+332,17,white,Bold,0,-.2,1,width*.34);
            text(status,x+width*.50,y+332,17,color,Bold,.5,-.2,1,width*.36);
            text(fmt("%.1f m/s",trial.slip),x+width,y+332,16,pale,Digits,1);
        }else{
            text(trial.side?"Ice launch":"Wet stop",x,y+332,19,white,Bold);
            text(fmt("%.0f km/h",trial.speed*3.6),x+width*.39,y+332,16,pale,Mono,.5);
            text(fmt(trial.side?"Torque cut  %.0f%%":"ABS relief  %.0f%%",100.*trial.reduction),
                 x+width,y+332,15,tint,Mono,1);
        }
        constexpr int count=touch::PedalTrial::bins;
        double dx=width/count;
        rect(x,y+390,width,1,line,.92);
        for(int i=0;i<count&&i*touch::PedalTrial::ticksPerBin<trial.ticks;i++){
            double h=trial.history[i]*37.;
            auto color=tires?gripColor(trial.grip[i]):tint;
            rect(x+i*dx,y+390-h,dx,h,color,.9);
            if(trial.pulse[i])rect(x+i*dx,y+396,dx,5,white,.90,1);
            if(trial.lock[i]){
                rect(x+i*dx,y+354,1,36,white,.48);
                arrow(x+i*dx,y+351,-trial.lock[i],.64,white);
            }
        }
        double now=(width-1)*trial.ticks/touch::PedalTrial::limit;
        rect(x+now,y+352,1.4,39,white,.82);
    }else{
        constexpr const char* guide[]={
            "Hold LT for ABS or RT for traction control. Select Tire slip to feel wheelspin with TC off or try a tightening turn.",
            "Feel the paving joints, gravel and water change as the wheels cross onto a new surface.",
            "Hold RT to spin on ice with TC off, or LT to turn. Amber marks the grip limit. Orange shows sliding. Release to reset.",
            "Feel the rack load up, touch the stop and kick back. A curb reaches the front and rear wheels in sequence.",
            "The first blow comes from the struck side. Feel the sharper ticks as mounts and glass give way.",
            "A rising tone follows the motor under power. Lift off to feel the softer pulse of regenerative braking.",
            "On a Steam Controller, each pad follows its front wheel. Keep a thumb on each pad to feel the difference.",
            "Try a light squeeze, then pull fully. Hold LT for the ABS valves or RT for a traction cut. Release to reset."
        };
        paragraph(guide[p.cursor],x,y+333,width);
    }
    string title=test?"Stop test":f.routes?"Test haptics":"Preview signals";
    bool practice=!test&&trial.side>=0;
    bool compare=!test&&!practice&&f.sensor;
    double launch=practice||compare?floor(width*.47):0.;
    double normal=width-(launch?launch+10:0.);
    rect(x,y+420,normal,52,test?0x213e3d:slate,.98,8);
    double cap=keycap(p.padHints()?"X":"SPACE",x+13,y+446,p.padHints()?32:67);
    text(title,cap+15,y+446,17,white,Bold,0,0,1,x+normal-cap-53);
    arrow(x+normal-24,y+446,1,.97,white);
    p.hit(x,y+420,normal,52,Click::KeyAction,int(Key::Space));
    if(practice||compare){
        double bx=x+width-launch;
        rect(bx,y+420,launch,52,0x21413f,.98,8);
        cap=keycap(p.padHints()?"L3":"M",bx+13,y+446,38);
        text(compare?"Grip test":trial.side?"Ice & snow":tires?"Skidpad":"Wet straight",cap+13,y+446,17,white,Bold,0,0,1,x+width-cap-52);
        arrow(x+width-24,y+446,1,.97,ice);
        p.hit(bx,y+420,launch,52,Click::KeyAction,int(Key::Map));
    }
}

void displayMeter(Pilot& p,double x,double y,bool full){
    const auto& s=p.stats;
    double w=full?241:95;
    const auto& t=p.shownTimes;
    bool show=full&&t.count>0;
    rect(x-w,y,w,show?122:full?59:30,ink,.81,6);
    text(fmt("%d fps",int((show?t.fps:1./max(.001,p.displayPeriod))+.5)),x-w+12,y+15,15,white,Digits);
    if(full){
        text(fmt("%.1f ms GPU",s.gpu),x-12,y+15,15,ice,Digits,1);
        if(p.resolution.active()){
            text(fmt("Auto %d%%",p.resolution.percent()),x-w+12,y+41,14.7,ice,Digits);
            text(fmt("%d × %d",p.scenePixels.first,p.scenePixels.second),x-12,y+41,14.7,muted,Digits,1);
        }else text(fmt("%d × %d    /    %d× MSAA",s.width,s.height,max(1,s.msaa)),x-12,y+41,14.7,muted,Digits,1);
        if(show){
            double target=1000./p.config.video.fps();
            text(fmt("P95  %.1f ms",t.p95),x-w+12,y+66,14.2,pale,Digits);
            text(fmt("Age  %.1f ms",t.medianAge),x-12,y+66,14.2,pale,Digits,1);
            for(int i=0;i<t.count;++i){
                double h=clamp(15.*t.ms[i]/target,1.,31.);
                rect(x-12-(t.count-i)*4,y+111-h,3,h,t.ms[i]>1.20*target?amber:ice,.88);
            }
            rect(x-228,y+95,216,1,white,.6);
        }
    }
}
void videoNotes(Pilot& p,double x,double y,double w){
    const auto& v=p.config.video;
    const auto& s=p.stats;
    string tip;
    if(p.page==6){
        const auto scale=fmt("%d × %d",s.width,s.height);
        switch(p.cursor){
            case 0:tip="Sets scene resolution, anti-aliasing, shadows, reflections and scenery together. The simulation always runs at 500 Hz.";break;
            case 1:tip="Renders the scene at "+scale+". Above 100% samples more detail. Instruments and menus keep their own resolution.";break;
            case 2:tip="Smooths edges on the bodywork, rails and road markings. More samples cost GPU time. The display shows the active sample count.";break;
            case 3:tip=fmt("Two %d × %d maps. Fine detail around the car and a wider shadow out to about %d m.",v.shadowSize(),v.shadowSize(),v.shadowRange());break;
            case 4:tip=fmt("Paint and glass reflect the surroundings at %d pixels per cube face. The cabin mirror is %d pixels wide.",v.envSize(),v.mirrorSize());break;
            case 5:tip="Changes how far away you see foliage, markings and course furniture. Collisions stay active at every setting.";break;
            case 6:tip="Try Moonlight for a night drive. Lighting changes the view. Grip and pavement temperature stay fixed for repeatable runs.";break;
            case 7:tip="Changes the brightness of the scene in quarter stops. The instruments stay legible in changing light.";break;
            case 8:
                if(v.quality.scale==50)tip="The scene is at minimum resolution. Raise Render scale to allow automatic adjustment.";
                else if(v.adaptive)tip=fmt("Uses GPU time to target %d fps in drives and replays. The scene can vary from %d%% to %d%%. The HUD, menus and photos stay sharp.",v.fps(),v.floorScale(),v.quality.scale);
                else tip="Keeps a fixed render scale. Select a range to let the scene adapt to GPU load during drives and replays.";
                break;
        }
    }else{
        const char* message[]={
            "Use the entire display or keep a resizable window. You can also switch with Control + Command + F.",
            "Caps the total output pixels to keep the picture sharp at your window shape. Native follows the display resolution.",
            "A target for the display. Your screen and graphics load affect the actual rate. Input and physics keep their own clocks.",
            "Soft glow around the brightest highlights. Try the blue hour lighting with the lights on.",
            "Restores local detail after scaling. Lower this if fine road textures look too harsh.",
            "A subtle falloff at the edge of the lens. The HUD is drawn after the lens effects.",
            "Detailed adds GPU time, render size and the 95th percentile of display intervals. Age is the time from frame sample to presentation.",
            "Changes the size of driving instruments and the map. Scale is limited in narrow windows to leave room for readings.",
            "Immediate shows frames as soon as possible. Timed can smooth uneven motion on fast screens at the cost of some delay. Check both with the Detailed overlay."
        };
        tip=message[p.cursor];
    }
    double h=151;
    rect(x,y-h,w,h,ink,.89,9);
    auto [label,value]=p.setting(p.cursor);
    text(label,x+23,y-h+30,20,white,Bold);
    text(value,x+w-23,y-h+30,18,ice,Medium,1,0,1,w-251);
    rect(x+23,y-h+54,w-46,1,white,.14);
    paragraph(tip,x+23,y-h+70,w-45,muted,16.75);
    string sizes=fmt("Scene  %d × %d      %d×      Output  %d × %d",s.width,s.height,max(1,s.msaa),s.displayW,s.displayH);
    rect(x,140,w,49,ink,.82,7);
    text(sizes,x+.5*w,165,15,white,Digits,.5,-.35,1,w-31);
}
void weatherNotes(Pilot& p,double x,double y,double w){
    const auto& s=p.game.setup;
    const auto sky=s.road.weather;
    const bool depth=p.cursor==Pilot::TreadRow;
    const int reference=s.load.worn?71:16;
    fine(depth?"TIRE TEST":"ROAD CONDITIONS",x,y+15,accent);
    text(depth?fmt("%.1f mm tread",s.load.tenths()*.1):weather::name(sky),x,y+61,37,white,Bold,0,-1.,1,w);
    if(depth){
        paragraph("Grooves become shallower with wear. Here is how much grip water alone takes away in a 7 mm pool.",
                  x,y+91,w,muted,16.5);
    }else{
        static constexpr const char* descriptions[]{
            "Original test surfaces. Try the straight in a downpour to see the effect of standing water.",
            "A thin film covers the pavement. Loose roads turn muddy. The ice and snow pads keep their surfaces.",
            "On level pavement, water collects in patches up to 7 mm deep. Each tire can lose grip at a different time.",
            "Snow covers the roads and banks. The ice pad and water crossing stay exposed.",
            "Ice covers the pavement and the ford. Snow settles on the grass, mud and loose roads."};
        paragraph(descriptions[int(sky)],x,y+91,w,muted,16.5);
    }
    const auto loss=[&](int tenths,double mm,double kph){
        Band b;b.depth=tenths*.0001;b.film=float(mm);
        return 76.5*b.hydro(kph/3.6,s.coldKPa/290.,s.load.tires.front);
    };
    double left=x+44,right=x+w-18,top=y+202,h=91.;
    fine(s.load.tires.matched()?"HYDROPLANING":"FRONT  /  WATER LOSS",x,y+165,pale,0,12);
    text(fmt("%.0f kPa   /   %.1f mm",s.coldKPa,s.load.tenths()*.1),x+w,y+165,16,muted,Digits,1);
    auto sx=[&](double kph){return mix(left,right,kph/200.);};
    auto sy=[&](double percent){return top+h*(1.-percent/80.);};
    for(int k:{0,40,80}){
        text(fmt("%d%%",k),left-10,sy(k),14,dim,Digits,1);
        rect(left,sy(k),right-left,1,white,.15);
    }
    for(int k:{0,50,100,150,200}){
        rect(sx(k),top,1,h,white,.13);
        text(k==100?"100 km/h":fmt("%d",k),sx(k),top+h+17,14,k==100?white:dim,Digits,.5);
    }
    rect(sx(100)-.5,top,1.5,h,white,.46);
    for(int i:{1,0}){
        int tread=i&&depth?reference:s.load.tenths();
        double mm=i&&!depth?.65:7.;
        RGB color=i?ice:accent;
        std::vector<V> points;
        for(int q=0;q<=200;q+=2)points.push_back({sx(q),sy(loss(tread,mm,q))});
        stroke(points,color,2.65);
        double value=loss(tread,mm,100.);
        circle(sx(100),sy(value),4.6,color);
        double a=x+i*(w*.5+6);
        rect(a,y+339,15,3,color);
        auto label=depth?fmt("%.1f mm",tread*.1):string(i?"Rain":"Pool");
        text(label+fmt("   %.1f%%",value),a+22,y+341,16,color,Digits,0,0,1,w*.5-29.);
    }
    rect(x,y+369,w,1,line);
    text(depth?"Downpour   /   Compare tread depths":
        sky==Weather::Clear?"Clear   /   Compare with downpour":"Compare with clear weather",x,y+394,17,pale,Medium,0,0,1,w);
    rect(x,y+426,w,52,slate,1.,7);
    hint(p.padHints()?"X":"SPACE","Brake test   ·   100 km/h",x+17,y+452,p.padHints()?33:62);
    p.hit(x,y+426,w,52,Click::KeyAction,int(Key::Space));
}
void driveNotes(Pilot& p,double x,double y,double w){
    const auto kit=p.game.setup.load.drive;
    bool motors=p.cursor==Pilot::MotorsRow;
    fine(p.setupLabel(),x,y+24,accent);
    text(kit.bits?"Experimental":"Stock drive",x+w,y+24,16,kit.bits?ice:muted,Medium,1.);
    text(motors?DriveKit::name(kit.motors()):kit.clutches()==Clutches::Open?"Open differentials":
         kit.clutches()==Clutches::Both?"Two clutches":kit.clutches()==Clutches::Rear?"Rear clutch":"Front clutch",
         x,y+76,35,white,Bold,0,-.8,1.,w);
    double cx=x+w*.34,ax=min(w*.215,102.);
    for(int j=0;j<2;j++){
        bool powered=kit.powered(j),clutch=kit.fitted(j);
        double h=y+150.+86.*j;
        RGB color=powered?ice:dim;
        rect(cx-ax,h-2.,ax*2.,4.,color,.74,2.);
        for(int s:{-1,1}){
            double tx=cx+s*ax;
            rect(tx-13,h-27,26,54,slate,1.,7.);
            rect(tx-11,h-25,22,50,color,powered?1.:.4,6.);
            for(int i=-1;i<=1;i++)rect(tx+i*5.-.7,h-22,1.4,44,ink,.65,1.);
        }
        // Keep the side gear cross-shaft separate from the inverter.
        rect(cx-26,h-15,52,30,color,1.,6.);
        rect(cx-24,h-13,48,26,ink,1.,4.);
        text(powered?"ON":"OFF",cx,h,15,color,Bold,.5);
        for(int s:{-1,1})for(int n=0;n<3;n++)
            rect(cx+s*(35.+5.*n)-1.5,h-(n==1?11:8),3,n==1?22:16,clutch?accent:line,clutch?1.:.4,1.);
        text(j?"Rear":"Front",x+w*.64,h-11,17,white,Bold);
        text(clutch?"Limited slip":"Open",x+w*.64,h+14,16,clutch?accent:muted,Medium);
    }
    rect(x,y+286,w,1,line);
    paragraph(motors?"Cut power to either motor. It still turns with the axle. The brakes replace its share of lift-off regeneration.":
        "A clutch resists the speed difference between two wheels. Try starting with ice on the left and pavement on the right.",
        x,y+308,w,muted,17);
    text(motors?"Dry straight   /   Full throttle":"Split climb   /   35% throttle",x,y+394,17,pale,Medium,0,0,1,w);
    double split=w*.56;
    rect(x,y+426,split-6,52,slate,1.,7);
    hint(p.padHints()?"X":"SPACE","Compare",x+14,y+452,p.padHints()?33:62);
    p.hit(x,y+426,split-6,52,Click::KeyAction,int(Key::Space));
    rect(x+split,y+426,w-split,52,slate,1.,7);
    hint(p.padHints()?"Y":"R","Dyno",x+split+14,y+452,33);
    p.hit(x+split,y+426,w-split,52,Click::KeyAction,int(Key::Reset));
}
void suspensionNotes(Pilot& p,double x,double y,double w){
    auto kit=p.game.setup.load.kit;
    auto c=kit.tune();
    fine(p.setupLabel(),x,y+24,accent);
    text(c.name,x,y+76,40,white,Bold,0,-1.);
    text(fmt("%+d mm",kit.height()),x+w,y+77,28,ice,Digits,1);
    text("Springs",x,y+136,16,dim,Medium);
    text("Damping",x+w*.344,y+136,16,dim,Medium);
    text("Bump stop",x+w*.68,y+136,16,dim,Medium);
    for(int i=0;i<3;i++)text(i==2?fmt("%.0f mm",c.stop*1000.):fmt("%.0f%%",100.*(i?c.damping:c.coils)),
        x+w*std::array{0.,.344,.68}[i],y+166,21,white,Digits);
    rect(x,y+199,w,1,line);
    fine("REAR TOE",x,y+233);
    text("At 100 mm compression",x+w,y+233,15,muted,Medium,1);
    for(int i=0;i<2;++i){
        Corner a;a.kit=i?kit:Suspension{};a.q=.1;
        double toe=-geometry(a,2,0.).yaw/deg;
        double sy=y+267+i*32;
        text(i?"Selected":"Road",x,sy,16,i?ice:dim,Medium);
        double ext=(w-193)*sat(abs(toe)/6.);
        rect(x+88,sy-2,w-193,4,white,.14,2);
        if(ext>1)rect(x+88,sy-2,ext,4,i?ice:dim,1,2);
        text(fmt("%+.2f°",toe),x+w,sy,17,i?ice:white,Digits,1);
    }
    paragraph(p.cursor==Pilot::TrimRow?"Trim moves the body relative to the wheel mounts. Extra clearance raises the center of mass.":
        kit.type==Package::Road?"The rear wheels turn out in deep compression. Try the same bump with longer toe links.":
        kit.type==Package::Raised?"More clearance, early bump stops and longer rear links for rough ground and heavy landings.":
        "A lower body and stiffer roll bars for smooth roads. Longer rear links reduce toe change in bumps.",
        x,y+331,w,muted,17);
    rect(x,y+426,w,52,slate,1.,7);
    hint(p.padHints()?"X":"SPACE","Suspension bench",x+17,y+452,p.padHints()?33:62);
    p.hit(x,y+426,w,52,Click::KeyAction,int(Key::Space));
}
void configMenu(Pilot& p){
    if(p.workshop.open){p.workshop.draw(p);return;}
    if(p.rollingRoad){p.rollingRoad->draw(p);return;}
    if(p.testStand){p.drawStand();return;}
    if(p.picture()&&p.fullPreview){
        double x=.5*p.width;
        auto [key,value]=p.setting(p.cursor);
        rect(x-243,34,486,72,ink,.89,8);
        text(key,x-216,70,19,white,Bold);
        text(value,x+114,70,19,ice,Digits,.5,-.29,1,180);
        arrow(x+9,70,-1,1.,muted);arrow(x+220,70,1,1.,muted);
        p.hit(x-242,34,270,72,Click::Minus,p.cursor);
        p.hit(x+28,34,215,72,Click::Plus,p.cursor);
        rect(x-130,p.height-79,260,50,ink,.91,9);
        hint(p.padHints()?"X":"SPACE","Back to setup",x-93,p.height-54,p.padHints()?33:63);
        p.hit(x-130,p.height-79,260,50,Click::KeyAction,int(Key::Space));
        if(p.config.video.monitor)displayMeter(p,p.width-42,46,p.config.video.monitor==2);
        return;
    }
    surface(p);
    double W=p.width,H=p.height;
    text("Setup",60,150,46,white,Bold,0,-1.5);
    double x=60,y=H*.5-236,tw=min(W*.53,817.);
    double cw=tw/Pilot::tabs;
    for(int i=0;i<Pilot::tabs;i++){
        bool sel=i==p.page;
        text(std::array{"Car","Assists","Input","Haptics","View","Sound","Graphics","Display"}[i],x+cw*(i+.5),y+17,17.5,sel?white:dim,Bold,.5,-.4,1,cw-12);
        rect(x+cw*i,y+42,cw-2,sel?3:1.,sel?accent:line);
        p.hit(x+cw*i,y-6,cw,53,Click::Tab,i);
    }
    y+=66;
    for(int i=0;i<p.rowCount();i++){
        auto [key,value]=p.setting(i);
        double step=p.page==0?38.:(p.page==1||p.page==4)?49.:p.page==7?54.:61.,h=step-(p.page==0?4.:7.),t=y+i*step,mid=t+.5*h;
        bool sel=p.cursor==i;
        rect(x,t,tw,h,white,sel?.96:.045,6);
        RGB tint=sel?ink:pale;
        text(key,x+21,mid,18,tint,sel?Bold:Medium);
        text(value,x+tw-153,mid,18,tint,Digits,.5);
        arrow(x+tw-274,mid,-1,.87,tint);
        arrow(x+tw-28,mid,1,.87,tint);
        p.hit(x,t,tw,h,Click::Plus,i);
        p.hit(x+tw-305,t,64,h,Click::Minus,i);
    }
    double dx=x+tw+74,w=W-dx-70;
    auto& g=p.game;
    if(p.waterRow())weatherNotes(p,dx,y,w);
    else if(p.tireRow())p.workshop.notes(p,dx,y,w);
    else if(p.kitRow())suspensionNotes(p,dx,y,w);
    else if(p.page==0){
        auto mass=ledger(g.setup.load);
        fine(p.setupLabel(),dx,y+24,accent);
        text(fmt("%.0f kg",mass.kg+4*spec::wheelMass),dx,y+84,53,white,Bold,0,-1.7);
        text("With driver and payload",dx,y+134,18,muted,Medium);
        rect(dx,y+174,w,1,line);
        swatches(p,dx+18,y+231);
        text(finishes[p.config.paint].name,dx,y+289,24,white,Bold);
        paragraph(p.fixedCar()?"This event supplies its own car. Your settings are saved for free drive.":
            "Changes apply immediately. Resume where you left off. Replay keeps each change at the moment you made it.",dx,y+334,w);
    }else if(p.drivetrainRow()){
        driveNotes(p,dx,y,w);
    }else if(p.page==1){
        fine("DRIVE SYSTEMS",dx,y+24,accent);
        text("Driver assists",dx,y+83,32,white,Bold,0,-.75);
        constexpr const char* help[]={
            "Limits axle torque when the driven tires are spinning faster than the road.",
            "Compares measured yaw with steering demand and applies individual wheel brakes.",
            "Releases and reapplies brake pressure when a wheel starts to lock.",
            "Keeps brake pressure at a standstill. Select a direction and press the accelerator to pull away.",
            "Regeneration slows the car when you lift. Coast removes lift-off braking. Brake input still blends the motors and discs.",
            "Chill softens the accelerator response and reduces peak torque.",
            "Adds small, repeatable disturbances to the wheel-speed estimate.",
            "","",
            "Reset all car parameters and assists to the standard configuration. Input calibration and display settings are retained."
        };
        paragraph(help[p.cursor],dx,y+137,w);
        fine("CURRENT",dx,y+328);
        text(g.flags&Controls::Raw?"Direct input":"Shaped input",dx,y+372,24,white,Bold);
        text(g.flags&Controls::Chill?"Chill":"Standard",dx,y+415,18,muted,Medium);
    }else if(p.page==2){
        fine("LIVE INPUT",dx,y+24,accent);
        text(p.controller.empty()?"Keyboard":p.controller,dx,y+79,28,white,Bold,0,-.65,1,w);
        for(int i=0;i<3;i++){
            double t=y+142+i*68;
            text(std::array{"Steering","Accelerator","Brake"}[i],dx,t,16,muted,Medium);
            double f=i==0?p.device.steer:i==1?p.device.power:p.device.brake;
            text(fmt("%+.2f",f),dx+w,t,16,white,Mono,1);
            if(i==0){bar(dx,t+20,w,0,white);rect(dx+w*(.5-sat((f+1)*.5)+.5)-3,t+14,6,18,white,1,2);}
            else bar(dx,t+20,w,f,i==1?ice:red);
        }
        if(!p.calibrating&&p.cursor==5){
            constexpr const char* source[]={
                "Centered reads the Steam Controller directly and removes only its measured resting range. Full stick always requests full lock.",
                "Raw reads the stick and triggers before macOS applies its own dead zones. Small changes at rest can cause steering drift.",
                "Use the controller profile and dead zones provided by macOS, including system remapping."
            };
            paragraph(source[p.config.steamAxes],dx,y+354,w);
        }else paragraph(p.calibrating?"Turn fully both ways. Fully press each pedal or trigger. Release both, center the steering, then select Finish.":(p.wheel?"Wheel input bypasses speed limiting and smoothing. The calibration applies across the full steering range.":"Direct passes each calibrated input through unchanged. Shaped softens the center. Full stick always requests full lock."),dx,y+354,w);
    }else if(p.page==3){
        hapticSetup(p,dx,y,w);
    }else if(p.soundPage()){
        using A=audio::Audition;
        static constexpr const char* description[]={
            "Sets the overall volume. The levels on this page affect the game, replays and impact tests.",
            "Hear the outside tire approach its limit. A slide sounds different on ice, gravel and dry pavement. ABS clicks follow the brake valves.",
            "Hear the snow crunch, mud squelch and loose stones strike the wheel wells. This also controls spray and rain.",
            "Hear the motors pull, quiet down as you coast and change pitch under regeneration. This also controls the reverse tone.",
            "Air rushing over the car and through open or missing doors. Crosswinds affect this sound even on a straight.",
            "Curbs, suspension hits and crashes, including glass, loose panels, latches and the power trunk.",
            "Night softens loud peaks on both channels together. Full keeps the contrast between quiet road noise and impacts.",
            "Choose normal stereo, a narrower stereo image or the same sound in both ears."};
        auto clip=p.listen?p.listen->clip:A::choice[p.cursor];
        fine("SOUND MIX",dx,y+24,accent);
        text(p.setting(p.cursor).first,dx,y+73,31.,white,Bold,0,-.55,1,w);
        paragraph(description[p.cursor],dx,y+117,w,muted,17.);
        rect(dx,y+211,w,1,line);
        fine(p.listen?"PLAYING":"PREVIEW",dx,y+243,p.listen?ice:dim);
        text(p.listen?fmt("%.1f / 5.0 s",p.listen->elapsed):"5.0 s",dx+w,y+243,15,dim,Digits,1);
        text(A::title[clip],dx,y+280,24,white,Bold,0,-.42,1,w);
        paragraph(A::detail[clip],dx,y+316,w,pale,16.5);
        for(int side:{0,1}){
            double top=y+379+24*side;
            double db=p.listen?p.listen->peak[side]:-60.;
            text(side?"R":"L",dx,top,13,muted,Bold);
            double width=w-117.;
            for(int j=0;j<36;j++){
                RGB color=j>=33?amber:ice;
                bool lit=db>-60.+60.*j/36.;
                rect(dx+22+width*j/36.,top-6,width/36.-2,12,lit?color:white,lit?.98:.135,1.);
            }
            text(db<=-60.?"— dBFS":fmt("%.1f dBFS",db),dx+w,top,14,muted,Digits,1);
        }
        double button=y+432;
        rect(dx,button,w*.59,46,p.listen?ice:white,p.listen?.19:.115,6);
        rect(dx+w*.61,button,w*.39,46,white,.115,6);
        text(p.listen?"Stop preview":"Play preview",dx+w*.295,button+23,17,white,Bold,.5);
        text(p.config.mute?"Unmute":"Mute",dx+w*.805,button+23,17,white,Bold,.5);
        p.hit(dx,button,w*.59,46,Click::KeyAction,int(Key::Space));
        p.hit(dx+w*.61,button,w*.39,46,Click::KeyAction,int(Key::Mute));
    }else if(p.picture()){
        videoNotes(p,dx-26,y+481,w+26);
    }else{
        fine("PRESENTATION",dx,y+24,accent);
        text(viewName(p.config.view),dx,y+84,44,white,Bold,0,-1.45);
        if(p.cursor<=1)paragraph(p.cursor?
            "Set how far the driver moves under braking and cornering. Off fixes the camera to the seat. Head stabilization controls the horizon.":
            "Set the default following distance behind the car. This applies to Chase. The camera still moves closer near a wall.",
            dx,y+142,w);
        else if(p.cursor==9)paragraph("North Pass and Timber Run show one or two calls. Notes & pace adds a target speed and a braking cue based on tires, weather and grade. Use these as estimates. You control both pedals.",dx,y+142,w);
        else if(p.cursor==8)paragraph("Choose Chase gold while watching a challenge. Mint arrows mark throttle, white arrows mark lift and orange stripes mark braking. The pedal cues follow your place on the road.",dx,y+142,w);
        else if(p.cursor==6)paragraph("See your fastest car. On the mountain, the car follows your previous time. Best here shows your speed and pedals at this spot. Set a new best to record a line.",dx,y+142,w);
        else if(p.cursor==5)paragraph("The cabin and both doors have separate views. In reverse, the screen shows the rear camera. The two lines follow your actual steering.",dx,y+142,w);
        else paragraph(p.padHints()?fmt("Press %s to change cameras. Move the right stick to look around and hold %s to look back.",
            p.bindings.current.title(PadKey::RB),p.bindings.current.title(PadKey::LB)):
            fmt("Use %s to cycle views. Drag to look around. Scroll to move the chase and orbit cameras.",
            p.bindings.current.title(Key::Camera)),dx,y+142,w);
        fine("RECORDINGS",dx,y+305);
        paragraph(p.padHints()?"The last 15 minutes stay available under Replay in the pause menu. Hold Y in replay to drive from that point.":
                  fmt("Press %s to save a drive, %s to restore it and %s to export telemetry. The last 15 minutes stay available in replay.",p.bindings.current.title(Key::Save),p.bindings.current.title(Key::Load),p.bindings.current.title(Key::Export)),dx,y+344,w);
    }
    double k=hint(p.padHints()?"LB  RB":"TAB","Section",60,H-54,p.padHints()?68:53);k=hint("↑ ↓","Select",k,H-54,46);k=hint("← →","Adjust",k,H-54,46);
    if(p.page==2){
        double stop=hint(p.padHints()?"X":"SPACE","Driving controls",k,H-54,p.padHints()?33:66);
        p.hit(k,H-75,stop-k,42,Click::KeyAction,int(Key::Space));
    }else if(p.page==3)hint(p.padHints()?"Y":"R","Reset haptics",k,H-54);
    else if(p.soundPage()){
        k=hint(p.padHints()?"X":"SPACE",p.listen?"Stop":"Preview",k,H-54,p.padHints()?33:64);
        k=hint(p.padHints()?"R3":"X",p.config.mute?"Unmute":"Mute",k,H-54);
        hint(p.padHints()?"Y":"R","Reset mix",k,H-54);
    }else if(p.picture()){
        k=hint(p.padHints()?"X":"SPACE","Preview",k,H-54,p.padHints()?33:64);
        hint(p.padHints()?"Y":"R","Reset page",k,H-54);
    }else if(p.drivetrainRow())hint(p.padHints()?"X":"SPACE",p.cursor==Pilot::MotorsRow?"Standing start":"Split launch",k,H-54,p.padHints()?33:63);
    else if(p.waterRow())hint(p.padHints()?"X":"SPACE","Brake test",k,H-54,p.padHints()?33:63);
    else if(p.tireRow())hint(p.padHints()?"X":"SPACE","Tire workshop",k,H-54,p.padHints()?33:63);
    else if(p.kitRow())hint(p.padHints()?"X":"SPACE","Suspension bench",k,H-54,p.padHints()?33:63);
    else hint(p.padHints()?"X":"H","Haptics",k,H-54);
}
void guideTabs(Pilot& p){
    double W=p.width;
    bool pad=p.padHints();
    text("Driver guide",60,150,43,white,Bold,0,-1.55);
    double x=389,tw=(W-x-196)/guide::pages;
    const char* labels[]={"Controls","First drives","Experiments","Deep dives","About"};
    static_assert(std::size(labels)==guide::pages);
    for(int i=0;i<guide::pages;i++){
        double u=x+i*tw;
        bool sel=p.guidePage==i;
        if(sel){
            rect(u,126,tw,48,white,.112,6);
            rect(u+9,171,tw-18,3,accent);
        }
        text(labels[i],u+tw*.5,150,18,sel?white:muted,sel?Bold:Medium,.5,-.35,1,tw-12);
        p.hit(u,124,tw,54,Click::Tab,i);
    }
    keycap(pad?"LB  RB":"TAB",W-155,150,84);
    p.hit(W-168,126,108,52,Click::KeyAction,int(Key::Telemetry));
}
void about(Pilot& p){
    double W=p.width,H=p.height,mid=W*.495;
    double y=(H-900.)*.37+243.;
    fine("SINGLE PLAYER    /    MAC",60,y,ice);
    text("Proving Ground",58,y+54,51,white,Bold,0,-1.85);
    text("Version " PG_VERSION,61,y+104,20,muted,Medium);
    paragraph("One electric car. Six test areas. Find the grip limit, measure suspension travel and replay an impact one step at a time.",
              61,y+156,mid-145,pale,21);
    double size=(mid-129)/3.;
    for(int j=0;j<3;j++){
        double x=61+size*j;
        rect(x,y+293,size-14,1,line,.8);
        text(j==0?"500 Hz":std::to_string(j==1?int(std::size(stations)):series::count),x,y+338,35,white,Bold,0,-.8);
        text(std::array{"Physics","Starts","Challenges"}[j],x,y+379,17,muted,Medium);
    }
    fine("CREDITS",mid,y,ice);
    text("Vehicle geometry",mid,y+48,25,white,Bold);
    paragraph("2024 Tesla Model 3 by RBLXSupercars, uploaded by brandonleong28. Adapted from the public Highland mesh for independent panels, suspension, lights, instruments and deformation.",
              mid,y+77,W-mid-92,pale,18);
    text("Creative Commons Attribution 4.0",mid,y+192,19,white,Bold);
    text("creativecommons.org/licenses/by/4.0/",mid,y+226,17.5,ice,Medium);
    paragraph("See Highland.txt in the app resources for artist, source and license links. Vehicle names and marks belong to their respective owners.",
              mid,y+253,W-mid-88,muted,17.5);
    paragraph("An independent simulation with no affiliation to Tesla or Euro NCAP. Simulated damage and test results cannot predict real vehicle safety.",
              mid,y+357,W-mid-88,muted,17.5);
    rect(60,H-164,W-120,1,white,.17);
    text("Your drives and records stay on this Mac.",60,H-94,21,white,Medium);
    button(p,"Open local files",W-363,H-120,302,53,Click::KeyAction,int(Key::FileLocation),false);
    keycap(p.padHints()?"A":"RETURN",W-454,H-94,75);
}
void lessons(Pilot& p){
    double W=p.width,H=p.height;
    double x=60,w=min(509.,W*.374),edge=x+w+39,side=edge+28;
    rect(0,0,edge,H,ink,.945);
    gradient(edge,0,129,H,ink,ink,.945,0.);
    gradient(edge,0,W-edge,294,ink,ink,.99,0.,true);
    gradient(edge,H-396,W-edge,396,ink,ink,0.,.985,true);
    brand(60,55);
    keycap(p.padHints()?"B":"ESC",W-133,55,47);
    text("Back",W-76,55,16,white,Medium);
    p.hit(W-145,31,133,48,Click::Back);
    rect(60,95,W-120,1,white,.16);
    guideTabs(p);
    bool guided=p.guidePage==1;
    auto& lesson=guide::lesson(p);
    const auto* list=guide::choices(p.guidePage);
    double step=min(113.,(H-358.)/guide::rows);
    double y=242+(H-358.-step*guide::rows)*.4;
    fine(guided?"SIX CHALLENGES TO TRY":p.guidePage==2?"FREE DRIVE    /    TEST IDEAS":"TRY IT    /    CHANGE ONE THING",x,y-24,ice);
    for(int i=0;i<guide::rows;i++){
        const auto& l=list[i];
        double py=y+i*step;
        bool sel=i==p.cursor;
        rect(x,py,w,step-10,white,sel?.955:.066,8);
        text(fmt("%02d",i+1),x+27,py+step*.5-5,16,sel?0x9c3d18:accent,Digits,.5);
        text(l.title,x+56,py+step*.5-19,22,sel?ink:white,Bold,0,-.52,1,w-109);
        text(l.hint,x+56,py+step*.5+10,16,sel?0x4a5359:muted,Medium,0,0,1,w-109);
        if(sel)arrow(x+w-24,py+step*.5-5,1,1.12,ink);
        p.hit(x,py,w,step-9,Click::Row,i);
    }
    const double bw=W-side-60;
    double panelY=H-287;
    rect(side,panelY,bw,232,ink,.88,11);
    auto& startPoint=start(guide::location(p));
    string tag=guided?series::task(lesson.id).title:p.guidePage==3?
        siteName(guide::location(p),guide::motion[guide::special+p.cursor].weather):startPoint.label;
    text(tag,side+26,panelY+37,27,white,Bold,0,-.7,1,bw-274);
    string score=guided?"Gold  "+series::task(lesson.id).format(series::task(lesson.id).medals[2]):
        (lesson.rolling?fmt("%.0f km/h rolling",(p.guidePage==3?guide::motion[guide::special+p.cursor].speed:startPoint.flying)*3.6):"From rest");
    if(p.example&&p.exampleIndex>=0){
        auto& g=*p.example;
        auto& a=g.car.state;
        auto& m=guide::motion[p.exampleIndex];
        rect(side+25,panelY,bw-50,3,white,.21,1);
        rect(side+25,panelY,(bw-50)*sat(p.exampleTime/m.seconds),3,ice,1,1);
        if(p.exampleIndex>=guide::special){
            using enum Location;
            switch(g.loc){
                case SplitGrade:
                    score="FR";
                    for(int j=0;j<3;j++)score+="   "+string(patch::Sample(a.wheels[1],1,j).road());
                    break;
                case Straight:{
                    telemetry::ContactWater b(a.wheels[0]);
                    score=fmt("FL   %.1f mm    %.0f%% loss",b.film,b.loss);break;
                }
                case Bowl:score=fmt("%d / 10 pins down",g.round.tipped());break;
                case Weightless:score=fmt("%d tires down   %.3f s in air",int(std::count_if(a.wheels.begin(),a.wheels.end(),[](auto& w){return w.load>=1.;})),g.stunt.airtime());break;
                case Twin:score=fmt("Peak roll    %.1f°",g.crossing.roll);break;
                case Catch:score=fmt("%.2f m    %.1f kN peak",g.crossing.air,g.crossing.peak);break;
                default:break;
            }
        }
    }
    text(score,W-86,panelY+37,17.7,ice,Medium,1,0.,1.,226);
    paragraph(lesson.action,side+26,panelY+70,bw-52,white,19);
    paragraph(lesson.aim,side+26,panelY+131,bw-52,muted,18);
    double k=hint(p.padHints()?"A":"RETURN",guided?"Open challenge":"Open test area",side+26,panelY+199,p.padHints()?33.:75.);
    p.hit(side+10,panelY+172,k-side+10.,54,Click::KeyAction,int(Key::Accept));
    double e=W-(p.padHints()?192:228);
    double test=.5*(k+e)-61;
    hint(p.padHints()?"Y":"W","What if?",test,panelY+199);
    p.hit(test-9,panelY+172,128,54,Click::KeyAction,int(Key::W));
    hint(p.padHints()?"X":"SPACE",p.examplePaused?"Play clip":"Pause clip",e,panelY+199);
    p.hit(e-12,panelY+172,172,54,Click::KeyAction,int(Key::Space));
    x=hint("↑  ↓","Select",x,H-68,56);
    hint(p.padHints()?"LB  RB":"←  →","Change section",x,H-68,77);
}
void controlsMenu(Pilot& p){
    if(guide::preview(p)){lessons(p);return;}
    surface(p);guideTabs(p);
    if(p.guidePage==guide::credits){about(p);return;}
    double W=p.width,H=p.height;
    double column=(W-120)/3;
    auto list=[&](int n,string name,std::initializer_list<std::pair<string,string>> entries){
        double x=60+n*column,y=H*.5-223;
        fine(name,x,y,accent);rect(x,y+25,column-41,1,line);y+=61;
        for(auto& [key,what]:entries){
            keycap(key,x,y,94);
            text(what,x+113,y,17,pale,Medium,0,-.08,1,column-145);y+=37;
        }
    };
    auto& layout=p.bindings.current;
    using B=PadKey;
    using K=Key;
    auto b=[&](B k){return string(layout.title(k));};
    auto k=[&](K j){return string(layout.title(j));};
    if(p.padHints()){
        list(0,"DRIVING",{{"LS","Steer"},{"RT  /  LT","Accelerate / brake"},{b(B::B),"Parking brake"},
            {b(B::X),"Drive / reverse"},{b(B::Y),"Restart"},{"RS  /  "+b(B::LB),"Look around / look back"},
            {b(B::RB)+"  /  "+b(B::R3),"Camera / hide HUD"},
            {b(B::Left)+"    "+b(B::Right),"Test areas / challenges"},
            {b(B::Up)+"    "+b(B::Down),"Telemetry & dash / inspection"},
            {b(B::L3),"Haptics, then "+b(B::R3)+" to compare"},
            {"MENU","Pause  ·  LB opens saved drives"},{"OPTIONS","Setup, Input, X to remap"},
            {"MENU  LT","Retry point in free drive"}});
        list(1,"HOLD A WHILE DRIVING",{{"←    →","Front doors, left / right"},{"LB  /  RB","Rear doors, left / right"},
            {"RS  ↑  ↓","Hood / trunk"},
            {"↑    ↓","Lights / hazards"},{"B","High / low beams"},{"L3  /  R3","Signal left / right"},{"X","Review impact / crash lab"},
            {"Y","Tow to pits"}});
        list(2,"REPLAY",{{"A","Play / pause"},{"←    →","Seek 0.5 seconds"},{"↑    ↓","Playback speed"},{"LT  /  RT","Step back / forward 2 ms"},
            {"RB","Camera"},{"X","Data graphs"},{"LB","Inspect the selected frame"},{"L3","What if?  ·  repeat inputs"},{"OPTIONS","Photo mode with graphs closed"},{"HOLD  Y","Drive from this point"},{"B","Return to your drive"}});
        rect(60,H-109,W-120,1,white,.14);
        text("Crash lab",60,H-60,18,white,Bold);
        text("OPTIONS  Panel tests      LB / RB  Choose a test      A  Next part event      RS  Orbit      MENU  All tools",181,H-60,17,muted,Medium,0,0,1,W-245);
        return;
    }
    list(0,"DRIVING",{{k(K::W)+" / ↑","Accelerate"},{k(K::S)+" / ↓ / SPACE","Brake"},{k(K::A)+" "+k(K::D)+" / ← →","Steer"},
        {k(K::Park),"Parking brake"},{k(K::Reverse)+" / "+k(K::Neutral),"Reverse / neutral"},
        {k(K::FrameBack)+"    "+k(K::FrameNext),"Signal left / right"},{k(K::Hazards)+"    "+k(K::Lamps),"Hazards / lights"},{"\\","High / low beams"},
        {k(K::Six)+" "+k(K::Seven)+" / "+k(K::Eight)+" "+k(K::Nine),"Front / rear doors, left to right"},
        {k(K::Slower)+"    "+k(K::Faster),"Hood / trunk"},{k(K::Rear),"Look back"},
        {k(K::Camera),"Change camera"},{"MOUSE","Drag to look, scroll to zoom"}});
    list(1,"SESSION",{{"ESC","Pause / back"},{k(K::Map),"Test areas"},{k(K::Events),"Challenges"},{k(K::Options),"Setup"},
        {k(K::Reset),"Restart"},{k(K::Tow),"Tow to pits"},{k(K::Service),"Repair when stopped"},{k(K::Inspect),"Inspect car"},
        {k(K::Telemetry)+" / TAB","Telemetry and cockpit screen"},{k(K::Zero),"Haptics, Return to compare"},
        {k(K::Ghost),"Toggle ghost"},{k(K::Overlay)+" / "+k(K::Mute),"Hide HUD / mute"},
        {k(K::Rewind),"Retry point in free drive"}});
    list(2,"REPLAY & DATA",{{k(K::Replay),"Replay from drive"},{"TAB  /  W","Graphs / What if?"},
        {"SPACE","Play / pause"},{"←  →","Seek 0.5 seconds"},{"↑  ↓","Playback speed"},{" ,    . ","Single physics tick"},
        {"RETURN","Drive from this point"},{k(K::Save)+" / "+k(K::Load),"Quick save / load"},
        {k(K::Export),"Export telemetry"},{k(K::Library),"Saved drives"},{k(K::Reveal),"Crash lab / reveal"},
        {k(K::Photo)+" / "+k(K::Shot),"Photo mode / screenshot"}});
    rect(60,H-109,W-120,1,white,.14);
    text("Gamepad",60,H-60,18,white,Bold);
    text(fmt("RT / LT  pedals      Left stick  steer      A  select      %s  park      %s  reverse      %s  reset      %s  camera      Menu  pause",layout.title(B::B),layout.title(B::X),layout.title(B::Y),layout.title(B::RB)),181,H-60,17,muted,Medium,0,0,1,W-245);
}

void miniMap(Pilot& p){
    auto& g=p.game;
    auto& c=g.shown();auto pos=c.frame().p;
    double r=103,x=43+r,y=p.height-36-r;
    if(g.mode==Mode::Trials&&trials::waterLine(g,{x,y})){
        p.hit(x-109,y-111,218,222,Click::KeyAction,int(Key::Map));return;
    }
    circle(x,y,r+3,ink,.45);
    circle(x,y,r,ink,.73);
    double scale=course::quarry.contains(pos)?mix(1.13,.61,smooth(4,26,norm(c.state.v))):mix(.37,.24,smooth(0,40,norm(c.state.v)));
    if(g.mode==Mode::Trials)scale=mix(1.34,.49,smooth(4.,38.,norm(c.state.v)));
    double dir=angle(c.state.body.r.a);
    if(p.navigator.active())scale=mix(1.34,.54,smooth(4.,38.,norm(c.state.v)));
    if(pos.y>1140.&&passOpen(c.spec.road.layout))scale=mix(1.05,.47,smooth(4.,38.,norm(c.state.v)));
    if(!passview::radar(c,{x,y},pos,dir,scale,r)&&ui::stream)ui::stream->radar(x,y,r,pos,dir,scale);
    if(p.navigator.active())p.navigator.radar({x,y},pos,dir,scale,r);
    else passview::bestLine(g,{x,y},pos,dir,scale,r);
    if(g.mode==Mode::Trials)trials::radar(g,{x,y},r,scale);
    if(auto& saved=g.match.drive;saved&&g.ghostOn){
        // A short segment from the recorded line keeps even an out-of-view
        // ghost useful. Orange marks where the other driver started braking.
        const int head=g.savedTick();
        auto rotation=rz(dir-pi*.5);
        auto at=[&](int k){
            V d=saved->poseAt(k).pose.p-pos;
            return rotation*V{d.x,-d.y}*scale+V{0,32};
        };
        int first=max(0,(head/100)*100-1500),end=min(saved->size(),first+8000);
        auto last=at(first);
        for(int k=first;k<end;k+=100){
            auto next=at(min(k+100,end));
            if(norm(last)<r-5.&&norm(next)<r-5.&&norm2(next-last)>.03)
                stroke({last+V{x,y},next+V{x,y}},saved->applied(k).brake>.08?accent:ice,3.,k<head?.44:.94);
            last=next;
        }
        if(head>=0&&head<=saved->size()){
            auto marker=cap(at(head),r-8.)+V{x,y};
            circle(marker.x,marker.y,6,ink);circle(marker.x,marker.y,4,ice);
        }
    }
    if(g.mode==Mode::Lap||g.mode==Mode::Sprint||g.mode==Mode::Return||g.mode==Mode::Precision){
        V d=g.nextTarget()-pos;
        V offset=rz(dir-pi*.5)*V{d.x,-d.y}*scale+V{0,32};
        offset=cap(offset,r-9);
        circle(x+offset.x,y+offset.y,7,accent);circle(x+offset.x,y+offset.y,3,white);
    }
    polygon({{x,y+16},{x-11,y+43},{x,y+38},{x+11,y+43}},ink);
    polygon({{x,y+19},{x-9,y+41},{x,y+36},{x+9,y+41}},accent);circle(x,y+32,3.8,white);
    border(x-r,y-r,2*r,2*r,white,.37,r,1.3);
    text("N",x-93*cos(angle(c.state.body.r.a)),y-93*sin(angle(c.state.body.r.a)),12,white,Bold,.5);
    p.hit(x-r,y-r,r*2,r*2,Click::KeyAction,int(Key::Map));
}
void meters(Pilot& p){
    auto& g=p.game;auto& state=g.shown().state;auto& input=state.inputs;auto& ev=state.ev;
    double H=p.height,W=p.width,x=W-53,y=H-62;
    double v=norm(state.v)*3.6;
    int gear=g.reviewing?input.gear:g.gear;
    string drive=gear<0?"R":gear>0?"D":"N";
    RGB moving=ev.cut?red:gear==0?muted:gear<0?amber:ice;
    bool dashboard=p.config.view==1&&abs(p.rig.headingOffset)<.37&&abs(p.rig.lookX)<.16&&p.config.zoom>.84;
    if(!dashboard){
        uint32_t signal=state.lighting.flash(state.clock);
        for(int s:{-1,1})if(signal&(s<0?Controls::LeftTurn:Controls::RightTurn)){
            V a{x-139+24*s,y-163},d=X*s;
            polygon({a+d*14,a+Y*10,a+Y*4,a-d*12+Y*4,a-d*12-Y*4,a-Y*4,a-Y*10},0x52eea4);
        }
        text(fmt("%d",int(v+.5)),x-85,y-89,99,white,Digits,1,-4.5);
        text(drive,x-20,y-111,36,moving,Heavy,.5);
        fine("KM/H",x-22,y-67,white,.5,13);
        double b=x-270,w=270;
        rect(b,y-23,w,5,white,.29,2.5);
        double split=b+64;
        rect(split-1,y-28,2,15,white,.88);
        double a=ev.dc*.001;
        if(a>.5)rect(split+2,y-23,max(.1,203*sat(a/360)),5,white,1,2);
        else if(a<-.5)rect(split-64*sat(-a/83),y-23,64*sat(-a/83),5,ice,1,2);
        border(b+1,y+1,28,14,white,.87,3,1.4);rect(b+31,y+5,2,6,white,.87,1);
        rect(b+3.5,y+3.5,23*sat(ev.soc),9,ev.soc<.1?amber:ice,.98,1);
        text(fmt("%.0f%%",ev.soc*100),b+44,y+8,17,white,Digits);
        text(fmt("%.0f kW",a),x,y+8,18,a< -1?ice:white,Digits,1);
    }
    double yy=dashboard?y-6:y-165;
    auto flag=[&](string msg,RGB col){
        const double w=text(msg,0,0,15,col,Bold,1,.6,0);
        rect(x-w-8,yy-11,w+16,22,ink,.78,4);
        text(msg,x,yy,15,col,Bold,1,.6);
        yy-=25;
    };
    if(state.lighting.dark())flag("LIGHTS OFF",muted);
    if(state.lighting.high())flag("HIGH BEAMS",0x74c0ff);
    if(g.coastingStart&&!g.reviewing&&g.mode!=Mode::Trials)flag("COAST",ice);
    if(input.park>.1)flag("PARKING BRAKE",red);
    if(ev.hold>.2)flag("HOLD",ice);
    DriveInterventions assist(state);
    if(assist.cut>.01)flag("TC",amber);
    if(assist.relief>.01)flag("ABS",amber);
    else if(assist.regenLimited)flag("REGEN LIMITED",amber);
    if(ev.stability>.01)flag("ESC",amber);
    if(ev.derate<.965)flag("POWER LIMITED",amber);
    auto flags=p.awaitingStart()||(!g.reviewing&&!state.tick)?g.flags:input.flags;
    if(g.mode==Mode::Trials&&!g.progress.running&&!g.reviewing)flags=g.attempt.goal().assists(g.flags);
    if(!(flags&Controls::Raw))flag("SHAPED INPUT",white);
    if(flags&Controls::NoTC)flag("TC OFF",amber);
    if(flags&Controls::NoESC)flag("ESC OFF",amber);
    if(flags&Controls::NoABS)flag("ABS OFF",amber);
    if(g.blind())return;
    if(ev.cut)flag("DRIVE DISABLED",red);
    if(state.shell.cooler.hole>0.)flag(state.shell.cooler.fill<.1?"COOLANT LOW":"COOLANT LEAK",amber);
    else if(state.shell.cooler.jammed)flag("COOLING FAN",amber);
    if(ev.soc<.004)flag("BATTERY EMPTY",red);
    for(int i=0;i<4;i++){
        auto& wheel=state.wheels[i];auto& l=wheel.damage;
        if(wheel.detached)flag(fmt("%s   WHEEL LOST",wheelName(i)),red);
        else if(wheel.tire.kPa<38)flag(fmt("%s   FLAT TIRE",wheelName(i)),red);
        else if(wheel.tire.leak>0)flag(fmt("%s   AIR LEAK",wheelName(i)),amber);
        else if(wheel.tire.kPa<190)flag(fmt("%s   LOW PRESSURE",wheelName(i)),amber);
        else if(l.broken||l.shaft)flag(fmt("%s   DRIVE FAULT",wheelName(i)),red);
        else if(abs(l.tie)>.0005||norm(l.mount)>.002||abs(l.arm)>.003)flag(fmt("%s   ALIGNMENT",wheelName(i)),amber);
    }
}
void hapticMonitor(Pilot& p){
    auto& view=*p.monitor;
    auto& a=p.game.car.state;
    auto& trace=view.trace;
    auto plot=trace.plot();
    auto& cfg=p.config;
    const bool gamepad=p.padHints(),crisp=cfg.tactile.crisp;
    const double x=39,y=126,w=447;
    const double left=x+21,right=x+w-21;
    rect(x,y,w,498,ink,.91,12);
    fine("HAPTICS",left,y+26,white);
    string source=!cfg.vibrate?"Muted":!view.native?"Signal preview":
        p.feel.transport.find("USB")!=string::npos?"USB":"Steam Controller Puck";
    if(view.native&&view.silent)source+="  ·  Muted test";
    double sw=text(source,right,y+26,15,pale,Medium,1);
    circle(right-sw-12,y+26,4,view.native&&p.feel.live?ice:dim);
    rect(left,y+47,w-42,1,line);
    for(int i=0;i<2;++i){
        double b=left+i*212,e=b+193;
        double input=i?a.inputs.power:a.inputs.brake;
        double intervention=sat(view.native?p.feel.pickup.demand(i):view.demand(i));
        RGB tint=i?ice:0xff9358;
        text(i?"RT   Throttle":"LT   Brake",b,y+73,16,white,Bold);
        text(fmt("%.0f%%",100*input),e,y+73,16,tint,Digits,1);
        rect(b,y+93,193,5,white,.16,2);
        if(input>0.)rect(b,y+93,input*193,5,tint,1,2);
        bool enabled=a.inputs.enabled(i?Controls::NoTC:Controls::NoABS);
        text(i?"Traction cut":"ABS",b,y+118,14,muted,Medium);
        text(!enabled?"Off":fmt("%.0f%%",intervention*100),e,y+118,15,
             !enabled?amber:intervention>.009?tint:dim,Digits,1);
    }
    const double start=left+22,step=(right-start)/plot.size();
    rect(start,y+145,right-start,122,night,.52,3);
    for(int i=0;i<=4;++i)rect(start+(right-start)*i*.25,y+145,1,122,white,.085);
    bool started=false,profile=false;
    for(size_t j=0;j<plot.size();++j){
        auto& sample=plot[j];
        if(!sample.at)continue;
        if(started&&sample.crisp!=profile)
            for(int i=0;i<19;++i)rect(start+j*step,y+146+i*6.4,1,3.8,white,.63);
        started=true;profile=sample.crisp;
    }
    for(int i=0;i<2;i++){
        double cy=y+170+64*i;
        RGB tint=i?ice:0xff9358;
        text(i?"R":"L",left,cy,15,tint,Bold);
        rect(start,cy,right-start,1,tint,.35);
        for(size_t j=0;j<plot.size();++j){
            auto& lane=plot[j].side[i];
            double high=sqrt(lane.high)*23.,low=sqrt(-lane.low)*23.;
            double u=start+j*step;
            if(high+low>.05)rect(u,cy-high,step-.23,high+low,tint);
            if(lane.pad)rect(u,cy+27,step,4,white,.91,1.);
            if(lane.pedal!=touch::Cue::None)circle(u+.5*step,cy,2.4,white);
        }
    }
    rect(left,y+283,13,3,ice);text("Grip",left+19,y+284,14,muted,Medium);
    circle(left+76,y+284,2.7,white);text("Pedal",left+85,y+284,14,muted,Medium);
    rect(left+143,y+282,3,5,white);text("Trackpad",left+153,y+284,14,muted,Medium);
    text("1.6 s",right,y+284,14,dim,Digits,1);
    rect(left,y+305,w-42,1,line);
    double middle=left+158;
    text("Steering",left,y+328,15,muted,Medium);
    rect(middle-72,y+326,144,4,white,.14,2);
    rect(middle-.5,y+322,1,12,white,.74);
    double rack=-72*clamp(a.rack.travel/spec::rackLimit,-1.,1.);
    if(abs(rack)>.01)rect(middle+min(0.,rack),y+326,abs(rack),4,ice,1,2);
    circle(middle-72*a.inputs.steer,y+328,4,white);
    for(int i=0;i<2;++i){
        const auto& w=a.wheels[i];
        double rx=right-(1-i)*83;
        text(i?"R":"L",rx-68,y+328,14,muted,Medium);
        text(w.detached?"—":fmt("%+.1f°",w.angle/deg),rx,y+328,15,pale,Digits,1);
    }
    rect(left,y+350,w-42,1,line);
    text("Tire slip",left,y+371,15,white,Bold);
    touch::TireReadout tires;
    for(int i=0;i<4;i++){
        auto& wheel=a.wheels[i];
        touch::TireFeel feel(wheel);
        double b=left+(i%2)*212,cy=y+398+(i/2)*26;
        tires.add(wheel,i,feel);
        double level=feel.intensity();
        touch::TireReadout single;
        single.add(wheel,i,feel);
        RGB hue=gripColor(single.phase());
        text(std::array{"FL","FR","RL","RR"}[i],b,cy,14,muted,Medium);
        bar(b+32,cy-2,103,sat(level),hue,4);
        text(feel.contact?fmt("%.1f",feel.speed):"—",b+193,cy,15,level>.03?hue:muted,Digits,1);
    }
    bool disabled=!cfg.vibrate||!cfg.tactile.percent[touch::Master]||!cfg.tactile.percent[touch::Tires];
    const char* slip=disabled?"Tire feedback off":touch::TireReadout::name(tires.phase());
    text(string(slip)+"   ·   m/s",right,y+371,15,disabled?muted:gripColor(tires.phase()),Medium,1);
    hint(gamepad?"L3":"0","Close",left,y+469,36);
    keycap(gamepad?"R3":"Return",left+(gamepad?136:114),y+469,gamepad?38:61);
    text("Crisp",left+218,y+469,16,crisp?white:dim,Bold,.5);
    text("Classic",left+326,y+469,16,crisp?dim:white,Bold,.5);
    rect(left+(crisp?197:298),y+484,crisp?42:56,2,ice);
    p.hit(left,y+449,125,44,Click::KeyAction,int(Key::Zero));
    p.hit(left+127,y+449,277,44,Click::KeyAction,int(Key::Accept));
}
void fieldPanel(Pilot& p){
    auto& g=p.game;auto& c=g.shown();auto& s=c.state;
    auto& f=g.progress.field;
    auto r=s.body.r;
    double x=39,y=126,w=409;
    rect(x,y,w,g.reviewing?268:388,ink,.88,10);
    fine("CONTACT PATCHES",x+19,y+26,white,0,13);
    int wheels=0;
    for(auto& d:s.wheels)wheels+=!d.detached&&d.load>=1.;
    text(fmt("%d / 4 down",wheels),x+w-19,y+26,16,wheels==4?ice:amber,Medium,1);
    rect(x+19,y+49,w-38,1,line);
    for(int k=0;k<4;k++){
        auto& d=s.wheels[k];
        double xx=x+19+193*(k%2),yy=y+74+69*(k/2);
        RGB tint=d.detached?red:d.load<1.?amber:d.load>9000?accent:ice;
        text(wheelName(k),xx,yy,14,pale,Bold);
        text(d.detached?"OFF":d.load<1.?"LIFT":fmt("%.2f kN",d.load*.001),xx+175,yy,17,tint,Digits,1);
        rect(xx,yy+17,175,5,white,.16,2);
        if(!d.detached)rect(xx,yy+17,175*sat(d.load/10000.),5,tint,1,2);
        rect(xx+87,yy+14,1.3,11,white,.73);
        bool wet=c.spec.road.weather==Weather::Downpour&&d.load>=1.&&!d.detached&&
                 (d.material==Surface::Water||d.material==Surface::Wet);
        if(wet){
            telemetry::ContactWater patch(d);
            text(fmt("%.2f mm film",patch.film),xx,yy+39,14,muted,Medium);
            text(fmt("−%.0f%%",patch.loss),xx+175,yy+39,14,patch.loss>15.?amber:pale,Digits,1);
        }else{
            text(material(d.material).name,xx,yy+39,13,dim,Medium,0,0,1,104);
            text(fmt("%+.0f mm",1000*d.q),xx+175,yy+39,14,pale,Digits,1);
        }
    }
    V normal=roadNormal(c.spec.road,s.body.p,.22);
    double grade=-100*dot(normal,unit(r.a.flat()))/max(.10,normal.z);
    if(abs(grade)<.05)grade=0.;
    rect(x+19,y+209,w-38,1,line);
    text("Grade",x+19,y+236,16,dim,Medium);
    text(fmt("%+.1f%%",grade),x+192,y+236,18,pale,Digits,1);
    text("Roll",x+212,y+236,16,dim,Medium);
    text(fmt("%+.1f°",std::atan2(r.b.z,r.c.z)/deg),x+387,y+236,18,pale,Digits,1);
    if(g.reviewing)return;
    auto lineValue=[&](int i,string name,string value,RGB tint){
        text(name,x+19,y+273+i*32,16,muted,Medium);
        text(value,x+w-21,y+273+i*32,17,tint,Digits,1);
    };
    lineValue(0,"Two or more lifted",fmt("%.2f s",f.twoTicks*spec::tick),wheels<3?amber:white);
    if(f.flightTicks)lineValue(1,"Airborne",fmt("%.2f s    %.1f m",f.flightTicks*spec::tick,gap(s.body.p,f.departed)),amber);
    else lineValue(1,"Longest flight",fmt("%.2f s    %.1f m",f.longest*spec::tick,f.longestDistance),white);
    lineValue(2,"Peak wheel load",fmt("%.1f kN",f.peakLoad*.001),white);
    lineValue(3,"Markers displaced",std::to_string(s.markers.count+s.posts.count),(s.markers.count||s.posts.count)?amber:white);
}
void patchPanel(const State& a){
    using Status=touch::TireReadout;
    constexpr double x=39,y=126,w=451;
    rect(x,y,w,407,ink,.91,10);
    fine("TREAD LOAD",x+19,y+26,white,0,13);
    const auto phase=patch::condition(a);
    text(patch::pending(a.wheels[0])?"Waiting for first step":Status::name(phase),x+w-19,y+26,17,gripColor(phase),Bold,1);
    for(int i=0;i<4;i++){
        auto& wheel=a.wheels[i];
        double xx=x+14+215*(i%2),yy=y+49+148*(i/2);
        rect(xx,yy,207,140,0x26323b,.90,7);
        text(wheelName(i),xx+14,yy+22,16,pale,Bold);
        bool air=wheel.load<1.,off=wheel.detached;
        text(off?"OFF":air?"LIFT":fmt("%.2f kN",wheel.load*.001),xx+193,yy+22,17,off?red:air?amber:white,Digits,1);
        auto portions=patch::percentages(wheel);
        for(int j=0;j<3;j++){
            patch::Sample b(wheel,i,j);
            double u=xx+40+63.5*j,v=yy+63;
            RGB hue=b.used>=.965?red:b.used>=.80?amber:ice;
            border(u-18,v-18,36,36,muted,b.planted?.55:.14,18,1.35);
            if(!b.planted){
                text("–",u,yy+102,16,dim,Medium,.5);
                continue;
            }
            V hub{u,v},p=hub+cap(b.force,1.)*18.;
            stroke({hub-17.*X,hub+17.*X},line,1.);
            stroke({hub-17.*Y,hub+17.*Y},line,1.);
            stroke({hub,p},hue,3.);
            circle(p.x,p.y,4.,hue);
            text(fmt("%d%%",portions[b.index]),u,yy+100,16,white,Digits,.5);
            text(b.road(),u,yy+122,14,muted,Medium,.5,0,1,60);
        }
    }
    text("Percent of wheel load   ·   Left to right across tread",x+w*.5,y+359,14,muted,Medium,.5);
    text("Dots show tire force. Rings mark peak grip.",x+w*.5,y+383,15,white,Medium,.5);
}
// Signed drive bias at the differential. A positive value transfers
// forward torque to the right hub. During gear reversal the direction of
// both reported shaft torques reverses too.
void axleReadout(const Car& car,double x,double y){
    const auto& kit=car.spec.load.drive;
    const auto& s=car.state;
    rect(x+19,y-17,413,1,line);
    for(int i=0;i<2;++i){
        auto& m=s.ev.motor[i];auto& l=s.wheels[2*i];auto& r=s.wheels[2*i+1];
        bool broken=l.detached||r.detached||l.damage.shaft>=1.||r.damage.shaft>=1.;
        bool active=kit.powered(i)&&!broken;
        double v=y+i*25.,torque=.5*(r.drive-l.drive);
        auto hue=active?ice:dim;
        text(i?"Rear":"Front",x+20,v,15,muted,Medium);
        text(active?fmt("%+.1f kW",m.electric*.001):"Off",x+161,v,15,hue,Mono,1);
        if(broken||!kit.fitted(i)){
            text(broken?"Drive fault":"Open differential",x+429,v,15,broken?red:muted,Medium,1);
            continue;
        }
        double center=x+260.;
        text("L",center-70,v,13,pale,Bold,.5);
        text("R",center+70,v,13,pale,Bold,.5);
        rect(center-55,v-2.5,110,5,white,.14,2);
        double n=sat(abs(torque)/600.)*55.;
        if(n>.2)rect(torque<0.?center-n:center,v-2.5,n,5,amber,1,min(2.,n*.5));
        rect(center-1.,v-6,2.,12,pale,.82,1);
        text(fmt("%+.0f N·m",torque),x+429,v,15,amber,Mono,1,0,1,87.);
    }
}
void readouts(Pilot& p){
    double x=39,y=126,w=451;
    auto& g=p.game;auto& c=g.shown();auto& s=c.state;
    auto& e=s.ev;
    int tab=p.diagnostics;
    if(g.blind())return;
    if(p.monitor){hapticMonitor(p);return;}
    if(!tab)return;
    if(tab==4){fieldPanel(p);return;}
    if(tab==5){patchPanel(s);return;}
    bool axles=tab==2&&c.spec.load.drive.bits;
    rect(x,y,w,tab==3?310:axles?416:tab==2?398:340,ink,.86,10);
    fine(std::array{"","TIRES & SUSPENSION","POWER & BRAKES","DYNAMICS"}[tab],x+20,y+26,white);
    text(fmt("%d / 5",tab),x+w-20,y+26,14,dim,Digits,1);
    rect(x+19,y+49,w-38,1,line);
    if(tab!=3){
        std::array<const char*,4> labels=tab==1?std::array{"Load N","mm","kPa","°C"}:std::array{"Disc °C","Slip %","Drive Nm","Brake Nm"};
        double pos[]={130,207,304,427};
        for(int i=0;i<4;i++)text(labels[i],x+pos[i],y+75,14,muted,Medium,1);
        for(int k=0;k<4;k++){
            auto& o=s.wheels[k];double t=y+107+k*33;
            bool issue=o.detached||o.tire.kPa<205||abs(o.damage.tie)>.0005;
            text(wheelName(k),x+21,t,16,issue?amber:white,Bold);
            auto& band=o.tire.band;
            std::array<string,4> values=tab==1?std::array{
                fmt("%.0f",o.load),fmt("%+.0f",o.q*1e3),fmt("%.0f",o.tire.kPa),
                fmt("%.0f/%.0f/%.0f",band[0].skin,band[1].skin,band[2].skin)
            }:std::array{fmt("%.0f",o.brake.rotor),fmt("%+.0f",100*o.slip),fmt("%+.0f",o.drive),fmt("%.0f",o.brake.actual)};
            for(int j=0;j<4;j++)text(values[j],x+pos[j],t,16,issue?amber:pale,Mono,1,0,1,j==3?116:79);
        }
        rect(x+19,y+232,w-38,1,line);
        auto info=[&](int i,string l,string val){
            double slot=axles?y+250+23*i:y+257+29*i;
            text(l,x+20,slot,15,muted,Medium);
            text(val,x+w-21,slot,16,white,Mono,1);
        };
        if(tab==1){
            auto& f=s.wheels;
            info(0,"Steer angle  FL / FR",fmt("%+.2f°   %+.2f°",f[0].angle/deg,f[1].angle/deg));
            info(1,"Tie rod  FL / FR",fmt("%+.2f   %+.2f mm",f[0].damage.tie*1e3,f[1].damage.tie*1e3));
            info(2,"Surface",material(f[0].material).name);
        }else{
            info(0,"Pack",fmt("%.0f V   %+.0f A   %.1f°C",e.volt,e.current,e.pack));
            info(1,"Motor temperature",fmt("F %.1f°C   R %.1f°C",e.motor[0].temp,e.motor[1].temp));
            info(2,"Used / recovered",fmt("%.2f / %.2f kWh",e.usedJ/3.6e6,e.recoveredJ/3.6e6));
            const auto& core=s.shell.cooler;
            info(3,"Coolant",fmt("%.1f°C   %.1f%%   %.1f mL/s",e.coolant,100*core.fill,1.e6*core.flow));
            info(4,"Heat rejection / fan",fmt("%.1f kW   %s",e.cooling*.001,
                core.jammed?"Seized":e.coolant>27?"Running":"Idle"));
            if(axles)axleReadout(c,x,y+372);
        }
    }else{
        int q=0;
        auto pair=[&](string title,string value){
            double t=y+76+29*q++;
            text(title,x+19,t,16,muted,Medium);text(value,x+w-21,t,16,white,Mono,1);
        };
        pair("Longitudinal / lateral",fmt("%+.2f / %+.2f g",e.filteredX/gravity,e.filteredY/gravity));
        pair("Yaw / roll",fmt("%+.1f°/s  %+.1f°",s.w.z/deg,std::atan2(s.body.r.b.z,s.body.r.c.z)/deg));
        pair("Handwheel / rack",fmt("%+.1f°   %+.2f Nm",s.rack.travel*spec::handLock/spec::rackLimit/deg,s.rack.torque));
        pair("Pedals",fmt("%.0f%%   %.0f%%",100*s.inputs.power,100*s.inputs.brake));
        pair("Input / rack travel",fmt("%+.1f%%   %+.1f%%",100*s.inputs.steer,100*s.rack.travel/spec::rackLimit));
        pair("Distance",fmt("%.1f m",s.distance));
        pair("Physics",fmt("500 Hz   %.2f ms/tick",p.maxStepMS));
        pair("Renderer",fmt("%.1f ms GPU    %d fps",p.stats.gpu,int(1/max(.001,p.dt)+.5)));
    }
}
void waterGauge(const Car& car,double x){
    // Use the force-bearing tread strips. An unloaded or detached
    // wheel must not appear to be enjoying a dry contact patch.
    const auto& a=car.state;
    rect(x-12,22,416,88,ink,.805,9);
    fine("DOWNPOUR     /     GRIP LOST TO WATER",x+6,44,pale,0,12);
    text(fmt("%.1f mm",car.spec.load.tenths()*.1),x+385,44,15,ice,Digits,1);
    for(int i=0;i<4;i++){
        auto& wheel=a.wheels[i];
        telemetry::ContactWater patch(wheel);
        double h=x+6+99*i;
        bool down=!wheel.detached&&wheel.load>=1.;
        RGB tint=patch.loss>48.?red:patch.loss>15.?amber:ice;
        text(wheelName(i),h,75,14,pale,Bold);
        text(wheel.detached?"OFF":!down?"LIFT":fmt("%.0f%%",patch.loss),h+81,75,17,down?tint:dim,Digits,1);
        rect(h,91,81,4,white,.16,2);
        // Keep the entire length equal to 100%, including the portion
        // of longitudinal and lateral capacity the water model retains.
        if(down&&patch.loss>1.3)rect(h,91,81*sat(patch.loss*.01),4,tint,1,2);
    }
}
void challengeHead(Pilot& p){
    auto& g=p.game;auto& prog=g.progress;
    auto& a=g.shown().state;
    double W=p.width;
    double x=41;
    auto mode=g.mode;
    if(mode==Mode::Trials){trials::readout(p);return;}
    if(mode==Mode::Lap){lapview::readout(p);return;}
    if(mode==Mode::Free){
        if(p.navigator.active()){p.navigator.headingCard(p);passview::readout(p);return;}
        if(p.showStunt()){highloop::score(p);return;}
        if(p.onLane()&&!g.retry){p.editor.readout(p);return;}
        if(p.showCrossing()){plant::score(p);return;}
        if(p.scores()){playground::score(p);return;}
        if(passview::readout(p))return;
        auto pos=g.shown().frame().p;
        if(pos.x>778&&pos.x<848&&pos.y>244&&pos.y<316&&a.v.x>17.){
            rect(W*.5-152,30,304,47,ink,.81,8);
            text("Crest ahead    /    50 km/h",W*.5,53,18,amber,Bold,.5);
        }
        if(g.match.drive){
            int k=g.savedTick();
            rect(x-12,22,348,79,ink,.78,9);
            fine(g.retry?fmt("PRACTICE    /    %s TO RETRY",p.driveBinding(Key::Reset,PadKey::Y)):"PERSONAL GHOST",x,43,ice);
            if(g.match.staged){
                const char* title=g.retry?(p.releasePedals?"Release both pedals":
                    p.padHints()?"RT, LT or A to coast":"Pedals or Return to coast"):
                    p.padHints()?"Use RT or LT to start":"Accelerate or brake to start";
                text(title,x,76,21,white,Bold);
            }
            else if(k>g.match.drive->size()||k<0)
                text(k<0?"Before saved run":"End of saved run",x,76,20,white,Bold);
            else{
                auto pose=g.match.drive->poseAt(k);
                auto point=g.shown().frame();
                double lead=dot(point.p-pose.pose.p,pose.pose.r.a)*(pose.velocity<0.?-1.:1.);
                text(fmt("%+.1f m",lead),x,76,24,white,Digits,0,0,1,132);
                auto input=g.match.drive->applied(k);
                rect(x+144,69,34.,11,white,.14,3);
                if(input.brake>.03)rect(x+144,69,34.*input.brake,11,accent,.95,3);
                else if(input.power>.03)rect(x+144,69,34.*input.power,11,ice,.94,3);
                text(fmt("Ghost   %.1f km/h",g.match.drive->speedAt(k)*3.6),x+314,76,16,muted,Medium,1);
            }
            return;
        }
        if(g.loc==Location::Curb&&pos.x<1335&&abs(pos.y-390)<70&&!p.monitor){
            auto& wheel=a.wheels[0];
            double toe=staticToe(wheel,0);
            bool bent=abs(wheel.damage.tie)>.00025||abs(toe)>.3;
            rect(x-12,22,386,83,ink,.76,9);
            fine(fmt("LEFT CURB     /     %.0f MM",1000.*leftCurb(g.car.spec.road)),x,44,ice);
            if(wheel.detached)text("Front left detached",x,77,21,amber,Bold);
            else text(fmt("Toe   %+.2f°     ·     Link   %+.2f mm",toe,wheel.damage.tie*1000.),x,77,18,bent?amber:white,Digits,0,-.35,1,359);
            return;
        }
        auto sky=g.shown().spec.road.weather;
        if(sky==Weather::Downpour&&!p.monitor){
            waterGauge(g.shown(),x);
            return;
        }
        if(p.driveTime>8&&!p.diagnostics&&!p.monitor)return;
        if(sky==Weather::Clear)fine("FREE DRIVE",x,41,white);
        else fine(fmt("FREE DRIVE     /     %s",weather::name(sky)),x,41,white);
        text(siteName(g.loc,sky),x,75,26,white,Bold,0,-.55);
        return;
    }
    fine(mode==Mode::Compare?fmt("CAR  %c",g.comparison+'A'):mode==Mode::Return?"LIMP HOME":mode==Mode::Precision?"PRECISION STOP":"STANDING  400 M",x,40,white);
    text(stamp(prog.ticks*spec::tick),x,76,37,white,Digits,0,-.8);
    if(!g.best.empty())text("Best   "+stamp(g.best.seconds),x+180,76,17,pale,Digits);
    V pos=g.shown().frame().p,target=g.nextTarget();
    double remaining=target.x-pos.x;
    string main,sub;
    if(mode==Mode::Sprint){
        main=fmt("%.0f m",max(0.,remaining));sub=prog.t100>0?"0–100    "+fmt("%.3f s",prog.t100):"Stay in the lane";
    }else if(mode==Mode::Precision){
        remaining-=spec::nose;
        main=fmt("%.1f m",remaining);
        double braking=norm2(a.v)/(2*8.15);
        sub=prog.peak<80?"Reach 80 km/h":braking>=remaining-4&&remaining>1?"Brake now":"Stop on the line";
        if(abs(remaining)<2.5&&norm(a.v)<1.5)sub="Hold the brake";
    }else if(mode==Mode::Return){
        main=prog.struck?"Stop in the pit box":"Clip the left curb";
        sub=fmt("%.0f m    /    %+.1f m left",max(0.,remaining),target.y-pos.y);
    }else {
        main=fmt("%.0f m",max(0.,50.-prog.distance));sub=g.blind()?"Feel the steering":"Follow the reference";
    }
    text(main,.5*W,42,24,white,Bold,.5,-.4);
    text(sub,.5*W,73,17,pale,Medium,.5);
}
void carControls(Pilot& p){
    auto& car=p.game.car.state;
    auto& lights=car.lighting;
    auto& impact=car.shell.impactFrame;
    bool blind=p.game.blind();
    // Fit between the map and the battery meter, including 4:3 windows.
    double w=clamp(p.width-630.,700.,734.);
    double x=min((p.width-w)*.5,p.width-w-348.),y=p.height-207;
    rect(x,y,w,183,ink,.945,12);
    border(x+.5,y+.5,w-1,182,white,.13,11.5);
    fine("CAR CONTROLS",x+22,y+23,accent);
    keycap("B",x+w*.5-91.,y+23.,42.,lights.high());
    text("High / low beams",x+w*.5-41.,y+23.,15.,lights.high()?ice:white,Medium);
    text("Release A to close",x+w-24,y+23,15,muted,Medium,1);
    rect(x+22,y+43,w-46,1,white,.13);
    auto item=[&](int i,string key,string title,bool lit=false,bool disabled=false){
        double pitch=(w-39)/4.;
        double l=x+22+i%4*pitch,h=y+72+(i/4)*41;
        keycap(key,l,h,42,lit&&!disabled);
        text(title,l+51,h,15,disabled?dim:lit?ice:white,Medium,0,0,1,pitch-55.);
    };
    for(int i=0;i<6;i++){
        auto& d=impact.parts[i+1];
        bool damaged=d.free||d.jammed(Panel(i+1));
        item(i,std::array{"←","→","LB","RB","RS↑","RS↓"}[i],
             std::array{"Front left","Front right","Rear left","Rear right","Hood","Trunk"}[i],
             d.moving&&!d.closing,p.game.mode==Mode::Compare||damaged);
    }
    item(6,"↑","Lights",!lights.dark());item(7,"↓","Hazards",lights.signal==Controls::Hazards);
    item(8,"L3","Signal left",lights.signal==Controls::LeftTurn);
    item(9,"R3","Signal right",lights.signal==Controls::RightTurn);
    item(10,"X",blind?"Reveal A / B":impact.hit()?"Review hit":"Crash lab");
    item(11,"Y","Tow to pits",false,blind);
}
void driving(Pilot& p){
    double W=p.width,H=p.height;
    bool replay=p.screen==Screen::Replay;
    bool force=p.tires.showing(p);
    if(force)p.tires.plot(p);
    if(p.carActions&&p.hideHUD){carControls(p);return;}
    gradient(0,0,W,p.game.mode==Mode::Trials?193.:153.,ink,ink,p.game.mode==Mode::Trials?.8:.69,0,true);
    gradient(0,H-228,W,228,ink,ink,0,.68,true);
    if(!replay){
        challengeHead(p);
        if(!force)p.album.gauge(p);
        if(p.config.video.monitor)displayMeter(p,W-41,p.driveTime<8?91:31,p.config.video.monitor==2);
        if(p.driveTime<8){
            double x=W-256;x=hint(p.driveBinding(Key::Map,PadKey::Left),"Map",x,52,35);hint(p.padHints()?"MENU":"ESC","Pause",x,52,p.padHints()?57:43);
            p.hit(W-267,27,105,50,Click::KeyAction,int(Key::Map));p.hit(W-160,27,142,50,Click::KeyAction,int(Key::Back));
        }
        if(!force){
        if(p.navigator.active()){
            p.navigator.lines(p);
            miniMap(p);
        }else if(p.onLane())p.editor.summary(p);
        else if(p.showCrossing())plant::gauge(p);
        else{
            if(p.showStunt())highloop::gauge(p);
            else if(p.config.view!=1||p.game.mode!=Mode::Free)miniMap(p);
        }
        }
        meters(p);
        if(!p.navigator.active()&&!force&&!p.scores()&&!p.showStunt()&&!p.showCrossing()&&!p.onLane()&&!p.game.retry&&p.driveTime<6.2&&!p.diagnostics&&!p.monitor&&p.config.view!=1&&!p.carActions){
            double f=H-48;
            if(p.game.mode==Mode::Free&&p.game.loc==Location::Loop){
                double k=(W-546)*.5;
                if(p.padHints()){
                    k=hint("RT","Accelerate",k,f,42);k=hint("LT","Brake",k,f,42);k=hint(p.bindings.current.title(PadKey::RB),"Camera",k,f,44);hint("HOLD  A","Car",k,f,74);
                }else{
                    auto& layout=p.bindings.current;
                    k=hint(layout.title(Key::W),"Accelerate",k,f);
                    k=hint(fmt("%s %s",layout.title(Key::A),layout.title(Key::D)),"Steer",k,f,63);
                    k=hint(layout.title(Key::S),"Brake",k,f);
                    hint(layout.title(Key::Camera),"Camera",k,f);
                }
            }else if(p.game.mode==Mode::Free){
                if(p.album.focus>=0&&p.album.book.enabled&&p.game.loc==highlights::goals[p.album.focus].loc){
                    text(highlights::goals[p.album.focus].hint,W*.5,f,18,white,Medium,.5,0,1,W-710);
                }else if(int cm=p.game.launchCM){
                    auto word=p.game.loc==Location::Dock?fmt("%s stack   ·   Coast to the post. Compare with a fixed one in replay.",cm>0?"Left":"Right"):
                        fmt("Start   %d cm %s   ·   Compare with the center line in replay.",abs(cm),cm>0?"left":"right");
                    text(word,W*.5,f,18,white,Medium,.5,0,1,W-710);
                    hint(p.driveBinding(Key::Telemetry,PadKey::Up),"Tread load",W*.5-70,f-39);
                    p.hit(W*.5-85,f-60,170,42,Click::KeyAction,int(Key::Telemetry));
                }else if(p.game.loc>=Location::Elk){
                    text(stations[stationIndex(p.game.loc)].tip,W*.5,f,18,white,Medium,.5,0,1,W-710);
                    hint(p.padHints()?"↑":"V","Wheel loads & airtime",W*.5-104,f-39);
                    p.hit(W*.5-114,f-60,230,42,Click::KeyAction,int(Key::Telemetry));
                }else text(stations[stationIndex(p.game.loc)].tip,W*.5,f,18,white,Medium,.5,0,1,W-710);
            }
        }
        auto& current=p.game.car;
        arch::SurfacePoint deck;
        bool onLoop=current.state.body.r.c.z<.05&&archOpen(current.spec.road)&&
            arch::query(current.state.body.p,3.8,deck)&&deck.face&&deck.height>.1&&
            dot(deck.up,current.state.body.r.c)>.7;
        if(!p.carActions&&!p.game.blind()&&(current.state.ev.cut||(current.state.body.r.c.z<.05&&!onLoop))){
            bool hit=p.game.stageImpact(p.game.car);
            double half=p.padHints()?(hit?306:219):(hit?279:203);
            rect(W*.5-half,H-127,half*2,47,ink,.84,8);
            double k=W*.5-half+20;
            if(hit){
                p.hit(k-12,H-127,158,47,Click::KeyAction,int(Key::Reveal));
                k=hint(p.padHints()?"A + X":p.bindings.current.title(Key::Reveal),"Review impact",k,H-104);
            }
            k=hint(p.driveBinding(Key::Inspect,PadKey::Down),"Inspect",k,H-104);
            k=hint(p.padHints()?"A + Y":p.bindings.current.title(Key::Tow),"Tow",k,H-104);
            hint(p.driveBinding(Key::Reset,PadKey::Y),p.game.retry?"Retry point":"Fresh start",k,H-104);
        }
    }
    if(auto box=p.parkingInset())parkingView(p.game.shown(),*box,false);
    if(!force)playground::cameraLabel(p);
    if(p.carActions)carControls(p);
    else if(force)p.tires.badge(p);
    else readouts(p);
}

void replayBar(Pilot& p){
    auto& g=p.game;auto& state=g.shown().state;
    double W=p.width,H=p.height;
    if(p.paired()){
        gradient(0,0,W,156,ink,ink,.82,0.,true);
        p.experiment.title(p,H-165);
    }else{
        fine(p.experiment.watching()?"TEST   /   "+p.experiment.setting():"REPLAY",44,42,accent);text(stamp(spec::tick*g.playHead),44,76,33,white,Digits);
        text(fmt("%.0f km/h",norm(state.v)*3.6),W-47,52,29,white,Digits,1);
    }
    double x=46,y=H-140,w=W-2*x;
    rect(x-18,y-25,w+36,139,ink,.86,10);
    auto action=[&](string k,string label,double xx,double yy,Key key,double cw=0.){
        double next=hint(k,label,xx,yy,cw);p.hit(xx-3,yy-20,next-xx-8,40,Click::KeyAction,int(key));return next;
    };
    const bool pad=p.padHints()||p.resumeProgress>0.;
    double n=action(pad?"A":"SPACE",g.playing?"Pause":"Play",x+8,y+7,Key::Space,pad?32:66);
    n=action("← →","Seek",n,y+7,Key::Right,43);
    n=action("↑ ↓",fmt("%g×",g.playback),n,y+7,Key::Faster,43);
    n=action(pad?"LB":"I","Inspect",n,y+7,Key::Inspect);
    if(!g.blind()){
        n=action(pad?"X":"TAB","Graphs",n,y+7,Key::Strip,pad?32:48);
        if(!p.experiment.watching()){
            double start=n;
            n=action(pad?"HOLD Y":"RETURN","Drive from here",n,y+7,Key::Accept,74);
            if(p.resumeProgress>0.)bar(start,y+26,n-start-24,p.resumeProgress,amber,4);
        }else n=action("Y",p.experiment.nextView(g),n,y+7,Key::Ghost);
    }
    action(pad?"B":"P","Return",n,y+7,Key::Replay);
    text(stamp(g.playHead*spec::tick)+"   /   "+stamp(g.run.size()*spec::tick),x+w-7,y+7,18,white,Digits,1);
    p.scrubX=x+8;p.scrubW=w-16;
    double f=double(g.playHead)/max(1,g.run.size());
    bar(p.scrubX,y+58,p.scrubW,f,accent,6);circle(p.scrubX+p.scrubW*f,y+61,9,white);
    p.hit(p.scrubX-9,y+34,p.scrubW+18,51,Click::Seek);
    if(!g.blind()&&!p.experiment.watching())action(pad?"L3":"W","What if?",x+8,y+91,Key::W);
    else text("2 ms",x+7,y+91,12,dim,Mono);
    if(!g.blind()&&(!pad||!p.plot.open))action(pad?"OPT":"F7","Photo mode",x+165,y+91,Key::Photo,pad?44:36);
    const char* tip=p.paired()?(pad?"LT / RT  Step one tick      RS  Orbit      LS ↑ ↓  Distance":"Drag to orbit     ·     Scroll to zoom     ·     ,  and  .  step one tick"):
        p.tires.showing(p)?(pad?"LT / RT  Step one tick      RB  Exit tire view      RS  Orbit":"Drag to scrub     ·     C  Exit tire view     ·     ,  and  .  step one tick"):
        pad?"LT / RT  Step one tick      RB  Camera      RS  Look around":"Drag to scrub     ·     ,  and  .  step one tick";
    text(tip,x+w-7,y+91,13,muted,Medium,1);
}
void inspector(Pilot& p){
    auto& c=p.game.shown();auto& s=c.state;
    auto& w=s.wheels[p.corner];auto& l=w.damage;
    double W=p.width,H=p.height;
    {
        ui::Background shadeLayer;
        gradient(0,0,655,H,ink,ink,.97,0);
        gradient(0,H-148,W,148,ink,ink,0,.79,true);
    }
    double x=48,y=H*.5-338,tw=346;
    bool force=p.tires.showing(p);
    {
        ui::Background shadeLayer;
        gradient(0,0,W,176,ink,ink,.86,.27,true);
        gradient(0,176,W,54,ink,ink,.27,0.,true);
    }
    if(force)p.tires.plot(p);
    fine("INSPECTION",x,y,accent);
    text(force?"Tire forces":"Vehicle",x,y+56,44,white,Bold,0,-1.23);
    rect(x-14,y+105,tw+28,514,ink,.79,10);
    for(int i=0;i<4;i++){
        double t=x+i*(tw+10)/4;
        bool selected=i==p.corner;
        rect(t,y+123,79,41,selected?accent:white,selected?1:.102,6);
        text(wheelName(i),t+39.5,y+143,17,white,Bold,.5);
        p.hit(t,y+123,79,41,Click::KeyAction,int(Key::One)+i);
    }
    if(force)p.tires.card(p);
    else{
    int id=0;
    auto pair=[&](string key,string value,bool warning=false){
        double top=y+196+id++*34;
        text(key,x+3,top,16,muted,Medium);text(value,x+tw-4,top,16,warning?amber:white,Mono,1);
    };
    double toe=staticToe(w,p.corner);
    double tireDepth=0;for(auto& b:w.tire.band)tireDepth+=b.depth/3;
    pair("Static toe",w.detached?"—":fmt("%+.3f°",toe),!w.detached&&abs(toe)>.3);
    pair("Camber",fmt("%+.2f°",w.camber/deg));
    pair("Tie rod",front(p.corner)?fmt("%+.2f mm",l.tie*1000):"—",abs(l.tie)>.00025);
    pair("Mount offset",fmt("%.2f mm",norm(l.mount)*1000),norm(l.mount)>.0003);
    pair("Rim runout",fmt("%.2f mm",w.tire.runout*1000),w.tire.runout>.0002);
    pair("Pressure",fmt("%.1f kPa",w.tire.kPa),w.tire.kPa<210);
    pair("Tread depth",fmt("%.2f mm",1e3*tireDepth),tireDepth<.002);
    pair("Hub",w.detached?"Detached":l.broken?"Failed":"Attached",w.detached||l.broken);
    rect(x,y+456,tw,1,line);
    fine("BODY",x+2,y+483);
    auto sum=[&](string label,string str,double dy,bool warn){
        text(label,x+2,y+dy,16,muted,Medium);text(str,x+tw-4,y+dy,16,warn?amber:white,Mono,1);
    };
    double residual=survey(s.shell).permanent;for(auto& j:s.shell.node)residual=max(residual,norm(j.set));
    sum("Deepest dent",fmt("%.1f mm",1000*residual),521,residual>.015);
    sum("Crush work",fmt("%.2f kJ",s.shell.crushWork*.001),555,false);
    sum("Propulsion",s.ev.cut?"Cut off":"Available",589,s.ev.cut);
    }
    bool pad=p.padHints();
    bool exposed=force?p.tires.cutaway:p.xray;
    button(p,string(pad?"A    ":"SPACE    ")+(exposed?"Show body":"Show suspension"),x-14,y+640,tw+28,53,Click::KeyAction,int(Key::Space),true);
    button(p,string(pad?"X    ":"Q    ")+(p.game.stageImpact(p.game.shown())?"Review impact":"Crash lab"),W-283,95,250,51,Click::KeyAction,int(Key::Reveal),true);
    rect(W-547,95,250,51,ink,.67,7);
    button(p,string(pad?"Y    ":"R    ")+(force?"Vehicle damage":"Tire forces"),W-547,95,250,51,Click::KeyAction,int(Key::Reset),false);
    double k=hint(pad?"RS":"DRAG","Orbit",x,H-54,pad?36:59);k=hint(pad?"LS":"SCROLL","Zoom",k,H-54,pad?36:76);
    k=hint(pad?"LB  RB":"[  ]","Corner",k,H-54,pad?66:49);
    if(force)k=hint("← →","Reading",k,H-54,50);
    hint(pad?"B":"I",force?(p.inspectorFrom==Screen::Replay?"Replay with forces":p.inspectorFrom==Screen::Drive?"Drive with forces":"Back"):"Back",k,H-54);
    p.hit(W-151,23,122,50,Click::Back);hint(pad?"B":"ESC","Back",W-138,48,46);
}
// Compare against the flush lane, never against a hand-drawn ideal path.
void tracePlot(const Trace& a,const Trace& b,int at,bool load,double x,double y,double w,double h,const Trace* extra=nullptr){
    double high=load?10.:.2,low=0;
    auto read=[&](const Observation& dot){return load?dot.load*.001:dot.offset;};
    for(auto line:{&a,&b,extra})if(line)for(auto& tick:line->data){
        high=max(high,read(tick));low=min(low,read(tick));
    }
    double margin=(high-low)*.094;
    high+=margin;low-=margin;
    auto py=[&](double v){return y+h*(1.-(v-low)/(high-low));};
    auto px=[&](int i){return x+w*double(i)/max(a.end(),b.end());};
    for(int k=0;k<5;k++)rect(x,y+k*h*.25,w,1,white,.095);
    for(int k=0;k<6;k++)rect(x+k*w*.2,y,1,h,white,.072);
    rect(x,py(0),w,1,white,.22);
    auto drawLine=[&](const Trace& line,RGB tint,bool muted=false){
        std::vector<V> path;
        for(int i=0;i<line.end();i+=load?1:6)path.emplace_back(px(i),py(read(line.data[i])));
        path.emplace_back(px(line.end()),py(read(line.data.back())));
        stroke(path,tint,muted?2.5:3.,muted?.65:1.);
        if(at>=0&&!muted){
            int k=min(at,line.end());
            circle(px(k),py(read(line.data[k])),4.5,tint);
        }
    };
    if(extra)drawLine(*extra,dim,true);
    drawLine(a,ice);drawLine(b,accent);
    if(at>=0)rect(px(at)-.5,y,1,h,white,.48);
    text("0 s",x,y+h+17,14,dim,Medium);
    text(fmt("%.3f s",b.data.back().time),x+w,y+h+17,14,dim,Digits,1);
    text(fmt(load?"%.1f kN":"%+.2f m",high),x+6,y+11,13,muted,Medium);
}
void assessment(Pilot& p){
    auto& g=p.game;
    double x=p.width*.508,w=min(735.,p.width-x-60),y=p.height*.5-265;
    if(g.blind()){
        if(p.compareMask!=3)return;
        y+=87;
        rect(x,y,w,288,ink,.91,12);
        fine("YOUR CALL",x+32,y+40,accent);
        text("Which car had the bent link?",x+31,y+92,29,white,Bold,0,-.8,1,w-62);
        text("Pick a car to see both paths.",x+32,y+138,19,muted);
        button(p,p.padHints()?"LB     Car A":"A     Car A",x+32,y+190,w*.5-39,58,Click::KeyAction,int(Key::A),false);
        button(p,p.padHints()?"RB     Car B":"B     Car B",x+w*.5+7,y+190,w*.5-39,58,Click::KeyAction,int(Key::Park),false);
        return;
    }
    if(!g.study)return;
    const auto& study=*g.study;
    auto& base=study.lines[Comparison::ColdClean];
    auto& bent=study.lines[Comparison::ColdBent];
    double drift=bent.data.back().offset-base.data.back().offset;
    rect(x,y,w,528,ink,.932,12);
    int id=g.bentCar();
    fine(g.guess<0?"REVEALED":g.guess==id?"CORRECT":"ANSWER",x+33,y+39,g.guess==id?ice:accent);
    text(fmt("Car %c had the bent link",'A'+id),x+32,y+85,32,white,Bold,0,-.7,1,w-63);
    if(p.compareMask==3)text(fmt("Your offsets    A    %+.2f m       B    %+.2f m",g.driverOffsets[0],g.driverOffsets[1]),x+33,y+130,17,pale,Digits);
    rect(x+32,y+166,w-64,1,white,.15);
    fine("NO STEERING INPUT    /    50 M",x+33,y+198,muted,0,13);
    text(fmt("%+.2f m extra pull",drift),x+33,y+239,25,white,Bold);
    circle(x+w-195,y+239,5,ice);text("Intact",x+w-182,y+239,15,pale,Medium);
    circle(x+w-104,y+239,5,accent);text("Bent",x+w-91,y+239,15,pale,Medium);
    tracePlot(base,bent,-1,false,x+35,y+270,w-70,127);
    button(p,p.padHints()?"X     Inspect the experiment":"V     Inspect the experiment",x+32,y+445,w-64,54,Click::KeyAction,int(Key::Telemetry));
}
void comparison(Pilot& p){
    auto& bench=*p.game.study;
    const auto& original=bench.left();const auto& test=bench.right();
    bool impact=bench.stage==Comparison::Impact,fixed=bench.stage==Comparison::Repair;
    const auto& a=original.data[min(bench.index,original.end())];
    const auto& b=test.data[bench.index];
    double W=p.width,H=p.height,y=H*.5-423,x=42,w=438;
    gradient(0,0,W,166,ink,ink,.87,0,true);
    gradient(0,H-200,W,200,ink,ink,0,.91,true);
    const char* names[]={"Curb strike","Tire history","Matched tires","Link repaired"};
    const char* explain[]={"Same save, edge present or flush.","Same pose and speed. Tire histories retained.",
        "Same start, pressure and temperature.","Same bent car with only its tie rod reset."};
    rect(x-19,y+5,w+38,730,ink,.926,13);
    fine("CONTROLLED RUN    /    60 KM/H",x+9,y+43,accent);
    text(names[bench.stage],x+7,y+90,36,white,Bold,0,-.83);
    text(explain[bench.stage],x+8,y+138,16,muted,Medium,0,0,1,w-16);
    double r=x+w-7;
    fine(impact?"FL LOAD":"LATERAL OFFSET",x+8,y+186,pale,0,13);
    text(fmt(impact?"%.2f kN":"%+.3f m",impact?b.load*.001:b.offset),r,y+186,18,white,Digits,1);
    tracePlot(original,test,bench.index,impact,x+9,y+211,w-18,108,fixed?&bench.lines[Comparison::ColdBent]:nullptr);
    text("Front left",x+9,y+380,17,white,Bold);
    text(impact?"Flush":"Intact",r-126,y+380,16,ice,Bold,1);
    text(impact?"Curb":fixed?"Repaired":"Bent",r,y+380,16,accent,Bold,1);
    int n=0;
    auto row=[&](string label,const char* format,double first,double second){
        double cy=y+418+30*n++;
        text(label,x+9,cy,15,muted,Medium);text(fmt(format,first),r-126,cy,15,ice,Mono,1);text(fmt(format,second),r,cy,15,white,Mono,1);
    };
    row("Tie rod set","%+.2f mm",a.link,b.link);
    row("Toe angle","%+.3f°",a.toe,b.toe);
    row("Slip angle","%+.3f°",a.slip,b.slip);
    row("Lateral force","%+.0f N",a.fy,b.fy);
    row("Wheel yaw moment","%+.0f Nm",a.yawMoment,b.yawMoment);
    row("Vehicle yaw rate","%+.2f°/s",a.yawRate,b.yawRate);
    row("Tread","%.2f °C",a.temperature,b.temperature);
    row("Pressure","%.2f kPa",a.pressure,b.pressure);
    rect(x+8,y+659,w-16,1,white,.17);
    string note=fixed?fmt("%.2f%% of excess drift removed",100*bench.recovery()):impact?
        fmt("Peak front-left load    %.2f kN",test.data[test.peak()].load*.001):
        fmt("Extra pull after 50 m    %+.3f m",test.data.back().offset-original.data.back().offset);
    text(note,x+8,y+696,17,pale,Bold);
    double tx=537,tw=min(198.,(W-725.)/4);
    for(int i=0;i<4;i++){
        double x0=tx+i*tw;bool active=i==bench.stage;
        rect(x0,y+12,tw-6,43,active?accent:ink,active?1:.75,7);
        text(std::to_string(i+1)+"  "+names[i],x0+(tw-6)*.5,y+33,16,white,Bold,.5,0,1,tw-17);
        p.hit(x0,y+12,tw-6,43,Click::KeyAction,int(Key::One)+i);
    }
    hint(p.padHints()?"B":"ESC","Back",W-147,y+34,44);p.hit(W-155,y+10,134,48,Click::Back);
    double lineY=H-105;
    p.scrubX=45;p.scrubW=W-90;
    double t=double(bench.index)/test.end();
    bar(p.scrubX,lineY,p.scrubW,t,accent,5);circle(p.scrubX+t*p.scrubW,lineY+2,8,white);
    p.hit(36,lineY-16,W-72,38,Click::Seek);
    double k=hint(p.padHints()?"A":"SPACE",bench.playing?"Pause":"Play",45,H-51,p.padHints()?33:67);
    p.hit(42,H-72,k-50,44,Click::KeyAction,int(Key::Space));
    k=hint("← →","Seek",k,H-51,42);
    k=hint(p.padHints()?"LB  RB":",  .","Step 2 ms",k,H-51,p.padHints()?66:47);
    if(p.padHints())k=hint("↑ ↓","Test",k,H-51,43);
    k=hint(p.padHints()?"X":"Y",bench.ghost?"Hide ghost":"Show ghost",k,H-51);
    hint(p.padHints()?"Y":"R",impact?"Peak load":"End",k,H-51);
    text(fmt("%.3f / %.3f s     %.3g×",b.time,test.data.back().time,impact?.125:.5),W-43,H-51,18,white,Digits,1);
}


void result(Pilot& p){
    auto& g=p.game;auto& prog=g.progress;auto& r=prog.result;
    double W=p.width,H=p.height,x=62,t=H*.5-308;
    bool test=g.mode==Mode::Compare;
    {
        ui::Background shadeLayer;
        rect(0,0,W,H,ink,.27);gradient(0,0,.76*W,H,ink,ink,.94,0);
    }
    if(g.mode==Mode::Trials){
        trials::summary(p,x,t);
        const char* labels[]={"Try again","Next test","Watch replay","Continue in free drive","Challenges"};
        const char* dayLabels[]={"Next test","Retry this test","Watch replay","Service and continue","Continue in free drive","Restart day","Test days"};
        if(g.onDay())trials::condition(p,t);
        for(int i=0;i<p.rowCount();++i)menuItem(p,i,g.onDay()?dayLabels[int(p.dayAction(i))]:labels[i],x,t+290+i*58,375,51,"",true);
        bool pad=p.padHints();
        if(!g.onDay()){
            rect(x+397,t+290+2*58,284,51,ink,.88,7);
            button(p,pad?"R3    Compare with gold":"G    Compare with gold",x+397,t+290+2*58,284,51,Click::KeyAction,int(Key::Reverse),false);
        }
        double k=hint(pad?"X":"I","Inspect",x,H-54);
        if(g.stageImpact(g.car))k=hint(pad?"RB":"Q","Review impact",k,H-54);
        if(!pad){k=hint("K","Save drive",k,H-54);hint("E","Export CSV",k,H-54);}
        else{k=hint("LB","Replay",k,H-54);hint("B",g.onDay()?"Test days":"Challenges",k,H-54);}
        return;
    }
    if(g.mode==Mode::Lap){
        lapview::analysis(p);
        string labels[]={g.drill?"Retry section":"Try again","Watch replay",
                         g.drill?"Continue in free drive":"Practice  ·  "+lapview::range(p.lapSelection),
                         g.drill?"Return to full lap":"Continue in free drive","Challenges"};
        for(int i=0;i<p.rowCount();++i){
            if(i==2&&!g.drill&&!g.startsAt(p.lapSelection)){
                auto y=t+300+i*58;
                rect(x,y,389,51,ink,.65,7);
                if(p.cursor==i)border(x,y,389,51,amber,.76,7);
                text("Choose a start you reached",x+20,y+25.5,20,amber,Medium);
            }else menuItem(p,i,labels[i],x,t+300+i*58,389,51,"",true);
        }
        double k=hint(p.padHints()?"X":"I","Inspect",x,H-54);
        if(!p.padHints()){k=hint("K","Save drive",k,H-54);hint("E","Export CSV",k,H-54);}
        else hint("B",g.drill?"Return to lap":"Challenges",k,H-54);
        return;
    }
    fine(test?fmt("CAR %c    /    BLIND COMPARISON",g.comparison+'A'):modeName(g.mode),x,t,accent);
    text(r.message,x,t+66,52,white,Bold,0,-1.71,1,min(660.,W*.42));
    string value=stamp(r.seconds),context=fmt("Peak speed    %.1f km/h",prog.peak);
    if(g.mode==Mode::Sprint){
        value=fmt("%.3f s",r.seconds);
        context=fmt("0–100 km/h    %.3f s      /      %.1f km/h at finish",prog.t100,r.value);
    }else if(g.mode==Mode::Precision){
        value=fmt("%+.2f m",r.value);
        context=r.value>0?"Beyond the stop line":"Short of the stop line";
    }else if(test){
        value=g.blind()?fmt("Car %c",g.comparison+'A'):fmt("%+.2f m",r.value);
        context=g.blind()?(p.compareMask==3?"Which car pulled to one side?":"Try the other car before revealing."):
            (abs(g.car.state.wheels[0].damage.tie)>.0005?"Bent front-left tie rod":"Intact steering");
    }
    text(value,x,t+150,51,r.valid?ice:amber,Digits,0,-1.64);
    text(context,x,t+210,18,pale,Medium,0,0,1,W*.45);
    if(r.newBest)fine("PERSONAL BEST",x,t+256,ice);
    else if(test&&!g.blind())text("Positive displacement is left of the original line.",x,t+254,16,muted,Medium);
    const char* standard[]={"Try again","Watch replay","Continue in free drive","Challenges"};
    const char* compare[]={"Try the other car",g.blind()?"Reveal A and B":"Inspect the experiment","Watch replay","Inspect vehicle","Challenges"};
    if(test)assessment(p);
    for(int i=0;i<p.rowCount();i++)menuItem(p,i,test?compare[i]:standard[i],x,t+300+i*58,366,51,"",true);
    if(p.padHints()){
        double k=hint("↑ ↓","Choose",x,H-54,43);k=hint("A","Select",k,H-54);
        if(!test)hint("X","Inspect",k,H-54);
    }else if(!test){
        double k=hint("K","Save drive",x,H-54);k=hint("I","Inspect",k,H-54);hint("E","Export CSV",k,H-54);
    }
}
}
void Pilot::mapSheet(){mapRoads(1.,true);}
void Pilot::drawPin(V pin){
    circle(pin.x,pin.y,17+sin(time*3)*2.,accent,.25);
    circle(pin.x,pin.y,10,white);circle(pin.x,pin.y,7.2,accent);
    auto marker=heading(pin.z);
    V a=pin.flat();polygon({a+marker*23,a+marker*12+left(marker)*5,a+marker*12-left(marker)*5},accent);
}
void Pilot::draw(){
    switch(screen){
    case Screen::Home:title(*this);break;
    case Screen::Discover:discover.draw(*this);break;
    case Screen::Tour:mountains.draw(*this);break;
    case Screen::Log:drawLog();break;
    case Screen::Highlights:album.draw(*this);break;
    case Screen::Studio:studioMenu(*this);break;
    case Screen::Comparison:comparison(*this);break;
    case Screen::Lab:drawLab();break;
    case Screen::Drive:driving(*this);break;
    case Screen::Pause:pauseMenu(*this);break;
    case Screen::Library:shelf.draw(*this);break;
    case Screen::Repeat:experiment.draw(*this);break;
    case Screen::School:school.draw(*this);return;
    case Screen::Coach:lesson.draw(*this);return;
    case Screen::Photo:photo.draw(*this);return;
    case Screen::Stations:stationMenu(*this);break;
    case Screen::Events:challengeMenu(*this);break;
    case Screen::Settings:if(bindings.open)bindings.draw(*this);else configMenu(*this);break;
    case Screen::Help:controlsMenu(*this);break;
    case Screen::Inspect:inspector(*this);break;
    case Screen::Replay:
        if(picker.active())picker.draw(*this);
        else if(plot.open)plot.draw(*this);
        else{driving(*this);replayBar(*this);}
        break;
    case Screen::Result:result(*this);break;
    }
    if(shelf.busy())shelf.status(*this);
    else if(screen==Screen::Drive&&game.tireFault&&!hideHUD&&game.car.state.tick<Game::faultAt&&
            game.mode==Mode::Free&&game.loc==Location::Straight){
        double seconds=(Game::faultAt-game.car.state.tick)*spec::tick;
        auto wheel=wheelName(Controls::damagedCorner(game.tireFault));
        rect(width*.5-163,108,326,47,ink,.91,9);
        text(fmt("%s   Pressure loss in %.1f s",wheel,std::ceil(seconds*10.)/10.),width*.5,131,18,white,Digits,.5);
    }
    else if(noticeLeft>.001&&!game.notice.empty()){
        double w=clamp(34.+10.3*game.notice.size(),140.,width*.74);
        double y=screen==Screen::Drive||screen==Screen::Replay?132:height-118;
        if(screen==Screen::Lab)y=height-301;
        if(screen==Screen::Library)y=.5*(height-900)+769;
        rect(.5*(width-w),y-23,w,46,ink,.91,9);
        text(game.notice,width*.5,y,17,white,Medium,.5,0,1,w-18);
    }
}
}

