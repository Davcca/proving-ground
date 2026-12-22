#include "lane_editor.hpp"
#include "gust.hpp"
#include "playground.hpp"
#include "lane_objects.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include "weather.hpp"

namespace pg::art {
using namespace ui;
namespace b=builder;
namespace {
constexpr int sections=40,angle=60;
constexpr RGB space=0x0b1014,gold=0xffc15d;
constexpr RGB chips[]{
    0x9ca5ae,0x5987ba,0xb7bbb4,0xeab54f,0x8c949d,0xc0986a,
    0x859d55,0xb3867b,0x88cff6,0xf6fcff,0x967253,0x3f98ce,0x807d76
};
static_assert(std::size(chips)==int(Surface::Count));
const char* kits[]={"My car","Road","Circuit","Raised","Raised +20 mm"};
static_assert(std::size(kits)==int(b::Kit::Count));
const char* fields[]={"Layout","Section","Shape","Height","Left surface","Right surface","Loose depth","Objects at exit","Start speed","Starting line","Suspension","Weather","Crosswind"};
static_assert(std::size(fields)==LaneEditor::Rows);

// The follow camera can be two bays past the stopped car. Sample the
// air where the ball is, even when it rises above the outlets. Draw its
// actual width against the pin marks, not a predicted landing point.
void shotCard(const Car& car,const b::Tally& tally,const playground::Shot& shot,double x,double y,double w){
    const auto& road=car.spec.road;
    const auto& track=road.track;
    V pos=shot.centre;
    double wind=gust::velocity(track,pos);
    double height=max(0.,pos.z-shot.radius-elevation(road,pos));
    double offset=pos.y-b::center;
    bool calm=abs(wind)<.05;
    text("Air at ball",x+16,y+20,17.,white,Bold);
    text(calm?"Still":fmt("%.1f m/s  %s",abs(wind),wind>0?"left":"right"),x+114,y+20,16.4,
        calm?muted:wind>0?ice:gold,Digits);
    text(height<.005?"On ground":fmt("%.2f m up",height),x+w-16,y+20,16.,white,Digits,1);
    int target=-1;
    for(int i=0;i<b::count;++i)if(b::target(track.props(i))){
        target=i;if(b::LaneObjects::line(i)+shot.radius>=pos.x)break;
    }
    const double mid=x+w*.5,cy=y+57,range=max(3.,ceil(abs(offset)+shot.radius)),px=(w-36)*.5/range;
    rect(x+18,cy-1,w-36,2,white,.25);
    for(int i=-int(range);i<=int(range);++i){
        double r=i?3.:10.;
        rect(mid+i*px-1,cy-r,2,2*r,white,i?.34:.9);
    }
    double ball=mid-offset*px;
    rect(ball-shot.radius*px,cy-8,2*shot.radius*px,16,ice,.38,4.);
    circle(ball,cy,5.,ice);
    if(target>=0){
        auto& lay=b::placed(track);
        int k=b::LaneObjects::id(target);
        for(int j=k;j<=k+1;++j)if(lay.contains(j)){
            bool hit=tally.tipped&(1u<<(j-b::LaneObjects::first));
            double rx=mid-(lay.at(j).foot.y-b::center)*px;
            rect(rx-2.,cy-13.,4.,26.,space,.75,2.);
            if(hit)rect(rx-8.,cy-2.,16.,4.,ice,1.,2.);
            else rect(rx-1.6,cy-12.,3.2,24.,gold,1.,1.);
        }
        double d=b::LaneObjects::line(target)-pos.x;
        text(fmt("%.1f m %s %s",abs(d),d>=0?"to":"past",lay.contains(k+1)?"pins":"pin"),
            x+w-16,y+95,16.,d>=0?gold:muted,Digits,1);
    }else text(fmt("%.1f km/h",shot.kmh),x+w-16,y+95,16.,muted,Digits,1);
    text(abs(offset)<.005?"Ball on centre":fmt("Ball   %.2f m %s",abs(offset),offset>0?"left":"right"),
         x+16,y+95,16.,ice,Digits);
}
}
void LaneEditor::open(const Game& g){
    draft={};past.clear();future.clear();row=0;view=0;preview.reset();
    recent.open(g.data);
    if(recent.n)draft.plan=recent.plans[0];
    if(g.car.spec.road.track.enabled&&g.mode==Mode::Free){
        auto& m=draft.plan;
        m.track=g.car.spec.road.track;m.sky=g.car.spec.road.weather;
        m.cm=g.launchCM;m.kmh=g.flying?g.entryKmh:0;
        m.kit=b::Kit::Personal;
        if(g.loopKit){
            for(int i=1;i<int(b::Kit::Count);++i){
                auto q=m;q.kit=b::Kit(i);
                if(q.suspension()==g.loopKit){m=q;break;}
            }
        }
        if(!m.valid())draft={};
    }
    int m=draft.plan.match(),r=recent.index(draft.plan);
    draft.source=m>=0&&draft.plan==b::preset(m)?m:r>=0?b::choices+r:m;
}
void LaneEditor::stage(Step next){
    if(!next.plan.valid()||next.index<0||next.index>=b::count||next==draft)return;
    if(next.plan!=draft.plan){
        if(past.size()>=96)past.erase(past.begin());
        past.push_back(draft);
        future.clear();
    }
    draft=next;
}
bool LaneEditor::paste(std::string_view code){
    auto plan=b::Plan::parse(code);
    if(!plan)return false;
    int m=plan->match(),r=recent.index(*plan);
    stage({*plan,0,m>=0&&*plan==b::preset(m)?m:r>=0?b::choices+r:m});
    return true;
}
void LaneEditor::replay(bool redo){
    auto& from=redo?future:past;
    auto& to=redo?past:future;
    if(from.empty())return;
    to.push_back(draft);draft=from.back();from.pop_back();
}
void LaneEditor::adjust(int kmh){
    auto next=draft;
    next.plan.kmh=clamp(draft.plan.kmh+kmh,0,200);
    stage(next);
}
void LaneEditor::change(int d){
    auto next=draft;
    auto& a=next.plan;auto& m=a.track.bays[next.index];
    switch(row){
    case Course:
        next.source=draft.source<0?(d>0?0:b::choices+recent.n-1):
            wrapI(draft.source+d,b::choices+recent.n);
        a=next.source>=b::choices?recent.plans[next.source-b::choices]:b::preset(next.source);
        next.index=0;
        break;
    case Section:next.index=wrapI(next.index+d,b::count);break;
    case Profile:
        m.shape=b::Shape(wrapI(int(m.shape)+d,b::shapes));
        if(m.shape==b::Shape::Flat)m.level=0;
        else if(!m.level)m.level=3;
        else if(!m.directional())m.level=abs(int(m.level));
        if(m.shape==b::Shape::Bed&&!soil::loose(Surface(m.left))&&!soil::loose(Surface(m.right)))
            m.left=m.right=uint8_t(Surface::Snow);
        break;
    case Height:
        if(!m.level){if(d<0)return;m.shape=b::Shape::Roll;m.level=1;}
        else if(m.shape==b::Shape::Rollers){
            int level=clamp(abs(int(m.level))+d,1,b::levels);
            m.level=m.level<0&&level<=6?-level:level;
        }else m.level=(m.level<0?-1:1)*clamp(abs(int(m.level))+d,1,b::levels);
        break;
    case Left:m.left=uint8_t(wrapI(int(m.left)+d,int(Surface::Count)));break;
    case Right:m.right=uint8_t(wrapI(int(m.right)+d,int(Surface::Count)));break;
    case Cover:{
        if(!m.acceptsCover())return;
        // A continuous dial pairs soft and firm versions at each end.
        int n=(m.cover&b::Bay::hard)?13-int(m.cover&7):int(m.cover);
        n=wrapI(n+d,13);
        m.cover=n>6?b::Bay::hard|(13-n):n;break;
    }
    case Objects:a.track.setProps(next.index,b::Props(wrapI(int(a.track.props(next.index))+d,int(b::Props::Count))));break;
    case Speed:adjust(5*d);return;
    case Offset:a.cm=approachLine::normalize(Location::Custom,a.cm-d*approachLine::step);break;
    case Springs:a.kit=b::Kit(wrapI(int(a.kit)+d,int(b::Kit::Count)));break;
    case Wind:m.flow(wrapI(m.air()+b::Bay::winds+d,1+2*b::Bay::winds)-b::Bay::winds);break;
    case Sky:a.sky=Weather(wrapI(int(a.sky)+d,int(Weather::Count)));break;
    default:return;
    }
    if(!m.acceptsCover())m.cover=0;
    stage(next);
}
void LaneEditor::click(int op){
    if(op==angle){view=wrapI(view+1,3);return;}
    if(op>=sections&&op<sections+b::count){draft.index=op-sections;return;}
    if(op<0||op>=Rows*3)return;
    row=op/3;
    if(int d=op%3-1)change(d);
}
bool LaneEditor::handle(Pilot& p,Key k){
    switch(k){
    case Key::Down:case Key::Up:row=wrapI(row+(k==Key::Down?1:-1),Rows);return true;
    case Key::Right:case Key::Left:change(k==Key::Right?1:-1);return true;
    case Key::D:case Key::A:draft.index=wrapI(draft.index+(k==Key::D?1:-1),b::count);return true;
    case Key::FrameBack:case Key::FrameNext:adjust(k==Key::FrameNext?1:-1);return true;
    case Key::W:case Key::S:{
        auto q=draft;
        q.plan.sky=Weather(wrapI(int(q.plan.sky)+(k==Key::W?1:-1),int(Weather::Count)));
        stage(q);return true;
    }
    case Key::Space:{
        auto q=draft;
        if(q.index==b::count-1){p.notify("Last section. Select an earlier one to copy.");return true;}
        q.index++;
        q.plan.track.bays[q.index]=bay();
        q.plan.track.setProps(q.index,draft.plan.track.props(draft.index));
        stage(q);return true;
    }
    case Key::Reset:{
        auto q=draft;
        auto& m=q.plan.track.bays[q.index];
        if(m.directional())m.level=-m.level;
        m.mirrorSurface();
        auto& lane=q.plan.track;
        lane.setProps(q.index,b::mirror(lane.props(q.index)));
        if(q==draft)p.notify("Both sides already match",1.);
        else stage(q);
        return true;
    }
    case Key::Reverse:p.school.open(p);return true;
    case Key::Inspect:click(angle);return true;
    case Key::Rear:case Key::UndoLane:replay(false);return true;
    case Key::Camera:case Key::RedoLane:replay(true);return true;
    case Key::CopyLane:{
        auto code=draft.plan.code();
        if(code.empty())return true;
        NSPasteboard* board=NSPasteboard.generalPasteboard;
        [board clearContents];
        BOOL ok=[board setString:[NSString stringWithUTF8String:code.c_str()] forType:NSPasteboardTypeString];
        p.notify(ok?"Lane code copied":"Could not copy the lane code",1.85);
        return true;
    }
    case Key::PasteLane:{
        NSString* value=[NSPasteboard.generalPasteboard stringForType:NSPasteboardTypeString];
        auto text=value.length<=96?[value UTF8String]:nullptr;
        bool ok=text&&paste({text,[value lengthOfBytesUsingEncoding:NSUTF8StringEncoding]});
        p.notify(ok?"Lane imported":"Paste a complete PG1–PG4 lane code",1.85);
        return true;
    }
    default:return false;
    }
}
void LaneEditor::drive(Pilot& p){
    const auto plan=draft.plan;
    if(!plan.valid()){p.notify("Check the lane before driving");return;}
    if(p.stationChanges){
        p.game.flags^=p.stationChanges;
        p.savePreferences();
    }
    // Only the lane owns these suspension and weather choices.
    p.game.restart(Mode::Free,Location::Custom,plan.kmh>0,plan.kmh,97,0,plan.suspension(),plan.cm,plan.track,plan.sky);
    bool write=recent.insert(plan)||recent.loadedBackup;
    bool ok=!write||p.game.data.empty()||recent.save(p.game.data);
    p.flying=plan.kmh>0;
    p.driveStart();
    if(!ok)p.notify("Could not save this lane. Copy its code in Build.");
}
void LaneEditor::frame(Pilot& p,Frame& f,double aspect){
    if(!preview){
        preview=std::make_shared<Game>();
        preview->setup=p.game.setup;
        preview->restart(Mode::Free,Location::Custom);
    }
    const auto& plan=draft.plan;
    auto& road=preview->car.spec.road;
    road.track=plan.track;road.weather=plan.sky;
    preview->car.state.clock=plan.track.windy()?p.time:0.;
    f.preview=preview;f.interpolated=sample(preview->car);
    f.inspection=true;f.garage=false;f.mirror=false;f.hideCar=true;f.lamps=false;
    V focus{b::begin+b::length*(draft.index+.5),b::center,bay().top()*.36};
    bool kick=bay().shape==b::Shape::Kick;
    if(row==Objects){
        focus.x+=6.8;focus.z+=.38;
    }else if(kick)focus.x+=5.82;
    // Look into the outlets across the road. Changing the direction
    // of the wind never leaves the camera behind an opaque cabinet.
    double side=bay().air()>0?1.:-1.;
    const V spot[]={{-7.5,17.*side,8.15},{-13.,2.*side,3.45},{-.25,-.01,20.}};
    const V up=view==2?Y:Z;
    const double scale=p.height/900.;
    double fov=2.*std::atan((view==1?.34:view==2?.485:.49)/min(1.7,scale))/deg;
    f.camera={focus+spot[view]*(row==Objects?.69:kick?.66:1.),focus,up,fov};
    f.camera.view=5;
    f.camera.shift=446./p.width;
    f.camera.raise=209./p.height;
    (void)aspect;
}
std::string LaneEditor::label(int i)const{
    const b::Plan& p=draft.plan;
    auto& q=bay();
    switch(i){
    case Course:{
        int r=draft.source-b::choices;
        if(r>=0&&r<recent.n&&p==recent.plans[r])return fmt("Recent %d",r+1);
        int n=p.match();
        return n<0?"Custom":b::recipes[n].name;
    }
    case Section:return fmt("%02d  /  %02d",draft.index+1,b::count);
    case Profile:
        if(q.shape==b::Shape::Rollers)return "Roller test";
        if(q.shape==b::Shape::Kick)return q.level>0?"Kick left":"Kick right";
        return std::string(b::names[int(q.shape)])+(q.level<0?"  ·  flipped":"");
    case Height:
        if(q.shape==b::Shape::Rollers)return rollers::name(q.level);
        if(q.shape==b::Shape::Kick)return fmt("%d mm",abs(kick::travelMM(q)));
        return q.mm()?fmt("%d mm",q.mm()):"Flat";
    case Left:return material(Surface(q.left)).name;
    case Right:return material(Surface(q.right)).name;
    case Cover:return !q.acceptsCover()?"—":!q.cover?"Off":fmt("%s%d mm",q.yields()?"":"Firm ",q.layerMM());
    case Speed:return p.kmh?fmt("%d km/h",p.kmh):"Standing";
    case Offset:return p.cm?fmt("%d cm %s",abs(p.cm),p.cm>0?"left":"right"):"Centre";
    case Springs:return kits[int(p.kit)];
    case Sky:return weather::name(p.sky);
    case Wind:return q.air()?fmt("%s  %d m/s",q.air()>0?"←":"→",abs(q.mps())):"Off";
    case Objects:return b::propNames[int(p.track.props(draft.index))];
    default:return {};
    }
}
void LaneEditor::draw(Pilot& p)const{
    const double W=p.width,H=p.height;
    const auto& a=draft.plan;
    const bool pad=p.padHints();
    const double x=54.,w=409.,l=513.,r=W-53.,span=r-l;
    const auto& m=bay();
    const int selected=draft.index;
    const auto pick=a.track.props(selected);
    const double base=H-345.;
    const double origin=(H-900.)*.5;
    text("Build a lane",x+5,origin+152,44,white,Bold,0,-1.45);
    text(!a.kmh&&rollers::stand(a.track)?"8 sections   /   16 m each   /   On the rig":
        "8 sections   /   16 m each   /   24 m run-up",x+6,origin+193,16,muted,Medium);
    auto toggle=[&](double xx,double y,double width,Key k,string name,bool on=false){
        rect(xx,y-17,width,34,white,on?.13:.065,6);
        text(name,xx+width*.5,y,15,on?ice:white,Bold,.5,0,1,width-12);
        p.hit(xx,y-18,width,36,Click::KeyAction,int(k));
    };
    if(p.navigator.available(p))toggle(x+w-141.,origin+154.,141.,Key::Options,pad?"OPTIONS  Route":"O   Route",true);
    for(int i=0;i<Rows;i++){
        double y=origin+233.+i*36.5+(i>0?5:0)+(i>=Speed?7:0);
        bool active=i==row;
        if(active)rect(x,y-17.5,w,35,accent,1.,7.);
        else if(i%2==0)rect(x,y-17.5,w,35,white,.042,6.);
        if(i==Section||i==Speed)rect(x+6,y-22.5,w-12,1,white,.13);
        text(i==Height&&m.shape==b::Shape::Rollers?"Free belts":i==Height&&m.shape==b::Shape::Kick?"Travel":fields[i],x+16,y,17.4,active?white:muted,active?Bold:Medium);
        if(i==Left||i==Right)circle(x+150,y,5.3,chips[i==Left?m.left:m.right]);
        text(label(i),x+w-123,y,18,white,Bold,.5,-.17,1,169.);
        if(i!=Cover||m.acceptsCover())for(int d:{-1,1}){
            double bx=x+w-123+103*d;
            stroke({{bx-3*d,y-5.},{bx+2*d,y},{bx-3*d,y+5}},white,1.8,active?1.:.6);
        }
        p.hit(x,y-18.2,w-247,36.4,Click::Lane,3*i+1);
        p.hit(x+w-194,y-18.2,147,36.4,Click::Lane,3*i+1);
        p.hit(x+w-247,y-18.2,53,36.4,Click::Lane,3*i);
        p.hit(x+w-47,y-18.2,47,36.4,Click::Lane,3*i+2);
    }
    const auto flags=p.game.flags^p.stationChanges;
    auto assist=[&](int n,uint32_t flag,Key key,std::string name){
        bool on=!(flags&flag);
        toggle(x+n*(w+9.)*.5,origin+739.,(w-9.)*.5,key,name+(on?"  on":"  off"),on);
    };
    assist(0,Controls::NoABS,Key::One,pad?"L3   ABS":"1   ABS");
    assist(1,Controls::NoTC,Key::Two,pad?"R3   Traction":"2   Traction");
    text("Driving saves this layout to your six most recent.",x+5,origin+782,15,muted,Medium,0,0,1,w-6);

    // All geometry and samples refer to the current draft. Orbiting this
    // preview never moves, resets or advances the player's parked car.
    auto heading=fmt("SECTION  %02d",selected+1);
    rect(l,122,135,31,space,.87,5);
    text(heading,l+67.5,137,14,ice,Bold,.5,1.35);
    if(pick!=b::Props::Empty){
        rect(l+144,122,184,31,space,.87,5);
        text(label(Objects),l+236,137,16.,white,Bold,.5);
    }
    string angleName=std::array{"Side","Approach","Overhead"}[view];
    rect(r-159,119,159,38,space,.88,7);
    text((pad?"RS ↑   ":"I    ")+angleName+"    ›",r-79,138,16,white,Medium,.5);
    p.hit(r-159,118,159,40,Click::Lane,angle);
    double labelY=base-60.;
    gradient(468,labelY-80,W-468,143,space,space,0.,.92,true);
    text(label(Profile),l,labelY,31,white,Bold,0,-.8,1,span*.42);
    if(m.cover)text(fmt("+ %d mm   /   %s",m.layerMM(),m.yields()?"Loose":"Firm"),l+span*.45,labelY+2,18.5,
                    m.yields()?gold:ice,Bold,0,0,1,span*.3);
    text(fmt("%d – %d m",16*selected,16*selected+16),r,labelY,17.5,white,Digits,1);
    int matched=a.match();
    string info=matched<0?"Compare a section against flat ground in What if? after driving.":b::recipes[matched].hint;
    if(row==Cover){
        if(!m.acceptsCover())info=m.shape>=b::Shape::Bed?
            "Choose a shape from Flat to Rock ledges. Soft and firm beds have their own depth.":
            "Select snow, mud or gravel on at least one side to add depth.";
        else if(!m.cover)info="Add up to 180 mm of loose snow, gravel or mud. Go left for a firm comparison.";
        else if(m.yields())info="Wheels dig into the loose layer. The shape underneath sets the deepest possible rut.";
        else info="The same surface holds its shape. Switch back to loose to dig into it.";
    }
    if(row==Height&&!m.level)info="This section is flat. Adjust height to add a crest, or choose another shape.";
    if(row==Left||row==Right)info="Surfaces meet at the centreline. Use the starting line to split a tire between them.";
    if(row>=Profile&&row<=Right&&m.shape==b::Shape::Bed)
        info="Snow, gravel and mud take tire tracks. Other surfaces hold their shape.";
    if(row>=Profile&&row<=Right&&m.shape==b::Shape::Kick){
        info=fmt("A rear tire moves the plate %d mm %s. %s mirrors the section. The split between surfaces moves too.",
                 abs(kick::travelMM(m)),m.level>0?"left":"right",pad?"Y":"R");
    }
    if(row>=Profile&&row<=Right&&m.shape==b::Shape::Rollers)
        info=fmt("%d kg per belt. Orange runs free. Teal is fixed. %s",
                 int(rollers::mass(a.track,selected*4)),m.directional()?(pad?"Y swaps sides.":"R swaps sides."):
                 "Try another pattern with the arrows.");
    if(row>=Profile&&row<=Right&&m.shape==b::Shape::Firm)
        info="Matches a fresh soft bed in height and grip. Tires leave no ruts on this surface.";
    if(row==Objects){
        if(b::gate(pick)){
            auto& course=b::placed(a.track);
            int k=b::LaneObjects::id(selected);
            auto& left=course.at(k);auto& right=course.at(k+1);
            info=fmt("Gate width %.2f m. Drive between the posts without disturbing either one.",
                     left.foot.y-right.foot.y-left.radius()-right.radius());
        }else if(b::ball(pick))info="Hit the ball at the end of this section. Put white pins farther down the lane.";
        else if(b::target(pick))info="White pins count when they tip over. Hit them yourself or send a ball ahead.";
        else if(pick==b::Props::Empty)info="Add cones, drums, a ball or pins at the join. Mirror flips the side as well as the road.";
        else info="Avoid orange drums. Swerve, or put a jump here and try to clear the drum.";
    }
    if(row==Speed)info=pad?"Use LT and RT for 1 km/h steps. Release both before driving.":"Use comma and period to adjust your start speed by 1 km/h.";
    if(row==Speed&&rollers::stand(a.track))
        info=a.kmh?"Rolling starts use the full approach. Select Standing to start with the car on the rig.":
                   "The car starts on the belts. The 8 m clock starts at 5% power. Pick a speed for a flying start.";
    if(row==Wind)info=m.air()?fmt("Fans on the %s blow %s at %d m/s. Mirror moves the bank. Remove the fans in What if? for a control run.",
        m.air()>0?"right":"left",m.air()>0?"left":"right",abs(m.mps())):
        "Left and right set the direction of the gust. Each step adds 6 m/s. Try a short burst over ice or a jump.";
    if(row==Springs||row==Sky)info="The lane uses these settings for this drive. Your saved car setup stays the same.";
    if(row==Offset)info="The traces below sample the lane under the left and right tires at this starting line.";
    text(info,l+1,labelY+34.,17.4,white,Medium,0,0,1.,span);

    const double chart=base+27,cell=span/b::count;
    text("PROFILE",l,chart,14,white,Bold,0,1.3);
    int mm=0;
    for(auto& q:a.track.bays)mm=max(mm,q.mm()+q.layerMM());
    text(mm?fmt("0 – %d mm",mm):"Level ground",l+95,chart,15,muted,Digits);
    mm=max(50,mm);
    double right=r;
    auto key=[&](bool left,string s){
        double tw=text(s,right,chart,15.5,white,Medium,1);
        rect(right-tw-25,chart-1.5,17,3,left?ice:gold,1.,1.);
        right-=tw+49;
    };
    key(false,"Right   "+label(Right));key(true,"Left   "+label(Left));
    const bool hasRun=p.game.car.spec.road.track.enabled&&p.game.passage.total.ticks>0;
    const double top=base+49,bottom=base+171;
    for(int i=0;i<b::count;i++){
        auto& q=a.track.bays[i];
        double xx=l+i*cell,cc=xx+(cell-4.)*.5;
        bool current=i==selected;
        rect(xx,top,cell-4,bottom-top,current?0x373f43:white,current?.98:.05,6);
        if(current)border(xx+.5,top+.5,cell-5,bottom-top-1,accent,1.,5.5,2);
        auto prop=a.track.props(i);
        text(fmt("%02d",i+1),cc-(prop==b::Props::Empty?0.:9.),top+17,15,current?white:muted,Digits,.5);
        if(prop!=b::Props::Empty){
            double cx=cc+10,cy=top+17;
            if(b::gate(prop)){
                rect(cx-6,cy-5,3.8,10,ice,1,1.9);rect(cx+2,cy-5,3.8,10,ice,1,1.9);
            }else if(b::ball(prop))circle(cx,cy,5.6,0x71b9ff);
            else rect(cx-4,cy-6,8,12,b::target(prop)?white:accent,1,2.4);
        }
        for(int side=0;side<2;side++){
            std::vector<V> points;points.reserve(97);
            for(int j=0;j<=96;j++){
                double u=double(j)/96;
                double z=q.rise(b::length*u,a.cm*.01+(side?-1:1)*spec::half);
                points.push_back({xx+6+u*(cell-16),top+78+side*2.-(z*1000./mm)*48.});
            }
            stroke(points,side?gold:ice,1.85);
            rect(xx+7,top+89+side*6,cell-18,3,chips[side?q.right:q.left],.94,1.);
        }
        if(q.air()&&row==Wind){
            double dir=q.air()>0?-1.:1.,cy=top+51;
            double size=min(24.,(cell-19.)*.5);
            rect(cc-size-4.,cy-13.,2*size+8.,26.,space,.86,5.);
            for(int j:{-1,0,1}){
                double k=cc+size*.54*j;
                stroke({{k-4*dir,cy-7},{k+2*dir,cy},{k-4*dir,cy+7}},ice,2.4,j==0?1.:.54);
            }
            text(fmt("%d m/s",abs(q.mps())),cc,bottom-12,13,ice,Digits,.5,0,1.,cell-11.);
        }else if(int mask=rollers::mask(q)){
            for(int j=0;j<4;j++){
                RGB tone=(mask&(1<<j))?gold:ice;
                double left=cc+((j&2)?-25.:2.),y=top+39+14.*(j&1);
                rect(left,y,23,10,tone,.82,2);
                if(mask&(1<<j))for(int d:{5,11,17})rect(left+d,y,2,10,space,.65);
            }
            text("Belts",cc,bottom-12,13,gold,Bold,.5);
        }else if(q.shape==b::Shape::Kick){
            double d=q.level>0?-1.:1.,cy=top+51;
            for(int j:{-1,0,1}){
                double k=cc+10.*j;
                stroke({{k-4*d,cy-7},{k+2*d,cy},{k-4*d,cy+7}},gold,2.4);
            }
            text(fmt("%d mm",abs(kick::travelMM(q))),cc,bottom-12,13,gold,Digits,.5);
        }else if(q.cover)text(fmt("%d + %d",q.mm(),q.layerMM()),cc,bottom-12,13,
                              q.yields()?gold:ice,Digits,.5,0,1.,cell-11.);
        else text(q.mm()?fmt("%d mm",q.mm()):"Flat",cc,bottom-12,13,white,Digits,.5);
        if(q.air()&&row!=Wind){
            double xx0=q.air()>0?xx+cell-10.:xx+6.;
            rect(xx0-1.6,top+34.,3.2,38.,ice,1.,1.);
        }
        p.hit(xx,top,cell,bottom-top,Click::Lane,sections+i);
    }
    double cy=base+197;
    if(hasRun){
        auto& last=p.game.passage.at[selected];
        text("LAST DRIVE",l,cy,13.2,muted,Bold,0,1.15);
        string outcome=last.ticks?fmt("%.1f km/h in    ·    %.2f kN peak    ·    %.3f s on two tires or fewer",
            last.entry,last.peak*.001,last.two*spec::tick):"Section not reached";
        auto& run=p.game.passage;
        const auto& original=p.game.car.spec.road.track;
        auto& tally=run.tally;
        auto kind=original.props(selected);
        auto& motion=run.recovery.at[selected];
        if(row!=Objects&&original.bays[selected].shape==b::Shape::Kick&&motion.number){
            string result=motion.saved?fmt("Recovered in %.3f s",motion.saved):"Not caught";
            outcome=result+fmt("    ·    %.1f° peak yaw    ·    %.2f m off centre    ·    %.1f km/h",motion.yaw,motion.offset,motion.speed);
        }
        if(row!=Objects&&rollers::mask(original.bays[selected])){
            const rollers::Reading spin(p.game.car.state.drums,selected);
            outcome=fmt("Peak belt   %.1f km/h    ·    %.2f kJ in    ·    %.2f kJ lost",spin.peak,.001*spin.work,.001*spin.loss);
            if(!selected&&run.eight>=0.)outcome+=fmt("    ·    8 m   %.3f s",run.eight);
        }
        if(row==Wind&&last.ticks){
            outcome=fmt("%.2f kN sideways    ·    %.0f N·m yaw    ·    %.2f m off centre",last.lateral*.001,last.yawTorque,last.side);
        }
        if(row==Objects&&kind!=b::Props::Empty){
            auto bit=1u<<selected;
            auto& m=p.game.car.state.markers;
            bool struck=m.displaced(b::LaneObjects::id(selected))||m.displaced(b::LaneObjects::id(selected,1));
            string result;
            if(b::gate(kind)){
                result=(tally.clean&bit)?"Clean":struck?"Clipped":(tally.passed&bit)?"Missed":"Not cleared";
            }else if(b::target(kind)){
                int pins=std::popcount((tally.tipped>>(2*selected))&3u);
                result=fmt("%d / %d down",pins,kind==b::Props::Pin?1:2);
            }else if(b::ball(kind)){
                result=fmt("%.2f m forward",tally.travel[selected]);
            }else result=(tally.hit&bit)?"Hit":"Untouched";
            outcome=string(b::propNames[int(kind)])+"    ·    "+result;
            if(last.ticks)outcome+=fmt("    ·    %.1f km/h in",last.entry);
        }
        text(outcome,l+115,cy,16,white,Digits,0,0,1,span-115);
    }else{
        text("LANE CODE",l,cy,13.2,muted,Bold,0,1.15);
        text(a.code(),l+114,cy,15.,muted,Mono,0,0,1.,span-110);
    }
    double buttons=H-106.;
    toggle(l,buttons,108,Key::CopyLane,"Copy code");
    toggle(l+116,buttons,114,Key::PasteLane,"Paste code");
    toggle(l+244,buttons,79,Key::UndoLane,"Undo",!past.empty());
    toggle(l+331,buttons,79,Key::RedoLane,"Redo",!future.empty());
    double launchW=min(258.,span-607.);
    toggle(l+419,buttons,min(208.,span-launchW-435.),Key::Reverse,pad?"RS ↓    Slide school":"G    Slide school",true);
    rect(r-launchW,buttons-24,launchW,48,accent,1.,8);
    text(pad?"A      Drive lane   ›":"RETURN      Drive lane   ›",r-launchW*.5,buttons,18,white,Bold,.5,0,1.,launchW-16);
    p.hit(r-launchW,buttons-24,launchW,48,Click::Launch);
    rect(x+2,H-68,W-110,1,white,.15);
    string footer=pad?"↑ ↓   Field        ← →   Change        LS ↔   Section        Y   Mirror        X   Copy to next        RS ↔   Undo / redo        LT RT   ±1 km/h"
                     :"↑ ↓   Field        ← →   Change        A D   Section        R   Mirror        SPACE   Copy to next        Z C   Undo / redo        , .   ±1 km/h";
    text(footer,W*.5,H-34,16,muted,Medium,.5,.08,1,W-116.);
}
void LaneEditor::readout(Pilot& p)const{
    if(p.school.racing()){p.school.readout(p);return;}
    const auto& g=p.game;
    const auto& a=g.passage;
    const auto& q=g.car.spec.road.track.bays[a.section];
    const double x=39,y=26,w=439.;
    rect(x,y,w,84,space,.81,9);
    string status;
    using P=b::Pass;
    switch(a.state){
    case P::Completed:status="Lane complete";break;
    case P::OffLine:status="Left the lane";break;
    case P::Broken:status="Wheel detached";break;
    case P::Expired:status="Time limit";break;
    case P::Approach:status=fmt("%.0f m to entry",max(0.,-a.position-spec::base*.5));break;
    case P::Measuring:status=a.stopped()?"Stopped":a.position>128?"Run-out":fmt("Section %d / %d",a.section+1,b::count);break;
    }
    text(status,x+16,y+25,20,white,Bold);
    auto& track=g.car.spec.road.track;
    auto& saves=a.recovery;
    int next=-1;
    for(int i=0;i<b::count;++i)if(track.bays[i].shape==b::Shape::Kick&&
            !saves.at[i].number&&(b::length*i+kick::exit>a.position-spec::base*.5)){next=i;break;}
    // Show one rig at a time. Its belts can still be spinning several
    // sections later, so keep the most recently crossed rig visible.
    int rig=-1;
    for(int i=0;i<=a.section;i++)if(rollers::mask(track.bays[i]))rig=i;
    bool rigNow=rig>=0&&a.section==rig;
    const auto fan=gust::measure(g.car);
    bool inWind=abs(fan.mean)>.1||q.air();
    auto shot=track.windy()?playground::flight(g.car):std::nullopt;
    bool showAir=track.windy()&&(shot||inWind||(!rigNow&&next<0&&saves.last<0));
    if(showAir){
        double cy=y+(track.objects?137:91);
        rect(x,cy,w,120,space,.87,8);
        if(shot){
            shotCard(g.car,a.tally,*shot,x,cy,w);
        }else if(a.done()){
            const auto& t=a.total;
            text("Crosswind    /    Peaks",x+16,cy+21,17.4,white,Bold);
            text(fmt("%.2f m off centre",t.side),x+w-15,cy+21,16.3,ice,Digits,1);
            text(fmt("Side force   %.2f kN      ·      Yaw   %.0f N·m",t.lateral*.001,t.yawTorque),
                 x+16,cy+59,17.,white,Digits,0,0,1,w-32);
            text(t.windFlight?fmt("%.3f s airborne in the wind",t.windFlight*spec::tick):
                p.padHints()?"Replay    ›    L3    ›    Remove fans":"P    ›    W    ›    Remove fans",x+16,cy+95,16.,muted,Medium);
        }else{
            int soon=-1;
            for(int i=a.section;i<b::count;++i)if(track.bays[i].air()&&
                b::length*(i+1)>a.position){soon=i;break;}
            int speed=soon<0?0:track.bays[soon].mps();
            double meters=soon<0?0.:max(0.,b::length*soon-a.position-spec::base*.5);
            string heading=speed?fmt("Blowing %s    /    %d m/s",speed>0?"left":"right",abs(speed)):"Out of the wind";
            text(heading,x+16,cy+21,17.3,white,Bold);
            if(meters>1.)text(fmt("in %.0f m",meters),x+w-16,cy+21,16.4,ice,Digits,1);
            else text(fmt("Yaw   %+.0f N·m",abs(fan.moment.z)<.5?0.:fan.moment.z),x+w-16,cy+21,16.,ice,Digits,1);
            auto gauge=[&](double yy,const char* name,double value){
                double l=x+86.,width=206.,mid=l+.5*width;
                double n=width*.5*sat(abs(value)/42.);
                RGB col=value>=0?ice:gold;
                text(name,x+16,yy,15.8,muted,Medium);
                rect(l,yy-3,width,6,white,.16,3.);
                if(n>.2)rect(value>=0.?mid-n:mid,yy-3,n,6,col,1.,2.);
                rect(mid-.75,yy-6.,1.5,12,white,.92);
                text(fmt("%s %.1f m/s",abs(value)<.05?"":value>0?"←":"→",abs(value)),x+w-16,yy,16.,abs(value)<.05?muted:col,Digits,1);
            };
            gauge(cy+49,"Front",fan.front);gauge(cy+73,"Rear",fan.rear);
            text("Side force",x+16,cy+100.,15.4,muted,Medium);
            text(fmt("%.2f kN%s",abs(fan.force.y)*.001,abs(fan.force.y)<5.?"":fan.force.y>0.?" left":" right"),
                 x+w-16,cy+100.,16.6,white,Digits,1);
        }
    }else if(rigNow||(rig>=0&&next<0&&saves.last<0)){
        const auto& state=g.car.state;
        const auto& m=track.bays[rig];
        int free=rollers::mask(m);
        rollers::Reading spin(state.drums,rig);
        double cy=y+(track.objects?137:91);
        rect(x,cy,w,120,space,.87,8);
        text(fmt("Rig %d    /    Belts    km/h",rig+1),x+16,cy+19,16.3,white,Bold);
        if(!rig&&a.onStand){
            double t=a.eight>=0.?a.eight:a.throttle>=0.?state.clock-a.throttle:0.;
            text(t?fmt("8 m    %.3f s",t):"Apply power",x+w-15,cy+19,17.4,a.eight>=0.?ice:gold,Digits,1);
        }else text(fmt("Peak   %.1f",spin.peak),x+w-15,cy+19,17.,gold,Digits,1);
        static constexpr const char* names[]={"FL","FR","RL","RR"};
        for(int i=0;i<4;i++){
            double bx=x+16.+(w-24.)/4.*i;
            bool available=free&(1<<i);
            double v=spin.speed[i];
            RGB tone=available?(v<-.05?ice:gold):muted;
            text(names[i],bx,cy+51,14.,muted,Bold);
            text(available?fmt("%.1f",abs(v)<.05?0.:v):"Fixed",bx+91,cy+51,16.,tone,Digits,1);
            rect(bx,cy+72,91,4,white,.16,2.);
            if(available&&abs(v)>.2){
                double bar=91.*sat(abs(v)/200.);
                rect(bx+(v<0.?91.-bar:0.),cy+72,bar,4,tone,.94,2.);
            }
        }
        text(fmt("Into belts  %.2f kJ     ·     Bearing loss  %.2f kJ",spin.work*.001,spin.loss*.001),
             x+16,cy+99,16.,white,Medium,0,0,1,w-32);
    }else if(next>=0||saves.last>=0){
        double cy=y+(track.objects?137:91);
        bool showNext=next>=0&&!a.done()&&(saves.last<0||saves.at[saves.last].saved>0.);
        if(showNext){
            int travel=kick::travelMM(track.bays[next]);
            double meters=b::length*next+kick::entry-(a.position-spec::base*.5);
            rect(x,cy,w,62,space,.87,8);
            text(fmt("Kick %s    ·    %d mm",travel>0?"left":"right",abs(travel)),x+16,cy+18,17.4,gold,Bold);
            text(fmt("%.0f m",max(0.,meters)),x+w-15,cy+18,17.8,white,Digits,1);
            text("Steer with the rear slide, then unwind.",x+16,cy+43,16.3,white,Medium);
        }else if(saves.last>=0){
            const auto& m=saves.at[saves.last];
            const auto& c=g.car.state;
            auto& carriage=c.shuttles.slides[saves.last];
            const bool saved=m.saved>0.;
            bool settle=!saved&&!a.done()&&m.steady>0;
            RGB tone=saved?0x72f4ba:settle?ice:gold;
            rect(x,cy,w,85,space,.87,8);
            string label=saved?fmt("Recovered in %.3f s",m.saved):a.done()?"Slide not caught":
                settle?"Hold it steady":fmt("Rear kicked %s",kick::travelMM(track.bays[saves.last])>0?"left":"right");
            text(label,x+16,cy+18,17.7,tone,Bold);
            text(fmt("Saves  %d/%d",saves.catches,saves.attempts),x+w-15,cy+18,16,white,Digits,1);
            rect(x+16,cy+34,w-32,3,white,.21,1.);
            if(m.steady)rect(x+16,cy+34,(w-32)*m.steady/150.,3,tone,1.,1.);
            text(fmt("Peak yaw  %.1f°    ·    %.2f m off centre",m.yaw,m.offset),x+16,cy+51,15.7,white,Medium);
            text(fmt("Entry  %.1f km/h    ·    Rear impulse  %.0f N·s",m.speed,abs(carriage.rear)),
                 x+16,cy+71,15.6,muted,Medium);
        }
    }
    if(track.objects){
        b::Goals goals(track);
        auto& result=a.tally;
        string line;
        auto add=[&](string value){
            if(!line.empty())line+="     ·     ";
            line+=value;
        };
        if(goals.gates)add(fmt("Gates  %d/%d",result.gates(),goals.gates));
        if(goals.targets){
            bool split=goals.singlePair()&&result.pins()==1&&track.windy();
            if(split){
                int bit=std::countr_zero(result.tipped);
                add(bit%2?"Right pin":"Left pin");
            }else add(fmt("Pins  %d/%d",result.pins(),goals.targets));
        }
        if(goals.drums)add(fmt("Drums hit  %d",result.drums()));
        if(goals.balls)add(fmt("Ball  %.1f m",result.longest));
        bool miss=(result.passed!=result.clean)||result.drums();
        rect(x,y+91,w,38,space,.86,8);
        text(line,x+16,y+110,17,miss?gold:ice,Bold,0,-.15,1,w-32);
    }
    if(a.done()){
        if(a.total.ticks)text(fmt("%.3f s",a.total.ticks*spec::tick),x+w-15,y+25,18,ice,Digits,1);
        if(p.game.canRepeatBed())
            text(p.padHints()?"Y   Fresh ground      Menu   Keep tracks":"R   Fresh ground      Esc   Keep tracks",x+16,y+59,17,muted,Medium);
        else text(p.padHints()?"Y   Retry       ←   Edit lane":"R   Retry       M   Edit lane",x+16,y+59,17,muted,Medium);
    }else{
        double step=21.;
        for(int i=0;i<b::count;i++){
            int state=i<a.section?1:i==a.section?2:0;
            auto bit=1u<<i;
            bool missed=(((a.tally.passed^a.tally.clean)|a.tally.hit)&bit)!=0;
            RGB tone=missed?gold:(a.tally.clean&bit)?0x72f4ba:state==1?ice:state==2?accent:white;
            rect(x+w-16-(b::count-i)*step,y+21,step-4.,7,tone,state||missed?1.:.24,2.);
            if(missed)circle(x+w-18-(b::count-i-.5)*step,y+33,2.2,gold);
        }
        text(b::names[int(q.shape)],x+16,y+58,16.5,ice,Bold);
        text(fmt("%s   /   %s",material(Surface(q.left)).name,material(Surface(q.right)).name),
            x+w-15,y+58,16,white,Medium,1,0,1,w-161);
    }
}
// The preview is a transverse slice through the actual road state.
// Sample the deepest line in each section, including when a previous
// pass put the car somewhere different from this time's starting line.
void LaneEditor::readTracks(const Game& g){
    retryCM=g.launchCM;deepest={};
    auto& bed=g.car.state.soil;
    double near=1.e6;
    section=0;
    for(int k=0;k<b::count;++k){
        cut[k]=0;
        if(!(bed.touched&(1u<<k)))continue;
        int pressure=0;
        auto& t=bed.tiles[k];
        for(int i=1;i<soil::cols;i++)for(int j=1;j<soil::rows;j++){
            int z=t.get(i,j);
            if(z>pressure){pressure=z;cut[k]=i;}
        }
        deepest[k]=cut[k];
        double x=b::begin+b::length*k+cut[k]*soil::pitch;
        double here=abs(x-g.car.state.body.p.x);
        if(here<near){section=k;near=here;}
    }
}
void LaneEditor::moveLine(Pilot& p,int op){
    if(abs(op)==1)retryCM=approachLine::normalize(Location::Custom,retryCM+op*approachLine::step);
    if(abs(op)==2){
        for(int j=1;j<=b::count;j++){
            int k=wrapI(section+(op>0?j:-j),b::count);
            if(cut[k]>0){section=k;break;}
        }
    }
    if(op==3)retryCM=p.game.launchCM;
    if(abs(op)==4)cut[section]=clamp(cut[section]+(op>0?1:-1),1,soil::cols-1);
    if(op==5||op==10+section)cut[section]=deepest[section];
    if(op>200&&op<200+soil::cols)cut[section]=op-200;
    if(op>=10&&op<10+b::count&&cut[op-10])section=op-10;
    if(op>=100&&op<=140)retryCM=approachLine::normalize(Location::Custom,(op-120)*5);
    p.cursor=2;
}
void LaneEditor::showTracks(Pilot& p)const{
    const auto& g=p.game;
    const auto& bay=g.car.spec.road.track.bays[section];
    const auto& surface=g.car.state.soil.tiles[section];
    bool pad=p.padHints();
    double width=std::min(730.,p.width-608.),x=p.width-width-64.,y=p.height*.5-247.;
    constexpr double height=564.;
    rect(x,y,width,height,space,.93,13);
    border(x+.5,y+.5,width-1,height-1,white,.16,12.5);
    double start=x+24.,end=x+width-24.,center=(start+end)*.5;
    text("Tire tracks",start,y+33,26,white,Bold,0,-.55);
    text(fmt("Section %d    /    %.3f m",section+1,section*b::length+cut[section]*soil::pitch),end,y+33,16,ice,Digits,1);
    double cell=(end-start+5.)/b::count;
    for(int k=0;k<b::count;k++){
        double l=start+k*cell;
        rect(l,y+62,cell-5.,32.,k==section?white:ice,k==section?1.:cut[k]?.18:.046,5.);
        text(fmt("%02d",k+1),l+(cell-5.)*.5,y+78,15,k==section?space:cut[k]?white:muted,Digits,.5,0,cut[k]?1.:.53);
        if(cut[k])p.hit(l,y+61,cell-5.,34.,Click::Lane,10+k);
    }
    // Plan view. A column corresponds to one stored 125 mm soil slice.
    // The preview uses the same signed cells as the solver. The proposed
    // wheel lines stay straight so a previous slide remains visible.
    const int slice=cut[section];
    const double station=slice*soil::pitch;
    const double dx=(end-start)/soil::cols,dy=106./soil::rows,mapY=y+109.;
    auto column=[&](int i){return start+i*dx;};
    auto ordinate=[&](double v){return mapY+53.-v*soil::rate*dy;};
    rect(start,mapY,end-start,106,white,.056,4.);
    for(int k=1;k<16;k++)rect(start+k*(end-start)/16.,mapY,1.,106.,white,k%4?.04:.15);
    rect(start,ordinate(0.),end-start,1.,white,.14);
    int peak=0;
    for(int j=1;j<soil::rows;j++)peak=max(peak,surface.get(deepest[section],j));
    for(int j=1;j<soil::rows;j++){
        auto shade=[&](int i){
            int d=surface.get(i,j);
            return d>0?1+int(10.*sat(d/double(max(1,peak)))):d<0?-1-int(10.*sat(-d/1350.)):0;
        };
        for(int i=1;i<soil::cols;){
            int tone=shade(i),to=i+1;
            while(to<soil::cols&&shade(to)==tone)to++;
            if(tone)rect(column(i)-dx*.5,mapY+(soil::rows-j-.5)*dy,(to-i)*dx+.11,dy+.25,
                         tone>0?ice:gold,.26+abs(tone)*.065);
            i=to;
        }
    }
    for(int side:{-1,1})for(double xx=start;xx<end-7.;xx+=12.)
        rect(xx,ordinate(retryCM*.01+side*spec::half)-.75,7.,1.5,white,.65);
    rect(column(slice)-2.5,mapY,5.,106.,space,.69);
    rect(column(slice)-1.,mapY,2.,106.,white,.98);
    for(double ty:{mapY,mapY+106.})circle(column(slice),ty,4.,white);
    for(int i=1;i<soil::cols;i++){
        double l=i==1?start:column(i)-.5*dx;
        p.hit(l,mapY,(i==soil::cols-1?end:column(i)+.5*dx)-l,106.,Click::Lane,200+i);
    }
    circle(start+5,y+236,4.5,ice);text("Rut",start+18,y+236,15,white,Medium);
    circle(start+70,y+236,4.5,gold);text("Bank",start+83,y+236,15,white,Medium);
    text(pad?"RS ↕    Move slice":", .    Move slice",center,y+236,15.2,muted,Medium,.5);
    bool focus=deepest[section]==slice;
    rect(end-166,y+220,166,32,white,focus?.046:.12,5.);
    text(fmt("Deepest   %.1f mm",peak*.01),end-83,y+236,15,focus?ice:white,Bold,.5);
    p.hit(end-166,y+218,166,36,Click::Lane,5);
    y+=150.;
    // Draw the two guides at their true spacing. Only the vertical
    // dimension is exaggerated. Negative displacement leaves a berm.
    double span=2.25;
    for(int j=1;j<soil::rows;j++)if(surface.get(cut[section],j))
        span=max(span,abs(j*soil::pitch-b::half)+.16);
    double pixels=(end-start)/2./span;
    auto X=[&](double v){return center-pixels*v;};
    auto depth=[&](double pos){return surface.depth(station,pos);};
    // Centre the plot on the base in this slice. A 100 mm layer should
    // still be readable on top of a 1.8 metre crest. Keep the uncompressed
    // surface visible so depth is relative to the original grade.
    struct Height{double core,fresh,live;};
    auto heightAt=[&](double v){
        double z=bay.rise(station,v);
        double layer=soil::loose(bay.material(v))?bay.thickness(station,v):0.;
        return Height{z-layer,z,z-depth(v)};
    };
    double low=2.,high=-1.;
    auto sample=[&](double v){
        auto h=heightAt(v);low=min(low,h.core);high=max(high,max(h.fresh,h.live));
    };
    sample(-span);sample(span);
    for(int j=0;j<=soil::rows;j++){
        double v=j*soil::pitch-b::half;if(abs(v)<span)sample(v);
    }
    double scale=79./max(high-low,.045);
    auto Y=[&](double z){return y+254.-scale*(z-low);};
    text(fmt("%s   /   %.0f mm at centre",b::names[int(bay.shape)],surface.height(bay,station,0.)*1000.),
         center,y+126,15.4,white,Medium,.5,0,1,end-start-332.);
    text("Front left",start,y+126,15.2,muted,Medium);
    text("Front right",end,y+126,15.2,muted,Medium,1);
    double zero=retryCM*.01;
    for(int side:{-1,1}){
        double at=zero+side*spec::half;
        auto d=depth(at);
        auto color=d<-.0005?gold:ice;
        text(fmt("%+.0f mm",abs(d)<.0005?0.:d*1000.),side>0?start+84.:end-85.,y+126,16.3,color,Digits,side>0?0:1);
        double xx=X(at);
        rect(xx-.65,y+151,1.30,111,white,.30);
        double tire=pixels*.235;
        rect(xx-tire*.5,y+147,tire,18,white,.94,3.);
        for(int part:{-3,-1,1,3})rect(xx+tire*part*.1-1.,y+148,2,16,space,.58,1.);
    }
    rect(center-.6,y+148,1.2,116,white,.26);
    std::vector<V> path,core,fresh;
    path.reserve(68);core.reserve(68);fresh.reserve(68);
    auto point=[&](double v){
        auto h=heightAt(v);
        core.push_back({X(v),Y(h.core)});
        fresh.push_back({X(v),Y(h.fresh)});
        path.push_back({X(v),Y(h.live)});
    };
    point(span);
    for(int j=soil::rows-1;j>=0;j--){
        double at=j*soil::pitch-b::half;
        if(abs(at)<span)point(at);
    }
    point(-span);
    for(size_t i=1;i<path.size();i++){
        auto a=path[i-1],z=path[i];
        auto l=core[i-1],r=core[i];
        polygon({l,r,{r.x,y+265.},{l.x,y+265.}},0x949fab,.45);
        polygon({a,z,r,l},chips[center<(a.x+z.x)*.5?bay.right:bay.left],.64);
    }
    stroke(core,muted,1.3,.75);
    for(size_t i=1;i<fresh.size();i++){
        V a=fresh[i-1],z=fresh[i];
        stroke({a,a+.52*(z-a)},white,1.6,.68);
    }
    stroke(path,ice,2.4,.96);
    for(int side:{-1,1}){
        double at=zero+side*spec::half,d=depth(at);
        auto h=heightAt(at);
        circle(X(at),Y(h.live),6.4,space);
        circle(X(at),Y(h.live),4.3,d<0?gold:white);
    }
    // The full height chart acts as a lateral ruler, rounded to the
    // same 5 cm stops as the editor. Edge clicks clamp at one metre.
    for(int step=-20;step<=20;step++){
        double left=step==20?start:X(step*.05+.025);
        double right=step==-20?end:X(step*.05-.025);
        p.hit(left,y+144,right-left,122.,Click::Lane,120+step);
    }
    text("Dashed line   /   Fresh ground          Grey base   /   Firm          Vertical scale enlarged",center,y+281,14,muted,Medium,.5,0,1,end-start);
    rect(start,y+302,end-start,1,white,.14);
    text("Starting line",start,y+339,17,white,Medium);
    auto button=[&](double left,double w,string word,int op){
        rect(left,y+320,w,38,white,.107,6.);
        text(word,left+w*.5,y+339,16.5,white,Bold,.5);
        p.hit(left,y+320,w,38,Click::Lane,op);
    };
    button(end-371,43,"‹",1);
    button(end-174,43,"›",-1);
    button(end-118,118,"Original",3);
    text(retryCM?fmt("%d cm %s",abs(retryCM),retryCM>0?"left":"right"):"Centre",end-251,y+339,17.4,ice,Digits,.5);
    text(pad?"LS ↔    Move line       RS ↔    Section":"A / D    Move line       W / S    Section",start,y+383,15,muted,Medium);
    text(p.cursor==2?(pad?"A    Drive":"Return    Drive"):"Retry on these tracks",end,y+383,16,p.cursor==2?ice:white,Bold,1);
}

void LaneEditor::summary(Pilot& p)const{
    const auto& a=p.game.passage;
    constexpr double w=304.;
    const double x=40.,y=p.height-202.;
    if(p.carActions||p.monitor)return;
    if(p.school.racing()){p.school.gauge(p);return;}
    const auto& t=a.total;
    if(soil::uses(p.game.car.spec.road.track)){
        const auto& bed=p.game.car.state.soil;
        double v=y-154.;
        rect(x,v,w,144,space,.82,10);
        text("RUT DEPTH",x+16,v+22,14,muted,Bold,0,1.3);
        text(fmt("Peak  %.0f mm",bed.deepest*soil::quantum*1000.),x+w-15,v+22,15,ice,Digits,1);
        for(int i=0;i<4;i++){
            const double l=x+15+i*69.;
            auto& wheel=bed.tires[i];
            double d=wheel.depth*1000.;
            text(wheelName(i),l+30,v+48,13.4,muted,Bold,.5);
            text(wheel.loss>0?fmt("%.0f",d):"–",l+30,v+72,20,d<-.5?gold:white,Digits,.5);
            rect(l,v+87,60,4,white,.14,2.);
            if(wheel.loss>0)
                rect(l,v+87,60*sat(abs(d)/100.),4,d<0?gold:ice,1,2.);
        }
        text(fmt("Banks  %.0f mm",bed.highest*soil::quantum*1000.),x+16,v+118,15,muted,Medium);
        text(fmt("%.0f L settled",bed.settledLitres()),x+w-15,v+118,15,white,Digits,1);
    }
    rect(x,y,w,165,space,.82,10);
    text("LANE DATA",x+16,y+24,14,muted,Bold,0,1.3);
    auto top=a.total.wheel<0?"":fmt("%s    /    Section %d",wheelName(t.wheel),a.peakSection+1);
    text(top,x+w-15,y+24,15,ice,Bold,1);
    rect(x+15,y+42,w-30,1,white,.16);
    auto value=[&](int i,string caption,string label,RGB color){
        double cy=y+60.+i*28.;
        text(caption,x+16,cy,16,muted,Medium);text(label,x+w-16,cy,17,color,Digits,1);
    };
    value(0,"Peak tire load",fmt("%.2f kN",t.peak*.001),white);
    value(1,"Two or more lifted",fmt("%.3f s",t.two*spec::tick),t.two?gold:white);
    value(2,"All four airborne",fmt("%.3f s",t.air*spec::tick),t.air?gold:white);
    value(3,"Peak body contact",fmt("%.1f kN",t.body*.001),t.body>1000.?gold:white);
}
} // namespace pg::art
