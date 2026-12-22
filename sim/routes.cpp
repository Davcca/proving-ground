#include "series.hpp"
#include "course.hpp"
#include <cstdio>
#include <stdexcept>
namespace pg::series {
using namespace course;
void Task::gate(V p,double radius,V axis){
    auto from=route.empty()?spawn.p:route.back().at;
    double d=distance()+gap(from,p);
    route.push_back({p.flat(),pg::unit(axis.flat()),radius,d});
}
void Task::segment(V to,int n,double width){
    V from=route.empty()?spawn.p:route.back().at;
    for(int k=1;k<=n;k++)gate(mix(from,to,double(k)/n),width,to-from);
}
void Task::turn(V center,double startAngle,double turn,double radius,int n,double width){
    for(int k=1;k<=n;k++){
        V normal=heading(startAngle+turn*k/n);
        gate(center+normal*radius,width,left(normal)*sign(turn));
    }
}
int Task::award(double value)const{
    for(int i=2;i>=0;i--)if(!better(medals[i],value))return i+1;
    return 0;
}
std::string Task::format(double v)const{
    char buf[64];
    if(unit==Unit::Time&&v>=60){
        int centis=int(std::round(v*100.));
        std::snprintf(buf,sizeof(buf),"%d:%02d.%02d",centis/6000,centis/100%60,centis%100);
    }else{
        const char* format=std::array{"%.2f s","%.2f m","%.1f km/h","%.1f m","%.1f kN","%.2f km/h","%.2f s"}[int(unit)];
        std::snprintf(buf,sizeof(buf),format,v);
    }
    return buf;
}
uint32_t Task::assists(uint32_t flags)const{
    if(noTraction)flags|=Controls::NoTC;
    if(rule==Rule::Drift||rule==Rule::Links)flags|=Controls::NoTC|Controls::NoESC;
    if(rule==Rule::Pedal)flags&=~Controls::Coast;
    return flags;
}
namespace {
using U=Unit;
using L=Location;
using R=Rule;
using E=Event;
Task make(Event id){
    auto create=[](const char* key,const char* title,const char* goal,const char* guide,L loc,
                   R rule,U unit,std::array<double,3> medals,double limit=120.,double speed=0.){
        Task t{};t.key=key;t.title=title;t.goal=goal;t.guide=guide;t.area=loc;t.rule=rule;
        t.unit=unit;t.medals=medals;t.limit=limit;t.speed=speed;t.spawn=start(loc);
        return t;
    };
    switch(id){
    case E::Rain:{
        auto t=create("rain","Rain check","Reach 80 km/h. Stop the nose on the wet 300 m line.",
            "Brake before the band. Hold still for half a second.",L::Wet,R::Stop,U::DistanceError,{9.,3.,.75},50.);
        t.corridor=5.8;t.pace=80;t.gate({420,1090},6.);return t;
    }
    case E::Split:{
        auto t=create("split","Two kinds of grip","Reach 75 km/h. Stop at 300 m on the split lane.",
            "Keep the left wheels on polish. Catch the pull as you brake.",L::Split,R::Stop,U::DistanceError,{11.,4.,1.15},55.);
        t.corridor=1.28;t.pace=75;t.gate({420,1120},5.);return t;
    }
    case E::Regen:{
        auto t=create("lift","One pedal","Reach 60 km/h. Stop at 200 m without the brake.",
            "Lift early. Regeneration is on for this test. Trim with throttle.",L::Straight,R::Pedal,U::DistanceError,{12.,4.5,1.3},58.);
        t.corridor=5.;t.pace=60;t.gate({320,1060},4.);return t;
    }
    case E::Needle:{
        auto t=create("needle","Thread the needle","Clear all seven openings as fast as you can.",
            "The last pair is 2.42 m apart. Even the mirrors count.",L::Width,R::Pace,U::Time,{23.,15.,11.5},65.);
        t.corridor=6.;t.damage=.001;
        for(auto g:course::clearance)t.gate(g.center(),g.width*.5-.8);
        t.gate({1866,265},2.4);return t;
    }
    case E::Park:{
        auto t=create("dock","Back it in","Reverse into the mint bay and stop facing out.",
            "Pass the bay first. Use reverse and the rear view. Center between the posts.",L::Loading,R::Reverse,U::DistanceError,{1.9,.85,.32},120.);
        t.spawn.p={1767.,302.};t.damage=.001;t.gate({1716,289},1.7,-Y);return t;
    }
    case E::Elk:{
        auto t=create("elk","Sudden detour","Change lanes and return without touching a cone.",
            "Your slowest speed between the first and last cones counts.",L::Elk,R::Speed,U::Speed,{25.,41.,52.},55.);
        t.corridor=9.;t.damage=.001;
        for(auto g:course::evasive)t.gate(g.center(),g.width*.5-.68);
        t.gate({278.,465.},2.2);return t;
    }
    case E::Weave:{
        auto t=create("slalom","Twelve cones","Alternate sides through the 18 m slalom.",
            "Pass the first cone on the right. Look two cones ahead.",L::Weave,R::Pace,U::Time,{37.,27.,21.5},95.);
        t.corridor=4.8;t.damage=.001;
        for(int i=0;i<12;++i)t.gate({180.+18*i,492.+(i%2?2.54:-2.54)},1.49);
        t.gate({403.,492.},3.4);return t;
    }
    case E::Freight:{
        auto t=create("freight","Boxed in","Weave between the containers without contact.",
            "Leave space for the rear axle. The black tire bundles are tied down.",L::Dock,R::Pace,U::Time,{49.,34.,27.},100.);
        t.corridor=9.;t.damage=.001;
        for(auto g:course::docks)t.gate(g.center(),g.width*.5-1.);
        t.gate({1876.,170.},6.);return t;
    }
    case E::Gravel:{
        auto t=create("gravel","Loose ends","Link the five banked corners on gravel.",
            "Turn before the crest of each bank. Keep the cones upright.",L::Esses,R::Pace,U::Time,{52.,39.,31.5},100.);
        t.corridor=9.;
        for(auto q:bends)t.gate(q,5.);
        t.gate({1201.,904.},7.);return t;
    }
    case E::Pad:{
        auto t=create("radius","Around the limit","Run one lap of the 50 m circle counterclockwise.",
            "Follow the amber ring. The cone circle is inside it.",L::Pad,R::Pace,U::Time,{35.,24.,19.5},75.);
        t.corridor=5.;
        t.turn({300,650},-.5*pi,2*pi,50.,24,4.6);return t;
    }
    case E::Ruts:{
        auto t=create("ruts","In the grooves","Stay in the two muddy ruts through the water.",
            "Use small corrections. Keep the center within 55 cm of the line.",L::Ruts,R::Pace,U::Time,{37.,23.,16.},85.);
        t.corridor=.55;t.segment({921.,211.},6,.55);return t;
    }
    case E::Rock:{
        auto t=create("rocks","A line through stone","Cross the rock garden with less than 8% damage.",
            "Use the width of the gate. Try 14 km/h before pushing harder.",L::Garden,R::Pace,U::Time,{58.,39.,29.},100.);
        t.damage=.08;t.corridor=1.14;t.segment({921.,196.},7,1.14);return t;
    }
    case E::Axle:{
        auto t=create("axle","Balancing act","Cross the hollows. Lift two tires for 3 s in total.",
            "Start near 12 km/h. Keep damage below 8% and stay centered.",L::Articulation,R::Axle,U::Time,{100.,72.,51.},160.);
        t.damage=.08;t.corridor=1.05;t.minimum=3.;t.segment({921.,181.},8,1.05);return t;
    }
    case E::Crests:{
        auto t=create("load","Soft hands","Minimize peak tire load. Reach the line in 21 s.",
            "Build speed on the flats. Lift before the two tall rollers.",L::Rollers,R::Load,U::Load,{26.,18.,12.},21.);
        t.corridor=2.6;t.segment({921.,166.},7,2.6);return t;
    }
    case E::Tempo:{
        auto t=create("tempo","Metronome","Hold 45 km/h across all five washboard pitches.",
            "Scoring starts at the first gate. Every speed error counts.",L::Ride,R::Constant,U::SpeedError,{6.,3.,1.},65.);
        t.corridor=2.38;t.pace=45.;
        for(double x:{610.,710.,810.,910.,1010.,1071.})t.gate({x,790.},2.38);
        return t;
    }

    case E::Snow:{
        auto t=create("snow","Fresh tracks","Launch on snow and stay in the lane over the crest.",
            "Avoid sustained wheelspin. The timer stops beyond the descent.",L::SnowGrade,R::Pace,U::Time,{42.,31.,26.},75.);
        t.corridor=4.2;t.segment({944.,274.},7,4.2);return t;
    }
    case E::Ice:{
        auto t=create("ice","On thin ice","Carry the climb from a 47 km/h rolling start.",
            "Hold power as speed falls. Keep all four wheels on the ice.",L::IceGrade,R::Pace,U::Time,{32.,21.,15.},65.,13.);
        t.corridor=4.2;t.segment({944.,262.},7,4.2);return t;
    }
    case E::Half:{
        auto t=create("half","Against the pull","Minimize your worst sideways error. Finish in 18 s.",
            "Start at 58 km/h. Keep the left wheels on ice and the right on dry.",L::SplitGrade,R::Line,U::DistanceError,{1.45,.82,.46},18.,16.);
        t.corridor=2.4;t.segment({944.,250.},7,2.4);return t;
    }
    case E::Skate:{
        auto t=create("skate","On the inside edge","Complete the 32 m ice circle clockwise.",
            "Stay between the cones and the snow. Start slowly and build speed.",L::Basin,R::Pace,U::Time,{70.,53.,43.},95.);
        t.corridor=4.4;t.turn(course::bowl,pi*.5,-pi*2.,course::bowlLine,20,4.);return t;
    }
    case E::Slide:{
        auto t=create("slide","Sideways","Bank seconds sliding on the ice and snow strip.",
            "30 s. TC and ESC off. Hold 10–65° of slip above 15 km/h. Keep turning.",L::Ice,R::Drift,U::Slide,{2.,5.,9.},30.,10.);
        t.gate({641,270},19.);return t;
    }
    case E::Table:{
        auto t=create("table","Short flight","Clear 5 m of air and minimize peak tire load.",
            "Try 79 km/h before takeoff. Straighten the wheels before landing.",L::Flight,R::Jump,U::Load,{45.,26.,18.},45.);
        t.minimum=5.;t.corridor=3.35;t.gate({756,883},3.35);t.gate({822,883},3.35);return t;
    }
    case E::Gap:{
        auto t=create("gap","Catch the downslope","Clear 16 m in the air with a soft landing.",
            "Hold 97 km/h up the ramp. Too slow and the nose catches the lip.",L::Gap,R::Jump,U::Load,{55.,33.,24.},55.);
        t.minimum=16.;t.corridor=3.35;t.gate({762,923},3.35);t.gate({846,923},3.35);return t;
    }
    case E::Leap:{
        auto t=create("summit","Over the top","Jump as far as possible off the asphalt summit.",
            "Use the whole run-up. The first landing counts, damage is allowed.",L::DryGrade,R::Leap,U::Travel,{16.,39.,54.},30.);
        t.damage=1.1;t.corridor=4.45;t.gate({861,310},4.4);t.gate({932,310},4.4);return t;
    }
    case E::Crush:{
        auto t=create("crush","Crumple zone","Hit the deformable barrier at exactly 50 km/h.",
            "Stay centered. Speed at first contact counts. Inspect the crushed face.",L::Target,R::Impact,U::SpeedError,{7.,3.,1.},38.);
        t.fixture=3;t.pace=50.;t.damage=1.1;t.corridor=3.3;t.gate({1219,190},1.6);return t;
    }
    case E::Pole:{
        auto t=create("post","Off center","Catch the pole left of center at 40 km/h.",
            "Aim the car 45 cm right of the pole. Inspect the concentrated damage.",L::Pole,R::Impact,U::SpeedError,{7.,3.,1.},38.);
        t.fixture=2;t.pace=40.;t.damage=1.1;t.corridor=3.2;t.gate({1220,229.55},.32);return t;
    }
    case E::Rally:{
        auto t=create("rally","Quarry circuit","Run three clockwise laps over the banks and through the ford.",
            "Three changes of camber. Brake for the far hairpin before the last cones.",L::ShortCourse,R::Pace,U::Time,{204.,150.,115.},330.);
        t.spawn.p={860,111};t.corridor=5.1;
        for(int i=0;i<3;i++){
            t.segment({967,111},5,4.4);
            t.turn({967,95.5},.5*pi,-pi,15.5,8,4.2);
            t.segment({863,80},5,4.7);
            t.turn({863,95.5},-.5*pi,-pi,15.5,8,4.2);
        }
        return t;
    }
    case E::Surface:{
        auto t=create("surface","Four seasons","Thread four surface lanes in one continuous run.",
            "The ice entry is after the first hairpin. Slow down on the dry approach.",L::Surfaces,R::Pace,U::Time,{226.,165.,130.},360.);
        t.corridor=9.6;
        t.segment({663,330},8,6.2);
        t.turn({663,300},.5*pi,-pi,30,7,6.);
        t.segment({169,270},8,7.2);
        t.turn({169,240},.5*pi,pi,30,7,6.);
        t.segment({652,210},8,6.2);
        t.turn({652,175},.5*pi,-pi,35,7,6.);
        t.segment({148,140},8,6.2);
        return t;
    }
    case E::Ride:{
        auto t=create("shaker","Shake down","Connect bumps, humps, potholes and corrugations.",
            "A fast pass can damage a wheel. Stay between the cones through each lane.",L::Bump,R::Pace,U::Time,{271.,191.,146.},390.);
        t.corridor=6.9;
        t.segment({1170,610},12,3.8);
        t.turn({1170,640},-.5*pi,pi,30,8,5.4);
        t.segment({569,670},12,3.8);
        t.turn({569,700},-.5*pi,-pi,30,8,5.4);
        t.segment({1170,730},12,3.8);
        t.turn({1170,760},-.5*pi,pi,30,8,5.4);
        t.segment({565,790},12,3.8);
        return t;
    }
    case E::Hills:{
        auto t=create("hills","Four passes","Climb and descend 5%, 10%, 20% and 30% grades.",
            "The crests get sharper on every pass. Brake while the tires are loaded.",L::Hill,R::Pace,U::Time,{235.,165.,125.},345.);
        t.spawn.p.y=570;t.corridor=8.2;
        t.segment({1787,570},10,6.);
        t.turn({1787,610},-.5*pi,pi,40,9,6.);
        t.segment({1330,650},10,6.);
        t.turn({1330,690},-.5*pi,-pi,40,9,6.);
        t.segment({1787,730},10,6.);
        t.turn({1787,770},-.5*pi,pi,40,9,6.);
        t.segment({1325,810},10,6.);
        return t;
    }
    case E::Tour:{
        auto t=create("tour","Three of a kind","Three complete laps. One set of tires. No repair.",
            "Follow the marked circuit. Stay on the road and keep the guide posts upright.",L::Loop,R::Pace,U::Time,{760.,605.,493.},900.);
        t.corridor=10.4;t.damage=.08;
        auto& world=site();
        for(int i=1;i<=360;i++){
            auto q=world.at(world.length*(i%120)/120.);
            t.gate(q.p,8.35,q.tangent);
        }
        return t;
    }
    case E::Breakwater:{
        auto t=create("breakwater","Thin tread","Stop on the box after the flooded section.",
            "100 km/h on worn tires. Tap the accelerator to start. Brake before the second pool.",
            L::Straight,R::Stop,U::DistanceError,{12.,4.,1.4},42.,100./3.6);
        t.sky=Weather::Downpour;t.worn=55;t.corridor=6.;t.pace=90.;
        t.gate({260,1060},6.);return t;
    }
    case E::Wake:{
        auto t=create("runningwater","Read the water","Race through 800 m of standing water.",
            "Above 20% grip loss on any tire, the clock runs three times faster. Pick your line.",
            L::Wet,R::Water,U::Time,{83.,62.,49.},115.);
        t.sky=Weather::Downpour;t.worn=55;t.corridor=7.;
        t.segment({920.,1090.},8,7.);return t;
    }
    case E::ReverseSlalom:{
        auto t=create("reverseweave","Back through the rain","Run the slalom from the far end in a downpour.",
            "Pass the first cone on the right. Wait for the front tires to bite before each turn.",
            L::Weave,R::Pace,U::Time,{47.,37.,30.},95.);
        t.spawn.p={420.,492.};t.spawn.yaw=pi;t.corridor=4.8;t.damage=.001;
        t.sky=Weather::Downpour;
        for(int i=0;i<12;++i)t.gate({378.-18*i,492.+(i%2?-2.54:2.54)},1.49,-X);
        t.gate({148.,492.},4.2,-X);return t;
    }
    case E::Upstream:{
        auto t=create("upstream","Upstream","Cross the ford twice in the opposite direction.",
            "Two laps, counterclockwise. Come off the power before the wet banks.",
            L::Ford,R::Pace,U::Time,{180.,133.,99.},270.);
        t.sky=Weather::Rain;t.spawn.p={863.,80.};t.spawn.yaw=0.;t.corridor=5.1;
        for(int i=0;i<2;++i){
            t.segment({967,80},5,4.7);
            t.turn({967,95.5},-.5*pi,pi,15.5,8,4.2);
            t.segment({863,111},5,4.4);
            t.turn({863,95.5},.5*pi,pi,15.5,8,4.2);
        }
        return t;
    }
    case E::FogStop:{
        auto t=create("fogstop","Into the mist","Find the stop box on a frozen straight.",
            "Start at 64 km/h. Watch the distance counter. The road is ice all the way.",
            L::Straight,R::Stop,U::DistanceError,{12.,4.5,1.8},65.,64./3.6);
        t.sky=Weather::Frost;t.corridor=6.;t.pace=59.;t.gate({390,1060},6.);return t;
    }
    case E::SnowElk:{
        auto t=create("snowelk","Make way","Hold speed through a snowy double lane change.",
            "Start from rest. Carry speed between the first and last gates without touching a cone.",
            L::Elk,R::Speed,U::Speed,{13.,18.5,23.},75.);
        t.sky=Weather::Snow;t.corridor=9.;t.damage=.001;
        for(auto g:course::evasive)t.gate(g.center(),g.width*.5-.68);
        t.gate({278.,465.},2.2);return t;
    }
    case E::Link:{
        auto t=create("swing","Both ways","Slide both ways on snow. Balance left and right.",
            "30 s. TC and ESC off. Hold 10–65° above 15 km/h. Score is twice the shorter side.",
            L::Straight,R::Links,U::Slide,{2.,5.,8.},30.,10.);
        t.sky=Weather::Snow;t.corridor=11.5;t.gate({744.,1060.},11.5);return t;
    }
    case E::Touchdown:{
        auto t=create("spotlanding","Spot landing","Aim for a 6.50 m flight over the snowy tabletop.",
            "Adjust the 78 km/h start. Your longest flight counts. Finish through both gates.",
            L::Flight,R::Landing,U::DistanceError,{2.1,.68,.20},40.,78./3.6);
        t.sky=Weather::Snow;t.minimum=6.5;t.corridor=3.35;
        t.gate({756,883},3.35);t.gate({822,883},3.35);return t;
    }
    case E::Squall:case E::White:{
        bool winter=id==E::White;
        auto t=winter?create("whiteout","White circuit","Complete a lap on snow without hitting the posts.",
                    "Braking distances are long. Follow the gates and carry speed through the bends.",
                    L::Loop,R::Pace,U::Time,{540.,416.,322.},790.):
             create("squall","Eye of the storm","Complete a lap in the downpour with TC off.",
                    "Ease into the power as the road opens up. Look for reflections in the braking zones.",
                    L::Loop,R::Pace,U::Time,{402.,304.,237.},600.);
        t.sky=winter?Weather::Snow:Weather::Downpour;
        t.noTraction=!winter;
        t.corridor=10.4;t.damage=.08;
        auto& world=site();
        for(int i=1;i<=120;i++){
            auto q=world.at(world.length*(i%120)/120.);
            t.gate(q.p,8.35,q.tangent);
        }
        return t;
    }
    default:throw std::out_of_range("Unknown challenge");
    }
}
}
const Task& task(int i){
    static const std::array<Task,count> all=[]{
        std::array<Task,count> out;
        for(int j=0;j<count;++j)out[j]=make(Event(j));
        return out;
    }();
    return all.at(i);
}
} // namespace pg::series
