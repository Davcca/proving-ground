#pragma once
#include "pilot.hpp"
namespace pg::art::guide {
struct Lesson {
    const char* title;
    const char* hint;
    const char* action;
    const char* aim;
    // Location or challenge, depending on the page. A shot can be moved
    // further along the course to frame the obstacle in the same picture.
    int id;
    bool rolling;
    V eye;
};
using E=series::Event;
using L=Location;
inline constexpr Lesson first[]={
    {"Find the brake point","Wet straight  ·  80 km/h",
     "Pass 80 km/h and brake on the wet lane. Aim the nose at the 300 m mark.",
     "Hold still for half a second. If you stop short, try lifting a little later.",
     int(E::Rain),false,{7.,-4.9,1.52}},
    {"Fit through the gates","Seven gaps  ·  2.42 m at the end",
     "Look through the next two openings and use small steering inputs.",
     "The mirrors count. Get through once without contact before adding speed.",
     int(E::Needle),false,{-6.1,-3.3,1.57}},
    {"Cross a snow ridge","The Quarry  ·  20% grade",
     "Ease up the snow lane and keep your wheels between the paint lines.",
     "Listen to the pitch of the tires. Lift before the crest if you start to fly.",
     int(E::Snow),false,{-5.3,4.2,1.36}},
    {"Hold a slide","Ice and snow  ·  30 seconds",
     "Turn in, add power and catch the rear. Traction and stability aids are off here.",
     "Keep turning at 15 km/h or more. A sustained drift counts from 10° to 65°.",
     int(E::Slide),true,{6.4,5.1,1.46}},
    {"Land a jump","Tabletop  ·  79 km/h approach",
     "Aim straight and try 79 km/h near takeoff. Stay airborne for at least 5 m.",
     "Try a little more or less speed to change where you land. The lowest peak load wins.",
     int(E::Table),false,{-5.9,-4.4,1.69}},
    {"Catch the pole","Impact yard  ·  40 km/h",
     "Point the car 45 cm right of the pole so the hit lands left of center.",
     "Open the impact from your result. Scrub through the hit and watch the folds form.",
     int(E::Pole),false,{2.48,6.73,1.56}}
};
inline constexpr Lesson experiments[]={
    {"Can two wheels carry it?","Cross-axle crawl  ·  12 km/h",
     "Let the car roll into the diagonal holes. Use a little power to hold 9–12 km/h.",
     "Open telemetry. Watch the unloaded pair swap sides as the body rocks.",
     int(L::Articulation),true,{-4.6,-3.3,1.22}},
    {"Will it climb?","Ice climb  ·  Standing start",
     "Try full power from rest. Notice where the tires spin and forward speed runs out.",
     "Switch to a rolling start and repeat. Compare that climb with the snow lane next door.",
     int(L::IceGrade),false,{-5.3,-4.1,2.34}},
    {"Which hand feels it?","Split grip  ·  100 km/h",
     "Start rolling. Brake hard with two tires on polished asphalt and two on dry pavement.",
     "Try again without ABS. Feel the change through the left grip and watch the rack.",
     int(L::Split),true,{6.8,-4.2,2.1}},
    {"Find the rhythm","Compression lane  ·  36 km/h",
     "Hold one speed over each set of ripples. Watch the body pitch and the wheels hop.",
     "Add trunk ballast in Setup, restart and repeat. Does the same section feel worse?",
     int(L::Rollers),true,{-4.72,-4.1,1.40}},
    {"Pick a line","Rock garden  ·  14 km/h",
     "Aim one side at the stones. Take care with the underside as you slide off each crest.",
     "Check for bent wheels. Take the other line and compare the peak tire loads.",
     int(L::Garden),true,{6.56,-3.0,1.55}},
    {"Catch the water","Ford  ·  25 km/h",
     "Drive straight into the trough. Watch where the front and rear tires start throwing water.",
     "Carry more speed, then turn right onto the banking. Replay the crossing from wheel height.",
     int(L::Ford),true,{6.84,4.15,1.54}}
};
inline constexpr Lesson advanced[]={
    {"Split one tire","Ice and asphalt  ·  75 cm left",
     "Floor it from 58 km/h. Only the inner band of each right tire starts on ice.",
     "Open tread load. Find the instant a second band crosses the line and listen for wheelspin.",
     int(L::SplitGrade),true,{6.6,-4.75,1.56}},
    {"Read a puddle","Downpour  ·  100 km/h",
     "Coast for one second, then brake hard. Look for pale reflections where water collects.",
     "Compare new tires with 1.6 mm tread. Which loses grip first, and where does each car stop?",
     int(L::Straight),true,{-4.7,-3.45,1.28}},
    {"One hit, ten pins","The Apron  ·  66 km/h",
     "Let the ball go. Brake just after contact to stay behind the line and watch the pins fall.",
     "Try a gentler shot with the same aim. Is it fast enough to reach the back row?",
     int(L::Bowl),true,{5.6,-5.7,1.91}},
    {"Float upside down","High Loop  ·  131 km/h",
     "Coast on Raised suspension. Watch for a gap under all four tires at the top of the loop.",
     "Add just 1 km/h. See if the tires leave the track for longer or stay pressed against it.",
     int(L::Weightless),true,{3.68,-7.3,1.9}},
    {"Follow two rails","The Works  ·  17 km/h",
     "Coast on Raised suspension. The two rails tilt at different times. Let the car roll with them.",
     "Compare half the original deck damping. Watch each stop and feel which rear tire takes the hit.",
     int(L::Twin),true,{-4.9,-4.24,2.38}},
    {"Catch a moving ramp","The Works  ·  82 km/h",
     "Coast across the gap on Raised suspension. Watch the far ramp give way under the front tires.",
     "Try 84 km/h. Can you fly farther and still keep the landing under the 30 kN limit?",
     int(L::Catch),true,{3.25,-8.16,1.84}}
};
inline constexpr int rows=int(std::size(first)),credits=4,pages=credits+1,special=2*rows;
static_assert(rows==int(std::size(advanced)));
inline const Lesson* choices(int page){
    return page==1?first:page==2?experiments:advanced;
}
static_assert(rows==int(std::size(experiments)));
inline const Lesson& lesson(const Pilot& p){
    int i=clamp(p.cursor,0,rows-1);
    return choices(p.guidePage)[i];
}
inline bool preview(const Pilot& p){
    return p.screen==Screen::Help&&p.guidePage>=1&&p.guidePage<credits;
}
inline Location location(const Pilot& p){
    return p.guidePage==1?series::task(lesson(p).id).area:Location(lesson(p).id);
}
// An isolated, unsaved drive runs only while a lesson is visible. All
// camera motion, tracks, impacts and contact states use the normal solver.
struct Example {
    double along,speed,seconds,rate;
    int cm=0;
    Weather weather=Weather::Clear;
};
inline constexpr Example motion[]={
    {188.,24.,2.85,.56}, {181.,12.,3.,.56}, {56.,9.,3.2,.6},
    {43.,10.,3.45,.52}, {105.,22.05,2.4,.4}, {109.,11.18,1.35,.24},
    {58.,3.3,4.7,.76},{54.,.5,2.8,.47},{98.,27.78,3.55,.59},
    {86.,10.,3.85,.62},{22.,4.,4.7,.68},{69.,7.,4.75,.71},
    {0.,58./3.6,4.35,.76,75},{0.,100./3.6,8.65,1.,0,Weather::Downpour}, {0.,66./3.6,8.24,.96},
    {0.,131./3.6,11.8,1.17},{0.,17./3.6,12.5,1.22},{0.,82./3.6,6.12,.96}
};
static_assert(std::size(motion)==(credits-1)*rows);
inline Location area(int index){
    return index<rows?series::task(first[index].id).area:Location(choices(index/rows+1)[index%rows].id);
}
inline Marker launchPoint(int index){
    auto l=area(index);
    auto marker=approachLine::approach(l,motion[index].cm);
    marker.p+=heading(marker.yaw)*motion[index].along;
    if(l==L::Pole)marker.p.y-=.45;
    marker.flying=motion[index].speed;
    return marker;
}
inline void startExample(Game& g,int index){
    auto marker=launchPoint(index);
    g.setup=Setup{};
    g.flags=Controls::Raw;
    if(index>=special){
        auto& m=motion[index];
        g.setup.road.weather=m.weather;
        int speed=int(std::round(m.speed*3.6));
        g.restart(Mode::Free,area(index),speed!=0,speed,97,0,Suspension{Package::Raised,0},m.cm);
        return;
    }
    g.restart(Mode::Free,area(index),true);
    g.car.place(marker.p,marker.yaw,marker.flying);
    g.run.begin(g.car);g.progress.last=g.car.frame().p;
}
inline void begin(Pilot& p){
    if(!p.example)p.example=std::make_shared<Game>();
    int index=(p.guidePage-1)*rows+clamp(p.cursor,0,rows-1);
    startExample(*p.example,index);
    p.exampleIndex=index;p.exampleTime=0.;p.examplePaused=false;
}
inline void advance(Game& g,const Example& m,int steps,library::Progress* progress=nullptr){
    // Control the car through the same four inputs used in the field tests.
    // The preview has no audio, gamepad, score, files or host controls.
    for(int k=g.run.size();k<steps;k++){
        if(progress&&progress->cancel.load())break;
        // These six clips use the selectable station starts. The only
        // controls are a pedal, coasting, or a timed brake application.
        if(g.loc==L::SplitGrade||g.loc==L::Straight||g.loc==L::Bowl||g.loc==L::Weightless||g.loc==L::Twin||g.loc==L::Catch){
            Driver driver{};driver.analog=true;
            if(g.loc==L::SplitGrade)driver.power=1.;
            if(g.loc==L::Straight)driver.brake=k>=500;
            if(g.loc==L::Bowl)driver.brake=g.round.first>=0&&g.round.age()>=.20;
            g.tick(driver);
            continue;
        }
        auto from=g.car.frame();
        auto& marker=start(g.loc);
        double speed=g.car.speed();
        double seconds=k*spec::tick;
        Controls u{};
        u.flags=Controls::Raw|Controls::Coast;
        u.gear=1;
        V aim=marker.p+heading(marker.yaw)*(dot(from.p-marker.p,heading(marker.yaw))+5.+.46*speed);
        u.steer=clamp(2.12*from.local(aim).y/(9.+speed*speed*.35),-.6,.6);
        u.power=sat(.09+.33*(m.speed-speed));u.brake=sat(.15*(speed-m.speed-.21));
        switch(g.loc){
            case L::Wet:case L::Split:u.power=0.;u.brake=smooth(.15,.43,seconds);break;
            case L::Ice:u.flags|=Controls::NoTC|Controls::NoESC;
                u.steer=.79*cos(1.63*seconds);u.power=.76;u.brake=0;break;
            case L::IceGrade:u.steer=0.;u.power=1.;break;
            case L::SnowGrade:u.power=.76;break;
            case L::Flight:u.flags=Controls::Raw;u.steer=0.;u.power=sat(.115+.30*(22.05-speed));u.brake=0.;break;
            case L::Pole:u.steer=u.power=u.brake=0.;break;
            default:break;
        }
        g.advance(u);
    }
}
inline void play(Pilot& p,double dt){
    if(!preview(p))return;
    if(!p.example||p.exampleIndex!=(p.guidePage-1)*rows+p.cursor)begin(p);
    if(p.examplePaused)return;
    auto& g=*p.example;
    const auto& m=motion[p.exampleIndex];
    double t=p.exampleTime;
    double rate=m.rate;
    if(g.loc==L::Pole&&t>.49&&t<.77)rate=.079;
    if(g.loc==L::Flight&&t>1.08&&t<1.53)rate=.214;
    if(g.loc==L::Weightless&&t>5.85&&t<7.98)rate=.46;
    if(g.loc==L::Twin&&t>6.9&&t<8.25)rate=.50;
    if(g.loc==L::Catch&&t>3.54&&t<4.64)rate=.35;
    if(g.loc==L::Bowl&&((t>2.17&&t<2.66)||(t>5.28&&t<6.13)))rate=.43;
    p.exampleTime+=dt*rate;
    if(p.exampleTime>m.seconds+rate*(g.loc==L::Pole?1.6:.6)){begin(p);return;}
    const int steps=int(min(m.seconds,p.exampleTime)/spec::tick+1.e-8);
    advance(g,m,steps);
}
inline void previewCamera(Frame& f,const std::shared_ptr<Game>& scene,int index,double clock,double aspect){
    auto& g=*scene;
    const auto& row=choices(index/rows+1)[index%rows];
    const auto& marker=start(g.loc);
    const auto samplePose=sample(g.car);
    V subject={1.4,0.,.70};
    auto basis=rz(marker.yaw);
    V focus=samplePose.pose*subject;
    // Keep the horizon steady while the chassis pitches and rolls.
    V toEye=(row.eye-subject)*1.41;
    auto& m=motion[index];
    const double t=sat(clock/m.seconds);
    V eye=focus+basis*rz((t-.5)*.198)*toEye;
    if(g.loc==L::Bowl){
        const auto& test=apron::tests[apron::index(L::Bowl)];
        int j=int(site().apronFirst)+test.first;
        auto& body=site().markers[j];
        auto pose=g.car.state.markers.pose(body,j);
        V ball=pose.p+pose.r.c*body.balance();
        double hit=g.round.first<0?0.:smooth(0.,.39,g.round.age());
        double arrival=smooth(16.,4.,gap(test.end,ball));
        V rack=test.end+V{1.45,0.,.5};
        focus=mix(focus+X*.96,mix(ball+X*.24,rack,arrival),hit);
        auto flight=ball.flat()+V{-3.72,-9.6,4.6}+Z*max(0.,ball.z-.52);
        eye=mix(eye,mix(flight,rack+V{-5.,-6.,4.35},arrival),hit);
    }
    if(g.loc==L::Weightless){
        // Keep the horizon level while the body rotates past it.
        double turn=smooth(2.4,4.7,clock)*smooth(11.45,9.,clock);
        eye=focus+mix(eye-focus,V{2.25,-12.1,0.}+samplePose.pose.r.c*4.25,turn);
    }
    eye.z=max(eye.z,site().height(eye.x,eye.y)+1.08);
    f.interpolated=samplePose;
    f.preview=scene;f.inspection=true;f.garage=false;f.mirror=false;
    const double shift=clamp(.369*1.7778/aspect,.29,.45);
    double fov=clamp(36.*1.7778/aspect,33.,47.);
    f.camera={eye,focus-Z*(.086*gap(eye,focus)*tan(fov*deg*.5)),Z,fov};
    f.camera.shift=shift;
}
inline void setCamera(Frame& f,Pilot& p,double aspect){
    play(p,0.);
    previewCamera(f,p.example,p.exampleIndex,p.exampleTime,aspect);
}
} // namespace pg::art::guide

