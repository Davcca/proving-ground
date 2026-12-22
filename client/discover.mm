#include "discover.hpp"
#include "pilot.hpp"
#include "guide.hpp"
#include "draw.hpp"
#include "recipes.hpp"
#include "wind_display.hpp"
#include "gust.hpp"
#include "lane_objects.hpp"
#include "valley.hpp"
#include <fstream>
#include <numeric>
#include <random>

namespace pg::art {
using namespace ui;
namespace {
using L=Location;
using K=Key;
using E=series::Event;
using D=Discover;
constexpr RGB shade=0x0c1218,low=0x99a9b5,warm=0xffc15d;
constexpr std::array sections={"Start here","The Quarry","Impact","Workshop","Games","Challenges","Build","Places","Terrain","Mountains","Wind","Pinned"};
enum Action {Direct,Lane,Trial,School,Lab,Dyno,Tires,Springs,Clutch,Haptics,Lap,Day,Area,Editor,Tour};
struct Pick {
    const char* name;
    const char* label;
    const char* task;
    const char* tip;
    L place;
    int speed=0;
    int example=-1;
    Action action=Direct;
    int option=0;
    int sector=-1;
    double intro=0.;
    bool terrain()const{return action==Lane&&(option==4||option==11||(option>=23&&option<=26));}
    bool wind()const{return action==Lane&&option>=27&&option<=32;}
    bool shot()const{return wind()&&(option==30||option==31);}
    bool alternate()const{return action==Direct||action==Lane||action==Trial||action==Area||action==Lap||action==Tour;}
    bool starts()const{return action==Direct||action==Lane||action==Trial||action==Lap||action==Tour;}
};
// Persistent IDs are the table indices. Keep each favorite stable even
// when changing the display name or launch instructions.
constexpr Pick picks[]={
    {"Ten pins","The Apron    /    66 km/h",
     "One tap of the ball. Ten pins down.","Coast into the ball. Brake just after contact to stay behind the red line.",L::Bowl,66,14},
    {"Weightless","High Loop    /    131 km/h",
     "Float at the top of the loop.","Keep your hands off the controls. Try 1 km/h faster to see what changes.",L::Weightless,131,15},
    {"Slide school","Three surprise tests",
     "Catch the car when the rear steps out.","Steer toward the slide. Unwind as the car straightens. The direction changes between runs.",L::Custom,48,-1,School,19},
    {"Heavy hitter","Build    /    100 km/h",
     "Clear the drum and hit both pins.","Brake after the ball leaves the bumper. In the replay, double the ball’s mass in What if?",L::Custom,100,-1,Lane,16},
    {"Pole strike","Impact yard    /    50 km/h",
     "How far does the pole reach?","Stay off the pedals. Open Crash lab after the impact and cut through the crushed nose.",L::Pole,50,5},
    {"From the summit","North Pass    /    8.53 km",
     "Descend six sectors in one piece.","Brake before the tight bends. Try a second descent using regeneration to put energy back.",L::Summit,50},

    {"Cross-axle crawl","Q10    /    12 km/h",
     "Can two tires carry the car?","Use gentle power through the diagonal hollows. Watch the four loads in Telemetry.",L::Articulation,12,6},
    {"Snow climb","Q4    /    20% grade",
     "Keep your momentum on packed snow.","Feed in power from rest. Ease off near the crest or the wheels will leave the ground.",L::SnowGrade,0,2},
    {"Ice climb","Q5    /    20% grade",
     "Start from rest on a sheet of ice.","See where you stall. Then choose a rolling start or change to studded tires in Setup.",L::IceGrade,0,7},
    {"Rock garden","Q9    /    14 km/h",
     "Pick a line over uneven stone.","Crawl over the high points. Try Raised suspension and compare the underside after each run.",L::Garden,14,10},
    {"One tire on ice","Q6    /    58 km/h",
     "Change the line, change the grip.","Start 75 cm left and hold the accelerator. Change the offset to put the other tire on ice.",L::SplitGrade,58,12},
    {"Ford","Q14    /    25 km/h",
     "Carry speed into the banked turn.","Cross the pool and turn right. Compare tire loads as each side leaves the water.",L::Ford,25,11},

    {"Small overlap","Left edge    /    64 km/h",
     "Catch the very edge of the nose.","Coast into the corner. Compare wheel alignment on the two sides after the hit.",L::EdgeLeft,64},
    {"Crush barrier","Soft target    /    50 km/h",
     "How much energy goes into the wall?","Watch the nose and the target give way. Repeat on the rigid wall at the same speed.",L::Target,50},
    {"Offset wall","Partial overlap    /    64 km/h",
     "Follow the load through one rail.","Keep the steering centered. Watch the car rotate as the left side folds back.",L::Offset,64},
    {"Rollover","Ditch    /    85 km/h",
     "Lift one side into the air.","Keep straight over the ramp. Look for the first roof contact in the replay.",L::Ditch,85},
    {"Full width","Rigid wall    /    50 km/h",
     "Put both frame rails to work.","Check how far the hood folds. Try the crush barrier at the same speed.",L::Wall,50},
    {"Crash lab","Cutaway    /    slow motion",
     "Look inside an impact.","Step through a controlled crash. Watch the panel mounts, intrusion and force history.",L::Pole,50,-1,Lab},

    {"Dynamometer","Four belts    /    500 Hz",
     "Where does the motor power go?","Run a sweep, pin it and try a cold battery. Hold the line tests your control of the pedals.",L::Custom,0,-1,Dyno},
    {"Tire workshop","Five compounds    /    two axles",
     "Change the front tires first.","Fit a different set, compare stops or try a puncture. Check the same controls on both runs.",L::Straight,100,13,Tires},
    {"Suspension rig","Four corners    /    210 mm travel",
     "Move one wheel through its travel.","Watch the spring, camber and linkage. Compare the road and raised settings.",L::Rollers,36,9,Springs},
    {"Differential test","Split grip    /    35% power",
     "Send torque to the tire that has grip.","Watch the same four seconds on the split climb with open and limited-slip differentials.",L::SplitGrade,0,-1,Clutch},
    {"Split belts","Build    /    two free tires",
     "Get off the rollers in eight meters.","Use a little power. Compare the time to the gate and the energy left in the belts.",L::Custom,0,-1,Lane,22},
    {"Feel the limit","Controller    /    tire slip",
     "Feel the grip run out.","On the Tire slip row, hold the right trigger for ice or the left for a tightening bend.",L::Ice,0,3,Haptics},

    {"Split decision","The Works    /    17 km/h",
     "Keep each tire on its own rail.","Coast onto the two moving decks. Look for the instant each side tips past level.",L::Twin,17,16},
    {"Mind the gap","The Works    /    82 km/h",
     "Land on a moving bridge.","Coast over the first ramp. Tune your entry speed to bring down the landing load.",L::Catch,82,17},
    {"Chain reaction","The Apron    /    18 km/h",
     "Start the chain and stay back.","Nudge the lead pin. Brake before the red line and watch the curve.",L::Chain,18},
    {"Curling","The Apron    /    28 km/h",
     "Leave the ball inside the rings.","Tap the ball and brake immediately. Adjust approach speed and angle to get closer.",L::Curl,28},
    {"Pick a side","The Apron    /    36 km/h",
     "Collect the amber chevrons.","Each blue drum costs one point. Look two rows ahead and cross the checks.",L::Colors,36},
    {"Reverse parking","Precision    /    timed trial",
     "Back the car between four posts.","Use the mirrors and the path lines. Ease off early and let the car settle.",L::Loading,0,-1,Trial,int(E::Park)},

    {"Seven gaps","Precision    /    2.42 m finish",
     "Protect both mirrors.","Look through the next two gates. Small corrections work better than big swings.",L::Width,0,1,Trial,int(E::Needle)},
    {"Hold a slide","Winter    /    30 seconds",
     "Keep the car sliding on the ice.","Balance power against steering. Ease the wheel back toward center before the tires grip.",L::Ice,0,3,Trial,int(E::Slide)},
    {"Tabletop","Flight    /    landing zone",
     "Put four tires on the far side.","Aim for 79 km/h before takeoff. Keep the wheels straight as you touch down.",L::Flight,0,4,Trial,int(E::Table)},
    {"Wet stop","Precision    /    300 m mark",
     "Put the nose on the line.","Get past 80 km/h on the wet straight. Adjust the brake point a little each time.",L::Wet,0,0,Trial,int(E::Rain)},
    {"Timed lap","Circuit    /    24 gates",
     "Set a clean time around the circuit.","Follow the striped curbs. Practice one section from the results before taking another lap.",L::Loop,0,-1,Lap},
    {"Test days","Eight sets    /    five trials each",
     "Carry one car through five tests.","Choose a day and decide when to use the service stop. Watch what the first hit costs later.",L::Split,100,8,Day},

    {"First tracks","Soft snow    /    24 km/h",
     "Make a second pass in your own tracks.","Keep the car straight through fresh snow. Pause and retry on the tracks you just made.",L::Custom,0,-1,Lane,9},
    {"Mud run","Rutted clay    /    18 km/h",
     "Keep moving as the mud deepens.","Feed in a little power and watch the ridges rise along both sides of each tire.",L::Custom,0,-1,Lane,10},
    {"High clearance","Two drums    /    83 km/h",
     "Clear both drums in one pass.","Coast over the crests. Try a second pass a little faster and check for tire contact.",L::Custom,0,-1,Lane,13},
    {"Two saves","Two kicks    /    52 km/h",
     "Catch it twice in a row.","Expect a left kick on wet asphalt and a right kick on snow. Straighten up between them.",L::Custom,0,-1,Lane,17},
    {"Belt stop","32 free belts    /    100 km/h",
     "Brake hard at the line.","Try to hold the car straight. Lock the belts in What if? and compare stopping distances.",L::Custom,0,-1,Lane,20},
    {"Build a lane","Eight bays    /    32 layouts",
     "Make your own test course.","Pick surfaces, obstacles and an entry speed. Copy the lane code to share your layout.",L::Custom,0,-1,Editor,0},

    {"Proving ground","The full site",
     "Start out on the main test site.","Choose a starting line. Use the map in free drive for directions between stations.",L::Loop,0,-1,Area},
    {"The Quarry","Compact    /    14 stations",
     "Put every surface within reach.","The climbs are side by side. Look below them for ice, mud, articulation holes and stone.",L::ShortCourse,0,-1,Area},
    {"The Apron","Six games",
     "Aim the car like a cue.","Choose a game and an angle. A single hit can set a whole chain in motion.",L::Sweep,45,-1,Area},
    {"High Loop","Five speed tests",
     "Find the smallest change that works.","Start at the suggested speed, coast and watch the tire loads as you go upside down.",L::AllFour,136,-1,Area},
    {"The Works","Five moving courses",
     "Drive onto a road that tips.","Each steel deck turns on its own pivot. Try to hold the first one level.",L::Balance,20,-1,Area},
    {"North Pass","21 bends    /    six sectors",
     "Climb from the forest to the snow.","Choose the ascent or descent. Compare a fast clean run with a low-energy one.",L::NorthPass,0,-1,Area},

    {"Loose shoulder","Gravel    /    32 km/h",
     "Hold a steady line.","The soft shoulder changes sides. Drive again on the same tracks and try a different line.",L::Custom,0,-1,Lane,11},
    {"Mud staircase","Trail tires help    /    14 km/h",
     "Make the climb twice.","Try both limited slips with traction control off. See how the ruts change your second run.",L::Custom,0,-1,Lane,23},
    {"Split slope","Mixed grip    /    25 km/h",
     "Find a faster way through the gates.","Get the tires out of the softest part. Try a new starting line on the second pass.",L::Custom,0,-1,Lane,24},
    {"Scree","Rocks and gravel    /    18 km/h",
     "Keep all four tires on the ground.","Crawl over the rocks, then try it faster. Compare the wheel loads with the firm surface.",L::Custom,0,-1,Lane,25},
    {"Powder pass","Snow    /    38 km/h",
     "Leave four unbroken tracks.","Use just enough power to get over both crests. Look at the tracks for gaps at the top.",L::Custom,0,-1,Lane,26},
    {"Water table","Deep water    /    120 km/h",
     "Find the first tire to lose grip.","Brake hard at the second pool. Try again on worn tires and check the water under each one.",L::Custom,0,-1,Lane,4},

    {"Five minutes","N1    /    Clear    /    8.53 km",
     "Can you beat 5 minutes?", "Accelerate early out of the hairpins. Watch your delta against the blue car at each split.",L::NorthPass,0,-1,Tour,0,-1,88.},
    {"Bring it back","N2    /    Freezing fog    /    8.53 km",
     "Get 1.381 kWh back on the ice.", "Keep the motors charging on the way down. Meet the energy target by 12:55.42.",L::Summit,0,-1,Tour,9,-1,57.},
    {"Heavy rain","T1    /    Loaded    /    5.29 km",
     "Get the cargo to the wind farm.","A passenger and cargo add 225 kg. Check the loads on landing and brake early before the spring.",L::Timber,0,-1,Tour,12,-1,6.},
    {"Snow line","T2    /    Winter tires    /    5.29 km",
     "Come down through the snow.","Find the line on buried rocks. Watch the recorded run for the downhill braking points.",L::TimberBack,0,-1,Tour,18,-1,86.},
    {"First jump","T1    /    Practice    /    Sector 1",
     "Find a soft landing.","Start moving at the timing line. Try the first jump at 60 km/h, then 80. Check the peak load.",L::Timber,0,-1,Tour,10,0,4.},
    {"Wet hairpins","N1    /    Practice    /    Sector 3",
     "Carry speed through the switchbacks.","Start at the third sector. Try different braking points and link the corners.",L::NorthPass,0,-1,Tour,1,2,0.},

    {"Crosswind","Dry    /    90 km/h",
     "Pass all eight gates.","Watch the two wind bars. The nose enters the gust first. Make a small correction before the tail arrives.",L::Custom,0,-1,Lane,27},
    {"Ice gale","Ice and snow    /    74 km/h",
     "Catch the car before it slides.","The first gust pushes right. Aim a little to the left before the ice. Straighten up as the wind dies.",L::Custom,0,-1,Lane,28},
    {"Air drift","Two jumps    /    92 km/h",
     "Land between the cones.","Turn before takeoff. Try to clear six gates without damage. Check how long all four tires were in the air.",L::Custom,0,-1,Lane,29},
    {"Call it","Split pins    /    75 km/h",
     "Pick a pin without steering.","Coast until you hit the ball, then brake. Try Reverse wind in replay to send the same shot to the other pin.",L::Custom,0,-1,Lane,30},
    {"Bend it","Two gusts    /    85 km/h",
     "Get both pins. Miss the drum.","Coast straight into the ball, then brake. Watch the second gust bring it back. Try removing just one fan bank.",L::Custom,0,-1,Lane,31},
    {"Countersteer","Two kicks    /    52 km/h",
     "Save the slide on wet asphalt and snow.","The rear kicks left, then right. Can you make six clean gates? Replay your steering without the wind.",L::Custom,0,-1,Lane,32}
};
static_assert(std::size(picks)==D::count);
static_assert(sections.size()==D::pages+1);
// The page order can change without renumbering saved cards. Keep
// Mountains and Terrain two and three presses left of Start here.
constexpr std::array order{0,1,2,3,4,5,6,7,10,8,9,D::pages};
static_assert(order.size()==sections.size());
int adjacent(int page,int step){
    int i=int(std::find(order.begin(),order.end(),page)-order.begin());
    return order[wrapI(i+step,int(order.size()))];
}
} // namespace
namespace {
constexpr int offset(const Pick& q){return q.place==L::SplitGrade&&q.action==Direct?75:0;}
void freeRun(Game& g,const Pick& q){
    if(q.action==Lane||q.action==Editor||q.action==School){
        const auto lane=builder::preset(q.option);
        g.restart(Mode::Free,L::Custom,lane.kmh>0,lane.kmh,97,0,lane.suspension(),lane.cm,lane.track,lane.sky);
        return;
    }
    std::optional<Suspension> suspension;
    if(loop::contains(q.place)||works::contains(q.place))suspension=Suspension{Package::Raised,0};
    g.restart(Mode::Free,q.place,q.speed>0,q.speed,97,0,suspension,offset(q));
}
}
int Discover::id()const{
    if(page!=pages)return page*rows+choice[page];
    return favoriteCount?favorites[choice[page]]:-1;
}
int Discover::star(int value)const{
    for(int i=0;i<favoriteCount;i++)if(favorites[i]==value)return i;
    return -1;
}
void Discover::open(Pilot& p){
    if(p.screen!=Screen::Home&&p.screen!=Screen::Pause)return;
    previous=p.cursor;parent=p.screen;
    if(!loaded){
        loaded=true;
        if(!p.game.data.empty()){
            std::ifstream in(p.game.data/"discover.cfg");
            std::string version;
            if((in>>version)&&version=="PG1"){
                int n;
                while(favoriteCount<rows&&in>>n)
                    if(n>=0&&n<count&&star(n)<0)favorites[favoriteCount++]=n;
            }
        }
    }
    notice.clear();paused=false;p.noticeLeft=0;
    p.enter(Screen::Discover);
}
void Discover::close(Pilot& p){
    p.enter(parent,previous);
}
void Discover::reset(){
    preview.reset();roller.reset();scene.reset();clip=-1;elapsed=0.;
}
void Discover::select(Pilot& p,int section,int row){
    int before=id();
    page=wrapI(section,pages+1);
    if(row>=0&&row<size())choice[page]=row;
    if(id()!=before){clip=-1;elapsed=0.;paused=false;}
    notice.clear();p.hits.clear();
}
void Discover::favorite(Pilot& p){
    int value=id();if(value<0)return;
    int position=star(value);
    if(position>=0){
        for(int i=position+1;i<favoriteCount;i++)favorites[i-1]=favorites[i];
        --favoriteCount;choice[pages]=min(choice[pages],max(0,favoriteCount-1));
        if(page==pages){clip=-1;elapsed=0.;paused=false;}
        notice="Removed from Pinned";
    }else if(favoriteCount==rows){
        notice="Six pins in use. Remove one to make room.";until=p.time+3.;return;
    }else{
        favorites[favoriteCount++]=value;
        notice=fmt("Pinned    %d / %d",favoriteCount,rows);
    }
    if(!p.game.data.empty()){
        auto file=p.game.data/"discover.cfg";
        auto next=file;next+=".new";
        std::ofstream out(next);
        out<<"PG1\n";
        for(int i=0;i<favoriteCount;i++)out<<favorites[i]<<'\n';
        out.close();
        std::error_code e;
        if(out)fs::rename(next,file,e);
        if(!out||e)notice="Couldn’t save your pins to disk";
    }
    until=p.time+2.6;p.hits.clear();
}
void Discover::surprise(Pilot& p){
    if(!left){
        std::iota(bag.begin(),bag.end(),0);
        std::minstd_rand random{std::random_device{}()};
        std::shuffle(bag.begin(),bag.end(),random);
        if(bag.back()==id())std::swap(bag[0],bag.back());
        left=count;
    }
    int next=bag[--left];
    select(p,next/rows,next%rows);
}
void Discover::key(Pilot& p,K key){
    if(key==K::Back){close(p);return;}
    if(key==K::Reverse){surprise(p);return;}
    if(key==K::Reset){favorite(p);return;}
    if(key==K::Overlay){paused=!paused;p.hits.clear();return;}
    if(key==K::Left||key==K::PaintMinus){select(p,adjacent(page,-1),-1);return;}
    if(key==K::Right||key==K::PaintPlus||key==K::Strip){select(p,adjacent(page,1),-1);return;}
    if(id()<0){if(key==K::Accept)select(p,0,-1);return;}
    if(key==K::Accept||key==K::Space){start(p,key==K::Space);return;}
    if(key==K::Up||key==K::Down)select(p,page,wrapI(choice[page]+(key==K::Down?1:-1),size()));
}
void Discover::start(Pilot& p,bool configure){
    int selected=id();
    if(selected<0||p.screen!=Screen::Discover)return;
    const auto& q=picks[selected];
    if(configure&&!q.alternate())return;
    if(q.action==Tour&&(!scene.pace||scene.selected!=q.option)){
        scene.select(p,q.option);
        if(!scene.pace){notice=scene.warning;until=p.time+3.;return;}
    }
    // The preview has no recording slots and owns none of these controls.
    // Back from a setup restores the prior map and challenge selections.
    p.discoverReturn=Pilot::LogReturn{{p.cursor,p.station,p.book,p.event,p.flying,p.loopChoice,p.approachAngles},
        p.dayRow,p.lastFull,p.lastQuarry,p.lastApron,p.lastLoop,p.lastWorks,p.lastNorth,p.beforeApron};
    notice.clear();paused=false;
    if(q.action==Tour){
        if(!configure){p.game.startStage(scene.pace,q.sector);p.driveStart();return;}
        auto& menu=p.mountains;
        menu=scene;
        menu.parent=Screen::Discover;menu.previous=p.cursor;
        menu.watch=menu.paused=false;
        p.enter(Screen::Tour);
        return;
    }
    if(q.action==Area)configure=!configure;
    if(q.action==Direct||q.action==Area||q.action==Lane||q.action==Editor||q.action==School){
        if(!configure&&(q.action==Direct||q.action==Area||q.action==Lane)){
            freeRun(p.game,q);p.flying=p.game.flying;
            if(loop::contains(q.place)||works::contains(q.place))p.loopChoice=0;
            p.driveStart();return;
        }
        p.chooseStation(stationIndex(q.place));p.flying=q.speed>0;
        p.enter(Screen::Stations);
        if(q.action==Lane){
            p.editor.stage({builder::preset(q.option),0,q.option});
            p.editor.row=LaneEditor::Course;
        }else if(q.action==School)p.school.open(p);
        else if(q.action!=Editor){
            if(q.speed){p.speedStation=p.station;p.customSpeed=q.speed;}
            if(p.packageMenu())p.loopChoice=0;
            if(p.canAim())p.approachAngles[p.station-apronFirst]=0;
            if(p.lineMenu())p.offsetCM[p.station]=offset(q);
        }
        return;
    }
    if(q.action==Trial||q.action==Lap||q.action==Day){
        p.book=q.action==Trial?1+q.option/series::perPage:0;
        p.event=q.action==Trial?q.option%series::perPage:0;
        if(!configure&&q.action!=Day){p.launch(q.action==Lap?Mode::Lap:Mode::Trials);return;}
        p.enter(Screen::Events);
        if(q.action==Day)p.dayMenu(true);
        return;
    }
    if(q.action==Lab){p.enter(Screen::Lab);return;}
    p.enter(Screen::Settings);
    switch(q.action){
        case Dyno:p.setupPage(1);p.cursor=Pilot::MotorsRow;p.tap(K::Reset);break;
        case Clutch:p.setupPage(1);p.cursor=Pilot::ClutchRow;p.tap(K::Space);break;
        case Springs:p.setupPage(0);p.cursor=Pilot::SuspensionRow;p.tap(K::Space);break;
        case Tires:p.setupPage(0);p.cursor=Pilot::TireRow;p.tap(K::Space);break;
        case Haptics:p.setupPage(3);p.cursor=touch::Tires;break;
        default:break;
    }
}
namespace {
bool impact(const Pick& q){
    return q.place==L::Wall||q.place==L::Target||q.place==L::Offset||
        q.place==L::EdgeLeft||q.place==L::Ditch||q.action==Lab;
}
double seconds(const Pick& q){
    if(q.action==Tour)return 12.;
    if(q.action==Lane&&q.option==4)return 4.65;
    if(q.wind()){
        constexpr double length[]={6.5,7.92,6.45,3.8,7.45,11.3};
        return length[q.option-27];
    }
    if(q.action==Lane&&q.option>=23)return 10.;
    if(q.action==Tires||q.action==Springs)return 7.3;
    if(q.example>=0)return guide::motion[q.example].seconds;
    if(impact(q))return q.place==L::Ditch?2.45:1.55;
    if(q.action==Dyno)return 4.65;
    if(q.place==L::AllFour)return 11.6;
    if(q.place==L::Loading)return 4.65;
    if(q.place==L::Chain)return 8.6;
    if(q.place==L::Curl)return 8.2;
    if(q.place==L::Summit||q.place==L::NorthPass)return 3.1;
    if(q.place==L::Custom&&q.option==22)return 2.82;
    if(q.place==L::Custom&&q.option==19)return 3.45;
    if(q.action==Clutch)return 4.3;
    return 7.;
}
double rate(const Pick& q,double now){
    if(q.action==Tour)return .96;
    if(q.shot()){
        double hit=q.option==30?3.12:7.01;
        if(abs(now-hit)<.30)return .33;
        return now<1.38?1.18:.82;
    }
    if(q.wind())return q.option==29&&now>1.3&&now<2.1?.35:1.;
    if(impact(q)){
        if(q.place==L::Ditch)return .52;
        return now>.38&&now<.84?.12:.56;
    }
    if(q.place==L::Weightless||q.place==L::AllFour)return now>5.85&&now<7.98?.46:1.13;
    if(q.place==L::Bowl&&((now>2.17&&now<2.66)||(now>5.28&&now<6.13)))return .43;
    if(q.place==L::Flight&&now>1.08&&now<1.53)return .214;
    if(q.place==L::Twin&&now>6.9&&now<8.25)return .50;
    if(q.place==L::Catch&&now>3.54&&now<4.64)return .35;
    if(q.place==L::Pole&&now>.49&&now<.77)return .079;
    if(q.example>=0)return guide::motion[q.example].rate;
    return q.place==L::Summit||q.place==L::NorthPass?.54:.86;
}
double filmTime(const Pick& q,const MountainTour& scene,double t){
    return (q.sector>0?scene.pace->target.fast.gates[q.sector-1].seconds:0.)+q.intro+t;
}
void begin(Pilot& p,Discover& v,const Pick& q,int id){
    if(q.action==Tour){
        if(!v.scene.pace||v.scene.selected!=q.option)v.scene.select(p,q.option);
        v.roller.reset();v.clip=id;v.elapsed=0.;
        if(v.scene.pace){
            v.scene.watch=true;v.scene.elapsed=filmTime(q,v.scene,0.);
            v.preview=v.scene.preview;
        }else{v.preview.reset();v.notice=v.scene.warning;v.until=p.time+3.;}
        return;
    }
    if(v.scene.preview){v.preview.reset();v.scene.reset();}
    if(!v.preview)v.preview=std::make_shared<Game>();
    auto& g=*v.preview;v.clip=id;v.elapsed=0.;
    g.setup={};g.flags=Controls::Raw;g.response={};v.roller.reset();
    if(q.action==Tires||q.action==Springs){
        g.restart(Mode::Free,L::Pits);return;
    }
    if(q.example>=0){guide::startExample(g,q.example);return;}
    if(q.action==Dyno){
        v.roller=std::make_shared<dyno::Run>();
        v.roller->reset(g.car,{},{});g.loc=L::Custom;
        return;
    }
    if(q.action==Trial)g.startTrial(q.option);
    else freeRun(g,q);
    if(q.terrain()){
        // Start the preview as the front tires approach the first bay.
        // Leave the entire approach in the playable lane.
        auto rear=g.car.frame().p.flat();rear.x=builder::begin-3.68;
        g.car.place(rear,0.,g.car.speed());
        g.run.begin(g.car);g.progress.last=g.car.frame().p;
        g.passage.position=g.progress.last.x+spec::base*.5-builder::begin;
    }
    if(q.place==L::Summit||q.place==L::NorthPass){
        bool down=q.place==L::Summit;
        auto& road=alpine::pass();
        auto a=road.at(down?road.topLine()-83.:442.);
        g.car.place(a.at.flat(),angle(a.dir*(down?-1.:1.)),down?14.:12.);
        g.run.begin(g.car);g.progress.last=g.car.frame().p;
    }
    if(q.place==L::Loading){
        g.car.place({1716.,302.},pi*.5,0.);
        g.run.begin(g.car);g.progress.last=g.car.frame().p;
    }
    if(impact(q)){
        // Begin a little upstream of contact. The full drive still starts
        // at the actual entry line and accepts steering before the impact.
        V p=pg::start(q.place).p;
        double hit=q.place==L::Ditch?1183.:q.place==L::EdgeLeft?1360.:1220.;
        p.x=hit-(q.place==L::Ditch?16.:3.92+q.speed/3.6*.48);
        if(q.action==Lab)p.y+=.67;
        g.car.place(p,0.,q.speed/3.6);g.run.begin(g.car);g.progress.last=p;
    }
}
void advance(Discover& view,const Pick& q,int ticks){
    auto& g=*view.preview;
    if(q.action==Springs||q.action==Tires)return;
    if(q.example>=0){guide::advance(g,guide::motion[q.example],ticks);return;}
    if(view.roller){
        auto& r=*view.roller;
        while(r.ticks()<ticks&&r.step(g.car)){}
        return;
    }
    for(int k=g.run.size();k<ticks;k++){
        Driver u{};u.analog=true;
        if(q.wind())u=builder::windDisplay(g,q.option);
        else if(q.place==L::NorthPass||q.place==L::Summit){
            auto& lane=alpine::pass();
            Pose pose=g.car.frame();
            double at=lane.locate(pose.p).s;
            V aim=lane.at(at+(q.place==L::Summit?-10.:10.)).at;
            u.steer=clamp(.115*pose.local(aim).y,-.7,.7);u.power=q.place==L::Summit?.065:.18;
        }else if(q.action==Clutch||(q.place==L::Custom&&q.option==22))u.power=.35;
        else if(q.place==L::Custom&&q.option==16)u.brake=k>=766;
        else if(q.place==L::Custom&&q.option==20)u.brake=k>=536;
        else if(q.action==Lane&&q.option==4)u.brake=k>=900;
        else if(q.action==Lane&&q.option==23)u.power=.39;
        else if(q.action==Lane&&q.option==26)u.power=.32;
        else if(q.action==Lane&&(q.option==11||q.option>=24))u.power=.24;
        else if(q.place==L::Custom&&(q.option==9||q.option==10))u.power=.22;
        else if(q.place==L::Loop||q.place==L::ShortCourse)u.power=q.place==L::Loop?.52:.16;
        else if(q.place==L::Loading){
            if(k==0)g.gear=-1;
            u.power=k<575?.39:.10;u.brake=k>1680?.52:0.;
        }else if(q.place==L::Chain||q.place==L::Curl)u.brake=g.round.first>=0;
        else if(q.place==L::Balance)u.brake=k>=2520?.66:0.;
        g.tick(u);
    }
}
}
void Discover::update(Pilot& p){
    int selected=max(0,id());
    const auto& q=picks[selected];
    if(clip!=selected)begin(p,*this,q,selected);
    if(!p.active||paused||id()<0)return;
    const auto speed=rate(q,elapsed),length=seconds(q);
    elapsed+=min(.05,p.dt)*speed;
    if(elapsed>length+.82*speed){begin(p,*this,q,selected);return;}
    if(q.action==Tour){
        if(scene.pace)scene.elapsed=filmTime(q,scene,min(elapsed,length));
        return;
    }
    advance(*this,q,int(min(elapsed,length)/spec::tick+1.e-8));
}
void Discover::frame(Pilot& p,Frame& f,double aspect){
    int selected=max(0,id());
    const auto& q=picks[selected];
    if(clip!=selected)begin(p,*this,q,selected);
    if(q.action==Tour){
        scene.frame(p,f,aspect);
        f.camera.shift=clamp(456./p.width,.16,.43);f.camera.raise=.304;
        return;
    }
    auto& g=*preview;
    if(q.action==Springs||q.action==Tires){equipment(p,f,aspect,q.action==Tires);return;}
    if(q.example>=0){
        guide::previewCamera(f,preview,q.example,elapsed,aspect);
    }else{
        f.interpolated=sample(g.car);f.preview=preview;f.inspection=true;f.garage=f.mirror=f.lamps=false;
        auto& c=f.camera;
        c.view=5;c.fov=clamp(38.*1.72/aspect,33.,47.);
        V focus=g.car.frame()*V{1.44,0.,.61};
        V eye={-5.3,-5.7,2.38};
        double orbit=.29*sat(elapsed/seconds(q))-.14;
        double direction=pg::start(q.place).yaw;
        if(impact(q)){
            eye={-1.42,q.place==L::EdgeLeft||q.place==L::Offset?9.3:-9.3,2.38};
            if(q.place==L::Ditch)eye={3.1,-12.1,3.8};
        }else if(q.place==L::Summit||q.place==L::NorthPass){
            direction=angle(g.car.frame().r.a);
            focus+=heading(direction)*1.75;
            eye={-10.9,-3.3,3.65};
        }else if(q.place==L::Loop||q.place==L::ShortCourse){
            if(q.action==Area){eye={-49.,-36.,42.};orbit=.39*sin(elapsed*.37);}
            else eye={-8.8,-3.3,2.12};
        }else if(q.place==L::Loading){
            focus=mix(focus,V{1716.,289.,.75},.47);
            eye={-5.,-12.4,8.5};
        }
        else if(q.place==L::Custom){
            eye={-5.4,-5.8,3.72};
            if(q.action==Dyno)eye={5.5,-8.75,3.28};
            else if(q.wind()){
                // The cross-section and its active banks are both visible
                // above the instructions. Rise over the near row of fans.
                double sign=q.option==28?-1.:1.;
                double side=smooth(.14,1.35,elapsed);
                V high{-7.94,sign*10.15,8.52};
                V low{-11.28,sign*2.83,2.34};
                focus+=X*mix(1.05,.26,side);
                eye=mix(low,high,side);
                orbit=.054*sin(elapsed*.97);
                if(q.shot()){
                    auto& lay=builder::placed(g.car.spec.road.track);
                    int k=builder::LaneObjects::first;
                    const auto& ball=lay.at(k);
                    auto pose=g.car.state.markers.pose(ball,k);
                    V centre=pose.p+pose.r.c*ball.balance();
                    double line=builder::LaneObjects::line(q.option==30?2:4);
                    V pins{line,builder::center,.67};
                    double follow=smooth(1.03,1.82,elapsed);
                    double close=smooth(12.,2.,gap(pins,centre));
                    V aim=mix(centre+X*.87,pins+V{.4,0.,.11},close);
                    focus=mix(focus,aim,follow);
                    eye=mix(eye,mix(V{-9.52,2.98,5.17},V{-6.77,-.32,5.67},close),follow);
                }else if(q.option==29){
                    eye=mix(low,V{-9.2,3.04,1.13},smooth(.28,1.27,elapsed));
                }
            }
            else if(q.terrain()){
                focus+=X*1.93;
                eye={-9.56,-4.18,4.87};
                orbit+=.19*sin(elapsed*.61);
            }
            else if(q.option==16||q.option==13)eye={1.8,-9.6,2.01};
        }else if(q.place==L::AllFour){
            eye={2.25,-12.1,0.};eye.z=4.25*g.car.frame().r.c.z;
        }else if(apron::contains(q.place))eye={-5.1,-7.2,4.82};
        if(q.action==Dyno){
            auto& rig=f.rigging.emplace();
            for(int i=0;i<4;i++){
                auto& t=roller->rig.ties[i];
                rig.tie[i]=g.car.frame()*t.at;rig.anchor[i]=t.anchor;
            }
        }
        if(q.place==L::Custom&&q.option==16){
            auto& layout=builder::placed(g.car.spec.road.track);
            constexpr int j=builder::LaneObjects::first;
            auto& ball=layout.at(j);auto pose=g.car.state.markers.pose(ball,j);
            auto center=pose.p+pose.r.c*ball.balance();
            auto goal=layout.at(j+8).foot;
            double frameBall=smooth(1.25,1.67,elapsed);
            double framePins=smooth(12.,2.,gap(goal,center));
            focus=mix(focus,mix(center+X*1.52,goal+V{.8,-.4,.51},framePins),frameBall);
            eye=mix(eye,mix(V{-4.8,-10.65,4.52},V{-5.,-7.86,3.56},framePins),frameBall);
        }else if(q.place==L::Curl){
            auto& layout=apron::tests[apron::index(L::Curl)];
            auto j=int(site().apronFirst)+layout.first;
            auto& ball=site().markers[j];auto pose=g.car.state.markers.pose(ball,j);
            V center=pose.p+pose.r.c*ball.balance();
            double follow=g.round.first<0?0.:smooth(0.,.42,g.round.age());
            focus=mix(focus,center+X*1.38,follow);
            eye=mix(eye,V{-6.52,-8.1,6.1},follow);
        }else if(q.place==L::Chain){
            V first=apron::tests[apron::index(L::Chain)].at;
            double near=smooth(26.,5.,gap(first,focus));
            focus=mix(focus,first+V{3.1,1.05,.48},near);
            eye=mix(eye,V{-4.,-10.6,7.23},near);
        }
        auto basis=rz(direction+orbit);
        c.position=focus+basis*eye;
        c.position.z=max(c.position.z,elevation(g.car.spec.road,c.position)+1.15);
        c.target=focus;
    }
    // Keep the car inside the open part of the window at narrow aspect ratios.
    f.camera.shift=clamp(472./p.width,.16,.43);
    f.camera.raise=q.wind()?.106:q.terrain()?.211:.021;
    auto& c=f.camera;
    if(q.example>=0&&q.place!=L::Weightless)
        c.target+=Z*(.086*gap(c.position,c.target)*tan(c.fov*deg*.5));
    if(aspect<1.25)c.fov=min(67.,c.fov*1.25/aspect);
}
namespace {
void pin(double x,double y,RGB color,double r=8.5){
    std::vector<V> vertices;
    for(int j=0;j<10;j++)vertices.push_back(V{x,y}+heading(-.5*pi+j*pi/5.)*(j%2?r*.46:r));
    for(int j=0;j<10;j++)polygon({{x,y},vertices[j],vertices[(j+1)%10]},color);
}
string actionName(const Pick& q){
    if(q.action==Tour)return q.sector<0?"Race":"Practice";
    if(q.action==Area)return "Open map";
    if(q.action==Lane)return "Drive lane";
    if(q.action==Trial)return "Start trial";
    if(q.action==Lap)return "Start lap";
    if(q.action==Day)return "Pick a day";
    if(q.action==School)return "Choose test";
    if(q.action==Clutch)return "Compare";
    if(q.action==Haptics)return "Try it";
    return q.starts()?"Drive":"Open";
}
string alternateName(const Pick& q){
    if(q.action==Tour)return "Tour board";
    if(q.action==Area)return "Drive now";
    if(q.action==Lane)return "Edit lane";
    if(q.action==Trial||q.action==Lap)return "Briefing";
    return "Starting line";
}
}
void Discover::draw(Pilot& p)const{
    const bool pad=p.padHints();
    const double W=p.width,H=p.height,left=54.;
    int selected=id(),row=choice[page];
    const auto& q=picks[max(0,selected)];
    constexpr double list=395.,hero=508.;
    {
        Background strips;
        gradient(0,0,810.,H,shade,shade,.99,0.);
        gradient(0,0,585.,H,shade,shade,.91,0.);
        gradient(0,0,W,330.,shade,shade,1.,0.,true);
        gradient(0,0,W,188.,shade,shade,.67,0.,true);
        gradient(0,H-355.,W,355.,shade,shade,0.,.99,true);
        gradient(0,H-255.,W,255.,shade,shade,0.,.95,true);
    }
    for(int j=0;j<3;j++){
        double x=left+10*j;
        polygon({{x,69.},{x+15.,40.},{x+22.,40.},{x+7.,69.}},accent);
    }
    text("Discover",left+62.,54.,36,white,Bold,0,-1.15);
    text(fmt("%d activities",count),left+236.,56.,18.,muted,Medium);
    auto button=[&](double x,double y,double w,string cap,string label,K key,bool main=false){
        rect(x,y-25.,w,50.,main?accent:shade,main?1.:.83,8.);
        if(!main)border(x+.5,y-24.5,w-1.,49.,white,.16,7.5);
        double width=max(33.,14.+cap.size()*8.);
        rect(x+10.,y-15.,width,30.,white,main?.23:.12,5.);
        text(cap,x+10.+width*.5,y,14.,white,Bold,.5);
        text(label,x+20.+width,y,18.,white,Bold,0,-.15,1.,w-width-30.);
        p.hit(x,y-25.,w,50.,Click::KeyAction,int(key));
    };
    button(W-393.,54.,193.,pad?"L3":"G","Surprise me",K::Reverse);
    button(W-187.,54.,133.,pad?"B":"Esc","Back",K::Back);
    double x=left;
    auto nav=[&](bool right){
        rect(x,106,65.,38.,white,.10,6.);
        text(pad?right?"RB":"LB":right?"→":"←",x+32.5,125.,17,white,Bold,.5);
        p.hit(x-2.,103,69.,44.,Click::KeyAction,int(right?K::Right:K::Left));
    };
    nav(false);x+=79.;
    const double w=(W-left*2.-158.)/(pages+1);
    for(int j:order){
        bool active=page==j;
        string label=sections[j];
        if(j==pages)label+=fmt("  %d",favoriteCount);
        text(label,x+w*.5,126.,17.,active?white:muted,active?Bold:Medium,.5,0.,1.,w-6.);
        p.hit(x,100.,w,57.,Click::Category,j);
        if(active)rect(x+5.,154.,w-10.,3.,accent,1.,1.);
        x+=w;
    }
    nav(true);
    rect(left,157.,W-2.*left,1.,white,.16);
    double dy=min(96.,(H-337.)/rows);
    double top=197.+max(0.,H-980.)*.22;
    if(page==pages&&!favoriteCount){
        text("Keep six favorites",left,top+60.,29.,white,Bold,0,-.5);
        text(pad?"Press Y on any activity to pin it here.":"Press R on any activity to pin it here.",left,top+106,19.,muted,Medium);
        button(left,top+183,224.,pad?"A":"Return","Browse tests",K::Accept,true);
    }
    for(int j=0;j<size();j++){
        int id=page==pages?favorites[j]:page*rows+j;
        auto& item=picks[id];bool active=j==row;
        bool favorite=star(id)>=0;
        double y=top+j*dy,h=dy-7.;
        rect(left,y,list,h,active?white:shade,active?.97:.66,9.);
        RGB ink=active?shade:white;
        if(active)rect(left+9.,y+17.,4.,h-34.,accent,1.,2.);
        text(item.name,left+28.,y+h*.5-12.,22.,ink,active?Bold:Medium,0,-.37,1.,list-92.);
        text(item.label,left+28.,y+h*.5+16.,16.,active?0x51616a:muted,Medium,0,0.,1.,list-66.);
        if(favorite)pin(left+list-34.,y+h*.5,active?accent:warm,12.);
        if(j!=row)p.hit(left,y,list,h,Click::Pick,j);
        else p.hit(left,y,list,h,Click::KeyAction,int(K::Accept));
    }
    if(selected>=0){
        string motion=paused?"Paused":q.action==Tour?"Tour line":"Live preview";
        auto& g=preview?*preview:p.game;
        double speed=roller?roller->rig.speed:g.car.speed();
        if(q.action==Tour&&scene.pace)speed=scene.pace->line.at(scene.elapsed).car.velocity;
        double cy=200.;
        rect(W-326.,cy-20.,272.,41.,shade,.8,20.);
        circle(W-304.,cy,4.6,paused?low:ice);
        text(motion,W-289.,cy,16.,white,Bold);
        string reading=fmt("%.0f km/h",speed*3.6);
        if(q.action==Tires)reading="Studded";
        if(q.action==Springs)reading=fmt("%+.0f mm",5.-105.*cos(elapsed*1.72));
        if(q.place==L::Bowl&&g.round.first>=0.)reading=fmt("%d / 10 pins",g.round.tipped());
        if(q.action==Dyno&&roller&&!roller->samples.empty())reading=fmt("%.0f kW",roller->samples.back().contactMean);
        if(q.place==L::Custom&&q.option==16&&elapsed>1.3)reading=fmt("%d / 2 pins",g.passage.tally.pins());
        if(q.shot()&&g.car.state.markers.count)reading=fmt("%d / 2 pins",g.passage.tally.pins());
        else if(q.wind()&&!q.shot()){
            auto force=gust::measure(g.car).force.y;
            if(abs(force)>40.)reading=fmt("%s %.2f kN",force>0?"←":"→",abs(force)*.001);
            else if(g.passage.tally.passed)reading=fmt("%d / %d gates",g.passage.tally.gates(),builder::Goals(g.car.spec.road.track).gates);
        }
        text(reading,W-78.,cy,16.,white,Digits,1.);
        p.hit(W-326.,cy-20.,272.,41.,Click::KeyAction,int(K::Overlay));
        if(!(notice.empty()||p.time>until)){
            rect(W-499.,cy+41.,445.,44.,shade,.9,8.);
            text(notice,W-72.,cy+63.,17.,ice,Bold,1.,0.,1.,407.);
        }
        double width=W-hero-60.;
        text(q.task,hero,H-217.,36.,white,Bold,0,-.98,1.,width);
        // Wrap at a word boundary. Two lines leave room for both action
        // buttons even at the 1330-unit minimum width.
        string tip=q.tip;
        size_t limit=size_t(min(88.,width/10.2));
        if(tip.size()>limit){
            size_t split=tip.rfind(' ',limit);
            if(split!=string::npos){
                text(tip.substr(0,split),hero,H-167.,20.,white,Medium,0,-.18,.88,width);
                tip=tip.substr(split+1);
                text(tip,hero,H-137.,20.,white,Medium,0,-.18,.88,width);
            }
        }else text(tip,hero,H-167.,20.,white,Medium,0,-.18,.88,width);
        double actionX=hero;
        button(actionX,H-65.,205.,pad?"A":"Return",actionName(q),K::Accept,true);
        actionX+=218.;
        if(q.alternate()){
            button(actionX,H-65.,207.,pad?"X":"Space",alternateName(q),K::Space);
            actionX+=220.;
        }
        button(actionX,H-65.,135.,pad?"Y":"R",star(selected)<0?"Pin":"Unpin",K::Reset);
        text(pad?"↑ ↓   Choose      R3   Pause preview":"↑ ↓   Choose      U   Pause preview",left,H-65.,17.,muted,Medium,0,0,1.,list);
        if(parent==Screen::Pause&&(q.starts()||q.action==Area))
            text("Starting replaces this drive",left,H-107.,16.,warm,Medium);
    }
}
} // namespace pg::art
