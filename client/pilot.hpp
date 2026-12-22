#pragma once
#include "overlay.hpp"
#include "cadence.hpp"
#include "resolution.hpp"
#include "plots.hpp"
#include "archive.hpp"
#include "repeat.hpp"
#include "course.hpp"
#include "dimensions.hpp"
#include "controller_view.hpp"
#include "gripcheck.hpp"
#include "audition.hpp"
#include "contact_patch.hpp"
#include "lane_editor.hpp"
#include "slide_school.hpp"
#include "dyno_view.hpp"
#include "discover.hpp"
#include "mountain_tour.hpp"
#include "photo.hpp"
#include "retry_view.hpp"
#include "coach_view.hpp"
#include "highlight_view.hpp"
#include "tire_view.hpp"
#include "navigation.hpp"
#include "bindings.hpp"
#include <deque>
#include <array>
#include <string>
namespace pg::art {
using std::string;
// Virtual controls are shared by the AppKit event loop, the controller adapter
// and the scripted UI checks. Physics never consults a device or wall clock.
enum class Key {
    None,Up,Down,Left,Right,W,A,S,D,Space,Park,Accept,Back,Reverse,Neutral,
    Camera,Rear,Reset,Service,Tow,Map,Events,Telemetry,Inspect,Replay,Save,Load,Export,
    PaintMinus,PaintPlus,Options,Help,Reveal,Ghost,Overlay,Mute,FrameBack,FrameNext,
    One,Two,Three,Four,Five,Six,Seven,Eight,Nine,Zero,Slower,Faster,Shot,Hazards,Lamps,Strip,About,FileLocation,Library,Log,Build,CopyLane,PasteLane,UndoLane,RedoLane,Photo,Rewind,KeepDrive,Highlights,Beam,Count
};
enum class Screen {Home,Drive,Pause,Stations,Events,Settings,Help,Inspect,Replay,Result,Studio,Comparison,Lab,Library,Repeat,Log,Photo,Coach,Highlights,School,Discover,Tour};
enum class Click {Row,Minus,Plus,Prev,Next,Back,Paint,Launch,Select,Toggle,Tab,Seek,KeyAction,Place,Layer,Cell,Pickup,Fastener,Sheet,Span,Footwell,Isolate,Variable,Measure,Lane,Section,Bind,BindTab,Highlight,TireOption,Dyno,Pick,Category,TourCell,TourTime};
struct Hit {
    Rect area;
    Click kind;
    int index=0;
};
struct Station {
    Location loc;
    const char* zone;
    const char* tip;
};
inline constexpr Station stations[]={
    {Location::Loop,"01","Follow the striped curbs through 24 gates."},
    {Location::Straight,"A","Use the 100 m boards to time a full stop."},
    {Location::Wet,"A","Brake hard on a uniform wet surface."},
    {Location::Split,"A","Left tires on polished asphalt, right tires on dry."},
    {Location::Pad,"B","Follow a circle or weave through the slalom."},
    {Location::Bump,"C","The left wheels meet a 50 mm bump first."},
    {Location::Hump,"C","Feel both wheels hit the same ridge together."},
    {Location::Pothole,"C","Three holes on the left get progressively deeper."},
    {Location::Ride,"C","Try the different spacings at a constant speed."},
    {Location::Hill,"D","Stop on the slope, then pull away."},
    {Location::Bank,"D","Cross alternating 2% and 8% slopes."},
    {Location::Surfaces,"E","Wet asphalt, paint, polish, water and gravel."},
    {Location::Ice,"E","Launch on ice or brake from a rolling start."},
    {Location::Cobbles,"E","Brake on the stones, then enter the mud."},
    {Location::Curb,"F","Clip the curb with the front left. Watch the toe."},
    {Location::Wall,"F","A rigid full-width impact. Inspect with I."},
    {Location::Offset,"F","A partial overlap on the left side of the nose."},
    {Location::EdgeRight,"F","Aim the right front wheel at the rounded edge."},
    {Location::EdgeLeft,"F","Test the driver side at 25% overlap."},
    {Location::Pole,"F","A narrow impact at the center of the car."},
    {Location::Target,"F","Compare the soft target with the rigid wall."},
    {Location::Ramp,"F","Carry speed over the ramp and land straight."},
    {Location::Ditch,"F","A ramp under one side feeds into the ditch."},
    {Location::Cross,"F","Open intersection with room to test steering."},
    {Location::Pits,"F","Explore the service road and practice parking."},
    {Location::Elk,"B","At 60 km/h, dodge left and return without touching a cone."},
    {Location::Weave,"B","Twelve cones at 18 m spacing. Pass the first on the right."},
    {Location::Flight,"G","Aim for 79 km/h before the ramp. Keep the steering straight."},
    {Location::Gap,"G","Coast from 108 km/h. Too slow and the nose catches the lip."},
    {Location::Esses,"G","Link five banked corners on gravel. Lift before you turn in."},
    {Location::Dock,"H","Thread the steel boxes. Mind the tire stacks on their corners."},
    {Location::Width,"H","Seven openings shrink to 2.42 m. Watch the mirrors."},
    {Location::Loading,"H","Reverse into the mint bay between four steel posts."},
    {Location::DryGrade,"Q1","Aim for 50 km/h on the crest. Full throttle launches the car."},
    {Location::WetGrade,"Q2","Repeat the dry test at 50 km/h. Too fast and you’ll fly."},
    {Location::ShaleGrade,"Q3","Try a hill start on loose gravel. Watch for wheelspin."},
    {Location::SnowGrade,"Q4","Use steady throttle on packed snow, then try the ice next door."},
    {Location::IceGrade,"Q5","Try from rest, then roll in at 58 km/h to carry the summit."},
    {Location::SplitGrade,"Q6","Left tires on ice, right on asphalt. Compare traction control."},
    {Location::Descent,"Q7","Brake on the 20% ice slope and watch the ABS cycle."},
    {Location::Ruts,"Q8","Follow both muddy grooves over a ridge into standing water."},
    {Location::Garden,"Q9","Find a line over uneven stone. Start near 14 km/h."},
    {Location::Articulation,"Q10","Four sets of diagonal holes. Crawl at 9–12 km/h to lift two tires."},
    {Location::Rollers,"Q11","Three ripple spacings lead into a pair of rolling crests."},
    {Location::Basin,"Q12","Follow the dashed ice circle or drift out onto the snow."},
    {Location::ShortCourse,"Q13","Follow the banking, turn right, cross the ford and loop back."},
    {Location::Ford,"Q14","Drive through standing water, then turn right onto the banking."},
    {Location::Sweep,"A1","Knock down all ten drums. Try a faster run for a quicker clear."},
    {Location::Chain,"A2","Nudge the lead pin. Brake before the red line and watch the curve."},
    {Location::Kick,"A3","Send the ball between the blue posts. Brake before the red line."},
    {Location::Curl,"A4","Leave the ball inside the rings. Brake before the red line."},
    {Location::Colors,"A5","Hit amber chevrons. Each blue drum costs one point. Cross the checks."},
    {Location::Bowl,"A6","Drive the ball into ten pins. Keep the car behind the red line."},
    {Location::AllFour,"H1","First run? Let go of both triggers and the stick. The car will coast."},
    {Location::Weightless,"H2","Take a few km/h off the approach. Try to float over the top and land cleanly."},
    {Location::Crown,"H3","Too fast and the body scrapes. Try a taller setup to gain clearance."},
    {Location::FullStop,"H4","Aim for 140 km/h at the foot of the loop. The mint box is 110 m past the exit."},
    {Location::ReturnTrip,"H5","Pass the amber turnaround line. Come back through the same loop in one car."},
    {Location::Balance,"W1","Brake just before the balance point. Keep the deck steady for 1.5 s."},
    {Location::Twin,"W2","Tip both rails past level and keep the car upright. Try coasting at 18 km/h."},
    {Location::Staircase,"W3","Keep the highest tire load low. Cross each bridge slowly enough to tip it."},
    {Location::Keys,"W4","Tip all twelve plates past level. Steer against the sway to stay on both rails."},
    {Location::Catch,"W5","Land on the second bridge. Keep each tire under 30 kN from takeoff to the line."},
    {Location::Custom,"B","Lay out eight sections, pick a surface for each side and drive the result."},
    {Location::NorthPass,"N1","Climb through the forest to the summit. Follow the dashed yellow line."},
    {Location::Summit,"N2","Descend the pass. Carry speed between bends and keep the brakes cool."},
    {Location::Timber,"T1","Follow gravel, mud and rock across the foothills. Try the first jump at 60 km/h."},
    {Location::TimberBack,"T2","Return from the wind farm. Brake early for the crests and hairpins."}
};
constexpr int stationCount=int(std::size(stations));
static_assert(stationCount==int(Location::Count));
constexpr int quarryFirst=int(Location::DryGrade),apronFirst=int(Location::Sweep),loopFirst=int(Location::AllFour),worksFirst=int(Location::Balance);
constexpr int buildFirst=int(Location::Custom),northFirst=int(Location::NorthPass),areas=7;
static_assert(stations[northFirst].loc==Location::NorthPass&&stationCount==northFirst+4);
static_assert(stations[buildFirst].loc==Location::Custom&&buildFirst==worksFirst+works::count);
static_assert(stations[worksFirst].loc==Location::Balance);
static_assert(stations[loopFirst].loc==Location::AllFour);
static_assert(stations[apronFirst].loc==Location::Sweep);
static_assert(stations[quarryFirst].loc==Location::DryGrade);
static_assert([]{
    bool seen[stationCount]{};
    for(auto& row:stations){
        if(seen[int(row.loc)])return false;
        seen[int(row.loc)]=true;
    }
    return true;
}());
struct Event {
    Mode mode;
    const char* subtitle;
    const char* task;
    const char* hint;
};
inline constexpr Event events[]={
    {Mode::Lap,"24 gates","Stay on course through all 24 gates.","Retry any section from your lap results."},
    {Mode::Sprint,"400 m","Launch when ready. Stay in the dry lane.","The timer starts as you press the accelerator."},
    {Mode::Precision,"± 2.5 m","Reach 80 km/h and stop on the 400 m line.","The nose of the car counts. Brake before the line."},
    {Mode::Return,"490 m","Clip the left curb, then stop in the pit box.","Hold a straight line to hit it. Correct the pull."},
    {Mode::Compare,"50 m each","Compare two cars in neutral from 60 km/h.","One has a bent tie rod. Try both before revealing."}
};
constexpr int eventCount=int(std::size(events));
struct Finish {
    RGB paint;
    const char* name;
};
inline constexpr Finish finishes[]={
    {0xb51b26,"Ultra red"},{0xe8eced,"Pearl white"},{0x244a91,"Deep blue"},
    {0x8c999d,"Silver"},{0x3c434b,"Stealth grey"},{0x15181b,"Black"}
};
constexpr int finishCount=int(std::size(finishes));
struct Settings {
    int paint=0,view=0,volume=66;
    bool mute=false,stabilize=true,mirror=true,vibrate=true,ghost=true,assisted=true;
    int goldGuide=2;
    pace::Mode mountainNotes=pace::Mode::Guide;
    double zoom=1;
    touch::Settings tactile{};
    int steamAxes=0;
    Video video{};
    audio::Mixer mixer{};
    int distance=100,movement=100;
};
struct Feedback {
    touch::Pickup pickup;
    touch::PedalTrial trial;
    touch::Display meters;
    touch::GripResult check{};
    std::string transport;
    double test=-1,previous=-1;
    int routes=0;
    bool steam=false,live=false,sensor=false;
    unsigned epoch=0;
    void clear(){
        pickup.clear();trial.clear();meters={};check={};previous=test=-1;live=false;epoch++;
    }
};
struct LabDisplay {
    static constexpr int bearingLayer=5;
    bool bearings()const{return layer==bearingLayer;}
    bool structural()const{return layer>=3&&!original;}
    Screen from=Screen::Home;
    int layer=0,camera=0,barrier=0,channel=0,strip=0,tool=0;
    Panel follow=Panel::Shell;
    double azimuth=0,elevation=0,zoom=1;
    bool original=false,hidden=false,own=false,help=false;
    GaugeTrace probe{};
    bool picking=false;
    V press{};
    bool sectionView=false;
    int footwell=-1,projection=0;
    bool pickups=false;
    struct Measure {
        int selected=-1;
        BodySurvey data;
        bool active()const{return selected>=0;}
        const SurveyRow& series()const{return data.readings[selected];}
        SheetView plane()const{return bodyGrid().spans[selected].view;}
        void page(SheetView view){selected=data.strongest(view);}
        void step(int direction);
        void close(){selected=-1;}
    } ruler;
    struct InstrumentMap {
        bool active=false,cumulative=false,pole=false;
        int selection=-1,matched=0,count=0;
        string title;
        Instruments curve{};
        // The wall instruments run from first touch. Their bin centres
        // differ from the 2 ms body snapshots by up to one millisecond.
        double sampleTime(double ms)const{return active?2.*std::floor(ms*.5)+1.:ms;}
        bool includes(int cell)const;
        void pick(const WallHistory& source,int id);
        void pick(const PoleHistory& source,int id);
    } map{};
    bool showTarget(const ImpactLab&)const;
    int cutAxis=2;
    double level=.60,scale=1;
    void cut(const ImpactLab&,int axis);
    void slide(double step);
    V pan{};
    std::vector<double> strikes;
    int impactIndex=0;
    void resetCamera(const ImpactClip&);
    void setFrame(Frame&,const ImpactLab&,double aspect)const;
};
struct Motion {
    int index=0;
    double yaw=0,orbit=2.65,incline=.23,headingOffset=0,pitchOffset=0;
    double zoom=1,inspectZoom=1;
    double azimuth=.767,elevation=.138,magnification=1;
    double lift=0,spread=0,doors=0;
    bool collapsed=false;
    int showcase=0;
    bool lights=true,manual=false,clean=false;
    void preset(int);
    double lookX=0,lookY=0;
    V shake{},acceleration{};
    bool cut=true,drag=false,rear=false;
    Camera camera(const Car&,const PoseSample&,Screen,const Settings&,double dt,double time,double aspect,bool idle);
    void reset(){cut=true;headingOffset=pitchOffset=0;rear=drag=false;}
};
struct LabJob;
class Pilot {
public:
    Game game;
    // The test displacement and spin stay on this assembly. Selecting
    // actual hardware also changes the car on the road.
    struct Linkage {
        std::shared_ptr<Game> preview=std::make_shared<Game>();
        int corner=2,travel=0;
        bool tire=false,triggers=false,steering=false,initialized=false;
        double rack=0.,yaw=-2.52,pitch=.275;
        bool spinning=false;
        double phase=0.;
        void seek(double t){travel=int(std::round(-100.+210.*sat(t)));}
    };
    std::unique_ptr<Linkage> testStand;
    std::unique_ptr<PowerBench> rollingRoad;
    bool benchRunning()const{return rollingRoad&&rollingRoad->running;}
    enum AssistSetting { MotorsRow=7,ClutchRow,StockRow,AssistRows };
    bool drivetrainRow()const{return screen==Screen::Settings&&page==1&&(cursor==MotorsRow||cursor==ClutchRow);}
    enum CarSetting { WeatherRow=8,TreadRow,TireRow,SuspensionRow,TrimRow,CarRows };
    bool waterRow()const{return screen==Screen::Settings&&page==0&&(cursor==WeatherRow||cursor==TreadRow);}
    bool tireRow()const{return screen==Screen::Settings&&page==0&&cursor==TireRow;}
    struct TireBench {
        enum Option { BothAxles,FrontPair,RearPair,Depth,Inflation,Temperature,Trial,Count };
        bool open=false;
        int selected=BothAxles,trial=0;
        void select(Pilot&,int row,int d);
        void key(Pilot&,Key);
        void draw(Pilot&)const;
        void inspection(Pilot&)const;
        void notes(Pilot&,double x,double y,double w)const;
    } workshop;
    bool kitRow()const{return screen==Screen::Settings&&page==0&&cursor>=SuspensionRow&&cursor<CarRows;}
    void standKey(Key);
    void standFrame(Frame&,double aspect);
    void drawStand();
    Screen screen=Screen::Home,origin=Screen::Home,inspectorFrom=Screen::Drive;
    Settings config{};
    Motion rig{};
    TracePlot plot{},comparisonPlot{};
    DriveShelf shelf{};
    Experiment experiment{};
    void libraryKey(Key key);
    void transfer(FileAction action,int slot=0);
    void updateTransfer();
    void finishTransfer();
    void stopWatching();
    void openDrives();
    bool canStore()const;
    bool canCompare()const;
    LabDisplay bench{};
    // Only the window thread owns the displayed clip and game recording.
    std::shared_ptr<LabJob> calculation;
    bool asynchronous=false;
    std::vector<Key> afterSolve;
    std::array<bool,int(Key::Count)> held{};
    Driver device{},raw{};
    touch::triton::History axes;
    std::deque<Driver> commands;
    Feedback feel{};
    std::unique_ptr<ControllerView> monitor;
    void toggleMonitor();
    audio::Pickup acoustics{};
    std::unique_ptr<audio::Audition> listen;
    audio::Mix audioSignal();
    bool soundPage()const{return screen==Screen::Settings&&page==5;}
    void observe(const State& state,Pose frame){
        // Crash lab frames can play over a suspended custom lane.
        const Car* car=&state==&game.shown().state?&game.shown():nullptr;
        if(gamepad&&!wheel&&config.vibrate)feel.pickup.sample(state,frame,car);
        if(!config.mute&&config.volume>0)acoustics.sample(state,frame,car?&car->spec.road.track:nullptr);
    }
    bool gamepad=false,wheel=false,usingPad=false,hasDrive=false,newStart=false;
    bool padGuide=true,carActions=false;
    double resumeProgress=0.;
    bool padHints()const{return gamepad&&!wheel&&padGuide;}
    bool flying=false,xray=false,hideHUD=false,requestShot=false,openFolder=false,openScreenshots=false,quit=false,quitPrompt=false,active=true;
    bool calibrating=false,changed=false,fullPreview=false;
    photo::CameraMode photo;
    RetryPicker picker;
    GoldView lesson;
    pg::gold::Line racingLine;
    bool showsLine()const{
        return screen==Screen::Drive&&config.goldGuide&&game.ghostOn&&!hideHUD&&
               game.chasing()&&racingLine.id()==game.attempt.selected&&!game.progress.result.ended;
    }
    HighlightView album;
    TireView tires;
    controls::Bindings bindings;
    const char* driveBinding(Key k,PadKey b)const{
        return padHints()?bindings.current.title(b):bindings.current.title(k);
    }
    bool picture()const{return screen==Screen::Settings&&page>=6;}
    double displayPeriod=1./60.;
    DisplayReading shownTimes{};
    static constexpr int tabs=8;
    double axisLo=0,axisHi=0,gasPeak=0,brakePeak=0;
    string controller;
    bool showDays=false;
    int dayRow=0;
    enum class Choice {Advance,Retry,Watch,Service,Free,Again,Calendar};
    Choice dayAction(int row)const;
    void dayMenu(bool on);
    void driveDay(bool fresh);
    void driveStart();
    circuit::Section lapSelection;
    int marker=100;
    bool releasePedals=false;
    void selectSection(int gate,int width);
    void leaveSection();
    int cursor=0,station=0,event=0,book=0,page=0,diagnostics=0,corner=0;
    int lastFull=0,lastQuarry=quarryFirst,lastApron=apronFirst,lastLoop=loopFirst,lastWorks=worksFirst,lastNorth=northFirst;
    int area()const{return station<quarryFirst?0:station<apronFirst?1:station<loopFirst?2:station<worksFirst?3:station<buildFirst?4:station==buildFirst?5:6;}
    int areaStart(int i)const{return std::array{lastFull,lastQuarry,lastApron,lastLoop,lastWorks,buildFirst,lastNorth}[i];}
    LaneEditor editor;
    SlideSchool school;
    Discover discover;
    MountainTour mountains;
    Navigator navigator;
    bool building()const{return screen==Screen::Stations&&station==buildFirst&&!navigator.planning;}
    bool onLane()const{return screen==Screen::Drive&&game.mode==Mode::Free&&
        game.car.spec.road.track.enabled&&!game.match.drive&&game.passage.after<5200;}
    int loopChoice=0;
    bool passBook=false;
    bool passMenu()const{return screen==Screen::Stations&&area()==6;}
    bool loopMenu()const{return screen==Screen::Stations&&area()==3;}
    bool worksMenu()const{return screen==Screen::Stations&&area()==4;}
    bool trailMenu()const{return passMenu()&&timber::contains(stations[station].loc);}
    bool packageMenu()const{return loopMenu()||worksMenu()||trailMenu();}
    bool showCrossing()const{return game.crossing.active()&&screen==Screen::Drive&&game.crossing.after()<11.;}
    bool fixedStart()const{return loopMenu()&&stations[station].loc==Location::FullStop;}
    bool showStunt()const{return game.stunt.active()&&screen==Screen::Drive&&game.stunt.after()<11.;}
    std::optional<Suspension> trialKit()const{
        if(!packageMenu()||loopChoice==3)return {};
        if(loopChoice==2)return Suspension{Package::Circuit,0};
        return Suspension{Package::Raised,int8_t(loopChoice==1?20:0)};
    }
    void chooseStation(int id);
    bool beforeApron=false;
    std::array<int,apron::count> approachAngles{};
    bool canAim()const{return screen==Screen::Stations&&area()==2&&apron::ballEvent(station-apronFirst);}
    int shotAngle()const{return canAim()?approachAngles[station-apronFirst]:0;}
    bool scores()const{return game.round.active()&&screen==Screen::Drive&&game.round.after()<10.;}
    double unitScale(double w,double h)const;
    std::optional<SpotView> spotView()const;
    bool parkingCamera()const;
    std::optional<Rect> parkingInset()const;
    uint32_t stationChanges=0;
    Weather stationWeather=Weather::Clear;
    bool oneDrive()const{return screen==Screen::Stations&&album.staged&&station!=buildFirst;}
    bool applyStation()const{return stationChanges||(!oneDrive()&&stationWeather!=game.setup.road.weather);}
    std::array<int,stationCount> offsetCM{};
    patch::Preview preview;
    bool tracksMenu()const{return screen==Screen::Pause&&game.canRepeatBed();}
    bool lineMenu()const{return screen==Screen::Stations&&approachLine::available(stations[station].loc);}
    int selectedCM()const{return lineMenu()?offsetCM[station]:0;}
    int speedStation=-1,customSpeed=0,insertMM=97;
    bool curbStation()const{return screen==Screen::Stations&&stations[station].loc==Location::Curb;}
    int entrySpeed()const{return flying&&station==speedStation?customSpeed:0;}
    void adjustEntry(int delta);
    struct TrialReturn {int row,station;bool flying;};
    std::optional<TrialReturn> trialReturn;
    int guidePage=0,exampleIndex=-1;
    double exampleTime=0.;
    std::shared_ptr<Game> example;
    bool examplePaused=false;
    struct GuideReturn {int row,station,book,event;bool flying;int package;std::array<int,apron::count> aim;};
    std::optional<GuideReturn> guideReturn;
    struct LogReturn {
        GuideReturn controls;
        int day,full,quarry,apron,loop,works,north;
        bool before;
    };
    std::optional<LogReturn> logReturn,discoverReturn;
    int logPage=0,logOriginRow=0;
    void openLog();
    void logKey(Key);
    void logSection(int page);
    void logBrief();
    void drawLog();
    void logButton(double x,double y);
    void openLesson();
    int compareMask=0;
    double time=0,since=0,driveTime=0,accumulator=0,dt=0,noticeLeft=0;
    double width=1600,height=900,pointerX=-100,pointerY=-100;
    double scrubX=0,scrubW=0;
    bool scrub=false;
    uint64_t ticks=0;
    int lastSteps=0;
    double maxStepMS=0,workMS=0;
    Stats stats{};
    Resolution resolution;
    std::pair<int,int> scenePixels{};
    std::vector<Hit> hits;
    PoseSample previous{};
    ui::PaintList overlay;
    std::unique_ptr<Bitmap> canvas;
    int lastMenu=-1;
    struct MenuFrame {
        Screen screen,origin;
        int cursor,station,book,event,day,entry,insert,aim,cm,package;
        uint32_t flags,changes;
        Weather weather;
        bool pad,days,rolling,records,oneDrive,changed;
        std::string notice;
        bool operator==(const MenuFrame&)const=default;
    };
    MenuFrame menuFrame{};
    bool savePin=false;
    std::optional<V> mapPin;
    void drawPin(V pin);
    uint64_t hudRevision=0,paintedMenus=0;
    Screen drawnScreen=Screen::Home;
    uint64_t draws=0;
    explicit Pilot(fs::path dir={});
    void enter(Screen to,int index=0);
    void back();
    void accept();
    void row(int i);
    void launch(Mode mode=Mode::Free,Location loc=Location::Loop,bool roll=false);
    void resetFrame();
    void key(Key control,bool down=true,bool repeat=false);
    void tap(Key k){key(k,true);key(k,false);}
    void mouse(double x,double y,int button=0);
    void drag(double x,double y,double dx,double dy);
    void orbit(double dx,double dy);
    void scroll(double delta);
    void release();
    void focus(bool);
    void tick(double elapsed,bool betweenDraws=false);
    Driver read(double age=0.);
    void step(Driver raw);
    Frame frame(double aspect);
    std::shared_ptr<FrameClock> measureScene(Frame& f,int w,int h){
        bool live=screen==Screen::Drive&&!game.timing.staged&&!game.practiceStart();
        bool replaying=screen==Screen::Replay&&game.playing;
        auto ticket=resolution.prepare(f.video,(live||replaying)&&!requestShot&&!f.still,w,h);
        scenePixels=f.video.sceneSize(f.original?w/2:w,h);
        if(f.original)scenePixels.first*=2;
        return ticket;
    }
    void present(Renderer&,int w,int h);
    void draw();
    void drawLab();
    void drawWall();
    void drawPole();
    void drawRuler();
    void drawFootwell();
    void drawSpanChart(double x,double y,double w,double h);
    void pickPanel(double x,double y);
    void measurePanel(int id);
    void measureFastener(int link);
    void drawMeasurement(double x,double y,double w);
    void drawPickups();
    void drawSection();
    void scaleSection(double delta);
    void pickSection(double x,double y);
    void labKey(Key);
    void beginLab();
    void cancelLab();
    void requestLab(Launch,const Car* drive,bool reset);
    void updateLab();
    static void mapSheet();
    void paint(int i);
    int rowCount()const;
    void change(int d);
    void setupPage(int tab);
    void updateSetting(int d);
    bool fixedCar()const{return game.onDay()||game.mode==Mode::Compare||bool(game.stage.car);}
    const char* setupLabel()const{return fixedCar()?"PERSONAL SETUP":"CURRENT SETUP";}
    void applySetup(const Setup& before);
    std::pair<string,string> setting(int i)const;
    void savePreferences()const;
    void loadPreferences();
    void seek(int k);
    void notify(string t,double duration=2.5);
    bool pressed(Key k)const{return held[int(k)];}
    bool paired()const{return screen==Screen::Replay&&experiment.watching()&&experiment.split;}
    bool orbiting()const{return paired()||(screen==Screen::Replay&&plot.open&&!hideHUD&&plot.inspect);}
    bool awaitingStart()const{
        return screen==Screen::Drive&&(game.timing.staged||game.match.staged||
            (game.mode==Mode::Trials&&!game.progress.running));
    }
    bool live()const{return screen==Screen::Drive||(screen==Screen::Replay&&game.playing);}
    bool playingImpact()const{
        return screen==Screen::Lab&&game.lab&&game.lab->playing&&!bench.help&&!calculation&&!scrub;
    }
    bool needsHeartbeat()const{
        if(screen==Screen::Drive)return true;
        if(!gamepad||wheel||!config.vibrate)return false;
        return (screen==Screen::Settings&&page==3)||(usingPad&&(live()||playingImpact()||benchRunning()));
    }
    bool atHome()const{return (screen==Screen::Discover&&discover.parent==Screen::Home)||screen==Screen::Home||screen==Screen::Studio||((screen==Screen::Settings||screen==Screen::Events||screen==Screen::Stations||screen==Screen::Library||screen==Screen::Log||screen==Screen::Highlights||screen==Screen::Help)&&(origin==Screen::Home||(origin==Screen::Discover&&discover.parent==Screen::Home)));}
    void hit(double x,double y,double w,double h,Click kind,int n=0){hits.push_back({{x,y,w,h},kind,n});}
};
constexpr int wrapI(int i,int n){return (i%n+n)%n;}
constexpr const char* viewName(int i){return std::array{"Chase","Cockpit","Hood","Orbit","Wheel"}[i];}
inline int stationIndex(Location l){for(int i=0;i<stationCount;i++)if(stations[i].loc==l)return i;return 0;}
}

