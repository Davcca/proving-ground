#pragma once
#include "math.hpp"
#include "lane.hpp"
#include <vector>
#include <cstddef>
#include <string_view>
namespace pg {
namespace soil {struct Bed;}
enum class Surface : uint32_t { Dry, Wet, Concrete, Paint, Polish, Gravel, Grass, Cobbles, Ice, Snow, Mud, Water, Rock, Count };
struct Material {
    const char* name;
    double friction, resistance, wet, waterMM, rough, compliance, peakSlip;
};
inline constexpr Material surfaces[]={
    {"Dry asphalt", 1.055,.0085,0,0,.00032,0,.102},
    {"Wet asphalt", .743,.0105,.89,.65,.00031,0,.13},
    {"Concrete", .982,.0092,0,0,.00023,0,.113},
    {"Wet paint", .49,.010,.9,.42,.00012,0,.135},
    {"Polished", .32,.009,.4,.15,.00009,0,.116},
    {"Gravel", .59,.041,.04,0,.006,.18,.22},
    {"Grass", .46,.044,.18,0,.004,.12,.19},
    {"Cobbles", .79,.017,.05,0,.003,.008,.156},
    {"Ice", .115,.008,.51,.04,.00018,0,.057},
    {"Snow", .286,.04,.3,0,.002,.22,.21},
    {"Mud", .36,.061,.55,2,.006,.34,.26},
    {"Standing water", .66,.014,1,7,.00022,0,.14},
    {"Bedrock", .86,.019,.08,0,.0036,.012,.141}
};
constexpr const Material& material(Surface s){return surfaces[int(s)];}
struct Rect {
    double x,y,w,h; // southwest and span in metres
    constexpr bool contains(double a,double b)const{return a>=x && b>=y && a<x+w && b<y+h;}
    constexpr bool contains(V v)const{return contains(v.x,v.y);}
};
struct Patch {
    Rect area;
    Surface type;
    double shear=0;
    bool oval=false;
    bool contains(double x,double y)const{
        double v=y-area.y-area.h*.5;
        x-=shear*v;
        return area.contains(x,y)&&(!oval||sq((x-area.x)*2./area.w-1.)+sq(2.*v/area.h)<=1.);
    }
};
enum class Feature {Bump, Bar, Sinus, Grade, Bank, Launch, Ditch, Curb, Stone, Crown, Flight};
struct Profile {
    Feature type;
    double x,y,length,width,height; // x at start, y at center
    double edge=0, spacing=0, diagonal=0;
    double sample(double X,double Y)const;
    double upperBound(double X,double Y,double span)const;
    double radius()const;
};
// Shared by course layout, contact generation, the Metal client and course tests.
enum class Sign:int {Straight,Pad,Ride,Grade,Surface,Yard,PG,Lap,Grip,Garage,Return,Finish,Service,Start,
    Brand,Model,Plate,RearName,Sidewall,WheelName,Fifty,Hundred,TwoHundred,ThreeHundred,Stop,Left,Right,
    Chicane,TenPct,ThirtyPct,Rough,Ice,Hazard,Slow,Test,Curve,Water,Sprint,Brake,Approach,Measure,Runoff,
    Curb,Roll,Bump,Jump,Polish,Caution,Fives,Twenty,Split,Box,PitWall,Power,SideSensor,NoEntry,Control,TestLogo,Infield,TrackMap,Limit,Logo,Speed,
    Quarry,DryGrade,WetGrade,ShaleGrade,SnowGrade,IceGrade,SplitGrade,Ruts,Garden,Articulation,Rollers,Basin,Ford,ShortCourse,
    Elk,Weave,Flight,Gap,Switchback,Dock,Width,Loading,Loose,Descent,Climb,Landing,Rock,Turnback,Sweep,Chain,Kick,Curl,Colors,Bowl,HighLoop,NorthPass,Hairpin,Timber,TimberLeft,TimberRight,Count};
enum class Solid {Wall, Foam, Post, Rail, Building, Fence, Sign, EdgeLeft, EdgeRight,
                  Lamp, Trunk, Girder, Block, Bollard, Cab, Drum, Tower, Container, Bundle};
enum class Furnishing {Board, Gate, Lighting, Advertising};
struct Installation {
    Furnishing type;
    V p;
    double yaw,width,height,lift;
    Sign legend;
    int first,count;
};
struct Turbine {
    V base;
    double height,phase;
    int object;
    double plinth=0.;
    double radius()const{return height*.027;}
    V top()const{return base+Z*height;}
};
struct Tree {
    V p;
    double height,radius;
    uint32_t seed;
    int variety,object;
};
enum class MarkerType {Cone,Reflector,Flag,Barrel,Pin,Ball,Delineator};
struct LooseMarker {
    MarkerType type;
    V foot;
    double yaw,scale;
    // Signed side for the fabric flag. Scales are positive on both sides.
    int flag=1;
    bool ball()const{return type==MarkerType::Ball;}
    bool drum()const{return type==MarkerType::Barrel||type==MarkerType::Pin;}
    bool movableTest()const{return drum()||ball();}
    double height()const{
        constexpr double h[]={.578,.78,3.21,1.12,1.54,1.66,1.18};
        return h[int(type)]*scale;
    }
    double mass()const{
        constexpr double kg[]={2.45,1.75,6.1,10.8,5.6,21.5,1.86};
        return kg[int(type)]*scale;
    }
    double balance()const{
        constexpr double fraction[]={.225,.434,.324,.481,.492,.5,.456};
        return height()*fraction[int(type)];
    }
    double radius()const{
        constexpr double r[]={.165,.069,.135,.327,.154,.83,.07};
        return r[int(type)]*scale;
    }
};
struct Object {
    V center,half;
    double yaw;
    Solid kind;
    int id;
    int bundle=-1;
    double pitch=0.;
    // Signed bay index plus one. Only the bank on the sourcing
    // shoulder exists for a given layout. Ordinary objects have zero.
    int rack=0;
    bool deployed(const builder::Track& track)const{
        return !rack||(track.enabled&&track.bays[abs(rack)-1].air()*rack>0);
    }
    M rotation()const{return pitch==0.?rz(yaw):rz(yaw)*ry(pitch);}
    bool round()const{return kind==Solid::Post||kind==Solid::Trunk||kind==Solid::Lamp||kind==Solid::Bollard||kind==Solid::Drum||kind==Solid::Tower||kind==Solid::Bundle;}
    int edge()const{return int(kind==Solid::EdgeLeft)-int(kind==Solid::EdgeRight);}
};
struct Gate { V p,along; double s; };
struct Marker { V p; double yaw; const char *label; double flying; };
struct RoutePoint {V p,tangent; double distance;};
enum class Location:uint32_t {Loop, Straight, Wet, Split, Pad, Bump, Ride, Hill, Surfaces, Curb, Wall, Pole, Ramp, Pits, Ice, Bank, Offset, Target, Ditch, Hump, Pothole, Cobbles, Cross, EdgeRight, EdgeLeft,
    Elk, Weave, Flight, Gap, Esses, Dock, Width, Loading,
    DryGrade, WetGrade, ShaleGrade, SnowGrade, IceGrade, SplitGrade, Descent, Ruts, Garden, Articulation, Rollers, Basin, ShortCourse, Ford, Sweep, Chain, Kick, Curl, Colors, Bowl,
    AllFour, Weightless, Crown, FullStop, ReturnTrip,
    Balance, Twin, Staircase, Keys, Catch, Custom, NorthPass, Summit, Timber, TimberBack, Count};
namespace timber {
constexpr V west{1375.,1246.},east{1220.,1540.};
constexpr bool contains(Location l){return l==Location::Timber||l==Location::TimberBack;}
}
namespace alpine {
constexpr double gate=1440., apron=1140., summitX=1450., summitY=3360.;
constexpr V lower{gate,1174},upper{summitX,summitY};
constexpr bool contains(Location l){return l==Location::NorthPass||l==Location::Summit||timber::contains(l);}
}
inline constexpr double loopYaw=.08975817418995052; // atan(.09)
inline constexpr Marker starts[]={
    {{1100,1010},pi,"Circuit",22},{{120,1060},0,"Dry straight",27.78},{{120,1090},0,"Wet straight",27.78},
    {{120,1120},0,"Split grip",27.78},{{300,600},0,"Handling pad",15.66},
    {{565,610},0,"One-wheel bump",10},{{565,790},0,"Washboard",12},{{1325,650},0,"10% grade",16},
    {{130,330},0,"Surface changes",18},{{1060,390},0,"Left curb",13},{{1100,310},0,"Full wall",13.89},
    {{1100,230},0,"Pole",13.89},{{1100,150},0,"Jump",20},{{1550,390},0,"Pit lane",8},
    {{245,270},0,"Ice & snow",14},{{1325,860},0,"Crossfall",12},{{1100,270},0,"Offset wall",13.89},
    {{1100,190},0,"Crush barrier",13.89},{{1100,110},0,"Rollover",17},{{565,670},0,"Paired hump",12},
    {{565,730},0,"Pothole",12},{{239,210},0,"Cobbles & mud",12},{{1650,210},0,"Crossing",16},
    {{1250,230},0,"Right overlap",17.89},{{1250,270},0,"Left overlap",17.89},
    {{135,465},0,"Double lane change",17},{{138,492},0,"Cone slalom",13},
    {{627,883},0,"Tabletop jump",22},{{627,923},0,"Long jump",106./3.6},
    {{920,904},0,"Gravel esses",15},{{1585,170},0,"Container slalom",10},
    {{1585,265},0,"Narrowing gates",13},{{1816,302},pi,"Loading bay",5},
    {{751,310},0,"Asphalt climb",16},{{751,298},0,"Wet climb",16},
    {{751,286},0,"Gravel climb",16},{{751,274},0,"Snow climb",16},
    {{751,262},0,"Ice climb",16},{{751,250},0,"Split climb",16},
    {{861,262},0,"Ice descent",4},{{751,211},0,"Mud ruts",6},
    {{751,196},0,"Rock garden",4},{{751,181},0,"Cross-axle crawl",3.3},
    {{751,166},0,"Compression lane",10},{{788,124},0,"Frozen circle",8},
    {{848,111},0,"Short rally",11},{{966,80},pi,"Water crossing",7},
    {{193,151},0,"Clean sweep",12.5},{{194,129},0,"Chain reaction",5.},
    {{352,151},0,"Spot kick",58./3.6},{{352,129},0,"Curling",28./3.6},
    {{517,151},0,"Pick a side",10.},{{517,129},0,"Bowling",60./3.6},
    {{1444,457.26},loopYaw,"All four",136./3.6},{{1444,457.26},loopYaw,"Weightless",134./3.6},
    {{1444,457.26},loopYaw,"Crown speed",146./3.6},{{1314,445.56},loopYaw,"Zero to zero",0.},
    {{1444,457.26},loopYaw,"Return ticket",136./3.6},
    {{1004,130},pi*.5,"Dead center",20./3.6},{{1020,130},pi*.5,"Split decision",22./3.6},
    {{1036,130},pi*.5,"Three in a row",16./3.6},{{1052,130},pi*.5,"Piano keys",21./3.6},
    {{1068,121},pi*.5,"Mind the gap",78./3.6},
    {builder::startPoint,0,"Custom lane",60./3.6},
    {alpine::lower,pi*.5,"Forest ascent",50./3.6},{alpine::upper,pi,"Summit descent",50./3.6},
    {timber::west,pi,"Timber Run",45./3.6},{timber::east,pi,"Timber return",45./3.6}
};
static_assert(std::size(starts)==int(Location::Count));
constexpr const Marker& start(Location l){return starts[int(l)];}
// Free-drive lanes with a clear, flat approach. Positive is a shift
// to the driver's left. No velocity, steering or target is adjusted.
namespace approachLine {
constexpr int limit=100,step=5;
// The first opening at the docks spans 9 metres. Each post stands
// another 61 cm outboard of the doorway.
constexpr int dockPost=511;
constexpr int span(Location l){return l==Location::Dock?dockPost:limit;}
constexpr int increment(Location l){return l==Location::Dock?dockPost:step;}
constexpr bool available(Location l){
    using enum Location;
    switch(l){
    case Dock:case Custom:case Straight:case Wet:case Split:case SplitGrade:
    case Bump:case Pothole:case Garden:case Articulation:case Ruts:case Rollers:
    case Pole:case Target:case Offset:case EdgeLeft:case EdgeRight:case Ditch:return true;
    default:return false;
    }
}
constexpr int normalize(Location loc,int cm){
    const auto range=span(loc),unit=increment(loc);
    return available(loc)?clamp(cm,-range,range)/unit*unit:0;
}
inline Marker approach(Location loc,int cm){
    auto m=start(loc);
    if(auto offset=normalize(loc,cm))m.p+=left(heading(m.yaw))*(offset*.01);
    return m;
}
} // namespace approachLine
// Keep the numeric layouts of earlier replay files. Trackside has the
// Quarry and loose cones, but no drums or balls on the concrete apron.
// The high half of the 32-bit layout word was zero in every old
// recording. Keep that representation for unmodified courses.
enum class Weather:uint8_t { Clear, Rain, Downpour, Snow, Frost, Count };
enum class Fixture:uint8_t {Trackside, Level, Incline, LeftBump, BothBump, LowLeft, LowRight, LeftStrike, RightStrike, TracksideFree, Original, OriginalKerbFree, TracksideCurb, Apron, ApronFree, ApronCurb,
    FencedFixed, FencedFixedFree, FencedFixedCurb, FencedSite, FencedFree, FencedCurb,
    RidgeFixed, RidgeFixedFree, RidgeFixedCurb, RidgeSite, RidgeFree, RidgeCurb,
    PostFixed, PostFixedFree, PostFixedCurb, PostSite, PostFree, PostCurb,
    FixedSite, FixedFree, FixedCurb, Site, KerbFree, AdjustableCurb};
// The recording identifies a survey and its equipment, in groups of six.
// 16–21 have an unbroken fence, 22–27 have the original North Pass with
// flat-bottomed turbine columns. A replay variant stays on its own survey.
static_assert(int(Fixture::FencedFixed)==16&&int(Fixture::FencedCurb)==21);
static_assert(int(Fixture::RidgeFixed)==22&&int(Fixture::RidgeCurb)==27);
// 28–33 include the recessed bases but precede the gravel branch.
static_assert(int(Fixture::PostFixed)==28&&int(Fixture::PostCurb)==33);
static_assert(int(Fixture::FixedSite)==34&&int(Fixture::AdjustableCurb)==39);
constexpr bool beforeTrail(Fixture f){return f>=Fixture::PostFixed&&f<=Fixture::PostCurb;}
constexpr bool hasTrail(Fixture f){return f>=Fixture::FixedSite;}
constexpr bool fenced(Fixture f){return f>=Fixture::FencedFixed&&f<=Fixture::FencedCurb;}
constexpr bool firstPass(Fixture f){return f>=Fixture::RidgeFixed&&f<=Fixture::RidgeCurb;}
constexpr bool passOpen(Fixture f){return f>=Fixture::RidgeFixed;}
constexpr int surveyShift(Fixture f){
    return fenced(f)?int(Fixture::FixedSite)-int(Fixture::FencedFixed):
           firstPass(f)?int(Fixture::FixedSite)-int(Fixture::RidgeFixed):
           beforeTrail(f)?int(Fixture::FixedSite)-int(Fixture::PostFixed):0;
}
constexpr Fixture equipmentFor(Fixture f){return Fixture(int(f)+surveyShift(f));}
constexpr Fixture sameSurvey(Fixture source,Fixture result){
    return result>=Fixture::FixedSite?Fixture(int(result)-surveyShift(source)):result;
}
struct Road {
    Fixture layout=Fixture::Site;
    // The high byte of the former fixture word was zero. Old drives
    // retain the original one-shot impulse for every loose object.
    uint8_t contactLaw=1;
    // One means nominal mass. The other nonzero values are percentages
    // selected in a comparison. Never change the roadside furniture.
    bool validObjects()const{
        return contactLaw<=1||(contactLaw>=50&&contactLaw<=200&&contactLaw!=100&&contactLaw%5==0);
    }
    int objectWeight()const{return contactLaw<=1?100:int(contactLaw);}
    double massFactor(const LooseMarker& m)const{
        return m.movableTest()&&contactLaw>1?contactLaw*.01:1.;
    }
    Weather weather=Weather::Clear;
    // The upper byte of the former weather word was always zero. Keep
    // older setups identical and reserve a nonzero value for a replay
    // experiment with the metering on the movable decks.
    uint8_t metering=0;
    int deckDamping()const{return metering?int(metering):100;}
    bool validDamping()const{
        return !metering||(metering>=25&&metering<=225&&metering!=100&&metering%5==0);
    }
    Surface constant=Surface::Dry;
    double grade=0, curbHeight=.097,curbAngle=.152,curbX=30;
    V wind{};
    double air=20,pavement=20;
    builder::Track track{};
    bool operator==(const Road&) const=default;
};
static_assert(offsetof(Road,contactLaw)==1&&offsetof(Road,weather)==2);
// The configurable insert replaces only the 97 mm lip on the left
// curb approach. The steeper 150 mm return lane is independent.
inline constexpr double curbStock=.097,curbMax=.18;
inline int curbStep(int mm,int direction){
    if(mm==97)return direction>0?100:95;
    if((mm==95&&direction>0)||(mm==100&&direction<0))return 97;
    return clamp(mm+5*direction,0,180);
}
inline bool yielding(const Road& r){
    auto f=equipmentFor(r.layout);
    return f>=Fixture::Site&&f<=Fixture::AdjustableCurb;
}
inline bool fixedStacks(const Road& r){
    auto f=equipmentFor(r.layout);
    return f>=Fixture::FixedSite&&f<=Fixture::FixedCurb;
}
inline bool adjustable(const Road& r){
    auto f=equipmentFor(r.layout);
    return f==Fixture::FixedCurb||f==Fixture::AdjustableCurb||f==Fixture::ApronCurb||f==Fixture::TracksideCurb;
}
inline bool apronOnly(const Road& r){return r.layout==Fixture::Apron||r.layout==Fixture::ApronFree||r.layout==Fixture::ApronCurb;}
inline bool archOpen(const Road& r){return yielding(r)||fixedStacks(r);}
inline bool apronOpen(const Road& r){return archOpen(r)||apronOnly(r);}
inline bool trackside(const Road& r){
    return r.layout==Fixture::Trackside||r.layout==Fixture::TracksideFree||r.layout==Fixture::TracksideCurb;
}
inline bool curbFree(const Road& r){
    auto f=equipmentFor(r.layout);
    return f==Fixture::KerbFree||f==Fixture::FixedFree||f==Fixture::ApronFree||f==Fixture::TracksideFree||f==Fixture::OriginalKerbFree;
}
inline double leftCurb(const Road& r){
    if(adjustable(r))return clamp(r.curbHeight,0.,curbMax);
    return curbFree(r)?0.:curbStock;
}
struct Ground {
    double height;
    Surface type;
};
struct Site {
    // Narrow, steep features need a geometric closest point. The height
    // derivative at the vertical projection need not be the contact normal.
    struct Relief {
        static constexpr int grid=8;
        static constexpr double cell=.25,step=cell/grid;
        struct Tile {
            float low=1e6f,high=-1e6f,ceiling=-1e6f,bottom=1e6f;
            double stretch=1.;
            bool extruded=false;
        };
        double x,y;
        int nx,ny,stride;
        std::vector<float> z;
        std::vector<Tile> tiles;
        Relief(const Site&,const Profile&,const Road* variant=nullptr);
        bool contains(V p)const{return p.x>=x+.25&&p.y>=y+.25&&p.x<=x+nx*cell-.25&&p.y<=y+ny*cell-.25;}
        double distance(V p,double margin,V& normal,const soil::Bed* bed=nullptr)const;
    private:
        template<bool Deformed> double distanceTo(V p,double margin,V& normal,const soil::Bed* bed)const;
    };
    std::vector<Relief> relief;
    std::vector<Profile> features;
    std::vector<Patch> patches;
    std::vector<Object> objects;
    std::vector<RoutePoint> route;
    std::vector<Gate> gates;
    std::vector<Installation> structures;
    std::vector<int> equipment,bundles;
    std::vector<LooseMarker> markers,posts;
    std::vector<Tree> trees;
    std::vector<Turbine> turbines;
    size_t originalObjects=0,apronFirst=0,archFirst=0,passFirst=0,trailFirst=0;
    double length=0;
    explicit Site(bool original=false,bool apronOnly=false,bool pass=true,bool footings=true,bool trail=true);
    int place(Solid kind,V center,V size,double yaw=0.);
    void board(V p,V facing,Sign legend,double width,double height,double lift=1.2);
    void cone(V p,double size=1.);
    const std::vector<int>& localMarkers(V p)const;
    const std::vector<int>& localPosts(V p)const{return cell(p.x,p.y).posts;}
    bool obstacle(V p,const builder::Track& track={})const;
    RoutePoint at(double s)const;
    RoutePoint nearest(V p)const;
    double height(double x,double y)const;
    Surface surface(double x,double y)const;
    const std::vector<int>& nearby(double x,double y)const;
    const std::vector<int>& localFeatures(double x,double y)const;
    // Include the belt of woodland beyond the perimeter fence.
    static constexpr int margin=32,cols=101+2*margin,rows=61+2*margin+110;
private:
    bool extended=false,mountains=false,trail=false;
    void buildCourses();
    void equipCourses();
    void furnish();
    void forest(bool pass);
    void anchorColumns();
    void indexObjects();
    struct Cell {std::vector<int> profile,solid,patch,segment,marker,posts;};
    std::vector<Cell> grid;
    const Cell &cell(double x,double y)const;
};
const Site& site();
const Site& originalSite();
const Site& apronSite();
const Site& fencedSite();
const Site& ridgeSite();
const Site& postSite();
inline bool original(const Road& r){return r.layout==Fixture::Original||r.layout==Fixture::OriginalKerbFree;}
inline const Site& terrainFor(const Road& r){
    if(r.layout>=Fixture::FixedSite)return site();
    if(beforeTrail(r.layout))return postSite();
    if(firstPass(r.layout))return ridgeSite();
    if(fenced(r.layout))return fencedSite();
    return original(r)?originalSite():(trackside(r)||apronOnly(r))?apronSite():site();
}
inline bool testSite(const Road& r){
    auto f=equipmentFor(r.layout);
    return f==Fixture::Site||f==Fixture::FixedSite||f==Fixture::Apron||f==Fixture::Trackside||f==Fixture::Original||adjustable(r);
}
double outerElevation(double x,double y,bool forest=true);
inline bool beyond(V p){return p.x<0||p.y<0||p.x>2000.||p.y>1200.;}
double elevation(const Road&,V);
Surface baseSurfaceAt(const Road&,V);
Surface surfaceAt(const Road&,V);
V roadNormal(const Road&,V,double base=.06);
double curbProfile(const Road&,V);
inline bool onSite(const Road& road){return testSite(road)||curbFree(road);}
}
