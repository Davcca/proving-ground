#pragma once
#include "renderer.hpp"
#include "clip.hpp"
#include <array>
#include <string>

namespace pg::art {
class Pilot;
enum class Key;
enum class Screen;
namespace photo {
enum class Tab { Camera, Lens, Print, Movie, Moments, Count };
enum class Target {
    Car, FrontLeft, FrontRight, RearLeft, RearRight, Hit,
    // Keep the remaining centre choices in the same order as Panel.
    LeftFront, RightFront, LeftRear, RightRear, Hood, Deck, Nose, Tail,
    LeftWing, RightWing, LeftLight, RightLight, LeftTail, RightTail, Count
};
static_assert(int(Target::Count)==int(Target::Hit)+panelCount);
inline constexpr double apertures[]={0.,1.2,1.8,2.8,4.,5.6,8.,11.,16.};
inline constexpr int speeds[]={0,500,250,125,60,30,15};
inline constexpr int edges[]={1920,2560,3840};
inline constexpr int passes[]={16,48,96,192};
inline constexpr std::array<std::pair<int,int>,5> ratios={{{16,9},{3,2},{1,1},{4,5},{9,16}}};
inline constexpr int subjects=int(Target::Count);
inline constexpr int rows[]={8,8,7,8,8};
static_assert(std::size(rows)==int(Tab::Count));
struct Setup {
    int subject=0,light=0,lens=50,iris=3,speed=0,track=1,ev=0,patch=-1;
    int ratio=0,resolution=2,quality=1,grid=1,bloom=1,vignette=1,chroma=10;
    double azimuth=35,elevation=9,distance=9.10,pan=0,height=0,roll=0,focus=0;
    bool level=true;
    double aspect()const{return double(ratios[ratio].first)/ratios[ratio].second;}
    double focalPlane()const{return clamp(distance*std::exp2(focus/30.),.08,500.);}
    double fov()const{return 2.*atan(18./(lens*max(1.,aspect())))/deg;}
    std::pair<int,int> size(int edge)const;
    Camera aim(const Car& source)const;
    V point(const Car& source)const;
    const char* subjectName()const;
};
struct Ray {
    double x,y,jx,jy;
    static Ray sample(int index);
    Camera lens(Camera c,double aspect,double focus,double radius,int w,int h)const;
};
struct TimeRange {
    double first,last;
    static TimeRange from(int tick,int length,int denominator);
    double at(int index,int total)const;
};
struct Moments {
    enum Event {Start,Jump,Lift,Landing,Load,Slide,Hit,Peak,Count};
    std::array<int,Count> at{};
    int flight=0;
    double load=0.,slide=0.,impact=0.;
    bool ready=false;
    void read(const Recording&,int original);
};
void develop(Car& model,const Car& a,const Car& b,const PoseSample& pose,double blend);
struct PrintJob {
    std::atomic<int> state=0;
    fs::path file;
    std::string message;
    void finish(){state.wait(0,std::memory_order_acquire);}
    static std::shared_ptr<PrintJob> save(Bitmap shot,fs::path folder);
};
// Private, frozen copy of the drive. The real game never seeks or advances
// while an exposure is being made or the photographer moves through time.
struct ClipReadings {
    double speed=0;
    std::array<double,4> load{},input{},grip{};
    std::array<bool,4> lost{},detached{};
    ClipReadings()=default;
    explicit ClipReadings(const Car&);
};
struct Film {
    struct Sound;
    ClipReadings data;
    std::shared_ptr<clip::Writer> writer;
    std::unique_ptr<clip::Packet> pending;
    int selected=0,frame=0;
    bool aborted=false;
    double elapsed=0;
    clip::Plan plan;
    Camera key;
    V reference;
    Setup setup;
    ~Film(){if(writer&&writer->state==clip::Writer::Open)writer->cancel();}
    bool preview()const{return !writer;}
};
struct CameraMode {
    std::shared_ptr<Game> stage,display;
    std::shared_ptr<Car> low;
    Moments moments{};
    std::shared_ptr<PrintJob> writing;
    Setup setup{};
    clip::Options options;
    std::shared_ptr<Film> film;
    bool clipPage()const{return tab==int(Tab::Movie);}
    clip::Plan span()const{return film?film->plan:options.plan(tick,length());}
    void record(Pilot&,bool preview);
    void moveToFrame(int index);
    void capture(Pilot&,Bitmap);
    void pump(Pilot&);
    void restore(Pilot&,const std::string& note);
    void stripDisplay(const ClipReadings&,Rect image)const;
    void finish();
    Screen source{};
    int tab=0,row=0,original=0,tick=0,prepared=0,step=0;
    int group=0;
    double entered=0,age=0,returnSince=0;
    bool printing=false,clean=false,drag=false,slide=false,strip=false,steady=false;
    int pairUpper=-1;
    V centre{};
    PoseSample before{};
    Camera anchor{};
    Rect image{},rail{};
    uint64_t revision=0;
    std::string status;
    double expires=0;
    fs::path saved;
    std::string label(int i)const;
    std::string value(int i)const;
    std::string tip()const;
    void message(std::string msg,double when);
    void open(Pilot&);
    void close(Pilot&);
    void reset(Pilot&);
    void invalidate();
    void cancel();
    void aim();
    void preset(int direction);
    void seek(int target);
    void page(int index);
    void moment(Pilot&);
    void dial(Pilot&,int direction);
    void key(Pilot&,Key);
    void analogue(double yaw,double tilt,double horizontal,double vertical,double zoom,double dt);
    void update(Pilot&);
    void press(Pilot&,double x,double y,int button);
    void motion(double x,double y,double dx,double dy);
    void scroll(double delta);
    void draw(Pilot&);
    void prepare(int t);
    void frame(Pilot&,Frame&);
    void complete(Pilot&,Renderer&,const Frame&);
    int samples()const;
    TimeRange range()const;
    void arrange(double w,double h);
    int length()const{return stage?stage->run.size():0;}
};
} // namespace photo
} // namespace pg::art
