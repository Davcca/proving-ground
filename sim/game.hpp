#pragma once
#include "replay.hpp"
#include "field.hpp"
#include "circuit.hpp"
#include "series.hpp"
#include "days.hpp"
#include "apron.hpp"
#include "loop.hpp"
#include "tour.hpp"
#include "works.hpp"
#include "lane_run.hpp"
#include "comparison.hpp"
#include "lab.hpp"
#include <memory>
#include <optional>
namespace pg {
enum class Mode : int {Free, Lap, Sprint, Precision, Return, Compare, Trials, Count};
constexpr const char* modeName(Mode m){
    return std::array{"Free drive","Timed circuit","Standing 400 m","Precision stop","Limp home","Blind comparison","Driver trials"}[int(m)];
}
struct Driver {
    double steer=0,power=0,brake=0,park=0;
    bool analog=false,wheel=false,keysSteer=false;
};
struct Response {
    double steer=0,gas=0,brake=0;
    double deadzone=0,sensitivity=1,triggerFloor=0,triggerMax=1,brakeMax=1,axisMin=-1,axisMax=1,axisCenter=0;
    bool speedSteer=false;
    Controls shape(Driver raw,int gear,uint32_t flags,double speed,double dt=spec::tick);
    void clear(){steer=gas=brake=0;}
};
struct Result {
    bool ended=false,valid=true,newBest=false;
    double seconds=0,value=0;
    std::string message;
};
struct Progress {
    int gate=1,ticks=0,off=0,resetCount=0;
    double course=0,peak=0,distance=0,t30=0,t60=0,t100=0;
    bool running=false,struck=false,entered=false;
    V last{};
    double stopped=0;
    Result result{};
    FieldStats field{};
};
// Park the complete original lap while the player repeats sections.
// One copy per visit. Never chain a drill from a previous drill.
struct CircuitVisit {
    Car finish;
    Recording run;
    Progress progress;
    Ghost lap,best,previous;
    circuit::Clock timing;
    int gear=1;
};
void measureDrive(Progress&,const Car&);
// Auxiliary free-drive data for a quick retry. The physics checkpoint
// itself lives in Recording and is never duplicated for these entries.
struct HistoryMark {
    int index=0;
    Progress progress{};
    builder::Pass passage;
    bool coast=false;
};
struct RestartPoint {
    Car car;
    Recording prefix;
    HistoryMark mark;
    uint64_t parent=0;
    int from=0,total=0;
};
struct RetrySource {
    std::shared_ptr<const Recording> drive;
    std::deque<HistoryMark> marks;
    uint64_t parent=0;
    std::shared_ptr<RestartPoint> solve(int index,const std::atomic<int>* wanted=nullptr)const;
};
struct RetryVisit {
    Car end;
    std::shared_ptr<Recording> original;
    std::shared_ptr<const RestartPoint> point;
    std::deque<HistoryMark> marks;
    Progress progress;
    builder::Pass passage;
    apron::Round round;
    loop::Run stunt;
    works::Run crossing;
    alpine::Trip summit,gravel;
    Response filter;
    int gear=1;
    bool coast=false;
};
class Game {
public:
    fs::path data;
    Car car;
    Setup setup;
    Mode mode=Mode::Free;
    Location loc=Location::Loop;
    bool flying=false,coastingStart=false;
    int entryKmh=0; // Zero uses the original station start.
    int gear=1;
    uint32_t flags=Controls::Raw;
    Progress progress{};
    apron::Book arcade;
    apron::Round round;
    int launchAngle=0,launchCM=0;
    loop::Book loops;
    loop::Run stunt;
    works::Book machinery;
    works::Run crossing;
    alpine::Log mountains,forest;
    alpine::Race tarmac,dirt;
    rally::Standings tour;
    rally::Attempt stage;
    alpine::Trip summit,gravel;
    builder::Pass passage;
    std::optional<Suspension> loopKit;
    // A one-shot workshop fault. Fresh vehicle resets rearm the same
    // test, new launches clear it. A saved drive carries the fired input.
    int tireFault=0;
    static constexpr int faultAt=750;
    Weather runWeather=Weather::Count; // Override for this start and its retries only.
    series::Journal journal;
    series::Attempt attempt;
    days::Book calendar{};
    days::Day day{};
    bool onDay()const{return mode==Mode::Trials&&day.id>=0;}
    bool stageImpact(const Car& source)const{
        auto& f=source.state.shell.impactFrame;
        return f.hit()&&(!onDay()||f.episodes>day.start->state.shell.impactFrame.episodes);
    }
    bool beginDay(int id,bool resume=true);
    bool nextStage(bool service=false);
    Response response{};
    Ghost ghost,best,lap,guide;
    bool chasing()const{return mode==Mode::Trials&&!onDay()&&!guide.empty();}
    Recording run;
    circuit::Clock timing;
    std::unique_ptr<CircuitVisit> drill;
    std::vector<circuit::Target> sections;
    bool startsAt(circuit::Section span)const;
    bool practice(circuit::Section span);
    bool returnToLap();
    // A personal reference is only for free driving. It is separate
    // from race records, medal progress and the blind comparison.
    struct PersonalGhost {
        std::shared_ptr<const Recording> drive;
        int offset=0;
        bool staged=false;
    } match;
    std::deque<HistoryMark> marks;
    std::unique_ptr<RetryVisit> retry;
    bool canRetry()const;
    RetrySource choices()const;
    bool setRetry(std::shared_ptr<RestartPoint>);
    bool originalDrive();
    void keepDrive();
    bool practiceStart()const{return (retry||stage.practice>=0)&&match.staged;}
    void retryStart();
    void checkpoint();
    int savedTick(int tick)const{return match.offset+run.offset()+tick;}
    int savedTick()const{return savedTick(reviewing?playHead:run.size());}
    void race(std::shared_ptr<const Recording> drive,Location station);
    library::Label label()const;
    void restore(const library::Slot& entry);
    bool loadSlot(const fs::path& path,library::Progress* progress=nullptr);
    Car replay;
    int playHead=0;
    bool reviewing=false,playing=false,ghostOn=true;
    int comparison=0;
    std::unique_ptr<Comparison> study;
    std::unique_ptr<ImpactLab> lab;
    int guess=-1;
    std::array<double,2> driverOffsets{};
    bool studying()const{return study&&study->active;}
    int bentCar()const{return order?comparison:comparison^1;}
    bool reveal=false;
    double playback=1;
    std::string notice;
    double noticeTime=0;
    explicit Game(fs::path dir={});
    void inheritRecords(Game& owner);
    void restart(Mode mode,Location where,bool roll=false,int customSpeed=0,int insertMM=97,int quarterDegrees=0,std::optional<Suspension> kit={},int offsetCM=0,builder::Track track={},Weather temporarySky=Weather::Count);
    void startTrial(int id);
    void reset();
    bool canRepeatBed()const;
    bool repeatBed(std::optional<int> nextCM={});
    void tow();
    void repair();
    void changeGear(int g);
    void tick(Driver raw);
    void advance(Controls input);
    void updateProgress();
    void replayTick();
    void review(bool toggle);
    void seek(int k);
    void resumeFromHere();
    bool save();
    bool load();
    bool exportData();
    void say(std::string text,double duration=2.7);
    bool blind()const{return mode==Mode::Compare&&!reveal;}
    const Car& shown()const{return lab?lab->view:studying()?study->view:reviewing?replay:car;}
    struct Opponent {
        const alpine::Line& line;
        double here=0.,seconds=0.;
        bool official=false;
        std::optional<alpine::Picture> view()const{
            if(seconds>line.duration)return {};
            return line.at(seconds);
        }
    };
    void startStage(std::shared_ptr<const rally::Pace>,int sector=-1);
    std::optional<Opponent> opponent()const;
    std::optional<alpine::Picture> mountainGhost()const;
    std::optional<PoseSample> reference()const;
    void revealComparison();
    void swapTrial();
    bool hasSave()const;
    fs::path saveFile()const{return data/("last-"+std::to_string(spec::version)+".pgr");}
    V nextTarget()const;
    const Trial& test()const;
private:
    bool order=false;
    std::unique_ptr<Trial> experiment;
    void finish(bool valid,std::string label,double value=0);
    void freshRun(bool practice=false);
    void updateTrial();
    void stageDay();
    void resumeSite();
    fs::path ghostFile()const;
};
Driver follow(const Car&,double target=29);
}
