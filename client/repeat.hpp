#pragma once
#include "variation.hpp"
#include "lane_objects.hpp"
#include "plots.hpp"
#include "game.hpp"
#include <future>
#include <memory>

namespace pg::art {
class Pilot;
enum class Key;
enum class Screen;
struct ExperimentJob {
    variation::Source source;
    variation::Request request;
    std::shared_ptr<const Recording> inputs;
    int example=-1,tireTest=-1;
    int firstKnock()const{
        if(request.factor!=variation::LaneShape)return 0;
        if(request.value==variation::noBalls)return result.a.firstPin;
        if(!changeShot())return 0;
        int hit=0;
        for(int t:{result.a.firstPin,result.b.firstPin,result.a.firstDrum,result.b.firstDrum})
            if(t&&(!hit||t<hit))hit=t;
        return hit;
    }
    bool drumFirst()const{
        int hit=firstKnock();
        return hit&&changeShot()&&(hit==result.a.firstDrum||hit==result.b.firstDrum);
    }
    bool changeShot()const{
        if(request.factor!=variation::LaneShape||!variation::changeFans(request.value))return false;
        return builder::Goals(source.spec.road.track).balls!=0;
    }
    std::optional<Setup> stopTest,launchTest;
    std::unique_ptr<Game> experiment;
    std::shared_ptr<Game> original;
    variation::StudyResult result;
    library::Progress progress;
    std::atomic<bool> done=false;
    std::promise<void> ended;
    std::shared_future<void> finished=ended.get_future().share();
    variation::Status status=variation::Status::Invalid;
    void perform();
};
struct Experiment {
    variation::Source source;
    variation::Request request;
    static constexpr int tabs=17;
    bool comparingTires()const{
        auto f=request.factor;
        return f==variation::ABS||f==variation::Puncture||f==variation::Fitment||f==variation::Pressure||f==variation::TreadDepth;
    }
    bool comparingAxles()const{return request.factor==variation::DriveUnits||request.factor==variation::LimitedSlip;}
    bool objects()const{return source.spec.road.track.objects!=0;}
    int platePage()const{return 7+int(source.decks)+int(source.soft)+int(objects());}
    int beltPage()const{return platePage()+int(source.plates());}
    int windPage()const{return beltPage()+int(source.belts());}
    bool fans()const{return source.spec.road.track.windy();}
    int pages()const{return windPage()+int(fans())+int(source.stacks)+int(source.target>=0)+int(comparingAxles()||comparingTires());}
    int kind(int i)const{
        if(i<7)return i;
        if(comparingAxles()&&i==pages()-1)return 12;
        if(comparingTires()&&i==pages()-1)return 13;
        if(source.decks&&i==7)return 7;
        if(source.soft&&i==7+int(source.decks))return 8;
        if(objects()&&i==7+int(source.decks)+int(source.soft))return 9;
        if(source.plates()&&i==platePage())return 14;
        if(source.belts()&&i==beltPage())return 15;
        if(fans()&&i==windPage())return 16;
        if(source.stacks&&i==windPage()+int(fans()))return 10;
        return 11;
    }
    int tab=0;
    bool keepHUD=false,split=false;
    int guideIndex=-1,weatherRow=-1,driveRow=-1;
    Screen returnTo{};
    Location location{};
    std::shared_ptr<const Recording> sample;
    bool pendingLesson()const{return (guideIndex>=0||weatherRow>=0||driveRow>=0)&&!sample;}
    std::string error;
    std::shared_ptr<ExperimentJob> job;
    // The source is only parked while watching the variant. This is
    // independent of a saved drive that is itself being watched.
    std::unique_ptr<Game> parked;
    TracePlot sourcePlot{},commands{};
    // Pair playback uses the same fixed input tick for both full states.
    void sync(int tick);
    void cycle(Pilot&);
    void title(const Pilot&,double end)const;
    const char* nextView(const Game& g)const{return split?"Overlay":g.ghostOn?"Test only":"Split view";}
    bool watching()const{return bool(parked);}
    bool running()const{return job&&!job->done.load(std::memory_order_acquire);}
    bool ready()const{return job&&!running()&&!job->progress.cancel.load()&&job->status==variation::Status::Ready;}
    void select(int index);
    void open(Pilot&);
    void fromGuide(Pilot&);
    void fromWeather(Pilot&);
    void fromTires(Pilot&);
    void fromDriveline(Pilot&);
    void leave(Pilot&);
    void start(Pilot&);
    void key(Pilot&,Key);
    void finish();
    void update(Pilot&);
    void watch(Pilot&);
    void returnToTest(Pilot&);
    void draw(Pilot&)const;
    static std::string value(variation::Factor f,double x);
    std::string setting()const;
};
} // namespace pg::art
