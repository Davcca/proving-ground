#pragma once
#include "game.hpp"
namespace pg::art {
class Pilot;
// Cached envelope of a contiguous interval. Resampling for display retains
// both extrema in time order, even a one-step suspension or contact spike.
struct TracePlot {
    telemetry::Group group=telemetry::Load;
    bool open=false,dirty=true;
    double yaw=1.04,pitch=.204,distance=1.;
    bool inspect=true;
    int solo=-1,pin=-1,zoom=0,from=0,to=0,peak=0,channel=0;
    double lo=0.,hi=0.,peakValue=0.;
    std::array<std::vector<V>,4> lines;
    void reset(){if(group>=telemetry::DeckTorque)group=telemetry::Load;open=false;dirty=true;pin=solo=-1;zoom=from=to=0;inspect=true;yaw=1.04;pitch=.204;distance=1.;}
    bool minimum()const{return group==telemetry::Inflation;}
    bool moreExtreme(double a,double b)const{return minimum()?a<b:abs(a)>abs(b);}
    bool wheelSelected()const{
        using namespace telemetry;
        return solo>=0&&solo<4&&(group<=Grip||(group>=DeckTorque&&group<StackTravel)||group==WheelDrive||group==Brakes||group==Film||group==Hydro||group==Tread||group==Skin||group==Inflation||group==FlatSpots||group==Toe||group==Heading||group==Camber);
    }
    bool showBands()const{
        using namespace telemetry;
        return wheelSelected()&&group!=Travel&&group<Heading;
    }
    void aim(){
        if(wheelSelected()){
            yaw=side(solo)*(front(solo)?1.21:pi-1.21);
            pitch=.187;
        }else if(distance<.47)distance=.82;
    }
    void wheelData(const State& state,double center,double bottom)const;
    static bool hasDecks(const Game& g){
        return g.run.hasDecks()||(g.match.drive&&g.match.drive->hasDecks());
    }
    static bool hasRuts(const Game& g){
        return g.run.hasRuts()||(g.match.drive&&g.match.drive->hasRuts());
    }
    static bool hasWind(const Game& g){
        return g.run.hasWind()||(g.match.drive&&g.match.drive->hasWind());
    }
    static bool hasBelts(const Game& g){
        return g.run.hasBelts()||(g.match.drive&&g.match.drive->hasBelts());
    }
    static bool hasSqueeze(const Game& g){
        return g.run.hasSqueeze()||(g.match.drive&&g.match.drive->hasSqueeze());
    }
    static bool hasStacks(const Game& g){
        return g.run.hasStacks()||(g.match.drive&&g.match.drive->hasStacks());
    }
    // When a single change removes the measured object (for example
    // locking a post or replacing a soft bed), retain the original
    // signal as the coloured trace instead of drawing four zero lines.
    const Recording& primary(const Game& g)const{
        using namespace telemetry;
        auto& ref=g.match.drive;
        if(!ref||group<DeckTorque||g.savedTick(0)!=0||ref->size()!=g.run.size())return g.run;
        if(group>=Flow)return !g.run.hasWind()&&ref->hasWind()?*ref:g.run;
        if(group>=BeltSpeed)return !g.run.hasBelts()&&ref->hasBelts()?*ref:g.run;
        if(group==Squeeze)return !g.run.hasSqueeze()&&ref->hasSqueeze()?*ref:g.run;
        if(group>=StackTravel)return !g.run.hasStacks()&&ref->hasStacks()?*ref:g.run;
        if(group>=Rut)return !g.run.hasRuts()&&ref->hasRuts()?*ref:g.run;
        return !g.run.hasDecks()&&ref->hasDecks()?*ref:g.run;
    }
    static int groups(const Game& g){
        using namespace telemetry;
        return DeckTorque+(hasDecks(g)?Rut-DeckTorque:0)+(hasRuts(g)?StackTravel-Rut:0)+(hasStacks(g)?Squeeze-StackTravel:0)+int(hasSqueeze(g))+(hasBelts(g)?Flow-BeltSpeed:0)+(hasWind(g)?Count-Flow:0);
    }
    int index(const Game& g)const{
        using namespace telemetry;
        return int(group)-(group>=Rut&&!hasDecks(g)?Rut-DeckTorque:0)
                         -(group>=StackTravel&&!hasRuts(g)?StackTravel-Rut:0)
                         -(group>=Squeeze&&!hasStacks(g)?Squeeze-StackTravel:0)
                         -int(group>=BeltSpeed&&!hasSqueeze(g))
                         -(group>=Flow&&!hasBelts(g)?Flow-BeltSpeed:0);
    }
    void next(int d,const Game& g){
        bool follow=wheelSelected();
        int count=groups(g);
        int i=(index(g)+d+count)%count;
        if(i>=telemetry::DeckTorque&&!hasDecks(g))i+=telemetry::Rut-telemetry::DeckTorque;
        if(i>=telemetry::Rut&&!hasRuts(g))i+=telemetry::StackTravel-telemetry::Rut;
        if(i>=telemetry::StackTravel&&!hasStacks(g))i+=telemetry::Squeeze-telemetry::StackTravel;
        if(i>=telemetry::Squeeze&&!hasSqueeze(g))++i;
        if(i>=telemetry::BeltSpeed&&!hasBelts(g))i+=telemetry::Flow-telemetry::BeltSpeed;
        group=telemetry::Group(i);
        if(!follow||!wheelSelected())solo=-1;
        dirty=true;aim();
    }
    void stepFocus(int d){solo=(solo+1+d+5)%5-1;dirty=true;aim();}
    void focus(int i){solo=solo==i?-1:i;dirty=true;aim();}
    void enlarge(int size){
        do{zoom=(zoom+1)%4;}while(zoom&&span()>=size);dirty=true;
    }
    int span()const{return std::array{0,3000,500,100}[zoom];}
    int seekStep()const{return std::array{250,125,25,5}[zoom];}
    bool displayed(int i)const{return solo<0||i==solo;}
    int tickAt(double t)const{return from+int(std::round(sat(t)*(to-from)));}
    void prepare(const Recording& run,int head,bool dragging=false);
    void scan(const Recording& run,int first,int last);
    void draw(Pilot&);
};
} // namespace pg::art

