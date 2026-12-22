#pragma once
#include "replay.hpp"
#include "field.hpp"
#include "lane_run.hpp"
#include <vector>

namespace pg::variation {
// One variable per run. A replay already contains shaped driver commands,
// including all triggered closures. Never feed them back into an input curve.
enum Factor {
    ABS,TC,ESC,Regen,Chill,
    EntrySpeed,Pressure,Ballast,Air,Wind,
    Charge,Pack,Springs,Dampers,Grip,Strength,Hardware,Height,DriveUnits,LimitedSlip,Conditions,TreadDepth,Fitment,Puncture,LineOffset,LaneShape,Metering,Curb,TireStacks,TargetMass,SteerTime,PedalTime,Count
};
constexpr bool timing(Factor f){return f==SteerTime||f==PedalTime;}
// Positive offsets delay. The source and test have equal duration. At
// either edge hold the nearest input inside the segment being shifted.
inline int inputIndex(int step,int start,int length,int delay){
    return step<start?step:clamp(step-delay,start,length-1);
}
struct Dial {
    const char* name;
    const char* units;
    const char* note;
    double lo,hi,step,first,second;
    uint32_t bit;
    telemetry::Group plot;
    bool switchable()const{return bit!=0;}
};
const Dial& dial(Factor factor);
inline constexpr std::array laneChoices={
    "As built","Flatten all","Mirror","Dry asphalt","Left both sides","Right both sides",
    "Flat section 1","Flat section 2","Flat section 3","Flat section 4",
    "Flat section 5","Flat section 6","Flat section 7","Flat section 8",
    "Wet asphalt","All ice","All gravel","Firm beds","Fresh ground","Clear objects","Remove balls","Wide gates",
    "Lock plates","Reverse kicks","Half travel","Lock belts","Four belts","Heavy belts",
    "Remove fans","Reverse wind","Lower wind"
};
inline constexpr int firmBeds=17,freshGround=18,clearProps=19,noBalls=20,wideGates=21;
inline constexpr int lockPlates=22,reverseKicks=23,halfTravel=24;
inline constexpr int lockBelts=25,allBelts=26,heavyBelts=27;
inline constexpr int noFans=28,swapFans=29,lowFans=30;
inline bool changeFans(double value){return value>=noFans&&value<=lowFans;}
inline bool changePlates(double value){return value>=lockPlates&&value<=halfTravel;}
builder::Track altered(builder::Track road,int index);

struct Source {
    Setup spec{};
    Controls first{};
    Marker start{};
    bool fresh=false,curb=false,decks=false,soft=false,worked=false,stacks=false;
    bool belts()const{return rollers::fitted(spec.road.track);}
    bool plates()const{
        for(auto& q:spec.road.track.bays)if(q.shape==builder::Shape::Kick)return true;
        return false;
    }
    Location lane=Location::Count;
    int offsetCM=0;
    int action=0,ticks=0,target=-1;
    // Cursor N is the state after N inputs. The fault affects input N,
    // preserving the first N solves, including steering, gear and closures.
    int event=0;
    int timingFrom=0,firstSteer=0,firstPedals=0,lastSteer=0,lastPedals=0;
    int nextSteer=0,nextPedals=0;
    int firstChange(Factor f)const{
        if(timingFrom&&timingFrom==event)return f==SteerTime?nextSteer:nextPedals;
        return f==SteerTime?firstSteer:firstPedals;
    }
    int lastChange(Factor f)const{return f==SteerTime?lastSteer:lastPedals;}
    uint32_t varied=0;
    bool available(Factor f)const;
    double original(Factor f)const;
    double suggested(Factor f)const;
    bool different(Factor f,double value)const;
    void read(const Recording& inputs,library::Label label,const Marker* lesson=nullptr,int cursor=-1);
};
struct Request {
    Factor factor=ABS;
    double value=0;
};
struct Measures {
    std::array<double,2> depth{};
    std::array<int,2> contacts{};
    std::array<double,2> axleSpread{},clutchNm{};
    double rut=0.,bank=0.,settled=0.;
    double meanDepth(int j)const{return contacts[j]?depth[j]/contacts[j]:0.;}
    double elapsed=0,path=0,top=0,exit=0,energy=0,peakSpin=0,peakScrub=0;
    double impulse=0,force=0,damage=0,peakSeat=0,crush=0;
    double appliedAt=-1.,beforeBrake=-1.;
    double brakeFrom=0,stop=-1,stopTime=-1,swerve=0,launchTime=-1;
    double peakRotor=-1e6,peakGrip=0,regen=0,peakBraking=0;
    double peakSkin=-1e6,peakGas=-1e6,flat=0.,minPressure=1e6,leak=0.;
    std::array<double,4> endKPa{};
    double minTread=1.e6,film=0,waterLoss=0,waterSplit=0;
    int flooded=0;
    double floorSpeed=0.,shaftTorque=0.,dissipated=0.,stops=0.;
    double firstHit=-1,impactSpeed=0,axleRPM=0,peakPower=0;
    int peakAt=0,cut=0,relief=0,stability=0;
    std::array<double,4> toe{};
    std::array<double,2> tie{};
    double sideOffset=0.;
    std::array<bool,4> attached{};
    FieldStats field{};
    builder::Tally tally{};
    builder::Reading lane{};
    int firstPlate=-1,slideSaves=0;
    double initialMove=-1.,selectedPeak=-1.,selectedOffset=-1.;
    int direction=0;
    double kickAt=-1.,kickImpulse=0.,kickJ=0.,kickSpeed=-1.,saveTime=-1.,maxHeading=0.;
    int moved=0,firstPin=0,firstDrum=0;
    double firstObject=-1.;
    double stackTravel=0.,stackShear=0.,stackWork=0.,stackLoss=0.,stackStop=0.;
    int stackPeak=0;
    int squeezePeak=0;
    V targetAt{};
    double eight=-1.,beltPeak=0.,beltWork=0.,beltLoss=0.;
    double targetKg=0.,targetSpeed=0.,targetWork=0.,targetImpulse=0.,squeeze=0.;
};
struct StudyResult {
    static constexpr int points=321;
    struct Pair {V a,b;};
    std::array<Pair,points> line{};
    std::vector<Pair> flight;
    double flightGap=0.;
    int flightTick=0;
    Measures a,b;
    struct Focus {
        telemetry::Group group=telemetry::Spin;
        int channel=0,tick=0;
        double difference=0.;
        void compare(const Recording& a,const Recording& b,int t);
    } focus;
    int separatedAt=0;
    int firstChanged=-1,lastChanged=-1,movedSamples=0;
    double separation=0;
    uint64_t original=0,modified=0;
    int ticks=0;
};
enum class Status {Ready,Cancelled,Invalid,Unavailable,Mismatch};
Status run(const Source& base,Request request,const Recording& inputs,Recording& output,
           StudyResult& result,library::Progress& progress);
} // namespace pg::variation
