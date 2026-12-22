#pragma once
#include "game.hpp"
#include <array>
#include <optional>

namespace pg::highlights {
// The book remembers the player's own short drives. It is separate from
// medals and quick saves. Sampling reads the solved car once per tick.
enum Kind {Jump,Diagonal,Float,Deck, Slide,Climb,Water,Snow, Stack,Loft,Strike,Roll, Count};
constexpr int groups=3,columns=4;
static_assert(Count==groups*columns);
inline constexpr const char* chapters[]={"Air & balance","Finding grip","Impact"};
struct Goal {
    const char* key;
    const char* title;
    const char* unit;
    int digits;
    double threshold;
    const char* instruction;
    const char* hint;
    Location loc;
    int kmh;
    int ticks; // pre-roll before the interesting point
};
using L=Location;
inline constexpr std::array<Goal,Count> goals={{
    {"jump","Long haul","m",2,8.,"Fly 8 m and land on your wheels.","Coast over the ramp. Try adding 5 km/h.",L::Gap,108,1200},
    {"cross","Balancing act","s",3,.12,"Drive on two opposite corners for 0.12 s.","Crawl straight ahead. Keep the speed near 12 km/h.",L::Articulation,12,1000},
    {"float","Weightless","s",3,.1,"Spend 0.1 s upside down without tire contact.","Coast at 131 km/h. Too fast and the tires stay planted.",L::Weightless,131,1600},
    {"steel","Moving floor","m/s",2,.4,"Push the steel down at 0.4 m/s under a tire.","Coast down the middle. The two sides move separately.",L::Twin,17,1150},
    {"slide","Sideways","m",1,5.,"Slide for 5 m at 15° to 65° above 25 km/h.","Try the winter challenge. Flick the stick, then countersteer.",L::Ice,49,1850},
    {"ice","On thin ice","m",2,7.,"Gain 7 m of height on the ice climb.","Use your entry speed. Try reaching the top with less.",L::IceGrade,58,2000},
    {"film","Skimming","%",1,18.,"Lose 18% of one tire's grip to water.","Cross the pools at speed. Compare fresh and worn tread.",L::Straight,100,1100},
    {"snow","First tracks","mm",1,40.,"Drive through a rut 40 mm deep in snow.","Let the rear tires follow the fronts. Try a second pass.",L::Custom,24,1250},
    {"stack","Five high","mm",1,70.,"Move a tire 70 mm against its straps.","Aim at the left post. Which layer moves farthest?",L::Dock,36,980},
    {"loft","Over the top","m",2,4.,"Lift the blue ball 4 m above its starting height.","Coast into the ball and brake hard at contact.",L::Custom,100,1470},
    {"strike","One shot","s",3,10.,"Bowl a strike in 10 s with a single hit.","Coast at 66 km/h. Brake on contact and stay behind the line.",L::Bowl,66,3750},
    {"roll","Over the side","°/s",0,70.,"Tip onto your side at 70°/s or faster.","Hold a straight line. The ramp lifts one side of the car.",L::Ditch,95,1420}
}};
constexpr int preset(Kind k){return k==Snow?9:k==Loft?16:-1;}
constexpr double scale(Kind k){return std::array{1.,10.,100.,1000.}[goals[k].digits];}
inline int rounded(Kind k,double v){return int(std::round(v*scale(k)));}
inline bool enough(Kind k,double v){
    return v>0.&&v<=1.e5&&(k==Strike?v<=goals[k].threshold:v>=goals[k].threshold);
}
inline bool improves(Kind k,double score,double last){
    if(!enough(k,score))return false;
    return !last||(k==Strike?rounded(k,score)<rounded(k,last):rounded(k,score)>rounded(k,last));
}
struct Event {
    double value=0.;
    uint64_t at=0; // world tick of the image
    int subject=-1; // wheel, marker, or stack
};
using Events=std::array<Event,Count>;
struct Meter {
    uint64_t last=0;
    int planted=0,flight=0,diagonal=0,floating=0;
    double slide=0.,iceStart=0.;
    bool icy=false;
    V depart{},prior{};
    Events read(const Game&);
};
} // namespace pg::highlights
