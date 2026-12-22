#pragma once
#include "model.hpp"

namespace pg::telemetry {
// Solved values at the end of one 2 ms step. This cache is not part of
// the integrator or save file. Loading a drive reconstructs it from inputs.
enum Group { Load,Travel,Spin,Scrub,Grip,Input,Aids,Power,Shaft,FrontMotor,RearMotor,WheelDrive,Brakes,Temperature,Film,Hydro,Tread,Skin,Inflation,FlatSpots,Heading,Camber,Toe,Seat,Strike,DeckTorque,FloorSpeed,DeckPitch,Rut,Packing,Rolling,StackTravel,StackWork,Squeeze,BeltSpeed,BeltEnergy,Flow,WindForce,WindMoment,Count };
using Values=std::array<float,4>;
struct Point {
    std::array<Values,Count> group{};
    const Values& operator[](int i)const{return group[i];}
    bool operator==(const Point&)const=default;
};
struct ContactWater {
    double film=0.,loss=0.,tread=0.;
    explicit ContactWater(const Corner& w);
};
struct DeckPoint {
    int id=-1;
    double degrees=0.,speed=0.,kNm=0.;
    static int plate(const tilt::Bank&,const Corner&,double load=60.);
    DeckPoint(const tilt::Bank&,const Corner&);
};
Point measure(const State& a);
void wind(Point&,const State&,const Setup&,V massCenter);

using Names=std::array<const char*,4>;
inline constexpr Names wheel={"Front left","Front right","Rear left","Rear right"};
struct Scale {
    const char* key;
    const char* title;
    const char* unit;
    Names labels;
    const char* note;
    double minimum;
    int decimals;
};
inline constexpr Scale scales[Count]={
    {"load","Tire load","kN",wheel,"A wheel off the ground carries no load.",6.,2},
    {"travel","Suspension travel","mm",wheel,"Positive values show compression from the nominal ride height.",30.,1},
    {"spin","Longitudinal slip","m/s",wheel,"Tread speed minus road speed at the contact patch. A positive value in Drive is wheelspin.",1.,2},
    {"scrub","Lateral slip","m/s",wheel,"Sideways speed at the contact patch. Positive is toward the left side of the wheel.",.5,2},
    {"grip","Grip used","%",wheel,"Combined tire force as a share of available grip. Watch slip speed beyond the peak.",100.,1},
    {"controls","Driver inputs","%",{"Accelerator","Brake","Steering","Rack"},"Positive steering turns left. The rack takes time to reach full travel.",100.,1},
    {"aids","Driver aids","%",{"Traction cut","ABS relief","Stability","Regen limit"},"Brake and traction cues use the same signals as the controller. Regen limit is on or off.",100.,1},
    {"power","Electric power","kW",{"Battery","Front motor","Rear motor","Both shafts"},"Negative battery power means charging. Shaft power excludes electrical losses.",50.,1},
    {"speed","Motor speed","rpm",{"Front motor","Rear motor","Front road","Rear road"},"Road traces show the speed each motor would turn without tire slip.",2000.,0},
    {"front","Front motor torque","N·m",{"Requested","Permitted","Delivered","Shaft load"},"The inverter limits torque. The shaft continues to transfer load as torque changes.",100.,1},
    {"rear","Rear motor torque","N·m",{"Requested","Permitted","Delivered","Shaft load"},"Negative torque while moving forward can recover energy.",100.,1},
    {"output","Wheel drive torque","N·m",wheel,"Torque at each half-shaft after the differential. Friction brakes act separately.",150.,1},
    {"brakes","Brake discs","°C",wheel,"Disc temperatures respond to friction braking, heat transfer and airflow.",50.,1},
    {"temperature","Drive temperatures","°C",{"Battery","Front motor","Rear motor","Coolant"},"Compare the motors and coolant as a long run builds heat.",50.,1},
    {"film","Water film","mm",wheel,"Water depth under each tire. The most heavily loaded bands contribute most.",1.,2},
    {"hydro","Water grip loss","%",wheel,"Estimated grip lost to hydroplaning alone. The road surface and tread also affect grip.",10.,2},
    {"tread","Tread depth","mm",wheel,"Shallowest of the three grooves. High slip wears the rubber and reduces drainage.",8.,3},
    {"skin","Tire heat","°C",wheel,"Hottest of three tread strips per wheel. Select a tire for the inner, middle and outer temperatures.",30.,1},
    {"inflation","Tire pressure","kPa",wheel,"Gauge pressure. Deflection, gas temperature and lost air all affect this reading.",300.,1},
    {"spots","Flat spots","µm",wheel,"Deepest flat spot per wheel. The 32 bars show where a locked tire lost rubber. White marks the road.",125.,1},
    {"heading","Wheel heading","°",wheel,"Positive points left relative to the body. Includes steering and changes under load.",.5,3},
    {"camber","Camber","°",wheel,"Negative means the top of the wheel leans in. Includes travel, steering and damage.",1.,2},
    {"toe","Static toe","°",wheel,"Positive toe points inward. Rack and travel centered. A detached wheel reads zero.",.30,3},
    {"ride","Seat acceleration","g",{"Forward","Left","Up","Resultant"},"Specific force at the seat. A stationary car on level ground reads 1 g upward.",1.5,2},
    {"contact","Impact and road loads","kN",{"Body contact","Front tires","Rear tires","All tires"},"Body contact is the shell load. Tire support is the sum of vertical contact loads.",12.,2},
    {"moment","Deck torque","kN·m",wheel,"Total applied torque on the deck under each tire. Positive raises the exit. Shared plates repeat the value.",10.,2},
    {"floor","Deck vertical speed","m/s",wheel,"Vertical speed of the steel at each loaded contact. Positive is upward. Zero away from a moving deck.",.6,3},
    {"pitch","Deck pitch","°",wheel,"Pitch of the plate carrying each tire. Positive slopes up toward the finish. Zero off the deck.",4.,2},
    {"rut","Rut depth","mm",wheel,"Depth on arrival, before each tire presses down. A negative value means a raised bank.",25.,2},
    {"packing","Ground compaction","%",wheel,"Packing used by the tire model. At 100% rolling resistance has reached its compacted limit.",20.,1},
    {"rolling","Rolling resistance","%",wheel,"Load-weighted rolling resistance coefficient of the three tire bands. Zero outside soft beds.",5.,2},
    {"stack","Tire stack travel","mm",{"Bottom pair","Middle","Top pair","Layer shear"},"Largest offset per height. Shear is the greatest difference between two neighbouring tires.",50.,1},
    {"stack_work","Tire stack energy","kJ",{"Net input","Recoverable","Dissipated","Hard stops"},"Net work on the stacks includes motion, stored strain, damping and energy lost at the stops.",1.,3},
    {"squeeze","Object squeeze","mm",{"Ball","Drum","Pin","Body peak"},"Live compression of the deepest object of each type. Body peak holds the largest panel displacement during the impact.",50.,1},
    {"belt_speed","Belt speed","km/h",{"Front left","Front right","Rear left","Rear right"},"Fastest belt at each rig corner. Positive runs back under a tire driving forwards.",20.,2},
    {"belt_work","Belt work","kJ",{"Front left","Front right","Rear left","Rear right"},"Energy in the drums plus bearing losses. Totals for each corner across all sections.",1.,3},
    {"flow","Crosswind","m/s",{"Outlet","Front","Rear","Mean"},"Outlet at the car centre and air reaching the front and rear halves. Positive blows toward the left side of the lane.",12.,2},
    {"wind_force","Fan force","kN",{"Forward","Left","Up","Total"},"Change in aerodynamic force from the fans at this pose. Directions follow the car.",1.,3},
    {"wind_moment","Fan torque","N·m",{"Roll","Pitch","Yaw","Total"},"Moments about the sprung centre of mass. Positive yaw turns the nose left. Watch the sign change on exit.",450.,1}
};
} // namespace pg::telemetry

