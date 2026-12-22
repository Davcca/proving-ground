#pragma once
#include "site.hpp"
namespace pg::builder {
struct Recipe{
    const char* name;
    const char* hint;
    int speed;
    Track track;
};
constexpr Bay tile(Shape shape,int level,Surface l=Surface::Dry,Surface r=Surface::Count){
    return {shape,int8_t(level),uint8_t(l),uint8_t(r==Surface::Count?l:r)};
}
constexpr Bay cap(Shape shape,int level,int depth,Surface l,Surface r=Surface::Count){
    auto b=tile(shape,level,l,r);
    b.cover=uint8_t(depth);return b;
}
constexpr Bay pavement(Surface l,Surface r=Surface::Count){return tile(Shape::Flat,0,l,r);}
constexpr Track layout(std::array<Bay,count> cells){return Track{1,0,cells};}
constexpr Track furnished(Track t,std::array<Props,count> p){
    for(int i=0;i<count;i++)t.setProps(i,p[i]);
    return t;
}
constexpr Track tunnel(Track t,std::array<int,count> levels){
    for(int i=0;i<count;++i)t.bays[i].flow(levels[i]);
    return t;
}
constexpr Track flipped(Track t){
    if(t.objects)for(int i=0;i<count;i++)t.setProps(i,mirror(t.props(i)));
    for(auto& bay:t.bays){
        bay.mirrorSurface();
        if(bay.directional())bay.level=-bay.level;
    }
    return t;
}
inline constexpr auto recipes=[](){
    using enum Shape;
    using S=Surface;
    using P=Props;
    return std::array{
        Recipe{"Mixed bag","Keep the wheels planted on the steps. Watch the load on the last landing.",54,layout({
            tile(Wash,2),tile(OneSide,2),tile(OneSide,-2),tile(SpeedBumps,2,S::Concrete),
            tile(Diagonal,3,S::Concrete),tile(Wash,4,S::Gravel),tile(Launch,3),pavement(S::Dry)})},
        Recipe{"Side to side","Brake as the front tires enter. Can you stay between the stripes as the ice changes sides?",116,layout({
            pavement(S::Ice,S::Dry),pavement(S::Dry,S::Ice),pavement(S::Water,S::Concrete),pavement(S::Concrete,S::Water),
            pavement(S::Snow,S::Dry),pavement(S::Dry,S::Snow),pavement(S::Ice,S::Gravel),pavement(S::Gravel,S::Ice)})},
        Recipe{"Low range","Try Raised suspension. Use a little power to crawl across the alternating ledges.",10,layout({
            tile(Ruts,4,S::Mud),tile(Twist,5,S::Gravel),tile(Rock,3,S::Rock),tile(Twist,-5,S::Mud),
            tile(Bank,6,S::Gravel),tile(Bank,-6,S::Gravel),tile(Rock,-4,S::Rock),tile(Twist,6,S::Rock)})},
        Recipe{"Flight test","Clear the first jump. Try to take off a second time without bottoming out.",80,layout({
            Bay{},tile(Launch,2),Bay{},Bay{},tile(Launch,2),Bay{},Bay{},Bay{}})},
        Recipe{"Water table","Fit worn tires and brake hard at the second pool. Watch which tire loses grip first.",120,layout({
            pavement(S::Wet),pavement(S::Water,S::Wet),pavement(S::Paint,S::Water),pavement(S::Water),
            pavement(S::Wet,S::Water),pavement(S::Water),pavement(S::Wet),pavement(S::Dry)})},
        Recipe{"Rising rhythm","Change entry speed to find the biggest wheel loads. Try a different suspension.",64,layout({
            tile(Wash,1),tile(Wash,3),tile(Wash,5),tile(Wash,7),tile(SpeedBumps,2),tile(SpeedBumps,3),
            tile(SpeedBumps,4),tile(SpeedBumps,5)})},
        Recipe{"Winter ridge","Catch the slide on the first bank. Compare snow, ice and the gravel shoulder.",30,layout({
            tile(Bank,4,S::Snow),tile(Bank,4,S::Ice,S::Gravel),tile(Bank,6,S::Ice),pavement(S::Snow),
            tile(Bank,-4,S::Snow),tile(Bank,-5,S::Gravel,S::Ice),tile(Roll,4,S::Snow),pavement(S::Snow)})},
        Recipe{"Curb strikes","Alternate sides. Reduce speed until the car clears all eight obstacles without a scrape.",32,layout({
            tile(Step,2),tile(OneSide,2),tile(OneSide,-2),tile(Step,4),
            tile(Diagonal,5),tile(Diagonal,-6),tile(Step,7),tile(Step,8)})},
        Recipe{"Blank lane","Start with level asphalt. Pick a shape and a surface for each side.",60,layout({})},
        Recipe{"First tracks","Drive through fresh snow. Pause and retry on your tracks to see how much easier it gets.",24,layout({
            tile(Bed,8,S::Snow),tile(Bed,8,S::Snow),tile(Bed,8,S::Snow),tile(Bed,8,S::Snow),
            tile(Bed,8,S::Snow),tile(Bed,8,S::Snow),tile(Bed,8,S::Snow),tile(Bed,8,S::Snow)})},
        Recipe{"Mud run","Keep your momentum as the mud gets deeper. Watch the banks rise beside your tires.",18,layout({
            tile(Bed,2,S::Mud),tile(Bed,3,S::Mud),tile(Bed,4,S::Mud),tile(Bed,5,S::Mud),
            tile(Bed,6,S::Mud),tile(Bed,7,S::Mud),tile(Bed,8,S::Mud),tile(Bed,10,S::Mud)})},
        Recipe{"Loose shoulder","Hold a straight line as the soft side changes. Compare against firm ground in What if?",32,layout({
            tile(Bed,5,S::Gravel,S::Dry),tile(Bed,7,S::Gravel,S::Dry),tile(Bed,7,S::Dry,S::Mud),tile(Bed,8,S::Dry,S::Mud),
            tile(Bed,6,S::Mud,S::Gravel),tile(Bed,8,S::Mud,S::Gravel),tile(Bed,9,S::Snow,S::Mud),tile(Bed,9,S::Gravel,S::Snow)})},
        Recipe{"Thread the gates","Fit through all eight pairs. Watch how the two axles follow different lines.",34,furnished(layout({
            pavement(S::Concrete),pavement(S::Dry),tile(Wash,2),pavement(S::Dry),
            pavement(S::Concrete),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry)}),
            {P::Wide,P::Left,P::Narrow,P::Right,P::Wide,P::Left,P::Drums,P::Gate})},
        Recipe{"High clearance","Coast over the two drums. A tire touching either drum counts as a hit.",83,furnished(layout({
            pavement(S::Concrete),tile(Launch,5),tile(Roll,3),pavement(S::Dry),
            tile(Launch,5),tile(Roll,3),pavement(S::Concrete),pavement(S::Dry)}),
            {P::Wide,P::Barrel,P::Empty,P::Wide,P::Barrel,P::Empty,P::Wide,P::Wide})},
        Recipe{"Long shot","Hit the ball once and brake. Can it take down all three white pins on its own?",42,furnished(layout({
            pavement(S::Concrete),pavement(S::Dry),pavement(S::Dry),tile(Roll,1),
            tile(Wash,2,S::Wet),pavement(S::Wet),pavement(S::Wet),pavement(S::Dry)}),
            {P::Ball,P::Pair,P::Pin,P::Empty,P::Empty,P::Empty,P::Empty,P::Empty})},
        Recipe{"Snow cones","Pass the gates and knock down the white pins. Keep clear of the orange drums.",27,furnished(layout({
            tile(Bed,2,S::Snow),pavement(S::Snow),tile(Bed,3,S::Snow),pavement(S::Ice),
            pavement(S::Snow),tile(Bed,2,S::Snow),pavement(S::Snow),pavement(S::Snow)}),
            {P::Wide,P::Left,P::Wide,P::BarrelRight,P::Wide,P::Pin,P::Empty,P::Pair})},
        Recipe{"Heavy hitter","Coast into the ball, then brake. Clear the orange drum and hit both pins. Double the mass in What if?",100,furnished(layout({
            pavement(S::Dry),pavement(S::Dry),pavement(S::Concrete),pavement(S::Dry),
            pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry)}),
            {P::Ball,P::Empty,P::Empty,P::Barrel,P::Pair,P::Empty,P::Empty,P::Empty})},
        Recipe{"Two saves","A left kick on wet asphalt, then a right kick onto snow. Straighten up for each set of gates.",52,furnished(layout({
            tile(Kick,6),pavement(S::Wet),pavement(S::Wet),pavement(S::Concrete),
            tile(Kick,-8),pavement(S::Snow),pavement(S::Snow),pavement(S::Wet)}),
            {P::Empty,P::Wide,P::Gate,P::Narrow,P::Empty,P::Wide,P::Wide,P::Narrow})},
        Recipe{"Black ice","Catch a right kick onto ice. Make small corrections and unwind early to thread the narrow exit.",42,furnished(layout({
            tile(Kick,-4),pavement(S::Ice),pavement(S::Ice),pavement(S::Ice),
            pavement(S::Snow),pavement(S::Wet),pavement(S::Concrete),pavement(S::Concrete)}),
            {P::Empty,P::Wide,P::Wide,P::Wide,P::Gate,P::Narrow,P::Narrow,P::Narrow})},
        Recipe{"Catch the slide","The plate kicks the rear left. Steer left as it slides, then unwind. Try a run with no steering first.",48,furnished(layout({
            tile(Kick,9),pavement(S::Snow),pavement(S::Snow),pavement(S::Snow),
            pavement(S::Snow),pavement(S::Snow),pavement(S::Snow),pavement(S::Snow)}),
            {P::Empty,P::Wide,P::Wide,P::Gate,P::Gate,P::Narrow,P::Narrow,P::Narrow})},
        Recipe{"Belt stop","Brake hard at the line. Compare your stop with Lock belts in replay.",100,layout({
            tile(Rollers,9),tile(Rollers,9),tile(Rollers,9),tile(Rollers,9),
            tile(Rollers,9),tile(Rollers,9),tile(Rollers,9),tile(Rollers,9)})},
        Recipe{"One tire","Front left has solid ground. Try both limited slips. Can you reach the first gate in under three seconds?",0,furnished(layout({
            tile(Rollers,5),pavement(S::Dry),tile(Twist,2,S::Gravel),tile(Twist,-2,S::Gravel),
            pavement(S::Snow),pavement(S::Snow),pavement(S::Wet),pavement(S::Dry)}),
            {P::Wide,P::Wide,P::Gate,P::Wide,P::Gate,P::Wide,P::Gate,P::Narrow})},
        Recipe{"Split belts","Hold 35% power. Compare open and limited slip. Which gets to 8 m with less energy in the belts?",0,furnished(layout({
            tile(Rollers,3),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),
            tile(Rollers,-3),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry)}),
            {P::Wide,P::Gate,P::Narrow,P::Narrow,P::Wide,P::Gate,P::Narrow,P::Narrow})},
        Recipe{"Mud staircase","Try Trail tires, limited slip on both axles and traction control off. Then start 65 cm left.",14,layout({
            cap(Twist,3,2,S::Mud),cap(Rock,-4,3,S::Mud),cap(Step,4,4,S::Mud),cap(Twist,-5,4,S::Mud),
            cap(OneSide,5,4,S::Mud),cap(Twist,6,5,S::Mud),cap(Rock,6,6,S::Mud),cap(Step,5,6,S::Mud)})},
        Recipe{"Split slope","Climb out of the deep shoulder. Try a new starting line on the second pass.",25,furnished(layout({
            cap(Bank,5,3,S::Gravel,S::Dry),cap(Bank,7,5,S::Mud,S::Dry),cap(Roll,4,6,S::Snow,S::Ice),cap(Bank,-5,5,S::Dry,S::Mud),
            cap(Ruts,4,4,S::Gravel,S::Mud),cap(Bank,5,4,S::Mud,S::Dry),cap(Roll,5,6,S::Ice,S::Snow),cap(Flat,0,3,S::Dry,S::Mud)}),
            {P::Wide,P::Wide,P::Empty,P::Gate,P::Empty,P::Wide,P::Empty,P::Narrow})},
        Recipe{"Scree","Drive slowly over loose gravel. Compare the pitching motion on fixed ground in What if?",18,layout({
            cap(Rock,3,3,S::Gravel),cap(OneSide,-4,4,S::Gravel),cap(Wash,6,2,S::Gravel),cap(Rock,-5,4,S::Gravel),
            cap(Diagonal,5,4,S::Gravel),cap(Rock,6,5,S::Gravel),cap(Twist,-5,6,S::Gravel),cap(Ruts,6,4,S::Gravel)})},
        Recipe{"Powder pass","Carry speed over two snowy crests. Can you leave tracks across both without taking off?",38,layout({
            cap(Roll,5,4,S::Snow),cap(Flat,0,3,S::Snow),cap(Bank,3,4,S::Snow),cap(Wash,4,4,S::Snow),
            cap(Roll,6,5,S::Snow),cap(Flat,0,6,S::Snow),cap(Bank,-4,4,S::Snow),cap(Ruts,3,6,S::Snow)})},
        Recipe{"Crosswind","Hold 90 km/h. Pass each gate as the wind changes sides. Remove the fans in What if? to check your steering.",90,
            furnished(tunnel(layout({pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),
                pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry)}),{6,7,0,-7,-7,0,7,0}),
                {P::Wide,P::Narrow,P::Narrow,P::Gate,P::Narrow,P::Narrow,P::Gate,P::Narrow})},
        Recipe{"Ice gale","Steer into the gust before you reach the ice. Compare the same run on dry asphalt in What if?",74,
            furnished(tunnel(layout({pavement(S::Wet),pavement(S::Ice),pavement(S::Ice),pavement(S::Snow),
                pavement(S::Snow),pavement(S::Ice),pavement(S::Ice),pavement(S::Wet)}),{0,-4,-4,0,0,4,4,0}),
                {P::Gate,P::Wide,P::Wide,P::Gate,P::Gate,P::Wide,P::Wide,P::Narrow})},
        Recipe{"Air drift","Set your angle before the ramp. All four wheels leave the road in the first gust. Aim for the gap.",92,
            furnished(tunnel(layout({tile(Launch,2),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry),
                tile(Launch,2),pavement(S::Dry),pavement(S::Dry),pavement(S::Dry)}),{0,7,0,0,0,-7,0,0}),
                {P::Empty,P::Wide,P::Narrow,P::Gate,P::Empty,P::Wide,P::Narrow,P::Narrow})},
        Recipe{"Call it","Coast into the ball and brake immediately. Pick the left or right pin by reversing the wind in section 2.",75,
            furnished(tunnel(layout({}),{0,1,0,0,0,0,0,0}),
                {P::Ball,P::Empty,P::Split,P::Empty,P::Empty,P::Empty,P::Empty,P::Empty})},
        Recipe{"Bend it","Brake as you hit the ball. Let the first gust carry it left. The second brings it back to hit both pins.",85,
            furnished(tunnel(layout({}),{0,1,0,-2,0,0,0,0}),
                {P::Ball,P::Empty,P::Empty,P::BarrelRight,P::Pair,P::Empty,P::Empty,P::Empty})},
        Recipe{"Countersteer","Catch a left kick onto wet asphalt and a right kick onto snow. Try the same steering without the fans.",52,
            furnished(tunnel(layout({tile(Kick,7),pavement(S::Wet),pavement(S::Wet),pavement(S::Concrete),
                 tile(Kick,-6),pavement(S::Snow),pavement(S::Snow),pavement(S::Wet)}),{0,6,6,0,0,-5,-5,0}),
                {P::Empty,P::Wide,P::Gate,P::Narrow,P::Empty,P::Wide,P::Wide,P::Narrow})}
    };
}();
} // namespace pg::builder
