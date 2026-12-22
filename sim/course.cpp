#include "course.hpp"
#include "bundles.hpp"
#include <stdexcept>
namespace pg {
using namespace course;
static_assert(pg::bundles::count==2+2*std::size(course::docks));
void Site::buildCourses(){
    // Patches are drawn and sampled in priority order (first match wins).
    auto patch=[&](Rect area,Surface s,bool oval=false){patches.push_back({area,s,0.,oval});};
    auto profile=[&](Feature f,double x,double y,double length,double width,double height,
                     double edge=.04,double spacing=0,double skew=0){
        features.push_back({f,x,y,length,width,height,edge,spacing,skew});
    };
    auto stone=[&](V p,double length,double width,double height,double edge=.08,double skew=0.){
        profile(Feature::Stone,p.x-length*.5,p.y,length,width,height,edge,0.,skew);
    };
    // Six contiguous strips share one continuous formation. The falloff
    // occurs only on the two outer shoulders of the hill. No seams between
    // materials, even at the crest or under a tire straddling a boundary.
    profile(Feature::Grade,790,280,142,112,grade,14.,20.);
    patch({744,250,214,6},Surface::Ice);
    for(auto& lane:climbs)patch({744,lane.y()-6,214,12},lane.surface);
    patch({780,224,162,112},Surface::Rock);
    // Transition between stations without leaving the paved return road.
    patch({728,337,285,14},Surface::Dry);
    patch({730,143,266,16},Surface::Dry);
    patch({734,152,43,189},Surface::Dry);
    patch({944,150,52,194},Surface::Dry);
    patch({770,238,176,84},Surface::Gravel);
    // Mud ruts under the two tires. The wheels see different bottom
    // heights. A displaced ridge and a shallow splash sit at the exit.
    patch({894,207,18,8},Surface::Water);
    patch({820,207,12,8},Surface::Gravel);
    for(int s:{-1,1}){
        profile(Feature::Ditch,780,211+s*.816,98,.77,-.085,3.8,.29);
        for(int i=0;i<8;i++){
            double x=787.+i*11.+s*1.83;
            stone({x,211+s*.825},7.24,1.32,.095*(i%3==0?-1.:1.),.015,s*.38);
        }
    }
    profile(Feature::Crown,880,211,4.8,8,.159,1.55,0,.49);
    profile(Feature::Ditch,892,211,22,10,-.112,2.,1.88);
    // Distinct outcrops in two tracks. The same continuous rock shape
    // is sampled under the tire, on the undertray and by the ground mesh.
    uint32_t seed=236071;
    auto random=[&](){return noise(++seed);};
    for(int i=0;i<22;i++){
        int side=i%2?1:-1;
        V center={778.+i*5.87+random()*.72,196+side*(.705+.181*random())};
        stone(center,3.7+random()*1.8,1.6+random()*.62,.157+.078*random(),.065+.08*random(),.4*random()-.2);
        stone(center+V{2.3,-1.62*side},3.22+random(),1.72,.035+.056*random(),.14,.28*side);
        for(int s:{-1,1}){
            double h=.05+.13*random();
            stone({center.x+random()*2,196+s*(3.+random()*1.2)},1.4+random(),1.35+random(),h,.08,s*.13);
        }
    }
    for(int s:{-1,1})for(int i=0;i<7;i++){
        double x=784+i*21+random()*4,y=196+s*(5.9+random()*.5);
        stone({x,y},5.+random()*2.,3.4+random(),.59+random()*.89,.21,.45*random()-.225);
    }
    // A diagonal pair of supported wheels and two unsupported corners.
    // The test gets deeper in steps. The raised side stays low enough for
    // a road car to negotiate the crest at walking pace.
    for(int group=0;group<4;group++){
        double depth=std::array{.134,.183,.23,.275}[group];
        for(int i=0;i<6;i++){
            double x=779.+group*36.+i*3.35;
            int s=(i%2)?1:-1;
            stone({x,181+s*.812},3.34,1.90,-depth,.23);
            stone({x,181-s*.812},3.34,1.90,.064+.015*group,.16);
        }
    }
    for(int group=0;group<3;++group){
        double spacing=std::array{.83,1.54,2.81}[group];
        int n=int(22/spacing);
        profile(Feature::Sinus,778+group*33,166,n*spacing,8.,.026+group*.012,.025,spacing);
    }
    profile(Feature::Crown,877,166,10.,9.,.52,1.24);
    profile(Feature::Crown,887,166,11.,9.,-.31,1.24);
    profile(Feature::Crown,898,166,10.,9.,.49,1.24);
    for(auto& lane:rough)patch({770,lane.y()-5.5,158,11},lane.surface);
    patch({743,159,223,65},Surface::Gravel);
    // The ice sheet, compacted snow apron and two-way handling loop.
    patch({bowl.x-39,bowl.y-39,78,78},Surface::Ice,true);
    patch({bowl.x-54,bowl.y-51,108,102},Surface::Snow,true);
    patch({730,39,115,105},Surface::Gravel);
    patch({865,74,24,12},Surface::Water);
    patch({907,73,18,14},Surface::Mud);
    patch({875,105,24,12},Surface::Cobbles);
    patch({846,72,132,16},Surface::Concrete);
    patch({844,102,134,19},Surface::Gravel);
    patch({841,51,149,94},Surface::Gravel);
    patch({728,37,266,310},Surface::Dry);
    profile(Feature::Ditch,863,80,28,15,-.132,2,1.5);
    for(int i=0;i<6;i++)profile(Feature::Crown,907+i*3.05,80,2.58,9.,.08,1.21,0,i%2?.34:-.34);
    for(int i=0;i<3;i++)profile(Feature::Bank,867+i*31,111,30,18,i%2?-.15:.12,5.5,4.);
    profile(Feature::Crown,907,111,9.,11.,.43,2.1);
    // Outer proving ground. Two jumps on different trajectories. The
    // landing is a second, reversed profile, with a real gap in between.
    for(auto& j:jumps){
        profile(Feature::Flight,j.up,j.y,j.lip+2.,15.,j.rise,2.,j.entry);
        profile(Feature::Flight,j.landing()-3.4,j.y,j.land+3.4,18.,-j.drop,3.4,j.recovery);
        patch({724,j.y-10.,115,20},Surface::Gravel);
        patch({593,j.y-12.,316,24},Surface::Dry);
    }
    patch({907,864,331,74},Surface::Gravel);
    for(int j=1;j<=5;j++){
        V q=bends[j];int side=j%2?1:-1;
        profile(Feature::Bank,q.x-19,q.y,38,33,.093*side,9,7.);
    }
    patch({886,865,45,77},Surface::Concrete);
    patch({559,862,78,81},Surface::Gravel);
    patch({1234,856,42,82},Surface::Dry);
    patch({1860,282,45,36},Surface::Concrete);
    patch({1550,134,341,183},Surface::Dry);
}

void Site::equipCourses(){
    auto mount=[&](Solid kind,V base,V size,double yaw=0.){
        base.z=height(base.x,base.y);
        equipment.push_back(place(kind,base+Z*(size.z*.5),size,yaw));
    };
    auto tireStack=[&](V p){mount(Solid::Bundle,p,{1.14,1.14,1.26});};
    auto rail=[&](V p,double length){mount(Solid::Block,p,{length,.54,.88});};
    // Approach and turnaround openings are intentionally unguarded. A
    // missed turn takes you to the next test, not into a terminal wall.
    board({739,336},X,Sign::Quarry,8,2.1,1.43);
    board({978,353},-X,Sign::Quarry,8,2.1,1.43);
    board({972,157},-X,Sign::Turnback,4.8,1.29,.88);
    board({977,243},-X,Sign::Climb,4.8,1.29,.88);
    for(auto& lane:climbs){
        auto y=lane.y();
        board({774,y+4.8},X,lane.legend,3.8,1.08,.76);
        for(double x:{790.,860.,932.})cone({x,y+5.88},.95);
    }
    board({868,267.4},X,Sign::Descent,3.6,.95,.79);
    for(int s:{-1,1})for(int i=0;i<6;i++)cone({805.+i*22.,280+s*35.42},1.09);
    for(auto& lane:rough){
        double y=lane.y();
        board({765,y+5.2},X,lane.legend,3.92,1.06,.81);
        for(int s:{-1,1})for(double x:{773.,917.})cone({x,y+4.2*s});
    }
    board({852,99},X,Sign::ShortCourse,4.1,1.18,.87);
    board({947,86},-X,Sign::Ford,3.2,1.05,.86);
    board({826,131},-X,Sign::Basin,4.76,1.32,.93);
    for(int i=0;i<16;++i)cone(bowl+heading((i+.5)*pi/8.)*26.);
    for(int i=0;i<5;i++){
        V p={867.+21*i,111.+(i%2?-1.:1.)};
        for(int s:{-1,1})cone(p+Y*4.6*s);
    }
    for(double x:{876.,900.,924.})rail({x,95.},21.8);
    for(double x:{863.,937.})tireStack({x,95.});
    for(double y:{41.,143.})for(double x:{763.,809.})rail({x,y},39.);
    // The full-size course.
    board({157,456},X,Sign::Elk,5.25,1.48,1);
    board({164,500},X,Sign::Weave,4.65,1.42,.84);
    for(auto& g:evasive)for(int s:{-1,1})cone({g.x,g.y+s*g.width*.5});
    for(auto& j:jumps){
        board({655,j.y+9.4},X,j.y<900?Sign::Flight:Sign::Gap,4.8,1.3,1.12);
        board({j.landing()+j.land+7.,j.y+9.4},X,Sign::Landing,4.2,1.26,.91);
        for(int s:{-1,1})for(double x:{j.up-6,j.takeoff(),j.landing(),j.landing()+j.land})
            cone({x,j.y+4.8*s},1.19);
    }
    board({931,919},X,Sign::Switchback,4.3,1.36,.94);
    for(auto& p:bends)for(int s:{-1,1})cone(p+Y*(s*6.28),1.24);
    board({1600,181},X,Sign::Dock,4.43,1.3,1.02);
    board({1600,275},X,Sign::Width,4.7,1.4,1.05);
    board({1800,311},-X,Sign::Loading,4.8,1.28,.97);
    // ISO-sized steel boxes set across the lane, with stacks lashed to
    // posts in front of the openings. The pilot has room to weave between.
    for(const auto& g:docks)for(int s:{-1,1}){
        V end=g.center()+Y*(s*g.width*.5);
        mount(Solid::Container,end+Y*(s*6.09),{12.18,2.44,2.59},pi*.5);
        tireStack(end-X*1.94+Y*(s*.61));
    }
    if(this->bundles.size()!=pg::bundles::count)throw std::logic_error("Unexpected number of tire stacks");
    for(const auto& g:clearance)for(int s:{-1,1}){
        V p=g.center()+Y*(s*(g.width*.5+.214));
        mount(Solid::Bollard,p,{.428,.428,1.41});
        mount(Solid::Block,p+Y*(s*2.7),{.56,4.79,.93});
    }
    for(int i=0;i<6;i++){
        double x=1676.+i*16.;
        mount(Solid::Container,{x,290.},{12.18,2.44,2.59},pi*.5);
    }
    for(int s:{1,-1})for(int i=0;i<2;++i){
        mount(Solid::Bollard,{1716.+s*2.06,285.+i*9.5},{.38,.38,1.17});
    }
    rail({1716.,282.5},95.);
}
} // namespace pg
