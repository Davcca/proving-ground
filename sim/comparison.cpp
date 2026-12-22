#include "comparison.hpp"
namespace pg {
namespace {
constexpr int stride=32;
constexpr Controls neutral{0,0,0,0,0};
Observation measure(const Car& c,V origin,double clock,double distance){
    const State& s=c.state;
    auto& w=s.wheels[0];
    double mz=dot(cross(w.contact-s.body.p,w.force),s.body.r.c)+w.align;
    double tread=0;
    for(auto& band:w.tire.band)tread+=band.skin/3.;
    return {s.clock-clock,s.distance-distance,c.frame().p.y-origin.y,
        w.load,1000*w.damage.tie,-w.angle/deg,w.alpha/deg,w.fy,mz,s.w.z/deg,
        s.rack.torque,w.tire.kPa,tread,sample(c)};
}
}
void Trace::coast(Car car,int ticks){
    keys.clear();data.clear();spec=car.spec;
    V origin=car.frame().p;
    double clock=car.state.clock,distance=car.state.distance;
    for(int k=0;k<=4000;k++){
        if(k%stride==0)keys.push_back(car.state);
        data.push_back(measure(car,origin,clock,distance));
        if(ticks?k>=ticks:data.back().travel>=50)break;
        car.step(neutral);
    }
    endHash=car.hash();
}
Car Trace::restore(int tick)const{
    tick=clamp(tick,0,end());
    Car copy(spec);copy.state=keys[tick/stride];
    for(int i=0;i<tick%stride;i++)copy.step(neutral);
    return copy;
}
int Trace::peak()const{
    return int(std::max_element(data.begin(),data.end(),[](auto& a,auto& b){return a.load<b.load;})-data.begin());
}
Comparison::Comparison(const Trial& t){
    // Identical state, including tire relaxation and heat, before the edge.
    Car level=t.before;level.spec.road.layout=Fixture::Level;
    int ticks=int(t.damaged.state.tick-t.before.state.tick);
    lines[Bypass].coast(level,ticks);
    lines[StrikeRun].coast(t.before,ticks);
    lines[HotClean].coast(matchCar(t,Match::HotIntact));
    lines[HotBent].coast(matchCar(t,Match::HotDamage));
    lines[ColdClean].coast(matchCar(t,Match::Clean));
    lines[ColdBent].coast(matchCar(t,Match::Damage));
    lines[Repaired].coast(matchCar(t,Match::Repaired));
    select(Impact);
}
const Trace& Comparison::left()const{
    return lines[std::array{Bypass,HotClean,ColdClean,ColdClean}[stage]];
}
const Trace& Comparison::right()const{
    return lines[std::array{StrikeRun,HotBent,ColdBent,Repaired}[stage]];
}
V Comparison::translation()const{
    // Present the local fixture at the matching physical station. The 97 mm
    // curb profile starts at (1123,390) and the straight is level at (120,1060).
    return stage==Impact?V{1123.-right().spec.road.curbX,390}:start(Location::Straight).p;
}
void Comparison::select(int page){
    stage=clamp(page,0,int(Stages)-1);playing=false;
    seek(stage==Impact?right().peak():right().end());
}
void Comparison::seek(int tick){
    index=clamp(tick,0,right().end());fraction=0;
    view=right().restore(index);
    V shift=translation();
    view.state.body.p+=shift;
    for(auto& w:view.state.wheels){w.contact+=shift;w.freePos+=shift;}
    view.spec.road.layout=Fixture::Site;
    if(index>=right().end())playing=false;
}
void Comparison::advance(double elapsed){
    if(!playing)return;
    const double budget=fraction+elapsed*(stage==Impact?.125:.5)/spec::tick;
    int n=int(budget);
    if(n>0)seek(index+n);
    fraction=budget-n;
}
PoseSample Comparison::reference()const{
    auto other=left().data[min(index,left().end())].pose;
    other.pose.p+=translation();
    return other;
}
double Comparison::recovery()const{
    double base=lines[ColdClean].data.back().offset;
    double bent=lines[ColdBent].data.back().offset;
    double fixed=lines[Repaired].data.back().offset;
    return 1-abs(fixed-base)/max(1e-8,abs(bent-base));
}
}

