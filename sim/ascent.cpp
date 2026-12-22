#include "ascent.hpp"
#include "timber.hpp"
#include "personal.hpp"

namespace pg::alpine {
namespace {
constexpr const char* ledger="north-pass-v1.txt";
constexpr const char* signature="PG-NORTH-1";
constexpr double kWh=3.6e6;
constexpr double usable=spec::capacity/kWh;
bool number(double x,double ceiling){return x>=0.&&x<=ceiling;}
}
const char* reason(Result result){
    switch(result){
        case Result::Finish:return "Finished";
        case Result::Contact:return "Contact";
        case Result::Turned:return "Turned back";
        case Result::Lost:return "Lost momentum";
        case Result::Wide:return "Off course";
        case Result::OutOfTime:return "Time limit";
        default:return "";
    }
}
bool Card::valid()const{
    if(!elapsed())return *this==Card{};
    if(!number(entryKmh,400.)||!number(soc,1.))return false;
    double last=0.,hot=-100.;
    for(auto g:gates){
        if(!number(g.seconds,timeout)||g.seconds<=last+8.||
           !number(g.kmh,400.)||!number(g.hot+100.,3100.)||g.hot<hot||
           !number(abs(g.charge),usable)||!number(abs(g.adjusted-g.charge),9.))return false;
        last=g.seconds;hot=g.hot;
    }
    return true;
}
bool PB::valid(int id)const{
    if(!fast.valid()||!efficient.valid()||!number(longest,8600.))return false;
    if(fast.elapsed()>efficient.elapsed()||fast.final().adjusted<efficient.final().adjusted)return false;
    if(bool(fast.elapsed())!=bool(efficient.elapsed()))return false;
    if(longest!=0.&&!fast.elapsed()&&id<board(Weather::Frost,false))return false;
    if(trace.front())return false;
    for(int i=1;i<=intervals;++i){
        if(!fast.elapsed()){if(trace[i])return false;continue;}
        if(trace[i]<=trace[i-1]||trace[i]>timeout*1000.)return false;
        if(i%(intervals/sectors)==0){
            int k=i/(intervals/sectors)-1;
            if(abs(double(trace[i])-fast.gates[k].seconds*1000.)>.501)return false;
        }
    }
    return true;
}
void PB::read(std::istream& s){
    s>>longest;
    for(auto* c:{&fast,&efficient}){
        s>>c->entryKmh>>c->soc;
        for(auto& g:c->gates)s>>g.seconds>>g.charge>>g.adjusted>>g.hot>>g.kmh;
    }
    for(auto& t:trace)s>>t;
}
void PB::write(std::ostream& s)const{
    s<<longest<<'\n';
    for(auto* c:{&fast,&efficient}){
        s<<c->entryKmh<<' '<<c->soc<<'\n';
        for(auto& g:c->gates)s<<g.seconds<<' '<<g.charge<<' '<<g.adjusted<<' '<<g.hot<<' '<<g.kmh<<'\n';
    }
    for(auto t:trace)s<<t<<' ';
    s<<'\n';
}
bool Log::load(const std::filesystem::path& dir,bool trail){
    if(!trail)return personal::load(*this,dir,ledger,signature);
    if(!personal::load(*this,dir,"timber-run-v1.txt","PG-TIMBER-1"))return false;
    for(const auto& record:best)if(record.longest>timber::distance()+1.e-6){*this={};return false;}
    return true;
}
bool Log::save(const std::filesystem::path& dir,bool trail)const{
    if(trail)return personal::save(*this,dir,"timber-run-v1.txt","PG-TIMBER-1");
    return personal::save(*this,dir,ledger,signature);
}
double PB::secondsAt(double metres,bool trail)const{
    double x=sat(metres/(trail?timber::distance():distance()))*intervals;
    int i=min(intervals-1,int(x));
    return mix(trace[i],trace[i+1],x-i)*.001;
}
bool Trip::end(Result why,PB& pb){
    result=why;after=0.;
    if(finished()){
        if(!card.valid())return false;
        if(!pb.fast.elapsed()||seconds<pb.fast.elapsed()){
            pb.fast=card;pb.trace=trace;fastest=true;
        }
        if(!pb.efficient.elapsed()||net<pb.efficient.final().adjusted){
            pb.efficient=card;efficient=true;
        }
    }
    if(ice()&&furthest>=15.&&furthest>pb.longest){
        pb.longest=furthest;farthest=true;
    }
    return fastest||efficient||farthest;
}
bool Trip::update(const Car& car,Log& log,bool forest){
    constexpr double dt=spec::tick;
    const auto& road=car.spec.road;
    auto& a=car.state;
    auto f=car.frame();
    if(active()&&!running())after+=dt;
    if(!running()&&(f.p.y<alpine::apron||!passOpen(road.layout)||
       (forest&&(!hasTrail(road.layout)||!timber::bounds(f.p.x,f.p.y))))){
        last.valid=false;
        return false;
    }
    auto fix=forest?timber::road().locate(f.p):pass().locate(f.p);
    double gateWidth=forest?timber::width:width;
    double boundary=forest?timber::edge:edge-.72;
    double bottom=forest?timber::lead:lowLine;
    double top=forest?timber::road().finish():pass().topLine();
    double heat=a.wheels[0].brake.rotor;
    for(auto& wheel:a.wheels)heat=max(heat,wheel.brake.rotor);
    Last before=last;
    last={fix.near(40.),fix.s,fix.d,norm(a.v),a.ev.soc,heat,a.posts.strikes,a.shell.impactFrame.episodes};
    auto incident=[&]{
        // Timber Run has rough bedrock and five crests. If the car
        // lands and stays on the road, any damage is its own time cost.
        if(forest)return false;
        return last.episodes>before.episodes||last.strikes!=before.strikes||a.shell.contact>4000.;
    };
    double ds=fix.s-before.s;
    if(!running()){
        if(!last.valid||!before.valid||abs(ds)>.27||ds==0.||incident()||
           abs(fix.d)>gateWidth||abs(before.d)>gateWidth)return false;
        bool returning=ds<0.;
        double gate=returning?top:bottom;
        // Enter from the run-up only. Teleports, loading midway and
        // resetting on the route never start a clock or grant a sector.
        if(returning?before.s<=gate||fix.s>gate:before.s>=gate||fix.s<gate)return false;
        if(abs(f.r.c.z)<.62||a.ev.cut)return false;
        auto& best=log.best[board(road.weather,returning)];
        Last current=last;
        *this={};last=current;
        down=returning;sky=road.weather;trail=forest;
        result=Result::Live;
        double t=(gate-before.s)/ds;
        mass=car.sprung.kg+4.*spec::wheelMass;
        card.entryKmh=3.6*mix(before.speed,last.speed,t);
        card.soc=mix(before.soc,last.soc,t);
        hot=mix(before.hot,last.hot,t);
        // The remainder of this step follows the normal crossing path.
        seconds=-t*dt;
        previousBest=best.fast.elapsed();
        previousEnergy=best.efficient.final().adjusted;
        previousDistance=best.longest;
    }
    auto& pb=log.best[board(sky,down)];
    if(incident())return end(Result::Contact,pb);
    if(!last.valid||!before.valid||abs(ds)>.27||sky!=road.weather||abs(fix.d)>boundary||f.r.c.z<.35)
        return end(Result::Wide,pb);
    const double length=top-bottom,gate=down?top:bottom;
    double m=(fix.s-gate)*(down?-1.:1.);
    double old=(before.s-gate)*(down?-1.:1.);
    if(m<furthest-12.||m< -4.)return end(Result::Turned,pb);
    still=last.speed<.45?still+dt:0.;
    if(ice()&&still>1.6)return end(Result::Lost,pb);
    if(seconds+dt>timeout)return end(Result::OutOfTime,pb);
    double step=m>length?sat((length-old)/(m-old)):1.;
    metres=clamp(m,0.,length);
    furthest=max(furthest,metres);
    // Net change in stored battery energy, plus the kinetic energy
    // carried through the start, less the kinetic energy at this gate.
    // Entering faster cannot create an apparent efficiency record.
    auto sample=[&](double t){
        double speed=mix(before.speed,last.speed,t);
        double stored=usable*(card.soc-mix(before.soc,last.soc,t));
        double rolling=.5*mass*(sq(card.entryKmh/3.6)-sq(speed))/kWh;
        return Split{seconds+dt*t,stored,stored+rolling,max(hot,mix(before.hot,last.hot,t)),3.6*speed};
    };
    sinceSplit+=dt;
    while(samples<intervals&&m>=length*(samples+1)/intervals&&m>old){
        ++samples;
        double t=sat((length*samples/intervals-old)/(m-old));
        auto split=sample(t);
        trace[samples]=uint32_t(std::lround(split.seconds*1000.));
        if(samples%(intervals/sectors)==0){
            card.gates[cleared++]=split;
            sinceSplit=(step-t)*dt;
        }
    }
    auto current=sample(step);
    seconds=current.seconds;charge=current.charge;net=current.adjusted;hot=current.hot;
    delta=previousBest?seconds-pb.secondsAt(metres,forest):0.;
    if(cleared==sectors){
        seconds=card.elapsed();net=card.final().adjusted;
        if(previousBest)delta=seconds-previousBest;
        return end(Result::Finish,pb);
    }
    return false;
}
} // namespace pg::alpine
