#include "game.hpp"
#include "telemetry.hpp"
#include <cmath>
#include <algorithm>

namespace pg::series {
void Attempt::begin(int id,const Car& c,const Journal& j){
    *this={};
    selected=id;before=j.entries[id];
    travel.reserve(size_t(goal().limit*500.)+2);travel.push_back(0.);
    previous=center(c);priorSpeed=norm(c.state.v)*3.6;
}
void Attempt::readSplits(const Ghost& ghost){
    // Reconstruct crossing time from the two 25 Hz ghost samples on either
    // side of each gate. The player's clock still uses the 500 Hz state.
    const auto& t=goal();
    if(ghost.empty()||t.unit!=Unit::Time)return;
    V old=previous;
    for(size_t i=0;i<ghost.frames.size()&&splits.size()<t.route.size();++i){
        auto& gate=t.route[splits.size()];
        V p=(ghost.frames[i].pose*V{spec::base*.5,0,0}).flat();
        double a=dot(old-gate.at,gate.axis),b=dot(p-gate.at,gate.axis);
        if(a<=0.&&b>0.){
            double u=-a/(b-a);
            if(gap(mix(old,p,u),gate.at)<=gate.radius+.08)
                splits.push_back((1.+(i-1.+u)*Ghost::interval)*spec::tick);
        }
        old=p;
    }
    if(splits.size()==t.route.size()-1)splits.push_back(ghost.seconds);
}
double Attempt::distanceAt(int tick)const{
    return travel.empty()?0.:travel[clamp(tick,0,int(travel.size())-1)];
}
int Attempt::tickAt(double metres)const{
    if(travel.empty()||metres<=0.)return 0;
    auto it=std::lower_bound(travel.begin(),travel.end(),metres);
    if(it==travel.end())return int(travel.size())-1;
    return int(it-travel.begin())-int(it!=travel.begin()&&metres-it[-1]<=*it-metres);
}
int Attempt::nextAt(int tick)const{
    return int(std::upper_bound(crossed.begin(),crossed.end(),tick)-crossed.begin());
}
const Checkpoint& Attempt::target()const{
    const auto& route=goal().route;
    return route[clamp(next,0,int(route.size())-1)];
}
double Attempt::along(V p)const{return dot(p-target().at,target().axis);}
double Attempt::lateral(V p)const{return dot(p-target().at,left(target().axis));}
} // namespace pg::series

namespace pg {
namespace {
double miss(V p,V from,V to){
    const V v=(to-from).flat();
    return gap(p,from+v*sat(dot(p-from,v)/max(.001,norm2(v))));
}
}
void Game::updateTrial(){
    using R=series::Rule;
    auto& run=attempt;
    const auto& test=run.goal();
    const auto& gate=run.target();
    const auto& a=car.state;
    const auto& hit=a.shell.impactFrame;
    auto& p=progress;
    const auto& f=p.field;
    const double time=p.ticks*spec::tick;
    run.travel.push_back(p.distance);
    const V now=series::Attempt::center(car);
    const V old=run.previous;
    const V nose=car.frame()*V{spec::nose,0,0};
    const double last=run.priorSpeed;
    const double speed=norm(a.v)*3.6;
    run.priorSpeed=speed;
    run.previous=now;
    const int n=int(test.route.size());
    const R rule=test.rule;
    auto fail=[this](const char* reason){finish(false,reason);};
    auto pass=[this,&run]{finish(true,"Test complete",run.score);};

    if(p.ticks>int(std::round(test.limit/spec::tick)))return fail("Time expired");
    if(rule!=R::Impact&&rule!=R::Leap){
        if(a.markers.count)return fail("Marker struck");
        if(stageImpact(car)&&(onDay()?hit.episodeObject:hit.object)>=0)return fail("Obstacle struck");
        if(car.damage()>=run.damageAtStart+test.damage)return fail(test.damage<.01?"Contact with an obstacle":"Damage limit reached");
    }
    if(rule==R::Reverse){
        if(now.x<1680||now.x>1800||now.y<280||now.y>319)return fail("Left the loading area");
        run.error=wrap(angle(a.body.r.a)-.5*pi)/deg;
        run.delta=gap(now,gate.at);
        run.score=run.delta+.04*abs(run.error);
        run.on=gear==-1&&run.delta<2.1&&abs(run.error)<12.;
        if(run.on&&p.stopped>=.5)pass();
        return;
    }
    if(rule==R::Drift||rule==R::Links){
        bool links=rule==R::Links;
        if(links){
            if(now.x<test.spawn.p.x-2.||now.x>gate.at.x||abs(now.y-gate.at.y)>test.corridor)return fail("Left the snow lane");
        }else if(now.x<230.||now.x>645.||abs(now.y-270.)>20.)return fail("Left the winter strip");
        run.error=std::atan2(a.latSpeed,max(.1,a.pathSpeed))/deg;
        int sliding=0;
        for(auto& w:a.wheels)sliding+=w.load>500&&abs(w.alpha)>.085&&
            (w.material==Surface::Ice||w.material==Surface::Snow);
        run.on=abs(run.error)>=10.&&abs(run.error)<=65.&&speed>=15.&&a.pathSpeed>0.&&
               abs(a.w.z)>.1&&sliding>=2&&a.body.r.c.z>.84;
        if(run.on){
            if(links){
                ++run.sides[run.error<0.];
                run.held=2*min(run.sides[0],run.sides[1]);
            }else ++run.held;
        }
        run.score=run.held*spec::tick;
        if(p.ticks>=int(test.limit/spec::tick)){
            if(run.held)pass();else fail(links?"Slide in both directions":"No slide recorded");
        }
        return;
    }
    if(rule==R::Impact){
        if(!run.struck&&stageImpact(car)){
            if((onDay()?hit.episodeObject:hit.object)!=test.fixture||a.pathSpeed<=0)return fail("Wrong contact");
            run.contactSpeed=last;run.contactOffset=run.lateral(nose);
            run.score=abs(last-test.pace);
            run.struck=p.ticks;
        }
        if(run.struck){
            if(p.ticks-run.struck>=400){
                if(abs(run.contactOffset)>gate.radius)return fail("Missed the contact point");
                if(run.score>15.)return fail("Outside the speed window");
                pass();
            }
            return;
        }
        if(run.along(nose)>1.5)return fail("Missed the target");
        run.score=abs(speed-test.pace);
        run.error=run.lateral(nose);
    }
    if(rule==R::Pedal&&(a.inputs.brake>.015||a.inputs.park>.015))return fail("Brake used");
    if(rule==R::Stop||rule==R::Pedal){
        run.error=run.along(nose);
        run.score=abs(run.error);
        p.entered=p.peak>=test.pace;
        if(abs(run.lateral(now))>test.corridor||now.x<test.spawn.p.x-1.)return fail("Left the lane");
        if(run.error>15.)return fail("Past the stop box");
        if(a.pathSpeed<-.28)return fail("Reversed after braking");
        if(p.stopped>=.5&&p.distance>10.){
            if(!p.entered)return fail("Minimum speed missed");
            if(run.error< -15.)return fail("Short of the stop box");
            pass();
        }
        return;
    }
    if(rule==R::Leap&&f.longestDistance>=1.){
        if(!run.struck){
            run.struck=p.ticks;run.score=f.longestDistance;
        }
        if(p.ticks-run.struck>=225)pass();
        return;
    }
    if(rule==R::Landing&&f.longest>run.struck&&f.longestDistance>=1.){
        run.struck=f.longest;run.error=f.longestDistance-test.minimum;
        run.score=abs(run.error);
    }
    // A gate is a directed finite segment. Interpolate the actual crossing
    // of the axle midpoint rather than counting a nearby tick as a pass.
    const V from=run.next?test.route[run.next-1].at:test.spawn.p;
    const double d=miss(now,from,gate.at);
    if(test.corridor&&d>test.corridor+.03)return fail("Left the marked route");
    if(rule==R::Impact)return;
    switch(rule){
    case R::Speed:
        if(!run.next)run.score=speed;
        else if(run.next<n-1)run.score=min(run.score,speed);
        break;
    case R::Load:case R::Jump:run.score=f.peakLoad*.001;break;
    case R::Constant:
        run.error=speed-test.pace;
        if(run.next>0){
            run.peak+=sq(run.error);++run.samples;
            run.score=sqrt(run.peak/run.samples);
        }
        break;
    case R::Line:
        run.error=run.lateral(now);
        run.score=max(run.score,abs(run.error));break;
    case R::Water:
        run.error=0.;
        for(auto& wheel:a.wheels)run.error=max(run.error,telemetry::ContactWater(wheel).loss);
        run.on=run.error>20.;
        if(run.on)++run.held;
        run.score=time+run.held*2.*spec::tick;
        if(run.score>test.limit)return fail("Time expired");
        break;
    case R::Pace:case R::Axle:run.score=time;break;
    default:break;
    }
    const double before=run.along(old),after=run.along(now);
    if(before>0.||after<=0.)return;
    if(abs(run.lateral(mix(old,now,-before/(after-before))))>gate.radius)return fail("Missed a gate");
    if(size_t(run.next)<run.splits.size())run.splitDelta=time-run.splits[run.next];
    ++run.next;run.lastGate=time;run.crossed.push_back(p.ticks);
    if(run.next<n)return;
    if(rule==R::Leap)return fail("No jump recorded");
    if(rule==R::Jump&&f.longestDistance<test.minimum)return fail("Jump too short");
    if(rule==R::Landing&&!run.struck)return fail("No landing recorded");
    if(rule==R::Axle&&f.twoTicks*spec::tick<test.minimum)return fail("Not enough two-wheel lift");
    pass();
}
} // namespace pg
