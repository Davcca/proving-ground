#include "lane_run.hpp"
#include "gust.hpp"
#include "lane_objects.hpp"

namespace pg::builder {
void Reading::add(const Car& c,double deviation,double force,double torque,double flow){
    auto& a=c.state;
    int planted=0;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        if(!w.detached&&w.load>60.)++planted;
        if(!w.detached&&w.load>peak){peak=w.load;wheel=i;}
    }
    light+=planted<4;
    two+=planted<=2;
    air+=planted==0;
    lateral=max(lateral,abs(force));yawTorque=max(yawTorque,abs(torque));
    lateralImpulse+=abs(force)*spec::tick;
    windFlight+=planted==0&&abs(flow)>1.;
    body=max(body,a.shell.contact);
    side=max(side,deviation);
    roll=max(roll,abs(std::atan2(a.body.r.b.z,a.body.r.c.z)/deg));
    exit=norm(a.v)*3.6;
    if(!ticks++)entry=exit;
}
void Tally::tick(const Car& c){
    const auto& track=c.spec.road.track;
    const auto& m=c.state.markers;
    const auto& course=placed(track);
    Pose f=c.frame();
    V mid=f*V{spec::base*.5,0.,0.};
    const double behind=(f*V{spec::tail,0.,0.}).x-std::abs(f.r.b.x)*spec::width*.5;
    for(int i=0;i<count;i++){
        auto kind=track.props(i);
        if(kind==Props::Empty)continue;
        int k=LaneObjects::id(i);
        unsigned bit=1u<<i;
        if(gate(kind)){
            // Going around the posts cannot earn a gate. Test the first
            // forward crossing of the middle of the car, then wait until
            // the trailing rear corner has cleared both objects.
            if(passed&bit)continue;
            const auto& left=course.at(k);
            const auto& right=course.at(k+1);
            double line=left.foot.x;
            if(mid.x>=line&&!(crossed&bit)){
                crossed|=bit;
                if(f.r.a.x>0.&&mid.y<left.foot.y-left.radius()&&mid.y>right.foot.y+right.radius())
                    between|=bit;
            }
            if(behind>=line+left.radius()&&(crossed&bit)){
                passed|=bit;
                if((between&bit)&&!m.displaced(k)&&!m.displaced(k+1))clean|=bit;
            }
        }else if(target(kind)){
            // Count each pin once, even if a later hit bounces it upright.
            for(int j=k;j<=k+1;j++)if(course.contains(j)&&m.displaced(j)&&
                m.pose(course.at(j),j).r.c.z<.48)tipped|=1u<<(j-LaneObjects::first);
        }else if(ball(kind)){
            if(m.displaced(k)){
                auto& d=course.at(k);
                auto q=m.pose(d,k);
                double distance=(q.p+q.r.c*d.balance()).x-d.foot.x;
                travel[i]=max(travel[i],distance);
                longest=max(longest,distance);
            }
        }else if(m.displaced(k))hit|=bit;
    }
}
void Recovery::tick(const Car& c,double deviation){
    const auto& a=c.state;
    auto& bank=a.shuttles;
    for(auto bits=bank.used;bits;bits&=bits-1){
        int i=std::countr_zero(bits);
        const auto& s=bank.slides[i];
        if(at[i].number==s.strokes)continue;
        at[i]={s.strokes,s.when,3.6*norm(a.v)};
        last=i;++attempts;
    }
    if(last<0)return;
    auto& m=at[last];
    if(m.saved>0.)return;
    double angle=abs(std::atan2(a.body.r.a.y,a.body.r.a.x))/deg;
    double spin=abs(a.w.z)/deg;
    m.yaw=max(m.yaw,angle);m.rate=max(m.rate,spin);
    m.offset=max(m.offset,deviation);
    bool stable=a.clock-m.when>=kick::strike&&a.v.x>1.2&&abs(a.v.y)<.5&&
                angle<=3.&&spin<=6.&&deviation<=1.;
    if(stable)for(auto& w:a.wheels)if(w.detached||w.load<60.)stable=false;
    // The timer includes the full 300 ms qualifying hold. A stationary
    // or airborne car and a pass in reverse cannot complete a save.
    m.steady=stable?m.steady+1:0;
    if(m.steady==150){m.saved=a.clock-m.when;++catches;}
}
void Pass::tick(const Car& c){
    // Leave time after the car finishes for a ball to reach its target.
    if(c.spec.road.track.objects&&(!done()||(state==Completed&&after<3000)))tally.tick(c);
    if(done()){after=min(after+1,20000);return;}
    const auto f=c.frame();
    V mid=f.p+f.r.a*(spec::base*.5);
    double old=position;
    position=mid.x-begin;
    if(!total.ticks&&state==Approach)
        onStand=abs(position-length*.5)<.015&&norm(c.state.v)<.18&&c.state.tick==1;
    if(onStand&&eight<0.){
        // The midpoint begins at x=8 on a standing free-belt launch.
        // Leave the timer idle until the driver applies power. A lane
        // edited to lock the drums in replay keeps the very same start.
        if(throttle<0.){
            if(abs(position-length*.5)>.03)onStand=false;
            else if(c.state.inputs.power>=.05)throttle=c.state.clock-spec::tick;
        }
        if(throttle>=0.&&old<length&&position>=length)
            eight=c.state.clock-throttle-spec::tick*(position-length)/(position-old);
    }
    const double deviation=abs(mid.y-center);
    if(c.state.shuttles.used)recovery.tick(c,deviation);
    if(deviation>half||mid.x<startPoint.x-10.){state=OffLine;return;}
    if(state==Approach){
        if(f.p.x+spec::base*f.r.a.x<begin)return;
        state=Measuring;
    }
    // A single longitudinal reference makes every sample belong to
    // exactly one section. First and last include entrance and run-out
    // respectively, so even a jump on the last bay can register a landing.
    section=Track::index(mid.x);
    const auto w=gust::measure(c);
    at[section].add(c,deviation,w.force.y,w.moment.z,w.mean);
    const double last=total.peak;
    total.add(c,deviation,w.force.y,w.moment.z,w.mean);
    if(total.peak>last)peakSection=section;
    quiet=total.exit<.55?quiet+1:0;
    for(auto& wheel:c.state.wheels)if(wheel.detached){state=Broken;return;}
    if(f.p.x>=end+10.)state=Completed;
    else if(total.ticks>=150000)state=Expired;
}
} // namespace pg::builder
