#pragma once
#include "game.hpp"
#include <cmath>

namespace pg::series::example {
// Drive the physical car through the same input path as the player.
// No teleport, state injection or progress edits after a launch.
using E=Event;
inline V lead(const Task& t,int next,V p,double look){
    V q=next?t.route[next-1].at:t.spawn.p;
    for(int i=next;i<int(t.route.size());i++){
        auto g=t.route[i];
        V dir=unit(g.at-q);
        if(i==next)q+=dir*dot(p-q,dir);
        double segment=gap(q,g.at);
        if(segment>=look||i+1==int(t.route.size()))return q+dir*look;
        look-=segment;
        q=g.at;
    }
    return q;
}
// Read upcoming curvature to choose braking points. This test driver
// sees the same centerline as the course arrows and never writes a pose.
inline Driver weatherLap(const Car& c,double ref,bool snow,double look,double trim){
    const auto& course=site();
    auto rear=c.frame().p;
    auto here=course.nearest(rear);
    double v=max(0.,c.speed());
    double preview=look>0.?look:6.+.554*v;
    auto aim=course.at(here.distance+preview);
    V local=c.frame().local(aim.p+Z*rear.z);
    double bend=2.*local.y/max(12.,norm2(local.flat()));
    double lateral=trim>0.?trim:snow?1.57:3.1;
    double desired=ref;
    for(double d=0.;d<=235.;d+=6.){
        auto a=course.at(here.distance+d-8.),b=course.at(here.distance+d+8.);
        double curvature=abs(wrap(angle(b.tangent)-angle(a.tangent)))/16.;
        desired=min(desired,sqrt(lateral/max(.0005,curvature)+2.*(snow?1.47:2.55)*max(0.,d-12.)));
    }
    double turn=std::atan((spec::base+.0033*v*v)*bend)/.54;
    double error=desired-v;
    return {clamp(turn,-1.,1.),sat(.111+.124*error),sat(-.146*error-.037),0,true};
}
struct Robot {
    double speed=0,look=0,trim=0;
    int stage=0;
    Driver drive(Game& game){
        const auto& r=game.attempt;
        const auto& t=r.goal();
        const auto& c=game.car;
        const auto& a=c.state;
        auto id=E(r.selected);
        auto p=c.frame().p;
        double v=abs(c.speed()),wall=game.onDay()?game.progress.ticks*spec::tick:a.clock;
        double ref=std::array<double,count>{24,23,19,45,6,15.7,14.4,12.6,11.,18.6,12.,6.1,4.2,9.,12.5,
            20.,20.,16.,5.42,11.2,22.,27.,45.,50./3.6,40./3.6,8.8,26.,22.,25.,35.,
            29.,19.,10.3,7.36,31.,18.5,6.6,10.36,22.80,24.}[r.selected];
        if(t.speed&&!game.progress.running&&(id==E::Link||id==E::Touchdown))
            return {0,.1,0.,0.,true};
        if(game.onDay()&&id==E::Axle)ref=4.15;
        if(game.onDay()&&id==E::Skate)ref=5.25;
        if(id==E::Squall&&c.spec.load.worn>=45)ref=22.5;
        if(game.onDay()&&id==E::Upstream){ref=6.85;if(!look)look=6.6;}
        if(game.onDay()&&id==E::Link){if(!look)look=.224;if(!trim)trim=.55;}
        if(speed>0.)ref=speed;
        if(id==E::Tour)return follow(c,ref);
        if(id==E::Squall||id==E::White)return weatherLap(c,ref,id==E::White,look,trim);
        if(id==E::Breakwater&&!trim)trim=6.9;
        if(id==E::FogStop&&!trim)trim=1.46;
        if(id==E::ReverseSlalom&&!look)look=10.6;
        if(id==E::SnowElk&&!look)look=7.65;
        if(id==E::Split&&!trim)trim=5.8;
        if(id==E::Elk&&!look)look=9.2;
        if(id==E::Weave&&!look)look=10.1;
        if(id==E::Hills&&!trim)trim=11.5;
        double target=ref;
        double preview=look>0?look:4.+.39*v;
        V aim=lead(t,r.next,p.flat(),preview);
        if(id==E::Pad||id==E::Skate){
            double radius=id==E::Pad?50.:32.;
            V origin=id==E::Pad?V{300,650}:V{788,92};
            aim=origin+heading(angle(p-origin)+(id==E::Pad?1:-1)*preview/radius)*radius;
        }
        if(id==E::Elk||id==E::SnowElk||id==E::ReverseSlalom||id==E::Weave||id==E::Freight||id==E::Gravel){
            preview=look>0?look:4.7+.17*v;
            double sign=id==E::ReverseSlalom?-1.:1.;
            double x=p.x+sign*preview;
            aim={x,t.spawn.p.y};
            V last=t.spawn.p;
            for(auto& gate:t.route){
                if((x-gate.at.x)*sign<=0.){
                    aim.y=mix(last.y,gate.at.y,(1.-cos(pi*sat((x-last.x)/(gate.at.x-last.x))))*.5);
                    break;
                }
                last=gate.at;
                aim.y=last.y;
            }
        }
        if(id==E::Surface||id==E::Ride||id==E::Hills){
            bool wet=id==E::Surface;
            double turn=(id==E::Hills?(trim?trim:10.):wet?10.5:13.);
            if(wet&&p.x>615&&abs(p.y-270.)<45.)turn=6.9;
            for(int j=r.next;j<min(r.next+7,int(t.route.size()));++j){
                auto& g=t.route[j];
                if(abs(g.axis.y)<.04)continue;
                double d=max(0.,gap(g.at,p)-20.);
                target=min(target,sqrt(sq(turn)+2.*d*(wet?1.3:3.)));
            }
            if(abs(r.target().axis.y)>.04)target=min(target,turn);
            if(wet&&p.y>249&&p.y<290&&p.x<330)target=min(target,10.);
        }
        if(id==E::Park){
            double diff=p.x-(1711.1+trim);
            if(stage==0){
                aim={p.x-preview,302.};
                target=min(ref,sqrt(max(0.,6.*diff)));
                if(diff<.12||(v<.3&&p.x<1712.)){
                    if(v<.12){game.changeGear(-1);stage=1;}
                    return {0,0,.65,0,true};
                }
            }
            if(stage){
                double yaw=wrap(angle(a.body.r.a)-pi*.5);
                if(yaw>.04)stage=1;else stage=2;
                double steer=stage==1?.86:clamp(yaw-.31*(p.x-1716.),-.61,.61);
                double near=p.y-(289.-spec::base*.5);
                target=min(2.2,sqrt(max(0.,3.2*near)));
                if(near<.12)return {0,0,.58,0,true};
                return {steer,sat(.115+.4*(target-v)),sat(.15*(v-target-.28)),0,true};
            }
        }
        if(t.rule==Rule::Stop||t.rule==Rule::Pedal){
            double d=-r.along(c.frame()*V{spec::nose,0,0});
            target=min(target,sqrt(max(0.,(t.rule==Rule::Pedal?3.5:(trim?trim:7.))*(d+(t.rule==Rule::Pedal?.15:-.59)))));
        }
        if(id==E::Pole)aim.y=r.target().at.y;
        V local=c.frame().local(aim+Z*p.z);
        double curvature=2.*local.y/max(4.,norm2(local.flat()));
        double steer=clamp(std::atan((spec::base+.0029*v*v)*curvature)/.54,-1.,1.);
        double pedal=sat(.115+.30*(target-v));
        double brake=sat(.16*(v-target-.28));
        if(t.rule==Rule::Stop||t.rule==Rule::Pedal){
            if(target<.9){pedal=0.;brake=.55;}
            if(t.rule==Rule::Pedal)brake=0.;
        }
        if(id==E::Leap||id==E::Needle||id==E::Ice||id==E::Snow){pedal=1.;brake=0.;}
        if(game.onDay()&&id==E::Snow&&a.v.x<=6.)pedal=.30;
        if(id==E::Slide||id==E::Link){
            double freq=look?look:.22;
            double phase=freq*2.*pi*wall;
            double swing=trim?trim:.58;
            double center=clamp(-a.v.y*.36-(p.y-t.spawn.p.y)*.065,-.36,.36);
            double diff=wrap(swing*sin(phase)+center-angle(a.body.r.a));
            steer=clamp(2.2*diff-.7*a.w.z,-.94,.94);
            pedal=sat(.122+(ref-v)*.055);brake=0.;
            if(id==E::Link){
                double yaw=angle(a.body.r.a),spin=a.w.z;
                double predicted=yaw+spin*.42;
                double caution=smooth(.41,.78,abs(predicted));
                steer=clamp(2.2*diff-.7*spin-caution*1.1*predicted,-.94,.94);
                pedal=sat(.132+(ref-norm(a.v))*.092)*(1.-.75*caution);
            }
        }
        return {steer,pedal,brake,0,true};
    }
};
} // namespace pg::series::example
