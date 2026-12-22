#pragma once
#include "game.hpp"
namespace pg::loop::demo {
struct DriverAI {
    double v=139.,pedal=.11,brake=5.75,turn=165.;
    int stage=0;
    Driver drive(Game& g){
        auto& r=g.stunt;auto& c=g.car;
        auto& a=c.state;
        V p=a.body.p;
        double speed=abs(c.speed()),target=v/3.6;
        Driver u;u.analog=true;
        auto pace=[&](double ref){
             u.power=sat(.115+.34*(ref-speed));u.brake=sat(.25*(speed-ref-.22));
        };
        auto look=[&](V point){
            V local=c.frame().local(point+Z*p.z);
            double bend=2.*local.y/max(4.,norm2(local.flat()));
            u.steer=clamp(atan((spec::base+.0029*sq(speed))*bend)/.54,-1.,1.);
        };
        V track=unit(X+Y*arch::pitch),port=left(track);
        double x=dot(p-exit(),track),y=dot(p-exit(),port);
        double ahead=max(4.5,.51*speed);
        if(r.event()==Event::Stop){
            if(r.stage==Stage::Park||r.stage==Stage::Runout){
                V along=unit(X+Y*arch::pitch),center=stop();
                double left=dot(center-p,along);
                look(center+along*max(0.,max(5.,speed*.42)-left));
                pace(sqrt(max(0.,2*brake*(left-.655))));
                if(left<.27){u.power=0.;u.brake=.81;}
            }else if(r.stage==Stage::Approach){
                pace(target);look(arch::start+track*(ahead+dot(p-arch::start,track)));
            }
            else u.power=pedal;
        }
        if(r.event()==Event::Twice&&(r.stage==Stage::Turn||r.returning)){
            double radius=7.65;
            if(x>=turn-2.)stage=max(stage,1);
            if(stage==1&&y<radius&&x<turn+2.)stage=2;
            if(stage==0){
                pace(sqrt(max(26.,2*brake*(turn-x-3.))));
                look(exit()+track*(x+ahead)+port*(radius*2.*smooth(.0,turn-8.,x+ahead)));
            }else if(stage==1){
                double angle=clamp(atan2(x-turn,y-radius),0.,pi)+3.9/radius;
                V q=angle<pi?V{turn+radius*sin(angle),radius*(1.+cos(angle))}:V{turn-(angle-pi)*radius,0.};
                look(exit()+track*q.x+port*q.y);
                pace(5.);
            }else if(r.stage==Stage::Turn||r.stage==Stage::Approach){
                look(exit()+track*(x-ahead));
                pace(target);
            }else u.power=pedal;
        }
        return u;
    }
};
}
