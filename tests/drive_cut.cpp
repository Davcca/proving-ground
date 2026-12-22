#include "launch.hpp"
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(){
    try{
        auto ptr=std::make_unique<Car>();auto& c=*ptr;
        auto& a=c.state;auto& m=a.shell.impactFrame;
        auto& t=site().trees.back();
        // Allow for the speed lost on the uneven approach. Assert the
        // actual speed of first contact, not just the initial velocity.
        for(auto [offset,kmh]:{std::pair{0.,16.06},{.45,16.14},{.75,16.30},{.9,16.43},{1.,16.54},{-.7,16.15}}){
            c.place((t.p-X*4.9+Y*offset).flat(),0,kmh/3.6);
            for(int i=0;i<470;i++){
                c.step({0.,0.,0.,0.,1,Controls::Coast});
                if(m.hit()&&a.clock>m.contactTime+.38)break;
            }
            require(m.hit()&&m.object==t.object&&abs(m.speed*3.6-15.)<.1,"Missed 15 km/h tree contact");
            require(!m.airbags&&!a.ev.cut&&!a.ev.secondary&&a.shell.crushWork>1000.,"Minor tree strike must leave damage and drive");
            if(offset==0.)require(a.shell.deltaV>5.85,"Did not exercise old rebound trigger");
            if(offset==1.)require(a.wheels[1].damage.broken&&a.wheels[1].damage.shaft,"Expected right steering and shaft damage");
            auto speed=m.speed*3.6;
            double rear=0.;
            for(int i=0;i<110;++i){
                c.step({0.,.42,0.,0.,-1,Controls::Coast});
                rear=max(rear,-a.ev.motor[1].torque);
            }
            std::cout<<"Tree offset "<<offset<<" m, "<<speed<<" km/h, reverse rear torque "<<rear<<" Nm\n";
            require(!a.ev.cut&&rear>1.,"No torque on intact axle");
            if(offset==1.)require(a.ev.motor[0].torque==0.,"Broken shaft transmitting torque");
        }
        for(int i=0;i<int(ImpactCase::Count);i++)for(bool severe:{false,true}){
            Launch test{ImpactCase(i),15.};
            if(severe)test.kmh=test.reference();
            else if(test.kind==ImpactCase::MPDB||test.kind==ImpactCase::AE)continue;
            test.position(c);
            for(int n=0;n<250;n++)c.step(test.neutral);
            require(m.hit()&&a.shell.crushWork>0.,"No body contact in lab");
            if(!severe)require(!a.ev.cut&&!a.ev.secondary&&!m.airbags,"Low speed fixed target disabled drive");
            else{
                require(a.ev.cut&&a.ev.secondary>0.&&a.lighting.signal==Controls::Hazards,"Severe crash response missing");
                if(test.kind==ImpactCase::Rear)require(!m.airbags&&!a.shell.pack,"Missing severe body pulse without deployment");
            }
        }
        c.place({},0,0);a.shell.pack=.8;c.step({});
        require(a.ev.cut&&a.ev.secondary>0.,"Serious pack damage should cut power independently");
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
