#include "game.hpp"
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/setup-edits";fs::create_directories(dir);
        auto game=std::make_unique<Game>();auto& g=*game;auto& c=g.car;auto& a=c.state;
        auto work=std::make_unique<Car>();auto& copy=*work;
        g.restart(Mode::Free,Location::Straight,true);
        auto check=[&](const Recording& r,int tick,uint64_t hash){
            r.seek(copy,tick);require(copy.hash()==hash,"Seek did not restore the expected car");
        };
        auto set=[&](Setup next){g.run.adjust(c,c.spec,next);require(c.spec==next,"Wrong setup after edit");};
        auto drive=[&](int count){for(int k=0;k<count;k++)g.advance({.02,.3});};
        Setup s=c.spec;
        s.load.tires.front=Compound::Winter;set(s);
        check(g.run,0,c.hash());
        drive(249);auto first=c.hash();
        g.advance({0.,.3,0.,0.,1,Controls::failure(6)});
        auto saved=g.run.fileSnapshot();auto parked=c.hash();
        auto center=c.hub(0);auto kg=c.sprung.kg;
        s.load.passenger=75;s.load.ballast=80;s.load.kit={Package::Raised,10};
        s.load.tires={Compound::Studded,Compound::Trail};
        set(s);
        require(norm(c.hub(0)-center)<1.e-9&&abs(c.sprung.kg-kg-155)<1.e-8,"Lift or payload moved the hub");
        require(a.wheels[0].kit==s.load.kit&&a.wheels[1].compound==Compound::Studded&&
                a.wheels[3].compound==Compound::Trail&&a.tick==250,"Live wheel state");
        auto boundary=c.hash();check(g.run,250,boundary);check(*saved,250,parked);
        drive(47);
        auto tick=a.tick;auto vel=a.v;auto distance=a.distance;auto& tire=a.wheels[1].tire;
        auto leak=tire.leak;auto temp=tire.gas;auto pressure=tire.kPa;
        s.coldKPa=230;s.initialSOC=.43;s.packC=40;s.load.worn=35;
        s.load.drive.set(Motors::Rear);s.load.drive.set(Clutches::Both);
        s.road.wind.y=-4;s.road.weather=Weather::Rain;s.road.air=s.road.pavement=5;
        set(s);
        require(a.tick==tick&&a.v==vel&&a.distance==distance&&g.run.size()==297,"Drive reset by setup");
        require(leak>0.&&tire.leak==leak&&tire.gas==temp&&tire.kPa<pressure,"Lost leak, temperature or pressure edit");
        require(a.ev.soc==.43&&a.ev.pack==40&&a.ev.motor[0].torque==0.&&
                tire.band[0].depth==s.load.tread(),"Charge, temperature, motor or wear not live");
        auto changed=c.hash();
        drive(245);set(Setup{});auto end=c.hash();auto n=g.run.size();
        require(n==542&&g.run.verify()==-1,"Edited recording diverged");
        check(g.run,249,first);check(g.run,250,boundary);check(g.run,297,changed);check(g.run,n,end);
        auto card=g.run.preview(g.label());auto path=dir/"adjusted.pgr";
        auto r=std::make_unique<Recording>();
        require(g.run.save(path,&card)&&library::describe(path,true).good()&&r->load(path),"Save or restore");
        require(r->verify()==-1&&r->finalHash()==end,"Drive did not reproduce after loading");
        check(*r,249,first);check(*r,250,boundary);check(*r,297,changed);check(*r,n,end);
        auto clip=r->clipTail(50)();
        require(clip->size()==292&&clip->verify()==-1,"Wrong clip start");
        check(*clip,0,boundary);check(*clip,47,changed);check(*clip,292,end);
        r->window(.525,.86,*clip);check(*clip,0,boundary);check(*clip,47,changed);
        r->seek(copy,0);clip->begin(copy);
        for(int i=0;i<n;++i)clip->recordTimed(copy,*r,i,i,Recording::Channel::Pedals);
        require(copy.hash()==end&&clip->verify()==-1,"Replay comparison lost edits");
        for(int k:{120,250,297,501}){
            auto point=g.choices().solve(k);r->seek(copy,k);
            require(point&&g.setRetry(point)&&c.hash()==copy.hash(),"Retry at an earlier setup failed");
            require(g.originalDrive()&&c.hash()==end,"Retry did not restore the original drive");
        }
        fs::resize_file(path,fs::file_size(path)-1);
        require(!library::describe(path,true).good()&&!r->load(path)&&r->finalHash()==end,"Accepted a truncated edit");
        std::cout<<"Live edits at tick zero, a checkpoint, mid-block and the final tick, replay, save, clip and retry passed.\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
