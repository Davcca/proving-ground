#include "game.hpp"
#include "variation.hpp"
#include "loop_driver.hpp"
#include <iostream>
#include <iomanip>
#include <fstream>
#include <chrono>
#include <random>
using namespace pg;
namespace {
void require(bool ok,const std::string& msg){
    if(!ok)throw std::runtime_error(msg);
}
void survey(std::ostream& out){
    using namespace arch;
    std::mt19937_64 rng(31043);
    auto rand=[&](){return double(rng()>>11)*0x1p-53;};
    int checked=0;
    double gapError=0.,normalError=0.,range=0.;
    const auto& sec=sections();
    require(abs(sec.front().at.z)<1.e-10&&abs(sec.back().at.z)<1.e-10,"Mouth heights");
    require(sec[180].at.z>57.&&sec[180].at.z<58.,"Crown height");
    require(norm(sec.front().up-Z)+norm(sec.back().up-Z)+norm(sec[180].up+Z)<1.e-9,"Angles");
    for(int k=0;k<count;k++){
        auto a=sec[k],b=sec[k+1];
        for(double dist:{0.,.1,.5,.75,.99}){
            auto s=sample(mix(a.s,b.s,dist));
            require(abs(dot(s.up,s.along))<1.e-10,"Skewed section");
            for(double across:{-3.98,-2.,0.,2.,3.98}){
                for(double h:{.41,.2,0.,-.015,-depth+.01,-depth,-depth-.13}){
                    bool top=h>-.5*depth;
                    V p=s.point(across,h);
                    // The running surface is embedded in the approach at the ends.
                    if(!s.s||s.s==length())continue;
                    SurfacePoint q;
                    require(query(p,.45,q)&&q.face,"Radial projection "+std::to_string(s.s));
                    require(abs(q.offset-across)<1.e-7&&abs(q.s-s.s)<1.e-7,"Projection drift");
                    gapError=max(gapError,abs(q.gap-(top?h:-depth-h)));
                    normalError=max(normalError,norm(q.normal-(top?s.up:-s.up)));
                    ++checked;
                }
            }
            if(s.s==0.)continue;
            for(int side:{-1,1}){
                SurfacePoint q;
                V p=s.point(side*half,-depth*.5);
                require(query(p,.25,q)&&!q.face&&abs(q.gap)<1.e-8&&dot(q.normal,Y)*side>.99,"Edge");
                require(query(p+.15*q.normal,.25,q)&&!q.face&&abs(q.gap-.15)<2.e-5,"Side gap");
                require(query(s.point(side*(half+.10),.12),.3,q)&&!q.face&&q.gap>.15&&q.gap<.158&&dot(q.normal,s.up)>.6,"Corner");
                checked+=3;
            }
        }
        // Both the point and box early-outs must remain conservative
        // after changing basis, including at the XZ crossing.
        for(int j=0;j<90;j++){
            auto s=sample(mix(a.s,b.s,rand()));
            V target=s.point((rand()-.5)*8.,j%2?0.:-depth);
            V world=target+unit({rand()-.5,rand()-.5,rand()-.5})*(rand()*3.8);
            Pose frame{world,rx(rand()*pi)*ry(rand()*pi)*rz(rand()*pi)};
            auto env=cover(world);
            V local=frame.local(target);
            env.localize(frame);
            double radius=.002+.36*rand();
            if(env.outside(local,radius)||!env.nearBox({local,{}},{.31,.1,.1},.01))
                throw std::runtime_error("Missed shell patch at "+std::to_string(s.s));
            ++checked;
        }
    }
    require(gapError<1.e-9&&normalError<1.e-9,"Radial tolerance");
    require(site().passFirst==site().archFirst+32,"Support count");
    for(size_t i=site().archFirst;i<site().passFirst;i++){
        auto& o=site().objects[i];
        require(o.kind==Solid::Girder&&nearestPoint(o.center,o).gap<0.,"Solid support");
        auto& cell=site().nearby(o.center.x,o.center.y);
        require(std::find(cell.begin(),cell.end(),o.id)!=cell.end(),"Unindexed column");
        if(o.half.z>.22){
            V head=o.center+Z*o.half.z;SurfacePoint q;
            require(query(head,1.,q)&&q.face&&dot(q.normal,Z)<0.&&q.gap<0.&&q.height<-.4,"Flush soffit");
            range=max(range,-q.gap);
        }
    }
    out<<"# High Loop\n\nA "<<length()<<" m loop in side projection. The inside of the crown is "
       <<sec[180].at.z<<" m above a level pad. 16 pillars and 16 plinths have solid collision. "
       <<"The deck is 8 m wide and 1.16 m deep.\n\n"
       <<checked<<" checks covered the two faces, exposed edges, rounded distance at corners and rejection of distant body patches. "
       <<"Maximum radial error was "<<std::scientific<<gapError<<" m and maximum normal error was "
       <<normalError<<std::fixed<<std::setprecision(3)<<".\n\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/arch-test";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        survey(out);
        if(argc>2)return 0;
        out.flush();
        auto tmp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        auto owner=std::make_unique<Game>(tmp);
        auto& g=*owner;
        auto load=std::make_unique<Recording>();
        auto replay=std::make_unique<Car>();
        const auto personal=g.setup;
        out<<"## Five gold runs\n\nEach used steering, accelerator and brakes on a physical car at 500 Hz. "
             "All four, Weightless and Crown speed used a rolling launch and no further input. Zero to zero started from rest. "
             "Return ticket includes the turnaround and second pass. Crown speed and load for that run refer to the second pass. "
             "Load is the total force at the four tires divided by the static vehicle weight.\n\n"
             "| Test | Start in km/h | Lift in mm | Crown in km/h | Crown load | Peak load | Result | Seconds |\n"
             "|---|---:|---:|---:|---:|---:|---:|---:|\n";
        for(int i=0;i<loop::count;++i){
            auto loc=loop::location(i);
            int speed=std::array{136,131,164,0,136}[i];
            Suspension kit{Package::Raised,int8_t(i==2?20:0)};
            g.restart(Mode::Free,loc,speed>0,speed,97,0,kit);
            g.reset();
            auto& r=g.stunt;
            require(r.id==i&&r.ticks==0&&!r.done(),"Invalid reset");
            require(g.setup==personal&&g.car.spec.load.kit==kit,"Temporary suspension");
            require(abs(g.car.speed()*3.6-speed)<1.e-3,"Launch speed");
            loop::test::DriverAI robot;
            for(int step=0;step<45001&&!r.done();++step){
                g.tick(robot.drive(g));
                require(g.car.healthy()&&r.id==i,"Instability");
            }
            out<<"| "<<start(loc).label<<" | "<<speed<<" | "<<kit.height()
               <<" | "<<r.topSpeed<<" | "<<r.topLoad<<" | "<<r.peak<<" | "<<r.value
               <<std::array{" medals"," s airborne"," km/h"," m error"," s"}[i]<<" | "<<r.seconds()<<" |\n";
            out.flush();
            require(r.finished()&&r.newBest&&r.persisted&&loop::award(i,r.value)==3,start(loc).label);
            require(!r.scraped&&r.highest>56.,"Clean ascent");
            if(i==0)require(!r.lifted&&r.topLoad>.43&&r.topLoad<.64,"Loaded at top");
            if(i==1)require(r.topLoad==0.&&r.airtime()>.7&&r.airtime()<1.,"Float over the crown");
            if(i==3)require(gap(g.car.state.body.p,loop::stop())<.2,"Park at center");
            if(i==4)require(r.returning&&r.turnClear&&g.car.state.v.x<0.,"Second pass");
            require(g.run.verify()==-1,"Replay hash");
            auto path=tmp/"loop.pgr";
            require(g.run.save(path)&&load->load(path),"Save loop");
            load->seek(*replay,load->size());
            require(replay->state==g.car.state,"Cold state");
            variation::Source src;
            src.read(*load,g.label());
            require(src.fresh&&abs(src.original(variation::EntrySpeed)-speed)<1.e-7,"Match approach");
            auto scores=g.loops.best;
            g.review(true);g.seek(g.run.size()/2);g.resumeFromHere();
            require(!r.active()&&scores==g.loops.best,"No scoring after takeover");
        }
        loop::Book book;
        require(book.load(tmp)&&book.medals()==15&&book.best==g.loops.best,"Medal storage");
        std::ofstream(tmp/"high-loop-v1.txt")<<"bad\n";
        require(book.load(tmp)&&book.medals()==12&&g.loops.save(tmp)&&book.load(tmp)&&book.medals()==15,"Medal recovery");
        out<<"\nAll five recordings played back to the same full state after a disk round trip. "
             "All starts supported a new entry speed experiment. The personal kit remained unchanged. "
             "An interrupted score file recovered 12 medals from the previous copy. A fresh save restored 15.\n";
        fs::remove_all(tmp);
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    return 0;
}
