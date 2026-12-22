#include "ascent.hpp"
#include "game.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace a=pg::alpine;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
// Inject surveyed observations only here, to isolate timing, interpolation
// at a stop and the energy account from tire and steering transients.
struct Survey {
    a::Trip run;
    a::Log book;
    std::unique_ptr<Car> car=std::make_unique<Car>();
    bool down=false;
    bool advance(double metres,double v=30.,double gap=0.,double energy=0.,double hot=20.){
        auto& c=*car;
        auto& x=c.state;
        auto p=a::pass().at(a::line(0,down)+metres*(down?-1.:1.));
        x.body.r=rz(angle(p.dir*(down?-1.:1.)));
        x.body.p=p.at+left(p.dir)*gap+x.body.r*c.sprung.center;
        x.clock+=spec::tick;x.v=x.body.r.a*v;
        x.wheels[3].brake.rotor=hot;
        x.ev.soc=.56-energy*3.6e6/spec::capacity;
        return run.update(c,book);
    }
    void traverse(double speed,double energy){
        run={};
        car->state.posts={};car->state.shell.contact=0.;
        auto dist=a::distance();
        double entry=-.0313;
        for(int i=0;i<460000;++i){
            double s=entry+speed*i*spec::tick;
            bool write=advance(s,speed,0.,energy*s/dist,20.+90.*s/dist);
            if(s<dist){
                require(!write,"Record posted before finish");
                continue;
            }
            require(run.finished()&&run.cleared==a::sectors,"Missing sector");
            for(int j=0;j<a::sectors;++j){
                auto split=run.card.gates[j];double t=(j+1.)/a::sectors;
                require(abs(split.seconds-dist*t/speed)<.00025,"Sector time drift");
                require(abs(split.adjusted-t*energy)<.00001,"Sector net energy");
                require(abs(split.hot-(20.+90.*t))<.0002,"Hot disc sample");
            }
            require(run.card.valid(),"Bad receipt");
            return;
        }
        throw std::runtime_error("Missed end gate");
    }
};
void score(std::ostream& out,const fs::path& dir){
    Survey s;
    auto& p=s.book.best[0];
    s.traverse(31.3,4.32);
    require(s.run.fastest&&s.run.efficient&&p.valid(0),"First score");
    auto first=p;
    require(s.book.save(dir),"First score save");
    double error=0.;
    for(double d=0.;d<a::distance();d+=.17)
        error=max(error,abs(p.secondsAt(d)-d/31.3));
    require(error<.0007,"Reference trace moved");
    s.traverse(20.,3.31);
    require(!s.run.fastest&&s.run.efficient&&p.trace==first.trace&&p.fast==first.fast,"Independent energy and time records");
    require(abs(s.run.delta-(s.run.seconds-first.fast.elapsed()))<1.e-7,"Difference to best at finish");
    require(s.book.save(dir),"Second score save");
    a::Log read;
    require(read.load(dir)&&read.best==s.book.best,"Lost a split or trace");
    auto second=p;
    s.traverse(19.,3.87);
    require(!s.run.fastest&&!s.run.efficient&&p==second,"Slower run changed best");
    s.down=true;
    s.traverse(25.,-1.11);
    require(s.run.fastest&&s.run.efficient&&s.book.best[1].fast.final().charge< -1.&&p==second,"Direction or recovery");
    s.car->spec.road.weather=Weather::Snow;
    s.traverse(16.,-.1);
    require(s.run.fastest&&s.run.efficient&&!s.book.best[6].fast.elapsed()&&s.book.best[7].fast.elapsed()>500.,"Weather separation");
    out<<"Constant-speed observations isolate the timing calculation. Five runs up and down the pass preserved independent speed, energy, direction and weather records. "
       <<"The largest error between the reference time and analytic motion at 17 cm intervals was "<<error*1000.<<" ms.\n\n";
    auto file=dir/"north-pass-v1.txt";
    std::ofstream(file,std::ios::trunc)<<"damaged\n";
    require(read.load(dir)&&read.best[0]==first,"Did not recover last good card");
    require(s.book.save(dir),"Restore after corruption");
    require(read.load(dir)&&read.best==s.book.best,"Recovered records lost");
    auto m=p;
    m.trace[7]=m.trace[6];require(!m.valid(0),"Non-increasing ghost");
    m=p;m.fast.gates[5].hot=std::numeric_limits<double>::quiet_NaN();
    require(!m.valid(0),"Invalid rotor value");
    m=p;m.efficient.gates.back().adjusted=m.fast.final().adjusted+.3;
    require(!m.valid(0),"Slower record has lower energy");
    out<<"The time trace, crossing speeds, peak temperatures and energy readings survived a save and reload. Corrupting the main file restored the previous fastest run from backup.\n\n";
}
void limits(std::ostream& out){
    Survey s;
    s.advance(-1.);s.advance(6.);
    require(!s.run.active(),"Teleport start");
    s.advance(-.041,12.,4.7);s.advance(.055,12.,4.7);
    require(!s.run.active(),"Shoulder start");
    auto start=[&]{
        s.run={};
        s.car->state.shell.contact=0.;
        s.advance(-.007,12.);
        s.advance(.017,12.);
        require(s.run.running()&&abs(s.run.seconds-.017/12.)<.00015,"Launch instant");
    };
    start();
    s.advance(.04,12.,5.83);require(s.run.result==a::Result::Wide,"Leaving road");
    start();s.advance(80.);require(s.run.result==a::Result::Wide,"Cut across hairpin");
    start();s.car->state.posts.strikes++;s.advance(.116);
    require(s.run.result==a::Result::Contact,"Hitting a post");
    start();s.car->state.shell.contact=8300.;s.advance(.116);
    require(s.run.result==a::Result::Contact,"Hard impact");
    start();for(int k=0;k<200;++k)s.advance(-k*.04);
    require(s.run.result==a::Result::Turned,"Turned back");
    start();s.run.seconds=a::timeout;s.advance(.07);
    require(s.run.result==a::Result::OutOfTime,"Time cap");
    start();s.advance(.066,34.);
    double kwh=.5*(s.car->sprung.kg+4.*spec::wheelMass)*(12.*12.-34.*34.)/3.6e6;
    require(abs(s.run.charge)<1.e-7&&abs(s.run.net-kwh)<1.e-7,"Stored and rolling energy");
    s.car->spec.road.weather=Weather::Frost;
    start();
    for(int k=1;k<=4800;k++)s.advance(k*.04,20.);
    for(int k=1;k<=849;k++)s.advance(192.,0.);
    require(s.run.result==a::Result::Lost&&s.run.farthest&&abs(s.book.best[8].longest-192.)<.01,"No progress on ice");
    require(!s.book.best[0].fast.elapsed()&&s.book.best[8].valid(8),"Failed drive awarded time");
    start();
    for(int k=1;k<=400;k++)s.advance(k*.04,20.);
    s.car->state.posts.strikes++;s.advance(16.04);
    require(!s.run.farthest&&abs(s.book.best[8].longest-192.)<.01,"Partial replaced farther progress");
    out<<"Teleporting, missing the start, leaving the shoulders, cutting between bends, striking a reflector, crashing, turning back and timing out produced no finish. "
       <<"The ice test retained a 192 m approach after a shorter attempt. The rolling energy correction matched the change in kinetic energy.\n\n";
}
void drive(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    g.restart(Mode::Free,Location::NorthPass);
    for(int k=0;k<3725;k++)g.tick({0.,.85,0.,0.,true});
    auto snap=g.summit;
    require(snap.running(),"Normal drive did not start");
    g.review(true);g.seek(729);g.review(false);
    require(g.summit.seconds==snap.seconds,"Watching replay advanced the clock");
    auto shot=g.choices().solve(375);
    require(g.setRetry(shot)&&!g.summit.active(),"Practice kept the live clock");
    for(int k=0;k<3500;k++)g.tick({0.,.85,0.,0.,true});
    require(!g.summit.active(),"Practice could score");
    require(g.originalDrive()&&g.summit.seconds==snap.seconds&&g.summit.trace==snap.trace&&g.summit.metres==snap.metres,"Practice damaged the parked run");
    g.tick({0.,.85,0.,0.,true});
    require(abs(g.summit.seconds-snap.seconds-spec::tick)<1.e-8,"Stopped at return from practice");
    g.review(true);g.seek(g.run.size()-1);
    g.resumeFromHere();
    require(!g.summit.active(),"Driving a branch retained the clock");
    g.reset();require(!g.summit.active(),"Reset retained the clock");
    out<<"A free drive started from the lower station and crossed the first line. Watching a replay left the clock intact. "
       <<"Practice held the original attempt, disabled scoring, then returned to within one simulation step. "
       <<"Driving from the replay and resetting each cleared the current timing sheet.\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/ascent";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# North Pass records\n\n";
        score(out,dir);limits(out);drive(out);
        Survey winter;
        for(auto& wheel:winter.car->state.wheels)wheel.brake.rotor=-12.;
        winter.advance(-.025,30.,0.,0.,-7.);
        winter.advance(.035,30.,0.,0.,-6.);
        require(winter.run.running()&&winter.run.hot< -5.,"Subzero disc temperature lost");
        a::Card cold;
        cold.soc=.65;
        for(int i=0;i<a::sectors;++i){
            cold.gates[i].seconds=90.*(i+1);
            cold.gates[i].hot=-10.+i;
        }
        require(cold.valid(),"Rejected a cold sector card");
        cold.gates[1].hot=-11.;
        require(!cold.valid(),"Accepted a falling peak temperature");
        out<<"\nPeak disc temperature can stay below freezing through all six sectors.\n";
        out.close();require(bool(out),"No report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
