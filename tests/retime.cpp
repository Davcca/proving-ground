#include "lane_driver.hpp"
#include "slide.hpp"
#include "variation.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>

using namespace pg;
namespace v=pg::variation;
namespace b=pg::builder;
using R=v::StudyResult;
namespace {
void require(bool condition,const char* why){if(!condition)throw std::runtime_error(why);}

struct Test {
    Game g;
    v::Source source;
    Recording alt;
    library::Progress progress;
    R result{};
    int shifts=0,commands=0,unchanged=0;
    void read(){source.read(g.run,g.label());}
    void invalid(v::Factor f,double value){
        require(v::run(source,{f,value},g.run,alt,result,progress)==v::Status::Unavailable,"Invalid timing accepted");
    }
    void run(v::Factor f,int ms){
        auto original=g.car.hash();
        auto& recording=g.run;
        int n=recording.size(),first=source.timingFrom;
        require(v::run(source,{f,double(ms)},recording,alt,result,progress)==v::Status::Ready,"Could not retime");
        require(g.car.hash()==original&&result.original==original,"Changed the driver");
        require(n==alt.size()&&progress.done==n&&result.ticks==n,"Changed duration");
        require(result.focus.group==telemetry::Input,"Missing comparison of driver commands");
        if(ms==0)require(result.modified==original&&!result.separation&&!result.focus.difference,"Zero delay diverged");
        int begin=-1,last=-1,changed=0;
        for(int i=0;i<n;++i){
            auto u=recording.applied(i);
            auto copy=u;
            if(i>=first){
                auto from=recording.applied(std::clamp(i-ms/2,first,n-1));
                if(f==v::SteerTime)copy.steer=from.steer;
                if(f==v::PedalTime){copy.power=from.power;copy.brake=from.brake;}
            }
            if(copy!=u){
                if(begin<0)begin=i;
                last=i;changed++;
            }
            require(copy==alt.applied(i),"Wrong input, gear, flag or event");
        }
        require(begin==result.firstChanged&&last==result.lastChanged&&changed==result.movedSamples,"Timing window endpoints");
        if(ms){
            require(changed>0&&begin>=first,"No movement after retiming");
            auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
            recording.seek(*a,begin);alt.seek(*b,begin);
            require(a->hash()==b->hash(),"Initial state or a command before the first change diverged");
            ++unchanged;
        }
        commands+=n;++shifts;
    }
};
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/retime";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        auto test=std::make_unique<Test>();
        auto& t=*test;auto& g=t.g;auto& src=t.source;auto& r=t.result;
        out<<"# Moving a correction in time\n\nThe same 500 Hz steering commands play earlier or later. "
              "Both drives start at the same state and end after the same number of inputs. "
              "For the double, only inputs starting 480 ms before the second kick can move. "
              "An input already held when a plate fires is listed as 0 ms. "
              "A missing correction or recovery is listed as −1.\n\n"
              "| Surface | Change ms | First move ms | Time to save s | Peak heading ° | Lateral error m | Gates | Largest gap m |\n"
              "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n";
        for(int id=0;id<slide::count;++id){
            auto plan=slide::course(id,1);
            b::demo::stage(g,plan);
            slide::Run drive;drive.begin(id);
            while(!drive.finished){
                auto u=b::demo::controls(g,slide::lessons[id].recipe);
                u.power=u.brake=0.;
                g.tick(u);drive.sample(g.car,g.passage);
            }
            t.read();
            auto& m=drive.moves[id==2];
            require(drive.score.value==slide::Score::Quick&&src.available(v::SteerTime)&&!src.available(v::PedalTime),"Lane timing fixture");
            if(id==2)src.timingFrom=int(std::lround((m.impact-.48)/spec::tick));
            for(int offset:{-300,-100,-2,0,2,100,300}){
                t.run(v::SteerTime,offset);
                require(r.a.firstPlate==m.bay&&r.b.firstPlate==m.bay,"Compared the wrong kick");
                require(std::abs(r.a.initialMove*1000-m.delayMS())<1.,"Wrong original steering delay");
                require(std::abs(1000.*(r.b.initialMove-r.a.initialMove)-offset)<1.001,"Wrong steering delay");
                out<<"| "<<slide::lessons[id].name<<" | "<<offset<<" | "<<std::lround(r.b.initialMove*1000.)<<" | "
                   <<r.b.saveTime<<" | "<<r.b.selectedPeak<<" | "<<r.b.selectedOffset<<" | "<<r.b.tally.gates()<<" | "<<r.separation<<" |\n";
                out.flush();
            }
        }
        auto file=dir/"retimed.pgr";
        auto disk=std::make_unique<Recording>();
        require(t.alt.save(file)&&disk->load(file)&&disk->finalHash()==r.modified&&disk->verify()<0,"Retimed archive");
        src.timingFrom=src.lastSteer;
        t.invalid(v::SteerTime,50.);src.timingFrom=-1;t.invalid(v::SteerTime,200.);
        src.timingFrom=src.ticks;t.invalid(v::SteerTime,200.);
        src.timingFrom=0;
        for(double invalid:{std::numeric_limits<double>::quiet_NaN(),1.,-1.,2.01,-502.,501.})t.invalid(v::SteerTime,invalid);
        t.invalid(v::PedalTime,-50.);
        g.restart(Mode::Free,Location::Straight,true,100);
        for(int i=0;i<3200;i++){
            Controls u;u.flags=Controls::Raw|Controls::Coast;
            if(i==460||i==1210)u.flags|=Controls::Hazards;
            if(i==1780)u.flags|=Controls::failure(2);
            if(i==2520)u.flags|=Controls::Trunk;
            u.power=i<60?.07:0.;
            u.brake=i>=650?1.:0.;
            u.park=i>=2850?1.:0.;
            if(i>=3000)u.gear=0;
            g.advance(u);
        }
        t.read();
        require(!src.available(v::SteerTime)&&src.available(v::PedalTime),"Pedal fixture");
        t.invalid(v::SteerTime,100.);
        out<<"\n## Brake timing\n\nAccelerator and service brake move together. The parking brake, gear, lights, puncture and trunk switch keep their scheduled ticks. "
              "Stop distance starts at brake application. Travel is measured from the beginning of the drive.\n\n"
              "| Delay ms | First brake km/h | Braking m | Travel m | Difference m |\n"
              "| ---: | ---: | ---: | ---: | ---: |\n";
        for(int offset:{-500,-100,-2,0,2,100,500}){
            t.run(v::PedalTime,offset);
            require(r.b.stop>0&&r.b.brakeFrom>90.,"Brake telemetry did not follow the applied pedal");
            if(abs(offset)>=100)require((r.b.path-r.a.path)*sign(offset)>2.,"Timing has no effect on travel");
            out<<"| "<<offset<<" | "<<r.b.brakeFrom<<" | "<<r.b.stop<<" | "<<r.b.path<<" | "<<r.b.path-r.a.path<<" |\n";
        }
        out<<"\nChecked "<<t.commands<<" complete input frames across "<<t.shifts<<" paired simulations. "
             <<t.unchanged<<" nonzero changes retained the original car hash immediately before the first edited command. "
               "Zero delay retained the final hash. A double kick saved and opened with the same final state.\n";
        require(out.good(),"Cannot write timing report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
