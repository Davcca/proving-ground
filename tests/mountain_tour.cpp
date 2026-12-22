#include "game.hpp"
#include "timber.hpp"
#include "weather.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace r=pg::rally;
namespace {
void require(bool test,const char* why){if(!test)throw std::runtime_error(why);}
double length(const r::Race& q){return q.trail()?timber::distance():alpine::distance();}
void drive(const std::shared_ptr<const r::Pace>& pace,Game& g,const fs::path& inputs,std::ostream& out){
    auto r=pace->race;
    auto& goal=pace->target;
    auto file=inputs/((r.trail()?"t":"n")+std::to_string(r.index()))/"tour.pgr";
    Recording tape;
    require(tape.load(file)&&tape.offset()==0,"No intact reference drive");
    auto& clock=r.trail()?g.gravel:g.summit;
    int samples=0;
    double side=0.,speed=0.,late=0.;
    for(int k=0;k<tape.size();k++){
        g.advance(tape.applied(k));
        if(clock.running()&&k%20==0){
            auto a=g.opponent();
            require(a&&a->official,"Racing the wrong target");
            auto car=a->view();
            require(car.has_value(),"Missing reference during timed segment");
            auto position=g.car.frame().p;
            side=max(side,norm(car->car.pose.p-position));
            speed=max(speed,abs(car->car.velocity-g.car.speed()));
            late=max(late,abs(g.stage.delta));samples++;
        }
    }
    out<<"| "<<r::code[r.row()]<<" | "<<weather::name(r.sky())<<" | "<<tape.size()
       <<" | "<<samples<<" | "<<side*1000.<<" | "<<speed*3.6<<" | "<<late
       <<" | "<<clock.seconds<<" | "<<clock.net<<" | "<<g.car.hash()<<" |\n"<<std::flush;
    require(samples>5000&&g.car.hash()==tape.finalHash(),"Different car at the finish");
    require(g.stage.ended&&g.stage.stored&&clock.finished()&&g.stage.won==7&&g.stage.firsts==7,
            "Did not earn all three goals");
    require(clock.card==goal.fast&&clock.trace==goal.trace,"Different sector time, energy or trace");
    require(side<.025&&speed<.4&&abs(g.stage.delta)<1.e-8,"Missed visual target");
}
struct Starts {
    int count=0,location=0,sector=0,high=0;
    double force=0.,body=0.,flight=0.,peak=0.,early=0.,lightest=1.e7;
    void run(Game& g,std::shared_ptr<const r::Pace> pace){
        for(int i=0;i<alpine::sectors;i++){
            g.startStage(pace,i);
            auto first=g.car.hash();
            require(g.stage.practice==i&&!g.opponent()&&g.car.speed()<=80./3.6+.0001,"Bad practice");
            for(int n=0;n<50;n++)g.tick({});
            require(g.practiceStart()&&!g.run.size()&&g.car.hash()==first,"Moved before launch");
            g.match.staged=false;
            double light=0.;
            for(int step=0;step<250;step++){
                g.tick({});
                double total=0.;
                for(auto& wheel:g.car.state.wheels){
                    total+=wheel.load;
                    if(!step){
                        early=max(early,wheel.load);
                        lightest=min(lightest,wheel.load);
                    }
                    if(wheel.load>force){force=wheel.load;location=pace->race.id;sector=i;high=step;}
                }
                if(total<4.)light+=spec::tick;
                body=max(body,g.car.state.shell.contact);
                peak=max(peak,g.car.damage());
                require(g.car.healthy()&&!g.opponent()&&!g.gravel.active()&&!g.summit.active(),"Clock in practice");
            }
            auto check=std::make_unique<Car>();
            g.run.seek(*check,g.run.size());
            require(g.run.size()==250&&check->hash()==g.car.hash(),"Did not record the correct first pose");
            flight=max(light,flight);
            g.reset();
            require(g.car.hash()==first&&g.stage.practice==i&&g.stage.car==pace,"Did not retry practice point");
            g.tick({0.,1.});
            require(!g.practiceStart()&&g.run.size()==1,"A pedal did not release the car");
            count++;
        }
    }
};
void trials(const std::shared_ptr<const r::Pace>& pace){
    auto q=pace->race;
    auto& goal=pace->target;
    r::Standings local;
    auto& row=local.best[q.id];
    alpine::Trip t;
    t.sky=q.sky();t.trail=q.trail();t.down=q.down();
    auto result=[&](double seconds,double energy){
        r::Attempt a{pace};
        t.card=goal.fast;t.seconds=seconds;t.net=energy;t.cleared=alpine::sectors;
        t.result=alpine::Result::Finish;t.furthest=t.metres=length(q);
        for(auto& gate:t.card.gates)gate.seconds*=seconds/goal.fast.elapsed();
        auto& last=t.card.gates.back();last.seconds=seconds;
        last.charge+=energy-last.adjusted;last.adjusted=energy;
        require(a.update(t,local)&&!a.update(t,local),"Result recorded twice");
        require(row.valid(q.id),"Damaged record");
        return a;
    };
    r::Attempt attempt{pace};
    t.result=alpine::Result::Wide;t.furthest=90.;
    require(attempt.update(t,local)&&!row.earned(goal)&&!row.finishes&&row.furthest==90.,"False finish");
    double sec=goal.fast.elapsed(),work=goal.fast.final().adjusted;
    double deadline=r::deadline(goal);
    auto a=result(deadline+.015,work-1.);
    require(a.won==r::Finish&&a.firsts==r::Finish&&!row.eco,"Missed time cap");
    auto b=result(sec-.2,work+.1);
    require(b.won==(r::Finish|r::Time)&&b.firsts==r::Time,"Time target");
    auto c=result(deadline,work-.1);
    require(c.won==(r::Finish|r::Energy)&&c.firsts==r::Energy,"Energy target or deadline");
    auto d=result(sec,work);
    require(d.won==7&&d.firsts==0&&row.earned(goal)==7&&row.fast<sec&&row.charge<work,
            "Separate records or ties lost");
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/mountain-tour";
        fs::path temp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(temp);
        fs::path file=fs::path("assets")/r::fileName;
        bool whole=argc>2;
        r::Catalogue list;
        require(list.open(file)&&!list.read(-1)&&!list.read(r::count),"Invalid index");
        auto owner=std::make_unique<Game>(temp);
        auto& g=*owner;
        g.setup.initialSOC=.93;g.setup.road.weather=Weather::Rain;g.setup.power=.74;
        g.setup.load.drive.set(Clutches::Front);g.setup.load.ballast=82.;
        auto personal=g.setup;
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Mountain Tour"<<(whole?" complete drives":" targets")<<"\n\n";
        if(whole)out<<"The saved controls were applied again to each event from rest. The ghost position and speed were checked every 40 ms. The time estimate interpolates the 480 intervals between the painted start and finish. The exact six splits and energy totals must match the source, as must the physical state at the finish.\n\n"
             <<"| Road | Sky | 2 ms steps | Ghost checks | Max body mm | Max speed km/h | Max split estimate error s | Time s | Net kWh | Finish hash |\n"
             <<"|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        else out<<"The two performance goals can come from different attempts. Energy includes kinetic energy at both lines. A negative goal requires recovering charge. The allowance for the energy goal is 20% over the recorded pace.\n\n"
             <<"| Road | Sky | Time s | Net kWh | Energy deadline s | Frames | Packed bytes |\n"
             <<"|---|---|---:|---:|---:|---:|---:|\n";
        Starts starts;
        double total=0.;size_t frames=0;
        for(int id=0;id<r::count;id++){
            auto pace=list.read(id);
            if(!pace)throw std::runtime_error("No pace "+std::to_string(id));
            auto r=pace->race;
            g.startStage(pace);
            require(g.setup==personal&&g.loc==r.start()&&g.car.spec==r.setup()&&g.car.state.tick==0&&!g.flying,
                    "Setup or route changed");
            auto first=g.car.hash();
            g.tick({0.,1.});
            g.reset();
            require(g.car.hash()==first&&g.stage.car==pace&&!g.stage.started,"Reset lost the launch");
            trials(pace);
            if(whole)drive(pace,g,argv[2],out);
            else{
                starts.run(g,pace);
                g.startStage(pace);
                auto& b=pace->target;
                out<<"| "<<r::code[r.row()]<<" | "<<weather::name(r.sky())<<" | "<<b.fast.elapsed()
                   <<" | "<<b.fast.final().adjusted<<" | "<<r::deadline(b)<<" | "<<pace->line.frames.size()
                   <<" | "<<list.entries[id].bytes<<" |\n";
            }
            total+=pace->line.duration;frames+=pace->line.frames.size();
            if(whole){
                g.repair();require(g.stage.ended&&g.car.hash()!=first,"Service while moving");
                g.reset();
            }
            g.repair();require(!g.stage.car&&g.setup==personal,"Repair allowed score");
        }
        if(whole){
            r::Standings scores;
            require(scores.load(temp)&&scores.total(list)==60&&scores.best==g.tour.best,"Scores not saved");
        }
        if(!whole){
            out<<"\n"<<starts.count<<" practice starts, each checked for 0.50 s with both pedals released. The first step loaded each tire between "
               <<starts.lightest*.001<<" and "<<starts.early*.001<<" kN. Peak wheel load "
               <<starts.force*.001<<" kN in "<<r::code[starts.location/r::conditions]<<" sector "<<starts.sector+1
               <<" after "<<starts.high*2<<" ms. Peak body contact "<<starts.body*.001<<" kN. Longest free flight "
               <<starts.flight<<" s. Peak damage "<<100.*starts.peak<<"%.\n"<<std::flush;
            require(starts.count==120&&starts.early<7400.&&starts.lightest>1300.&&starts.force<8600.&&starts.body==0.&&starts.flight==0.&&starts.peak<.000001,"Practice start impact");
        }
        auto bad=temp/"bad.pgc";
        fs::copy_file(file,bad);
        fs::resize_file(bad,fs::file_size(file)-1);
        r::Catalogue corrupt;
        require(!corrupt.open(bad),"Accepted a truncated set");
        fs::copy_file(file,bad,fs::copy_options::overwrite_existing);
        require(corrupt.open(bad),"Could not reopen set");
        std::fstream f(bad,std::ios::binary|std::ios::in|std::ios::out);
        auto pos=corrupt.entries[0].position+512;
        f.seekg(pos);auto c=f.get();f.seekp(pos);f.put(char(c^0xff));f.close();
        require(!corrupt.read(0)&&corrupt.read(1),"Corrupt stream not isolated");
        out<<"\n"<<frames<<" poses, "<<total/60.<<" minutes. Each event passed the time tie, energy tie, independent improvements and late arrival checks. "
           <<"Reset restored the correct car. Repair ended the attempt without changing the saved setup.\n\nPASS\n";
        fs::remove_all(temp);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
