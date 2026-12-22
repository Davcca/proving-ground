#pragma once
#include "pilot.hpp"
#include <fstream>
#include <iomanip>

namespace pg::art {
// Native pace checks for rollover, wall, offset wall and pole. Only synthetic controls reach the game and
// no physical controller or microphone is opened. Use the actual window
// and heartbeat callbacks, including device feedback with sound muted.
struct DriveCheck {
    const Location station;
    const int release,steps;
    const double duration;
    explicit DriveCheck(Location at)
        :station(at),release(at==Location::Ditch?1600:0),
         steps(at==Location::Ditch?5000:5500),duration(steps*spec::tick){}
    double elapsed=0.,gap=0.,lag=0.,recovery=0.,start=-1.;
    int services=0,draws=0,deferred=0;
    struct Row {
        double clock,interval,solve,lag;
        int ticks;
        size_t remaining;
        bool timer;
    };
    std::vector<Row> trace;
    static Driver input(bool push){return {0.,push?.47:0.,0.,0.,true};}
    void startCar(Pilot& p){
        trace.reserve(4096);
        p.launch(Mode::Free,station,true);
        p.game.flags=Controls::Raw;
        p.config.view=1;p.config.vibrate=false;p.config.mute=true;
    }
    void advance(Pilot& p,double dt,bool timer){
        if(p.screen!=Screen::Drive)throw std::runtime_error("Window test interrupted");
        services+=timer;
        double end=std::min(duration,elapsed+dt);
        double split=release*spec::tick;
        if(elapsed<split&&end>split){
            p.device=input(true);
            p.tick(split-elapsed,true);
        }
        p.device=input(release&&end<=split);
        p.tick(end-(end>split?std::max(split,elapsed):elapsed),true);
        elapsed=end;
        double debt=elapsed-spec::tick*p.game.run.size();
        gap=std::max(gap,dt);lag=std::max(lag,debt);
        if(!p.commands.empty()&&start<0.)start=elapsed;
        if(p.commands.empty()&&start>=0.){recovery=std::max(recovery,elapsed-start);start=-1.;}
        trace.push_back({elapsed,dt,p.workMS,debt,p.game.run.size(),p.commands.size(),timer});
    }
    bool done(const Pilot& p)const{return elapsed>=duration&&p.commands.empty();}
    bool check(Pilot& p,std::ostream& out,const fs::path& dir){
        auto direct=std::make_unique<Game>();
        direct->restart(Mode::Free,station,true);
        direct->flags=Controls::Raw;
        for(int i=0;i<steps;i++)direct->tick(input(i<release));
        auto& g=p.game;
        auto reference=direct->car.hash(),actual=g.car.hash();
        bool replay=g.run.verify()==-1;
        bool ok=actual==reference&&replay&&g.run.size()==steps&&services>0&&draws>0;
        out<<"# Native drive timing\n\n"<<(ok?"PASS":"FAIL")<<"\n\n"
           <<pg::start(station).label<<". "
           <<(release?"The rolling entry uses 47% throttle for 3.2 s, then coasts for 6.8 s. ":
                       "A rolling entry coasts for the entire 11 seconds. ")
           <<"The app uses the real wall clock and a muted audio callback. Controller input is synthetic.\n\n"
           <<g.run.size()<<" ticks, "<<services<<" updates between draws, "<<draws<<" submissions and "
           <<deferred<<" deferred draws. Maximum interval between updates "<<gap*1000.<<" ms. "
           <<"Maximum time owed at callback entry after processing "<<lag*1000.<<" ms. Longest recovery "
           <<recovery*1000.<<" ms.\n\nFinal state at "<<duration<<" s `"<<std::hex<<actual<<"` and reference `"<<reference
           <<"`. Replay "<<(replay?"matched":"diverged")<<"."<<std::dec<<"\n\n";
        std::ofstream csv(dir/"updates.csv");
        csv<<"arrival_s,interval_ms,physics_ms,remaining_ms,ticks,queued,timer\n"<<std::setprecision(9);
        for(auto& row:trace)csv<<row.clock<<','<<1000.*row.interval<<','<<row.solve<<','<<1000.*row.lag
            <<','<<row.ticks<<','<<row.remaining<<','<<row.timer<<'\n';
        return ok&&bool(csv);
    }
};
}
