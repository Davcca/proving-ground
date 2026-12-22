#include "game.hpp"
#include "setupfile.hpp"
#include <cstddef>
#include <fstream>
#include <memory>
#include <iostream>
using namespace pg;
namespace {
// Saves from this format already contain the three words, sometimes nonzero.
constexpr size_t frameAt=wire::Configuration::base+offsetof(State,shell)+offsetof(Structure,impactFrame);
static_assert(spec::version!=0x20261230 || (wire::Configuration::base==248 && offsetof(State,markers)==555248 && offsetof(State,bridges)==596408 &&
    frameAt+offsetof(ImpactFrame,reservedHood)==529700 &&
    frameAt+offsetof(ImpactFrame,reservedStrikes)==532388 &&
    wire::Configuration::base+offsetof(State,trolley)+offsetof(Trolley,reservedCenter)==548820));

bool resetAndReplay(const fs::path& path){
    auto car=std::make_unique<Car>();
    car->place({},0.,21.);
    const auto clean=car->hash();
    auto& frame=car->state.shell.impactFrame;
    frame.reservedHood=0x5a5a5a5a;
    frame.reservedStrikes=0xabababab;
    car->state.trolley.reservedCenter=1;
    auto run=std::make_unique<Recording>();
    run->begin(*car);
    for(int k=0;k<270;++k)run->record(*car,{});
    const auto end=car->hash();
    if(!run->save(path))return false;
    car->place({},0.,21.);
    if(car->hash()!=clean||frame.reservedHood||frame.reservedStrikes||car->state.trolley.reservedCenter)return false;
    auto saved=std::make_unique<Recording>();
    if(!saved->load(path)||saved->verify()!=-1)return false;
    saved->seek(*car,saved->size());
    return car->hash()==end && frame.reservedHood==0x5a5a5a5a &&
        frame.reservedStrikes==0xabababab && car->state.trolley.reservedCenter==1;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/playtest";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    bool pass=true;
    auto check=[&](bool ok,const char* text){pass&=ok;out<<(ok?"- PASS  ":"- **FAIL**  ")<<text<<"\n";if(!ok)std::cerr<<text<<"\n";};
    out<<"# Local playtest · P08\n\n## V12 · Playback and restore\n\n";
    check(resetAndReplay(dir/"reserved.pgr"),"Placement clears all replay gaps and old nonzero words survive load and seek");
    Game g(dir);g.restart(Mode::Free,Location::Wall,true);
    Controls u;u.gear=0;std::vector<uint64_t> checkpoint;
    int impact=-1;uint64_t contactHash=0;
    for(int k=0;k<6500;k++){
        if(k>5000)u.brake=1;
        g.advance(u);if(k%125==0)checkpoint.push_back(g.car.hash());
        if(g.car.state.shell.contact>0&&impact<0){impact=k+1;contactHash=g.car.hash();}
    }
    check(impact>0&&g.run.verify()==-1,"Wall strike recorded and verified across keyframes");
    for(int fps:{30,60,120,500}){
        Car c;g.run.seek(c,0);
        int tick=0,div=-1;
        for(int frame=1;tick<g.run.size();frame++){
            int next=std::min(g.run.size(),int(frame*500./fps));
            while(tick<next){
                g.run.play(c,tick);
                if(tick%125==0&&checkpoint[tick/125]!=c.hash()&&div<0)div=tick;
                tick++;
            }
        }
        out<<"\n"<<fps<<" fps · final hash "<<c.hash()<<", first mismatch tick "<<div<<".\n\n";
        check(div<0&&c.hash()==g.car.hash(),"Matches live simulation");
    }
    g.review(true);g.seek(impact);check(g.replay.hash()==contactHash,"Seek during impact");
    g.seek(5110);g.playing=true;for(int k=0;k<1500;k++)g.replayTick();
    check(g.replay.hash()==g.car.hash(),"Seek during braking and resume to end");
    uint64_t saved=g.car.hash();
    check(g.save()&&g.exportData(),"Persist drive and CSV");
    g.reset();check(g.load()&&g.car.hash()==saved,"Load and reconstruct final state");
    auto path=g.saveFile();std::fstream bad(path,std::ios::binary|std::ios::in|std::ios::out);
    bad.seekp(44);bad.put('X');bad.close();
    check(!g.load()&&g.car.hash()==saved,"Corrupt data rejected without mutating live state");
    g.save();
    g.tow();check(g.car.damage()>.9&&g.car.state.ev.cut,"Tow retains damage and cutoff");
    g.repair();check(g.car.damage()==0&&!g.car.state.ev.cut,"Repair restores service");
    out<<"\n## Activities\n\n";
    for(auto m:{Mode::Sprint,Mode::Precision,Mode::Return,Mode::Compare,Mode::Lap}){
        g.restart(m,Location::Loop);
        std::ofstream trace(dir/(std::string(modeName(m))+".csv"));
        trace<<"tick,x,y,s,offset,v_kmh,power,steer,brake,gate,damage\n";
        double error=0;double maxDamage=0;
        for(int n=0;n<500*250&&!g.progress.result.ended;n++){
            Controls in;
            auto p=g.car.frame().p;
            double v=g.car.speed();
            if(m==Mode::Lap){
                auto d=follow(g.car,35);in.steer=d.steer;in.power=d.power;in.brake=d.brake;
            }else if(m==Mode::Compare){in.gear=0;}
            else {
                double y=m==Mode::Return?390:1060;
                V local=g.car.frame().local({p.x+12,y,p.z});
                in.steer=clamp(.083*local.y-.21*g.car.state.w.z,-.5,.5);
                double remaining=m==Mode::Return?1550-p.x:520-spec::nose-p.x;
                double target=m==Mode::Sprint?60.:min(m==Mode::Return?16.:29.,sqrt(max(0.,2*4.2*(remaining-.4))));
                in.power=sat(.106+.236*(target-v));
                in.brake=sat(.24*(v-target)+((target<22&&remaining<140)?.295:0.));
                if(remaining<.7&&m!=Mode::Sprint){in.power=0;in.brake=1;}
            }
            g.advance(in);maxDamage=max(maxDamage,g.car.damage());
            if(n%35==0){
                auto r=site().nearest(p);error=max(error,gap(p,r.p));
                trace<<n<<','<<p.x<<','<<p.y<<','<<r.distance<<','<<gap(p,r.p)<<','<<v*3.6<<','<<in.power<<','<<in.steer<<','<<in.brake<<','<<g.progress.gate<<','<<g.car.damage()<<"\n";
            }
        }
        auto& p=g.progress;
        out<<modeName(m)<<". "<<p.result.message<<" in "<<p.result.seconds<<" s, peak "<<p.peak<<" km/h, score "<<p.result.value<<", max damage "<<maxDamage;
        if(m==Mode::Lap)out<<", route "<<site().length<<" m, max line error "<<error<<" m, gates "<<p.gate;
        out<<".\n\n";
        check(p.result.ended&&p.result.valid,modeName(m));
        if(m==Mode::Lap){
            Ghost ghost;
            check(!g.best.empty()&&ghost.load(dir/("best-"+std::to_string(spec::version)+"-1.pgg"))&&ghost.frames==g.best.frames,"Lap ghost save and playback");
        }
        if(m==Mode::Compare){
            double initial=g.car.damage();g.swapTrial();g.revealComparison();
            check(!g.blind()&&abs(initial-g.car.damage())>.05,"Blind pair changes cars and reveals");
        }
    }
    g.restart(Mode::Lap,Location::Loop);
    // Leave the track on the open side. Full left now strikes the start gantry.
    for(int n=0;n<5300;n++)g.tick({-.84,1});
    check(g.progress.result.ended&&!g.progress.result.valid,"Leaving the circuit invalidates the run");
    out<<"\n## Station starts\n\n";
    for(auto loc:{Location::Ice,Location::Cobbles,Location::Wet,Location::Split}){
        bool rightSurface=true;
        for(bool rolling:{false,true}){
            g.restart(Mode::Free,loc,rolling);
            for(int n=0;n<200;++n){
                g.tick({});
                for(int i=0;i<4;i++){
                    Surface target=loc==Location::Ice?Surface::Ice:loc==Location::Cobbles?Surface::Cobbles:
                        loc==Location::Wet?Surface::Wet:i%2?Surface::Dry:Surface::Polish;
                    rightSurface&=g.car.state.wheels[i].material==target;
                }
            }
        }
        check(rightSurface,(std::string("All four contacts at rest and rolling on ")+start(loc).label).c_str());
    }
    for(int j=0;j<int(Location::Count);j++){
        auto loc=Location(j);g.restart(Mode::Free,loc,true);
        bool healthy=true;
        for(int n=0;n<1200;n++){g.advance({0,0,0,0,0});healthy&=g.car.healthy();}
        check(healthy&&g.car.state.tick==1200,start(loc).label);
    }
    out<<"\n"<<(pass?"PASS":"FAIL")<<"\n";
    return !pass;
}
