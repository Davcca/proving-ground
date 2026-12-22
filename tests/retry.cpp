#include "lane_driver.hpp"
#include "works_driver.hpp"
#include "apron_driver.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace pg;
namespace {
namespace b=pg::builder;
void require(bool ok,std::string why){if(!ok)throw std::runtime_error(why);}
bool equal(const Progress& a,const Progress& b){
    auto& x=a.field;
    auto& y=b.field;
    return a.running==b.running&&a.peak==b.peak&&a.distance==b.distance&&
        a.ticks==b.ticks&&a.t100==b.t100&&a.last==b.last&&
        x.longest==y.longest&&x.peakLoad==y.peakLoad&&x.flightTicks==y.flightTicks&&
        x.liftTicks==y.liftTicks&&x.twoTicks==y.twoTicks&&x.peakBank==y.peakBank;
}
bool equal(const b::Pass& a,const b::Pass& b){
    return a.state==b.state&&a.section==b.section&&a.position==b.position&&a.total==b.total&&a.at==b.at&&a.tally==b.tally;
}
std::string bytes(fs::path p){
    std::ifstream in(p,std::ios::binary);
    return {std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>()};
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/retry";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        auto ptr=std::make_unique<Game>();auto& g=*ptr;
        auto seek=std::make_unique<Car>();
        int exact=0,samples=0,runs=0,trails=0;
        out<<"# Free drive practice\n\n"
             "Each row uses the actual control history. Starting from the selected state, the test first changes the pedals, "
             "then restarts at the point and replays the original commands up to the end of the drive.\n\n"
             "| Drive | Point, s | Speed, km/h | Inputs after point | Trail samples | Result |\n"
             "|---|---:|---:|---:|---:|---|\n"<<std::fixed<<std::setprecision(3);
        auto exercise=[&](const char* title,int n,auto input,std::vector<int> points){
            auto diary=std::make_unique<Game>();
            std::vector<std::pair<Progress,b::Pass>> gauges;
            for(int t=0;t<n;t++){
                for(auto k:points)if(k==t)gauges.emplace_back(g.progress,g.passage);
                g.tick(input(g,t));
            }
            require(g.run.size()==n&&g.canRetry(),"Wrong test or unusable drive");
            ++runs;
            auto last=g.car.hash();
            auto progress=g.progress;
            auto lane=g.passage;
            auto round=g.round.active(),works=g.crossing.active();
            auto best=g.arcade.best;
            auto src=g.choices();
            auto original=dir/"parked.pgr";
            require(g.run.save(original),"parked file");
            auto baseline=bytes(original);
            require(diary->loadSlot(original)&&diary->car.hash()==last,"cold load");
            require(equal(diary->progress,progress)&&equal(diary->passage,lane),"cold history");
            std::atomic<int> wanted(-1);
            require(!src.solve(-1)&&!src.solve(n)&&!src.solve(n-1,&wanted),"invalid or superseded selection");
            int j=0;
            for(int k:points){
                auto& [report,traversal]=gauges.at(j++);
                auto point=src.solve(k);
                auto again=diary->choices().solve(k);
                require(point&&again,"missing checkpoint");
                g.run.seek(*seek,k);
                auto hash=seek->hash();
                require(hash==point->car.hash()&&hash==again->car.hash()&&point->prefix.size()==k,
                    "mismatch with authoritative state");
                require(equal(point->mark.progress,report)&&equal(again->mark.progress,report)&&
                    equal(point->mark.passage,traversal)&&equal(again->mark.passage,traversal),"meter history");
                require(g.setRetry(point)&&g.match.staged&&g.retry&&!g.canRetry()&&
                    !g.crossing.active()&&!g.round.active()&&!g.stunt.active(),"set point and suppress scores");
                require(g.savedTick()==k&&g.car.hash()==hash&&
                    equal(g.progress,report)&&equal(g.passage,traversal),"initial reading");
                require(g.run.trails().empty()||g.run.trails().back().tick<=g.car.state.tick,"future trail");
                g.response.triggerFloor=.14;
                for(int t=0;t<113;t++)g.tick({-.7,.117,0.,0.,true});
                g.response.triggerFloor=0;
                require(g.car.hash()==hash&&g.run.size()==k&&g.match.staged,"idle pedals changed car");
                g.keepDrive();
                require(g.retry!=nullptr,"lost staged attempt");
                for(int t=0;t<32;t++)g.tick({-.9,0.,1.,0.,true});
                require(!g.match.staged&&g.run.size()==k+32&&g.car.hash()!=hash,"no alternative");
                g.match.drive->seek(*seek,n);
                require(g.match.drive->size()==n&&seek->hash()==last,"parent changed on write");
                g.match.drive->seek(*seek,k);
                g.reset();
                require(g.match.staged&&g.run.size()==k&&g.car.hash()==hash&&g.savedTick()==k,"Y retry");
                g.match.staged=false;
                for(int t=k;t<n;t++)g.advance(src.drive->applied(t));
                require(g.car.hash()==last&&g.run.size()==n,"same input diverged");
                require(equal(g.progress,progress)&&equal(g.passage,lane),"meter diverged");
                require(g.run.trails()==g.match.drive->trails(),"trail discontinuity");
                require(!g.round.active()&&!g.crossing.active()&&g.arcade.best==best,"practice scored");
                for(int t=0;t<n;t++){
                    require(g.run.applied(t)==src.drive->applied(t),"changed key");
                    if(t%73==0)for(int c=0;c<telemetry::Count;c++)
                        require(g.run.channels(t,telemetry::Group(c))==src.drive->channels(t,telemetry::Group(c)),
                            "graph mismatch");
                }
                samples+=n-k;
                trails+=int(g.run.trails().size());
                out<<"| "<<title<<" | "<<k*spec::tick<<" | "<<seek->speed()*3.6<<" | "<<n-k
                   <<" | "<<g.run.trails().size()<<" | Exact |\n";out.flush();
                exact++;
                require(g.run.save(dir/"branch.pgr")&&bytes(dir/"branch.pgr")==baseline,"identical controls changed file");
                require(g.originalDrive()&&!g.retry&&!g.match.drive&&g.canRetry()&&
                    g.car.hash()==last&&g.round.active()==round&&g.crossing.active()==works&&
                    equal(g.progress,progress)&&equal(g.passage,lane),"failed to restore");
                require(g.run.save(dir/"restored.pgr")&&bytes(dir/"restored.pgr")==baseline,"parked file altered");
            }
            auto chosen=src.solve(points.back());
            auto previous=chosen->parent;
            chosen->parent^=1;
            require(!g.setRetry(chosen)&&g.car.hash()==last,"accepted stale parent");
            chosen->parent=previous;
            require(g.setRetry(chosen),"last selection");
            for(int i=0;i<127;i++)g.tick({.31,.86,0,0,true});
            auto changed=g.car.hash();
            g.keepDrive();
            require(!g.match.drive&&!g.retry&&!g.originalDrive()&&g.canRetry()&&g.car.hash()==changed,"keep");
            auto k=points.back();
            auto next=g.choices().solve(k);
            require(next&&next->car.hash()==chosen->car.hash(),"rewind through branch");
            require(g.run.save(dir/"changed.pgr")&&diary->loadSlot(dir/"changed.pgr")&&diary->car.hash()==changed&&
                g.run.trails()==diary->run.trails(),"new branch file reconstruction");
        };
        auto coast=[](Game&,int){return Driver{};};
        g.restart(Mode::Free,Location::Straight);
        exercise("Launch",803,[](Game& car,int t){
            if(t==104)car.flags|=Controls::LeftTurn;
            return Driver{t>=440?.25:0.,t>=44?1.:0.,0,0,true};
        },{0,1,104,249,250,251,500,802});
        g.restart(Mode::Free,Location::Pole,true);
        exercise("Pole",4520,coast,{3867,4366,4367,4398,4501});
        require(g.run.channels(4367,telemetry::Strike)[0]>.15,"no pole hit");
        b::demo::stage(g,b::preset(3));
        exercise("Flight",2011,coast,{808,1175,1221,1267});
        require(g.passage.total.air>0,"did not leave road");
        b::demo::stage(g,b::preset(9));
        auto snow=[](Game& g,int){return b::demo::controls(g,9);};
        for(int i=0;i<4720;++i)g.tick(snow(g,i));
        require(g.repeatBed(),"missing tracks");
        exercise("Second pass on snow",4251,snow,{2207,2500,3219});
        require(g.run.hasRuts(),"no soft ground");
        apron::demo::prepare(g,5);
        exercise("Bowling",3061,[](Game& car,int){return apron::demo::controls(car);},{801,2268});
        works::test::stage(g,3);
        exercise("Piano keys",4831,[](Game& car,int){return works::test::drive(car);},{2117,4103});
        require(g.run.hasDecks(),"no decks");
        g.restart(Mode::Lap,Location::Loop);
        for(int k=0;k<8;++k)g.tick({0,1});
        require(!g.canRetry()&&!g.choices().drive,"retry enabled in timed lap");
        out<<"\n"<<exact<<" points across "<<runs<<" drives. All "<<samples
           <<" original commands reproduced the same end state, derived readings and file bytes. "
           <<trails<<" visible tire trace segments matched. A changed drive also survived an independent file reload in each scene.\n\n"
             "Neutral pedals, stale requests, score isolation, timed lap exclusion, restoring an attempt and selecting a second point after keeping a change passed.\n";
        std::cout<<exact<<" points, "<<samples<<" inputs, "<<trails<<" trail segments, "<<runs<<" drives\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
