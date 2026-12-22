#include "game.hpp"
#include <fstream>
#include <memory>
#include <iostream>
using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/history";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Full replay buffer\n\n";
        auto ptr=std::make_unique<Game>();auto& g=*ptr;
        g.restart(Mode::Free,Location::Straight);
        auto& run=g.run;
        constexpr int count=450567,skip=750;
        uint64_t first=0;
        for(int k=0;k<count;k++){
            if(k==skip)first=g.car.hash();
            Controls u{};
            u.flags=Controls::Raw;
            u.power=k<1290?1.:0.;u.brake=k>=1290&&k<2420?1.:0.;
            u.steer=k<4500?.2*sin(k*.005):0.;
            g.advance(u);
        }
        auto end=g.car.hash();
        require(run.size()+run.offset()==count&&run.offset()==skip,"Oldest half-second blocks");
        run.seek(g.replay,0);
        require(g.replay.hash()==first,"New starting checkpoint after wrapping");
        out<<"The 450,567-step drive accelerated, braked and waited in auto hold. The retained interval begins at step "
           <<skip<<" and lasts "<<run.size()*spec::tick<<" seconds.\n\n";
        auto check=[&](){
            for(int i=0;i<=200;i++){
                int tick=i*run.size()/200;run.seek(g.replay,tick);
                auto data=telemetry::measure(g.replay.state);
                if(tick%25==0||tick==run.size()){
                    require(run.poseAt(tick)==sample(g.replay),"Inconsistent ghost sample");
                    require(abs(run.speedAt(tick)-norm(g.replay.state.v))<1.e-5,"Sideways and vertical speed");
                }
                for(int j=0;j<telemetry::Count;j++)require(data[j]==run.channels(tick,telemetry::Group(j)),"Stale graph values");
            }
            require(g.replay.hash()==end,"Changed final state");
        };
        check();
        {
            auto saved=g.choices();
            auto head=saved.solve(0);
            auto firstIndex=run.offset();
            auto last=run.size()-1;
            require(head&&head->car.hash()==first&&g.setRetry(head)&&g.savedTick()==0&&
                    g.run.offset()==firstIndex&&g.run.size()==0,"Wrapped start retry");
            for(int i=0;i<30;i++)g.tick({.4,.8});
            require(g.originalDrive()&&g.car.hash()==end,"Wrapped start return");
            auto point=saved.solve(last);
            require(point&&g.setRetry(point)&&g.savedTick()==last&&
                    g.run.offset()==skip&&g.run.size()==last,"Wrapped tail retry");
            g.match.staged=false;
            g.advance(saved.drive->applied(last));
            require(g.car.hash()==end&&g.run.trails()==g.match.drive->trails(),"Last tick");
            for(int i=0;i<500;i++)g.advance({});
            require(g.run.offset()==skip+500&&g.savedTick()==last+501,"Wrapped tail grew");
            require(g.originalDrive()&&g.car.hash()==end&&run.offset()==skip&&run.size()==count-skip,
                    "Parked wrapped drive");
            out<<"Practice at both ends of the retained interval restored the original drive. "
                 "The saved ghost kept its clock after two more half-second blocks rolled out.\n\n";
        }
        auto path=dir/"history.pgr";
        require(run.save(path),"Full drive save");
        auto marks=run.trails();
        out<<"The "<<fs::file_size(path)<<"-byte recording contains the starting state and the retained inputs. "
              "Loading rebuilt checkpoints, contact history and graph data.\n\n";
        require(run.load(path)&&run.finalHash()==end&&run.size()==count-skip,"Full drive restore");
        check();run.seek(g.replay,0);
        require(marks==run.trails(),"Different fingerprints after wrapping");
        require(g.replay.hash()==first,"Starting state did not survive reloading");
        out<<"- Both endpoints match the original simulation. All "<<int(telemetry::Count)*4
           <<" values at 201 cursor positions agree with the live car state before and after reload.\n"
           <<"- Contact samples before and after reload were "<<marks.size()<<" and "<<run.trails().size()<<".\n";
        std::cout<<"Replay ring passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
