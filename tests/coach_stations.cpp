#include "coach.hpp"
#include <iostream>
#include <fstream>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>=2?argv[1]:"results/station-examples";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Gold demonstrations on the test grounds\n\n"
             "Every driver used the regular accelerator, brake and steering inputs. "
             "All runs use a fresh car in clear conditions. A start speed of zero means the car started from rest. "
             "The reference time is the first object or timing line on the Apron, the first crown on High Loop and the first load above 1 N on the leading deck at The Works.\n\n"
             "| Test | Start in km/h | Aim in degrees | Reference in s | End in s | Cues | Gold result |\n"
             "|---|---:|---:|---:|---:|---:|---:|\n";
        std::atomic<bool> cancel=false;
        auto inspect=std::make_unique<Car>();
        auto staged=std::make_unique<Game>();
        int total=0,markers=0;
        for(int i=coach::apronBase;i<coach::count;++i){
            auto begin=coach::exampleStart(i);
            begin.stage(*staged);
            require(coach::stationId(begin.loc)==i,"Incorrect station");
            auto title=std::string(start(begin.loc).label);
            int snapshots=0,mark=0,verified=0,length=0;
            auto emit=[&](const Game& example,coach::Notes&& notes){
                const auto& r=example.run;
                require(r.size()>length&&notes.id==i&&r.initial()==staged->car.state,"Incorrect example start or range");
                length=r.size();
                if(notes.sync>0){
                    require(notes.sync<=length&&(!mark||notes.sync==mark),"Event reference moved");
                    mark=notes.sync;
                }
                if(!notes.complete()){
                    require(!notes.result.ended&&!notes.follow(*staged),"Partial recording eligible");
                    ++snapshots;
                    return;
                }
                const auto& n=notes.cues;
                require(mark>0&&n.size()>=3&&n.front().tick==0&&n.back().tick==length,"Missing cues");
                using A=coach::Action;
                bool synced=false;
                int t=-1;
                for(auto& q:n){
                    require(q.tick>t&&q.tick<=length&&notes.near(q.tick)>=0,"Unordered cue");
                    t=q.tick;
                    if(q.tick==mark)synced=true;
                    if(q.action==A::Crown){
                        r.seek(*inspect,t);
                        require(inspect->state.body.r.c.z<-.85,"Not at crown");
                    }
                    if(q.action==A::Deck){
                        int j=tilt::first[works::index(begin.loc)]+int(q.amount)-1;
                        r.seek(*inspect,t);
                        require(inspect->state.bridges.at[j].load>1.,"No deck load");
                    }
                }
                require(synced,"Missing sync cue");
                r.seek(*inspect,length);
                require(inspect->state==example.car.state&&notes.finishHash==example.car.hash(),"Finish differs");
                require(r.verify()==-1,"Replay hash");
                require(!notes.follow(*staged)&&staged->guide.empty(),"Free drive received challenge scoring");
                ++verified;
                total+=length;markers+=int(n.size());
                out<<"| "<<title<<" | "<<norm(r.initial().v)*3.6<<" | "<<begin.aim*.25
                   <<" | "<<mark*spec::tick<<" | "<<length*spec::tick<<" | "<<n.size()
                   <<" | "<<notes.result.value<<" |\n";
                out.flush();
            };
            std::cerr<<title<<'\n';
            require(coach::drive(i,cancel,emit),"Gold run failed, "+title);
            require(snapshots>0&&verified==1,"Missing or duplicate finish");
        }
        bool called=false;
        auto reject=[&](const Game&,coach::Notes&&){called=true;};
        require(!coach::drive(-1,cancel,reject)&&!coach::drive(coach::count,cancel,reject)&&!called,"Invalid ID launched");
        int seen=0;
        require(!coach::drive(coach::loopBase+4,cancel,[&](const Game&,coach::Notes&& notes){
            require(!notes.complete(),"Completed after cancellation");
            ++seen;cancel=true;
        })&&seen==1,"Cancellation");
        out<<"\nAll 16 scored tests produced verified gold replays. Checked "<<total<<" inputs and "<<markers
           <<" cues. Every replay kept the exact reference tick and ended in the original full vehicle state. Cancelling during Return ticket stopped at the first preview.\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
