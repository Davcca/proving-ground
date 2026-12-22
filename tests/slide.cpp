#include "lane_driver.hpp"
#include "slide.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace b=pg::builder;
using namespace pg::slide;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
std::string reportMove(const Correction& m){
    if(!m.side)return "—";
    constexpr auto side=[](int sign){return sign>0?"L":"R";};
    return std::string(side(m.side))+" / "+(m.first?side(m.first):"—")+" / "+
           (m.first?std::to_string(m.delayMS()):"—")+" ms"+(m.early?" early":"")+(m.slow?" slow":"");
}
void testRecords(const fs::path& dir){
    using S=Score;
    Log log;
    require(!log.award(-1,{S::Held,2.4})&&!log.award(4,{S::Quick,7.})&&
            !log.award(1,{4,2.5})&&!log.award(1,{S::Quick,NAN})&&!log.award(2,{S::Clean,.76})&&
            !log.award(set,{S::Quick,.1}),"Broken personal best accepted");
    require(log.award(1,{S::Held,2.5})&&!log.award(1,{S::Held,3.8})&&log.award(1,{S::Clean,3.9})&&
            log.award(1,{S::Clean,3.7})&&log.save(dir),"Order or save");
    Log prior;
    require(prior.load(dir)&&log.best==prior.best,"Cannot recover personal best");
    require(log.award(set,{S::Quick,9.036})&&log.save(dir),"Cannot save complete set");
    auto file=dir/"slide-school.txt";
    {std::ofstream damage(file);damage<<"PGSLIDE1 00\n3 0.00001\n";}
    require(log.load(dir)&&log.best==prior.best,"Cannot recover the older record");
    require(log.award(set,{S::Clean,10.05})&&log.save(dir),"Cannot repair a damaged log");
    Series series;
    series.begin(1);
    require(!series.add(1,{S::Clean,2.})&&!series.next,"Ice cannot be the first stage of a set");
    series.begin(0);
    require(!series.add(0,{S::Clean,2.})&&series.next==1,"Lost an opening score");
    series.begin(1);
    require(!series.add(1,{})&&!series.next&&!series.total.value,"Failure continued the streak");
    series.begin(0);
    require(!series.add(0,{S::Quick,2.})&&series.next==1,"Cannot retry");
    series.begin(1);
    require(!series.add(1,{S::Held,3.})&&series.next==2,"Cannot continue");
    series.begin(2);
    require(series.add(2,{S::Quick,4.})&&series.next==3&&series.total==Score{S::Held,9.},"Wrong set ranking");
    series.begin(0);
    require(!series.next&&!series.total.value,"Old streak survived restart");
}
void qualify(Run r){
    using S=Score;
    auto expect=[&](int value){
        r.assess();
        require(r.score.value==value,"Inconsistent grade at boundary");
    };
    auto& m=r.moves[0];
    m.when=m.impact+.5;expect(S::Quick);
    m.when=m.impact+.502;expect(S::Clean);
    m.when=m.impact+.303;m.first=-m.side;expect(S::Clean);
    m.first=m.side;m.early=true;expect(S::Clean);
    m.early=false;m.slow=true;expect(S::Clean);
    m.slow=false;expect(S::Quick);
    --r.gates;expect(S::Held);++r.gates;
    r.doubled=true;expect(S::Retry);r.doubled=false;
    r.status=b::Pass::OffLine;expect(S::Retry);r.status=b::Pass::Completed;
    r.moves[r.started-1].recovery=0.;expect(S::Retry);
}
void verify(Game& g,const Run& result,const fs::path& dir){
    fs::path file=dir/"school.pgr";
    require(g.run.save(file),"Could not save practice");
    auto copy=std::make_unique<Game>();
    auto& replay=copy->run;
    Run check;
    check.begin(result.id);
    b::Pass pass;
    auto read=[&](const Car& c,int step){
        if(!step)return;
        pass.tick(c);
        check.sample(c,pass);
    };
    require(replay.load(file,nullptr,nullptr,read),"Cannot reload signed throw");
    require(g.run.size()==replay.size()&&g.car.hash()==replay.finalHash(),"Lost a movement");
    require(check==result,"Input or grade changed after playback");
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/slide";
        fs::create_directories(dir);
        testRecords(dir);
        auto game=std::make_unique<Game>();auto& g=*game;
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Slide school\n\nEvery combination of directions in three exercises with the default car. "
              "The test driver waits at least 300 ms after the rear tires load the plate. "
              "The columns show plate travel direction, first steering input above 6% and time since contact. "
              "Recovery includes the 300 ms hold.\n\n"
              "| Lane | First | Second | Gates | Total recovery s | Grade |\n"
              "| --- | --- | --- | --- | ---: | --- |\n";
        int wins=0,quick=0;
        for(int id=0;id<count;++id){
            const auto& l=lessons[id];
            for(int mask=0;mask<1<<l.kicks;++mask){
                auto plan=course(id,mask);
                require(plan.valid()&&b::Plan::parse(plan.code())==plan,"Unplayable draw");
                b::demo::stage(g,plan);
                Run r;r.begin(id);
                while(!r.finished&&r.ticks<18000){
                    auto u=b::demo::controls(g,l.recipe);
                    u.brake=u.power=0.;
                    g.tick(u);
                    r.sample(g.car,g.passage);
                }
                out<<"| "<<l.name<<" | "<<reportMove(r.moves[0])<<" | "<<reportMove(r.moves[1])<<" | "
                   <<r.gates<<"/"<<r.needed<<" | "<<r.score.seconds<<" | "<<grades[r.score.value]<<" |\n";
                out.flush();
                std::cout<<id<<" "<<mask<<" "<<r.score.value<<" "<<reportMove(r.moves[0])<<" "<<
                    reportMove(r.moves[1])<<" "<<r.gates<<"/"<<r.needed<<std::endl;
                if(r.score.value>=Score::Clean)wins++;
                if(r.score.value==Score::Quick)quick++;
                if(!mask){verify(g,r,dir);qualify(r);}
            }
        }
        out<<"\n"<<wins<<" clean runs, including "<<quick<<" quick runs. Replay checks cover all three surfaces.\n";
        require(wins==8&&quick==8,"A direction could not be caught cleanly");
        int digital=0,gates=0;
        for(int id=0;id<count;++id){
            const auto& l=lessons[id];
            for(int mask=0;mask<1<<l.kicks;++mask){
                b::demo::stage(g,course(id,mask));
                Run r;r.begin(id);
                Driver u;
                double debt=0.;
                for(int i=0;i<17600&&!r.finished;++i){
                    // Simulate A and D, updating only at 40 ms boundaries.
                    // This is a feasibility test, not a human play test.
                    if(i%20==0){
                        double aim=b::demo::controls(g,l.recipe).steer;
                        double before=g.car.state.rack.travel/spec::rackLimit;
                        double step=.04*.244/spec::rackLimit;
                        debt=clamp(.68*debt+aim-before,-.24,.24);
                        double correction=aim-approach(before,0.,step)+.5*debt;
                        u.steer=abs(correction)<.55*step?0.:sign(correction);
                    }
                    g.tick(u);r.sample(g.car,g.passage);
                    require(abs(g.car.state.inputs.steer)==1.||g.car.state.inputs.steer==0.,"Intermediate key input");
                }
                gates+=r.gates;digital+=r.score.value==Score::Quick;
            }
        }
        require(digital==8&&gates==52,"Digital pulse recovery");
        out<<"\nA second driver sent full left, centre or full right at 40 ms intervals. It achieved "
           <<digital<<" Quick runs and "<<gates<<" clean gates. This is a feasibility test with feedback from the simulated rack. "
             "Human timing and controller latency are outside the measurement.\n\n"
             "Boundary checks cover a guess before contact, an incorrect direction, too little entry speed, the 500 ms cutoff, a missed gate, a repeated plate, leaving the lane and a missed save.\n";
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
