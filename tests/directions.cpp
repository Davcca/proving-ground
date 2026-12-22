#include "navigator_driver.hpp"
#include <iomanip>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace pg;
using namespace pg::directions;
namespace fs=std::filesystem;
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/directions";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    using Clock=std::chrono::steady_clock;
    auto elapsed=[](auto t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();};
    int n=int(Location::Count),ok=0,broken=0,blocked=0;
    double near=100.,worst=0.,ratio=0.,longest=0.;
    size_t tested=0;
    auto t0=Clock::now();
    for(int i=0;i<n;++i){
        auto t=Clock::now();
        Location loc=Location(i);
        Field f(loc);
        double ms=elapsed(t);
        std::cout<<start(loc).label<<" "<<ms<<" ms, run in "<<gap(i==int(Location::Descent)?center(Location::DryGrade):f.goal,f.approach)<<"\n";
        for(int j=0;j<n;++j){
            V from=center(Location(j));
            auto t1=Clock::now();auto r=f.trace(from,heading(start(Location(j)).yaw));worst=max(worst,elapsed(t1));
            if(!r.valid()){
                ++blocked;
                if(i==j||blocked<20)std::cerr<<"No line from "<<start(Location(j)).label<<" to "<<start(loc).label<<"\n";
                continue;
            }
            if(gap(r.at(0),f.goal)>.01||gap(r.at(r.length()),from)>.01)throw std::runtime_error("Route skipped an end");
            double small=6.;
            for(size_t k=1;k<r.line.size();k++){
                V a=r.line[k-1],b=r.line[k];
                double length=gap(a,b);
                for(double d=.0;d<length;d+=.75){
                    auto p=mix(a,b,d/length);
                    small=min(small,clearance(p));++tested;
                }
            }
            if(small<1.6){
                ++broken;
                if(broken<10)std::cerr<<"Thin line from "<<start(Location(j)).label<<" to "<<start(loc).label<<" "<<small<<"\n";
            }
            near=min(near,small);
            if(gap(from,f.goal)>100.)ratio=max(ratio,r.length()/gap(from,f.goal));
            longest=max(longest,r.length());++ok;
        }
    }
    out<<"# Directions in free drive\n\n"<<ok<<" routes, "<<blocked<<" missing and "<<broken<<" narrow. "
       <<"Checked "<<tested<<" points along them. Smallest clearance "<<near<<" m. Longest route "<<longest<<" m. "
       <<"Maximum detour factor over 100 m "<<ratio<<".\n";
    std::cout<<ok<<" good, "<<blocked<<" missing, "<<broken<<" thin. "<<near<<" m. "<<ratio<<"x. Max trace "
             <<worst<<" ms, elapsed "<<elapsed(t0)<<" ms\n";
    using L=Location;
    auto examples=std::vector<std::pair<L,L>>{
        {L::Loop,L::IceGrade},{L::Straight,L::Loop},{L::Flight,L::Pole},
        {L::Pits,L::Width},{L::DryGrade,L::Descent},{L::Descent,L::Loop},{L::ShaleGrade,L::IceGrade},
        {L::Ruts,L::Ford},{L::Pad,L::Bowl},
        {L::Loop,L::Garden},{L::Articulation,L::Ramp},{L::Ice,L::Wet},
        {L::Loop,L::AllFour},{L::Width,L::Keys},{L::Pole,L::Custom},
        {L::Bump,L::Cross},{L::Pad,L::Descent},{L::Basin,L::Chain},
        {L::Bowl,L::WetGrade},{L::Loop,L::Pad},{L::Loop,L::Pits},
        {L::Pole,L::Wall},{L::Custom,L::Weave},
        {L::SnowGrade,L::Descent},{L::IceGrade,L::Descent},
        {L::Ford,L::Descent},{L::Bowl,L::Descent},{L::Garden,L::Descent}
    };
    bool tour=argc>2&&std::string(argv[2])=="--tour";
    bool matrix=argc>2&&std::string(argv[2])=="--matrix";
    bool replay=argc>2&&std::string(argv[2])=="--pair";
    if(!tour)examples.resize(7);
    if(tour){
        for(int i=1;i<n;++i){
            auto next=std::pair{L::Loop,L(i)};
            if(std::find(examples.begin(),examples.end(),next)==examples.end())examples.push_back(next);
        }
    }
    if(matrix){
        int begin=argc>=4?std::clamp(std::atoi(argv[3]),0,n):0;
        int end=argc>=5?std::clamp(std::atoi(argv[4]),begin,n):n;
        examples.clear();
        for(int i=begin;i<end;++i)for(int j=0;j<n;++j)
            if(gap(center(L(j)),center(L(i)))>1.)examples.emplace_back(L(j),L(i));
    }else if(replay){
        examples.clear();
        for(int i=3;i+1<argc;i+=2)
            examples.emplace_back(L(std::clamp(std::atoi(argv[i]),0,n-1)),L(std::clamp(std::atoi(argv[i+1]),0,n-1)));
    }else if(argc>3){
        examples.clear();
        if(std::string(argv[2])=="--from"){
            for(int i=3;i<argc;++i){
                auto source=L(std::clamp(std::atoi(argv[i]),0,n-1));
                for(int j=0;j<n;++j)if(gap(center(source),center(L(j)))>1.)examples.emplace_back(source,L(j));
            }
        }else for(int i=3;i<argc;++i)examples.emplace_back(L::Loop,L(std::clamp(std::atoi(argv[i]),1,n-1)));
    }
    out<<"\n## Driving the line\n\nA test driver reads the route, road surface, position, heading and speed at each 2 ms solve. Each run uses clear weather. It turns the steering wheel and applies the two pedals. "
          "Each trip starts at rest with an intact car and ends inside 95 cm of the destination. Moving a prop, registering exterior contact above 100 N, damage above 0.1% or heading error of 22° or more counts as a failure. "
          "The route is advice for Free drive. A driver can still go too fast for a corner or hit a displaced obstacle.\n\n"
          "| From | Destination | Route m | Driven m | Time s | Worst miss m | Heading error ° | Result |\n"
          "|---|---|---:|---:|---:|---:|---:|---|\n";
    auto game=std::make_unique<Game>();
    Game& g=*game;auto& car=g.car;
    int bad=0;
    double km=0.,seconds=0.;
    std::ofstream details(dir/"paths.csv");
    details<<"from,to,x,y,speed,steer,throttle,brake,damage,remaining,offset,contact,props\n";
    std::unique_ptr<Field> current;
    for(auto [source,target]:examples){
        if(!current||current->place!=target)current=std::make_unique<Field>(target);
        auto& f=*current;
        auto r=f.trace(center(source),heading(start(source).yaw));
        if(!r.valid()){++bad;continue;}
        g.restart(Mode::Free,source,false);
        double worstGap=0.,driven=0.,last=1.e10,headingError=0.;
        bool saw=false,hit=false;
        for(int k=0;k<110000;k++){
            Pose pose=car.frame();V p=pose*V{1.37,0.,0.};
            auto at=r.nearest(p);
            last=gap(p,f.goal);worstGap=max(worstGap,at.gap);
            headingError=wrap(angle(pose.r.a)-start(target).yaw)/deg;
            if(last<.95&&at.metres<2.){saw=true;break;}
            if(at.metres<.01&&last>11.&&last<20.&&k>100)break;
            auto in=directions::test::follow(car,r);
            if((tour||replay)&&k%25==0)
                details<<int(source)<<','<<int(target)<<','<<p.x<<','<<p.y<<','<<car.speed()<<','<<in.steer<<','
                       <<in.power<<','<<in.brake<<','<<car.damage()<<','<<at.metres<<','<<at.gap<<','
                       <<car.state.shell.contact<<','<<car.state.markers.count<<'\n';
            driven+=abs(car.speed())*spec::tick;
            g.tick(in);
            if(car.state.shell.contact>100.||car.damage()>.001||car.state.markers.count>0){hit=true;break;}
        }
        km+=driven*.001;seconds+=g.run.size()*spec::tick;
        bool passed=saw&&abs(headingError)<22.&&car.healthy();
        auto label=passed?"Pass":hit?"Contact":!saw?"Miss":"Heading";
        if(!passed){
            ++bad;
            V p=car.frame().p;
            std::cerr<<int(source)<<" "<<int(target)<<" :: "<<start(source).label<<" to "<<start(target).label<<": "<<label<<", position "<<p.x<<" "<<p.y<<", gap "<<last<<", miss "<<worstGap
                     <<", heading "<<headingError<<", damage "<<car.damage()<<", contact "<<car.state.shell.contact<<", props "<<car.state.markers.count<<"\n";
            for(auto p:r.line)std::cerr<<p.x<<"/"<<p.y<<" ";
            std::cerr<<"\n";
        }
        out<<"| "<<start(source).label<<" | "<<start(target).label<<" | "<<std::fixed<<std::setprecision(1)<<r.length()
           <<" | "<<driven<<" | "<<std::setprecision(2)<<g.run.size()*spec::tick<<" | "<<worstGap<<" | "<<headingError
           <<" | "<<label<<" |\n"<<std::flush;
    }
    out<<"\n"<<examples.size()-bad<<" of "<<examples.size()<<" arrivals. "<<km<<" km and "<<seconds<<" seconds of simulated driving.\n";
    std::cout<<examples.size()<<" trips, "<<bad<<" failures. "<<km<<" km.\n";
    return blocked||broken||bad||examples.empty();
}
