#include "game.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::alpine;
namespace {
void require(bool test,const char* why){if(!test)throw std::runtime_error(why);}
struct True {
    double seconds;
    PoseSample pose;
};
struct Errors {
    double sum=0.,peak=0.;
    size_t probes=0;
    void add(double d){sum+=d*d;peak=max(abs(d),peak);probes++;}
    double rms()const{return sqrt(sum/max(size_t(1),probes));}
};
}
int main(int argc,char** argv){
    try{
        if(argc!=4)throw std::runtime_error("rival-tour output 0=north/1=timber recording");
        fs::path dir=argv[1];
        fs::create_directories(dir);
        bool trail=bool(std::stoi(argv[2]));
        auto owner=std::make_unique<Game>();
        auto& g=*owner;
        auto& clock=trail?g.gravel:g.summit;
        auto& book=trail?g.forest:g.mountains;
        auto& race=trail?g.dirt:g.tarmac;
        Recording drive;
        std::vector<True> reference;
        reference.reserve(300000);
        uint64_t hash=0;
        auto observe=[&](const Car& c,int){
            race.update(c,clock,book,trail,dir);
            if(clock.running())reference.push_back({clock.seconds,sample(c)});
            if(clock.finished()&&!hash)hash=c.hash();
        };
        require(drive.load(argv[3],nullptr,nullptr,observe),"Drive failed verification");
        require(clock.finished()&&clock.fastest&&clock.persisted,"No complete drive");
        require(race.stored,"Could not record line");
        int id=board(clock.sky,clock.down);
        Log disk;
        require(disk.load(dir,trail)&&book.best==disk.best,"Inconsistent road record");
        auto& pb=disk.best[id];
        Line loaded;
        auto start=std::chrono::steady_clock::now();
        require(loaded.load(dir,pb,trail,id),"Ghost did not load");
        auto end=std::chrono::steady_clock::now();
        double ms=std::chrono::duration<double,std::milli>(end-start).count();
        require(loaded.duration==clock.seconds,"Finish time changed");
        Errors centre,angle,wheel,spin,speed;
        for(auto& k:reference){
            auto a=loaded.at(k.seconds).car;
            auto& b=k.pose;
            centre.add(1000.*norm(a.pose.p-b.pose.p));
            speed.add((a.velocity-b.velocity)*3.6);
            angle.add(norm(a.pose.r.a-b.pose.r.a)/deg);
            for(int w=0;w<4;w++){
                spin.add(wrap(a.spin[w]-b.spin[w])/deg);
                wheel.add(1000.*(a.travel[w]-b.travel[w]));
            }
        }
        auto file=Line::file(dir,trail,id);
        std::ofstream out(dir/"row.md");
        for(auto dest:{static_cast<std::ostream*>(&out),&std::cout}){
            *dest<<std::fixed<<std::setprecision(3)<<"| "<<fs::path(argv[3]).parent_path().filename().string()
                 <<" | "<<(trail?"T":"N")<<(1+int(clock.down))<<" | "<<clock.seconds
                 <<" | "<<reference.size()<<" | "<<fs::file_size(file)
                 <<" | "<<centre.rms()<<" | "<<centre.peak<<" | "<<angle.peak<<" | "<<speed.peak
                 <<" | "<<wheel.rms()<<" | "<<wheel.peak<<" | "<<spin.rms()<<" | "<<spin.peak
                 <<" | "<<ms<<" | "<<hash<<" |\n";
        }
        require(centre.rms()<5.&&centre.peak<50.&&angle.peak<1.,"Ghost out of range");
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
