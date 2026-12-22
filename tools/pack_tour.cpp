#include "tour.hpp"
#include "weather.hpp"
#include <iostream>
#include <iomanip>
using namespace pg;
int main(int argc,char** argv){
    if(argc!=3){std::cerr<<"pack-tour input new-file\n";return 2;}
    rally::Catalogue list;
    if(!list.pack(argv[1],argv[2])||!list.open(argv[2]))return 1;
    double sum=0.;
    std::cout<<std::fixed<<std::setprecision(3);
    for(int id=0;id<rally::count;id++){
        auto p=list.read(id);if(!p)return 1;
        auto& r=p->race;
        auto& t=p->target.fast.final();
        sum+=t.seconds;
        std::cout<<rally::code[r.row()]<<" "<<weather::name(r.sky())<<" "<<t.seconds<<" s "<<t.adjusted<<" kWh\n";
    }
    std::cout<<"Total "<<sum/60.<<" minutes, "<<std::filesystem::file_size(argv[2])<<" bytes\n";
}
