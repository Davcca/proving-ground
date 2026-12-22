#include "rival_driver.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace a=pg::alpine;
namespace {
void require(bool test,const char* why){if(!test)throw std::runtime_error(why);}
std::string bytes(const fs::path& path){
    std::ifstream in(path,std::ios::binary);
    return {std::istreambuf_iterator<char>(in),{}};
}
void write(const fs::path& path,const std::string& data){
    std::ofstream out(path,std::ios::binary);out.write(data.data(),data.size());
}
void evidence(std::ostream& out,const fs::path& dir){
    out<<"# Mountain ghosts\n\nKnown positions injected in 2 ms steps on the surveyed roads. "
       <<"The start crosses between steps. These constant-speed passes isolate timing, storage and wheel interpolation.\n\n";
    auto owner=std::make_unique<Game>(dir);
    using a::test::Survey;
    using a::Line;
    constexpr double speed=47.481;
    size_t probes=0,space=0,lamps=0;
    double phase=0.,time=0.,centre=0.,same=0.;
    for(bool trail:{false,true})for(int id=0;id<a::boards;id++){
        Survey s{*owner,trail,bool(id%2),Weather(id/2)};
        s.complete(speed);
        auto& b=s.pb();
        require(s.clock().fastest&&s.race().stored&&s.clock().persisted,"No new best");
        auto path=Line::file(dir,trail,id);
        space+=fs::file_size(path);
        Line saved;
        require(saved.load(dir,b,trail,id),"Load failed");
        require(!saved.load(dir,b,!trail,id)&&!saved.load(dir,b,trail,id^1),"Crossed records");
        time=max(time,abs(saved.duration-s.length()/speed));
        for(double t=0.;t<saved.duration;t+=.037){
            auto p=saved.at(t);
            double m=t*speed;
            double x=(trail?timber::line(0,s.down):a::line(0,s.down))+m*(s.down?-1.:1.);
            auto survey=trail?timber::road().at(x):a::pass().at(x);
            centre=max(centre,norm(p.car.pose.p-survey.at));
            for(int i=0;i<4;i++)phase=max(phase,abs(wrap(p.car.spin[i]-(1.+i)*m/.337)));
            double f=std::fmod(m,400.);
            if(f>5.&&f<205.)require(abs(p.power-.72)<.003&&p.brake==0.,"Power lost");
            if(f>235.&&f<295.)require(p.lamps&&abs(p.brake-.4)<.005&&p.power==0.,"Brake lost");
            if(f>305.&&f<334.){
                require(p.lamps&&p.brake==0.&&p.power==0.,"Lift-off light lost");
                lamps++;
            }
            probes++;
        }
    }
    out<<std::fixed<<std::setprecision(5)
       <<"All "<<a::boards*2<<" boards wrote and recovered their own ghost. "<<space
       <<" bytes, "<<probes<<" sampled instants, "<<lamps<<" samples with stop lights from regeneration alone. "
       <<"Maximum finish error "<<time*1000.<<" ms. Peak body deviation "<<centre*1000.
       <<" mm. Peak wheel phase error "<<phase/deg<<"° at up to four times road speed.\n\n";
    require(time<.00031&&centre<.09&&phase<.007,"Outside motion tolerances");
    // Open a new process-equivalent book and compare line-relative hints
    // against clock-relative playback. Wait 2.5 seconds before the line.
    auto copy=std::make_unique<Game>(dir);auto& g=*copy;
    Survey s{g,true,true,Weather::Rain};
    s.reset();
    for(int k=0;k<1250;k++)s.advance(-.025,0.);
    require(!s.clock().running()&&!g.opponent(),"Started while parked");
    auto prior=s.pb();
    auto file=Line::file(dir,true,s.id());auto original=bytes(file);
    constexpr double own=29.3;
    int visible=0;
    for(int i=0;i<5000;i++){
        double m=-.025+own*i*spec::tick;s.advance(m,own);
        if(m<=1.)continue;
        auto& c=s.clock();
        require(g.opponent()&&g.mountainGhost()&&c.running(),"Missing loaded ghost");
        if(g.reference())visible++;
        auto& race=s.race();
        same=max(same,abs(race.samePoint(c)*speed-c.metres));
        require(abs(g.mountainGhost()->car.velocity-speed)<.004&&abs(c.seconds-m/own)<.0002,"Time drift");
    }
    require(same<.04&&visible>4500,"Ghost followed the player");
    auto state=g.car.hash();
    for(int i=0;i<120;i++){
        require(g.reference()&&g.mountainGhost(),"Missing view");
        g.ghostOn=false;require(!g.reference()&&!g.mountainGhost(),"Cannot hide ghost");g.ghostOn=true;
        g.reviewing=true;require(!g.reference()&&!g.mountainGhost(),"Live ghost in replay");g.reviewing=false;
    }
    require(state==g.car.hash(),"Changed the live car");
    s.advance(s.clock().metres+.04,own,9.);
    require(!s.clock().running()&&!g.reference()&&prior==s.pb(),"Missed departure");
    out<<"The moving car used elapsed time. The speed and pedals followed position within "<<same*1000.
       <<" mm. Scene queries, hiding the ghost and returning from replay left the live driver untouched. "
       <<"Leaving the road stopped the ghost and preserved the record.\n\n";
    s.complete(29.,2.);
    require(s.clock().efficient&&!s.clock().fastest&&s.pb().fast==prior.fast&&bytes(file)==original,"Replaced car on energy best");
    Line read;
    require(read.load(dir,s.pb(),true,s.id()),"Energy best hid ghost");
    for(auto offset:{size_t(0),size_t(12),size_t(38),original.size()/2,original.size()-1}){
        auto bad=original;bad[offset]^=17;write(file,bad);
        require(!read.load(dir,s.pb(),true,s.id()),"Accepted flipped bit");
    }
    write(file,original.substr(0,original.size()-1));
    require(!read.load(dir,s.pb(),true,s.id()),"Accepted truncation");
    write(file,original+"a");
    require(!read.load(dir,s.pb(),true,s.id()),"Accepted trailing byte");
    fs::remove(file);
    auto old=std::make_unique<Game>(dir);
    Survey another{*old,true,true,Weather::Rain};
    another.reset();another.advance(-.02,36.);another.advance(.052,36.);
    require(another.clock().running()&&another.clock().previousBest&&!old->reference()&&!old->opponent(),"Generated a false ghost");
    s.complete(51.5,4.);
    auto newer=bytes(file);
    require(s.clock().fastest&&!s.clock().efficient&&newer!=original&&s.race().stored,"No replacement");
    write(file,original);
    require(!read.load(dir,s.pb(),true,s.id()),"Accepted stale line");
    write(file,newer);
    require(read.load(dir,s.pb(),true,s.id()),"New line is unreadable");
    out<<"A lower energy run kept the fast line. A new fastest time replaced it. Corrupt, stale, oversized, "
       <<"truncated, swapped and missing lines left the clock usable. An older score without positions produced no car.\n\nPASS\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/rival";
        auto temp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(temp);
        std::ofstream out(dir/"report.md");
        evidence(out,temp);
        fs::remove_all(temp);
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
