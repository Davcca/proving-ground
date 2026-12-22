#include "game.hpp"
#include "setupfile.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
double heat(const State& a){
    double p=0.;
    for(auto& w:a.wheels)p+=w.brake.actual*abs(w.omega);
    return p*.001;
}

void sweep(std::ostream& out){
    int readings=0;
    for(int dir:{1,-1})for(auto mode:{Motors::Both,Motors::Front,Motors::Rear})
    for(double soc:{.68,1.})for(bool chill:{false,true}){
        Setup s;s.road.layout=Fixture::Level;s.initialSOC=soc;s.load.drive.set(mode);
        auto c=std::make_unique<Car>(s);c->place({},0,dir>0?20.:-6.);
        auto& a=c->state;auto& m=a.ev;
        a.pathSpeed=dir>0?20.:-6.;
        a.inputs.gear=dir;
        if(chill)a.inputs.flags|=Controls::Chill;
        double previous=-1.e6;
        for(int i=0;i<=1500;i++){
            a.inputs.power=i*.0001;
            supervise(*c,spec::tick);
            double demand=0.;
            for(auto& unit:m.motor){
                double f=dir*unit.requested*spec::axleRatio/spec::radius;
                require(m.regenDemand>0.?f<=0.:f>=0.,"Motors disagree on pedal direction");
                demand+=f;
            }
            double net=m.regenDemand>0.?-m.regenDemand:demand;
            require(net>previous&&(!i||net-previous<7.),"Pedal force step or reversal");
            require(m.compensate>=0.&&m.compensate<=m.regenDemand,"Friction outside net demand");
            require(net<=0.||m.compensate==0.,"Friction fights drive torque");
            if(mode==Motors::Both)
                require(abs(net-demand)<1.e-8,"Lift-off force disagrees with motor command");
            previous=net;readings++;
        }
        require(previous>0.,"Lost initial drive torque");
    }
    out<<readings<<" pedal positions tested across forward and reverse, normal and Chill, both charge levels and all three motor selections. "
       <<"The signed target increased through zero without a step or opposing motor requests.\n\n";
}

void road(std::ostream& out){
    out<<"## Two seconds from 72 km/h\n\n"
       <<"Straight, level asphalt. No brake pedal. Positive battery power is draw. Disc heat is wheel speed times friction torque at the final tick, summed across all four corners.\n\n"
       <<"| Charge | Pedal | Speed change (km/h) | Net lift (N) | Regen (N) | Make-up (N) | Discs (kW) | Battery (kW) |\n"
       <<"|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(3);
    double warm[7]{};
    for(double soc:{.68,1.}){
        int i=0;
        double prev=0.;
        for(double pedal:{0.,.04,.07,.08,.09,.10,.145}){
            Setup s;s.road.layout=Fixture::Level;s.initialSOC=soc;
            auto c=std::make_unique<Car>(s);c->place({},0,20.);
            auto& a=c->state;auto& m=a.ev;
            for(int t=0;t<1000;t++)c->step({0.,pedal,0.,0.,1,Controls::Raw});
            require(c->healthy()&&c->speed()>prev,"Road speed not monotone");
            prev=c->speed();
            if(soc<1)warm[i]=prev;
            else require(abs(warm[i]-prev)<.10,"Charge acceptance changed coast-down");
            i++;
            require(abs(m.compensate+m.regen-m.regenDemand)<.01,"Unbalanced brake demand");
            if(pedal>=.09)require(heat(a)==0.&&m.compensate==0.&&m.dc>0.,"Driving against brakes");
            else if(soc==1.)require(m.compensate>350.&&m.regen<.01&&heat(a)>6.,"Missing full-pack braking");
            else require(heat(a)<.001&&m.dc<0.,"Friction loss at normal charge");
            out<<"| "<<int(100*soc)<<"% | "<<pedal*100<<"% | "<<(prev-20.)*3.6<<" | "
               <<m.regenDemand<<" | "<<m.regen<<" | "<<m.compensate<<" | "<<heat(a)<<" | "<<m.dc*.001<<" |\n";
        }
    }
    Setup s;s.road.layout=Fixture::Level;
    auto c=std::make_unique<Car>(s);
    c->place({},0,-6.);
    for(int i=0;i<512;i++)c->step({0.,.10,0.,0.,-1,Controls::Raw});
    require(c->speed()< -6.&&heat(c->state)==0.,"Reverse drive blend");
    c->place({},0,20.);
    for(int i=0;i<128;i++)c->step({0.,.04,0.,0.,1,Controls::Coast});
    require(heat(c->state)==0.&&c->state.ev.regenDemand==0.,"Coast mode generated lift");
    for(int i=0;i<128;i++)c->step({0.,.04,.32,0.,1,Controls::Coast});
    require(heat(c->state)>5.,"Brake pedal disabled by drive blend");
}

// Write the previous unindexed format as it actually was. Its commands
// carry only driver inputs and the final state is not in the file.
void previousDrive(const fs::path& dir,std::ostream& out){
    Setup s;s.road.layout=Fixture::Level;
    auto c=std::make_unique<Car>(s);c->place({},0,20.);
    auto start=std::make_unique<State>(c->state);
    Controls pedal{0.,.10,0.,0.,1,Controls::Raw};
    std::vector<Controls> commands(1007,pedal);
    for(auto u:commands)c->step(u,spec::tick,ShaftControl::GrossLiftReplay);
    double old=heat(c->state);
    require(old>16.&&old<18.,"Historical brake response changed");
    struct Header {
        uint32_t magic=0x50475243,rev=0x20261231,bytes=fixedState,count=0;
        uint64_t hash=0;
    } h;
    uint64_t final=c->hash();
    h.count=uint32_t(commands.size());
    wire::Configuration encoded(c->spec);
    h.hash=encoded.hash();h.hash=digest(start.get(),fixedState,h.hash);
    h.hash=digest(&final,sizeof(final),h.hash);
    auto bytes=commands.size()*sizeof(Controls);
    h.hash=digest(commands.data(),bytes,h.hash);
    auto file=dir/"previous.pgr";
    std::ofstream bin(file,std::ios::binary);
    for(auto chunk:{std::pair<const void*,size_t>{&h,sizeof(h)},{&encoded,encoded.bytes()},{start.get(),fixedState},
                    {&final,sizeof(final)},{commands.data(),bytes}})
        bin.write(static_cast<const char*>(chunk.first),chunk.second);
    bin.close();require(bool(bin),"Write legacy recording");
    auto r=std::make_unique<Recording>();
    require(r->load(file)&&r->verify()==-1&&r->finalHash()==final,"Changed legacy drive");
    r->seek(*c,r->size());
    require(c->hash()==final&&c->state.inputs==pedal,"Recording flags entered driver state");
    for(int i=0;i<560;i++)r->record(*c,pedal);
    require(heat(c->state)==0.,"Resumed session retained old braking");
    auto card=r->preview({});
    auto again=dir/"mixed.pgr";
    require(r->save(again,&card)&&r->load(again)&&r->verify()==-1&&r->finalHash()==c->hash(),"Mixed resave");
    r->seek(*c,int(h.count));
    require(c->hash()==final&&c->state.inputs==pedal,"Seek across change");
    auto branch=std::make_unique<Recording>();r->seek(*c,0);branch->begin(*c);
    for(int i=0;i<r->size();i++)branch->recordVariant(*c,*r,i,0,false);
    require(c->hash()==r->finalHash()&&branch->verify()==-1,"Copied controls lost their original physics");
    out<<"\nThe earlier model still produces "<<old<<" kW at 10% pedal in the archive test. "
       <<"The saved drive reproduces that value. Resuming at the same pedal releases the brakes. "
       <<"Re-saving, seeking and copying the controls for a comparison preserve the change of model within the drive.\n";
}
} // namespace
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/blend";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# One-pedal brake blending\n\n";
        sweep(out);road(out);previousDrive(dir,out);
        out.close();require(bool(out),"Write report");
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
