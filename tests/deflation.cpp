#include "tirelab.hpp"
#include "variation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace pg;
namespace v=pg::variation;
namespace {
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
double pressure(const Recording& r,int k,int w){return r.channels(k,telemetry::Inflation)[w];}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/deflation";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# A puncture at the replay cursor\n\n"
              "The baseline enters the straight at 100 km/h and coasts for 3.5 s, then holds full brake. "
              "At 1.500 s a single input adds a leak to one tire. The same driver inputs then continue to 10.600 s. "
              "Times below are relative to the leak. A dash means the pressure stayed above the threshold. "
              "The stop distance starts at brake application. All results are from the game.\n\n";
        auto base=std::make_unique<Game>(),drive=std::make_unique<Game>();
        auto changed=std::make_unique<Recording>(),stored=std::make_unique<Recording>();
        auto car=std::make_unique<Car>(),ref=std::make_unique<Car>();
        auto& test=rubber::trials[rubber::frontLeak];
        constexpr int event=Game::faultAt;
        require(test.fault==2&&test.entry==100,"Front leak preset");
        base->flags=Controls::Raw|Controls::Coast;
        test.stage(*base);
        for(int i=0;i<test.steps;i++)base->tick(test.drive(i));
        auto& input=base->run;
        const auto initial=base->car.hash();
        v::Source source;source.read(input,base->label());source.event=event;
        require(input.size()==test.steps&&source.fresh&&source.available(v::Puncture),"Missing source");
        out<<std::fixed<<std::setprecision(3);
        out<<"| Leak | Wheel | 190 kPa s | 38 kPa s | Final kPa | Air loss g | Stop m | Side drift m | Peak gap m | Hottest strip °C |\n"
              "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        v::StudyResult r;
        for(double bad:{-1.,0.,1.5,9.,NAN*1.}){
            library::Progress p;
            require(!source.different(v::Puncture,bad)&&v::run(source,{v::Puncture,bad},input,*changed,r,p)==v::Status::Unavailable,
                "Invalid tire event");
        }
        for(int code=1;code<=8;code++){
            const int w=Controls::damagedCorner(code);
            library::Progress p;
            require(v::run(source,{v::Puncture,double(code)},input,*changed,r,p)==v::Status::Ready,"No fault replay");
            require(r.original==initial&&initial==base->car.hash()&&r.focus.group==telemetry::Inflation&&r.focus.channel==w,
                    "Baseline or pressure focus");
            require(changed->size()==input.size()&&r.modified!=initial&&changed->verify()==-1,"Variant verification");
            require(r.a.stop>5&&r.b.stop>5&&r.b.leak>0.&&r.a.leak==0.,"Missing stop or wrong leak rate");
            if(code==1)out<<"| Sealed | All | – | – | "<<r.a.endKPa[0]<<" | 0 | "<<r.a.stop<<" | "<<r.a.swerve<<" | 0 | "<<r.a.peakSkin<<" |\n";
            auto path=dir/("test-"+std::to_string(code)+".pgr");
            require(changed->save(path)&&stored->load(path),"Save or load");
            stored->seek(*car,event);input.seek(*ref,event);
            require(car->hash()==ref->hash()&&car->state.wheels[w].tire.leak==0.,"Changed state before puncture");
            double mass0=car->state.wheels[w].tire.mass,prior=mass0;
            double low=-1.,flat=-1.;
            for(int i=0;i<stored->size();i++){
                auto u=input.applied(i);if(i==event)u.flags|=Controls::failure(code);
                require(stored->applied(i)==u,"More than one changed input");
                if(i<event)continue;
                stored->play(*car,i);
                auto& t=car->state.wheels[w].tire;
                require(t.mass<=prior&&t.mass>0.&&t.kPa>=0.&&t.leak==Controls::leakRate(code),"Check gas mass, pressure and leak");
                prior=t.mass;
                for(int j=0;j<4;j++)if(j!=w)require(!car->state.wheels[j].tire.leak,"Leak crossed to a healthy tire");
                double press=pressure(*stored,i+1,w);
                require(abs(press-t.kPa)<.0001&&abs(stored->channels(i+1,telemetry::Skin)[w]-t.hottest())<.0001,
                        "Gauge and thermal samples");
                if(press<190&&low<0)low=(i+1-event)*spec::tick;
                if(press<38&&flat<0)flat=(i+1-event)*spec::tick;
            }
            require(car->hash()==r.modified&&prior<mass0&&low>0.,"Save/read or pressure loss");
            require(code>4?(low>2&&flat<0):(flat>low&&flat<2.5),"Pressure decay timing");
            out<<"| "<<(code>4?"Slow":"Rapid")<<" | "<<telemetry::wheel[w]<<" | "<<low<<" | ";
            if(flat<0)out<<"–";else out<<flat;
            out<<" | "<<r.b.endKPa[w]<<" | "<<(mass0-prior)*1000.<<" | "<<r.b.stop<<" | "<<r.b.swerve
               <<" | "<<r.separation<<" | "<<r.b.peakSkin<<" |\n";out.flush();
            for(int at:{event-1,event,event+1,event+53,5000,test.steps}){stored->seek(*car,at);changed->seek(*ref,at);require(car->hash()==ref->hash(),"Fault resumption");}
            fs::remove(path);
            if(code==2||code==4){
                auto& preset=rubber::trials[code==2?rubber::frontLeak:rubber::rearLeak];
                drive->flags=base->flags;
                preset.stage(*drive,true);
                for(int trial=0;trial<2;trial++){
                    for(int i=0;i<preset.steps;++i)drive->tick(preset.drive(i));
                    require(drive->car.hash()==r.modified&&drive->run.applied(event)==changed->applied(event),"Live drill and playback disagree");
                    if(!trial)drive->reset();
                }
                drive->restart(Mode::Free,Location::Straight,true,100);
                for(int i=0;i<=event;i++)drive->tick(preset.drive(i));
                require(!drive->tireFault&&!drive->car.state.wheels[w].tire.leak,"Event escaped the drill");
            }
        }
        // Try arbitrary positions including the edges of a checkpoint and
        // the final input. A backwards seek must drop the event cleanly.
        int length=Recording::interval();
        for(int at:{0,1,length-1,length,length+1,test.steps-1}){
            library::Progress p;source.event=at;
            require(v::run(source,{v::Puncture,1.},input,*changed,r,p)==v::Status::Ready,"Seek test");
            input.seek(*ref,at);changed->seek(*car,at+1);
            require(car->state.wheels[0].tire.leak>0.,"Missed fault");
            changed->seek(*car,at);
            require(car->hash()==ref->hash()&&!car->state.wheels[0].tire.leak,"Puncture changed the past");
        }
        out<<"\nEach of eight replays passed save, load and six seek comparisons. Gas mass never rose. "
              "Two live drills and their fresh starts matched the replay final states. New launches cleared the drill. "
              "Six additional punctures at the first two ticks, around a checkpoint and on the last tick preserved the entire prefix.\n\nPASS\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
