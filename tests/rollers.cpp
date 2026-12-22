#include "lane_driver.hpp"
#include "variation.hpp"
#include "haptics.hpp"
#include "stream_audio.hpp"
#include "lane_objects.hpp"
#include "crash.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace b=builder;
namespace r=rollers;
namespace v=variation;
namespace fs=std::filesystem;
static void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

void mechanics(std::ostream& out){
    int trials=0,masks=0;
    for(int level=-10;level<=10;++level){
        auto t=b::layout({});
        auto& m=t.bays[0];m=b::tile(b::Shape::Rollers,level);
        if(!m.valid())continue;
        int actual=0;
        for(int i=0;i<4;i++){
            V p={rollerStart+(i<2?spec::base:0.),b::center+side(i)*spec::half};
            auto id=r::slot(t,p);
            if(id>=0){check(id==i,"Wrong corner");actual|=1<<i;}
            check(r::slot(t,{p.x,b::center})<0,"Solid seam changed");
        }
        check(r::mask(m)==actual,"Missing belt");
        masks|=1<<actual;
        auto reversed=b::flipped(t);
        check(b::flipped(reversed)==t&&r::mask(reversed.bays[0])==(((actual&5)<<1)|((actual&10)>>1)),"Rig mirror");
        for(int objects:{0,1}){
            b::Plan p;p.track=t;
            if(objects)p.track.setProps(7,b::Props::Wide);
            auto copy=b::Plan::parse(p.code());
            check(copy&&*copy==p,"Rig code did not round-trip");++trials;
        }
    }
    check(trials==32&&masks==0xfffe,"Incomplete rig catalog");
    Road road;auto& t=road.track;t.enabled=1;
    t.bays[7]=b::tile(b::Shape::Rollers,9);
    auto id=r::slot(t,{b::begin+7*b::length+4.,b::center-1.});
    check(id==31,"Last slot alias");
    r::Bank bank;auto& rotor=bank.rotors[id];double mass=r::mass(t,id);
    bank.react(id,12.);bank.react(id,-12.);bank.advance(0.,t);
    check(!bank.active&&bank.valid(road,0.),"Cancelling impulses did not leave the belt at rest");
    bank.react(id,4.*mass);
    bank.react(id,-1.*mass);
    check(rotor.speed==0.,"Order-dependent strip response");
    bank.advance(0.,t);
    check(rotor.speed==-3.&&rotor.contact==.5*mass*9.&&bank.valid(road,0.),"Impulse balance");
    double prior=rotor.energy(mass);
    for(int i=1;i<=20000;++i){
        bank.advance(.001,t);
        double e=rotor.energy(mass);
        check(e<=prior&&rotor.speed<=0.&&bank.valid(road,i*.001),"Bearing drag added energy");
        prior=e;
    }
    check(!bank.active&&bank.used==(1u<<31)&&abs(rotor.loss-rotor.contact)<1.e-7,"Coast never stopped");
    out<<"All 15 combinations of free corners, plus a heavy four-belt rig. All 32 layout codes opened exactly. "
           "Two opposing impulses on belt 32 changed speed from rest to −3 m/s and stored "<<rotor.contact
       <<" J. Bearing drag brought it to rest in "<<abs(rotor.travel)<<" m with no reversal.\n\n";
}
void loose(std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto& a=c.state;
    auto& road=c.spec.road;
    auto& t=road.track;
    t=b::preset(20).track;
    t.setProps(0,b::Props::Ball);
    c.place(b::startPoint,0.,0.);
    int id=b::LaneObjects::id(0);
    const auto& ball=b::placed(t).at(id);
    auto& group=a.markers;
    auto& parked=group.bodies[id];
    parked.offset=MarkerMotion::Vec::pack(V{b::begin+11.,b::center+.8,0.}-ball.foot);
    parked.along={1,0,0};parked.across={0,1,0};parked.rest=.48;
    group.count=1;group.moved[id>>6]=1ull<<(id&63);
    a.clock=1.;
    auto& bank=a.drums;
    for(int i=0;i<4;i++)bank.react(i,(i&1?-1.:1.)*7.*r::light);
    bank.advance(0.,t);
    releaseWheel(c,3);
    auto& wheel=a.wheels[3];
    wheel.freePos={b::begin+11.,b::center-.8,wheel.rad-.002};
    BodyLoad load{};
    auto& cap=a.shell.impactFrame.housings[0];
    cap.released=true;cap.rest=.4;
    cap.frame.p={b::begin+4.4,b::center+.8,.058};
    for(int i=0;i<195;i++){
        a.clock+=.0005;
        group.step(c,.0005);
        freeWheel(c,3,load,.0005);
        looseHousings(c,.0005);
        bank.advance(.0005,t);
    }
    out<<"At 97.5 ms the loose ball moved at "<<parked.velocity.x<<" m/s, a detached wheel on an opposing belt at "
       <<wheel.freeVel.x<<" m/s. Mirror housing travel "<<(cap.frame.p.x-b::begin-4.4)*1000.<<" mm. "
         "Each slowed the supporting belt relative to a free coast.\n\n"<<std::flush;
    check(group.live(id)&&group.strikes==0&&parked.velocity.x<-.08&&wheel.freeVel.x>.08&&
          cap.frame.p.x<b::begin+4.398,"No response from loose parts");
    for(int i=0;i<3;i++)check(abs(bank.rotors[i].speed)<bank.rotors[3].speed,"Belt did not receive return impulse");
    check(bank.valid(road,a.clock),"Loose belt invalid");
}
void history(Game& g,const fs::path& dir,std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto tail=std::make_unique<Recording>(),cold=std::make_unique<Recording>();
    auto& tape=g.run;
    auto original=g.car.hash();
    check(tape.verify()==-1&&tape.hasBelts()&&tape.save(dir/"drive.pgr")&&cold->load(dir/"drive.pgr"),"Full belt drive");
    check(tape.writeChannels(dir/"work.csv",telemetry::BeltEnergy,0,tape.size()),"Work export");
    int tick=812;
    tape.seek(c,tick);auto& bank=c.state.drums;
    check(bank.active&&Recording::acceptable(c)&&bank.rotors[0].speed<-1.,"No rotation at seek");
    auto saved=bank;
    auto bad=[&](const char* reason){check(!Recording::acceptable(c),reason);bank=saved;};
    bank.rotors[0].speed=NAN;bad("NaN speed");
    bank.rotors[0].contact+=20.;bad("Stored work without input");
    bank.rotors[0].pending=1.;bad("Unsolved strip");
    bank.active=0;bad("Inactive speed");
    bank.used|=2;bad("Absent rig corner");
    auto before=c.hash();tail->begin(c);
    for(int t=tick;t<tape.size();++t)tail->record(c,tape.applied(t));
    check(c.hash()==original&&tail->save(dir/"spinning.pgr")&&cold->load(dir/"spinning.pgr")&&
          cold->verify()==-1&&cold->finalHash()==original,"Restoring active rig changed drive");
    cold->seek(c,0);
    check(c.hash()==before&&bank==saved,"Wrong initial bank");
    int checks=0;
    for(int offset=0;offset<=1000;offset+=25){
        cold->seek(c,offset);auto hash=c.hash();
        tape.seek(c,tick+offset);check(hash==c.hash(),"Replay drift during drive");
        auto data=telemetry::measure(c.state);
        for(auto kind:{telemetry::BeltSpeed,telemetry::BeltEnergy})
            check(cold->channels(offset,kind)==data[kind]&&tape.channels(tick+offset,kind)==data[kind],"Trace drift");
        ++checks;
    }
    out<<"\nThe full run and a file beginning with the belts spinning both played back to the same hash. "
       <<checks<<" seeks agreed on the car, the rig and all eight new graph values. Invalid masks, speed and energy were rejected.\n\n";
}
v::StudyResult compare(Game& g,v::Factor factor,double value){
    auto hash=g.car.hash();
    v::Source s;s.read(g.run,g.label());
    check(s.fresh&&s.belts()&&s.available(factor)&&s.different(factor,value)&&s.suggested(v::LaneShape)==v::lockBelts,
          "Rig not offered for comparison");
    auto output=std::make_unique<Recording>();
    v::StudyResult result;
    library::Progress progress;
    check(v::run(s,{factor,value},g.run,*output,result,progress)==v::Status::Ready,"Comparison failed");
    check(result.original==hash&&hash==g.car.hash()&&result.modified!=hash,"Comparison was destructive or identical");
    for(int i=0;i<g.run.size();i++)check(g.run.applied(i)==output->applied(i),"Changed commands");
    auto endpoint=std::make_unique<Car>();output->seek(*endpoint,output->size());
    check(output->verify()==-1&&endpoint->hash()==result.modified,"Invalid comparison trace");
    if(factor==v::LaneShape&&value>=v::lockBelts)
        check(result.focus.group==telemetry::BeltSpeed&&result.focus.difference>3.,"No belt capture");
    return result;
}
void drive(std::ostream& out,const fs::path& dir){
    using namespace touch;
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Launches\n\nFrom rest on the first rig. Stock tire set and both motors. Fixed 35% power for four seconds. "
           "Time to 8 m uses the axle midpoint. The wheel spin signal is the peak at the controller mixer input. "
           "Net work includes energy still stored in free belts and losses in their bearings.\n\n"
           "| Free corners | Differential | TC | After 2 s, m | First 8 m, s | Speed km/h | Peak belt km/h | Belt work kJ | Bearing loss kJ | Spin |\n"
           "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |\n";
    double worst=0.,spin=0.;
    std::array<double,2> time{},energy{};
    int count=0;
    for(int level:{1,-1,2,-2,3,-3,4,-4,5,-5,6,-6,7,8,9,10})for(int lock:{0,1})for(int tc:{0,1}){
        auto plan=b::preset(22);
        plan.track.bays[0].level=int8_t(level);
        g.setup.load.drive.set(Clutches(lock));
        b::demo::stage(g,plan);
        auto& car=g.car;
        auto& a=car.state;
        auto& bank=a.drums;
        touch::Pickup sensor;sensor.sample(car);
        double mid=-1.,cue=0.;
        check(abs(car.frame().p.x-rollerStart)<1.e-6&&!bank.used,"Bad standing start");
        auto start=car.hash();
        Controls u{};u.gear=1;u.flags=Controls::Raw|(!tc?Controls::NoTC:0);
        for(int t=0;t<2000;t++){
            u.power=.35;
            g.advance(u);sensor.sample(car);
            auto taps=sensor.take();
            for(auto& q:taps.tires)cue=max(cue,double(q.level[Spin]));
            if(t==999)mid=car.frame().p.x-rollerStart;
            check(bank.valid(car.spec.road,a.clock)&&car.healthy(),"Invalid belt state");
            for(int j=0;j<4;j++){
                auto& b=bank.rotors[j];
                worst=max(worst,abs(b.contact-b.loss-b.energy(r::mass(plan.track,j))));
            }
        }
        spin=max(spin,cue);
        r::Reading q(bank);
        out<<"| "<<r::name(level)<<" | "<<(lock?"Both LSD":"Open")<<" | "<<(tc?"On":"Off")<<" | "
           <<mid<<" | "<<g.passage.eight<<" | "<<3.6*car.speed()<<" | "<<q.peak<<" | "<<q.work*.001<<" | "
           <<q.loss*.001<<" | "<<cue<<" |\n"<<std::flush;
        check(bank.used==uint32_t(r::mask(level))&&q.work>50.&&q.loss>0.&&q.work>=q.loss&&q.peak>5.&&g.passage.eight>1.,
            "No driven corner or 8 m result");
        check(g.car.damage()<.001,"Undamaged launch damaged body");
        if(level==3&&tc){
            time[lock]=g.passage.eight;energy[lock]=q.work;
            if(!lock){
                check(g.run.writeCSV(dir/"belts.csv"),"Belt CSV failed");
                auto fixed=compare(g,v::LaneShape,v::lockBelts);
                auto heavy=compare(g,v::LaneShape,v::heavyBelts);
                auto both=compare(g,v::LimitedSlip,1.);
                check(fixed.b.beltPeak==0.&&fixed.b.beltWork==0.&&fixed.b.eight<fixed.a.eight&&fixed.b.eight>2.,
                      "Locked belts have motion or moved the launch");
                check(heavy.b.beltPeak<fixed.a.beltPeak&&both.b.beltWork<both.a.beltWork,"No inertia or clutch effect");
            }
        }
        g.reset();check(g.car.hash()==start&&g.passage.eight<0.,"Reset did not clear rig");
        ++count;
    }
    check(energy[1]<energy[0]*.15&&time[1]<time[0]&&spin>.05&&worst<1.e-5,"Missing traction effect or energy imbalance");
    out<<"\n"<<count<<" launches. Largest per-belt residual, work minus bearing loss and remaining kinetic energy, "
       <<worst*1.e9<<" nJ. This measures the belt integrator by itself.\n";
    g.setup.load.drive.set(Clutches::Open);
    b::demo::stage(g,b::preset(22));
    for(int i=0;i<2010;i++)g.tick(b::demo::controls(g,22));
    history(g,dir,out);
    b::demo::stage(g,b::preset(20));
    // A rotating road can carry a car with locked wheels for several
    // extra seconds. Keep the pedal held for all three comparisons.
    for(int i=0;i<11000;++i)g.tick(b::demo::controls(g,20));
    auto locked=compare(g,v::LaneShape,v::lockBelts);
    auto heavier=compare(g,v::LaneShape,v::heavyBelts);
    out<<"## Full pedal at the line\n\n100 km/h approach in coast mode. The front axle triggers the brake at the beginning of the first section.\n\n"
           "| Belts | Speed at brake km/h | Stop m | Side drift m | Peak belt km/h | Net belt work kJ | ABS relief s |\n"
           "| --- | ---: | ---: | ---: | ---: | ---: | ---: |\n";
    auto row=[&](const char* label,const v::Measures& m){
        out<<"| "<<label<<" | "<<m.brakeFrom<<" | "<<m.stop<<" | "<<m.swerve<<" | "<<m.beltPeak<<" | "
           <<m.beltWork*.001<<" | "<<spec::tick*m.relief<<" |\n"<<std::flush;
    };
    row("Fixed",locked.b);row("38 kg each",locked.a);row("152 kg each",heavier.b);
    check(g.passage.stopped()&&locked.a.stop>locked.b.stop+1.&&locked.b.stop>30.&&
          heavier.b.stop>locked.b.stop&&locked.a.stop>heavier.b.stop+1.&&locked.a.peakGrip>0.,"Belt braking indistinguishable from fixed");
    out<<"\nA launch on a roller section uses the standing rig only at zero speed. A rolling launch uses the usual approach. "
           "Mass is an equivalent translational inertia per independent belt. The bearing loads, inertia and grip materials are simulation settings. "
           "The comparison repeats the driver commands at 500 Hz.\n";
}
void bearings(std::ostream& out,const fs::path& dir){
    using audio::measure;
    using audio::Mix;
    using audio::Mixer;
    auto owner=std::make_unique<Car>();
    auto& car=*owner;
    auto t=b::preset(20).track;
    car.spec.road.track=t;
    out<<"\n## Bearing sound\n\nA stationary car over a spinning stand and a single free side. The two sides use the same physical speed. "
           "The cue follows the belt passing the fixed housing, even with no tire noise. Rendered through the game mixer at 48 kHz.\n\n"
           "| Free side | Near dBFS | Far dBFS | Stereo peak |\n| --- | ---: | ---: | ---: |\n";
    std::vector<int16_t> both;
    for(int side:{0,1}){
        car.place({rollerStart,b::center},0.,0.);
        auto& run=car.state.drums;
        for(int i:{side,side+2})run.react(i,39.*r::light);
        run.advance(0.,t);
        audio::check::Track track;
        for(int sample=0;sample<160;sample++){
            auto mix=measure(car,false,1.);
            check(mix[Mix::RollerFL+side]>.4&&mix[Mix::RollerFL+1-side]==0.,"Stereo fixture");
            audio::Mix solo;
            solo[Mix::Master]=smooth(0.,9.,sample)*smooth(157.,130.,sample);
            solo[Mix::Rate]=1.f;
            for(int j=Mix::RollerFL;j<Mix::Count;j++)solo[j]=mix[j];
            track.push_back(solo);
            run.advance(.01,t);
        }
        Mixer mixer;
        std::vector<int16_t> tape;
        auto at=audio::check::play(track,mixer,48000,&tape);
        double heard[2]{};
        for(size_t j=0;j<tape.size();j++)heard[(j+side)%2]+=sq(double(tape[j])/32767.);
        for(auto& m:heard)m=10.*std::log10(m/(tape.size()*.5));
        out<<"| "<<(side?"Right":"Left")<<" | "<<heard[0]<<" | "<<heard[1]<<" | "<<at.peak<<" |\n"<<std::flush;
        check(heard[0]>heard[1]+4.&&heard[0]>-53.&&at.peak<.32,"Roller bearings lost the free side");
        both.insert(both.end(),tape.begin(),tape.end());
        mixer.level[Mixer::SurfaceNoise]=0;
        check(audio::check::play(track,mixer).peak==0.,"Surface slider must silence belts");
        car.state.body.p.x+=90.;
        auto far=measure(car,false,1.);
        check(!far[Mix::RollerFL+side],"Distant rig still follows car");
    }
    audio::check::wave(dir/"bearings.wav",both);
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/rollers";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Roller tests\n\n";
        mechanics(out);loose(out);drive(out,dir);bearings(out,dir);
        check(out.good(),"Could not write report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
