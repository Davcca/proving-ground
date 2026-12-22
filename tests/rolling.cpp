#include "tirelab.hpp"
#include "haptics.hpp"
#include "stream_audio.hpp"
#include <numeric>
using namespace pg;
using namespace pg::audio;
using namespace pg::audio::check;
namespace {
Mixer tires(){
    Mixer m;m.level.fill(0);m.level[Mixer::Tire]=100;return m;
}
double power(const std::vector<int16_t>& clip,int side,int begin=0,int end=-1){
    if(end<0)end=int(clip.size()/2);
    double sum=0.;
    for(int k=begin;k<end;k++)sum+=sq(double(clip[k*2+side]));
    return sqrt(sum/max(1,end-begin))/32767.;
}
double tone(const std::vector<int16_t>& clip,double hz){
    double a=0.,b=0.;
    for(int j=4800;j<28800;j++){
        double t=j*hz*(2.*pi/48000.);
        a+=clip[2*j]*cos(t);b+=clip[2*j]*sin(t);
    }
    return 2.*hypot(a,b)/(24000.*32767.);
}
Mix patterns(Compound type,double drum,Surface road,double depth,double gain=1.,bool lift=false){
    auto car=std::make_unique<Car>();
    auto& w=car->state.wheels[0];
    w.compound=type;w.material=road;
    w.load=lift?0.:4400.;w.omega=2.*pi*drum;
    for(auto& patch:w.tire.band){patch.load=w.load/3.;patch.depth=depth;patch.surface=road;}
    auto m=measure(*car,false,.66,gain);
    // Keep only the outputs of the selected tire for spectral checks.
    Mix x;x[Mix::Rate]=m[Mix::Rate];x[Mix::Master]=m[Mix::Master];
    for(int id:{Mix::RowsFL,Mix::PinsFL,Mix::LugsFL})x[id]=m[id];
    return x;
}
void rows(std::ofstream& out,const fs::path& dir){
    out<<"## Tread rows on one wheel\n\nA loaded left front wheel rotates on dry asphalt at 4.4 kN. "
         "Each line isolates the rolling sound from a tire at 66% master volume. The level is the stereo RMS. "
         "The row tone is measured on the near side from 100 to 600 ms. Its frequency follows the block count and playback rate.\n\n"
         "| Set | Wheel Hz | Replay | Expected Hz | Tone amplitude | RMS dBFS | Left / right |\n"
         "|---|---:|---:|---:|---:|---:|---:|\n";
    for(auto kind:{Compound::Trail,Compound::Winter,Compound::Studded,Compound::Track}){
        for(int rev:{5,12})for(double rate:{.5,1.}){
            auto m=patterns(kind,rev,Surface::Dry,.0071,rate);
            int n=kind==Compound::Trail?37:kind==Compound::Track?54:64;
            double f=rev*n*rate;
            require(m[Mix::RowsFL]==rev*n,"Row frequency");
            std::vector<int16_t> clip;
            Track track(70,m);
            auto result=play(track,tires(),48000,&clip);
            auto left=power(clip,0),right=power(clip,1),amplitude=tone(clip,f);
            out<<"| "<<rubber::name(kind)<<" | "<<rev<<" | "<<rate<<" | "<<f<<" | "
               <<std::setprecision(6)<<amplitude<<" | "<<std::setprecision(3)<<result.db()<<" | "<<left/right<<" |\n";
            out.flush();
            require(left>3.*right&&result.peak<.72&&amplitude>.00025,"Pitch level or stereo image");
            require(amplitude>2.2*max(tone(clip,f-17.5),tone(clip,f+17.5)),"Rows did not produce the predicted tone");
            if(rev==5&&rate==1.){
                wave(dir/(std::string(rubber::name(kind))+".wav"),clip);
                for(int hz:{16000,22050,44100,88200,96000,192000}){
                    auto other=play(track,tires(),hz);
                    require(abs(other.db()-result.db())<6.,"Sample rate level change");
                }
            }
        }
        auto emit=[&](Surface road,double depth,bool lift=false){
            return play(Track(30,patterns(kind,7.,road,depth,1.,lift)),tires()).rms();
        };
        double dry=emit(Surface::Dry,.0071);
        require(dry>3.*emit(Surface::Dry,.0016)&&dry>8.*emit(Surface::Snow,.0071)&&
                emit(Surface::Dry,.0071,true)==0.,"Wear, snow or lift did not attenuate the tread");
    }
    for(double speed:{5.,17.,39.,82.}){
        Track test(23,patterns(Compound::Studded,speed,Surface::Dry,.0071,2.));
        for(auto& m:test)for(int j=1;j<4;j++)for(int k:{Mix::RowsFL,Mix::PinsFL,Mix::LugsFL})m[k+j]=m[k];
        require(play(test,{},16000).peak<.96,"Four wheel alias limit");
    }
}
void flats(){
    Corner w;w.load=4100.;w.tire.flats[11]=.00048;
    for(int speed:{-14,-4,4,14}){
        rolling::Impacts t;int events=0;
        w.omega=speed*2.*pi;w.phase=0.;t.read(w,false);
        for(int k=0;k<500;k++){
            w.phase=wrap(w.phase+w.omega*spec::tick);
            t.read(w,true);events+=t.beat>0.;
            t.read(w,true);require(!t.beat,"Repeated contact while paused");
        }
        require(events==abs(speed),"Flat spot frequency");
    }
    w.tire.flats.fill(.00048);w.phase=0.;
    rolling::Impacts t;
    t.read(w,false);
    for(int k=0;k<500;k++){
        w.phase=wrap(w.phase+.125);t.read(w,true);
        require(!t.beat&&!t.release,"Uniform wear created a flat spot");
    }
}
// Compare identical interventions with and without a corner fault, at
// every sample before the return stroke has completely cleared the grip.
void coexistence(std::ofstream& out){
    using namespace touch;
    int pairs=0;double weakest=2.;
    for(auto cue:{TireBeat,AirLoss})for(int wheel=0;wheel<4;wheel++)for(int at=0;at<=120;at++)for(double gain:{.25,1.,2.25}){
        int hand=wheel%2;
        Scene pedal,edge;
        pedal.pedals[hand]={hand?Cue::Reduce:Cue::Dump,gain};
        edge.tires[wheel].hit(cue,.74);
        touch::Synth both,plain;
        std::array<Samples,300> x{},y{};
        plain.feed(pedal);
        if(!at)edge.combine(pedal);
        else both.feed(pedal);
        if(at){plain.render(y.data(),at);both.render(x.data(),at);}
        both.feed(edge);
        both.render(x.data()+at,int(x.size())-at);
        plain.render(y.data()+at,int(y.size())-at);
        double seen=0.;
        for(int i=0;i<int(x.size());++i)for(int j=0;j<4;++j){
            double delta=abs(double(x[i][j])-double(y[i][j]));
            if(j%2==hand&&i>=120&&i<210){
                if(j>=2)seen=max(seen,delta);
            }else require(delta<1.e-6,"Tire cue crossed a pedal intervention");
        }
        weakest=min(weakest,seen);++pairs;
    }
    out<<"\n"<<pairs<<" pairs combining a tire impact with ABS or traction control. No sample changed in the first "
       <<"30 ms or on the opposite side. The smallest following grip peak was "<<weakest<<".\n\n";
    require(weakest>.14,"Tire cue obscured by pedal");
}
void locked(std::ofstream& out,const fs::path& dir){
    out<<"\n## Pulling away after a locked stop\n\n"
         "At 155 km/h on the dry straight, brake for 5.8 s, coast for 0.4 s, then use 52% power for 3.2 s. "
         "Each row counts only the flat spot cues on that final acceleration, with no leaks or bent rims.\n\n"
         "| Tires | ABS | FL µm | FR µm | RL µm | RR µm | Grip beats | Stereo thuds |\n"
         "|---|---|---:|---:|---:|---:|---:|---:|\n";
    for(int k=0;k<Tire::sectors;++k)
        require(Tire::sectorAt(Tire::sectorCenter(k)+8*pi)==k,"Casing sector phase");
    for(auto set:{Compound::Road,Compound::Track})for(bool abs:{true,false}){
        auto& study=rubber::trials[rubber::lockup];
        auto g=std::make_unique<Game>();
        g->setup.load.tires=TireSet::all(set);
        g->flags=Controls::Coast|Controls::Raw|(abs?0:Controls::NoABS);
        study.stage(*g,true);
        auto& c=g->car;
        Track audio;
        pg::audio::Pickup mic;touch::Pickup grips;
        mic.sample(c);grips.sample(c.state,c.frame());
        int hits=0,strokes=0;
        for(int i=0;i<study.steps;i++){
            g->tick(study.drive(i));
            mic.sample(c);grips.sample(c.state,c.frame());
            auto sample=grips.take();
            auto spots=g->run.channels(i+1,telemetry::FlatSpots);
            for(int j=0;j<4;j++)require(std::abs(double(spots[j])*1.e-6-c.state.wheels[j].tire.flatSpot())<1.e-9,"Tire wear trace");
            if(i==3099)require(norm(c.state.v)<.1,"Rolling restart");
            for(auto& wheel:sample.tires){
                require(!wheel.attack[touch::AirLoss],"Lockup vented air");
                if(i>=3100&&wheel.attack[touch::TireBeat]>0.)hits++;
            }
            if(i%5==4){
                auto m=mic.take(c,false,.66);
                if(i>=3100&&(m.hits[Mix::Thud][0]||m.hits[Mix::Thud][1]))strokes++;
                audio.push_back(m);
            }
        }
        out<<"| "<<rubber::name(set)<<" | "<<(abs?"On":"Off")<<" | ";
        for(auto& wheel:c.state.wheels){
            auto& t=wheel.tire;
            out<<t.flatSpot()*1.e6<<" | ";
            require(t.kPa>250.&&!t.leak&&!t.runout,"Unexpected damage");
            require(abs?t.flatSpot()<.000002:t.flatSpot()>.00002,"Unexpected sector deficit");
        }
        out<<hits<<" | "<<strokes<<" |\n";
        require(abs?!hits&&!strokes:hits>16&&strokes>8,"Rolling beats after a locked stop");
        std::vector<int16_t> clip;play(audio,{},48000,&clip);
        wave(dir/(std::string(rubber::name(set))+(abs?"-abs.wav":"-locked.wav")),clip);
    }
}
void drill(std::ofstream& out,const fs::path& dir,int code){
    auto& preset=rubber::trials[rubber::frontLeak];
    auto g=std::make_unique<Game>();
    g->flags=Controls::Coast|Controls::Raw;
    preset.stage(*g,true);g->tireFault=code;
    auto& car=g->car;
    int wheel=Controls::damagedCorner(code),hand=wheel%2;
    Track audible,solo;
    pg::audio::Pickup mic;touch::Pickup grips;
    int start=-1,triggers=0,beats=0,after=0,whoosh=0;
    mic.sample(car);grips.sample(car.state,car.frame());
    touch::Synth controller;
    double near=0.,far=0.,peak=0.;
    for(int k=0;k<preset.steps;k++){
        g->tick(preset.drive(k));
        mic.sample(car);grips.sample(car.state,car.frame());
        auto sample=grips.take();
        if(sample.tires[wheel].attack[touch::AirLoss]){
            start=k;++triggers;
        }
        if(sample.tires[wheel].attack[touch::TireBeat]){
            ++beats;if(k>=4000)++after;
        }
        for(int j=0;j<4;j++)if(j!=wheel)
            require(sample.tires[j].attack[touch::AirLoss]+sample.tires[j].attack[touch::TireBeat]==0.,"Crossed tire cue");
        touch::Scene only;
        auto& impulse=only.tires[wheel].attack;
        impulse[touch::AirLoss]=sample.tires[wheel].attack[touch::AirLoss];
        impulse[touch::TireBeat]=sample.tires[wheel].attack[touch::TireBeat];
        only.scale({});
        controller.feed(only);
        touch::Samples drive[8];
        controller.render(drive,8);
        for(auto& q:drive){
            near+=sq(q[hand])+sq(q[hand+2]);far+=sq(q[1-hand])+sq(q[3-hand]);
            for(auto v:q){require(std::isfinite(v),"Invalid tactile command");peak=max(peak,abs(double(v)));}
        }
        if(k%5==4){
            auto m=mic.take(car,false,.66);audible.push_back(m);
            Mix x;x[Mix::Master]=.66;x[Mix::Rate]=1;
            for(int j=0;j<2;j++)x[Mix::AirL+j]=m[Mix::AirL+j];
            for(int effect:{Mix::Rupture,Mix::Thud})x.hits[effect]=m.hits[effect];
            if(x.hits[Mix::Rupture][hand]>0)whoosh++;
            solo.push_back(x);
            require(!mic.take(car,false,.66).hits[Mix::Rupture][hand],"Redrawing replay duplicated opening crack");
        }
    }
    std::vector<int16_t> clip;
    auto track=play(solo,tires(),48000,&clip);
    auto a=power(clip,hand),b=power(clip,1-hand);
    out<<"| "<<telemetry::wheel[wheel]<<" | "<<(code>4?"Slow":"Rapid")<<" | "<<start<<" | "<<beats<<" | "
       <<peak<<" | ";
    if(far<1.e-14)out<<"silent";else out<<sqrt(near/far);
    out<<" | "<<track.db()<<" | "<<a/b<<" |\n";out.flush();
    require(start==Game::faultAt&&triggers==1&&whoosh==1,"Tire onset at the exact input");
    require(a>1.3*b&&track.peak<.92&&track.rms()>.002,"Leak level or left/right image");
    require(near>2.*far&&peak<.96,"Grip direction or headroom");
    require(!after&&(code>4?!beats:beats>15),"Beat count after stop");
    auto muted=tires();muted.level[Mixer::Tire]=0;
    require(play(solo,muted).rms()==0.,"Tire fader");
    Mixer mono;mono.width=0;
    require(play(solo,mono).pan==0.,"Mono fold-down");
    if(code==2||code==4||code==6){
        auto prefix=dir/("leak-"+std::to_string(code));
        wave(prefix.string()+"-solo.wav",clip);clip.clear();
        play(audible,{},48000,&clip);wave(prefix.string()+".wav",clip);
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/rolling";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Rolling sound and grip commands\n\n";
        rows(out,dir);flats();coexistence(out);locked(out,dir);
        out<<"\n## Pressure loss\n\n"
             "A 100 km/h coast with the puncture on input 750 and braking at 3.5 s. "
             "Only the new effects contribute to these digital levels. Ratios compare RMS on the affected and opposite side. "
             "Silent means zero signal on the opposite grip from these effects alone. "
             "The haptic readings are commands before the device. The audio measurements precede the system mixer.\n\n"
             "| Wheel | Loss | Tick | Casing beats | Grip peak | Grip ratio | RMS dBFS | Audio ratio |\n"
             "|---|---|---:|---:|---:|---:|---:|---:|\n";
        for(int code=1;code<=8;code++)drill(out,dir,code);
        out<<"\nFlat spot tests at 4 and 14 turns per second in both directions, sample rates from 16 to 192 kHz, stereo and mono playback, tire isolation, tread wear, snow and lift passed.\n\nPASS\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
