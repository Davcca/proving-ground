#include "game.hpp"
#include "weather.hpp"
#include "haptics.hpp"
#include "stream_audio.hpp"
using namespace pg;
using namespace pg::audio;
using namespace pg::audio::check;

namespace {
Mixer solo(int source){
    Mixer result;
    result.level.fill(0);
    if(source>=0)result.level[source]=100;
    return result;
}
// Isolate roof impacts and wiper reversal on a stationary cabin. No
// drive, suspension, tire or motor channels should be present.
Track parked(Weather sky){
    Setup s;
    s.road.weather=sky;
    auto car=std::make_unique<Car>(s);
    car->station(Location::Straight,false);
    Track out;
    for(int i=0;i<320;++i){
        car->state.clock=i*.01;
        auto m=measure(*car,true,.66);
        require(!m[Mix::PoolL]&&!m[Mix::PoolR]&&!m[Mix::WetL]&&!m[Mix::WetR],"Moving water at rest");
        if(sky==Weather::Rain||sky==Weather::Downpour||sky==Weather::Snow){
            auto blade=weather::wipers(sky,car->state.clock);
            if(abs(blade.speed())>.05)
                require((m[Mix::StrokeL]>m[Mix::StrokeR])==(blade.position()>.53/1.18),"Wiper pan and visible arms");
            if(blade.elapsed>=blade.duration)require(m[Mix::StrokeL]==0&&m[Mix::StrokeR]==0,"Moving during park");
        }
        out.push_back(m);
    }
    return out;
}
struct Entry {
    int tick[4]{};
    double film[4]{},edge[4]{},loss[4]{};
    int total=0;
    Track stereo;
};
Entry straight(Weather sky,int worn,int kmh,int ticks){
    Entry item;
    auto game=std::make_unique<Game>();
    auto& g=*game;
    g.flags=Controls::Raw|Controls::Coast;
    g.setup.road.weather=sky;
    g.setup.load.worn=worn;
    g.restart(Mode::Free,Location::Straight,true,kmh);
    touch::Pickup pickup;
    pickup.sample(g.car);pickup.take();
    double previous[4]{};
    int last[4]{};
    for(int tick=1;tick<=ticks;++tick){
        Driver d{};d.analog=true;
        g.tick(d);
        pickup.sample(g.car);
        auto m=pickup.take();
        if(tick%5==0)item.stereo.push_back(measure(g.car,false,.66));
        auto film=g.run.channels(tick,telemetry::Film);
        auto loss=g.run.channels(tick,telemetry::Hydro);
        auto sound=measure(g.car,false,.66);
        for(int i=0;i<4;i++){
            double shot=m.tires[i].attack[touch::Splash];
            if(shot>0.){
                require(!last[i]||tick-last[i]>89,"Water edge repeated while inside a pool");
                require(film[i]>=2.599&&previous[i]<2.601,"Edge did not match contact film");
                require(sound[Mix::PoolL+i%2]>0.,"Missing matching side in water audio");
                require(g.car.state.wheels[i].load>200.,"Unloaded vibration");
                if(!last[i]){
                    item.tick[i]=tick;item.edge[i]=shot;
                    item.film[i]=film[i];item.loss[i]=loss[i];
                }
                last[i]=tick;++item.total;
            }
            previous[i]=film[i];
        }
    }
    return item;
}
void quietFilm(){
    // Exercise every slider gain through the handoff to the four channels.
    for(int gain=0;gain<=150;gain+=5){
        touch::Settings high;
        high.percent.fill(150);
        high.percent[0]=gain;
        touch::Scene m;
        for(auto& c:m.tires){
            c.level[touch::Film]=1.;
            c.level[touch::WheelHz]=14.;
            c.level[touch::Speed]=29.;
        }
        m.scale(high);m.crisp=true;
        touch::Synth s;
        touch::Samples a[31]{};
        for(int p=0;p<55;p++){
            s.feed(m);s.render(a,31);
            for(int j:{0,1})require(s.takePad(j).shape==touch::Pad::Quiet,"Film masks the attack pad");
        }
        if(gain>=70){
            m.tires[1].hit(touch::Splash,.41);
            s.feed(m);s.render(a,31);
            require(s.takePad(0).shape==touch::Pad::Quiet&&s.takePad(1).shape!=touch::Pad::Quiet,
                    "Right front pad fires only at entry");
        }
    }
}
double command(int i,double amount){
    touch::Scene m;
    m.tires[i].hit(touch::Splash,amount);
    auto silent=m;
    touch::Settings settings;
    settings.percent[touch::RoadFeel]=0;silent.scale(settings);
    require(silent.peak()==0.,"Surface slider does not mute water");
    m.scale({});
    touch::Synth synth;
    synth.feed(m);
    touch::Samples a[512]{};
    synth.render(a,512);
    double peak=0.;
    for(size_t k=0;k<std::size(a);++k){
        for(int j=0;j<4;++j){
            double value=abs(a[k][j]);
            if(j%2!=i%2)require(value==0.,"Water edge arrived on opposite side");
            if(k>=150)require(value<1.e-6,"Sustained vibration from one pool edge");
            if(j>=2)peak=max(peak,value);
        }
    }
    require(peak>.03,"Missing grip command");
    return peak;
}
}
int main(int argc,char** argv){
    try{
        quietFilm();
        fs::path dir=argc>1?argv[1]:"runs/showers";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(4)<<"# Rain, wipers and water entry\n\n"
            "The first five checks use a stationary car with only its weather clock advanced. "
            "Audio is captured before the system mixer at 48 kHz stereo. Master volume is 66%. "
            "The last two columns solo the road and body buses. Silence is shown as −180 dB.\n\n"
            "| Weather | Mix dB | Peak | Road dB | Body dB |\n"
            "|---|---:|---:|---:|---:|\n";
        std::vector<int16_t> waveData;
        double last=0.;
        for(auto sky:{Weather::Clear,Weather::Rain,Weather::Downpour,Weather::Snow,Weather::Frost}){
            auto parkedCar=parked(sky);
            auto mix=play(parkedCar,{},48000,&waveData);
            auto roof=play(parkedCar,solo(Mixer::SurfaceNoise));
            auto blades=play(parkedCar,solo(Mixer::Body));
            out<<"| "<<weather::name(sky)<<" | "<<mix.db()<<" | "<<mix.peak<<" | "<<roof.db()<<" | "<<blades.db()<<" |\n";out.flush();
            require(play(parkedCar,solo(-1)).peak==0.,"Audible at zero source levels");
            if(sky==Weather::Clear||sky==Weather::Frost)
                require(mix.peak==0.,"Stationary clear or frozen car emits rain");
            else{
                require(blades.rms()>.0001&&blades.pan>0.,"No wiper detail");
                if(sky==Weather::Snow)require(roof.peak==0.,"Liquid rain during snow");
                else{
                    require(roof.rms()>max(.001,last*1.25)&&roof.pan>0.,"Roof detail or downpour contrast");
                    last=roof.rms();
                }
            }
            if(sky==Weather::Downpour){
                Mixer mono{};mono.width=0;
                require(play(parkedCar,mono).pan==0.,"Mono spread in downpour");
                for(int hz:{16000,22050,44100,88200,96000,192000}){
                    auto other=play(parkedCar,{},hz);
                    require(abs(other.db()-mix.db())<6.,"Rain level across output rates");
                }
            }
        }
        out<<"\nStarting on the main straight at 100 km/h, coast for 2.8 seconds. "
            "The haptic columns describe digital commands before device playback. "
            "Each command is isolated and rendered at 4 kHz. Only the matching hand may receive it.\n\n"
            "| Tread mm | Tire | First entry ms | Film mm | Grip loss % | Attack | Grip peak |\n"
            "|---:|---|---:|---:|---:|---:|---:|\n";
        for(int worn:{0,55}){
            auto entry=straight(Weather::Downpour,worn,100,1400);
            for(int i=0;i<4;i++){
                require(entry.tick[i]>0,"No first edge");
                auto peak=command(i,entry.edge[i]);
                out<<"| "<<(71-worn)*.1<<" | "<<telemetry::wheel[i]<<" | "<<2*entry.tick[i]<<" | "
                   <<entry.film[i]<<" | "<<entry.loss[i]<<" | "<<entry.edge[i]<<" | "<<peak<<" |\n";
                out.flush();
            }
            require(entry.tick[0]<entry.tick[1]&&entry.tick[2]<entry.tick[3],"Wrong leading hand");
            for(int i=0;i<2;++i){
                int spread=entry.tick[i+2]-entry.tick[i];
                require(spread>39&&spread<68,"Front and rear edges arrived out of wheelbase order");
            }
            auto samples=play(entry.stereo,{},48000,&waveData);
            require(samples.pan>0.&&samples.rms()>.01,"No spray audio in drive");
        }
        for(auto sky:{Weather::Clear,Weather::Rain,Weather::Snow,Weather::Frost})
            require(straight(sky,0,100,850).total==0,"Water edge on a uniform surface");
        require(straight(Weather::Downpour,55,14,3500).total==0,"Hydro edge at walking speed");
        out<<"\nNo entry cue on the other four versions of the straight, or at 14 km/h. "
            "The road slider muted the cue. At every five-point master step up to 150%, continuous film alone left the trackpads free for the entry. The stationary downpour also passed at 16, 22.05, 44.1, 88.2, 96 and 192 kHz.\n";
        wave(dir/"weather.wav",waveData);
        std::cout<<"Audio and four-corner haptic signals checked\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
