#include "stream_audio.hpp"
#include <numeric>
using namespace pg;
using namespace pg::audio;
using namespace pg::audio::check;

namespace {
Mixer solo(Mixer::Source source){
    Mixer m;m.level.fill(0);m.level[source]=100;return m;
}

// Test the actual audio, including the final filter, volume and limiter.
// Ignore the first second while the motors and filters settle. Look for a
// regular beat in 10 ms RMS levels, and separately for a repeating waveform.
struct Repetition {
    double depth=0.,frequency=0.,correlation=0.;
    explicit Repetition(const std::vector<int16_t>& clip){
        constexpr int block=480*2;
        int n=int(clip.size()/block)-100;
        std::vector<double> levels(n);
        const auto* start=clip.data()+100*block;
        for(int i=0;i<n;++i){
            double sum=0.;
            for(int j=0;j<block;j++)sum+=sq(double(start[i*block+j]));
            levels[i]=sqrt(sum/block);
        }
        double mean=std::accumulate(levels.begin(),levels.end(),0.)/n;
        require(mean>1.,"Silent steady drive");
        for(int k=n/100;k<=n*30/100;k++){
            double x=0.,y=0.;
            for(int i=0;i<n;++i){
                double t=2.*pi*k*i/n;
                x+=(levels[i]-mean)*cos(t);
                y+=(levels[i]-mean)*sin(t);
            }
            double amplitude=2.*std::hypot(x,y)/(n*mean);
            if(amplitude>depth){depth=amplitude;frequency=k*100./n;}
        }
        // Fixed lags from 100 ms through two seconds. Two channels and
        // a subset of the samples keep this cheap on the target Mac.
        for(int lag=10;lag<=200;lag++){
            double a=0.,b=0.,ab=0.;
            for(int i=0;i<(n-lag)*block;i+=31){
                double x=start[i],y=start[i+lag*block];
                a+=x*x;b+=y*y;ab+=x*y;
            }
            correlation=max(correlation,abs(ab)/sqrt(a*b));
        }
    }
};

void cruise(const fs::path& dir,std::ofstream& out){
    out<<"# Sustained driving sound\n\n"
          "The car approaches 16 m/s on level ground with Road tires. The mixer holds the six-second reading "
          "for 16 seconds and discards the first second for the rhythm checks. The beat column gives the "
          "largest sinusoidal variation in 10 ms stereo RMS between 1 and 30 Hz, relative to its mean. "
          "Correlation compares the waveform at delays from 100 ms to two seconds.\n\n"
          "| Surface | Speed (m/s) | Mix (dBFS) | Motor (dBFS) | Beat | Beat frequency (Hz) | Maximum correlation |\n"
          "|---|---:|---:|---:|---:|---:|---:|\n";
    for(auto type:{Surface::Dry,Surface::Snow,Surface::Mud,Surface::Gravel}){
        Setup setup;setup.road.layout=Fixture::Level;setup.road.constant=type;
        Car car(setup);car.place({},0.,16.);
        Pickup mic;mic.sample(car);
        Track moving;
        for(int i=0;i<600;i++){
            for(int j=0;j<5;j++){
                Controls c;c.flags=Controls::Coast|Controls::Raw;c.power=sat((16.04-car.speed())*.55);
                car.step(c);mic.sample(car);
            }
            auto m=mic.take(car,false,.66);
            if(i>=100)moving.push_back(m);
        }
        auto saved=car.hash();
        auto m=moving.back();
        auto motor=play(moving,solo(Mixer::Motor));
        std::vector<int16_t> tape;
        auto mix=play(Track(1600,m),{},48000,&tape);
        Repetition pulse(tape);
        out<<"| "<<material(type).name<<" | "<<m[Mix::Velocity]<<" | "<<mix.db()<<" | "<<motor.db()
           <<" | "<<100.*pulse.depth<<"% | "<<pulse.frequency<<" | "<<pulse.correlation<<" |\n";
        out.flush();
        require(car.hash()==saved&&car.healthy()&&car.speed()>15.,"Cruise state changed");
        require(mix.db()>-44.&&mix.db()<-24.&&mix.peak<.65,"Cruise level");
        require(motor.db()<mix.db()-20.,"Cruise motor dominates the road");
        require(pulse.depth<.08&&pulse.correlation<.04,"Repeated beat or tone in a steady drive");
        auto surface=solo(Mixer::SurfaceNoise);
        auto reference=play(Track(150,m),surface);
        for(int hz:{16000,44100,96000,192000}){
            auto other=play(Track(150,m),surface,hz);
            require(abs(other.db()-reference.db())<4.,"Surface level changed across sample rates");
        }
        if(type==Surface::Dry)wave(dir/"cruise.wav",tape);
    }
}

void forces(std::ofstream& out){
    Car car;
    auto& rear=car.state.ev.motor[1];
    auto power=[&](double hz,double torque){
        rear.shaft=hz*2*pi;rear.torque=torque;
        auto m=measure(car,false,.66);
        return play(Track(150,m),solo(Mixer::Motor));
    };
    auto pull=power(91.,234.),higher=power(160.,234.);
    auto regen=power(91.,-234.),reverse=power(-91.,-234.);
    require(pull.db()>-49.&&pull.rms()>regen.rms()*1.15&&regen.db()>-55.,"Drive and regen contrast");
    require(higher.treble()>pull.treble()*1.2&&reverse.rms()==pull.rms(),"Shaft speed or power direction");
    require(power(0.,187.).peak==0.&&power(141.,0.).peak==0.,"Stalled or coasting motor tone");

    // One tire straddling a boundary. Move the load from one half of
    // the patch to the other without changing the displayed surface.
    auto& w=car.state.wheels[0];
    w.material=Surface::Snow;w.surfaceSpeed=8.;w.load=4100.;
    auto& b=w.tire.band;
    b[0].surface=Surface::Snow;b[1].surface=Surface::Mud;
    auto patch=[&](double left){
        b[0].load=w.load*left;b[1].load=w.load*(1.-left);
        return measure(car,false,.66);
    };
    auto snow=patch(1.),both=patch(.5),mud=patch(0.);
    require(!snow[Mix::MudL]&&!mud[Mix::PowderL]&&both[Mix::MudL]>.1&&both[Mix::PowderL]>.1&&
            both[Mix::PowderL]*2==snow[Mix::PowderL]&&both[Mix::MudL]*2==mud[Mix::MudL],"Footprint weighting");
    require(!both[Mix::PowderR]&&!both[Mix::MudR],"Contact jumped across the car");
    auto sound=solo(Mixer::SurfaceNoise);
    w.detached=true;
    require(play(Track(50,patch(.5)),sound).peak==0.,"Detached tire left a surface voice");
    w.detached=false;w.load=0.;
    require(play(Track(50,patch(.5)),sound).peak==0.,"Airborne tire left a surface voice");
    out<<"\nWith one rear shaft at 91 Hz and 234 Nm, drive measured "<<pull.db()<<" dBFS and regeneration "
       <<regen.db()<<" dBFS. A free shaft and a stalled motor were silent. Mixed tread contacts, lift, "
         "detachment and surface levels at 16, 44.1, 48, 96 and 192 kHz passed.\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/driving-sound";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        cruise(dir,out);forces(out);
        require(bool(out),"No driving sound report");
        std::cout<<"Sustained driving audio passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
