#include "sound.hpp"
#include "apron_driver.hpp"
#include "lab.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <vector>
#include <stdexcept>
using namespace pg;
using namespace pg::audio;
namespace fs=std::filesystem;
namespace {
constexpr int rate=48000;
void wav(fs::path file,const std::vector<int16_t>& data){
    std::ofstream out(file,std::ios::binary);
    auto u32=[&](uint32_t x){out.write(reinterpret_cast<const char*>(&x),4);};
    auto u16=[&](uint16_t x){out.write(reinterpret_cast<const char*>(&x),2);};
    uint32_t size=uint32_t(data.size()*2);
    out.write("RIFF",4);u32(size+36);out.write("WAVEfmt ",8);u32(16);
    u16(1);u16(2);u32(rate);u32(rate*4);u16(4);u16(16);
    out.write("data",4);u32(size);
    out.write(reinterpret_cast<const char*>(data.data()),size);
}
struct Level {
    double power=0,peak=0,difference=0,dc=0;
    int n=0;
    void add(double l,double r){
        if(!std::isfinite(l)||!std::isfinite(r))throw std::runtime_error("nonfinite audio");
        power+=sq(l)+sq(r);peak=max({peak,abs(l),abs(r)});dc+=l+r;
        difference+=sq(l-r);n+=2;
    }
    double rms()const{return sqrt(power/n);}
    double db()const{return 20*std::log10(max(1.e-8,rms()));}
};
bool playArea(std::ostream& report,fs::path dir){
    bool pass=true;
    std::vector<int16_t> track;
    report<<"\n## The Apron\n\nSynthesis from momentum changes at each drum, pin and ball. "
        "The pickup includes travel time across the slab. The counts measure 10 ms output buffers with new sounds, "
        "including the ones after the car has stopped. Levels are isolated stereo prop peaks.\n\n"
        "|Game|Drum|Pin|Rim|Ball|After stop|Peak|\n|---|---:|---:|---:|---:|---:|---:|\n";
    auto player=std::make_unique<Game>();
    for(auto id:{0,1,2,3,4,5}){
        auto& g=*player;
        apron::demo::prepare(g,id);
        audio::Pickup mic;
        mic.sample(g.car);
        Synth sound;
        std::array<int,Mix::Events> count{};
        Level measured;
        int parked=0;
        for(int i=0;i<2200;i++){
            for(int j=0;j<5;j++){
                g.tick(apron::demo::controls(g));mic.sample(g.car);
            }
            Mix isolated;
            isolated[Mix::Master]=.81;isolated[Mix::Rate]=1.;
            auto signal=mic.take(g.car,false,1.);
            for(int b=Mix::Barrel;b<=Mix::Ball;b++){
                auto hit=signal.hits[b];
                if(hit[0]||hit[1]){
                    ++count[b];
                    if(abs(g.car.speed())<.18)++parked;
                    if(g.round.first<0||!g.car.state.markers.count){
                        std::cerr<<"Early prop sound "<<id<<"  "<<g.round.nose<<"  "<<g.car.state.markers.count<<"\n";
                        pass=false;
                    }
                }
                isolated.hits[b]=hit;
            }
            pass&=mic.take(g.car,false,1.).hits==Mix::Hits{};
            sound.publish(isolated);
            float left[480],right[480];
            sound.render(left,right,480,rate);
            for(int k=0;k<480;k++){
                measured.add(left[k],right[k]);
                if(g.round.first>=0){
                    track.push_back(int16_t(left[k]*32767));
                    track.push_back(int16_t(right[k]*32767));
                }
            }
            if(g.round.after()>.4)break;
        }
        report<<"|"<<start(g.loc).label;
        for(int i=Mix::Barrel;i<=Mix::Ball;i++)report<<"|"<<count[i];
        report<<"|"<<parked<<"|"<<measured.peak<<"|\n";
        pass&=measured.peak>.037&&measured.peak<.90&&g.round.finished();
        if(id==0||id==4)pass&=count[Mix::Barrel]>=7;
        if(apron::ballEvent(id))pass&=count[Mix::Ball]>=2;
        if(id==1||id==5)pass&=count[Mix::Pin]+count[Mix::PinTip]>=7&&parked>=5;
        // A seek from a moving frame back to an earlier one is silent.
        auto seek=std::make_unique<Car>();
        g.run.seek(*seek,g.round.first+100);
        mic.sample(*seek);
        pass&=mic.take(*seek,false,1.).hits==Mix::Hits{};
        if(!pass){std::cerr<<"Failed sound after game "<<id<<"\n";return false;}
    }
    wav(dir/"apron.wav",track);
    return pass;
}
bool mechanisms(std::ostream& report,fs::path dir){
    bool pass=true;
    std::vector<int16_t> track;
    report<<"\n## Doors and lids\n\n"
            "One 10 ms output buffer collects five 2 ms updates. The trigger edges are deliberately placed before the last update. "
            "The spindle level comes from actual angular speed. Channel levels below are measured on the stereo output.\n\n"
            "|Part|Release|Check|Latch|Breaks|Spindle|Left RMS|Right RMS|Peak|\n"
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int id=1;id<=6;id++){
        Synth sound;
        auto car=std::make_unique<Car>();auto& c=*car;
        c.spec.road.layout=Fixture::Level;c.place({34.,19.,0.},.62);
        audio::Pickup mic;mic.sample(c);
        Level measured;
        std::array<int,Mix::Events> count{};
        double motor=0.,power[2]{},peakAir=0.;
        for(int k=0;k<4000;k++){
            Controls u=Launch::neutral;
            if(k==100||k==2140)u.flags|=Controls::FrontLeft<<(id-1);
            c.step(u);mic.sample(c);
            auto m=mic.take(c,true,.66);
            for(int j=0;j<Mix::Events;j++)
                count[j]+=m.hits[j][0]>0.f||m.hits[j][1]>0.f;
            sound.publish(m);
            if(k==100){
                // Repeated drawing of the same state during slow motion.
                mic.sample(c);
                auto next=mic.take(c,true,.66);
                pass&=next.hits==Mix::Hits{};
                sound.publish(next);
            }
            motor=max(motor,double(m[Mix::Spindle]));
            peakAir=max({peakAir,double(m[Mix::VentL]),double(m[Mix::VentR])});
            if(k%5!=4)continue;
            float left[480],right[480];
            sound.render(left,right,480,rate);
            for(int j=0;j<480;j++){
                measured.add(left[j],right[j]);
                power[0]+=sq(left[j]);power[1]+=sq(right[j]);
                if(id<=2||id==6){
                    track.push_back(int16_t(left[j]*32767));
                    track.push_back(int16_t(right[j]*32767));
                }
            }
            if(k==104)pass&=measured.peak>.035;
        }
        report<<'|'<<panelName(Panel(id))<<'|'<<count[Mix::Release]<<'|'<<count[Mix::Detent]<<'|'
              <<count[Mix::Seat]<<'|'<<count[Mix::Tear]<<'|'<<motor<<'|'<<sqrt(power[0]*2/measured.n)
              <<'|'<<sqrt(power[1]*2/measured.n)<<'|'<<measured.peak<<"|\n";
        pass&=count[Mix::Release]==1&&count[Mix::Seat]==1&&count[Mix::Detent]==1&&!count[Mix::Tear]&&
              !count[Mix::Contact]&&!count[Mix::Valve]&&measured.peak<.85&&measured.peak>.07;
        if(id<=4)pass&=power[(id-1)%2]>2.*power[id%2]&&peakAir>.8;
        else pass&=peakAir==0.;
        pass&=id==6?motor>.55:motor==0.;
    }
    wav(dir/"closures.wav",track);
    report<<"\n## Brake modulation\n\n";
    for(int disabled:{0,1}){
        auto car=std::make_unique<Car>();auto& c=*car;
        c.spec.road.layout=Fixture::Level;c.spec.road.constant=Surface::Wet;c.place({},0.,20.);
        audio::Pickup mic;mic.sample(c);
        int clicks=0,first=-1;
        for(int k=0;k<1800;k++){
            Controls u{0.,0.,1.,0.,1,Controls::Raw};
            if(disabled)u.flags|=Controls::NoABS;
            c.step(u);mic.sample(c);
            auto m=mic.take(c,true,.66);
            if(m.hits[Mix::Valve][0]){
                if(!clicks)first=(k+1)*2;
                ++clicks;
            }
            if(disabled)pass&=m[Mix::ABS]==0.f;
        }
        report<<"On the wet stop with ABS "<<(disabled?"off":"on")<<" the sound pickup recorded "<<clicks<<" valve events";
        if(clicks)report<<", the first at "<<first<<" ms";
        report<<".\n\n";
        pass&=disabled?clicks==0:clicks>0;
    }
    return pass;
}
bool sampleRates(std::ostream& report){
    bool ok=true;
    double peak=0.;
    for(int hz:{16000,44100,48000,96000})for(double pace:{.0625,.5,1.,2.}){
        Synth sound;
        Mix m;m[Mix::Master]=.66;m[Mix::Rate]=pace;
        float l[256],r[256];
        sound.publish(m);
        for(int i=0;i<48;i++)sound.render(l,r,256,hz);
        m.hits[Mix::Seat][0]=1.f;
        sound.publish(m);m.hits={};sound.publish(m);
        Level gate;
        for(int i=0;i<3;i++){
            sound.render(l,r,256,hz);
            for(int j=0;j<256;j++){gate.add(l[j],r[j]);ok&=r[j]==0.f;}
        }
        ok&=gate.peak>.02&&gate.peak<.7;peak=max(peak,gate.peak);
        m.hits[Mix::Tear][1]=1.f;sound.publish(m);sound.publish({});
        // Simulate pausing a device before it renders a muted buffer.
        m.hits={};sound.publish(m);
        for(int i=0;i<100;i++){
            sound.render(l,r,256,hz);
            for(int j=0;j<256;j++)ok&=r[j]==0.f&&std::isfinite(l[j]);
        }
        for(float x:l)ok&=abs(x)<.0001;
    }
    report<<"At 16, 44.1, 48 and 96 kHz and four playback speeds, the peak isolated latch level was "
          <<peak<<". The test mutes a queued event and closes and reopens the output gate between callbacks.\n\n";
    return ok;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/sound";fs::create_directories(dir);
    std::ofstream report(dir/"report.md");
    report<<std::fixed<<std::setprecision(4)<<"# Sound synthesis\n\n48 kHz stereo. Level measured on float samples before the OS mixer, 66% game volume. Files in the test output cover launch and lift, braking, water, rough road, a curb and a barrier.\n\n";
    report<<"|Input|RMS dBFS|Peak|Mean|Channel difference RMS|Motor shaft peak Hz|Peak slip voice|Peak impact voice|\n|---|---:|---:|---:|---:|---:|---:|---:|\n";
    bool pass=true;
    std::vector<int16_t> track;
    double baseline=0,inside=0,water=0,hit=0;
    for(int k=0;k<8;k++){
        Synth synth;audio::Pickup mic;
        auto name=std::array{"Rest","Launch","Wet straight","Dry straight","In cabin","Curb","Barrier","Washboard"}[k];
        Car car;
        auto loc=std::array{Location::Straight,Location::Straight,Location::Wet,Location::Straight,Location::Straight,Location::Curb,Location::Wall,Location::Ride}[k];
        car.station(loc,k>1);
        mic.sample(car);
        Level level;
        int seconds=std::array{1,9,3,3,3,7,11,8}[k];
        double hz=0,skid=0,impact=0;
        float L[480],R[480];
        for(int i=0;i<100*seconds;i++){
            Controls in;
            if(k==1){in.power=i<460;in.brake=i>580;}
            if(k>=2)in.gear=0;
            for(int j=0;j<5;j++){car.step(in);mic.sample(car);}
            auto mix=mic.take(car,k==4,.66);
            hz=max(hz,double(mix[Mix::RearHz]));
            skid=max(skid,double(mix[Mix::LeftSkid]));
            impact=max({impact,double(mix[Mix::Impact]),double(mix[Mix::ThumpL])});
            synth.publish(mix);synth.render(L,R,480,rate);
            double env=min(1.,min(i/8.,(seconds*100-i-1)/8.));
            for(int j=0;j<480;j++){
                level.add(L[j],R[j]);
                if(k==0||k==4||(k==6&&i<670)||(k==5&&i<300))continue;
                track.push_back(int16_t(L[j]*env*32767));
                track.push_back(int16_t(R[j]*env*32767));
            }
        }
        report<<"|"<<name<<"|"<<level.db()<<"|"<<level.peak<<"|"<<level.dc/level.n<<"|"<<sqrt(level.difference*2/level.n)<<"|"<<hz<<"|"<<skid<<"|"<<impact<<"|\n";
        pass&=level.peak<1.&&abs(level.dc/level.n)<.004;
        if(k==0)pass&=level.db()< -70;
        else pass&=level.db()> -65&&level.difference>0;
        if(k==1)pass&=hz>110;
        if(k==2)water=level.rms();
        if(k==3)baseline=level.rms();
        if(k==4)inside=level.rms();
        if(k==6)hit=impact;
        synth.publish({});
        for(int j=0;j<35;j++)synth.render(L,R,480,rate);
        for(float x:L)pass&=abs(x)<.00001;
    }
    wav(dir/"drive.wav",track);
    pass&=water>baseline&&baseline>inside&&hit>.1;
    auto bench=std::make_unique<ImpactLab>();
    report<<"\nLab playback closes the stereo signal path from a solved, scrub-able clip. Each row uses the same fixed-step clock as playback.\n\n";
    report<<"|Test|Rate|RMS dBFS|Peak|Crush|Glass|Trim|Restraint|Pan|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    track.clear();
    for(auto which:{ImpactCase::Side,ImpactCase::Passenger,ImpactCase::Wall,ImpactCase::Corner}){
        Launch task{which};
        task.kmh=task.reference();
        bench->prepare(task,{});
        for(double speed:{1.,.0625}){
            Synth sound;Level levels;audio::Pickup mic;
            bench->seek(0);bench->playing=true;bench->rate=speed;
            mic.sample(bench->view);
            Mix peak;
            while(bench->playing){
                int begin=bench->index;
                bench->advance(.01);
                for(int i=begin+1;i<=bench->index;i++)mic.sample(bench->clip.frames[i],bench->clip.frame(i));
                auto m=mic.take(bench->view,false,.66,speed);
                for(int i=Mix::Crush;i<=Mix::Pan;i++)if(abs(m[i])>abs(peak[i]))peak[i]=m[i];
                float l[480],r[480];
                sound.publish(m);sound.render(l,r,480,rate);
                for(int i=0;i<480;i++){
                    levels.add(l[i],r[i]);
                    if(which==ImpactCase::Side||which==ImpactCase::Wall){
                        track.push_back(int16_t(l[i]*32767));
                        track.push_back(int16_t(r[i]*32767));
                    }
                }
            }
            report<<"|"<<task.title()<<"|"<<speed<<"|"<<levels.db()<<"|"<<levels.peak;
            for(int i=Mix::Crush;i<=Mix::Pan;i++)report<<"|"<<peak[i];
            report<<"|\n";
            pass&=levels.peak<.95&&levels.db()>-52&&abs(levels.dc/levels.n)<.004;
            pass&=peak[Mix::Crush]>.3&&peak[Mix::Brittle]>.3&&peak[Mix::Inflator]>.25;
            if(task.side())pass&=peak[Mix::Pan]*task.hand()>.3;
            if(which==ImpactCase::Wall)pass&=peak[Mix::Clips]>.36;
        }
    }
    wav(dir/"lab.wav",track);
    pass&=mechanisms(report,dir);
    pass&=sampleRates(report);
    pass&=playArea(report,dir);
    report<<"\n"<<(pass?"PASS":"FAIL")<<" signal bounds, rest, stereo, wet-road increase, cabin filtering, speed-dependent motor, impact and mute. The sounds are generated from vehicle state with estimated timbre.\n";
    return pass?0:1;
}
