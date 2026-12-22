#include "audition.hpp"
#include "stream_audio.hpp"
using namespace pg;
using namespace pg::audio;
using namespace pg::audio::check;
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/listen";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(4)<<"# Sound and surfaces\n\n"
             "These are the game's in-menu examples. Each uses an independent car, solved at 500 Hz and sampled "
             "at 10 ms intervals for this check. Output is 48 kHz stereo before the system mixer. "
             "Master volume is 66%. The solo column plays just the indicated source.\n\n"
             "| Example | Selected sound | Mix dBFS | Solo dBFS | Full peak | Night peak | Stereo difference RMS |\n"
             "|---|---|---:|---:|---:|---:|---:|\n";
        std::vector<int16_t> audio;
        for(int id=0;id<=Audition::Terrain;++id){
            Audition test{Audition::Clip(id)};
            auto name=Audition::title[id];
            Track track;
            Mix top;
            bool submerged=false,passed=false;
            for(int i=0;i<500;i++){
                require(test.car.healthy(),"Unhealthy preview car");
                auto m=test.take(.66);
                for(int k=0;k<Mix::Count;k++)top[k]=max(top[k],m[k]);
                if(m[Mix::WetL]>.32)submerged=true;
                if(submerged&&m[Mix::WetL]<.08)passed=true;
                track.push_back(m);
                if(i!=499)require(test.advance(.01),"Example ended early");
            }
            require(test.step==2495&&!test.advance(.02),"Preview clock");
            int source=std::array{Mixer::Tire,Mixer::Tire,Mixer::SurfaceNoise,Mixer::Motor,Mixer::Air,Mixer::Body,Mixer::SurfaceNoise}[id];
            Mixer single;single.level.fill(0);single.level[source]=100;
            Mixer mono;mono.width=0;
            Mixer night;night.night=1;
            auto normal=play(track,{},48000,&audio);
            auto quiet=play(track,night),isolated=play(track,single);
            out<<"| "<<name<<" | "<<std::array{"Slip and ABS","Road","Motors","Wind","Body"}[source]<<" | "
               <<normal.db()<<" | "<<isolated.db()<<" | "<<normal.peak<<" | "<<quiet.peak<<" | "
               <<std::sqrt(2*normal.pan/normal.n)<<" |\n";out.flush();
            require(normal.peak>.012&&isolated.db()>-58.,"Missing selected sound");
            require(quiet.peak<=normal.peak&&normal.pan>0.&&play(track,mono).pan==0.,"Stereo or night mix");
            single.level[source]=0;
            require(play(track,single).peak==0.,"Muted source leaked into output");
            if(id==Audition::Slide)require(top[Mix::FrostL]>.5&&top[Mix::LeftSkid]==0.,"Ice used the dry squeal");
            if(id==Audition::Airflow)require(top[Mix::VentL]>.09&&top[Mix::VentR]==0.,"Missing driver-side wind");
            if(id==Audition::Ford){
                require(submerged&&passed&&test.car.frame().p.x<862.&&
                    top[Mix::Crush]==0&&test.car.damage()<.001,"Water crossing needs a clean exit");
                require(isolated.rms()>.39*normal.rms()&&top[Mix::WetL]>.6,"Road preview lacks spray");
            }
            if(id==Audition::Brakes)require(top[Mix::ABS]>.1,"No brake intervention");
            if(id==Audition::Terrain){
                require(top[Mix::PackSnowL]>.65&&top[Mix::PackMudR]>.65&&
                        !top[Mix::PowderR]&&!top[Mix::MudL],"Terrain preview crossed the centre line");
                require(track[115][Mix::PowderL]>.1&&track[355][Mix::MudR]>.1&&
                        test.car.damage()==0.,"Wrong surface timing or damage in preview");
            }
            if(id==Audition::Pole){
                require(top[Mix::Crush]>.2&&normal.peak>.5&&quiet.peak<normal.peak*.64,"Night range reduction");
                for(int hz:{16000,22050,32000,44100,88200,96000,192000}){
                    auto other=play(track,{},hz);
                    require(other.db()>-55.&&other.peak>.2,"Audio sample rate");
                }
            }
        }
        wave(dir/"examples.wav",audio);audio.clear();
        out<<"\nEach example fades in and out over five seconds. Mono delivered identical samples on both sides. Muting all "
              "five sources gave exact silence, including contact events. Both meters matched every output buffer. "
              "The pole test also passed at 16, 22.05, 32, 44.1, 88.2, 96 and 192 kHz.\n\n"
              "## Traction control off, full power\n\n"
              "The car starts on level ground at 12 m/s. Only the tire and road sources play. "
              "The last column is RMS sample-to-sample change divided by RMS signal, a rough measure of high frequencies.\n\n"
              "| Surface | Peak slip m/s | Peak tire power kW | Mix dBFS | Tire only dBFS | Relative change |\n"
              "|---|---:|---:|---:|---:|---:|\n";
        std::vector<double> timbre;
        for(Surface type:{Surface::Dry,Surface::Wet,Surface::Ice,Surface::Snow,Surface::Gravel,Surface::Mud,Surface::Water,Surface::Rock}){
            Setup setup;setup.road.layout=Fixture::Level;setup.road.constant=type;
            Car car(setup);car.place({},0.,12.);
            Mix top;
            double spin=0,power=0;
            Track track;
            for(int i=0;i<300;i++){
                Controls u;
                u.power=(i>=15&&i<=235);u.flags=Controls::NoTC|Controls::Coast;
                for(int t=0;t<5;t++){
                    car.step(u);
                    for(auto& wheel:car.state.wheels){
                        power=max(power,wheel.slipPower);
                        spin=max(spin,abs(wheel.slip*max(1.25,abs(wheel.surfaceSpeed))));
                    }
                }
                auto m=measure(car,false,.66*smooth(0.,13.,i)*(1.-smooth(281.,299.,i)));
                for(int j=0;j<Mix::Count;j++)top[j]=max(top[j],m[j]);
                track.push_back(m);
            }
            Mixer m;m.level={100,100,0,0,0};
            require(Mixer::unpack(m.pack())==m,"Balance packing");
            auto full=play(track,m,48000,&audio);
            m.level[Mixer::SurfaceNoise]=0;auto skid=play(track,m);
            out<<"| "<<material(type).name<<" | "<<spin<<" | "<<power*.001<<" | "<<full.db()<<" | "
               <<skid.db()<<" | "<<full.treble()<<" |\n";out.flush();
            if(type==Surface::Snow)require(top[Mix::SnowSlipL]>.1&&top[Mix::PowderL]>.1&&top[Mix::LeftSkid]==0.,"Snow voice");
            if(type==Surface::Gravel)require(top[Mix::ShaleL]>.1&&top[Mix::LooseL]>.1,"Gravel voice");
            if(type==Surface::Mud)require(top[Mix::MudSlipL]>.1&&top[Mix::MudL]>.1&&
                !top[Mix::PowderL]&&!top[Mix::LooseL],"Mud reused snow or stone");
            if(type==Surface::Ice)require(top[Mix::FrostL]>.5&&top[Mix::WetL]<.1,"Frost voice");
            if(type==Surface::Water)require(top[Mix::WetL]>.45,"Spray voice");
            require(full.db()>-60&&full.db()<-8,"Tire level");
            timbre.push_back(full.treble());
        }
        wave(dir/"surfaces.wav",audio);
        require(timbre[2]>timbre[3]*1.18&&timbre[4]>timbre[3]*1.08,"Weak material distinction");
        // On a dry steering sweep, a small audible edge must precede
        // saturation. It should not be there in the straight-line lead-in.
        Car car;car.station(Location::Pad,true);
        int start=-1,skid=-1;
        double early=0,outer=0,inside=0;
        for(int step=0;step<1200;step++){
            Controls u;u.flags=Controls::Coast|Controls::NoESC;
            u.steer=clamp((step-170)/1050.,0.,1.);
            car.step(u);auto m=measure(car,false,.66);
            if(step<170)early=max({early,double(m[Mix::EdgeL]),double(m[Mix::EdgeR])});
            if(start<0&&m[Mix::EdgeR]>.035)start=step;
            if(m[Mix::EdgeR]>outer){outer=m[Mix::EdgeR];inside=m[Mix::EdgeL];}
            if(skid<0&&m[Mix::RightSkid]>.35)skid=step;
            if(start>=0&&skid>=0)break;
        }
        out<<"\nOn a left bend, the right contact first produced a grip cue at "<<start*2
           <<" ms, then reached 35% squeal at "<<skid*2<<" ms. The straight lead-in peaked at "
           <<early<<". At the outside peak of "<<outer<<" the inside signal was "<<inside<<".\n";out.flush();
        require(early<.005&&start>170&&skid>start&&outer>inside,"Grip edge timing");
        std::cout<<"Audio sources and previews passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
