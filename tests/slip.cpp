#include "haptics.hpp"
#include "triton.hpp"
#include "tirefeel.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace pg;
using namespace pg::touch;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
using Pair=std::array<double,2>;
using Frame=std::array<Samples,triton::block>;
double decode(uint8_t value){
    int u=(~value)&255;
    int x=(((u&15)*8+132)<<((u>>4)&7))-132;
    return (u&128?-x:x)/32768.;
}
struct Window {
    Pair rms{},peaks{},quiet{};
    double mean()const{return .5*(rms[0]+rms[1]);}
};
struct Output {
    std::vector<Pair> samples;
    int events[2]{},pads[2]{};
    double initial=-1.;
    int commands=0;
    Window range(double from,double to)const{
        int first=int(from*rate),end=int(to*rate);
        require(first>=0&&end>first&&end<=int(samples.size()),"bad test interval");
        Window result;
        for(int i=first;i<end;i++)for(int s=0;s<2;s++){
            double x=abs(samples[i][s]);
            result.rms[s]+=sq(x);
            result.peaks[s]=max(result.peaks[s],x);
            result.quiet[s]+=x<.02;
        }
        for(int s=0;s<2;s++){
            result.rms[s]=sqrt(result.rms[s]/(end-first));
            result.quiet[s]/=end-first;
        }
        return result;
    }
};
struct Run {
    enum Case { Ice, Wet, Assisted, Gentle, Left, Right, Brake, Lock, Coast, Creep, Drift, Light, Building, DryPower, OneSide };
    std::vector<Scene> frames;
    double near=0.,full=0.,start=0.,last=0.;
    explicit Run(Case c){
        auto car=std::make_unique<Car>();
        auto& road=car->spec.road;
        road.layout=Fixture::Level;
        bool turn=c==Left||c==Right||c==Light;
        bool brake=c==Brake||c==Lock;
        road.constant=c==Ice||c==Assisted?Surface::Ice:(c==Wet||brake||c==Building||c==OneSide)?Surface::Wet:Surface::Dry;
        car->place({},0.,c==Building?12.:c==Light?9.:turn?21.:brake?28.:c==Coast?29.:c==Drift?16.:0.);
        Pickup pickup;
        pickup.sample(*car);
        frames.reserve(2000);
        for(int i=0;i<2000;i++){
            double t=i*spec::tick;
            Controls u;
            u.flags=Controls::Raw;
            if(c!=Assisted&&c!=Brake)u.flags|=Controls::NoTC;
            if(c==Building||c==OneSide)u.power=.82;
            else if(turn){
                u.power=.137;
                u.steer=(c==Right?-1.:1.)*clamp(.10*(t-.3),0.,.266)*smooth(3.50,2.95,t);
            }else if(c==Coast)u.flags|=Controls::Coast;
            else if(c==Creep)u.power=.103;
            else if(brake){
                if(t<.2)u.flags|=Controls::Coast;else u.brake=1.;
                if(c==Lock)u.flags|=Controls::NoABS;
            }else{
                if(t>.18)u.power=c==Gentle?.52:1.;
                if(c==Drift){u.steer=.64*smooth(.28,.99,t);u.flags|=Controls::NoESC;}
            }
            car->step(u);
            pickup.sample(*car);
            auto shot=pickup.take();
            frames.push_back(shot);
            for(int k=0;k<4;k++){
                const auto& w=car->state.wheels[k];
                TireFeel feel(w);
                const auto& l=shot.tires[k].level;
                if(!near&&feel.utilization>.72)near=car->state.clock;
                if(!full&&feel.utilization>.99)full=car->state.clock;
                if(!start&&l[Spin]>.35)start=car->state.clock;
                if(l[SlipDepth]>.1)last=car->state.clock;
            }
        }
        require(car->healthy(),"failed driving fixture");
    }
    // Replay the exact same contact history through the mix twice.
    // The difference includes suppression of competing road texture.
    Output mix(int interval,const Settings& settings,bool difference=true)const{
        Synth live,without;
        Output out;
        auto muted=settings;muted.percent[Tires]=0;
        size_t step=0;
        triton::Accents accents;
        uint64_t dropped=0,skipped=0;
        while(out.samples.size()<rate*4){
            while(step+interval<=frames.size()&&(step+interval)*8<=out.samples.size()){
                Scene scene;
                for(int j=0;j<interval;j++)scene.combine(frames[step++]);
                for(const auto& corner:scene.tires)
                    out.commands+=corner.level[Spin]>.25||corner.level[Scrub]>.25;
                auto quiet=scene;quiet.scale(muted);without.feed(quiet);
                scene.scale(settings);live.feed(scene);
            }
            Frame a{},b{};
            live.render(a.data(),triton::block);without.render(b.data(),triton::block);
            for(int j=0;j<2;j++){
                if(live.stroke(j).intervention())++out.events[j];
                if(without.urgent(j)||without.frontHit(j))without.takePad(j);
            }
            auto duo=accents.pair(live,out.samples.size()/double(rate),true,{},dropped,skipped);
            for(int j=0;j<2;j++){
                if(duo[j]&&triton::note(j,duo[j].cue,.01*settings.percent[Pads]).valid())++out.pads[j];
            }
            auto wire=triton::stereo(a),other=triton::stereo(b);
            for(int i=0;i<triton::block;i++){
                Pair vals;
                for(int j=0;j<2;j++){
                    int k=2+i+triton::block*j;
                    require(std::isfinite(a[i][j+2])&&abs(a[i][j+2])<=.96201,"unbounded output");
                    vals[j]=decode(wire.data[k])-(difference?decode(other.data[k]):0.);
                    if(out.initial<0.&&abs(vals[j])>.022)out.initial=out.samples.size()/double(rate);
                }
                out.samples.push_back(vals);
            }
        }
        return out;
    }
};
void surfaceChecks(std::ostream& report){
    Settings normal,high;
    high.percent={150,135,135,145,135,145,140,150};
    report<<"## Maneuvers\n\n"
          <<"Each run uses the 500 Hz tire solver and the game mixer. We decode the final stereo packet and subtract "
          <<"a second pass with only Tire slip at zero. The numbers are normalized command RMS. A trackpad accent "
          <<"or a trigger intervention is counted separately over the entire four seconds.\n\n"
          <<"|Run|Strength|Window in s|Left|Right|LT / RT interventions|L / R accents|\n"
          <<"|---|---:|---|---:|---:|---:|---:|\n";
    for(auto [name,kind]:std::initializer_list<std::pair<const char*,Run::Case>>{
        {"Ice launch, TC off",Run::Ice},{"Wet launch, TC off",Run::Wet},{"Ice launch, TC on",Run::Assisted},
        {"Dry, part throttle",Run::Gentle},{"Dry, coast",Run::Coast},{"Low speed",Run::Creep},{"Gentle bend",Run::Light},
        {"Left",Run::Left},{"Right",Run::Right},{"Wet, ABS on",Run::Brake},{"Wet, ABS off",Run::Lock},
        {"Combined slide",Run::Drift},{"Dry, full power",Run::DryPower},
        {"Wet, near the limit",Run::Building},{"Wet, uneven wheelspin",Run::OneSide}}){
        Run test(kind);
        for(auto settings:{normal,high}){
            auto live=test.mix(2,settings);
            auto row=[&](const char* segment,double begin,double end){
                auto w=live.range(begin,end);
                report<<"|"<<name<<segment<<"|"<<settings.percent[Master]<<"%|"<<std::setprecision(2)<<begin<<"–"<<end
                      <<"|"<<std::setprecision(4)<<w.rms[0]<<"|"<<w.rms[1]<<"|"<<live.events[0]<<" / "<<live.events[1]
                      <<"|"<<live.pads[0]<<" / "<<live.pads[1]<<"|\n";
                return w;
            };
            if(kind==Run::Left||kind==Run::Right){
                auto mild=row(", approach",.45,1.15);
                auto near=row(", loading",1.48,1.80);
                auto limit=row(", near the limit",1.80,2.10);
                auto slide=row(", sliding",2.32,3.);
                int outer=kind==Run::Left?1:0;
                require(mild.mean()<.001&&near.rms[outer]>.02,"no distinct approach to corner limit");
                require(slide.rms[outer]>1.45*slide.rms[1-outer]&&near.rms[outer]>near.rms[1-outer],
                        "wrong side of curve");
                require(limit.mean()>near.mean()*.88&&slide.mean()>1.33*near.mean(),"no progression through loss of grip");
                require(live.initial>1.2&&live.initial<test.full-.12&&live.pads[outer]>4,"late or missing grip warning");
                require(live.range(3.76,3.98).mean()<.001,"grip recovery kept playing");
            }else{
                auto m=row("",.60,1.95);
                if(kind==Run::Ice||kind==Run::Wet||kind==Run::Lock||kind==Run::Drift){
                    require(m.rms[0]>.09&&m.rms[1]>.09,"missing sustained slip");
                    require(m.quiet[0]>.22&&m.quiet[1]>.22,"tire pulses merged into a continuous tone");
                    require(live.initial>=.18&&live.initial<.65,"late spin onset");
                }
                if(kind==Run::Ice){
                    require(live.pads[0]>11&&live.pads[1]>11,"no front contact in wheelspin");
                    require(live.initial<test.start+.030,"slip response lagged the tires");
                    auto noOther=settings;
                    for(int i=1;i<Groups;i++)if(i!=Tires)noOther.percent[i]=0;
                    for(int step:{1,4,8,16}){
                        auto only=test.mix(step,noOther,false);
                        auto check=only.range(.64,2.7);
                        require(check.mean()>.10&&only.initial<=test.start+.042&&
                                !only.events[0]&&!only.events[1]&&!only.pads[0]&&!only.pads[1],
                                "wheelspin lost without road, pads or triggers");
                    }
                    noOther.percent[Tires]=0;
                    require(test.mix(2,noOther,false).initial<0.,"mute left residual tire signal");
                }
                if(kind==Run::Building){
                    require(m.mean()>.004&&m.mean()<.075,"missing or excessive pre-spin warning");
                }
                if(kind==Run::OneSide){
                    // With this launch only the right wheels keep spinning.
                    require(m.rms[1]>.11&&m.rms[0]<.025,"one driven wheel drowned the gripping side");
                }
                if(kind==Run::Gentle||kind==Run::Light||kind==Run::Coast||kind==Run::Creep||kind==Run::DryPower)
                    require(m.mean()<.001,"phantom slip while rolling");
            }
            require((live.events[1]>0)==(kind==Run::Assisted),"false or missing traction cut");
            require((live.events[0]>0)==(kind==Run::Brake),"false or missing ABS event");
        }
    }
}

// Compare the first packet above a fixed amplitude with the point of
// maximum grip. Get the force-weighted use of the outside tread from
// the aligning moment in tireContact. Never read a future state to play
// the cue. The second mixer omits just the rise in the approach stroke.
struct Turn {
    double peak=0.,request[2]{},opposite=0.,qualifying=0.;
    Turn(Surface surface,double speed,double rateStick,int outside){
        auto car=std::make_unique<Car>();
        car->spec.road.layout=Fixture::Level;car->spec.road.constant=surface;
        car->place({},0.,speed);
        Pickup pickup;
        pickup.sample(*car);
        Settings levels;
        for(int i=1;i<Groups;i++)if(i!=Tires)levels.percent[i]=0;
        Synth synth[2];
        int tick=0;
        for(int block=0;block*triton::period<4.8;++block){
            double time=block*triton::period;
            while((tick+2)*spec::tick<=time){
                for(int i=0;i<2;++i){
                    Controls u;
                    u.flags=Controls::Raw|Controls::NoTC|Controls::NoESC;
                    if(surface==Surface::Ice)u.flags|=Controls::Coast;
                    else u.power=.137;
                    u.steer=(outside?1.:-1.)*clamp((tick*spec::tick-.3)*rateStick,0.,.88);
                    car->step(u);
                    pickup.sample(*car);
                    ++tick;
                    const auto& w=car->state.wheels[outside];
                    if(!peak&&w.load>1300.&&abs(w.fy)>.12*w.grip&&
                       abs(w.fy)*w.trail>=2.62*max(.2,abs(w.align)))peak=tick*spec::tick;
                }
                auto live=pickup.take(),regular=live;
                for(int i=0;i<4;i++){
                    const auto& w=car->state.wheels[i];
                    TireFeel f(w);
                    regular.tires[i].level[Edge]=f.edge;
                    require(live.tires[i].level[SlipDepth]==max({f.edge,f.slide,f.spin}),
                            "turn-in cue changed physical slip depth");
                    if((i&1)==outside&&max({f.edge,f.slide,f.spin})>.106&&!qualifying)
                        qualifying=tick*spec::tick;
                }
                regular.scale(levels);live.scale(levels);
                synth[0].feed(regular);synth[1].feed(live);
            }
            for(int i=0;i<2;i++){
                Frame packet{};
                synth[i].render(packet.data(),triton::block);
                auto wire=triton::stereo(packet);
                for(int hand=0;hand<2;hand++)for(int k=0;k<triton::block;++k){
                    if(abs(decode(wire.data[2+hand*triton::block+k]))<=.075)continue;
                    if(hand==outside&&!request[i])request[i]=time;
                    if(hand!=outside&&i&&!opposite)opposite=time;
                }
            }
            if(peak&&time>peak+.12)break;
        }
        require(car->healthy(),"turn-in fixture became unstable");
        require(!request[1]||(qualifying&&request[1]>=qualifying),"warning before loaded contact");
    }
};
void turnIn(std::ostream& report,fs::path dir){
    // Exercise both directions and slow-to-fast steering. Use a command
    // criterion above the dry road texture. It is not a detection threshold
    // for a human hand. 52 ms is a reference for comparing the available lead.
    std::ofstream csv(dir/"turns.csv");
    csv<<"surface,start_m_s,stick_per_s,turn,qualifying_s,peak_s,steady_s,rising_s,other_s\n";
    int total=0,peaks=0,prior=0,now=0,fast=0,outsideFirst=0;
    std::vector<double> lead[2];
    for(auto surface:{Surface::Dry,Surface::Wet,Surface::Ice})
      for(double speed:{10.,15.,21.,30.})for(double slope:{.09,.20,.42,.90,1.8,5.})
        for(int outside:{0,1}){
            Turn run(surface,speed,slope,outside);++total;
            csv<<material(surface).name<<','<<speed<<','<<slope<<','<<(outside?"left":"right")<<','
               <<run.qualifying<<','<<run.peak<<','<<run.request[0]<<','<<run.request[1]<<','<<run.opposite<<'\n';
            if(!run.peak)continue;
            ++peaks;
            for(int i=0;i<2;++i){
                require(run.request[i]>0.,"missing outside grip in turn");
                lead[i].push_back((run.peak-run.request[i])*1000.);
            }
            prior+=lead[0].back()>=52.;
            now+=lead[1].back()>=52.;
            if(slope>=.42){
                ++fast;
                outsideFirst+=!run.opposite||run.request[1]<=run.opposite;
            }
        }
    auto median=[](auto& v){
        std::sort(v.begin(),v.end());
        return .5*(v[v.size()/2]+v[(v.size()-1)/2]);
    };
    require(bool(csv)&&peaks>130&&fast>=90,"incomplete turn comparison");
    require(now>=prior+28&&median(lead[1])>=median(lead[0])+60.,"late feedback on turn-in");
    require(outsideFirst*100>=fast*95,"outside hand late on a rapid turn");
    report<<"\n## Turn-in\n\n"
          <<total<<" turns cover dry asphalt, wet asphalt and ice, both steering directions, "
          <<"four initial speeds and six rates of steering. In "<<peaks<<" runs the outside front tire "
          <<"reached the peak in its force curve. We compared the first grip packet with a decoded magnitude above 0.075 "
          <<"to that point. The criterion is for comparing commands and does not measure perception.\n\n"
          <<"|Approach pulse|Median lead, ms|At least 52 ms before the peak|\n|---|---:|---:|\n"
          <<std::setprecision(1)<<"|Steady response|"<<median(lead[0])<<'|'<<prior<<" / "<<peaks<<"|\n"
          <<"|With rising load|"<<median(lead[1])<<'|'<<now<<" / "<<peaks<<"|\n\n"
          <<"In "<<outsideFirst<<" of "<<fast<<" quicker turns, the outside hand crossed the criterion first "
          <<"or at the same time as the inside hand. Both runs use the same car and 4 ms publication interval. "
          <<"The times exclude USB scheduling, the radio link and motion of the controller. "
          <<"See [individual turns](../build/results/slip-test/turns.csv).\n\n"<<std::setprecision(4);
}

void isolated(std::ostream& report){
    // Separate contact state from road speed, input and assist flags.
    Corner tire;
    tire.load=4750.;tire.grip=4800.;tire.fx=3910.;tire.slip=.68;tire.surfaceSpeed=20.;
    tire.slipPower=38500.;
    auto forward=TireFeel(tire);
    require(forward.spin>.65&&!forward.locked,"missed powered slide");
    tire.surfaceSpeed*=-1.;tire.slip*=-1.;
    auto reverse=TireFeel(tire);
    require(reverse.spin==forward.spin&&!reverse.locked,"unequal reverse slip");
    tire.slip=1.;
    require(TireFeel(tire).locked,"reverse lock not detected");
    tire.detached=1;
    require(!TireFeel(tire).spin,"detached wheel generated spin");
    tire.detached=0;tire.load=0.;
    require(!TireFeel(tire).spin,"airborne wheel generated spin");
    tire.load=4600.;tire.slipPower=0.;
    require(!TireFeel(tire).spin,"no dissipated power");
    // Isolate rate sensitivity from the amount of slip. This contact
    // is already loaded, including when a new replay starts mid-turn.
    tire.slip=0.;tire.fx=0.;tire.surfaceSpeed=20.;tire.sideSpeed=1.2;
    tire.slipPower=4000.;tire.fy=3500.;
    for(int i=0;i<4;i++){
        tire.fy=-side(i)*3500.;
        TireFeel feel(tire);
        double moving=0.,steady=feel.edge,cut=0.;
        double hit=feel.approach(tire,i,moving,spec::tick);
        require(hit>feel.edge&&hit>feel.approach(tire,i^1,cut,spec::tick),
                "loading direction lost from approach cue");
        require(feel.approach(tire,i,steady,spec::tick)==feel.edge,
                "steady force boosted a second time");
        cut=0.;
        require(feel.approach(tire,i,cut,0.)==feel.edge&&cut==feel.edge,
                "carried turn-in across a replay cut");
        for(int j=0;j<90;j++)hit=feel.approach(tire,i,moving,spec::tick);
        require(hit==feel.edge,"turn-in never settled");
    }
    for(int k=0;k<4;k++){
        int side=k&1;
        Scene src;
        auto& l=src.tires[k].level;
        l[Spin]=l[PatchLoad]=l[SlipDepth]=1.;l[SlipHz]=20.;
        for(int ending=0;ending<5;ending++){
            Synth synth;
            synth.feed(src);
            std::array<Samples,2400> out{};
            synth.render(out.data(),int(out.size()));
            double energy=0.;
            for(auto& row:out){
                energy+=sq(row[2+side]);
                require(!row[3-side]&&!row[1-side],"tire leaked across the centerline");
            }
            require(energy>20.&&synth.frontHit(side)==front(k)&&!synth.frontHit(1-side),
                    "wrong axle in the grip or trackpad");
            synth.takePad(side);
            auto coast=src;
            if(ending==3)coast.scale(Settings{{85,85,0,100,100,100,90,110}});
            else{
                coast.tires[k]={};
                coast.tires[k].level[PatchLoad]=ending==0;
                if(ending==2)coast.tires[k^2].level[PatchLoad]=1.;
            }
            synth.feed(coast);
            if(ending==4){
                // Even a short loss of contact cancels a pending catch.
                // Restoring this wheel before 28 ms is not a grip event.
                synth.render(out.data(),32);
                coast.tires[k].level[PatchLoad]=1.;
                synth.feed(coast);
            }
            synth.render(out.data(),int(out.size()));
            int nonzero=0;
            // Let the previous stroke finish before measuring. The recovery
            // can start after 28 ms of stable contact.
            for(size_t j=96;j<out.size();++j)
                nonzero+=abs(out[j][side+2])>.002;
            require(ending==0?nonzero>20:!nonzero,"missing loaded catch or false rebound");
        }
    }
    report<<"\nA single slipping wheel produced no signal on the other hand. Only a front-wheel event reached a trackpad. "
          <<"The release click required the original contact to remain loaded. An unloaded wheel, "
          <<"a detached wheel, zero slip work or a muted tire group produced no new stroke.\n\n";
}
void rhythm(std::ostream& report){
    enum Grip { Power,Sideways,Stopped,Warning };
    auto play=[](double left,double right,double rateLeft,double rateRight,Grip a=Power,Grip b=Power){
        Scene in;
        Synth synth;
        for(int i=0;i<2;++i){
            auto& L=in.tires[i].level;
            Grip mode=i?b:a;
            double amplitude=i?right:left;
            L[mode==Sideways?Scrub:mode==Warning?Edge:Spin]=amplitude;
            if(mode==Stopped)L[Skid]=1.;
            L[SlipDepth]=min(1.,amplitude);
            L[SlipHz]=i?rateRight:rateLeft;
            L[PatchLoad]=1.;
        }
        synth.feed(in);
        std::vector<Samples> input(rate*2);
        synth.render(input.data(),int(input.size()));
        std::array<std::vector<int>,2> clicks;
        for(int i=0;i<2;++i){
            int previous=-rate;
            for(int j=0;j<int(input.size());++j){
                if(abs(decode(triton::encode(input[j][i+2])))<.001)continue;
                if(j-previous>8)clicks[i].push_back(j);
                previous=j;
            }
            for(size_t j=1;j<clicks[i].size();j++)
                require(clicks[i][j]-clicks[i][j-1]>=rate*34/1000,"overlapping tire contacts");
        }
        return clicks;
    };
    auto high=play(1.95,1.43,22.,22.6),normal=play(.81,.594,22.,22.6);
    auto low=play(.3,.22,10.,10.4),split=play(.72,.93,9.,22.);
    require(normal[0]==normal[1]&&normal==high&&normal[1].size()>39,
            "two similar wheel speeds were beating or gain changed cadence");
    require(low[0]==low[1]&&low[0].size()<25&&low[0].size()>16,
            "missing slower wheelspin");
    require(split[1].size()>2*split[0].size()&&split[0].size()>14,
            "independent wheel speeds collapsed to a single cadence");
    auto aligned=[](const auto& strokes){
        if(strokes[0].size()!=strokes[1].size()||strokes[0].size()<12)return false;
        // Different waveforms reach the first encoded sample at
        // slightly different times. Allow one millisecond for that.
        for(size_t j=0;j<strokes[0].size();j++)
            if(abs(strokes[0][j]-strokes[1][j])>4)return false;
        return true;
    };
    require(aligned(play(.66,.38,21.9,22.6,Power,Sideways))&&
            aligned(play(.52,.81,21.9,22.6,Sideways,Power))&&
            aligned(play(.46,.79,21.9,22.6,Sideways,Sideways)),
            "staggered strokes in a sustained slide");
    require(!aligned(play(.73,.73,10.,10.4,Stopped,Power))&&
            !aligned(play(.54,.54,10.,10.4,Warning,Sideways)),
            "synchronized a lockup or a limit warning");
    report<<"Over two seconds, closely matched tire speeds gave "<<normal[0].size()
          <<" simultaneous pairs at both gains. At lower speed the same test gave "<<low[0].size()
          <<" pairs. Different slip speeds gave "<<split[0].size()<<" left and "<<split[1].size()
          <<" right contacts. No successive strokes on the same side started less than 34 ms apart.\n\n";
}
// Check the complete signal, including engine, road and suspension.
// Count sliding 10 ms intervals with both encoded grips below 2.5%.
void separation(std::ostream& report){
    report<<"### Space between strokes\n\n"
          <<"With all effects playing, both grips stayed below 2.5% for the following fractions "
            "of 10 ms windows. Each window advances by one sample. These are digital commands.\n\n"
          <<"|Run|Strength|Both grips quiet|\n|---|---:|---:|\n";
    for(auto kind:{Run::Left,Run::Right,Run::Drift,Run::Ice}){
        Run test(kind);
        bool bend=kind==Run::Left||kind==Run::Right;
        int first=int(rate*(bend?2.18:.52)),end=int(rate*(bend?3.04:kind==Run::Drift?1.78:2.20));
        for(bool high:{false,true}){
            Settings settings;
            if(high)settings.percent={150,135,135,145,135,145,140,150};
            auto signal=test.mix(2,settings,false);
            int streak=0,quiet=0;
            constexpr int length=rate/100;
            for(int i=first;i<end;i++){
                const auto& x=signal.samples[i];
                streak=max(abs(x[0]),abs(x[1]))<.025?streak+1:0;
                if(streak>=length)++quiet;
            }
            double fraction=double(quiet)/(end-first-length+1);
            report<<'|'<<(kind==Run::Left?"Left":kind==Run::Right?"Right":kind==Run::Drift?"Powered drift":"Wheelspin")
                  <<'|'<<settings.percent[Master]<<"%|"<<std::setprecision(1)<<100.*fraction<<"%|\n";
            require(fraction>(bend?.37:kind==Run::Drift?(high?.095:.21):.14),"loss of space between strokes");
        }
    }
    report<<'\n';
}

void presentation(std::ostream& report){
    using T=TireReadout;
    Corner w{};
    TireFeel f(w);
    auto state=[&](int wheel){
        T view;view.add(w,wheel,f);return view.phase();
    };
    require(state(0)==T::Airborne,"wheel without a contact patch");
    f.contact=1.;f.demand=1.;f.slide=.45;
    require(state(0)==T::Front&&state(3)==T::Rear,"wrong sliding axle");
    T view;view.add(w,0,f);view.add(w,3,f);
    require(view.phase()==T::Both,"missed front and rear slide");
    f.slide=0.;f.spin=.56;w.slip=-.37;w.surfaceSpeed=8.;
    require(state(1)==T::Drag,"brake slip mistaken for power");
    w.surfaceSpeed=-8.;
    require(state(1)==T::Spin,"reverse wheelspin mistaken for a brake");
    w.slip=.93;f.locked=true;
    require(state(1)==T::Locked,"brake lock missing");
    for(int side:{0,1}){
        std::array<T::Phase,PedalTrial::bins> expected{};
        std::array<float,PedalTrial::bins> shape{};
        for(int hz:{30,60,120,250}){
            PedalTrial p;
            p.update(0,0,.001,0.,true);
            for(double t=.01;t<4.2;t+=1./hz)p.update(1-side,side,t,0.,true);
            require(p.complete(),"grip preview stopped early");
            if(side){
                require(p.grip[0]==T::Rolling&&p.grip[3]==T::Spin&&p.condition==T::Spin&&p.slip>25.,
                        "TC-off preview missing sustained wheelspin");
            }else{
                require(p.grip[31]==T::Rolling&&p.grip[75]==T::Loading&&p.grip[118]==T::Front&&
                        p.grip[163]==T::Loading&&p.condition==T::Rolling,
                        "dry bend missing approach, breakaway or return");
            }
            if(hz==30){expected=p.grip;shape=p.history;}
            require(expected==p.grip&&shape==p.history,"grip graph varies with frame rate");
        }
    }
    report<<"Both 3.6 s exercises produced the same 180 graph values and grip states at 30, 60, 120 and 250 Hz. "
            "The turn moved from rolling through the warning to front slip, then back through the warning to rolling.\n\n";
}
void profiles(std::ostream& report){
    // Changing the profile within a packet must not replace the tail
    // of the current stroke. The new one starts on the same beat.
    int trials=0;
    for(bool crisp:{false,true})for(int kind=0;kind<5;kind++)for(int wheel=0;wheel<4;wheel++){
        Scene scene;
        auto& l=scene.tires[wheel].level;
        l[SlipDepth]=.85;l[PatchLoad]=.95;l[SlipHz]=20.;
        if(kind==0)l[Edge]=.55;
        else if(kind==1||kind==2)l[Scrub]=.80;
        else l[Spin]=.84;
        if(kind==4)l[Skid]=1.;
        scene.crisp=crisp;
        Synth before,after,flip;
        before.feed(scene);flip.feed(scene);
        scene.crisp=!crisp;
        after.feed(scene);
        constexpr int count=rate/4;
        std::array<Samples,count> a{},b{},c{};
        before.render(a.data(),count);after.render(b.data(),count);
        flip.render(c.data(),triton::block);
        flip.feed(scene);
        flip.render(c.data()+triton::block,count-triton::block);
        double total=0.,next=0.;
        int hand=wheel%2;
        for(int i=0;i<count;++i){
            require(c[i]==(i<120?a[i]:b[i]),"profile change split a tire pulse or changed its phase");
            require(!c[i][3-hand]&&!c[i][1-hand],"side changed with profile");
            double d=sq(a[i][hand+2]-b[i][hand+2]);
            total+=d;if(i>120)next+=d;
        }
        require(total>.10&&next>.05,"both profiles played the same tire command");
        trials++;
    }
    for(auto type:{Run::Ice, Run::Wet,Run::Left,Run::Right,Run::Lock}){
        Run test(type);
        Settings classic;
        classic.crisp=false;
        for(int span:{2,8}){
            auto live=test.mix(span,classic);
            auto curve=type==Run::Left||type==Run::Right;
            auto held=curve?live.range(2.32,3.):live.range(.64,1.94);
            if(curve){
                auto outer=int(type==Run::Left);
                require(held.rms[outer]>.104&&held.rms[outer]>1.45*held.rms[1-outer],"classic slide changed side");
            }else require(held.mean()>.10,"classic lost TC-off spin or lock");
            require(!live.events[0]&&!live.events[1]&&held.quiet[0]>.24&&held.quiet[1]>.24,
                    "classic tire feedback masked by a pedal or continuous output");
            trials++;
        }
    }
    report<<trials<<" profile checks kept traction loss active in both profiles, maintained side and phase, "
          <<"and finished each return stroke before changing profile.\n\n";
}
void gains(){
    for(auto cue:{Cue::Takeup,Cue::Stop,Cue::Lift,Cue::Dump,Cue::Reapply,Cue::Pump,
                  Cue::Reduce,Cue::LimitTorque,Cue::Bite}){
        double previous=0.;
        for(double gain:{.13,.32,.5,.75,1.,1.22,1.56,1.88,2.25}){
            Synth s;
            s.trigger(0,{cue,gain});
            std::array<Samples,130> out{};
            s.render(out.data(),int(out.size()));
            double sum=0.,moment=0.,energy=0.,wire=0.,area=0.;
            for(int j=0;j<int(out.size());j++){
                double x=out[j][2],v=decode(triton::encode(x));
                require(abs(x)<.90&&!out[j][3],"unbounded or leaking pedal pulse");
                sum+=x;moment+=j*x;energy+=v*v;wire+=v;area+=abs(v);
            }
            require(abs(sum)<1.e-5&&abs(moment)<.0002&&abs(wire)<.02*area&&energy>1.025*previous,
                    "clipped slider response or unbalanced pedal command");
            previous=energy;
        }
    }
}
} // namespace
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/slip-test";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<"# Tire feedback checks\n\n";
        surfaceChecks(out);turnIn(out,dir);isolated(out);rhythm(out);separation(out);presentation(out);profiles(out);gains();
        out<<"All nine pedal actions increased in encoded energy across nine levels up to 150% strength and 150% trigger feedback. "
           <<"No stroke crossed to the other grip. The checks include digital balance and saturation.\n";
        require(bool(out),"write failed");
        std::cout<<"Grip, tire and pedal checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
