#include "haptics.hpp"
#include "contact_wave.hpp"
#include "interventions.hpp"
#include "triton.hpp"
#include "launch.hpp"
#include "panels.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace pg;
using namespace pg::touch;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Stats {
    std::array<double,4> energy{},dc{};
    Hits attack[4]{};
    Levels levels[4]{};
    int n=0,sweeps=0,tones=0,clicks=0,onset[4]{};
    int brake=0,cuts=0;
    double brakePeak=0,throttlePeak=0;
    double maxSample=0;
    void add(Samples sample){
        n++;
        for(int i=0;i<4;i++){
            double x=sample[i];
            require(std::isfinite(x)&&abs(x)<.964,"synthesis clipping");
            dc[i]+=x;energy[i]+=sq(x);
            maxSample=max(maxSample,abs(x));
        }
    }
    void add(const Scene& scene){
        if(scene.pedals[0]){brake++;brakePeak=max(brakePeak,scene.pedals[0].gain);}
        if(scene.pedals[1]){cuts++;throttlePeak=max(throttlePeak,scene.pedals[1].gain);}
        for(int i=0;i<4;i++){
            auto& w=scene.tires[i];
            for(int j=0;j<Attacks;j++)attack[i][j]=max(attack[i][j],w.attack[j]);
            for(int j=0;j<Count;j++)levels[i][j]=max(levels[i][j],w.level[j]);
            if(!onset[i]&&w.attack[Bump]>.095)onset[i]=n*1000/rate;
        }
    }
    double rms(int i)const{return sqrt(energy[i]/n);}
    double high(Attack type)const{return max({attack[0][type],attack[1][type],attack[2][type],attack[3][type]});}
    double high(Signal type)const{return max({levels[0][type],levels[1][type],levels[2][type],levels[3][type]});}
};
void stopCheck(std::ostream& report){
    auto car=std::make_unique<Car>();
    car->spec.road.layout=Fixture::Level;
    report<<"## Rack stops\n\n"
          <<"|Arm damage|Hand|Travel mm|Request to click ms|Clicks in one second|Near / far amplitude|\n"
          <<"|---:|---|---:|---:|---:|---:|\n";
    for(double arm:{0.,.45})for(int turn:{-1,1}){
        car->place({},0,9.);
        int near=turn<0,far=1-near;
        auto& a=car->state;
        a.wheels[near].damage.arm=arm;
        Pickup pickup;
        pickup.sample(*car);
        int hit=0,first=0;
        double travel=0.,ratio=0.;
        bool physical=false;
        for(int tick=1;tick<=500;++tick){
            car->step({double(turn),1.,0.,0.,1,Controls::Raw});
            pickup.sample(*car);
            auto taps=pickup.take();
            auto& wheel=a.wheels[near];
            auto k=taps.tires[near].attack[Limit];
            auto m=taps.tires[far].attack[Limit];
            // Within one micron of the measured effective limit.
            bool contact=abs(a.rack.travel-turn*rackEnd(wheel))<1.e-6;
            if(!physical&&contact)require(k>0.,"missed physical stop");
            physical|=contact;
            if(!k)continue;
            require(contact&&m>0.&&k>=3*m,"premature or wrong-side rack tick");
            hit++;first=tick;travel=a.rack.travel;ratio=k/m;
        }
        require(hit==1&&first<=164&&abs(travel)<=spec::rackLimit,"stop clicks in a held turn");
        report<<std::setprecision(2)<<'|'<<arm<<'|'<<(near?"Right":"Left")<<'|'<<travel*1.e3<<'|'<<first*2
              <<'|'<<hit<<'|'<<ratio<<"|\n";
        // Centre noise at the end of travel cannot release the detent.
        for(int i=1;i<=16;i++){
            ++a.tick;a.clock+=spec::tick;
            a.rack.travel=travel*(i%2?.997:1.);
            pickup.sample(*car);
            require(!pickup.take().tires[near].attack[Limit],"chatter on the stop");
        }
        ++a.tick;a.clock+=spec::tick;a.rack.travel=.93*travel;pickup.sample(*car);
        ++a.tick;a.clock+=spec::tick;a.rack.travel=travel;pickup.sample(*car);
        require(pickup.take().tires[near].attack[Limit]>.5,"stop not rearmed");
    }
    report<<"\nThe contact cue follows the available steering rack travel. These tests hold full steering and full power. The second pair starts with one damaged steering arm. Amplitude compares the two front signals before the road mix.\n\n";
}

void coupling(std::ostream& out){
    auto storage=std::make_unique<Car>();auto& c=*storage;
    auto& a=c.state;auto& f=a.shell.impactFrame;
    auto& pole=site().objects[2];
    out<<"## What reaches the grips\n\n";
    for(bool door:{true,false}){
        c.spec.road.layout=Fixture::Site;
        c.place(pole.center.flat()-X*16.,0.);
        c.step(Launch::neutral);
        V target=pole.center.flat()-X*(pole.half.x+.043)+Z*1.35;
        if(door){
            auto id=Panel::LeftFront;
            require(unlatch(c,id),"door setup");
            auto& p=f.parts[int(id)];
            parts::snap(a,id,0);parts::snap(a,id,1);
            require(p.free>0.&&!p.pinned,"door was not released");
            V edge{-10.,0.,0.};
            for(auto& q:frameDef().parts[int(id)].outline)if(q.at.x>edge.x)edge=q.at;
            p.pose={target-(edge-p.center),M{}};
            p.v=X*12.;p.momentum={};
        }else{
            releaseWheel(c,0);
            auto& w=a.wheels[0];
            w.freePos=target-X*w.rad;
            w.freeVel=X*12.;w.omega=0.;w.tumble={};
        }
        Pickup pickup;pickup.sample(c);pickup.take();
        Stats actual;
        double peak=0.;
        for(int j=0;j<90;j++){
            double before=a.shell.impulse;
            c.step(Launch::neutral);
            require(c.healthy(),"invalid free flight");
            pickup.sample(c);actual.add(pickup.take());
            peak=max(peak,(a.shell.impulse-before)/spec::tick);
        }
        out<<"A released "<<(door?"door":"wheel")<<" struck a pole 16 m from the car. "
           <<"The fixture received "<<a.shell.transfer.outside<<" N s. Peak load over a 2 ms sample was "
           <<peak*.001<<" kN. The controller generated "<<actual.high(Strike)<<" impact amplitude.\n\n";
        require(peak>6500.&&a.shell.transfer.outside>10.,"remote impact too weak");
        require(!actual.high(Strike)&&!actual.high(Clip)&&!actual.high(Separation),"detached object shook the car");
    }
    // Send the same loose wheel into the body, well away from a fixture.
    c.spec.road.layout=Fixture::Level;c.place({},0.);
    releaseWheel(c,0);
    auto& w=a.wheels[0];
    w.freeVel={-6.,0.,0.};w.omega=0;w.tumble={};
    w.freePos=c.frame()*V{2.69,.759,.459};
    Pickup pickup;pickup.sample(c);pickup.take();
    Stats returned;
    for(int j=0;j<22;j++){
        c.step(Launch::neutral);pickup.sample(c);returned.add(pickup.take());
    }
    out<<"A loose wheel hitting the left wheelhouse returned "<<w.transfer.impulse
       <<" N s to the body. Left and right front amplitudes were "<<returned.attack[0][Strike]
       <<" and "<<returned.attack[1][Strike]<<".\n\n";
    require(w.transfer.impulse>1.&&returned.attack[0][Strike]>.025&&
            returned.attack[0][Strike]>1.8*returned.attack[1][Strike],"wheelhouse impact missing or misdirected");
    Launch::panelTrial(0).position(c);
    pickup.clear();pickup.sample(c);
    Stats pinned;
    while(!f.parts[1].free&&a.clock<.35){
        c.step(Launch::neutral);pickup.sample(c);pinned.add(pickup.take());
    }
    require(f.parts[1].free&&pinned.high(Strike)>.06&&a.shell.transfer.received>50.,"load did not reach the door hinge");
    out<<"Before the last hinge tore, the left door strike reached "
       <<pinned.high(Strike)<<" digital amplitude through the remaining connections.\n\n";
}
template<class F> Stats run(std::ofstream& log,std::string name,Car& car,int ticks,F commands,int skip=0){
    Synth synth;
    Pickup pickup;
    pickup.sample(car);
    Stats info;
    for(int k=0;k<ticks;k++){
        car.step(commands(k));pickup.sample(car);
        if(k%8==7){
            auto frame=pickup.take();
            auto hash=car.hash();
            pickup.sample(car);
            require(car.hash()==hash,"changed the simulation");
            if(k>=skip)info.add(frame);
            frame.scale({});
            synth.feed(frame);
            std::array<Samples,64> pcm{};
            synth.render(pcm.data(),64);
            if(k<skip){
                // Consume transients during warm-up too. A gear change
                // on launch must not reappear after several quiet frames.
                for(int side=0;side<2;side++)synth.takePad(side);
                continue;
            }
            for(auto& w:pcm)info.add(w);
            if((k/8)%2==1)for(int side=0;side<2;side++){
                auto pad=synth.takePad(side);
                if(pad.shape==Pad::Quiet)continue;
                auto packet=triton::note(side,pad,1.);
                if(!packet.length)continue;
                require(packet.valid(),"invalid pad report");
                info.sweeps+=pad.shape==Pad::Sweep;
                info.clicks+=pad.click();
                info.tones+=pad.shape==Pad::Tone;
            }
        }
    }
    log<<name;
    for(int i=0;i<4;i++){
        require(abs(info.dc[i]/info.n)<.004,"DC bias");
        log<<","<<info.rms(i);
    }
    log<<","<<info.maxSample<<","<<info.high(Bump)<<","<<info.high(Valve)<<","<<info.brakePeak
       <<","<<info.high(Cut)<<","<<info.high(Scrub)<<","<<info.high(Strike)<<","<<info.high(Glazing)
       <<","<<info.high(Separation)<<","<<info.clicks<<","<<info.tones<<","<<info.sweeps<<","<<info.brake<<","<<info.cuts;
    for(auto at:info.onset)log<<","<<at;
    log<<std::endl;
    return info;
}
// Decode actual stereo packet bytes independently of the encoder. This
// catches wrong lane offsets, quantisation tails and gaps between blocks.
double expand(uint8_t mu){
    unsigned field=uint8_t(~mu);
    int step=((field&15)<<3)+132;
    int sample=(step<<((field>>4)&7))-132;
    return (field&128?-sample:sample)/32768.;
}
// A user can hit the trigger stop partway through the grip's response
// to an ABS or traction intervention. The stop must start in that packet.
// Check the added stroke against an otherwise identical continuation.
void triggerOverlap(std::ostream& report,fs::path dir){
    constexpr int n=triton::block*10;
    std::ofstream out(dir/"overlap.csv");
    out<<"side,previous,first_crisp,second_crisp,gain,gap_ms,sum,first_moment,wire_bias,relative_onset,wrong_grip\n";
    double smallest=1.,crispMin=1.,wireMax=0.;
    int total=0,bad=0;
    for(bool first:{false,true})for(bool second:{false,true})for(int side=0;side<2;side++){
        for(auto cue:{Cue::Takeup,Cue::Lift,side?Cue::Reduce:Cue::Dump,
                      side?Cue::LimitTorque:Cue::Reapply,side?Cue::Bite:Cue::Pump}){
            for(double gain:{.52,1.})for(int blocks:{1,2,3,4}){
                int gap=blocks*triton::block;
                Synth both,alone,stop;
                std::array<Samples,n> mix{},old{},ref{};
                for(auto* s:{&both,&alone})s->trigger(side,{cue,gain},first);
                both.render(mix.data(),gap);
                require(both.takePad(side).shape==(first?Pad::Snap:Pad::Click),"first accent missing");
                both.trigger(side,{Cue::Stop,1.},second);
                require(both.urgent(side)&&both.strokeAge(side)==0&&both.crispPulse(side)==second,
                        "physical stop deferred");
                require(both.takePad(side).shape==(second?Pad::Snap:Pad::Click)&&!both.urgent(side),"stop accent missing or doubled");
                both.render(mix.data()+gap,n-gap);
                alone.render(old.data(),n);
                stop.trigger(side,{Cue::Stop,1.},second);
                stop.render(ref.data(),n);
                for(int j=0;j<gap;j++)require(mix[j]==old[j],"early pulse changed");
                double signedSum=0.,moment=0.,wire=0.,area=0.,opposite=0.,rise=0.,target=0.;
                for(int b=0;b<n;b+=triton::block){
                    auto packet=triton::stereo(std::span<const Samples,triton::block>(mix.data()+b,triton::block));
                    for(int j=0;j<triton::block;j++){
                        int k=b+j;
                        double x=mix[k][2+side],encoded=expand(packet.data[2+j+side*triton::block]);
                        require(abs(x)<=.95801&&abs(x-encoded)<.017,"trigger pair bound");
                        signedSum+=x;moment+=k*x;
                        wire+=encoded;area+=abs(encoded);
                        opposite=max(opposite,abs(expand(packet.data[2+j+(1-side)*triton::block])));
                        if(k>=gap&&k<gap+24){
                            rise+=sq(x-old[k][2+side]);
                            target+=sq(ref[k-gap][2+side]);
                        }
                    }
                }
                double relative=sqrt(rise/target);
                require(area>0.&&opposite==0.&&mix.back()==Samples{},"wrong grip or endless stop");
                smallest=min(relative,smallest);
                wireMax=max(abs(wire)/area,wireMax);
                if(first&&second)crispMin=min(relative,crispMin);
                ++total;
                bad+=abs(signedSum)>1.e-5||abs(moment)>.0002;
                out<<side<<','<<int(cue)<<','<<first<<','<<second<<','<<gain<<','<<gap*.25<<','
                   <<signedSum<<','<<moment<<','<<wire/area<<','<<relative<<','<<opposite<<'\n';
            }
        }
    }
    out.close();
    report<<std::fixed<<"## Hitting the trigger stop during another click\n\n"
          <<total<<" pairs, "<<bad<<" outside the sum or first-moment limits before compression. "
          <<"The smallest extra signal in the first 6 ms was "<<std::setprecision(1)<<100*smallest
          <<"% of a stop on its own. On Crisp throughout it was "<<100*crispMin
          <<"%. The worst signed bias after decoding was "<<100*wireMax
          <<"% of the absolute signal. Tests cover gaps from one to four packets, both grips and both directions of profile change.\n\n";
    if(bad)std::cerr<<bad<<" of "<<total<<" trigger pairs lost balance\n";
    require(!bad&&total==320&&smallest>.68&&crispMin>.89&&wireMax<.02,"trigger pair balance or strength");
}
// Compare the actual steering-stop increment against an identical mix
// with only the stop removed. Both renderers see the same physics ticks,
// tyre vibration, pedal timing, gain and packet boundaries.
void turns(std::ostream& report,fs::path dir){
    using namespace triton;
    struct Test {const char* name;pg::Surface road;double speed;bool brake=false,slide=false;};
    auto car=std::make_unique<Car>();
    std::ofstream table(dir/"mixed.csv");
    table<<"surface,hand,strength,profile,phase_samples,stop_tick,packet_ms,closest_pedal_ms,near_delta_rms,far_delta_rms,pedal_events\n";
    report<<"### Steering while braking and accelerating\n\n"
          <<"Each row covers both turn directions, both profiles, default, high and maximum settings and all 31 sample positions in a 7.75 ms receiver packet. "
            "The same drive supplied two digital mixes. One included full-lock feedback and the other omitted just that cue. "
            "We decoded both and measured the RMS of their difference in the first 20 ms of the stop packet. "
            "We also compared every byte of the opposite grip from the stop through 520 ms after launch. "
            "The last column reports the smallest time gap to an intervention in either direction.\n\n"
          <<"|Start|Mix pairs|Minimum near RMS|Maximum far RMS|Nearest pedal event ms|\n"
          <<"|---|---:|---:|---:|---:|\n";
    for(auto test:{Test{"Dry",pg::Surface::Dry,14.},Test{"Wet braking",pg::Surface::Wet,32.,true},
                   Test{"Ice",pg::Surface::Ice,4.},Test{"Gravel",pg::Surface::Gravel,14.},
                   Test{"Dry with assistance off",pg::Surface::Dry,24.,false,true}}){
        double smallest=1.,largest=0.,gap=1.e6;
        int pairs=0;
        for(int near:{0,1}){
            car->spec.road.layout=Fixture::Level;
            car->spec.road.constant=test.road;
            car->place({},0.,test.speed);
            uint32_t flags=Controls::Raw;
            if(test.slide)flags|=Controls::NoTC|Controls::NoESC;
            Pickup pickup;
            pickup.sample(*car);
            std::vector<Scene> frames;
            int stop=0;
            for(int i=1;i<=280;i++){
                car->step({near?-1.:1.,test.brake?0.:1.,test.brake?1.:0.,0.,1,flags});
                pickup.sample(*car);
                if(i%2==0){
                    auto scene=pickup.take();
                    if(scene.tires[near].attack[Limit]>.5){
                        require(stop==0,"double steering stop");
                        stop=i;
                    }
                    frames.push_back(scene);
                }
            }
            require(stop==164,"wrong full-power stop time");
            for(int level=0;level<3;level++)for(bool crisp:{true,false})for(int offset=0;offset<block;offset++){
                ++pairs;
                Settings knobs;
                knobs.crisp=crisp;
                if(level==1)knobs.percent={150,135,135,145,135,145,140,150};
                if(level==2)knobs.percent.fill(150);
                Synth a,b;
                int hand=test.brake?0:1;
                a.trigger(hand,{Cue::Stop,knobs.triggerGain()},crisp);
                b.trigger(hand,{Cue::Stop,knobs.triggerGain()},crisp);
                size_t next=0;
                int first=-1;
                std::vector<int> pedals;
                double change[2]{};
                for(int time=offset;time<2100;time+=block){
                    while((next+1)*16<=size_t(time)){
                        auto m=frames.at(next++);
                        m.scale(knobs);
                        a.feed(m);
                        if(m.tires[near].attack[Limit]>.2)first=time;
                        for(auto& wheel:m.tires)wheel.attack[Limit]=0.;
                        b.feed(m);
                    }
                    std::array<Samples,block> x{},y{};
                    a.render(x.data(),block);b.render(y.data(),block);
                    if(a.urgent(hand)&&a.display().pedals[hand].intervention())pedals.push_back(time);
                    for(int i=0;i<2;++i){
                        require(a.urgent(i)==b.urgent(i),"lost pedal to a steering stop");
                        a.takePad(i);b.takePad(i);
                    }
                    auto u=stereo(x),v=stereo(y);
                    if(first<0)continue;
                    for(int j=0;j<block;j++){
                        int far=2+(1-near)*block+j;
                        require(u.data[far]==v.data[far],"steering retimed opposite tire");
                        if(time+j-first<80)for(int i=0;i<2;i++){
                            int k=2+i*block+j;
                            change[i]+=sq(expand(u.data[k])-expand(v.data[k]));
                        }
                    }
                }
                double close=1.e6;
                for(int t:pedals)close=min(close,abs(t-first)*.25);
                double l=sqrt(change[near]/80.),r=sqrt(change[1-near]/80.);
                smallest=min(smallest,l);largest=max(largest,r);gap=min(gap,close);
                table<<test.name<<','<<(near?"R":"L")<<','<<(level?level==1?"high":"maximum":"default")<<','
                     <<(crisp?"crisp":"classic")<<','<<offset<<','<<stop<<','<<first*.25<<',';
                if(!pedals.empty())table<<close;
                table<<','<<l<<','<<r<<','<<pedals.size()<<'\n';
                require(first>=stop*8&&first-stop*8<block&&l>.05&&r==0.,"masked or reversed steering cue");
                require(pedals.empty()==test.slide,"mixed pedal state");
            }
        }
        report<<'|'<<test.name<<'|'<<pairs<<'|'<<std::setprecision(4)<<smallest<<'|'<<largest<<'|'<<std::setprecision(2);
        if(gap==1.e6)report<<"—";else report<<gap;
        report<<"|\n";
    }
    report<<"\nThese are digital differences on the two grip channels, before the hardware. "
          <<"They do not measure motion at the hands. The wet run uses full braking and the others use full power.\n\n";
}

void controlCheck(fs::path dir){
    {
        Trigger stroke;
        require(!stroke.update(0.,false,0.)&&stroke.movedAt()<0,"primed on connect");
        for(int i=1;i<30;i++)
            require(!stroke.update(.013*(i%2),false,i*.004)&&stroke.movedAt()<0,"primed from noise");
        require(!stroke.update(.022,false,.12)&&stroke.movedAt()==.12,"no lead on gentle press");
        for(int i=1;i<25;i++)
            require(!stroke.update(.022,false,.12+.004*i)&&stroke.movedAt()==.12,"held pedal kept waking stream");
        require(stroke.update(.095,false,.22).kind==Cue::Takeup,"lost prearmed click");
        require(!stroke.update(.8,false,.4)&&stroke.movedAt()<0,"armed on reconnect");
        require(!stroke.update(.76,false,.404)&&stroke.movedAt()==.404,"release did not prime");
    }
    Trigger t;
    double clock=0.;
    auto pull=[&](double v,bool on=false){return t.update(v,on,clock+=.004);};
    require(!pull(1.,true),"click on connect");
    for(int k=0;k<15;++k)require(!pull(1.,true),"repeated at stop");
    require(pull(0.).kind==Cue::Lift,"missed release");
    for(int k=0;k<15;++k)require(!pull(.013),"rest noise");
    require(pull(.09).kind==Cue::Takeup,"enter analog travel");
    for(int k=0;k<30;++k)require(!pull(k%2?.082:.069),"hysteresis");
    require(pull(.94,true).kind==Cue::Stop,"full switch");
    for(int k=0;k<25;++k)require(!pull(.98,k%2),"full switch bounce");
    require(!pull(.4)&&pull(.975).kind==Cue::Stop,"analog stop");
    require(!t.update(.64,false,clock+.17),"phantom after pause");
    // At Puck report rates the same physical pull can span a single
    // report or many. Check its landmarks separately from axis values.
    for(double dt:{.002,.004,.005,.008,.016})for(double duration:{.009,.020,.032,.040,.072,.16,.3}){
        Trigger stroke;int takeups=0,stops=0,releases=0;
        for(int k=0;k*dt<duration+.13;k++){
            double time=k*dt;
            double v=time<duration+.075?sat(time/duration):0.;
            auto cue=stroke.update(v,false,time);
            if(cue.kind==Cue::Takeup)takeups++;
            if(cue.kind==Cue::Stop){
                ++stops;
                require(v>=.973&&(v-dt/duration)<.973,"full click missed the first stop sample");
            }
            if(cue.kind==Cue::Lift)releases++;
        }
        require(takeups==(duration>.042)&&stops==1&&releases==1,"overlapping clicks during a snap pull");
        Trigger partial;
        partial.update(0.,false,0.);
        auto initial=partial.update(.46,false,dt);
        auto held=partial.update(.46,false,2*dt);
        require(!initial&&held.kind==Cue::Takeup&&!partial.update(.46,false,3*dt),"fast partial pull lost or doubled");
    }
    for(int hz:{30,60,90,120}){
        int taps[2]{},last[2]={-hz,-hz};
        for(int k=0;k<hz*8;k++){
            auto scene=exercise(double(k)/hz,double(k-1)/hz);
            for(int i=0;i<2;++i)if(scene.pedals[i]){
                require(double(k-last[i])/hz>=.059,"compressed preview taps");
                ++taps[i];last[i]=k;
            }
        }
        require(taps[0]==15&&taps[1]==14,"preview lost a trigger cue");
    }
    PedalTrial preview;
    auto driven=std::make_unique<Car>();
    std::ofstream exercises(dir/"preview.csv");
    exercises<<"side,fps,feather,events,final_kmh,peak_reduction,final_reduction\n";
    for(int side=0;side<2;side++)for(int hz:{30,60,120,250})for(bool feather:{false,true}){
        preview.clear();
        driven->spec.road.layout=Fixture::Level;
        driven->spec.road.constant=side?Surface::Ice:Surface::Wet;
        driven->place({},0.,side?0.:20.);
        int simulated=0;
        int events=0;
        auto press=[&](double value,int k){
            double now=double(k)/hz;
            preview.update(side?0.:value,side?value:0.,now);
            while(simulated<preview.ticks){
                driven->step({0.,side?value:0.,side?0.:value,0.,1,Controls::Raw});
                ++simulated;
            }
            auto taps=preview.take().pedals;
            require(!taps[1-side],"intervention on other pedal during preview");
            if(auto cue=taps[side]){
                require(cue.intervention()&&((cue.kind>=Cue::Reduce)==bool(side)),"wrong actuator in preview");
                ++events;
            }
        };
        for(int k=0;k<hz;k++)press(1.,k);
        require(preview.side<0&&!events,"held pedal on settings entry");
        press(0.,hz);
        for(int k=1;k<=4*hz;k++){
            press(feather&&k>hz?.09:1.,hz+k);
            if(4*k<=hz)require(preview.side<0,"early preview");
        }
        double peak=*std::max_element(preview.history.begin(),preview.history.end());
        exercises<<(side?"RT":"LT")<<","<<hz<<","<<feather<<","<<events<<","
                 <<3.6*preview.speed<<","<<peak<<","<<preview.reduction<<"\n";
        require(preview.complete()&&preview.side==side&&peak>.06&&events>2,"no live intervention");
        require(simulated==PedalTrial::limit&&preview.speed==abs(driven->speed()),"preview differs from direct driving");
        if(!feather)require(events>14&&(side?preview.speed>1.:preview.speed<.10),"incorrect full-pull response");
        if(feather&&!side)require(preview.speed>5.&&preview.reduction<.01,"brake test ignored pedal modulation");
        if(feather&&side)require(preview.speed<1.5&&preview.reduction<.01,"traction test ignored pedal modulation");
        int total=events;
        for(int k=1;k<2*hz;k++)press(k%40?.81:.79,hz*5+k);
        require(events==total&&preview.complete(),"preview chatter");
        press(0.,hz*7);
        require(preview.side<0,"preview stuck after release");
    }
    std::ofstream record(dir/"triggers.csv");
    record<<"cue,side,onset_ms,last_ms,peak,sum,opposite_max,wire_peak,wire_mean,wire_opposite_max,profile\n";
    double previousEnergy[2][10]{};
    for(bool crisp:{false,true})for(int side=0;side<2;side++)for(auto cue:{Cue::Takeup,Cue::Stop,Cue::Lift,Cue::Dump,Cue::Reapply,Cue::Pump,
                                               Cue::Reduce,Cue::LimitTorque,Cue::Bite}){
        Synth synth;
        Scene m;m.pedals[side]={cue,.94};
        Settings off;off.percent[Triggers]=0;
        Scene silent=m;silent.scale(off);require(!silent.peak(),"trigger trim");
        Settings knobs;knobs.crisp=crisp;
        m.scale(knobs);
        Scene mailbox;mailbox.combine(m);synth.feed(mailbox);
        std::array<Samples,496> pcm;
        for(int n=0;n<16;n++){
            if(n==1){Scene change;change.crisp=!crisp;synth.feed(change);}
            synth.render(pcm.data()+31*n,31);
        }
        double total=0.,peak=0.,opposite=0.,energy=0.,moment=0.;
        double crest=0.,bias=0.,leak=0.;
        for(int i=0;i<16;++i){
            auto block=std::span<const Samples,triton::block>(pcm.data()+i*triton::block,triton::block);
            auto packet=triton::stereo(block);
            require(packet.valid(),"invalid control packet");
            for(int j=0;j<triton::block;j++){
                double out=expand(packet.data[2+j+side*triton::block]);
                double other=expand(packet.data[2+j+(1-side)*triton::block]);
                double input=block[j][2+side];
                require(abs(out-input)<.017&&((input==0)==(out==0)),"corrupt pulse timing");
                crest=max(crest,abs(out));bias+=out;leak=max(leak,abs(other));
            }
        }
        int first=-1,last=-1;
        for(int n=0;n<int(pcm.size());n++){
            double x=pcm[n][2+side];
            if(abs(x)>1.e-6){if(first<0)first=n;last=n;}
            peak=max(peak,abs(x));total+=x;moment+=n*x;energy+=x*x;
            opposite=max(opposite,abs(double(pcm[n][3-side])));
        }
        record<<int(cue)<<","<<side<<","<<first*.25<<","<<last*.25<<","<<peak<<","<<total<<","<<opposite
              <<","<<crest<<","<<bias/(last+1)<<","<<leak<<","<<(crisp?"Crisp":"Classic")<<"\n";
        require(crest>(crisp?.44:.75)&&crest<.97&&abs(bias/(last+1))<.007&&leak==0.,"wire pulse bias or wrong side");
        auto& base=previousEnergy[side][int(cue)];
        if(crisp){
            constexpr int samples[]={0,90,90,90,90,90,90,114,90,90};
            constexpr double peaks[]={0.,.4613,.5200,.4613,.5480,.4613,.5200,.4706,.4924,.4613};
            constexpr double relative[]={0.,.798,.913,.898,.921,.798,.913,.761,.909,.898};
            require(first==0&&last+1==samples[int(cue)]&&
                    abs(peak-peaks[int(cue)])<.001,"crisp stroke changed");
            require(abs(energy/base-relative[int(cue)])<.005,"energy of shaped command");
            // Check the frequency range of the new wave on the actual
            // packet bytes, including conversion to and from mu-law.
            double pass=0.,full=0.;
            for(int f=0;f<=2000;f+=5){
                double a=0.,b=0.;
                for(int j=0;j<=last;++j){
                    double x=expand(triton::encode(pcm[j][side+2]));
                    a+=std::cos(2*pi*j*f/rate)*x;
                    b+=std::sin(2*pi*j*f/rate)*x;
                }
                full+=a*a+b*b;
                if(f>=95&&f<=175)pass+=a*a+b*b;
            }
            require(pass>.89*full,"click missed the measured pass band");
            bool reversed=cue==Cue::Takeup||cue==Cue::Bite||cue==Cue::Reapply;
            require((pcm[16][side+2]>0.)==reversed,"detent or return stroke points the wrong way");
            require(abs(moment)<.0002,"asymmetric impulse");
        }else{
            base=energy;
            require(first==0&&last<=(cue==Cue::Reduce?106:64)&&peak>.77&&peak<.96,"unbounded control pulse");
        }
        // A compensating stroke begins at 8 ms. At full stop both
        // strokes fit within two USB packets, including the release.
        if(!crisp&&cue==Cue::Stop){
            for(int j=0;j<30;++j)
                require(abs(pcm[32+j][side+2]-.68*pcm[j][side+2])<1e-6,"unbraked stop");
            require(last==61,"stop timing");
        }
        require(abs(total)<1.e-5&&opposite==0.,"unbalanced or leaking impulse");
        require(!synth.display().pedals[side]&&!synth.urgent(side),"state after pulse");
        synth.feed(m);
        require(synth.urgent(side)&&!synth.urgent(1-side),"pad side");
        require(synth.takePad(side).shape==(crisp?Pad::Snap:Pad::Click)&&!synth.urgent(side)&&
            synth.takePad(side).shape==Pad::Quiet&&synth.takePad(1-side).shape==Pad::Quiet,"single pad accent");
    }
    // The torque cut on the right is a balanced launch stroke plus
    // its inverted copy 6 ms later. A lift during the correction must
    // not truncate it. The physical travel stop still wins below.
    for(double gain:{.103,.12,.133,.137,.77,1.}){
        Synth cut,base;
        std::array<Samples,155> a,b;
        cut.trigger(1,{Cue::Reduce,gain});
        base.trigger(1,{Cue::LimitTorque,gain});
        base.render(b.data(),int(b.size()));
        cut.render(a.data(),80);
        cut.trigger(1,{Cue::Lift,gain*.45});
        cut.render(a.data()+80,int(a.size())-80);
        for(size_t j=0;j<a.size();j++){
            double expected=b[j][3]-(j<24?0.:.30*b[j-24][3]);
            require(abs(a[j][3]-expected)<1.e-6&&a[j][2]==0.,"right grip torque cut and return");
        }
    }
    Synth s;
    Scene press;press.pedals[0]={Cue::Stop,.85};press.pedals[1]={Cue::Takeup,.5};s.feed(press);
    require(s.urgent(0)&&s.urgent(1),"simultaneous pedal taps");
    s.clear();
    require(!s.urgent(0)&&!s.urgent(1)&&!s.display().pedals[0],"clear during click");
    // Both sides can be active together. Continuous cuts do not bury
    // the pressure stroke, and the physical stop always has priority.
    std::array<Samples,triton::block> audio;
    s.trigger(0,{Cue::Dump,.9});s.takePad(0);
    s.render(audio.data(),triton::block);
    s.trigger(0,{Cue::Reapply,.7});s.trigger(1,{Cue::Reduce,.95});
    require(!s.urgent(0)&&s.urgent(1),"independent grip timing");
    s.takePad(1);
    s.trigger(1,{Cue::Stop,.85});
    require(s.urgent(1)&&s.display().pedals[1].kind==Cue::Stop,"travel stop lost under torque cut");
    for(int side=0;side<2;++side)for(int count:{5,6,7})for(int cancel:{0,1,2}){
        Synth t;
        auto attack=side?Cue::Reduce:Cue::Dump;
        auto repeat=side?Cue::LimitTorque:Cue::Pump;
        t.trigger(side,{attack,.84});
        for(int i=0;i<count;++i){
            t.render(audio.data(),triton::block);
            if(!i)t.takePad(side);
        }
        t.trigger(side,{repeat,.61},false);
        require(t.waiting(side)==(count==6)&&t.urgent(side)==(count==7),"one-packet intervention guard");
        if(cancel==1)t.clear();
        if(cancel==2)t.trigger(side,{Cue::Stop,.93});
        for(int i=0;i<6;++i){
            t.render(audio.data(),triton::block);
            bool due=cancel==2?!i:cancel==0&&count>5&&i==(count==6);
            require(t.urgent(side)==due&&!t.urgent(1-side),"late or duplicated pad accent");
            if(due){
                auto got=t.display().pedals[side].kind;
                require(cancel==2?got==Cue::Stop:got==repeat&&!t.crispPulse(side),"changed queued stroke");
                t.takePad(side);
            }
        }
    }
}
// The physical edge can interrupt at either side of the physics update.
// A deferred onset needs current evidence all the way to the wire.
void simultaneous(){
    constexpr int n=triton::block;
    Samples block[n];
    enum Exit{Hold,Quiet,Stall,Release,Mute,Clear};
    for(int side:{0,1})for(int order:{0,1,2})for(auto ending:{Hold,Quiet,Stall,Release,Mute,Clear}){
        Synth s;
        Tap stop{Cue::Stop,.85};
        auto action=Intervention::onset(side,.17);
        Scene m;m.pedals[side]=m.effort[side]=action;
        if(order==0)s.trigger(side,stop);
        if(order==1)m.travel[side]=stop;
        s.feed(m);
        if(order==2)s.trigger(side,stop);
        require(s.waiting(side),"lost action during physical stop");
        for(int k=0;k<12;k++){
            if(k){
                Scene live;
                live.crisp=false;
                live.effort[side]=Intervention::onset(side,.67);
                if(k>=2){
                    if(ending==Stall)live={};
                    if(ending==Quiet)live.effort={};
                    if(ending==Release&&k==2)live.travel[side]={Cue::Lift,.28};
                    if(ending==Mute){Settings off;off.percent[Triggers]=0;live.scale(off);}
                    if(ending==Clear&&k==2)s.clear();
                }
                if(k<2||ending!=Stall)s.feed(live);
            }
            s.render(block,n);
            require(!s.urgent(1-side),"wrong side after full pull");
            auto tap=s.stroke(side);
            if(k==0)require(tap.kind==Cue::Stop,"stop displaced by intervention");
            else if(ending==Hold&&k==7){
                require(tap.kind==action.kind&&tap.gain==Intervention::onset(side,.67).gain,
                        "wrong control level on a delayed first action");
                require(!s.crispPulse(side),"delayed command used old setup");
            }else require(!tap.intervention(),"late action after release, mute, quiet, stall or pause");
            if(tap)s.takePad(side);
        }
        require(!s.waiting(side),"action still pending");
    }
}
// Check every single-corner transient at low, nominal and maximum trim.
// Inspect the whole decoded grip command, including across USB packets.
void impulseCheck(fs::path dir){
    constexpr int classicEnds[]={64,58,52,61,106,52,133,106,52,55,52,55,52};
    constexpr int crispEnds[]={89,68,89,89,96,67,89,91,67,89,89,68,67};
    static_assert(std::size(classicEnds)==Attacks&&std::size(crispEnds)==Attacks);
    std::ofstream out(dir/"transients.csv");
    out<<"kind,side,level,first_sample,last_sample,peak,signed_fraction,opposite_max,profile\n";
    for(bool crisp:{false,true})for(int k=0;k<Attacks;++k)for(int side=0;side<2;++side){
        for(double level:{.25,.5,.75,1.,1.5,2.25}){
            Synth synth;
            Scene input;
            input.crisp=crisp;
            input.tires[2+side].attack[k]=level;
            synth.feed(input);
            int first=-1,last=-1;
            double sum=0.,area=0.,peak=0.,opposite=0.;
            for(int block=0;block<16;++block){
                if(block==1){Scene change;change.crisp=!crisp;synth.feed(change);}
                std::array<Samples,triton::block> packet;
                synth.render(packet.data(),triton::block);
                auto encoded=triton::stereo(packet);
                for(int j=0;j<triton::block;++j){
                    double y=expand(encoded.data[2+j+side*triton::block]);
                    opposite=max(opposite,abs(expand(encoded.data[2+j+(1-side)*triton::block])));
                    sum+=y;area+=abs(y);peak=max(peak,abs(y));
                    if(y!=0.){
                        if(first<0)first=triton::block*block+j;
                        last=triton::block*block+j;
                    }
                }
            }
            require(area>0.&&opposite==0.,"missing or leaking single-corner hit");
            out<<k<<','<<side<<','<<level<<','<<first<<','<<last<<','<<peak<<','<<sum/area<<','<<opposite<<','
               <<(crisp?"Crisp":"Classic")<<'\n';
            require(first==0&&last==(crisp?crispEnds[k]:classicEnds[k]),"incomplete actuator return stroke");
            require(abs(sum)<.010*area,"directional bias in isolated grip hit");
        }
        // A stronger hit follows before the first has completed.
        // Check the electrical balance upstream of wire compression.
        for(int separation:{8,31,62}){
            Synth synth;
            double sum=0.,moment=0.,energy=0.;
            for(int i=0;i<320;i++){
                if(i==0||i==separation){
                    Scene s;s.crisp=crisp;
                    s.tires[2+side].attack[k]=i?.34:.156;
                    synth.feed(s);
                }
                Samples q{};
                synth.render(&q,1);
                double v=q[2+side];
                sum+=v;moment+=v*i;energy+=v*v;
                require(!q[3-side],"opposite side in repeated hit");
            }
            require(energy>1.e-3&&abs(sum)<1.e-5&&abs(moment)<.0002,"stronger hit truncated the return stroke");
        }
    }
}
// Exercise the real physics, display and controller rates together.
// The USB worker can get two display frames before its next write, or
// a scene can arrive several packets late. A stale event must never be
// replayed between the leading and braking strokes of a fresh one.
void cadence(fs::path dir){
    auto car=std::make_unique<Car>();
    std::ofstream out(dir/"cadence.csv");
    out<<"side,fps,frame_stall,events,first_ms,min_interval_ms,max_interval_ms\n";
    for(int side=0;side<2;side++)for(int hz:{30,60,90,120,250})for(bool stall:{false,true}){
        car->spec.road.layout=Fixture::Level;car->spec.road.constant=side?Surface::Ice:Surface::Wet;
        car->place({},0,side?4.:32.);
        Pickup pickup;
        pickup.sample(*car);
        Synth synth;
        int tick=0,frame=0,last=-1,first=-1,events=0,minimum=rate,maximum=0;
        for(int i=0;i<2*rate;i+=triton::block){
            while((frame+1)*rate<=i*hz){
                ++frame;
                while(tick<frame*500/hz){
                    car->step(side?Controls{0.,1.,0.,0.,1,Controls::Raw}:
                         Controls{0.,0.,tick>35?1.:0.,0.,1,Controls::Raw});
                    pickup.sample(*car);tick++;
                }
                if(stall&&frame%13<2)continue;
                auto scene=pickup.take();
                scene.scale({});
                synth.feed(scene);
            }
            std::array<Samples,triton::block> block;
            synth.render(block.data(),triton::block);
            require(!synth.urgent(1-side),"assist accent on wrong side");
            if(!synth.urgent(side))continue;
            auto tap=synth.display().pedals[side];
            require(tap.intervention()&&synth.takePad(side).shape==Pad::Snap,"missing assist stroke");
            if(last<0)first=i;
            else{
                minimum=min(minimum,i-last);maximum=max(maximum,i-last);
                require(i-last>=7*triton::block,"two intervention clicks ran together");
            }
            last=i;events++;
        }
        require(first>=0&&first<(side?.16:.33)*rate,"missed intervention onset");
        require(events>=(side?13:9)&&maximum<.32*rate,"lost feedback during sustained control");
        out<<(side?"RT":"LT")<<','<<hz<<','<<stall<<','<<events<<','<<first*.25<<','<<minimum*.25<<','<<maximum*.25<<'\n';
    }
}
void signalTrace(){
    using namespace triton;
    Synth synth;
    SignalTrace trace;
    std::array<Samples,block> buffer{};
    // Include both ends of each buffer. Front channels are pad data.
    for(auto& row:buffer)row={1.f,-1.f,0.f,0.f};
    buffer.front()[2]=.34f;buffer.back()[2]=-.78f;
    buffer.front()[3]=-.08f;buffer.back()[3]=.94f;
    auto wire=stereo(buffer);
    SignalTrace::Packet first;
    synth.trigger(0,{Cue::Dump,.8});
    first.read(1.,wire,synth,false);
    require(first.at==1.&&!first.crisp&&first.side[0].pedal==Cue::Dump&&first.side[1].pedal==Cue::None,
            "pedal start on the wrong grip");
    require(first.side[0].low==expand(wire.data[32])&&first.side[0].high==expand(wire.data[2])&&
            first.side[1].low==expand(wire.data[33])&&first.side[1].high==expand(wire.data[63]),
            "monitor must read the encoded grip packets");
    trace.add(first);
    SignalTrace::Packet accent;
    accent.at=1.003;accent.side[0].pad=true;accent.crisp=false;
    trace.add(accent);
    auto column=trace.plot().back();
    require(column.at==accent.at&&column.side[0].pad&&!column.side[1].pad&&!column.crisp&&
            column.side[0].pedal==Cue::Dump&&column.side[1].high==first.side[1].high,"split grip and pad timestamps");
    SignalTrace::Packet next;next.at=1.016;next.side[1].pedal=Cue::Stop;
    trace.add(next);
    auto plot=trace.plot();
    require(plot.back().side[1].pedal==Cue::Stop&&plot.back().crisp&&plot.back().side[0].pedal==Cue::None&&
            !plot.back().side[0].pad&&plot[plot.size()-2].side[0].pad,"profile marker or time bin");
    for(int k=0;k<256;k++){
        auto raw=wire;
        std::fill(raw.data.begin()+2,raw.data.end(),uint8_t(k));
        next.read(1.02+k*.001,raw,synth,true);
        for(auto& lane:next.side)require(lane.low+lane.high==expand(uint8_t(k)),"signed mu-law decoding");
    }
    for(int k=0;k<3;++k){
        auto bad=wire;
        if(!k)bad.data[0]=0x83;
        if(k==1)--bad.length;
        if(k==2)--bad.data[1];
        next.read(1.,bad,synth,true);
        require(!next.at&&!next.side[0].low&&next.side[0].pedal==Cue::None,"invalid monitor input");
    }
    for(int j=0;j<800;++j){
        next.at=3.+j*period;next.side[1].low=float(-j/1000.);
        trace.add(next);
    }
    plot=trace.plot();
    require(trace.size==trace.ring.size()&&plot.front().at&&plot.back().side[1].low==-.799f,
            "trace ring wrap");
    trace.now+=SignalTrace::window+.00001;
    for(auto& p:trace.plot())require(!p.at,"stale data in trace");
    trace.add(first);
    require(trace.size==1&&trace.now==1.&&trace.plot().back().side[0].pedal==Cue::Dump,"trace clock reversal");
    trace.clear();
    require(!trace.size&&!trace.now&&!trace.plot().back().at,"trace clear");
}
void interventionDisplay(){
    auto car=std::make_unique<Car>();
    car->spec.road.layout=Fixture::Level;
    car->place({},0.,12.);
    auto& a=car->state;
    a.inputs.gear=1;a.pathSpeed=12.;
    a.wheels[0].load=3200.;
    a.wheels[0].brake.absScale=.4;
    a.ev.antilock=.97;
    a.inputs.power=1.;
    auto& motor=a.ev.motor[0];
    motor.requested=200.;motor.permitted=50.;motor.tc=.25;
    a.ev.traction=.75;
    Pickup pickup;
    auto verify=[&](double lt,double rt,bool regen){
        ++a.tick;a.clock+=spec::tick;
        pickup.sample(*car);auto signal=pickup.take();
        DriveInterventions display(a);
        require(abs(display.relief-lt)<1.e-6&&abs(display.cut-rt)<1.e-6&&display.regenLimited==regen,
                "dormant cycle or wrong pedal indicator");
        require(display.relief==pickup.demand(0)&&display.cut==pickup.demand(1)&&
                bool(signal.effort[0])==bool(lt)&&bool(signal.effort[1])==bool(rt),
                "controller and dash use different interventions");
    };
    verify(0.,.75,false); // Full throttle with a residual pressure scale.
    a.inputs.power=0.;a.ev.traction=0.;a.ev.regenDemand=1850.;
    motor.requested=-40.;motor.permitted=-10.;
    verify(0.,0.,true);
    a.inputs.brake=1.;
    verify(.6,0.,true);
    a.pathSpeed=1.;
    verify(0.,0.,true);
    a.pathSpeed=12.;a.wheels[0].load=0.;
    verify(0.,0.,true);
    a.wheels[0].load=3200.;a.inputs.flags|=Controls::NoABS;
    verify(0.,0.,false);
}
void encoding(){
    using namespace triton;
    for(int side=0;side<2;side++){
        Synth synth;
        Accents route;
        Startup active;
        uint64_t pedals=0,wheels=0;
        auto packet=[&](int i,bool receiver=true){
            std::array<Samples,block> buffer{};
            synth.render(buffer.data(),block);
            return route.pair(synth,1.+period*i,receiver,active,pedals,wheels);
        };
        Scene edge;
        edge.tires[side].hit(Limit,.62);
        edge.tires[1-side].hit(Limit,.20);
        synth.feed(edge);
        require(synth.frontHit(side)&&!synth.urgent(side),"wheel tick counted as a pedal");
        auto first=packet(0);
        require(!first[side]&&route.waiting(side)&&!route.waiting(1-side),"directional stop timing");
        require(!packet(1)[side]&&!packet(2)[side]&&route.waiting(side),"early wheel cue");
        auto front=packet(3);
        require(route.wheels&&front[side].shifted&&front[side].stroke==1.&&front[side].cue.shape==Pad::Snap&&
                !front[1-side]&&!packet(4)[side],"incorrectly paired wheel cue");
        // A brake or accelerator wins even when it arrives one
        // packet later and on the opposite side.
        synth.clear();synth.feed(edge);packet(5);
        synth.trigger(1-side,{Cue::Stop,.85});
        auto held=packet(6);
        require(!held[0]&&!held[1]&&!route.waiting(side)&&route.waiting(1-side)&&wheels==1,"lost pedal priority");
        require(!packet(7)[1-side]&&!packet(8)[1-side]&&route.waiting(1-side),"early pedal cue");
        auto tap=packet(9);
        require(!route.wheels&&tap[1-side].shifted&&!tap[side]&&!pedals,"lost pedal on the paired report");
        synth.clear();
        Scene strike;
        for(int i=0;i<2;++i)strike.tires[i].hit(Strike,.94);
        synth.feed(strike);
        auto wall=packet(10,false);
        require(wall[0]&&wall[1]&&!wall[0].shifted&&wall[1].cue.shape==Pad::Tone&&wall[1].cue.freq==113.&&wall[1].cue.milliseconds==18,"bilateral wall impact");
        synth.clear();edge.crisp=false;synth.feed(edge);
        require(!synth.frontHit(side)&&synth.takePad(side).shape==Pad::Click,"classic trackpad scheduling");
        synth.clear();edge={};edge.tires[side+2].hit(Bump,.7);synth.feed(edge);
        require(!synth.frontHit(side)&&synth.takePad(side).shape==Pad::Quiet,"rear bump echoed on trackpad");
    }
    {
        Pad tick{Pad::Click,.37,0,0,0,0,8},stop{Pad::Click,.52,0,0,0,0,8};
        PadDelay pad[2]{};
        uint64_t skipped=0;
        Startup opening;
        opening.begin(true);
        for(int i=0;i<3;i++){
            double t=i*.0021;
            auto a=pad[i%2].advance(tick,t,true,opening,skipped);
            require(a&&!a.shifted&&a.ready(t+.0019,t+period),"immediate opening accent");
            require(!a.ready(t+.006,t+.009),"late opening accent");
            opening.after(t,t+period);
        }
        require(!pad[0].advance(tick,1.,true,opening,skipped)&&pad[0].pending,"steady receiver buffers one accent");
        require(!pad[1].advance({},1.,true,opening,skipped),"no accent on the other side");
        auto a=pad[0].advance({},1.+period,true,opening,skipped);
        require(a.shifted&&a.stroke==1.&&a.cue.level==tick.level&&a.ready(1.0094,1.+2*period),"align active click peaks");
        require(!a.ready(1.0094,1.010)&&!a.ready(1.014,1.02),"do not starve PCM or replay a stale accent");
        require(!pad[0].advance({},1.+2*period,true,opening,skipped)&&!skipped,"single accent per stroke");
        require(!pad[0].advance(tick,2.,true,opening,skipped)&&!pad[0].advance(stop,2.+period,true,opening,skipped),
                "stop supersedes an adjacent tick");
        require(pad[0].advance({},2.+2*period,true,opening,skipped).cue.level==stop.level&&skipped==1,"only the stop remains");
        require(!pad[0].advance(tick,3.,true,opening,skipped),"pending on pause");
        pad[0]={};
        require(!pad[0].advance({},4.,true,opening,skipped),"no accent on resume");
        a=pad[0].advance(stop,5.,false,opening,skipped);
        require(a&&!a.shifted&&!pad[0].pending&&a.ready(5.002,5.+period),"wired USB unchanged");
        opening.begin(true);
        require(!pad[0].advance(Pad::snap(.52),6.,true,opening,skipped),"instantaneous accent on a cold grip");
        for(double dt:{.003,.006,.014,.017})
            require(!pad[0].advance({},6.+dt,true,opening,skipped),"counted packets instead of elapsed time");
        a=pad[0].advance({},6.022,true,opening,skipped);
        require(a&&a.shifted&&a.ready(6.024,6.030)&&!a.ready(6.029,6.034)&&!a.ready(6.018,6.030),
                "shaped accent timing");
        require(!a.ready(6.021,6.022)&&a.retry(6.021,6.022)&&!a.retry(6.027,6.028),
                "bad retry after low-water signal");
        require(!pad[0].advance({},6.037,true,opening,skipped),"double accent");
    }
    {
        Accents a;
        Startup opening;
        constexpr double t=42.,p=t+3.*period;
        require(a.packetTime(p,p-period,opening)==p,"changed the clock without a pad note");
        for(int i=0;i<2;++i){
            auto& note=a.queue[i].pending;
            note={Pad::snap(.52),t,true};
            opening.begin(true);
            require(a.packetTime(p,p-period,opening)==p,"changed the Puck opening burst");
            opening.begin(false);
            double at=a.packetTime(p,p-period,opening);
            require(abs(at-(p-.00161))<1.e-9&&note.ready(at+.0018,p+period),
                    "missed aligned grip and trackpad peaks");
            for(double d:{.005,.014,.017,.032,.048})
                require(a.packetTime(t+d,t+d-period,opening)==t+d,"changed an unrelated packet");
            require(a.packetTime(p,p-.005,opening)==p,"bunched stereo after a late write");
            note.shifted=false;
            require(a.packetTime(p,p-period,opening)==p,"shifted a wired accent");
            note={Pad{Pad::Click,.37,0,0,0,0,8},t,true};
            require(a.packetTime(p,p-period,opening)==p,"shifted a Classic click");
            note={};
        }
    }
    Startup startup;
    for(bool receiver:{true,false,true}){
        startup.begin(receiver);
        double due=1.;
        for(int i=0;i<40;i++){
            double sent=due+(i==1?.0018:i==6?.002:0.);
            double next=startup.after(sent,due+period);
            if(receiver&&i<2)require(abs(next-sent-.00205)<1.e-10,"slow opening");
            else require(abs(next-due-period)<1.e-10,"steady playback drift");
            due=next;
        }
        require(!startup.remaining,"unfinished opening");
    }
    require(start().valid()&&stop(3).valid()&&!stop(0).valid(),"setup commands");
    require(encode(0)==0xff&&encode(-1.)==0&&encode(1.)==0x80&&encode(.5)==0x8f&&encode(-.5)==0x0f,"G.711");
    std::array<Samples,block> data{};
    auto packet=stereo(data);
    require(packet.valid()&&packet.data[1]==31,"stream size");
    for(int i=2;i<64;i++)require(packet.data[i]==255,"silence");
    data[0]={-.3f,.1f,.5f,-1.f};data[30]={0,0,1,-.5f};
    packet=stereo(data);
    require(packet.data[2]==0x8f&&packet.data[33]==0&&packet.data[32]==0x80&&packet.data[63]==15,"stereo lanes");
    require(quiet(0).valid()&&quiet(1).valid()&&!quiet(2).valid(),"bound trackpad indices");
    for(int i=0;i<2;++i){
        auto snap=note(i,Pad::snap(.72),1.5);
        require(snap.valid()&&snap.data[0]==0x83&&snap.data[1]==i&&int8_t(snap.data[2])==-2&&
                snap.data[3]==100&&!snap.data[4]&&snap.data[5]==15&&!snap.data[6]&&
                !snap.data[7]&&!snap.data[8]&&!snap.data[9],"wrong pad impulse or trim");
    }
    auto left=note(0,{Pad::Tone,.5,212,0,13,49,54},1.);
    auto right=note(1,{Pad::Sweep,.78,298,124,0,0,42},1.);
    require(left.valid()&&left.data[0]==0x83&&left.data[1]==0&&int8_t(left.data[2])==-6&&left.data[3]==212&&left.data[5]==54&&left.data[7]==13&&left.data[9]==49,"LFO tone");
    require(right.valid()&&right.data[0]==0x84&&right.data[1]==1&&right.data[3]==42&&right.data[5]==42&&right.data[6]==1&&right.data[7]==124,"right trackpad sweep");
    require(!note(0,{Pad::Click,.6},0.).valid()&&note(1,{Pad::Click,.6},1.).data[0]==0x82,"tap and silence");
    std::array<uint8_t,54> input{};
    Axes a;require(!a.read(input),"input ID");
    input[0]=0x42;input[8]=255;input[9]=127;input[11]=128;
    require(a.read(input)&&a.gas==1.&&a.brake==0.&&a.stick==1.,"simultaneous left and throttle");
    input[10]=255;input[11]=127;
    require(a.read(input)&&a.stick==-1.&&a.gas==1.,"simultaneous right and throttle");
    input[5]=8;require(a.read(input)&&a.click[0]&&!a.click[1],"brake detent");
    input[5]=0;input[4]=128;require(a.read(input)&&!a.click[0]&&a.click[1],"throttle detent");
    uint8_t signal[]={0x44,1,32,0,0,0};Acknowledgement ack;
    require(ack.read(signal)&&ack.channel==1&&ack.flags==Acknowledgement::OK,"parse firmware feedback");
    uint8_t desc[]={0x75,8,0x85,0x82,0x95,3,0x91,2,0x85,0x83,0x95,9,0x91,2,0x85,0x84,0x95,8,0x91,2,
                    0x85,0x86,0x95,3,0x91,2,0x85,0x88,0x95,63,0x91,2};
    require(supports(desc),"recognize HID output widths");
    desc[30]=0xb1;require(!supports(desc),"reject feature instead of output");
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/haptics";fs::create_directories(dir);
    try{
        encoding();signalTrace();interventionDisplay();controlCheck(dir);simultaneous();impulseCheck(dir);cadence(dir);
        std::ofstream log(dir/"levels.csv");
        log<<"run,front_left,front_right,left_grip,right_grip,peak,bump,valve,abs,tc,slide,strike,glass,release,clicks,tones,sweeps,brake,throttle,fl_ms,fr_ms,rl_ms,rr_ms\n"<<std::fixed<<std::setprecision(5);
        auto car=std::make_unique<Car>();
        auto coast=[](int){return Launch::neutral;};
        auto setup=[&](pg::Surface road,double speed,Fixture kind=Fixture::Level){
            car->spec.road.layout=kind;car->spec.road.constant=road;car->place({},0,speed);
        };
        setup(pg::Surface::Dry,0.);
        auto idle=run(log,"idle",*car,504,coast,80);
        setup(pg::Surface::Dry,14.);
        auto dry=run(log,"dry",*car,800,coast,80);
        setup(pg::Surface::Gravel,14.);
        auto gravel=run(log,"gravel",*car,800,coast,80);
        setup(pg::Surface::Cobbles,14.);
        auto blocks=run(log,"cobbles",*car,800,coast,80);
        setup(pg::Surface::Dry,12.,Fixture::LeftBump);
        auto bump=run(log,"single wheel",*car,760,coast);
        setup(pg::Surface::Wet,32.);
        auto absTest=run(log,"ABS",*car,936,[](int i){return Controls{0,0,i>35?1.:0.,0,1,Controls::Raw};});
        setup(pg::Surface::Ice,4.);
        auto drive=run(log,"wheelspin",*car,760,[](int){return Controls{0,1,0,0,1,Controls::Raw};});
        setup(pg::Surface::Ice,4.);
        auto noTC=run(log,"traction off",*car,600,[](int){return Controls{0,1,0,0,1,Controls::Raw|Controls::NoTC};});
        setup(pg::Surface::Wet,32.);
        auto noABS=run(log,"ABS off",*car,600,[](int){return Controls{0,0,1,0,1,Controls::Raw|Controls::NoABS};});
        setup(pg::Surface::Dry,24.);
        auto skid=run(log,"drift",*car,800,[](int){return Controls{1.,1.,0,0,1,Controls::Raw|Controls::NoTC|Controls::NoESC};});
        setup(pg::Surface::Dry,24.);
        auto regen=run(log,"regen",*car,600,[](int){return Controls{0,0,0,0,1,Controls::Raw};});
        Launch{}.position(*car);
        auto left=run(log,"left impact",*car,248,coast);
        Launch{ImpactCase::Passenger,32}.position(*car);
        auto right=run(log,"right impact",*car,248,coast);
        Launch::catchDoor(Panel::LeftFront,32).position(*car);
        auto door=run(log,"door hinge",*car,384,coast);
        require(idle.maxSample<.0005&&!idle.clicks&&!idle.sweeps&&!idle.tones,"motor at rest");
        require(dry.rms(2)>.001&&gravel.rms(2)>dry.rms(2)*2&&blocks.rms(2)>dry.rms(2)*2,"road texture");
        require(bump.rms(2)>bump.rms(3)*1.5&&bump.onset[0]&&bump.onset[2]>bump.onset[0]+145&&bump.onset[2]<bump.onset[0]+340,"left curb arrives at front first");
        require(absTest.brakePeak>.1&&absTest.high(Valve)>.1&&drive.high(Cut)>.1,"ABS and traction modulation");
        require(absTest.brake>=8&&!absTest.cuts&&absTest.rms(2)>absTest.rms(3)*4,"independent left ABS");
        require(drive.cuts>=10&&!drive.brake&&drive.rms(3)>drive.rms(2)*10,"independent right traction");
        require(!noTC.cuts&&!noABS.brake&&!skid.cuts&&!regen.cuts&&!regen.brake,"inactive assistance");
        require(skid.high(Scrub)>.45&&skid.high(Limit)>.56&&regen.high(Regen)>.18,"slide, end stop and regen");
        require(left.rms(2)>left.rms(3)*1.5&&right.rms(3)>right.rms(2)*1.5&&left.high(Strike)>.35&&right.high(Glazing)>.15,"impact direction and glazing");
        require(door.high(Separation)>.3&&door.high(Clip)>.3,"hinge and fastener");
        require(absTest.clicks>0&&skid.clicks>0&&left.tones>0,"separate pad effects");
        Synth synth;Scene test;
        test.tires[0].hit(Bump,.82);test.tires[1].level[Tread]=1.;
        Settings off;off.percent[Master]=0;test.scale(off);require(test.peak()==0.,"mute");
        std::array<Samples,64> samples{};
        for(int i=0;i<500;i++){
            auto frame=exercise(i*.016,(i-1)*.016);
            synth.feed(frame);synth.render(samples.data(),64);
            if(i<125)for(auto sample:samples)if(i%31>8&&i%31<27){
                int target=(int(i*.032)+2)%4;
                for(int ch=0;ch<4;ch++)if(ch!=target)require(abs(sample[ch])<.001,"isolated check");
            }
        }
        synth.clear();synth.render(samples.data(),64);
        for(auto sample:samples)require(sample==Samples{},"no stale energy after stop");
        std::ofstream out(dir/"report.md");
        out<<"# Haptics\n\nThe simulated bump reached the left front pickup at "<<bump.onset[0]<<" ms and the left rear at "
           <<bump.onset[2]<<" ms. Gravel produced "<<std::fixed<<std::setprecision(1)<<gravel.rms(2)/dry.rms(2)
           <<" times the dry asphalt RMS. The nearer grip produced "<<left.rms(2)/left.rms(3)<<" and "<<right.rms(3)/right.rms(2)
           <<" times the opposite grip RMS in the two pole tests.\n\n"
           <<"The wet stop generated "<<absTest.brake<<" LT events and no RT events. Left grip RMS was "
           <<absTest.rms(2)/absTest.rms(3)<<" times the right. The ice launch produced "<<drive.cuts
           <<" RT events and no LT events. Right grip RMS was "<<drive.rms(3)/drive.rms(2)
           <<" times the left. The checks with each assist disabled and with regeneration alone had no corresponding events. "
           <<"These are digital signal levels before the controller.\n\n";
        coupling(out);
        stopCheck(out);
        turns(out,dir);
        triggerOverlap(out,dir);
        out<<"PASS\n";
        std::cout<<"haptics pass\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
