#include "works_driver.hpp"
#include "stream_audio.hpp"
#include "haptics.hpp"
#include "variation.hpp"
#include <chrono>
#include <bit>
using namespace pg;
using namespace pg::audio;
using namespace pg::audio::check;

namespace {
double pulse(int wheel,double amount){
    touch::Scene m;
    m.tires[wheel].hit(touch::DeckStop,amount);
    auto off=m;
    touch::Settings settings;
    settings.percent[touch::RoadFeel]=0;off.scale(settings);
    require(!off.peak(),"Road slider must mute deck strokes");
    m.scale({});
    touch::Synth s;
    s.feed(m);
    touch::Samples a[400]{};
    s.render(a,400);
    double peak=0.;
    for(size_t k=0;k<std::size(a);k++)for(int j=0;j<4;j++){
        if(j%2!=wheel%2)require(a[k][j]==0.,"Opposite grip fired");
        if(k>=90)require(abs(a[k][j])<1.e-6,"Grip has a rumble tail");
        if(j>=2)peak=max(peak,abs(double(a[k][j])));
    }
    require(peak>.017,"No electrical stroke");
    return peak;
}
struct Record {
    int plate,wheel,tick;
    double joules,peak,command,load;
};
void drive(Game& g,int lane,std::ostream& report,fs::path dir){
    works::test::stage(g,lane);
    auto& a=g.car.state;auto& bank=a.bridges;
    pg::audio::Pickup sound;touch::Pickup pickup;
    sound.sample(g.car);pickup.sample(g.car);
    pickup.take();sound.take(g.car,false,.72);
    std::array<double,tilt::count> heat{};
    Track mix,isolated;
    int supports=0,stops=0,levels=0,edges=0,seats=0;
    int lower=0;
    double highest=0.,speed=0.,torque=0.;
    std::vector<Record> hits;
    for(int tick=1;tick<=32000&&g.crossing.after()<.50;tick++){
        g.tick(works::test::drive(g));
        pickup.sample(g.car);sound.sample(g.car);
        auto m=pickup.take();
        auto z=sound.take(g.car,false,.72);
        auto e=g.run.channels(tick,telemetry::DeckPitch);
        auto v=g.run.channels(tick,telemetry::FloorSpeed);
        auto u=g.run.channels(tick,telemetry::DeckTorque);
        unsigned loaded=0,actuated=0;
        for(int i=0;i<4;i++){
            const auto& w=a.wheels[i];
            telemetry::DeckPoint p(bank,w);
            double strike=m.tires[i].attack[touch::DeckStop];
            if(p.id<0){
                require(!e[i]&&!v[i]&&!u[i]&&!strike,"Off-deck telemetry or vibration");
                continue;
            }
            supports++;
            double pitch=bank.angle(p.id)/deg;
            double omega=bank.at[p.id].w*tilt::decks[p.id].direction;
            double vy=(w.contact.y-tilt::decks[p.id].pin.y)*omega;
            require(abs(e[i]-pitch)<.00001&&abs(v[i]-vy)<.00001&&abs(u[i]-p.kNm)<.0001,
                    "Deck state does not match the recorded tire contact");
            highest=max(highest,abs(pitch));speed=max(speed,abs(vy));torque=max(torque,abs(p.kNm));
            if(w.load>=160.)loaded|=1u<<p.id;
            if(!strike)continue;
            double work=bank.at[p.id].stops-heat[p.id];
            double travel=abs(bank.angle(p.id));
            // An end stop can be reached in any substep. The bridge
            // may already be rebounding at the end of the outer tick.
            if(travel<tilt::decks[p.id].limit-.001)
                std::cerr<<p.id<<" "<<tick<<" "<<work<<" "<<travel<<" "<<bank.at[p.id].w<<"\n";
            require(w.load>=160.&&work>.25&&travel>=tilt::decks[p.id].limit-.001,"Stroke without a loaded stop");
            if(tilt::decks[p.id].half.x<1.)
                require((i%2)==(tilt::decks[p.id].pin.x>tilt::track[lane]),"Crossed hands on the split rails");
            require(!(lower&(1<<(i%2))),"Duplicated stroke on one grip");
            lower|=1<<(i%2);
            hits.push_back({p.id,i,tick,work,strike,pulse(i,strike),w.load*.001});
            actuated|=1u<<p.id;
        }
        lower=0;
        for(unsigned bits=bank.touched;bits;bits&=bits-1){
            auto j=std::countr_zero(bits);
            if(bank.at[j].stops-heat[j]>.25){
                stops++;
                if(loaded&(1u<<j)){
                    levels++;
                    require(actuated&(1u<<j),"Loaded stop missing");
                }
            }
            heat[j]=bank.at[j].stops;
        }
        for(int k=Mix::Seam;k<Mix::Events;k++){
            auto pair=z.hits[k];
            if(pair[0]||pair[1]){
                if(k==Mix::Seam)edges++;else seats++;
            }
        }
        // Audio and controller polls may run more often than the solver.
        if(actuated){
            pickup.sample(g.car);sound.sample(g.car);
            auto dup=pickup.take();
            for(auto& c:dup.tires)require(!c.attack[touch::DeckStop],"Repeated frame fired a second click");
            require(sound.take(g.car,false,.72).hits==Mix::Hits{},"Repeated frame retriggered sound");
        }
        if((tick-1)%5==0)mix.emplace_back(z);else{
            for(int k=0;k<Mix::Events;k++)for(int s=0;s<2;s++)
                mix.back().hits[k][s]=max(mix.back().hits[k][s],z.hits[k][s]);
        }
    }
    for(auto& source:mix){
        Mix trace;
        trace[Mix::Master]=.72;
        trace[Mix::Rate]=1.;
        for(int k=Mix::Seam;k<Mix::Events;k++)trace.hits[k]=source.hits[k];
        isolated.push_back(trace);
    }
    auto dry=play(isolated,{});
    std::vector<int16_t> stereo;
    auto all=play(mix,{},48000,&stereo);
    report<<"| "<<start(g.loc).label<<" | "<<supports<<" | "<<highest<<" | "<<speed<<" | "<<torque
        <<" | "<<edges<<" | "<<stops<<" | "<<levels<<" | "<<hits.size()<<" | "<<seats
        <<" | "<<dry.peak<<" | "<<all.peak<<" |\n";report.flush();
    require(g.crossing.finished()&&g.run.hasDecks()&&supports>600&&highest>3.&&speed>.15&&torque>2.,"Bad reference drive");
    require(edges>0&&dry.peak>.014&&all.peak>dry.peak*.3,"Missing steel seam sound");
    require((lane==1||lane==2||lane==3)?(seats==stops&&levels==stops):(hits.empty()&&!stops),
            "Wrong number of audible deck stops");
    if(lane==1||lane==3){
        require(hits.size()==(lane==1?2:12),"Split axle count");
        auto name=std::to_string(lane+1);
        wave(dir/("lane-"+name+".wav"),stereo);
        if(lane==1)require(hits[0].wheel%2==0&&hits[1].wheel%2==1&&
            hits[1].tick-hits[0].tick>110&&hits[0].command>hits[1].command*1.14,"Two distinct strokes in order");
        Mixer muted;muted.level[Mixer::SurfaceNoise]=0;
        require(play(isolated,muted).peak==0.,"Road audio leaks through a muted bus");
        for(int rate:{16000,22050,44100,88200,96000,192000}){
            Mixer mono;mono.width=0;
            require(play(isolated,mono,rate).pan==0.,"Mono width");
        }
    }
    auto cold=std::make_unique<Recording>();
    auto path=g.data/("read-"+std::to_string(lane)+".pgr");
    require(g.run.save(path)&&cold->load(path)&&cold->hasDecks(),"Read dynamic deck data");
    for(int tick=0;tick<=g.run.size();tick++)
        for(auto id:{telemetry::FloorSpeed,telemetry::DeckTorque,telemetry::DeckPitch})
            require(cold->channels(tick,id)==g.run.channels(tick,id),"Replay lost a deck channel");
    auto table=dir/("W"+std::to_string(lane+1)+".csv");
    std::ofstream file(table);file<<"plate,tire,seconds,loss_J,attack,grip_peak,load_kN\n";
    for(auto& hit:hits)file<<hit.plate+1<<","<<telemetry::wheel[hit.wheel]<<","<<hit.tick*spec::tick
        <<","<<hit.joules<<","<<hit.peak<<","<<hit.command<<","<<hit.load<<"\n";
}

void damperTest(Game& g,std::ostream& report){
    namespace v=pg::variation;
    works::test::stage(g,1);
    require(!g.run.hasDecks(),"Graphs before contact");
    for(int i=0;i<8000&&!g.crossing.done();i++)g.tick(works::test::drive(g));
    auto source=g.car.hash();
    v::Source base;base.read(g.run,g.label());
    require(base.decks&&base.available(v::Metering)&&base.original(v::Metering)==100.,"Source metering");
    report<<"\n## Split rails at 17 km/h\n\nOnly the resistance at the pivots changes. "
             "The reference driver coasts. Each column covers the same time interval even if the car fails to cross.\n\n"
             "| Damping % | Vertical m/s | Peak tire kN | Roll ° | Damper kJ | Stop kJ | Separation m |\n"
             "|---:|---:|---:|---:|---:|---:|---:|\n";
    auto variant=std::make_unique<Recording>();
    auto direct=std::make_unique<Car>();
    auto cold=std::make_unique<Recording>();
    double first=0.,last=0.;
    for(int percent:{0,25,26,50,100,175,225,230}){
        v::StudyResult result;
        library::Progress progress;
        auto status=v::run(base,{v::Metering,double(percent)},g.run,*variant,result,progress);
        if(percent<25||percent>225||percent%5){
            require(status==v::Status::Unavailable,"Invalid experiment accepted");
            continue;
        }
        auto& m=result.b;
        require(status==v::Status::Ready&&result.original==source&&result.ticks==g.run.size()&&
                result.focus.group==telemetry::FloorSpeed,"Repeatability");
        require((percent==100)==(result.modified==result.original),"Unchanged input hash");
        g.run.seek(*direct,0);
        direct->spec.road.metering=percent==100?0:uint8_t(percent);
        for(int i=0;i<g.run.size();i++){
            auto u=g.run.applied(i);
            require(u==variant->applied(i),"Controller trace changed");
            direct->step(u);
            auto measured=telemetry::measure(direct->state);
            require(measured[telemetry::FloorSpeed]==variant->channels(i+1,telemetry::FloorSpeed),
                    "Independent vertical contact speed");
        }
        require(direct->hash()==result.modified,"Final state changed");
        if(percent==25)first=m.stops;
        if(percent==225)last=m.stops;
        if(percent!=100){
            auto path=g.data/"damping.pgr";
            require(variant->save(path)&&cold->load(path)&&cold->finalHash()==result.modified,"Hinge file round trip");
        }
        report<<"| "<<percent<<" | "<<m.floorSpeed<<" | "<<m.field.peakLoad*.001<<" | "<<m.field.peakBank/deg
              <<" | "<<m.dissipated*.001<<" | "<<m.stops*.001<<" | "<<result.separation<<" |\n";
        report.flush();
    }
    require(first>last&&g.car.hash()==source&&!g.setup.road.metering,"Damping effect or profile contamination");
    for(int invalid:{1,24,28,100,255}){
        direct->spec.road.metering=uint8_t(invalid);
        require(!Recording::acceptable(*direct),"Invalid metering in a recording");
    }
}
// Check individual samples around each possible phase of the pedal
// waveform. A late deck accent must preserve the full valve stroke and
// clear before the next permitted reduction at 53 ms.
void interference(){
    using namespace touch;
    for(int hand:{0,1})for(int at=0;at<=120;at++)for(double gain:{.25,1.,2.25}){
        touch::Synth with,without;
        Scene pedal,edge;
        pedal.pedals[hand]={hand?Cue::Reduce:Cue::Dump,gain};
        edge.tires[2+hand].hit(DeckStop,.74);
        std::array<Samples,280> x{},y{};
        without.feed(pedal);
        if(!at)edge.combine(pedal);
        else with.feed(pedal);
        if(at){without.render(y.data(),at);with.render(x.data(),at);}
        with.feed(edge);
        with.render(x.data()+at,int(x.size())-at);
        without.render(y.data()+at,int(y.size())-at);
        double seen=0.;
        for(size_t i=0;i<x.size();i++)for(int j=0;j<4;j++){
            double shift=abs(double(x[i][j])-double(y[i][j]));
            if(j==2+hand&&i>=120&&i<210)seen=max(seen,shift);
            else require(shift<1.e-6,"A rail stroke crossed a pedal command");
        }
        require(seen>.18,"Occluded stroke missing");
    }
}
void unoccupied(){
    auto car=std::make_unique<Car>();
    car->place({1004.,139.},pi*.5);
    auto& a=car->state;
    auto& bank=a.bridges;
    bank.touched=1;
    auto& deck=bank.at[0];
    audio::Pickup sound;touch::Pickup pad;
    deck.stops=52.;
    int heard=0;
    for(int tick=0;tick<150;tick++){
        a.clock=spec::tick*tick;a.tick=tick;
        if(tick==25)deck.stops+=18.;
        sound.sample(*car);pad.sample(*car);
        auto pair=sound.take(*car,false,.86).hits[Mix::SlabStop];
        auto h=pad.take();
        if(pair[0]||pair[1]){require(tick>26,"Old or instant airborne strike");heard++;}
        for(auto& c:h.tires)require(c.attack[touch::DeckStop]==0.,"Shaking the car without contact");
    }
    require(heard==1,"Stop sound from a nearby unoccupied deck");
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/steel";
        auto data=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(data);
        std::ofstream out(dir/"report.md");
        out<<"# Hearing and feeling the moving decks\n\nFive drives on the dry site. Each contact sample represents one tire for 2 ms. "
              "Pitch, floor speed and torque are the largest magnitudes under a loaded tire. "
              "Sound is measured before the OS mixer. Clicks count the two hands separately.\n\n"
              "| Lane | Samples | Pitch ° | Vertical m/s | Torque kN·m | Entries heard | Stops | Loaded stops | Grip clicks | Stops heard | Steel peak | Full mix peak |\n"
              "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"<<std::fixed<<std::setprecision(3);
        auto game=std::make_unique<Game>(data);
        for(int i=0;i<works::count;i++)drive(*game,i,out,dir);
        unoccupied();interference();
        out<<"\nEach loaded stop reached the correct hand. A nearby unloaded stop made one delayed sound with no grip stroke. "
              "Every marked click had zero opposite-side output in isolation and the electrical command ended within 22.5 ms. "
              "All 726 overlaps with brake and traction control pulses preserved the first stroke and cleared within 53 ms. The road sliders cover steel sounds and grip cues independently. Mono output stayed mono at all six additional sample rates. "
              "All twelve extra channels matched each cold replay at every step.\n";
        damperTest(*game,out);
        fs::remove_all(data);
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
