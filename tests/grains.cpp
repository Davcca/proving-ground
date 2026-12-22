#include "stream_audio.hpp"
#include "soil_driver.hpp"
#include "soil_feel.hpp"
#include "haptics.hpp"
#include <iostream>
using namespace pg;
using namespace pg::audio::check;
namespace {
namespace t=touch;
namespace b=builder;
using M=audio::Mix;
struct Meter {
    double left=0,right=0,peak=0,lowest=1.;
    int samples=0,quiet=0;
    void read(const t::Samples* list,int length){
        for(int i=0;i<length;i++){
            const double a=list[i][2],b=list[i][3];
            require(std::isfinite(a)&&std::isfinite(b)&&max(abs(a),abs(b))<.963,"Invalid command");
            peak=max({peak,abs(a),abs(b)});
            lowest=min(lowest,max(abs(a),abs(b)));
            left+=a*a;right+=b*b;
            if(max(abs(a),abs(b))<.008)quiet++;
            samples++;
        }
    }
    double rms(int hand=-1)const{
        return std::sqrt((hand<0?(left+right)*.5:hand?right:left)/max(1,samples));
    }
};
struct Pass {
    Meter press,texture,all;
    double audio=0,front=0,rear=0,energy=0,material=0;
    int samples=0,steps=0;
};
Pass travel(Game& g,fs::path dir,std::string name,int pass,int zeroSide=-1){
    t::Pickup h;
    t::Synth pulse,road,mix;
    audio::Pickup s;
    Track clip,only;
    auto& car=g.car;
    Pass out;
    t::Settings surface;
    surface.percent.fill(0);surface.percent[t::Master]=surface.percent[t::RoadFeel]=85;
    h.sample(car);s.sample(car);h.take();s.take(car,false,.75);
    for(int k=1;k<13500;k++){
        g.tick(soil::demo::controls(g,24.));
        h.sample(car);s.sample(car);
        auto p=car.frame().p;
        bool inside=p.x>b::begin+2.&&p.x<b::begin+43.;
        if(inside){
            for(int i=0;i<4;i++){
                SoilFeel model(car.state,i);
                double force=model.power;
                if(i<2)out.front+=force;else out.rear+=force;
                if(zeroSide==i%2)require(force==0.,"Wrong tire");
                out.energy+=spec::tick*force;
            }
            out.steps++;
        }
        if(k%5)continue;
        auto event=h.take();auto a=s.take(car,false,.75);
        auto base=event;
        base.scale(surface);
        auto full=event;full.scale({});
        t::Scene grain{};
        for(int i=0;i<4;i++){
            auto& wheel=car.state.wheels[i];
            auto& l=event.tires[i].level;
            for(int j=t::PackSnow;j<=t::PackStone;j++){
                if(l[j]>0.){
                    require(!wheel.detached&&wheel.load>=60.&&car.state.soil.tires[i].loss>0.,"No contact");
                    require(j==(wheel.material==Surface::Snow?t::PackSnow:wheel.material==Surface::Mud?t::PackMud:t::PackStone),"Wrong sound material");
                    require(SoilFeel(car.state,i).power>0.,"No vertical work");
                }
                grain.tires[i].level[j]=l[j];
            }
            grain.tires[i].level[t::Speed]=l[t::Speed];
            grain.tires[i].level[t::SlipSpeed]=l[t::SlipSpeed];
        }
        grain.scale({});
        t::Samples signal[40]{},roadOnly[40]{},both[40]{};
        pulse.feed(grain);pulse.render(signal,40);
        road.feed(base);road.render(roadOnly,40);
        mix.feed(full);mix.render(both,40);
        if(inside){
            out.press.read(signal,40);
            out.texture.read(roadOnly,40);
            out.all.read(both,40);
            clip.push_back(a);
            auto copy=a;
            // Isolate both rolling and compaction for all three beds.
            for(int i=0;i<M::Count;i++)if(i!=M::Master&&i!=M::Rate&&i!=M::TravelL&&i!=M::TravelR&&
                !(i>=M::PowderL&&i<=M::MudR)&&!(i>=M::PackSnowL&&i<=M::PackStoneR))copy[i]=0;
            copy.hits={};only.push_back(copy);
            for(int i=M::PowderL;i<=M::PackStoneR;i++)out.material+=copy[i];
            out.samples++;
        }
        if(p.x>b::begin+49.)break;
    }
    require(out.steps>800&&g.car.healthy(),"Drive did not cross the test trays");
    out.front/=(2*out.steps);out.rear/=(2*out.steps);out.material/=out.samples;
    auto hash=g.car.hash();
    std::vector<int16_t> track;
    play(clip,{},48000,&track);
    wave(dir/(name+"-"+std::to_string(pass)+".wav"),track);
    out.audio=play(only,{}).rms();
    require(g.car.hash()==hash,"Playback affected contact");
    return out;
}
void finite(){
    for(int k=t::PackSnow;k<=t::PackStone;k++)for(int wheel=0;wheel<4;wheel++){
        t::Scene event;
        auto& m=event.tires[wheel].level;
        m[k]=.8;m[t::Speed]=6.;
        t::Settings disabled;disabled.percent[t::RoadFeel]=0;
        auto muted=event;muted.scale(disabled);
        require(!muted.peak(),"Road slider");
        t::Synth s;s.feed(event);
        t::Samples samples[400]{};
        s.render(samples,20);
        s.feed({});
        s.render(samples+20,380);
        double total=0.,peak=0.;
        for(int j=0;j<400;j++){
            auto& v=samples[j];
            require(!v[2+(1-wheel%2)]&&!v[1-wheel%2],"Crosstalk");
            double x=v[2+wheel%2];
            peak=max(peak,abs(x));total+=x;
            if(j>=96)require(abs(x)<1.e-7,"Tail");
        }
        require(peak>.02&&abs(total)<1.e-5,"Unbalanced pulse");
        // Finish a stroke without taking the wheel off the bed. One
        // missing 4 ms reading cannot restart it. A 40 ms gap can.
        s.feed(event);s.render(samples,100);
        s.feed({});s.render(samples+100,16);
        s.feed(event);s.render(samples+116,24);
        s.feed({});s.render(samples+140,160);
        s.feed(event);s.render(samples+300,40);
        double next=0.;
        for(int i=100;i<340;i++){
            double x=abs(samples[i][2+wheel%2]);
            if(i<300)require(x<1.e-7,"Chattering contact");
            else next=max(next,x);
        }
        require(next>.02,"Late leading stroke");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/grains";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# What the ground sends to the driver\n\n"
             "Three 144 mm beds and a 24 km/h speed target. Pressure work is an estimate based on loaded contact depth gained in one 2 ms solve. "
             "Grip values are 4 kHz command RMS at default settings. Sound is a 48 kHz stereo mix of the loose material channels. "
             "No physical controller is used here.\n\n"
             "| Surface | Pass | Front W | Rear W | Left | Right | Road RMS | All RMS | Quiet % | Audio RMS |\n"
             "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        auto game=std::make_unique<Game>();auto& g=*game;
        auto line=[&](std::string title,int pass,const Pass& m){
            out<<std::fixed<<std::setprecision(1)<<"| "<<title<<" | "<<pass<<" | "<<m.front<<" | "<<m.rear
               <<std::setprecision(6)<<" | "<<m.press.rms(0)<<" | "<<m.press.rms(1)<<" | "<<m.texture.rms()
               <<" | "<<m.all.rms()<<" | "<<100.*m.press.quiet/m.press.samples<<" | "<<m.audio<<" |\n";
            out.flush();
        };
        finite();
        for(auto kind:{Surface::Snow,Surface::Mud,Surface::Gravel}){
            std::string name=kind==Surface::Snow?"Snow":kind==Surface::Mud?"Mud":"Gravel";
            auto plan=soil::demo::sample(kind,kind);
            b::demo::stage(g,plan);
            auto m=travel(g,dir,name,1);
            line(name,1,m);
            require(g.repeatBed(),"Tracks unavailable");
            auto r=travel(g,dir,name,2);
            line(name,2,r);
            require(m.front>m.rear&&r.front<m.front*.4&&m.press.rms()>r.press.rms()*1.45&&
                    m.texture.rms()>r.texture.rms()&&m.material>r.material,"No contrast");
            require(m.press.rms()>.012&&m.press.quiet>m.press.samples*.15,"Response too faint or continuous");
            require(m.audio>r.audio,"Quiet tracks");
            for(int side:{0,1}){
                b::demo::stage(g,soil::demo::sample(side?kind:Surface::Dry,side?Surface::Dry:kind));
                auto which=name+(side?" left":" right");
                auto d=travel(g,dir,which,1,side);
                line(which,1,d);
                require(!d.press.rms(side)&&d.press.rms(1-side)>.012,"Direction");
            }
        }
        b::demo::stage(g,soil::demo::sample(Surface::Dry,Surface::Dry));
        auto empty=travel(g,dir,"Hard",1);
        line("Hard",1,empty);
        require(!empty.press.peak&&!empty.material,"Solid road");
        out<<"\nThe left and right columns isolate compaction strokes. Quiet samples keep both grip commands below 0.008 in magnitude. "
             "Each of the twelve individual wheel and material tests ended its stroke within 24 ms with no residual command or signal in the opposite hand. "
             "These are electrical waveforms. The mechanical response can last longer.\n";
        std::cout<<"Ground feedback checks passed\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
