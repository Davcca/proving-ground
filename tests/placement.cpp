#include "game.hpp"
#include "variation.hpp"
#include "contact_patch.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace v=pg::variation;
namespace patch=pg::art::patch;
namespace line=pg::approachLine;
namespace {
void require(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
using L=Location;
void launch(Game& g,L loc,int cm,int speed=-1){
    g.restart(Mode::Free,loc,speed!=0,std::max(speed,0),97,0,std::nullopt,cm);
}
void placements(Game& g,std::ofstream& out){
    patch::Preview preview;
    int checked=0,different=0,partial=0,lanes=0;
    for(int id=0;id<int(L::Count);id++){
        auto loc=L(id);
        if(!line::available(loc)){
            launch(g,loc,95);
            require(g.launchCM==0,"Shifted a start outside the allowed lanes");continue;
        }
        ++lanes;
        int n=0,split=0;
        for(int cm=-line::span(loc);cm<=line::span(loc);cm+=line::increment(loc)){
            for(int i=0;i<5;i++){
                g.setup.road.weather=Weather(i);
                g.setup.load.kit=Suspension{Package((i+cm/line::increment(loc)+30)%3),0};
                g.setup.load.worn=uint8_t(i&1?55:0);
                int speed=std::array{-1,0,9,83,200}[i];
                launch(g,loc,cm,speed);
                auto& a=g.car.state;
                double ideal=speed<0?start(loc).flying:speed/3.6;
                require(abs(norm(a.v)-ideal)<1.e-7&&g.launchCM==cm,"Unexpected entry speed or line");
                // Ride height trim translates along the sprung up vector.
                auto datum=g.car.frame().p-a.body.r.c*g.setup.load.kit.lift();
                double residual=dot(datum-start(loc).p,left(heading(start(loc).yaw)))-cm*.01;
                auto label=std::string(start(loc).label)+" "+std::to_string(cm)+" cm, weather "+std::to_string(i);
                require(abs(residual)<1.e-9,"Offset in world at "+label+" residual "+std::to_string(residual));
                require(abs(a.v.y)<1.e-10&&a.inputs.steer==0.,"Sideways kick at launch "+label);
                auto hash=g.car.hash();
                preview.read(g.setup,loc,cm,ideal);
                require(hash==g.car.hash()&&g.run.size()==0,"Preview changed the test car");
                g.tick({});
                require(g.car.healthy()&&a.shell.contact<1.&&g.car.damage()<1.e-7,"Collision at launch "+label);
                for(int wheel=0;wheel<2;wheel++){
                    auto& w=a.wheels[wheel];
                    require(!patch::pending(w)&&!w.detached&&w.load>10.,"Missing launch patch "+label);
                    for(int j=0;j<3;j++){
                        patch::Sample spot(w,wheel,j);
                        const auto& b=preview.front[wheel][j];
                        require(spot.index==(wheel==0?2-j:j)&&spot.planted,"Band direction or support");
                        require(spot.data.surface==b.surface&&abs(spot.data.waterMM()-b.waterMM())<.005,"Map does not match launch "+label);
                    }
                    if(w.tire.band[0].surface!=w.tire.band[2].surface){
                        split++;if(i==0)partial++;
                    }
                }
                g.tick({});
                v::Source source;
                source.read(g.run,g.label());
                require(source.fresh&&source.available(v::LineOffset)&&source.original(v::LineOffset)==cm,
                        std::string("Unrecognized start at ")+start(loc).label+" "+std::to_string(cm));
                g.reset();
                require(g.launchCM==cm&&g.car.hash()==hash,"Retry changed the car");
                ++n;
            }
        }
        checked+=n;different+=split;
    }
    out<<checked<<" starts across "<<lanes<<" stations, with all five weather settings, three suspension packages and both fresh and worn tread. "
       <<"The 17 regular lines were tested at 5 cm intervals up to 1 m on either side. At the docks the three lines are the centre and the two posts, each 5.11 m from the centre. Each test checks the retry hash and the six front bands against the map preview. "
       <<different<<" front tires straddled a material boundary, including "<<partial<<" in dry weather.\n\n";
    require(lanes==18&&checked==3500&&partial>=8,"Coverage of launch lines");
    g.setup=Setup{};
    g.tow();
    require(!g.launchCM,"Tow retained a launch offset");
    g.restart(Mode::Return,L::Curb,true,0,97,0,std::nullopt,75);
    require(!g.launchCM,"Scored event retained a launch offset");
}

struct Snapshot {
    int partial=0,mixed=0,jacked=0,light=0,bands=0;
    double imbalance=0.,hot=0.;
    void add(const State& a){
        for(int i=0;i<4;i++){
            const auto& w=a.wheels[i];
            if(w.load<1.||w.detached)continue;
            auto labels=patch::percentages(w);
            require(labels[0]+labels[1]+labels[2]==100,"Displayed load total");
            double power=0,share=0,capacity=0;
            int touched=0;
            auto& shoulder=w.tire.band;
            for(int j=0;j<3;j++){
                patch::Sample b(w,i,j);if(!b.planted)continue;
                auto& d=shoulder[side(i)>0?2-j:j];
                require(&d==&b.data,"Screen reversed the tread");
                touched++;bands++;
                if(b.capacity>1.e-6){
                    require(abs(b.force.x*b.capacity+d.fy)<1.e-6&&abs(b.force.y*b.capacity+d.fx)<1.e-6,"Force axis");
                    require(abs(b.used*b.capacity-std::hypot(d.fx,d.fy))<1.e-6,"Grip radius");
                }
                power+=d.slipW;share+=b.share;capacity+=b.capacity;
                hot=max(hot,d.skin);
            }
            if(touched<3){partial++;light+=touched==1;}
            mixed+=touched==3&&(shoulder[0].surface!=shoulder[1].surface||shoulder[0].surface!=shoulder[2].surface);
            imbalance=max(imbalance,abs(shoulder[0].load-shoulder[2].load)/w.load);
            require(std::abs(w.slipPower-power)<1.e-6&&abs(w.grip-capacity)<1.e-6&&abs(w.load*(share-1.))<.021,"Band totals");
        }
    }
};
void compare(Game& g,std::ofstream& out,const fs::path& dir){
    out<<"## Same inputs on another line\n\nA is the offset launch. B is centered. Positive centimeters move the car left. "
         "Each B run is also driven from its own fresh station start for a tick-by-tick comparison. "
         "Mixed counts a tire on two materials at one step. Partial counts one or two bands carrying the load. "
         "The last columns give the peak wheel force in kN, first impact time in s and stopping distance in m where applicable.\n\n"
         "| Lane | cm | Time | Mixed A | Partial A | Load A / B | Hit A / B | Stop A / B |\n"
         "|---|---:|---:|---:|---:|---:|---:|---:|\n";
    auto direct=std::make_unique<Game>();
    auto cold=std::make_unique<Recording>(),variant=std::make_unique<Recording>();
    auto car=std::make_unique<Car>();
    int total=0,bands=0;
    struct Example {L loc;int cm,steps,speed;Weather weather=Weather::Clear;};
    constexpr Example drives[]={
        {L::Split,-80,3700,100},{L::Split,80,3700,100},{L::SplitGrade,75,3300,0},
        {L::Straight,85,3650,100,Weather::Downpour},{L::Ruts,-45,5100,22},
        {L::Garden,40,4550,14},{L::Articulation,-40,6400,15},{L::Pothole,40,4700,48},
        {L::Pole,-45,5500,44},{L::Pole,85,5500,44}
    };
    fs::create_directories(dir);
    int ordinal=0;
    for(auto scene:drives){
        auto loc=scene.loc;
        g.flags=Controls::Raw;
        g.setup=Setup{};
        g.setup.road.weather=scene.weather;
        launch(g,loc,scene.cm,scene.speed);
        Snapshot s;
        for(int i=0;i<scene.steps;i++){
            Driver u{};u.analog=true;
            if(loc==L::Split||loc==L::Straight)u.brake=i>=150;
            if(loc==L::SplitGrade)u.power=1.;
            g.tick(u);
            s.add(g.car.state);
        }
        total+=g.run.size();bands+=s.bands;
        auto file=dir/(std::to_string(++ordinal)+".pgr");
        require(g.car.healthy()&&g.run.save(file)&&cold->load(file),"Disk replay");
        auto hash=g.car.hash();
        cold->seek(*car,g.run.size());
        require(car->state==g.car.state&&hash==car->hash(),"Cold replay changed patches");
        v::Source source;source.read(*cold,g.label());
        require(source.fresh&&source.available(v::LineOffset)&&source.original(v::LineOffset)==scene.cm&&
                source.suggested(v::LineOffset)==0.,"Offset recovery");
        v::StudyResult result;
        for(double cm:{-105.,102.,7.5,0.}){
            library::Progress progress;
            auto status=v::run(source,{v::LineOffset,cm},*cold,*variant,result,progress);
            if(cm!=0.)require(status==v::Status::Unavailable,"Invalid experiment accepted");
            else require(status==v::Status::Ready,"Shift failed");
        }
        require(result.original==hash&&result.modified!=hash,"No change on new line");
        direct->setup=g.setup;launch(*direct,loc,0,scene.speed);
        require(variant->initial()==direct->car.state,"Variant not centered");
        for(int i=0;i<scene.steps;i++){
            auto u=g.run.applied(i);require(u==variant->applied(i),"Shaped input changed");
            direct->car.step(u);
            require(variant->channels(i+1,telemetry::Load)==telemetry::measure(direct->car.state).group[telemetry::Load],"Tire reactions");
        }
        variant->seek(*car,scene.steps);
        require(result.modified==direct->car.hash()&&car->state==direct->car.state,"Direct run differs");
        auto& a=result.a;auto& b=result.b;
        if(loc==L::Pole)require(a.firstHit>=0.&&b.firstHit>=0.&&result.focus.group==telemetry::Strike,"Pole focus");
        if(loc==L::Split||loc==L::SplitGrade)require(s.mixed>0,"Never crossed the boundary");
        auto pair=[&](double first,double second){
            if(first<0.&&second<0.){out<<"—";return;}
            if(first>=0.)out<<first;else out<<"—";
            out<<" / ";
            if(second>=0.)out<<second;else out<<"—";
        };
        out<<"| "<<start(loc).label<<" | "<<scene.cm<<" | "<<scene.steps*spec::tick<<" | "<<s.mixed<<" | "<<s.partial<<" | ";
        pair(a.field.peakLoad*.001,b.field.peakLoad*.001);out<<" | ";pair(a.firstHit,b.firstHit);out<<" | ";pair(a.stop,b.stop);out<<" |\n";
        out.flush();
    }
    out<<"\n"<<total<<" re-integrated steps with unchanged controls. "<<bands<<" loaded bands checked for orientation, "
         "load, force direction, available grip and slip power. Both whole cars match a separate integration on the final tick of each drive.\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/placements";fs::create_directories(dir);
        auto g=std::make_unique<Game>();
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Starting lines and individual tire bands\n\n";
        placements(*g,out);out.flush();
        compare(*g,out,dir/"saved");
        require(bool(out),"No report");
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
