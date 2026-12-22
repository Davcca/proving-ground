#include "pace.hpp"
#include "game.hpp"
#include "timber.hpp"
#include <fstream>
#include <filesystem>
#include <stdexcept>
#include <iostream>
#include <iomanip>
using namespace pg;
using S=Weather;
using C=Compound;
namespace {
void require(bool test,const char* why){if(!test)throw std::runtime_error(why);}
struct Course {
    const char* name;
    bool trail,down;
    double start,goal,kmh;
    S sky=Weather::Clear;
    C tire=Compound::Road;
    int wear=0;
    int hot=0;
};
constexpr Course runs[]={
    {"Uphill",false,false,338.,579.,120.},
    {"Uphill hot",false,false,290.,579.,120.,S::Clear,C::Road,0,734},
    {"Descent",false,true,1205.,885.,120.},
    {"Descent hot",false,true,1205.,885.,120.,S::Clear,C::Road,0,744},
    {"Rain",false,false,338.,579.,120.,S::Rain},
    {"Storm",false,false,393.,579.,110.,S::Downpour},
    {"Worn storm",false,false,393.,579.,110.,S::Downpour,C::Road,55},
    {"Storm return",false,true,1205.,885.,100.,S::Downpour},
    {"Worn return",false,true,1205.,885.,100.,S::Downpour,C::Road,55},
    {"Snow",false,false,278.,579.,75.,S::Snow,C::Winter},
    {"Ice",false,false,310.,579.,63.,S::Frost,C::Studded},
    {"Tight hairpin",false,false,2850.,3226.,144.},
    {"Dry downhill",false,true,3670.,3401.,105.},
    {"Into wet",false,true,1235.,885.,104.,S::Rain},
    {"Jump",true,false,102.,249.,81.},
    {"Jump wet",true,false,102.,249.,81.,S::Rain,C::Trail},
    {"Jump back",true,true,327.,249.,73.},
    {"Spring",true,false,497.,626.,83.},
    {"Mud",true,false,304.,409.,67.},
    {"Spring back",true,true,765.,656.,66.},
    {"Exit",false,false,10.,148.5,110.,S::Downpour},
    {"Worn exit",false,false,10.,148.5,110.,S::Downpour,C::Road,55},
};
struct Runout {
    double first=-1.,cue=-1.,speed=0.,at=-1.,pedal=0.,damage=0.,side=0.,low=200.,air=0.,peak=0.;
    int target=0;
    bool finished=false;
    uint64_t hash=0;
};
Runout drive(const Course& r,double delay){
    auto g=std::make_unique<Game>();auto& c=g->car;auto& state=c.state;
    auto& setup=g->setup;
    setup.load.kit={r.trail?Package::Raised:Package::Road,0};
    setup.load.tires=TireSet::all(r.tire);
    setup.road.weather=r.sky;setup.load.worn=r.wear;setup.initialSOC=.65;
    if(r.sky==S::Snow||r.sky==S::Frost)setup.road.pavement=setup.road.air=-4.;
    auto start=r.trail?timber::road().at(r.start):alpine::pass().at(r.start);
    int way=r.down?-1:1;
    g->flags=Controls::Raw;
    g->restart(Mode::Free,r.trail?Location::Timber:Location::NorthPass);
    c.place(start.at.flat(),angle(start.dir*way),r.kmh/3.6);
    if(r.hot)for(auto& w:state.wheels)w.brake.pad=w.brake.rotor=r.hot;
    g->run.begin(c);
    int trigger=-1;
    bool decel=false;
    Runout q;
    for(int i=0;i<38700;++i){
        auto f=c.frame();
        auto road=r.trail?timber::road().read(f.p,f.r.a):alpine::pass().read(f.p,f.r.a);
        auto h=road.fix;
        double v=c.speed();double d=(r.goal-h.s)*way;
        if(i%8==0&&trigger<0){
            auto a=pace::read(c,road);
            if(a.slowing&&abs(a.reason.note.entry-r.goal)<1.){
                if(q.first<0)q.first=d;
                if(a.urgent()){
                    trigger=i+int(round(delay/spec::tick));q.cue=d;q.speed=3.6*v;q.target=a.reason.kmh;
                }
            }
        }
        if(d<=0.&&q.at<0.)q.at=v*3.6;
        if(d<-(r.goal==148.5?240.:r.trail?14.:30.)){q.finished=true;break;}
        q.side=max(q.side,h.gap);q.damage=max(q.damage,c.damage());
        q.low=min(q.low,v*3.6);
        if(!h.near(5.)||v<.05||!c.healthy())break;
        double offset= (r.trail?3.61:5.)+v*(r.trail?.419:.41);
        auto look=r.trail?timber::road().at(h.s+way*offset):alpine::pass().at(h.s+way*offset);
        V aim=f.local(look.at);
        Driver u;u.analog=true;
        u.steer=clamp(atan((spec::base+(r.trail?.0057:.0033)*v*v)*(2.*aim.y/max(12.,norm2(aim.flat()))))/.54,-1.,1.);
        bool active=trigger>=0&&i>=trigger;
        if(active&&i==trigger){q.pedal=d;decel=true;}
        double diff=(active?q.target:r.kmh)/3.6-v;
        if(diff>=-.33)decel=false;
        u.power=decel?0.:sat(.128+.31*diff+1.13*f.r.a.z);
        u.brake=decel?1.:sat(-.20*diff-.07-.61*f.r.a.z);
        g->tick(u);
        bool light=true;
        for(auto& wheel:state.wheels){light&=wheel.load<1.;q.peak=max(q.peak,wheel.load*.001);}
        if(light)q.air+=spec::tick;
    }
    q.hash=c.hash();return q;
}
void survey(std::ostream& out){
    using namespace pace;
    using M=pace::Mode;
    auto owner=std::make_unique<Car>();auto& car=*owner;
    int bends=0,labels=0,probes=0,next=0,priority=0;
    for(bool trail:{false,true})for(bool down:{false,true}){
        double way=down?-1.:1.;
        auto& table=catalogue(trail,down);
        double length=trail?timber::road().length():alpine::pass().length();
        std::vector<bool> visited(table.size());
        for(size_t j=0;j<table.size();++j){
            auto& m=table[j];
            if(j)require(way*(m.entry-table[j-1].entry)>0.,"Wrong note ordering");
            require(m.entry>=0.&&m.exit<=length&&way*(m.release-m.entry)>=0.,"Marker outside the drive");
            if(m.type==Type::Bend){
                bool match=false;
                for(auto& q:(trail?timber::road().turns():alpine::pass().turns()))
                    if(m.entry==(down?q.last:q.first)&&m.release==q.apex&&m.turn==way*q.turn&&
                       m.radius==q.radius&&m.exit==(down?q.first:q.last))match=true;
                require(match,"Bend differs from the survey");
                bends++;
            }
        }
        // Every second metre along the actual road in travel order.
        // Confirm that both labels survive the world-to-road projection.
        for(double distance=8.;distance<length-4.;distance+=2.){
            double s=down?length-distance:distance;
            auto p=trail?timber::road().at(s):alpine::pass().at(s);
            auto r=trail?timber::road().read(p.at,way*p.dir):alpine::pass().read(p.at,way*p.dir);
            require(r.active()&&r.down==down&&r.trail==trail&&abs(r.fix.s-s)<.06,"Wrong road projection");
            auto book=pace::read(car,r,M::Linked);
            auto one=pace::read(car,r,M::Single);
            require(!pace::read(car,r,M::Off).count&&one.count==1&&book.count&&
                    one.next[0].note.entry==book.next[0].note.entry&&!book.slowing,"Note modes");
            int shown=0;
            for(size_t j=0;j<table.size()&&shown<2;j++){
                auto& m=table[j];
                if(way*(m.release-r.fix.s)<0.)continue;
                auto& c=book.next[shown++];
                require(m.entry==c.note.entry&&abs(c.metres-max(0.,way*(m.entry-s)))<.06&&
                        c.name()[0]&&!c.kmh,"Missed cue or range");
                visited[j]=true;
            }
            require(shown==book.count,"Missing linked note");
            probes++;next+=shown>1;
            if(int(distance)%26==0){
                car.state.v=car.state.body.r.a*(trail?20.:36.);
                auto a=pace::read(car,r);
                if(a.slowing){
                    require(a.reason.kmh>0&&std::isfinite(a.brakeIn),"No braking reason");
                    priority+=a.reason.note.entry!=a.next[0].note.entry;
                }
            }
        }
        for(bool seen:visited){require(seen,"Note never visible");labels++;}
    }
    require(bends==120&&labels>150&&priority>25,"Survey coverage");
    out<<probes<<" sampled positions on both roads in both directions. "<<next<<" showed a second call. All "<<labels
       <<" markers appeared, including "<<bends<<" directional turns. At "<<priority
       <<" sampled approaches the pacing cue referred to a different feature from the first label.\n\n";
    auto sample=alpine::pass().at(300.);
    auto r=alpine::pass().read(sample.at,sample.dir);
    car.state.v=car.state.body.r.a*31.;car.spec.road.weather=S::Downpour;
    auto original=car.hash();
    auto a=pace::read(car,r);
    require(a.urgent()&&a.reason.note.type==Type::Bend&&r.fix.s>a.reason.note.release&&
            a.next[0].note.entry>r.fix.s&&car.hash()==original,"Lost grip warning past apex");
    car.state.wheels[0].tire.kPa=41.;
    auto flat=pace::read(car,r);
    require(!flat.slowing&&flat.count==2&&!flat.next[0].kmh,"Guide with collapsed tire");
    car.state.wheels[0].tire.kPa=290.;
    for(auto& w:car.state.wheels)w.detached=true;
    require(!pace::read(car,r).slowing,"Detached wheels still give braking advice");
    auto spring=timber::road().at(598.);
    auto t=timber::road().read(spring.at,spring.dir);
    car.spec.road.weather=S::Frost;
    require(std::string_view(pace::read(car,t).next[0].name())=="Frozen spring","Frozen water");
}
void trials(std::ostream& out){
    out<<"## Braking approaches\n\n"
       <<"A virtual driver steers and holds the launch speed until the first Brake now for the test feature. "
       <<"The driver checks the note every 16 ms. It holds the approach for a further 0.50 or 1.65 s, then brakes at full effort to the displayed target and holds it. "
       <<"Each pair uses a fresh car. The pedal and steering commands respond to the car. These are isolated approaches, not full runs or real-world braking guidance.\n\n"
       <<"Cue and pedal distances are measured from the rear axle to the feature entrance. Speeds are km/h. Hot discs and pads start above 730 °C. "
       <<"Storm uses Downpour. Worn tires start at 1.6 mm. Snow uses Winter, Ice uses Studded, Jump wet uses Trail. All other cases use Road. "
       <<"The two exit tests begin before the first bend in Downpour and continue 240 m past its entry, beyond the apex. Other tests continue for 14 m on gravel or 30 m on pavement.\n\n"
       <<"| Approach | Cue m | Cue speed | Pedal m | Aim | Entry | Entry late | Normal flight s | Late flight s | Max offset m | State |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    std::array<Runout,std::size(runs)> results{};
    double peak=0.;int late=0;
    for(size_t i=0;i<std::size(runs);i++){
        auto& r=runs[i];
        auto& quick=results[i];
        quick=drive(r,.5);
        auto slow=drive(r,1.65);
        out<<"| "<<r.name<<" | "<<quick.cue<<" | "<<quick.speed<<" | "<<quick.pedal<<" | "<<quick.target<<" | "<<quick.at
           <<" | "<<slow.at<<" | "<<quick.air<<" | "<<slow.air<<" | "<<quick.side<<" | "<<quick.hash<<" |"<<std::endl;
        require(quick.cue>quick.pedal&&quick.pedal>=0.&&quick.target>0&&quick.at>0.&&quick.cue==slow.cue&&
                quick.target==slow.target&&quick.speed==slow.speed,"Approach missed a cue");
        require(quick.finished&&quick.side<4.2&&quick.damage<.0001,"Lost an approach");
        peak=max(peak,abs(quick.at-quick.target));late+=slow.at-slow.target>5.;
        if(std::string_view(r.name)=="Jump")require(slow.air>.01&&!quick.air,"Jump did not react to timing");
    }
    require(peak<2.&&late>=12,"Response to delay");
    require(results[1].cue>results[0].cue+15.&&results[3].cue>results[2].cue+30.,"No compensation for brake fade");
    require(results[4].target<results[0].target&&results[6].cue>results[5].cue+10.&&
            results[8].cue>results[7].cue+30.&&results[8].target<results[7].target,"Wet traction");
    out<<"\nLargest speed error after 0.50 s delay was "<<peak<<" km/h. After 1.65 s, "<<late
       <<" of "<<results.size()<<" entered more than 5 km/h above the target. The target uses a simplified approach model. "
       <<"Entering a turn too quickly or braking on the wrong side of a crest can still put the car off the road.\n";
}
}
int main(int argc,char** argv){
    try{
        std::filesystem::path dir=argc>1?argv[1]:"runs/pace";
        std::filesystem::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3)<<"# Mountain notes\n\n";
        survey(out);trials(out);out<<"\nPASS\n";
        if(!out)throw std::runtime_error("Report write");
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
