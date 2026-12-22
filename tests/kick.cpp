#include "lane_driver.hpp"
#include "variation.hpp"
#include "haptics.hpp"
#include "lane_objects.hpp"
#include "crash.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace b=pg::builder;
namespace v=pg::variation;
namespace k=pg::kick;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void switchChecks(std::ostream& out){
    Road road;
    auto& t=road.track;
    t=b::preset(19).track;
    auto& m=t.bays[0];
    m.left=uint8_t(Surface::Ice);
    V p{b::begin+14.5,b::center+.31};
    require(k::slot(t,p)==0&&k::slot(t,p+X*1.3)<0&&k::slot(t,p-Y*4.06)<0,"Switch outside tray");
    k::Bank bank;
    for(int i:{0,1})bank.contact(0,i,3500.,14.,.3);
    bank.contact(0,2,99.,14.,.3);
    bank.contact(0,3,2000.,.11,.3);
    require(!bank.used,"False kick");
    bank.contact(0,2,2800.,14.,.31);
    bank.contact(0,3,2800.,14.,.31);
    require(bank.active==1&&bank.used==1&&bank.slides[0].tires==12&&bank.slides[0].when==.31,"Missing kick");
    require(bank.pavement(road,p,.32)==Surface::Ice&&bank.pavement(road,p,.52)==Surface::Dry&&
        bank.pavement(road,p+X*1.4,.52)==Surface::Ice&&bank.pavement(road,p+X*1.5,.52)==Surface::Snow,"Moving split or fixed seam");
    require(bank.valid(road,.47)&&!bank.valid(road,3.),"Expired kick accepted");
    m.shape=b::Shape::Roll;
    require(!bank.valid(road,.47),"Kick on crest accepted");
    m.shape=b::Shape::Kick;
    double peak=0.,drift=0.;
    for(int n=-10;n<=10;n++)if(n){
        m.level=int8_t(n);
        double x=0.;k::Bank q=bank;
        for(int i=1;i<=3600;i++){
            double time=.31+i*.0005;
            q.advance(time);
            auto now=q.read(t,0,time);
            double distance=.001*k::travelMM(m);
            if(i==410)require(abs(now.offset-distance)<1.e-12&&abs(now.speed)<1.e-10,"Incorrect travel");
            require(q.valid(road,time)&&now.offset/distance>=-1.e-8&&now.offset/distance<=1.00000001,"Invalid stroke");
            x+=q.velocity(road,p,time-.00025)*.0005;
            peak=max(peak,abs(now.speed));drift=max(drift,abs(x-now.offset));
        }
        require(q.active==0&&q.used==1&&q.read(t,0,3.).offset==0.,"Plate stayed away");
        q.contact(0,3,2500.,-9.,3.);
        require(q.slides[0].strokes==2&&q.slides[0].rear==0.&&q.valid(road,3.),"Second crossing");
    }
    require(drift<.000004,"Trajectory integral");
    for(int tick=0;tick<=999;tick++){
        double time=.32+.002*tick;
        bank.advance(time);bank.contact(0,3,500.,0.,time);
    }
    require(bank.slides[0].strokes==1&&bank.slides[0].returning==0.,"Returning through stopped wheel");
    out<<"Twenty signed settings at 0.5 ms intervals. Peak carriage speed "<<peak<<" m/s. Maximum position error from integrated speed "
       <<drift*1.e6<<" µm. Front axle, light rear contact and a parked tire rejected. A rear tire on the plate delayed the return.\n\n";
}
void loose(std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto& a=c.state;
    auto& road=c.spec.road;
    auto& t=road.track;
    t=b::preset(19).track;
    t.setProps(0,b::Props::Ball);
    c.place(b::startPoint,0.,0.);
    auto& list=b::placed(t);
    int id=b::LaneObjects::id(0);
    const auto& ball=list.at(id);
    auto& group=a.markers;
    auto& parked=group.bodies[id];
    parked.offset=MarkerMotion::Vec::pack(V{b::begin+14.5,b::center,0.}-ball.foot);
    parked.along={1,0,0};parked.across={0,1,0};parked.rest=.48;
    group.count=1;group.moved[id>>6]=1ull<<(id&63);
    a.clock=1.;
    a.shuttles.contact(0,2,900.,5.,a.clock);
    releaseWheel(c,3);
    auto& wheel=a.wheels[3];
    wheel.freePos={b::begin+14.32,b::center+2.,wheel.rad-.002};
    BodyLoad load{};
    auto& cap=a.shell.impactFrame.housings[0];
    cap.released=true;cap.rest=.4;
    cap.frame.p={b::begin+14.6,b::center-2.,.058};
    for(int i=0;i<195;i++){
        a.clock+=.0005;
        group.step(c,.0005);
        freeWheel(c,3,load,.0005);
        looseHousings(c,.0005);
    }
    out<<"At 97.5 ms the loose ball moved at "<<parked.velocity.y<<" m/s across the course, detached wheel at "
       <<wheel.freeVel.y<<" m/s. Mirror housing advanced "<<(cap.frame.p.y-b::center+2.)*1000.<<" mm.\n\n";
    require(group.live(id)&&group.strikes==0&&parked.velocity.y>.08&&wheel.freeVel.y>.08&&
        cap.frame.p.y>b::center-1.998,"Loose part did not wake on moving floor");
}
void clearance(std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto& a=c.state;auto& road=c.spec.road;
    road.track=b::preset(19).track;
    Controls coast;coast.flags=Controls::Coast|Controls::Raw;
    auto run=[&](double x,double y,double z,double speed,int ticks){
        c.place({b::begin+x,b::center+y},0.,speed);
        a.body.p.z+=z;
        for(int i=0;i<ticks;i++)c.step(coast);
        require(!a.shuttles.used&&c.healthy(),"No rear contact but plate triggered");
    };
    run(10.95,0.,0.,14.,48);
    run(12.9,0.,1.4,22.,114);
    run(9.,5.4,0.,15.,300);
    run(14.,0.,0.,0.,400);
    out<<"Four full-car bypasses. Front axle alone, airborne rear tires, parallel drive outside the sheet and stopped on the plate. No strikes.\n\n";
}

void archive(Game& g,int tick,const fs::path& dir,std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto tail=std::make_unique<Recording>(),cold=std::make_unique<Recording>();
    auto original=g.car.hash();
    require(tick>0&&g.run.verify()==-1&&g.run.save(dir/"save.pgr"),"Full kick drive");
    g.run.seek(c,tick);auto& bank=c.state.shuttles;
    require(bank.active&&Recording::acceptable(c)&&bank.slides[0].rear>0.&&bank.slides[0].work>0.,"Missing stroke in seek");
    auto saved=bank;
    auto bad=[&](const char* reason){require(!Recording::acceptable(c),reason);bank=saved;};
    bank.slides[0].work=NAN;bad("NaN actuator work");
    bank.slides[0].strokes=0;bad("No trip count");
    bank.slides[0].last+=.05;bad("Future stroke");
    bank.slides[0].tires=3;bad("No rear contact");
    bank.active|=2;bad("Invalid active mask");
    bank.used|=8;bad("No plate in this section");
    auto before=c.hash();
    tail->begin(c);
    for(int t=tick;t<g.run.size();++t)tail->record(c,g.run.applied(t));
    require(c.hash()==original&&tail->save(dir/"mid-stroke.pgr")&&cold->load(dir/"mid-stroke.pgr")&&
            cold->verify()==-1&&cold->finalHash()==original,"Restoring active cylinder changed drive");
    cold->seek(c,0);
    require(c.hash()==before&&bank==saved,"Wrong initial cylinder");
    int checks=0;
    for(int offset=0;offset<=615;offset+=15){
        cold->seek(c,offset);auto hash=c.hash();
        g.run.seek(c,tick+offset);require(hash==c.hash(),"Replay drift during stroke or return");
        ++checks;
    }
    out<<"\nThe archive restarted at tick "<<tick<<". "<<checks<<" seeks across the outward stroke, hold and return gave the same car and floor hash. Six malformed states were rejected.\n\n";
    v::Source src;src.read(g.run,g.label());
    require(src.suggested(v::LaneShape)==v::lockPlates&&src.different(v::LaneShape,v::lockPlates),"No plate comparison");
    auto file=std::make_unique<Recording>();
    out<<"| Same inputs | Rear N·s | Plate work J | Gates | End offset m |\n|---|---:|---:|---:|---:|\n";
    for(int value:{0,v::lockPlates,v::reverseKicks,v::halfTravel}){
        v::StudyResult result;library::Progress progress;
        require(v::run(src,{v::LaneShape,double(value)},g.run,*file,result,progress)==v::Status::Ready,"What if replay");
        require(g.car.hash()==original&&result.original==original&&result.ticks==g.run.size()&&
                ((result.modified==result.original)==(value==0)),"Comparison changed driver or source");
        file->seek(c,file->size());auto q=bank.slides[0];
        require(c.hash()==result.modified&&file->verify()==-1,"Changed kick replay");
        if(value!=0){
            int dt=result.focus.tick-tick;
            require(result.focus.group==telemetry::Scrub&&result.focus.difference>.01&&dt>=-56&&dt<70&&
                    abs(result.b.kickImpulse-q.rear)<1.e-5&&result.a.slideSaves==1&&result.a.saveTime>0.&&result.b.slideSaves==0,
                    "Kick measurements or watch position");
        }
        auto location=dir/("test-"+std::to_string(value)+".pgr");
        require(file->save(location)&&cold->load(location)&&cold->finalHash()==result.modified,"Variant lost on disk");
        require(value==0?q.rear>1200.:value==v::lockPlates?!bank.used:
                value==v::reverseKicks?q.rear< -1200.:q.rear>0.&&q.rear<1300.,"Variant did not act on the moving sheet");
        out<<"| "<<v::laneChoices[value]<<" | "<<q.rear<<" | "<<q.work<<" | "<<result.b.tally.gates()<<" | "<<result.b.sideOffset<<" |\n";
    }
}
void trials(std::ostream& out,const fs::path& dir){
    using namespace touch;
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Catching the slide\n\nThe test driver waits at least 300 ms to correct after each kick. A save needs all four tires loaded, forward speed above 1.2 m/s, centre error at most 1 m, lateral velocity below 0.5 m/s, heading within 3° and yaw rate within 6°/s, together for 300 ms after the stroke. Peak values run until recovery or lane exit. The slip column records rear tire scrub at the controller mixer input.\n\n"
        "| Test | Driver | Saves | Gates | First kick km/h | Rear N·s | Work J | Yaw ° | Offset m | Recovery s | Slip |\n"
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int id:{17,18,19})for(int style:{0,1,2}){
        auto p=b::preset(id);auto& track=p.track;
        require(b::Plan::parse(p.code())==p&&b::flipped(b::flipped(track))==track,"Code or mirror changed plate");
        b::demo::stage(g,p);
        auto& car=g.car;auto& a=car.state;
        auto& r=g.passage.recovery;
        auto& bank=a.shuttles;
        touch::Pickup sensor;sensor.sample(car);
        double scrub=0.;int middle=0;
        for(int i=0;i<16500&&!g.passage.done()&&!g.passage.stopped();i++){
            auto u=b::demo::controls(g,id);
            if(!style)u.steer=0.;
            if(style==1)u.power=u.brake=0.;
            g.tick(u);
            sensor.sample(car);auto taps=sensor.take();
            if(bank.used==1&&a.clock-r.at[0].when<.25){
                scrub=max({scrub,taps.tires[2].level[Scrub],taps.tires[3].level[Scrub]});
                if(!middle&&a.clock-r.at[0].when>.108)middle=g.run.size();
            }
            require(car.healthy()&&bank.valid(car.spec.road,a.clock),"Kick state became invalid");
        }
        auto& first=r.at[0];auto& q=bank.slides[0];auto& t=g.passage.tally;
        out<<"| "<<b::recipes[id].name<<" | "<<(style==0?"No steer":style==1?"Coast":"Hold speed")<<" | "<<r.catches<<"/"<<r.attempts<<" | "
           <<t.gates()<<"/"<<b::Goals(track).gates<<" | "<<first.speed<<" | "<<q.rear<<" | "<<q.work<<" | "<<first.yaw<<" | "
           <<first.offset<<" | "<<first.saved<<" | "<<scrub<<" |"<<std::endl;
        require(q.tires==12&&q.front==0.&&abs(q.rear)>800.&&q.work>2000.&&scrub>.15,"No loaded rear slip or force");
        double external=0.;for(auto& channel:bank.slides)external+=channel.work;
        require(abs(external-a.roadWork)<1.e-6,"Work ledger");
        if(!style)require(g.passage.state==b::Pass::OffLine&&!r.catches,"Uncorrected car cleared");
        else require(g.passage.state==b::Pass::Completed&&r.catches==r.attempts&&r.catches==(id==17?2:1)&&
                     t.gates()==b::Goals(track).gates&&!a.markers.count,"Driver cannot make clean saves");
        if(id==19&&style==2)archive(g,middle,dir,out);
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/kick";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(4)<<"# Skid recovery\n\n";
        switchChecks(out);clearance(out);loose(out);
        trials(out,dir);
        require(out.good(),"Kick report");
        std::cout<<"Skid plate, loose bodies, recoveries and replay passed.\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
