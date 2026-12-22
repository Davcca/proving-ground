#include "lane_driver.hpp"
#include "haptics.hpp"
#include "game.hpp"
#include "lanefloor.hpp"
#include "variation.hpp"
#include "setupfile.hpp"
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace b=pg::builder;
namespace v=pg::variation;
namespace {
void require(bool ok,std::string what){
    if(!ok)throw std::runtime_error(std::move(what));
}
void codes(const fs::path& dir,std::ostream& out){
    require(b::Plan::parse("PG1-7N2G-0000-2200-0000-0000-2200-0000-0000-0000-0BX1")==b::preset(3),"Published twin-jump code");
    constexpr int n=12000;
    int edits=0;
    for(int j=0;j<n;++j){
        auto p=b::preset(j%b::choices);
        p.kmh=j%201;p.cm=5*((j*7)%41-20);
        p.kit=b::Kit((j/5)%int(b::Kit::Count));
        p.sky=Weather(j%int(Weather::Count));
        for(int i=0;i<b::count;++i){
            auto& m=p.track.bays[i];
            m.shape=b::Shape((i*5+j)%b::shapes);
            m.level=m.shape==b::Shape::Flat?0:((j/13+i*3)%10+1);
            if(m.directional()&&((i+j/37)&1))m.level=-m.level;
            m.left=(i+j)%int(Surface::Count);m.right=(3*i+j/13)%int(Surface::Count);
            m.cover=m.acceptsCover()&&j%3==0?(1+((j/3+i)%6))|((j/5)&8):0;
        }
        if(j%7==3)for(int i=0;i<b::count;++i)p.track.bays[i].flow((2*i+j)%15-7);
        auto s=p.code();auto q=b::Plan::parse(s);
        require(q&&*q==p&&q->code()==s&&s.size()==(p.track.windy()?73:p.track.layered()?63:53),"Lane code round trip");
        std::string light="\t";
        for(auto c:s)if(c!='-')light+=(c>='A'&&c<='Z'?c+32:c);
        require(b::Plan::parse(light+"\n")==q,"Lane code normalization");
        for(size_t i=0;i<s.size()&&j<55;++i)if(s[i]!='-'){
            auto copy=s;copy[i]=s[i]=='0'?'1':'0';
            require(!b::Plan::parse(copy),"Accepted a damaged lane code");
            ++edits;
        }
    }
    for(std::string bad:{"","PG1","PG0-C","PG1/invalid","../lanes-v1.txt","PG1-0000-1212"})
        require(!b::Plan::parse(bad),"Invalid code");
    require(!b::Plan::parse(std::string(13000,'0')),"Input length");
    for(int i=0;i<12;i++){
        auto p=b::preset(3);
        auto& m=p.track.bays[1];
        switch(i){
        case 0:p.kmh=-1;break;
        case 1:p.kmh=201;break;
        case 2:p.cm=11;break;
        case 3:p.sky=Weather::Count;break;
        case 4:p.kit=b::Kit::Count;break;
        case 5:m.left=15;break;
        case 6:m.right=int(Surface::Count);break;
        case 7:m.level=-3;break;
        case 8:m.level=11;break;
        case 9:m.shape=b::Shape(255);break;
        case 10:p.track.objects=1;break;
        case 11:m.jet=15;break;
        }
        require(!p.valid()&&p.code().empty(),"Invalid design accepted");
    }
    b::Recent recent;
    for(int i=0;i<b::choices;i++)require(recent.insert(b::preset(i))&&recent.save(dir),"Save recent");
    require(!recent.insert(b::preset(b::choices-1)),"Duplicate MRU");
    b::Recent loaded;loaded.open(dir);
    require(!loaded.loadedBackup&&loaded.n==6&&loaded.plans==recent.plans,"Newest six on disk");
    require(loaded.insert(recent.plans[4])&&loaded.n==6&&loaded.plans[0]==recent.plans[4],"Move to first");
    auto file=dir/"lanes-v1.txt";
    std::ofstream(file)<<"PG-LANES-1\n"<<recent.plans[1].code()<<"\nPG1-broken\n";
    loaded.open(dir);
    require(loaded.loadedBackup&&loaded.plans[0]==recent.plans[1],"Fall back after damaged last line");
    require(loaded.save(dir),"Recover from backup");
    loaded.open(dir);require(!loaded.loadedBackup&&loaded.n==6,"Recovery after save");
    auto link=dir/"links";fs::create_directories(link);
    fs::create_symlink(fs::absolute(file),link/"lanes-v1.txt");
    require(!loaded.save(link),"Wrote through a symbolic link");
    loaded.open(link);require(!loaded.n,"Read a symbolic link as lane data");
    out<<n<<" round trips, "<<edits<<" rejected changes, six recent courses, duplicate handling, "
         "damaged-file recovery and symbolic link checks passed.\n\n";
}
void shape(std::ostream& out){
    size_t probes=0;
    for(int i=0;i<b::shapes;i++){
        for(int level=1;level<=10;++level){
            b::Bay m{b::Shape(i),int8_t(i?level:0),uint8_t(Surface::Water),uint8_t(Surface::Ice)};
            require(m.valid(),"Invalid profile");
            auto flipped=m;
            if(m.directional())flipped.level=-flipped.level;
            double top=0.;
            for(int j=0;j<=256;j++)for(int k=0;k<=128;k++){
                double x=j/16.,y=k/16.-4.,z=m.rise(x,y);
                require(z>=-1.e-10&&z<=m.peak()+1.e-10&&std::isfinite(z),"Height exceeded profile");
                if(!j||!k||j==256||k==128)require(!z,"Open border");
                if(m.directional())require(z==flipped.rise(x,-y),"Mirror mismatch");
                top=max(top,z);++probes;
            }
            require(top>=.83*m.peak(),"Shape did not attain expected height");
        }
    }
    auto low=b::preset(2),high=b::preset(2);
    high.track.bays.front().level=9;
    auto old=b::floorMesh(low.track);
    require(old&&old!=b::floorMesh(high.track),"Height must change the contact mesh");
    low.track.bays[2].left=2;
    require(old==b::floorMesh(low.track)&&!b::floorMesh(b::preset(8).track),"A material edit must reuse the floor");
    for(int i=0;i<b::choices;i++){
        auto q=b::preset(i);
        Road road;road.track=q.track;
        require(b::flipped(b::flipped(q.track))==q.track,"Double mirror");
        for(int k=0;k<b::count;k++){
            const auto& m=q.track.bays[k];
            for(int j=0;j<40;j++)for(double y:{-4.,-1.,-.021,.0,.79,1.3,4.}){
                V p{b::begin+b::length*k+j*.4,b::center+y,0.};
                require(abs(elevation(road,p)-m.rise(j*.4,y))<1.e-10,"Ground sample mismatch");
                require(baseSurfaceAt(road,p)==m.material(y),"Material mismatch");
                require(abs(norm(roadNormal(road,p))-1.)<1.e-6,"Road normal");
            }
        }
        for(double x=b::begin-2.;x<=b::end+2.;x+=.125)for(double y:{-4.01,4.01}){
            V p{x,b::center+y};
            require(elevation(road,p)==elevation({},p)&&baseSurfaceAt(road,p)==baseSurfaceAt({},p),"Outside lane changed");
        }
    }
    out<<probes<<" height probes covered all shapes and levels. The test also checks edges, left and right materials, "
        "orientation, unchanged pavement outside the course and geometry cache invalidation.\n\n";
}
void launch(Game& g,b::Plan m){b::demo::stage(g,m);}
void retry(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    g.setup.road.weather=Weather::Rain;g.setup.load.kit={Package::Circuit,-5};
    auto personal=g.setup;
    int starts=0;
    for(int i=0;i<b::choices;i++)for(int j=0;j<5;j++)for(int line:{-100,0,85}){
        auto p=b::preset(i);p.sky=Weather(j);p.kit=b::Kit((i+j)%5);p.cm=line;
        if(!line&&j==0)p.kmh=0;
        launch(g,p);
        auto hash=g.car.hash();
        require(g.car.spec.road.track==p.track&&g.car.spec.road.weather==p.sky&&
                g.car.spec.load.kit==p.suspension().value_or(personal.load.kit)&&g.setup==personal,"Local setup");
        for(int k=0;k<4;k++)g.tick({.analog=true});
        v::Source s;s.read(g.run,g.label());
        require(s.fresh&&s.available(v::LaneShape)&&s.available(v::LineOffset)&&s.offsetCM==p.cm,"Fresh run detection");
        require(s.different(v::LaneShape,s.suggested(v::LaneShape)),"Suggested a no-op");
        g.reset();
        require(g.car.hash()==hash&&g.setup==personal&&!g.passage.total.ticks,"Exact retry");
        if(!p.kmh){
            g.repair();g.reset();
            require(g.car.hash()==hash,"Repair lost course settings");
        }
        ++starts;
    }
    g.tow();
    require(!g.car.spec.road.track.enabled&&!g.launchCM&&g.loc==Location::Pits,"Tow exits editor");
    g.startTrial(0);require(!g.car.spec.road.track.enabled&&g.setup==personal,"Trial inherited the modified lane");
    out<<starts<<" exact retries spanning all weather settings, suspension choices, standing starts and lateral offsets.\n\n";
}
void drive(Game& g,int id){
    auto plan=b::preset(id);
    launch(g,plan);
    for(int i=0;i<38700;++i){
        g.tick(b::demo::controls(g,id));
        require(g.car.healthy()&&g.loc==Location::Custom,"Invalid state in lane drive");
        if(g.passage.done()||g.passage.stopped())break;
    }
}
void logDrives(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Layouts through the 500 Hz solver\n\n"
        "The driver coasts on 1, 4, 6 and 9, brakes when the front tires enter 2 or after 50 m in 5, "
        "and uses speed and centreline control in 3, 7, 8, 10–20 and 24–30. On 18–20 the first correction starts at least 300 ms after the rear tires trigger a plate. Full brake at the entrance to 21, up to 35% power from rest on 22 and 23. In 31 and 32 the driver brakes on ball contact. Times are cumulative while measuring. "
        "Lift means 60 N or less on a tire. Each load is the peak for one wheel. "
        "Body contact is the peak across simultaneous shell contacts.\n\n"
        "| Layout | Start km/h | End | Peak tire kN | Body kN | One or more lifted s | Two or more s | All four s | Damage % |\n"
        "|---|---:|---|---:|---:|---:|---:|---:|---:|\n";
    for(int i=0;i<b::choices;i++){
        drive(g,i);
        auto& m=g.passage;auto& a=m.total;
        require(a.ticks>0&&a.peak>4000.&&a.light>=a.two&&a.two>=a.air,"Pass data absent or inconsistent");
        int total=0,lift=0,air=0;
        for(auto& q:m.at){total+=q.ticks;lift+=q.light;air+=q.air;}
        require(total==a.ticks&&lift==a.light&&air==a.air&&m.at[m.peakSection].peak==a.peak,"Per-section totals");
        auto& r=b::recipes[i];
        std::string end=m.stopped()?"Stopped":m.state==b::Pass::Completed?"Cleared":m.state==b::Pass::OffLine?"Outside":
            m.state==b::Pass::Broken?"Wheel off":"In progress";
        out<<"| "<<i+1<<". "<<r.name<<" | "<<r.speed<<" | "<<end<<" | "<<a.peak*.001<<" | "<<a.body*.001<<" | "
            <<a.light*spec::tick<<" | "<<a.two*spec::tick<<" | "<<a.air*spec::tick<<" | "<<100.*g.car.damage()<<" |"<<std::endl;
        if(i>=9&&i<=11)require(m.state==b::Pass::Completed&&g.car.state.soil.touched==255&&g.car.state.soil.valid(g.car.spec.road),"Soft course completion");
        if(i==2)require(m.state==b::Pass::Completed&&a.two>=450&&a.light>4300,"Rock crawl lacks articulation");
        if(i==3)require(m.state==b::Pass::Completed&&a.air>=140&&g.car.damage()<.001,"Twin jumps");
        if(i==32)require(m.state==b::Pass::Completed&&m.tally.gates()==6&&m.recovery.catches==2&&
                a.lateral>1800&&a.side<.3&&g.car.damage()==0.,"Two clean catches in the wind");
        if(i==8)require(m.state==b::Pass::Completed&&!a.light&&a.peak<5200.,"Flat reference");
        if(i==1||i==4)require(m.stopped()&&a.side>.4,"Split braking response");
    }
}
void compare(Game& g,int id,double value,std::ostream& out){
    v::Source s;s.read(g.run,g.label());
    require(s.different(v::LaneShape,value),"Lane change unavailable");
    auto original=g.car.hash(),start=g.run.initial().tick;
    auto output=std::make_unique<Recording>();
    v::StudyResult result;
    library::Progress progress;
    require(v::run(s,{v::LaneShape,value},g.run,*output,result,progress)==v::Status::Ready,"Lane comparison");
    require(result.original==original&&g.car.hash()==original&&g.run.initial().tick==start,"Source changed");
    auto test=std::make_unique<Game>();
    auto plan=b::preset(id);plan.track=v::altered(plan.track,int(value));
    launch(*test,plan);
    for(int i=0;i<g.run.size();i++){
        auto u=g.run.applied(i);
        require(u==output->applied(i),"Lane test changed commands");
        test->car.step(u);
        test->passage.tick(test->car);
    }
    require(test->car.hash()==result.modified&&result.modified!=original,"Independent integration of edited course");
    auto& a=g.passage.total;auto& c=test->passage.total;
    out<<"| "<<b::recipes[id].name<<" | "<<v::laneChoices[int(value)]<<" | "<<g.run.size()<<" | "<<a.peak*.001<<" | "
       <<c.peak*.001<<" | "<<a.air*spec::tick<<" | "<<c.air*spec::tick<<" | "<<result.separation<<" |"<<std::endl;
    if(id==3&&value==1.)require(!c.air&&c.peak<a.peak*.3,"Flat running comparison");
    if(id==3&&value==7.)require(c.air>0&&c.air<a.air,"Removed first jump");
    if(id==1&&value==2.)require(result.separation>1.,"No response to mirrored split surfaces");
}
void paired(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"\n## One edit, identical driver commands\n\n"
        "Every comparison also runs an independent car from a fresh start on the edited course and checks the final hash. "
        "The differences below come from the simulated cars, with no speed or steering correction in the second run.\n\n"
        "| Original | Change | Steps | A peak kN | B peak kN | A airborne s | B airborne s | Max separation m |\n"
        "|---|---|---:|---:|---:|---:|---:|---:|\n";
    drive(g,3);
    compare(g,3,1,out);compare(g,3,7,out);compare(g,3,10,out);
    drive(g,1);
    compare(g,1,2,out);compare(g,1,3,out);compare(g,1,4,out);compare(g,1,5,out);
    v::Source src;src.read(g.run,g.label());
    auto output=std::make_unique<Recording>();
    v::StudyResult result;library::Progress progress;
    for(double value:{-1.,1.5,17.}){
        require(v::run(src,{v::LaneShape,value},g.run,*output,result,progress)==v::Status::Unavailable,"Invalid lane operation");
    }
}
void vibration(std::ostream& out){
    out<<"\n## Steering and suspension feedback\n\n"
          "Same dry approach at 54 km/h. The first section has four 204 mm humps under one side. "
          "Each column is the RMS of a 4 kHz suspension and steering command over the first 0.6 s "
          "after the front axle reaches the section. Values are electrical commands before transport, "
          "not measured grip acceleration. A level drive uses the same speed and suspension.\n\n"
          "| Course | FL | FR | RL | RR | Strongest bump | First axle load kN |\n"
          "|---|---:|---:|---:|---:|---:|---:|\n";
    auto play=[&](int direction){
        auto driver=std::make_unique<Game>();
        auto p=b::preset(8);p.kit=b::Kit::Raised;p.kmh=54;
        if(direction){
            p.track.bays[0]=b::tile(b::Shape::OneSide,direction*6);
            const auto code=direction>0?"PG1-7N1P-6600-0000-0000-0000-0000-0000-0000-0000-AMAJ":"PG1-7N1P-P600-0000-0000-0000-0000-0000-0000-0000-VT6Z";
            require(b::Plan::parse(code)==p,"Published one-sided code");
        }
        launch(*driver,p);
        auto& car=driver->car;
        touch::Pickup pickup;touch::Synth synth;touch::Settings setting;
        for(int i=1;i<touch::Groups;++i)if(i!=touch::Travel)setting.percent[i]=0;
        pickup.sample(car);pickup.take();
        int n=0;
        double bump=0.,peak=0.;
        std::array<double,4> energy{};
        for(int i=0;i<1800&&n<300;++i){
            driver->tick({.analog=true});pickup.sample(car);
            auto packet=pickup.take();
            packet.scale(setting);synth.feed(packet);
            touch::Samples data[8]{};
            synth.render(data,8);
            if(!driver->passage.total.ticks)continue;
            for(int j=0;j<4;++j){
                bump=max(bump,packet.tires[j].attack[touch::Bump]);
                if(j<2)peak=max(peak,car.state.wheels[j].load);
                for(auto& f:data){
                    require(abs(f[j])<=1.f,"Invalid grip signal");
                    energy[j]+=sq(f[j]);
                }
            }
            n++;
        }
        require(n==300,"Missing contact interval");
        out<<"| "<<(direction==1?"Left":direction==-1?"Right":"Level")<<" | ";
        for(double& x:energy){x=sqrt(x/(n*8));out<<x<<" | ";}
        out<<bump<<" | "<<peak*.001<<" |"<<std::endl;
        return energy;
    };
    auto flat=play(0),left=play(1),right=play(-1);
    require(left[0]>flat[0]+.01&&right[1]>flat[1]+.01&&left[0]>left[1]&&right[1]>right[0],
            "One-sided bumps must follow the correct grip");
}
void persistence(const fs::path& dir,std::ostream& out){
    auto owner=std::make_unique<Game>(dir);auto& g=*owner;
    auto p=b::preset(3);
    p.cm=75;p.kit=b::Kit::High;p.sky=Weather::Rain;
    auto personal=g.setup;
    launch(g,p);
    auto start=g.car.hash();
    for(int t=0;t<2700;++t)g.tick({.analog=true});
    auto end=g.car.hash();
    require(g.save(),"Save custom drive");
    auto info=library::describe(g.saveFile(),true);
    require(info.good()&&info.status==library::Slot::Recorded&&info.info.label.loc==Location::Custom,"Library lost course");
    auto raw=dir/"no-card.pgr";
    require(g.run.save(raw),"Plain recording");
    for(auto file:{raw,g.saveFile()}){
        auto other=std::make_unique<Game>();
        require(other->loadSlot(file)&&other->setup==personal&&other->car.hash()==end,"Cold course reload");
        require(other->run.verify()==-1&&other->car.spec.road.track==p.track,"Layout changed on reload");
        other->review(true);other->seek(1570);auto hash=other->replay.hash();other->resumeFromHere();
        require(other->car.hash()==hash&&other->launchCM==p.cm&&other->loopKit==p.suspension(),"Resume lost state");
        other->reset();require(other->car.hash()==start&&other->setup==personal,"Reload retry");
    }
    require(fs::file_size(raw)+sizeof(library::Card)==fs::file_size(g.saveFile()),"Incorrect file layout");
    auto prev=dir/"damaged.pgr";
    for(int offset:{0,1,8,17,38}){
        fs::copy_file(raw,prev,fs::copy_options::overwrite_existing);
        std::fstream f(prev,std::ios::in|std::ios::out|std::ios::binary);
        f.seekp(24+wire::Configuration::base+offset);
        f.put(char(0xff));f.close();
        require(!g.loadSlot(prev)&&g.car.hash()==end,"Damaged layout accepted");
    }
    fs::resize_file(prev,24+wire::Configuration::base+9);
    require(!g.loadSlot(prev)&&g.car.hash()==end,"Truncated layout accepted");
    g.restart(Mode::Free,Location::Straight);
    for(int i=0;i<2700;i++)g.tick({.analog=true});
    require(g.run.save(prev)&&fs::file_size(raw)-fs::file_size(prev)==sizeof(b::Track),"Ordinary drive wire size");
    out<<"\nPlain and library recordings recovered the exact final car, replay takeover and retry from disk. "
        "Five corrupt layouts and a truncated recording were rejected. A lane adds "<<sizeof(b::Track)<<" bytes to a recording. "
        "An ordinary drive keeps the previous format.\n";
}
}
int main(int argc,char** argv)try{
    auto dir=fs::path(argc>1?argv[1]:"runs/lanes");
    fs::create_directories(dir);
    auto tmp=dir/("test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(tmp);
    std::ofstream out(dir/"report.md");
    out<<std::fixed<<std::setprecision(3)<<"# Build a lane\n\n";
    codes(tmp,out);shape(out);retry(out);
    logDrives(out);paired(out);persistence(tmp,out);vibration(out);
    require(bool(out),"Report write failed");
    std::cout<<"Course codes, geometry, launch, reference drives, comparisons and recovery passed.\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
