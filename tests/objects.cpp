#include "object_driver.hpp"
#include "variation.hpp"
#include "marker_profile.hpp"
#include "parking.hpp"
#include "sound.hpp"
#include "haptics.hpp"
#include <sstream>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace pg;
namespace b=pg::builder;
namespace v=pg::variation;
using L=b::LaneObjects;
using P=b::Props;
using T=b::Tally;
namespace {
void require(bool ok,const std::string& msg){
    if(!ok)throw std::runtime_error(msg);
}
void inventory(std::ostream& out){
    constexpr int n=int(P::Count);
    int layouts=0,bodies=0;
    require(site().markers.size()<=L::first&&L::id(7,1)==Markers::limit-1,"Traffic and lane slots overlap");
    for(int i=0;i<b::count;i++)for(int j=0;j<n;j++){
        auto p=b::preset(3);auto before=p;auto type=P(j);
        p.track.setProps(i,type);
        auto code=p.code();
        require(p.valid()&&code.size()==53&&code.starts_with(j?"PG2-":"PG1-")&&b::Plan::parse(code)==p,"Object layout failed");
        require(b::flipped(b::flipped(p.track))==p.track&&b::flipped(p.track).props(i)==b::mirror(type),"Course reflection");
        auto& lay=b::placed(p.track);
        int pieces=j?1+int(b::gate(type)||type==P::Pair||type==P::Split):0;
        require(std::popcount(lay.mask)==pieces&&lay.contains(L::id(i))==bool(j),"Missing or phantom post");
        lay.each([&](int k){
            auto& m=lay.at(k);
            require((k-L::first)/2==i&&m.foot.x==L::line(i)&&abs(m.foot.y-b::center)+m.radius()<=b::half,"Footprint");
            ++bodies;
        });
        if(j){
            auto wrong=p;wrong.track.enabled=1;
            require(!wrong.valid()&&wrong.code().empty(),"Unexpected PG1 data accepted");
            code[2]='1';require(!b::Plan::parse(code),"Silently changed version");
        }
        p.track.setProps(i,P::Empty);
        require(before==p&&before.code()==p.code(),"Removed posts left signatures");
        ++layouts;
    }
    auto p=b::preset(3);
    int samples=0;
    for(int j=0;j<b::shapes;j++)for(int k=1;k<n;k++){
        for(int i=0;i<b::count;++i){
            p.track.setProps(i,P(k));
            auto shape=b::Shape((i+j)%b::shapes);
            p.track.bays[i]=b::tile(shape,shape==b::Shape::Flat?0:b::levels);
        }
        require(p.valid(),"Profile stress layout");
        const auto& fixtures=b::placed(p.track);
        fixtures.each([&](int id){
            auto& m=fixtures.at(id);double closest=100.;
            markerSurface(m,m.foot+Z*m.balance(),{},[&](MarkerBall s){
                double z=p.track.near(s.p)?p.track.rise(s.p):0.;
                closest=min(closest,s.p.z-s.radius-z);++samples;
            });
            require(abs(closest)<1.e-6,"Floating or embedded rim");
        });
    }
    out<<layouts<<" section and object combinations, "<<bodies<<" bodies and "<<samples
       <<" samples of the feet, rims and shells across the steepest terrain. Each had a point of support without penetration. Removing the last object recovered the original 53-character PG1 code.\n\n";
}
void hits(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    auto& c=g.car;auto& m=c.state.markers;
    int hits=0,moved=0,probes=0;
    double gap=2.,late=0.;
    std::array<int,4> count{};
    for(int j=1;j<int(P::Count);j++){
        auto p=b::preset(8);for(int i=0;i<b::count;i++)p.track.setProps(i,P(j));
        b::demo::stage(g,p);
        b::LaneObjects course(c.spec.road.track);
        course.each([&](int k){
            auto& obj=course.at(k);
            c.place({obj.foot.x-spec::tail+obj.radius()+.79,obj.foot.y},0.);
            auto d=parking::sweep(c,parking::Path(c.state));
            require(d.close()&&d.gap()>.68&&d.gap()<1.25,"Reverse clearance "+std::to_string(k)+" "+b::propNames[j]+" "+std::to_string(d.gap()));
            gap=min(gap,d.gap());late=max(late,d.gap());probes++;
            c.place({obj.foot.x-6.,obj.foot.y},0.,10.);
            require(m.count==0&&m.valid(c.spec.road),"New pass kept debris");
            for(int t=0;t<310;++t)c.step({.flags=Controls::Coast});
            auto foot=m.pose(obj,k);
            bool registered=m.displaced(k)&&norm(foot.p-obj.foot)>.10;
            require(registered&&c.healthy()&&m.valid(c.spec.road),"Pass through "+std::string(b::propNames[j])+" "+std::to_string(k));
            auto removed=c.spec.road;
            removed.track.setProps((k-L::first)/2,P::Empty);
            require(!m.valid(removed),"Moved body accepted for deleted section");
            ++hits;moved+=m.count;
            ++count[obj.type==MarkerType::Cone?0:obj.type==MarkerType::Barrel?1:obj.ball()?2:3];
        });
    }
    // Passing the plane on the wrong side of both cones must not score.
    auto p=b::preset(8);p.track.setProps(0,P::Left);
    b::demo::stage(g,p);c.place({L::line(0)-7.,b::center-2.43},0.,10.);
    T a;
    for(int t=0;t<555;t++){c.step({.flags=Controls::Coast});a.tick(c);}
    require(a.passed==1&&a.between==0&&!a.gates()&&!m.count,"Scored around the gate");
    out<<"## Contact checks\n\n"
       <<hits<<" direct 36 km/h hits on the level lane. Every requested body moved at least 10 cm, including both posts of the eighth gate. "
       <<"The "<<count[0]<<" cones, "<<count[1]<<" drums, "<<count[2]<<" balls and "<<count[3]<<" pins caused "<<moved
       <<" displacements in total. The reverse display picked up all "<<probes<<" parked targets at "<<gap<<" to "<<late
       <<" m. A drive around a gate moved neither post and earned zero credit.\n\n";
}
void rows(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Packed courses at maximum launch speed\n\n"
         "Coast straight into eight identical sections at 200 km/h on a dry lane and on ice. Each row has a target on the vehicle centreline or across it. Count distinct moving objects. In a left gate only the inside post is in the path. Strikes count direct wakes by the car. A drum can knock the next one out of the way. Speed and spin are the largest readings on any moving object, in the world frame.\n\n"
         "| Object | Surface | Moved | Strikes | Top m/s | Peak rad/s | Exit km/h | Car damage, % |\n"
         "|---|---|---:|---:|---:|---:|---:|---:|\n";
    for(auto surface:{Surface::Dry,Surface::Ice})for(auto prop:{P::Ball,P::Barrel,P::Pair,P::Left}){
        auto p=b::preset(8);p.kmh=200;
        for(int i=0;i<b::count;++i){
            p.track.bays[i]=b::pavement(surface);
            p.track.setProps(i,prop);
        }
        b::demo::stage(g,p);
        auto& m=g.car.state.markers;
        const auto& group=b::placed(p.track);
        double speed=0.,spin=0.;
        unsigned moved=0;int unique=0;
        for(int k=0;k<3500&&!g.passage.done();k++){
            g.tick({.analog=true});
            if(k%64==0)require(g.car.healthy()&&m.valid(g.car.spec.road),"Invalid state in packed lane");
            group.each([&](int j){
                if(!m.displaced(j))return;
                unsigned bit=1u<<(j-L::first);
                if(!(moved&bit)){moved|=bit;unique++;}
                speed=max(speed,norm(m.bodies[j].velocity.value()));
                spin=max(spin,norm(m.bodies[j].spin.value()));
            });
        }
        out<<"| "<<b::propNames[int(prop)]<<" | "<<material(surface).name<<" | "<<unique<<" | "
           <<m.strikes<<" | "<<speed<<" | "<<spin<<" | "<<g.car.speed()*3.6<<" | "
           <<g.car.damage()*100.<<" |"<<std::endl;
        require(g.car.healthy()&&m.valid(g.car.spec.road)&&g.run.verify()==-1,"Replay of packed lane");
        for(int i=0;i<b::count;i++){
            unsigned wanted=(prop==P::Pair?3u:prop==P::Left?2u:1u)<<(2*i);
            require((moved&wanted)==wanted,"Passed a centreline target without contact");
        }
        require(speed<115.&&spin<1200.,"Excessive speed in a row of objects");
        if(prop==P::Left)require(!g.run.hasSqueeze()&&g.car.damage()==0.,"Cones acted as rigid fixtures");
        else require(g.run.hasSqueeze()&&g.car.damage()>.01&&g.car.state.shell.impactFrame.work>100.,
                     "High energy targets did not load the panels");
    }
    out<<"\nBalls, pins and drums at these speeds load the car's panels. Flexible traffic cones retain their low-mass contact response. The damage column is the highest game damage indicator on the car, including detached assemblies and electrical isolation.\n\n";
}
struct Result {
    int first=-1,last=-1,tip=-1;
    double stop=0.,time=0.;
    int tmax=0;
    double error[8]{};
};
Result drive(Game& g,int id,b::Plan p,double reach=5.5,double bend=1.,bool bypass=false){
    b::demo::stage(g,p);Result r;
    auto& a=g.car.state;auto& m=g.passage;
    for(int t=0;t<23500;t++){
        auto contacts=a.markers.strikes,previous=a.markers.count;int pins=m.tally.pins();
        auto crossed=m.tally.crossed;
        g.tick(bypass?Driver{.analog=true}:b::demo::gates(g,id,reach,bend));
        if(t%50==0)require(g.loc==Location::Custom&&g.car.healthy(),"Invalid car");
        if(std::getenv("PG_PROP_LOG")&&previous!=a.markers.count){
            std::cerr<<id<<" t="<<t<<" nose="<<a.body.p.x+2.35<<" y="<<a.body.p.y-b::center<<" strikes="<<a.markers.strikes<<" hits="<<a.markers.count<<" moved="<<(a.markers.moved[9]>>48)<<" drums="<<m.tally.drums()<<"\n";
        }
        if(a.markers.strikes>contacts){
            if(r.first<0)r.first=t+1;
            r.last=t+1;
        }
        if(m.tally.pins()>pins)r.tip=t+1;
        if(m.tally.crossed!=crossed){
            int i=std::countr_zero(m.tally.crossed^crossed);
            V mid=g.car.frame()*V{spec::base*.5,0.,0.};
            r.error[i]=mid.y-b::demo::lineAt(p.track,L::line(i));
        }
        r.stop=max(r.stop,(g.car.frame()*V{spec::base+1.,0.,0.}).x);
        r.tmax=t+1;
        if(m.done()||(id==14&&t>=5480)||(id!=14&&m.stopped()))break;
    }
    r.time=spec::tick*r.tmax;
    return r;
}

void branch(Game& g,int id,int tick,const fs::path& dir,std::ostream& out){
    auto before=g.car.hash();T tally=g.passage.tally;
    auto road=g.car.spec.road.track;
    auto direct=dir/("lane-"+std::to_string(id)+".pgr");
    require(g.run.save(direct)&&g.save(),"Saving run");
    int n=g.run.size();require(tick>0&&tick<n,"No usable retry");
    auto dev=std::make_unique<Game>();
    for(auto path:{direct,g.saveFile()}){
        require(dev->loadSlot(path)&&dev->car.hash()==before&&dev->passage.tally==tally&&
            dev->car.spec.road.track==road,"Cold load lost layout or score");
    }
    auto orig=dev->choices();auto point=orig.solve(tick);auto ref=std::make_unique<Car>();
    g.run.seek(*ref,tick);
    require(point&&point->car.hash()==ref->hash(),"Lost motion at retry");
    if(id==14)require(ref->state.markers.live(L::id(0)),"Ball already asleep at pin");
    if(id==15)require(ref->state.soil.touched,"Missing tracks at pin");
    require(dev->setRetry(point)&&dev->match.staged,"Retry failed to stage");
    dev->match.staged=false;
    for(int k=tick;k<n;k++)dev->advance(g.run.applied(k));
    require(dev->car.hash()==before&&dev->passage.tally==tally&&dev->passage.at==g.passage.at,
            "Same input from pin changed outcome");
    require(dev->originalDrive()&&dev->car.hash()==before&&dev->passage.tally==tally,"Parked drive changed");
    dev->review(true);dev->seek(tick);dev->resumeFromHere();
    require(dev->car.hash()==ref->hash()&&dev->passage.tally==point->mark.passage.tally,"Takeover lost object history");
    require(dev->run.size()==tick&&dev->passage.at==point->mark.passage.at,"Wrong take-over boundary");
    for(int k=tick;k<n;k++)dev->advance(g.run.applied(k));
    require(dev->car.hash()==before&&dev->passage.tally==tally&&dev->passage.at==g.passage.at,"Takeover changed end");
    require(dev->run.save(direct)&&dev->loadSlot(direct)&&dev->car.hash()==before&&dev->passage.tally==tally&&
            dev->passage.at==g.passage.at,"Branch reload lost history");
    dev->review(true);dev->seek(n);dev->resumeFromHere();
    require(dev->run.size()==n&&dev->car.hash()==before&&dev->passage.tally==tally,"Takeover on last frame lost history");
    out<<"| "<<b::recipes[id].name<<" | "<<tick*spec::tick<<" | "<<n-tick
       <<" | "<<point->mark.passage.tally.pins()<<" | "<<tally.pins()<<" | Exact |\n"<<std::flush;
}
void variationTest(Game& g,int id,int factor,std::ostream& out){
    v::Source src;src.read(g.run,g.label());
    require(src.different(v::LaneShape,factor),"No usable lane change");
    auto original=g.car.hash();auto old=g.passage.tally;
    auto output=std::make_unique<Recording>();
    v::StudyResult result;library::Progress progress;
    require(v::run(src,{v::LaneShape,double(factor)},g.run,*output,result,progress)==v::Status::Ready,"What if failed");
    auto plan=b::preset(id);plan.track=v::altered(plan.track,factor);
    auto test=std::make_unique<Game>();
    b::demo::stage(*test,plan);
    for(int k=0;k<g.run.size();k++){
        auto input=g.run.applied(k);
        require(input==output->applied(k),"What if changed input");
        test->car.step(input);
        test->passage.tick(test->car);
    }
    auto& tally=test->passage.tally;
    require(result.original==original&&g.car.hash()==original&&g.passage.tally==old&&
            result.modified==test->car.hash()&&result.modified!=original&&output->verify()==-1,"Different results from direct solve");
    require(result.a.tally==old&&result.b.tally==tally&&result.a.moved==int(g.car.state.markers.count)&&
        result.b.moved==int(test->car.state.markers.count),"Objects page differs from live drive");
    if(factor==v::noBalls)require(tally.pins()==0&&!test->car.state.markers.count,"Pin moved without shot");
    if(factor==v::clearProps)require(tally==T{},"Phantom points");
    out<<"| "<<b::recipes[id].name<<" | "<<v::laneChoices[factor]<<" | "<<g.run.size()<<" | "
       <<old.gates()<<" → "<<tally.gates()<<" | "<<old.pins()<<" → "<<tally.pins()<<" | "<<result.separation<<" |\n"<<std::flush;
}
void rollingBall(std::ostream& out){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Surface response\n\n"
         "Isolated ball, 8 m/s with matching spin, on a level lane. The test only advances the loose bodies. Friction limits sliding. Rolling resistance acts through the spin and the normal impulse. Material response is estimated.\n\n"
         "| Lane | Speed at 2 s, m/s | Advance at 6 s, m | Speed at 6 s, m/s |\n"
         "|---|---:|---:|---:|\n";
    auto run=[&](Surface surface,Weather sky=Weather::Clear){
        auto p=b::preset(8);p.sky=sky;
        for(auto& q:p.track.bays)q=b::pavement(surface);
        p.track.setProps(0,P::Ball);
        b::demo::stage(g,p);auto& c=g.car;auto& m=c.state.markers;
        int k=L::id(0);auto& body=m.bodies[k];
        auto& prop=b::placed(p.track).at(k);
        m.moved[k/64]=m.awake[k/64]=1ull<<(k&63);
        m.count=m.strikes=1;
        body.along=MarkerMotion::Vec::pack(X);body.across=MarkerMotion::Vec::pack(Y);
        body.velocity=MarkerMotion::Vec::pack(X*8.);
        body.spin=MarkerMotion::Vec::pack(Y*(8./prop.radius()));
        double second=0.;
        for(int i=1;i<=3000;++i){
            m.step(c,spec::tick);
            if(i==1000)second=norm(body.velocity.value());
        }
        require(m.valid(c.spec.road)&&m.count==1&&second>0&&second<8.,"Ball lost or driven by ground");
        auto q=body.pose(prop);
        double advance=(q.p+q.r.c*prop.balance()-prop.foot).x;
        out<<"| "<<(sky==Weather::Clear?material(surface).name:"Freezing fog over asphalt")<<" | "<<second<<" | "
           <<advance<<" | "<<norm(body.velocity.value())<<" |"<<std::endl;
        return advance;
    };
    double dry=run(Surface::Dry),ice=run(Surface::Ice),snow=run(Surface::Snow),mud=run(Surface::Mud);
    double gravel=run(Surface::Gravel),frozen=run(Surface::Dry,Weather::Frost);
    require(ice>dry+1.&&dry>snow+1.&&snow>mud&&dry>gravel+1.&&frozen>dry,"Surface has no effect on a rolling ball");
    out<<"\n";
}
void instruments(std::ostream& out){
    using M=audio::Mix;
    auto owner=std::make_unique<Game>();auto& g=*owner;
    out<<"## Impact cues\n\n"
         "Each offset drive aims along the middle of the lane at 36 km/h. The first pair of columns records the two contact cues before the grip synthesizer. The second pair records the stereo level when the first impact reaches the listener. Delay counts the 2 ms steps between touching and hearing the object.\n\n"
         "| Object | Left cue | Right cue | Sound L | Sound R | Delay, ms |\n"
         "|---|---:|---:|---:|---:|---:|\n";
    for(auto type:{P::BarrelLeft,P::BarrelRight,P::BallLeft,P::BallRight,P::Left,P::Right}){
        auto p=b::preset(8);p.track.setProps(0,type);
        b::demo::stage(g,p);g.car.place({L::line(0)-7.,b::center},0.,10.);
        audio::Pickup mic;touch::Pickup pad;
        mic.sample(g.car);pad.sample(g.car);
        double h[2]{},sound[2]{};
        int hit=-1,hear=-1;
        for(int t=0;t<400;t++){
            g.car.step({.flags=Controls::Coast});
            auto& m=g.car.state.markers;
            mic.sample(g.car);pad.sample(g.car);
            auto pulse=pad.take();auto mix=mic.take(g.car,false,1.);
            if(hit<0&&m.count){
                hit=t;
                for(int i=0;i<2;++i)h[i]=pulse.tires[i].attack[touch::Clip];
            }
            if(hear<0)for(auto event:{M::Ball,M::Barrel,M::Pin,M::PinTip}){
                if(mix.hits[event][0]>0||mix.hits[event][1]>0){
                    hear=t;
                    for(int i=0;i<2;i++)sound[i]=mix.hits[event][i];
                }
            }
        }
        // The narrow edge of a left gate sits on the driver's right.
        bool right=type==P::BarrelRight||type==P::BallRight||type==P::Left;
        out<<"| "<<b::propNames[int(type)]<<" | "<<h[0]<<" | "<<h[1]<<" | "<<sound[0]<<" | "
           <<sound[1]<<" | "<<(hear-hit)*2<<" |"<<std::endl;
        require(hit>=0&&hear>hit&&hear-hit<12&&h[right]>h[!right]&&sound[right]>sound[!right],"Offset impact direction");
    }
}
void exercises(const fs::path& dir,std::ostream& out){
    auto owner=std::make_unique<Game>(dir);auto& g=*owner;
    std::ostringstream branches,comparisons;
    out<<"## Four example drives\n\n"
        "The reference driver steers and holds entry speed on the slalom and snow. It coasts straight over the jumps, and brakes at first contact in Long shot. The line at the eighth gate is 392 m. The car starts with the rear axle at 240 m. A gate needs the centre of the car between the two bases and the rear clear of both with no displacement. A pin needs to lean past 61°. Travel measures the farthest advance of any ball along the lane.\n\n"
        "| Course | km/h | Drive, s | Gates | Drums hit | Pins down | Ball, m | First hit, s | Last tip, s | Farthest nose x, m | Air, s | Tire peak, kN |\n"
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(int id=12;id<=15;id++){
        auto p=b::preset(id);auto r=drive(g,id,p,id==15?8.:5.5);
        auto& m=g.passage;auto& a=m.tally;b::Goals goals(p.track);auto& markers=g.car.state.markers;
        out<<"| "<<b::recipes[id].name<<" | "<<p.kmh<<" | "<<r.time<<" | "<<a.gates()<<"/"<<goals.gates<<" | "
           <<a.drums()<<" | "<<a.pins()<<"/"<<goals.targets<<" | "<<a.longest<<" | "
           <<(r.first>0?std::to_string(r.first*spec::tick):"–")<<" | "<<(r.tip>0?std::to_string(r.tip*spec::tick):"–")<<" | "
           <<r.stop<<" | "<<m.total.air*spec::tick<<" | "<<m.total.peak*.001<<" |"<<std::endl;
        require(g.car.healthy()&&markers.valid(g.car.spec.road)&&g.run.verify()==-1,"Replay mismatch");
        if(id==14){
            require(r.first>0&&r.first==r.last&&markers.strikes==1&&r.stop<L::line(1)-1.&&a.pins()==3&&
                    r.tip>r.first&&a.longest>30.,"Ball failed to tip all pins");
        }else{
            require(m.state==b::Pass::Completed,"Missed finish");
            require(a.gates()==goals.gates&&!a.drums()&&a.pins()==goals.targets,"Missed gate, drum or pin");
            if(id==13)require(!markers.count&&m.total.air>200,"Jumps");
            if(id==12)require(!markers.count,"Slalom hit");
            if(id==15)require(g.car.state.soil.touched,"No snow tracks");
        }
        if(id==14||id==15)branch(g,id,id==14?r.first+190:r.tip-250,dir,branches);
        if(id!=13)variationTest(g,id,id==12?v::wideGates:id==14?v::noBalls:v::clearProps,comparisons);
    }
    out<<"\nLong shot brakes before the first pair of pins at 296 m. The car only touches the ball. The ball and the falling pins make the other contacts.\n\n"
         "## Recovery\n\n"
         "The tests reload the two file formats, move to a precise step, stage a retry, apply the same controls and check the end state and counts. They return to the original, take over the replay at the same instant, repeat the controls, save the branch and load it again. A final takeover checks the very last frame.\n\n"
         "| Lane | Retry, s | Inputs after retry | Pins at retry | End pins | Car and measurements |\n"
         "|---|---:|---:|---:|---:|---|\n"<<branches.str()
       <<"\n## What if?\n\n"
         "A separate drive starts on each changed course with an identical sequence of inputs. All final state hashes must match the comparison. The original course, car and counts must remain intact.\n\n"
         "| Lane | Change | Controls | Gates | Pins | Peak separation, m |\n"
         "|---|---|---:|---|---|---:|\n"<<comparisons.str()
       <<"\n## Example codes\n\nPaste a line into Build a lane. The code includes object positions, surfaces, geometry, launch and weather. It leaves local tire wear, assists and other garage choices alone.\n\n";
    for(int i=12;i<=15;i++)out<<"- "<<b::recipes[i].name<<"  "<<b::preset(i).code()<<"\n";
}
void survey(int argc,char** argv){
    auto owner=std::make_unique<Game>();auto& g=*owner;
    std::cout<<"lane,kmh,reach,bend,first,second,cm,end,gates,clear,drums,pins,distance,strikes,nose,hit,tips,air,peak,damaged";
    for(int i=0;i<8;i++)std::cout<<",err"<<i+1;
    std::cout<<std::endl;
    auto one=[&](int id,b::Plan p,double reach=5.5,double bend=1.){
        auto r=drive(g,id,p,reach,bend);
        auto& m=g.passage;auto& a=m.tally;
        std::cout<<id<<","<<p.kmh<<","<<reach<<","<<bend<<","<<int(p.track.bays[1].level)<<","<<int(p.track.bays[4].level)
           <<","<<p.cm<<","<<int(m.state)<<","<<a.gates()<<","<<a.clean<<","<<a.drums()<<","<<a.pins()<<","<<a.longest<<","
           <<g.car.state.markers.strikes<<","<<r.stop<<","<<r.first<<","<<r.tip<<","<<m.total.air*spec::tick<<","
           <<m.total.peak*.001<<","<<g.car.damage();
        for(double e:r.error)std::cout<<","<<e;
        std::cout<<std::endl;
    };
    if(argc==3){for(int i=12;i<=15;i++)one(i,b::preset(i));return;}
    int id=std::stoi(argv[3]);auto p=b::preset(id);
    int l=argc<5?0:std::stoi(argv[4]),h=argc<6?l:std::stoi(argv[5]);
    for(int n=l;n<=h;n++){
        if(id==14){
            p.kmh=n;
            if(argc>6)p.cm=std::stoi(argv[6]);
            one(id,p);
        }else if(id==13){
            p.kmh=n;
            if(argc>6)p.track.bays[1].level=std::stoi(argv[6]);
            if(argc>7)p.track.bays[4].level=std::stoi(argv[7]);
            if(argc>8&&std::stoi(argv[8]))p.track.bays[2]=b::tile(b::Shape::Roll,std::stoi(argv[8]));
            if(argc>9&&std::stoi(argv[9]))p.track.bays[5]=b::tile(b::Shape::Roll,std::stoi(argv[9]));
            if(argc>10&&std::stoi(argv[10]))p.kit=b::Kit::High;
            one(id,p);
        }else{
            one(id,p,.1*n,argc>6?std::stod(argv[6]):1.);
        }
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/objects";fs::create_directories(dir);
        if(argc>2&&std::string(argv[2])=="--survey"){survey(argc,argv);return 0;}
        std::ofstream out(dir/"report.md");
        out<<"# Movable objects in Build a lane\n\n";
        inventory(out);hits(out);rows(out);exercises(dir,out);out<<"\n";rollingBall(out);instruments(out);
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}

