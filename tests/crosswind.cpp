#include "lane_driver.hpp"
#include "gust.hpp"
#include "haptics.hpp"
#include "lane_objects.hpp"
#include "crash.hpp"
#include "stream_audio.hpp"
#include "variation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace b=pg::builder;
namespace v=pg::variation;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void grips(Game& g,std::ostream& out){
    using namespace touch;
    out<<"\n## Controller\n\nCoasting into the first two banks on Ice gale with traction control off. "
          "Peak command before mixing. Time measured from the rolling start. A left push goes in the left hand.\n\n"
          "| Blowing m/s | Peak N | Left pulses | Right pulses | First s | Command |\n|---:|---:|---:|---:|---:|---:|\n";
    for(int n=-7;n<=7;++n){
        auto t=b::preset(28);
        for(auto& q:t.track.bays)if(q.air())q.flow(q.air()<0?n:-n);
        b::demo::stage(g,t);
        g.flags|=Controls::NoTC;
        touch::Pickup pickup,flat;
        int hits[2]{};
        double last=-1.,when=0.,power=0.,peak=0.;
        Settings quiet;
        quiet.percent[Travel]=0;
        for(int tick=0;tick<1600;++tick){
            auto& car=g.car;
            auto& a=car.state;
            g.tick({.analog=true});
            pickup.sample(car);flat.sample(a,car.frame());
            auto m=pickup.take(),reference=flat.take();
            auto force=gust::measure(car).force.y;
            peak=max(peak,abs(force));
            // No new hit when the renderer repeats a frame or opens
            // a recording halfway across a powered bank.
            pickup.sample(car);auto dup=pickup.take();
            touch::Pickup cold;cold.sample(car);auto once=cold.take();
            for(int j=0;j<4;++j){
                auto h=m.tires[j].attack[AirPush];
                auto& dry=reference.tires[j];
                require(m.tires[j].level==dry.level&&!dry.attack[AirPush],"Fan displaced a different controller signal");
                require(!dup.tires[j].attack[AirPush]&&!once.tires[j].attack[AirPush],"False push on start or repeated draw");
                if(!h)continue;
                require(j<2&&force*side(j)>71.99&&a.clock-last>.45,"Duplicate or misplaced gust cue");
                if(last<0.)when=a.clock;
                hits[j]++;last=a.clock;
                power=max(power,h);
            }
            m.scale(quiet);
            for(auto& tire:m.tires)require(!tire.attack[AirPush],"Muted steering still signalled wind");
        }
        out<<"| "<<6*n<<" | "<<peak<<" | "<<hits[0]<<" | "<<hits[1]<<" | "<<when<<" | "<<power<<" |\n"<<std::flush;
        require(n?(peak>75.&&power>.15&&hits[n<0]==2&&!hits[n>=0]):!peak&&!power,"Air pulses lost on a two-bank coast");
    }
}
void carried(std::ostream& out){
    auto owner=std::make_unique<Car>();auto& c=*owner;
    auto& a=c.state;
    auto& t=c.spec.road.track;
    t=b::preset(30).track;
    out<<"\n## Parts in flight\n\nReleased 1.8 m above the road at zero velocity. Lateral speed in m/s after 100 ms.\n\n"
          "| Wind m/s | Ball | Detached wheel | Mirror housing |\n|---:|---:|---:|---:|\n";
    for(int dir:{-1,0,1}){
        t.bays[1].flow(7*dir);
        c.place(b::startPoint,0.,0.);
        int id=b::LaneObjects::id(0);
        const auto& ball=b::placed(t).at(id);
        auto& m=a.markers;
        auto& b0=m.bodies[id];
        V at{gust::middle(1),b::center,1.8};
        b0.offset=MarkerMotion::Vec::pack(at-X*3.-Z*ball.balance()-ball.foot);
        b0.along={1,0,0};b0.across={0,1,0};
        m.count=1;m.awake[id>>6]=m.moved[id>>6]=1ull<<(id&63);
        releaseWheel(c,3);
        auto& w=a.wheels[3];w.freePos=at;
        BodyLoad load{};
        auto& cap=a.shell.impactFrame.housings[0];
        cap.released=true;cap.frame.p=at+X*3.;
        for(int i=0;i<200;++i){
            a.clock+=.0005;
            m.step(c,.0005);
            freeWheel(c,3,load,.0005);
            looseHousings(c,.0005);
        }
        out<<"| "<<dir*42<<" | "<<b0.velocity.y<<" | "<<w.freeVel.y<<" | "<<cap.velocity.y<<" |\n"<<std::flush;
        for(double speed:{double(b0.velocity.y),w.freeVel.y,cap.velocity.y})
            require(dir?speed*dir>.15:abs(speed)<.00001,"Missing or reversed loose body wind");
    }
}
void targets(Game& g,std::ostream& out){
    out<<"\n## Two trick shots\n\nCoast into the ball. Full brake on the next step. "
          "Each attempt uses one car contact. Positions and spin come from the rigid-body solver.\n\n"
          "| Shot | Fans | Impact s | Left pin | Right pin | Drums hit | Car damage % |\n"
          "|---|---|---:|---|---|---:|---:|\n";
    for(int id:{30,31})for(int change:{0,v::noFans,v::swapFans}){
        auto plan=b::preset(id);
        plan.track=v::altered(plan.track,change);
        b::demo::stage(g,plan);
        auto& mark=g.car.state.markers;
        auto& score=g.passage.tally;
        int contact=0;
        for(int i=0;i<3600;++i){
            g.tick(b::demo::controls(g,id));
            if(!contact&&mark.count)contact=i+1;
        }
        int leftBit=2*(id==30?2:4);
        int hit=int((score.tipped>>leftBit)&3);
        out<<"| "<<b::recipes[id].name<<" | "<<v::laneChoices[change]<<" | "<<contact*spec::tick
           <<" | "<<(hit&1?"Down":"Up")<<" | "<<(hit&2?"Down":"Up")<<" | "<<score.drums()<<" | "<<100*g.car.damage()<<" |\n"<<std::flush;
        require(mark.strikes==1&&contact&&score.drums()==int(id==31&&change),"Car contact or missed drum deflection");
        if(id==30)require(hit==(!change?1:change==v::swapFans?2:0),"The selected pin was not the only one down");
        else require(hit==(!change?3:0),"Incorrect two-bank shot");
    }
    out<<"\n### Braking by hand\n\nHold the wheel straight. Lift off until impact, then take 140 ms to squeeze the brake. "
          "Each cell shows pins down, drums hit and car contacts after 7.2 seconds.\n\n"
          "| Delay | Call it | Bend it |\n|---:|---|---|\n";
    for(int delay:{0,100,250,400,550,700}){
        out<<"| "<<delay<<" ms |";
        for(int id:{30,31}){
            b::demo::stage(g,b::preset(id));
            auto& m=g.car.state.markers;
            int first=-1;
            for(int i=0;i<3600;++i){
                Driver u{.analog=true};
                if(first>=0)u.brake=sat((i-first-delay/2+1)/70.);
                g.tick(u);
                if(first<0&&m.count)first=i+1;
            }
            auto& t=g.passage.tally;
            out<<" "<<t.pins()<<" / "<<t.drums()<<" / "<<m.strikes<<" |";
            require(first>0&&m.strikes==1&&!t.drums()&&t.pins()==id-29&&(t.tipped&0x5555),
                    "A human braking delay spoiled a straight shot");
        }
        out<<'\n';
    }
}
void acoustics(Game& g,std::ostream& out,const fs::path& dir){
    using audio::Mixer;
    using audio::Mix;
    auto plan=b::preset(27);
    plan.track.bays={};
    std::vector<int16_t> both;
    out<<"\n## Blade sound\n\nOne bank at full speed. Isolated fan channels through the stereo game mixer at 48 kHz.\n\n"
          "| Fan position | Near dBFS | Far dBFS | Stereo peak | Frequency Hz |\n|---|---:|---:|---:|---:|\n";
    for(int side:{0,1}){
        plan.track.bays[1].flow(side?7:-7);b::demo::stage(g,plan);
        auto& c=g.car;c.place({gust::middle(1)-1.4,b::center},0.,0.);
        auto mix=audio::measure(c,false,1.);
        double rate=mix[Mix::FanHz+1];
        require(abs(rate-gust::revolutions*gust::blades*7.)<1.e-4,"Wrong blade passing frequency");
        audio::check::Track track;
        for(int i=0;i<145;++i){
            Mix solo;
            solo[Mix::Master]=smooth(0.,11.,i)*smooth(144.,124.,i);
            solo[Mix::Rate]=1.f;
            for(int j=Mix::FanLevel;j<Mix::Count;j++)solo[j]=mix[j];
            track.push_back(solo);
        }
        Mixer mixer;
        std::vector<int16_t> tape;
        auto at=audio::check::play(track,mixer,48000,&tape);
        double heard[2]{};
        for(size_t j=0;j<tape.size();j++)heard[(j+side)%2]+=sq(double(tape[j])/32767.);
        for(auto& m:heard)m=10.*std::log10(m/(tape.size()*.5));
        out<<"| "<<(side?"Right":"Left")<<" | "<<heard[0]<<" | "<<heard[1]<<" | "<<at.peak<<" | "<<rate<<" |\n"<<std::flush;
        require(heard[0]>heard[1]+6.&&heard[0]>-53.&&at.peak<.25,"Fan sound not directional");
        both.insert(both.end(),tape.begin(),tape.end());
        mixer.level[Mixer::Air]=0;
        require(audio::check::play(track,mixer).peak==0.,"Air mixer leaked fan sounds");
        c.state.v.x=17.;
        c.state.body.p.x=gust::middle(1)-16.;
        require(audio::measure(c,false,1.)[Mix::FanHz+1]>rate,"Approach pitch");
        c.state.body.p.x+=32.;
        require(audio::measure(c,false,1.)[Mix::FanHz+1]<rate,"Receding pitch");
        c.state.body.p.x+=65.;
        require(audio::measure(c,false,1.)[Mix::FanLevel+1]==0.,"Fan audible out of range");
    }
    audio::check::wave(dir/"blades.wav",both);
}
void field(Game& g,std::ostream& out){
    auto plan=b::preset(27);auto& track=plan.track;
    track.objects=0;track.enabled=1;
    track.bays={};
    track.bays[1].flow(7);
    auto mirrored=b::flipped(track);
    b::demo::stage(g,plan);
    auto& c=g.car;auto& a=c.state;
    auto at=[&](double x){
        a.body.p={gust::middle(1)+x,b::center,c.sprung.center.z};
        a.body.r={};a.v={25.,0.,0.};a.w={};
        return gust::measure(c);
    };
    auto mid=at(0.),leading=at(-6.4),trailing=at(6.4);
    out<<"## Pressure along one bank\n\n"
          "Same orientation and 90 km/h throughout this sweep. Each position uses a stationary velocity field. "
          "The three moments act about the sprung centre of mass. Positive yaw turns the nose left.\n\n"
          "| Position m | Front m/s | Rear m/s | Forward N | Left N | Roll N·m | Pitch N·m | Yaw N·m |\n"
          "|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    for(double x:{-11.,-8.,-6.4,-5.,-3.,0.,3.,5.,6.4,8.,11.}){
        auto w=at(x);
        out<<"| "<<x<<" | "<<w.front<<" | "<<w.rear<<" | "<<w.force.x<<" | "<<w.force.y
           <<" | "<<w.moment.x<<" | "<<w.moment.y<<" | "<<w.moment.z<<" |\n";
    }
    out<<std::flush;
    require(mid.mean>39&&mid.mean<42&&mid.force.y>1800&&mid.force.y<5600&&mid.force.x<0,"Centre force");
    require(leading.front>leading.rear+14&&leading.moment.z>640&&trailing.rear>trailing.front+14&&trailing.moment.z< -640,"Leading and trailing moments");
    require(at(-11).force==V{}&&at(11).force==V{},"Unrequested gust in next bay");
    int n=0;
    for(int x=-120;x<=120;x++)for(int y=-18;y<=18;++y)for(double z:{0.,.20,.7,1.65,3.,4.7,5.}){
        V p{gust::middle(1)+x*.10,b::center+y*.5,z};
        double u=gust::velocity(track,p);
        p.y=b::center-y*.5;
        double r=gust::velocity(mirrored,p);
        require(std::isfinite(u)&&u>=0&&u<=42&&u==-r,"Fan velocity range or symmetry");
        if(z<=0||z>=4.8||abs(x)>=80||y<=-10)require(u==0.,"Field beyond test area");
        ++n;
    }
    c.spec.road.track=mirrored;
    auto fixed=at(-6.4);
    // The driver sits 16 mm left of the vehicle centre in mass terms.
    // Reflect the mass centre as well to obtain a true mirror image.
    V centre=c.sprung.center;centre.y=-centre.y;
    auto other=gust::measure(a,c.spec,centre);
    out<<"The default mass centre is "<<1000.*c.sprung.center.y<<" mm to the left. With that same load on both runs, "
       <<"the entry forces are "<<leading.force.y<<" and "<<fixed.force.y<<" N. Reflecting the load as well restores exact mirror symmetry.\n\n";
    require(other.force.y==-leading.force.y&&other.moment.z==-leading.moment.z&&other.force.x==leading.force.x,"Reversed load");
    c.spec.drag=0.;
    require(at(0.).force==V{},"Wind ignored aerodynamic controls");
    c.spec.drag=1.;
    out<<"\n"<<n<<" mirror and bounds checks passed. Zero drag removed the force.\n\n";
}
void fixtures(Game& g,std::ostream& out){
    int seen=0,hits=0;
    auto plan=b::preset(27);auto& t=plan.track;
    t.objects=0;t.enabled=1;t.bays={};
    for(size_t id=0;id<site().objects.size();++id){
        const auto& o=site().objects[id];
        if(!o.rack)continue;
        int dir=o.rack>0?1:-1,i=abs(o.rack)-1;
        auto& m=t.bays[i];
        require(gust::position(i,dir)==o.center&&gust::dimensions*.5==o.half&&o.kind==Solid::Block,"Wrong collider shape");
        require(!o.deployed(t)&&!o.deployed({}),"Inactive fan still deployed");
        m.flow(-dir);
        require(!o.deployed(t),"Both fan banks deployed");
        m.flow(dir);
        require(o.deployed(t)&&site().obstacle(o.center,t),"Missing fan from obstacle list");
        ++seen;
        for(bool active:{false,true}){
            m.flow(active?dir:0);
            b::demo::stage(g,plan);
            auto& car=g.car;
            car.place({o.center.x,b::center+dir*2.7},-dir*pi*.5,12.);
            auto& a=car.state;
            bool struck=false;
            for(int j=0;j<197&&!struck;++j){
                car.step({});
                struck=a.shell.lastObject==int(id);
            }
            require(struck==active&&car.healthy(),"Cabinet collision on wrong side or missing");
            hits+=struck;
        }
        m.flow(0);
    }
    require(seen==16&&hits==16,"Did not exercise both sides of every bay");
    out<<"## Cabinet contact\n\n16 hits on the requested fixtures at 43.2 km/h from the centre of the lane. "
          "The same 16 paths with the fans removed registered no cabinet contact.\n\n";
}
struct Result{
    int gates=0,flight=0;
    bool complete=false;
    double peak=0,maxOff=0,impulse=0,yaw=0;
    int tick=0;
};
Result drive(Game& g,b::Plan plan,int id,bool steer){
    b::demo::stage(g,plan);
    Result r;
    for(int i=0;i<6200;++i){
        auto u=b::demo::controls(g,id);
        if(!steer)u.steer=0.;
        g.tick(u);
        require(g.car.healthy(),"Invalid car in the wind");
        auto& a=g.car.state;
        auto w=gust::measure(g.car);
        if(abs(w.force.y)>r.peak)r.peak=abs(w.force.y),r.tick=i+1;
        r.impulse+=abs(w.force.y)*spec::tick;
        r.maxOff=max(r.maxOff,abs(a.body.p.y-b::center));
        r.yaw=max(r.yaw,abs(a.w.z/deg));
        if(abs(w.mean)>1.&&g.run.channels(i+1,telemetry::Load)==telemetry::Values{})++r.flight;
        if(g.passage.done()||g.passage.stopped())break;
    }
    r.gates=g.passage.tally.gates();
    r.complete=g.passage.state==b::Pass::Completed;
    return r;
}
void replay(Game& g,std::ostream& out,const fs::path& dir,Result r){
    auto& run=g.run;
    auto cold=std::make_unique<Recording>(),tail=std::make_unique<Recording>();
    auto c=std::make_unique<Car>();
    require(run.save(dir/"gale.pgr")&&cold->load(dir/"gale.pgr")&&cold->verify()==-1&&cold->hasWind(),"Gust recording");
    require(run.writeChannels(dir/"moment.csv",telemetry::WindMoment,0,run.size())&&run.writeCSV(dir/"all.csv"),"Graph export");
    auto original=g.car.hash();
    cold->seek(*c,r.tick);tail->begin(*c);
    for(int i=r.tick;i<run.size();++i)tail->record(*c,run.applied(i));
    require(c->hash()==original&&tail->save(dir/"inside.pgr")&&tail->load(dir/"inside.pgr"),"Mid-gust recording");
    int n=0;
    for(int t=0;t<=run.size();t+=71){
        run.seek(*c,t);
        auto hash=c->hash();cold->seek(*c,t);
        require(c->hash()==hash,"Divergent wind replay");
        telemetry::Point p;
        telemetry::wind(p,c->state,c->spec,c->sprung.center);
        for(auto kind:{telemetry::Flow,telemetry::WindForce,telemetry::WindMoment})
            require(cold->channels(t,kind)==p[kind]&&p[kind]==run.channels(t,kind),"Gust graph drift");
        ++n;
    }
    for(int t=0;t<=tail->size();t+=79){
        tail->seek(*c,t);
        auto hash=c->hash();cold->seek(*c,r.tick+t);
        require(hash==c->hash(),"Stale state after starting mid-gust");
        for(auto kind:{telemetry::Flow,telemetry::WindForce,telemetry::WindMoment})
            require(cold->channels(t+r.tick,kind)==tail->channels(t,kind),"Mid-gust graph drift");
        ++n;
    }
    out<<"\nTwo drives saved and reloaded. One starts with the car at maximum lateral force. "
       <<n<<" seeks agreed on the car and twelve channels.\n\n";
    v::Source source;source.read(run,g.label());
    require(source.suggested(v::LaneShape)==v::noFans,"Wrong suggested variation");
    out<<"| What if? | Maximum difference kN | At s | Final lateral position m |\n|---|---:|---:|---:|\n";
    for(auto option:{v::noFans,v::swapFans,v::lowFans}){
        auto test=std::make_unique<Recording>();
        v::StudyResult result;
        library::Progress progress;
        require(v::run(source,{v::LaneShape,double(option)},run,*test,result,progress)==v::Status::Ready,"No wind variation");
        require(result.original==original&&result.modified!=original&&test->verify()==-1&&g.car.hash()==original,"Invalid edit");
        for(int i=0;i<run.size();++i)require(test->applied(i)==run.applied(i),"Different controls");
        require(result.a.lane==g.passage.total&&result.a.lane.lateralImpulse>100.&&result.a.lane.yawTorque>100.,
                "Lane measurements differ from live values");
        if(option==v::noFans)require(!result.b.lane.lateral&&!result.b.lane.lateralImpulse&&!result.b.lane.yawTorque&&
            !result.b.lane.windFlight,"Still air produced wind");
        auto& f=result.focus;
        require(f.group==telemetry::WindForce&&f.difference>.40,"No peak in force comparison");
        test->seek(*c,test->size());
        out<<"| "<<v::laneChoices[option]<<" | "<<f.difference<<" | "<<f.tick*spec::tick
           <<" | "<<c->state.body.p.y-b::center<<" |\n";
    }
}
}
int main(int argc,char** argv)try{
    auto game=std::make_unique<Game>();
    auto& g=*game;
    fs::path dir=argc>1?argv[1]:"runs/crosswind";fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<std::fixed<<std::setprecision(3)<<"# Crosswind\n\n";
    field(g,out);fixtures(g,out);
    out<<"## Vehicle response\n\nStraight holds the wheel centred. Correction uses the same speed target with feedback from lane error and yaw. "
          "The lateral impulse integrates the magnitude of the extra force. Air time counts four unloaded tires in a gust above 1 m/s.\n\n"
          "| Course | Fans | Driver | Finish | Gates | Peak kN | Impulse N·s | Peak offset m | Peak yaw °/s | In air s | Damage % |\n"
          "|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|\n";
    std::array<int,3> straight{};
    for(int id:{27,28,29})for(bool on:{false,true})for(bool steer:{false,true}){
        auto plan=b::preset(id);
        if(!on)plan.track=v::altered(plan.track,v::noFans);
        auto r=drive(g,plan,id,steer);
        out<<"| "<<b::recipes[id].name<<" | "<<(on?"On":"Off")<<" | "<<(steer?"Correct":"Straight")<<" | "<<(r.complete?"Yes":"No")<<" | "<<r.gates
           <<" | "<<r.peak*.001<<" | "<<r.impulse<<" | "<<r.maxOff<<" | "<<r.yaw<<" | "<<r.flight*spec::tick<<" | "<<g.car.damage()*100.<<" |\n"<<std::flush;
        require(on?(r.peak>780.):r.peak==0.,"Fan power not measured");
        if(on&&!steer)straight[id-27]=r.gates;
        if(on&&steer){
            require(r.complete&&r.gates==(id==29?6:8)&&r.gates>straight[id-27]&&g.car.damage()<.0001,"Course needs a clean solution");
            require(abs(r.peak-g.passage.total.lateral)<.01&&g.passage.total.yawTorque>280.,"Missing dashboard data");
            if(id==29)require(r.flight>120&&g.passage.total.windFlight>=r.flight,"No gust during jump");
        }
    }
    auto r=drive(g,b::preset(27),27,true);
    replay(g,out,dir,r);
    carried(out);
    grips(g,out);
    targets(g,out);
    acoustics(g,out,dir);
    out<<"\nPASS\n";
    return 0;
}catch(std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
