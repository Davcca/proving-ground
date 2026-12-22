#include "pace.hpp"
#include "model.hpp"
#include "timber.hpp"
#include "weather.hpp"

namespace pg::pace {
namespace {
auto at(bool trail,double s){
    return trail?timber::road().at(s):alpine::pass().at(s);
}
double grade(bool trail,double s){
    auto a=at(trail,s-5.),b=at(trail,s+5.);
    return (b.at.z-a.at.z)/max(1.,b.metres-a.metres);
}
std::vector<Marker> survey(bool trail,bool down){
    const auto& bends=trail?timber::road().turns():alpine::pass().turns();
    const double extent=trail?timber::road().length():alpine::pass().length();
    const int way=down?-1:1;
    const double line=trail?timber::line(6,down):(down?alpine::lowLine:alpine::pass().topLine());
    std::vector<Marker> v;
    auto add=[&](Type type,double entry,double release,double sample,double limit=0.)->Marker&{
        auto& m=v.emplace_back();
        m.type=type;m.entry=entry;m.release=release;m.sample=sample;m.exit=release;
        m.grade=way*grade(trail,sample);
        m.limit=limit;
        return m;
    };
    for(auto& q:bends){
        // Use the tightest surveyed radius rather than the displacement
        // of a pin on the map. A bend can tighten after its midpoint.
        auto peak=at(trail,q.apex);
        for(double s=q.first;s<=q.last;s+=.5){
            auto a=at(trail,s);
            if(a.curve*q.turn>0.&&abs(a.curve)>abs(peak.curve))peak=a;
        }
        auto& m=add(Type::Bend,down?q.last:q.first,q.apex,peak.metres);
        m.exit=down?q.first:q.last;
        m.turn=q.turn*way;
        m.radius=q.radius;
        m.bank=peak.bank*way;
        alpine::Reading r;
        r.trail=trail;r.radius=m.radius;r.turn=m.turn;
        m.severity=r.severity();
    }
    if(trail){
        for(auto& z:timber::road().sections()){
            if(z.terrain==Surface::Gravel)continue;
            double entry=down?z.end:z.start;
            auto what=z.terrain==Surface::Water?Type::Spring:z.terrain==Surface::Rock?Type::Rock:Type::Mud;
            // Keep the station of the steepest sustained pitch. Look
            // inside a water crossing, away from the dry shoreline.
            double chosen=entry+way*9.;
            for(double s=z.start+6.;s<=z.end-6.;s+=2.)if(abs(grade(true,s))>abs(grade(true,chosen)))chosen=s;
            add(what,entry,entry+way*9.,chosen);
        }
        for(auto& crest:timber::crests){
            double s=down?crest.last:crest.first;
            // The strongest vertical curvature of these rounded crests
            // is at the top. Use the actual road profile, with its grade.
            double curvature=0.,point=s;
            for(double k=crest.first;k<=crest.last;k+=1.){
                double a=at(true,k-2.).at.z,b=at(true,k).at.z,c=at(true,k+2.).at.z;
                double change=(2.*b-a-c)*.25;
                if(change>curvature){curvature=change;point=k;}
            }
            // Leave a normal load reserve at the crest. A jump is still
            // available whenever the driver carries more speed.
            add(crest.first==crest.last?Type::Jump:Type::Triple,s,(down?crest.first:crest.last)+way*3.,
                point,sqrt(.59*gravity/max(.002,curvature)));
        }
    }
    // Call a long grade once, at the beginning of the steep portion.
    // Avoid two separate notes for the same piece of rock or crest.
    const double threshold=trail?.171:.109;
    for(double lo=50.;lo<extent-50.;lo+=2.){
        double slope=grade(trail,lo);
        if(abs(slope)<threshold)continue;
        double hi=lo,peak=lo;
        while(hi<extent-30.&&grade(trail,hi)*sign(slope)>threshold-.013){
            if(abs(grade(trail,hi))>abs(grade(trail,peak)))peak=hi;
            hi+=2.;
        }
        double entry=down?hi:lo;
        if(hi-lo>(trail?10.:26.)&&std::none_of(v.begin(),v.end(),[&](const Marker& m){
            return abs(m.entry-entry)<(trail?30.:54.)||(m.type==Type::Rock&&abs(m.sample-peak)<40.);
        }))add(Type::Grade,entry,entry+way*9.,peak);
        lo=hi;
    }
    add(Type::Finish,line,line+way*3.,line);
    double end=down?31.:extent-31.;
    add(!down?Type::Turn:trail?Type::Fork:Type::Gate,end,down?0.:extent,end,down?8.35:5.6);
    std::stable_sort(v.begin(),v.end(),[&](const Marker& a,const Marker& b){return way*(b.entry-a.entry)>0.;});
    return v;
}
struct Grip {
    const Car& car;
    bool trail;
    Weather sky;
    double load,brakes=0.;
    std::array<double,int(Surface::Count)> brakingGrip{};
    explicit Grip(const Car& c,bool dirt):car(c),trail(dirt),sky(c.spec.road.weather),
        load((c.sprung.kg*.25+spec::wheelMass)*gravity){
        for(auto& w:car.state.wheels)brakes+=.25*(1.-w.brake.fade());
    }
    weather::Treatment road(double s)const{
        auto a=at(trail,s);
        Surface type=trail?timber::road().zone(s).terrain:Surface::Dry;
        return weather::apply(sky,type,a.at,sky==Weather::Downpour&&std::hypot(a.bank,grade(trail,s))>.1004);
    }
    double mu(weather::Treatment road,double speed)const{
        auto mat=material(road.type);
        if(road.film>0.f){
            auto& wet=material(Surface::Wet);auto& pool=material(Surface::Water);
            double fill=sat((double(road.film)-wet.waterMM)/(pool.waterMM-wet.waterMM));
            mat.friction=mix(wet.friction,pool.friction,fill);
            mat.wet=mix(wet.wet,pool.wet,fill);
        }
        double axle[2]{};
        for(int i=0;i<4;i++){
            const auto& w=car.state.wheels[i];
            const auto& t=w.tire;
            for(auto& band:t.band){
                auto sample=band;
                sample.surface=road.type;sample.film=road.film;
                axle[i/2]+=sample.coefficient(mat,w.compound,speed,clamp(t.kPa/290.,0.,1.65),load,t.dirt,car.spec.grip,false)/6.;
            }
        }
        return max(.02,min(axle[0],axle[1]));
    }
    Call read(const Marker& m,double distance,bool advice)const{
        auto patch=road(m.sample);
        Call c{m,max(0.,distance),patch.type};
        if(!advice)return c;
        double speed=m.limit;
        if(m.type==Type::Bend){
            // Solve the speed-dependent wet grip limit. Reserve some
            // contact force for steering corrections and speed changes.
            double lo=0.,hi=56.;
            for(int i=0;i<9;i++){
                double v=(lo+hi)*.5;
                double lateral=mu(patch,v)*(trail?.55:.67)-sign(m.turn)*m.bank;
                if(sq(v)<=m.radius*gravity*max(.016,lateral))lo=v;else hi=v;
            }
            speed=lo;
        }else if(m.type==Type::Mud||m.type==Type::Rock||m.type==Type::Spring){
            // Starting points for the suspension experiment. These
            // are deliberately tunable ride targets, not speed limits.
            bool raised=car.spec.load.kit.type==Package::Raised;
            speed=m.type==Type::Spring?13.9:m.type==Type::Mud?12.6:m.sample<1500.?15.4:10.1;
            if(!raised)speed*=.81;
            speed*=clamp(sqrt(mu(patch,speed)/.46),.62,1.);
        }
        if(speed>0.)c.kmh=clamp(int(speed*3.6/5.)*5,5,200);
        return c;
    }
    // Walk back from a target through the changes of surface and
    // elevation. Work per unit mass is a*ds + g*dh. Gravity therefore
    // delays the cue uphill and brings it forward on the descent.
    double braking(double speed,const Call& c,int way){
        double energy=.5*sq(c.kmh/3.6),start=.5*sq(speed);
        auto z=at(trail,c.note.entry).at.z;
        double reserve=trail?.54:.64;
        double step=trail?5.:9.;
        for(double distance=0.;distance<c.metres;distance+=step){
            double ds=min(step,c.metres-distance);
            double s=c.note.entry-way*(distance+ds);
            double h=at(trail,s).at.z;
            auto patch=road(s+.5*way*ds);
            // All calls on this sheet share the same approach speed.
            // A varying film is evaluated afresh at every station.
            double& saved=brakingGrip[int(patch.type)];
            if(!saved&&!patch.film)saved=mu(patch,speed);
            double traction=patch.film?mu(patch,speed):saved;
            double work=gravity*(reserve*min(traction,brakes)*ds+z-h);
            if(work>0.&&energy+work>=start)
                return c.metres-distance-ds*sat((start-energy)/work);
            energy+=work;z=h;
        }
        return -(start-energy)/max(1.,reserve*gravity*brakes);
    }
};
}
const std::vector<Marker>& catalogue(bool trail,bool down){
    // Leave the other road unloaded for a legacy recording.
    if(trail){
        if(down){static const auto a=survey(true,true);return a;}
        static const auto a=survey(true,false);return a;
    }
    if(down){static const auto a=survey(false,true);return a;}
    static const auto a=survey(false,false);return a;
}
const char* Call::name()const{
    switch(note.type){
    case Type::Bend:{
        switch(note.severity){
            case 4:return note.turn>0.?"Hairpin left":"Hairpin right";
            case 3:return note.turn>0.?"Sharp left":"Sharp right";
            case 2:return note.turn>0.?"Left bend":"Right bend";
            default:return note.turn>0.?"Easy left":"Easy right";
        }
    }
    case Type::Mud:return surface==Surface::Snow?"Snow ruts":"Mud ruts";
    case Type::Spring:return surface==Surface::Ice?"Frozen spring":"Spring";
    case Type::Rock:return surface==Surface::Ice?"Icy ledges":surface==Surface::Snow?"Snow on rock":"Bedrock";
    case Type::Jump:return "Jump";
    case Type::Triple:return "Three crests";
    case Type::Grade:return note.grade>0.?"Steep climb":"Steep descent";
    case Type::Finish:return "Finish";
    case Type::Fork:return "Junction";
    case Type::Gate:return "North gate";
    case Type::Turn:return "Turnaround";
    }
    return "";
}
Sheet read(const Car& car,const alpine::Reading& r,Mode mode){
    Sheet out;
    if(!r.active()||mode==Mode::Off)return out;
    int way=r.down?-1:1;
    auto& notes=catalogue(r.trail,r.down);
    Grip grip(car,r.trail);
    double v=max(0.,car.speed());
    bool advice=mode==Mode::Guide&&r.fix.gap<=(r.trail?5.:6.6)&&car.speed()>-1.&&
        car.state.body.r.c.z>.67&&!car.state.ev.cut;
    for(auto& w:car.state.wheels)if(w.detached||w.tire.kPa<60.)advice=false;
    double lead=v*.63+spec::base;
    double earliest=max(55.,v*4.25);
    for(auto& m:notes){
        if(way*(m.release-r.fix.s)<0.){
            // After the apex the two labels advance to the next calls,
            // but grip on the way out of this corner still matters.
            if(m.type==Type::Bend&&advice&&v>3.&&way*(m.exit-r.fix.s)>4.){
                Marker exit=m;
                auto p=at(r.trail,r.fix.s+way*3.);
                if(m.turn*p.curve*way<=0.)continue;
                exit.radius=max(m.radius,1./abs(p.curve));
                exit.sample=p.metres;exit.bank=way*p.bank;
                auto c=grip.read(exit,0.,true);
                if(c.kmh&&v>c.kmh/3.6+.7){
                    out.reason=c;out.slowing=true;out.brakeIn=0.;
                }
            }
            continue;
        }
        double distance=way*(m.entry-r.fix.s);
        bool show=out.count<(mode==Mode::Single?1:2);
        if(!show&&(out.urgent()||!advice||v<4.||distance>max(350.,min(1650.,2.8*sq(v)))))break;
        auto c=grip.read(m,distance,advice);
        if(show)out.next[out.count++]=c;
        if(out.urgent()||!advice||!c.kmh||v<c.kmh/3.6+.7)continue;
        double space=grip.braking(v,c,way)-lead;
        if(space<earliest){out.reason=c;out.slowing=true;earliest=space;out.brakeIn=space;}
    }
    return out;
}
} // namespace pg::pace
