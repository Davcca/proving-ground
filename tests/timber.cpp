#include "timber_driver.hpp"
#include "directions.hpp"
#include "weather.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace t=pg::timber;
namespace a=pg::alpine;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void survey(std::ostream& out){
    auto& l=t::road();auto& pass=a::pass();auto& map=site();
    double curvature=0.,minGrade=0.,maxGrade=0.,along=0.,across=0.,clearance=1.e6;
    double smallest=1.e6,highest=-1.e6,climb=0.,last=l.at(t::lead).at.z;
    auto first=l.at(t::lead),final=l.at(l.finish());
    size_t probes=0,slopes=0,legacy=0;
    require(l.sections().size()==17&&l.turns().size()>=39,"Missing wet section or turn");
    require(gap(l.at(0.).at,pass.at(1246.-a::apron).at)<.01,"Disconnected fork");
    for(double s=t::lead;s<l.finish();s+=.22){
        auto p=l.at(s);
        auto h=l.read(p.at,p.dir),back=l.read(p.at,-p.dir);
        require(h.trail&&back.trail&&!h.down&&back.down&&abs(h.grade+back.grade)<1.e-10,"Wrong road direction");
        climb+=max(0.,p.at.z-last);last=p.at.z;
        minGrade=min(h.grade,minGrade);maxGrade=max(h.grade,maxGrade);
        smallest=min(smallest,p.at.z);highest=max(highest,p.at.z);
        curvature=max(curvature,abs(p.curve));
        clearance=min(clearance,directions::clearance(p.at.flat()));
        for(double d:{-3.45,-2.,-.8,0.,.8,2.,3.45}){
            auto pos=p.at+left(p.dir)*d;
            auto f=l.locate(pos);
            along=max(along,abs(f.s-s));across=max(across,abs(f.d-d));
            require(map.surface(pos.x,pos.y)==l.surface(f),"Unexpected terrain under a tire");
            ++probes;
        }
        // Check the derivative enclosure used to skip underbody collisions,
        // including the shoulder, bank, channels and transitions off the grid.
        for(double offset:{-19.,-5.,-2.24,-.82,0.,.82,3.52,6.,21.}){
            auto b=p.at+left(p.dir)*offset;
            t::Slopes bound;
            require(pass.slopeBox(b.x,b.y,.005,bound),"Missing hill bounds");
            constexpr double h=.0005;
            for(int axis=0;axis<2;++axis){
                auto d=(axis?Y:X)*h;
                double derivative=(map.height(b.x+d.x,b.y+d.y)-map.height(b.x-d.x,b.y-d.y))/(2.*h);
                require(derivative>=bound.lower[axis]-1.e-5&&derivative<=bound.upper[axis]+1.e-5,"Escaped slope bound");
                ++slopes;
            }
        }
        if(abs(map.height(p.at.x,p.at.y)-postSite().height(p.at.x,p.at.y))>.05)++legacy;
        require(abs(pass.ground(p.at.x,p.at.y,false)-postSite().height(p.at.x,p.at.y))<1.e-8,"Old terrain changed");
    }
    out<<"# Timber Run\n\n"<<t::distance()<<" m between lines, "<<l.length()<<" m from fork to turnaround. "
       <<l.turns().size()<<" bends with "<<1./curvature<<" m minimum radius. "
       <<"Altitude from "<<smallest<<" to "<<highest<<" m, net rise "<<final.at.z-first.at.z<<" m, cumulative rise "
       <<climb<<" m. Grade over ten metres spans "<<100.*minGrade<<"% to "<<100.*maxGrade
       <<"%. Minimum static clearance "<<clearance<<" m from the centre.\n\n"
       <<probes<<" cross-section checks. Maximum forward projection error "<<along*1000.<<" mm, lateral "
       <<across*1000.<<" mm. "<<slopes<<" finite differences inside the contact bounds. "
       <<legacy<<" center positions differ from the original terrain by over five centimetres.\n\n"<<std::flush;
    require(along<.045&&across<.004&&clearance>4.7,"Incorrect projection or obstructed road");
    require(legacy>5000&&climb>130.&&maxGrade>.2&&minGrade<-.18,"Lost the steep climb");
    out<<"| Section | Begins m | Ends m | Clear | Downpour | Snow | Freezing fog |\n"
       <<"|---|---:|---:|---|---|---|---|\n";
    for(auto& region:l.sections()){
        out<<"| "<<region.name<<" | "<<region.start<<" | "<<region.end;
        auto p=l.at(.5*(region.start+region.end));
        auto type=map.surface(p.at.x,p.at.y);
        require(region.terrain==type,"Named material is absent");
        for(auto sky:{Weather::Clear,Weather::Downpour,Weather::Snow,Weather::Frost}){
            Road r;r.weather=sky;
            auto actual=surfaceAt(r,p.at);
            require(actual==weather::apply(sky,type,p.at).type,"Weather mismatch");
            out<<" | "<<material(actual).name;
        }
        out<<" |\n";
    }
    for(double s:{249.,1146.,2927.}){
        auto p=l.at(s-6.);
        require(l.read(p.at,p.dir).warning,"Missing jump call");
    }
}
void clocks(std::ostream& out,const fs::path& dir){
    a::Trip clock;
    a::Log records,other;
    auto c=std::make_unique<Car>();
    auto& b=c->state;
    auto at=[&](double meters,bool back=false,double gap=0.,double speed=35.){
        auto p=t::road().at(t::line(0,back)+(back?-meters:meters));
        b.body.r=rz(angle(p.dir*(back?-1.:1.)));
        b.body.p=p.at+left(p.dir)*gap+b.body.r*c->sprung.center;
        b.v=b.body.r.a*speed;
        b.ev.soc=.72-(back?1.09:2.13)*meters/t::distance()*3.6e6/spec::capacity;
        b.clock+=spec::tick;
        return clock.update(*c,records,true);
    };
    for(bool back:{false,true}){
        clock={};at(-.035,back);
        for(int i=1;i<82000&&!clock.finished();i++){
            // A rough landing is part of this test. Only the paved pass
            // prohibits body contact while the clock is running.
            b.shell.contact=i==100?18000.:0.;
            auto write=at(i*.07-.035,back);
            require(write==clock.finished(),"Wrong time to save splits");
        }
        require(clock.finished()&&clock.trail&&clock.cleared==6&&clock.fastest&&clock.efficient,"Missing record");
        for(int j=0;j<a::sectors;++j){
            auto s=clock.card.gates[j];double frac=(j+1.)/a::sectors;
            require(abs(s.seconds-t::distance()*frac/35.)<.0002,"Crossing time outside tolerance");
            require(abs(s.adjusted-frac*(back?1.09:2.13))<.00001,"Wrong net energy");
        }
        auto& best=records.best[int(back)];
        for(double m=0.;m<t::distance();m+=.39)
            require(abs(best.secondsAt(m,true)-m/35.)<.0006,"Incorrect reference interpolation");
    }
    require(records.save(dir,true)&&other.save(dir),"Could not write both logbooks");
    a::Log test;
    require(test.load(dir,true)&&test.best==records.best&&test.load(dir)&&test.best==other.best,"Records crossed over");
    auto saved=records.best;
    clock={};at(-.02);at(.06);at(.12,false,4.52);
    require(clock.running(),"Stopped inside gravel limit");
    at(.18,false,4.74);
    require(clock.result==a::Result::Wide,"Driving off the stage did not cost the time");
    clock={};at(-4.);at(1.);
    require(!clock.active(),"A teleport started the clock");
    clock={};at(-.07);at(.04);
    for(int i=1;i<90;++i)at(i*.18);
    for(int i=89;i>15;--i)at(i*.18);
    require(clock.result==a::Result::Turned&&records.best==saved,"Backtracking changed a record");
    clock={};c->spec.road.weather=Weather::Frost;
    at(-.03);at(.03);
    for(int i=1;i<301;++i)at(i*.1);
    for(int i=0;i<850;++i)at(30.,false,0.,0.);
    require(clock.result==a::Result::Lost&&clock.farthest&&abs(records.best[8].longest-30.)<.01,"Frozen best distance lost");
    clock={};c->spec.road.layout=Fixture::PostSite;
    at(-.03);at(.03);require(!clock.active(),"Historical road ran new timer");
    out<<"\nBoth directions passed six interpolated splits, 480 time references, independent log reloads and a heavy landing. "
       <<"Wide, backtrack, teleport, ice stall and pre-fork recording checks passed.\n\n"<<std::flush;
}
void strikes(std::ostream& out){
    auto& land=site();auto& trail=t::road();
    int tree=-1,post=-1;V bearing,across;
    double score=1.e7,minRoom=1.e7;
    for(auto& obj:land.structures){
        if(obj.legend!=Sign::TimberLeft)continue;
        post=obj.first+1;
        across=heading(obj.yaw);
    }
    for(auto& item:land.trees){
        auto f=trail.locate(item.p);
        if(!f.near(27.))continue;
        minRoom=min(minRoom,f.gap-trail.halfWidth(f.s)-item.radius);
        if(item.object<int(postSite().objects.size()))continue;
        auto p=trail.at(f.s);
        double cost=abs(f.s-849.)*.03+f.gap+abs(p.at.z-item.p.z)*5.;
        if(cost>=score)continue;
        tree=item.object;score=cost;
        bearing=unit(item.p.flat()-p.at.flat());
    }
    out<<"## Rigid scenery\n\nAll surveyed trunks leave at least "<<minRoom<<" m beyond the edge. "
       <<"Each approach is at 50 km/h. The damaged car is restored from the recording after the impact.\n\n"
       <<"| Target | Solid | Force kN | Damage % | Hash |\n|---|---:|---:|---:|---:|\n"<<std::flush;
    require(tree>=0&&post>=0&&minRoom>2.65,"Missing or obstructive roadside fixture");
    for(int id:{tree,post}){
        auto& o=land.objects.at(id);
        V dir=id==post?across:bearing;
        auto car=std::make_unique<Car>();
        car->place(o.center.flat()-dir*6.75,angle(dir),50./3.6);
        Recording drive;drive.begin(*car);
        double load=0.;bool touched=false;
        for(int i=0;i<345;++i){
            drive.record(*car,{0.,0.,0.,0.,1,Controls::Coast});
            auto& shell=car->state.shell;
            touched|=shell.impactFrame.object==id||shell.lastObject==id;
            load=max(load,shell.contact);
        }
        auto end=car->hash();
        out<<"| "<<(id==post?"Fork sign support":"Trail tree")<<" | "<<id<<" | "
           <<load*.001<<" | "<<car->damage()*100.<<" | "<<end<<" |\n"<<std::flush;
        require(touched&&load>10000.&&car->damage()>.01&&car->healthy(),"Collision missed a solid");
        drive.seek(*car,120);drive.seek(*car,drive.size());
        require(car->hash()==end,"Impact seek failed");
    }
}
void uphill(std::ostream& out){
    out<<"\n## Climbing the snowy Crags\n\nWinter tires, Raised suspension, −4 °C. "
       <<"From 3,635 m the preview driver follows 137 m uphill. Offsets measure lateral distance to the middle of the road. "
       <<"Slip is the largest mean of the four absolute wheel slip ratios, including unloaded wheels.\n\n"
       <<"| Start km/h | Limited slip | Traction control | Outcome | At m | Lateral m | Slowest km/h | Peak slip | Wheel lift s |\n"
       <<"|---:|---|---|---|---:|---:|---:|---:|---:|\n";
    auto g=std::make_unique<Game>();auto& c=g->car;auto& state=c.state;
    auto& setup=g->setup;
    setup.initialSOC=.65;setup.road.pavement=setup.road.air=-4.;
    setup.road.weather=Weather::Snow;
    setup.load.kit={Package::Raised,0};
    setup.load.tires=TireSet::all(Compound::Winter);
    auto& trail=t::road();
    auto start=trail.at(3635.);
    for(double limit:{6.,9.,12.,16.})for(int kind=0;kind<3;++kind){
        bool lsd=kind==2,tc=kind!=1;
        setup.load.drive.set(lsd?Clutches::Both:Clutches::Open);
        g->flags=Controls::Raw|(tc?0:Controls::NoTC);
        g->restart(Mode::Free,Location::Timber);
        c.place(start.at.flat(),angle(start.dir),limit);
        g->run.begin(c);
        auto pace=t::test::Pace{1.8,1.04,limit,limit};
        bool clear=false;double pos=0.,drift=0.,slow=60.,worst=0.,lift=0.;
        for(int tick=0;tick<20000;++tick){
            g->tick(t::test::controls(c,false,pace));
            auto fix=trail.locate(c.frame().p);
            bool raised=false;double slip=0.;
            for(auto& wheel:state.wheels){
                raised|=wheel.load<1.;
                slip+=abs(wheel.slip);
            }
            if(raised)lift+=spec::tick;
            pos=fix.s;drift=max(drift,fix.gap);slow=min(slow,c.speed());worst=max(worst,.25*slip);
            if(pos>=3772.){clear=true;break;}
            if((tick>500&&c.speed()<.05)||!fix.near(t::edge)||!c.healthy())break;
        }
        out<<"| "<<limit*3.6<<" | "<<(lsd?"Both":"Open")<<" | "<<(tc?"On":"Off")
           <<" | "<<(clear?"Clear":"Stalled")<<" | "<<pos<<" | "<<drift<<" | "
           <<slow*3.6<<" | "<<worst<<" | "<<lift<<" |\n"<<std::flush;
        require(c.healthy()&&drift<t::edge&&pos>3715.&&!g->gravel.active(),"Bad approach to the rocky climb");
        require(clear==(lsd||!tc),"Changed response to traction control on the snowy grade");
        if(lsd)require(worst<.23&&drift<1.6,"Lost traction with limited slip");
    }
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/timber";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        survey(out);clocks(out,dir);strikes(out);uphill(out);
        out.close();require(bool(out),"No stage report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
