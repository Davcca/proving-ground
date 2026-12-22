#include "apron_driver.hpp"
#include "variation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
using namespace pg;
using namespace pg::apron;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/apron";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        auto player=std::make_unique<Game>();
        auto& g=*player;
        const auto& yard=site();
        require(yard.apronFirst+total==yard.markers.size(),"Marker IDs");
        for(size_t i=yard.apronFirst;i<yard.markers.size();i++){
            auto& m=yard.markers[i];
            require(m.movableTest()&&abs(m.foot.z-yard.height(m.foot.x,m.foot.y))<1.e-6,"Floating prop");
            for(size_t j=0;j<i;j++){
                auto& n=yard.markers[j];
                require(gap(m.foot,n.foot)>m.radius()+n.radius(),"Overlapping props");
            }
        }
        out<<"# The Apron\n\n"<<total<<" loose objects. All six stations run on the same road. "
             "These drives use the map settings, steering, accelerator and brakes. "
             "The driver brakes 200 ms after first contact except on the slalom. "
             "Time starts on contact or at the near edge of the first pair of drums.\n\n"
             "| Test | Start in km/h | Heading in degrees | First contact in km/h | Score | Time in s | Grade | Moved | Direct strikes |\n"
             "|---|---:|---:|---:|---:|---:|---|---:|---:|\n"<<std::fixed<<std::setprecision(3);
        auto replay=std::make_unique<Car>();
        auto load=std::make_unique<Recording>();
        int exact=0;
        double lowest=0.,fastest=0.,highest=0.;
        auto audit=[&]{
            const auto& a=g.car.state.markers;
            for(size_t i=yard.apronFirst;i<yard.markers.size();i++){
                if(!a.displaced(int(i)))continue;
                auto& m=yard.markers[i];
                auto p=a.pose(m,int(i));
                auto c=p.p+p.r.c*m.balance();
                double floor=m.ball()?c.z-m.radius():
                    min(p.p.z,(p.p+p.r.c*m.height()).z)-m.radius()*norm(p.r.c.flat())
                        +.038*m.scale*(abs(p.r.c.z)+norm(p.r.c.flat())-1.);
                lowest=min(lowest,floor);
                fastest=max(fastest,norm(a.bodies[i].velocity.value()));
                highest=max(highest,c.z);
            }
        };
        Book prior;
        for(int i=0;i<count;i++){
            demo::prepare(g,i);
            const auto& t=tests[i];
            auto& r=g.round;
            require(r.id==i&&r.first<0&&!r.done(),"Staging");
            double speed=norm(g.car.state.v);
            for(int k=0;k<20000&&!r.done();k++){
                g.tick(demo::controls(g));audit();
                require(g.car.healthy()&&r.id==i,"Unstable launch");
                if(t.line)require(r.nose<t.line,"Crossed red line");
            }
            auto& a=g.car.state.markers;
            out<<"| "<<start(g.loc).label<<" | "<<speed*3.6<<" | "<<g.launchAngle*.25
               <<" | "<<r.impact*3.6<<" | "<<r.value<<(distance(i)?" m":"")<<" | "<<r.seconds
               <<" | "<<series::rank(award(i,r.value))<<" | "<<a.count<<" | "<<a.strikes<<" |\n";
            out.flush();
            require(r.finished()&&r.newBest&&award(i,r.value)==3,start(g.loc).label);
            if(i==int(Event::Bowl))require(a.strikes==1&&r.tipped()==10,"Ball must do the bowling");
            if(i==int(Event::Chain))require(a.strikes<8&&r.tipped()==16,"Chain must propagate");
            if(i==int(Event::Colors))require(r.amber()==7&&!r.blue(),"Clean slalom");
            require(g.run.verify()==-1,"Different marker state during replay");
            require(g.run.save(dir/"shot.pgr")&&load->load(dir/"shot.pgr"),"Saved shot");
            load->seek(*replay,load->size());
            require(replay->state==g.car.state,"Reloaded dynamics");
            variation::Source src;
            src.read(*load,g.label());
            require(src.fresh&&abs(src.start.yaw-g.launchAngle*.25*deg)<1.e-5,"Variant starting direction");
            require(!a.valid(Road{Fixture::Trackside}),"Moving props on legacy road");
            prior=g.arcade;
            require(g.arcade.save(dir),"Record save");
            g.review(true);
            g.seek(g.run.size()/2);
            g.resumeFromHere();
            require(!g.round.active()&&g.arcade.best==prior.best,"Cannot score from replay");
            g.reset();
            require(g.round.id==i&&!g.car.state.markers.count,"Restaging");
            ++exact;
        }
        require(g.arcade.medals()==18&&lowest>-.015,"Ground support");
        Book read;
        require(read.load(dir)&&read.best==prior.best,"Read medals");
        std::ofstream(dir/"apron-v1.txt",std::ios::trunc)<<"torn write";
        require(read.load(dir)&&read.medals()==15&&prior.save(dir),"Backup medals");
        out<<"\n"<<exact<<" full 500 Hz replays and saved drives matched. Peak prop speed "
           <<fastest<<" m/s, maximum center height "<<highest<<" m. Largest transient floor penetration "
           <<-1000*lowest<<" mm at the sphere or rounded rim. Saved bests and backup recovery passed.\n\n";
        for(auto event:{Event::Chain,Event::Kick,Event::Curl,Event::Bowl}){
            demo::prepare(g,int(event));
            for(int k=0;k<9000&&!g.round.done();++k)g.tick({});
            require(g.round.status==Status::Line&&g.arcade.best==prior.best,"Missed braking line");
        }
        g.restart(Mode::Free,Location::Kick,true,25);
        while(!g.round.done()&&g.car.state.tick<17000)g.tick(demo::controls(g));
        require(g.round.status==Status::Short,"Short shot");
        g.restart(Mode::Free,Location::Colors,true);
        while(!g.round.done()&&g.car.state.tick<15000)g.tick({});
        require(g.round.finished()&&g.round.value==0.&&g.arcade.best==prior.best,"Empty lane awarded points");
        for(int i=0;i<count;i++){
            g.setup.road.layout=Fixture::Trackside;
            g.restart(Mode::Free,location(i),true,100);
            for(int k=0;k<2700;++k)g.tick({});
            require(!g.round.active()&&!g.car.state.markers.count,"New collision on previous course");
            require(g.run.verify()==-1&&g.run.save(dir/"old.pgr")&&load->load(dir/"old.pgr"),"Prior layout reload");
            g.setup.road.layout=Fixture::Site;
            g.restart(Mode::Free,location(i),true,200);
            for(int k=0;k<1700;k++){
                g.tick({});
                require(g.round.id==i&&g.car.healthy(),"High speed instability");
            }
            if(i!=int(Event::Colors))require(g.car.state.markers.count,"Tunnelling");
        }
        out<<"All four stop lines rejected an unbraked drive. A short kick and a zero slalom score left the bests untouched. "
             "All six approaches cleared the old empty surface at 100 km/h and completed 200 km/h stress drives on the new one.\n";
        std::cout<<"Six events, 18 medals and "<<exact<<" exact replays\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
