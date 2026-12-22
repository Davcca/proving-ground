#include "launch.hpp"
#include <bit>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
namespace fs=std::filesystem;
namespace {
std::vector<Launch> cases(){
    std::vector<Launch> v;
    for(int j=0;j<Launch::panelTrials;j++)v.push_back(Launch::panelTrial(j));
    for(auto k:{ImpactCase::Side,ImpactCase::HeadOn,ImpactCase::Wall,ImpactCase::Corner,ImpactCase::Rear,
                ImpactCase::Passenger,ImpactCase::MPDB,ImpactCase::AE})
        v.push_back({k,k==ImpactCase::Side||k==ImpactCase::Passenger?32.:50.});
    for(double speed:{15.,24.,32.,50.,78.,97.}){
        for(int j=1;j<=4;j++)for(double aim:{-.32,-.13,0.,.132}){
            if(!panelSide(Panel(j))||(panelSide(Panel(j))<0&&aim!=0.))continue;
            auto t=Launch::catchDoor(Panel(j),speed);t.offset=aim;v.push_back(t);
        }
        for(auto kind:{ImpactCase::HeadOn,ImpactCase::Rear,ImpactCase::Side})
            for(double aim:{0.,.365,.708,.895,-.822})v.push_back({kind,speed,aim});
        for(auto kind:{ImpactCase::Wall,ImpactCase::Corner,ImpactCase::MPDB,ImpactCase::AE})v.push_back({kind,speed});
    }
    return v;
}
struct Reading {
    double work=0.,time=0.,growth=0.,stretch=0.,apart=0.,first=0.,low=0.,rest=0.,error=0.,jump=0.;
    int link=-1;
    V center{},speed{};
    bool moving=false,free=false;
};
double energy(const Car& c){
    auto m=c.metrics();
    return m.kinetic+m.spin+m.potential+c.state.trolley.kinetic()-c.state.roadWork;
}
struct Survey {
    const FrameDef& d=frameDef();
    std::array<std::vector<int>,panelCount> edges{};
    std::vector<double> base;
    int tested=0,active=0,count=0,late=0,free=0,slept=0,torn=0,invalid=0;
    int worst=-1;
    double increase=0.,excess=0.,floor=0.,hover=0.,deviation=0.;
    Survey(){
        base.resize(d.links.size());
        for(size_t k=0;k<d.links.size();++k){
            auto& e=d.links[k];auto id=d.part[e.a];
            if(id!=Panel::Shell&&d.part[e.b]==id)edges[int(id)].push_back(int(k));
        }
    }
    void run(Car& car,int index,const Launch& test,std::ostream& out){
        test.position(car);
        auto& f=car.state.shell.impactFrame;
        double e=energy(car),peak=0.;
        auto kg=car.metrics().mass;
        bool valid=true;
        std::array<Reading,panelCount> rows{};
        for(int k=0;k<1400;k++){
            car.step(Launch::neutral);
            double t=car.state.clock;
            peak=max(peak,energy(car)-e);
            if(!car.healthy()||!validPanels(f,false)||car.massMask!=f.moving||
               abs(car.metrics().mass-kg)>1.e-7||abs(t-(k+1)*spec::tick)>1.e-8){valid=false;break;}
            for(uint32_t bits=f.moving;bits;bits&=bits-1){
                int id=std::countr_zero(bits);
                auto& p=f.parts[id];auto& row=rows[id];
                if(row.free&&p.free){
                    // Trapezoidal velocity integration. Includes both position
                    // correction and real changes of speed within the tick.
                    V dx=p.pose.p-row.center-(p.v+row.speed)*(.5*spec::tick);
                    row.jump=max(row.jump,norm(dx));
                }
                row.free=p.free>0.;row.center=p.pose.p;row.speed=p.v;
                if(!row.rest){
                    double bottom=1.e6;
                    for(auto& q:d.parts[id].outline)if(f.shed[q.nodes[0]]==ImpactFrame::independent){
                        V x=q.position(f);
                        if(id==int(Panel::Hood))x.z+=HoodPoint(q.at).position(f);
                        V world=p.pose*(x-p.center);
                        bottom=min(bottom,world.z-.0075-elevation(car.spec.road,world));
                    }
                    row.low=min(row.low,bottom);
                    if(p.settled){row.rest=p.settled;row.error=bottom;}
                }
                // Independent links change set only when contact work is added.
                if(row.moving&&row.work==p.work)continue;
                for(int l:edges[id]){
                    auto& link=d.links[l];int i=link.a,j=link.b;
                    if(f.shed[i]!=ImpactFrame::independent||f.shed[j]!=ImpactFrame::independent)continue;
                    V a=d.patch[i].at,b=d.patch[j].at;
                    double len=norm((b+V(f.point[j].displacement))-(a+V(f.point[i].displacement)));
                    double added=len-norm(b-a);
                    if(!row.moving)base[l]=len;
                    if(f.failure[l]==255){row.apart=max(row.apart,len-base[l]);continue;}
                    if(!row.moving)row.first=max(row.first,added);
                    double rise=len-base[l];
                    if(rise>row.growth){row.growth=rise;row.time=t;row.link=l;}
                    row.stretch=max(row.stretch,added);
                }
                row.moving=true;row.work=p.work;
            }
        }
        valid=valid&&validFrame(f,true);
        tested++;active+=bool(f.moving);
        if(!valid||peak>5.){invalid++;std::cerr<<"Check launch "<<index<<" valid "<<valid<<" rise "<<peak<<"\n";}
        excess=max(excess,peak);
        for(int i=1;i<panelCount;i++)if(auto& p=f.parts[i];p.moving){
            auto& r=rows[i];
            ++count;free+=bool(p.free);slept+=bool(p.settled);
            torn+=r.apart>.06;late+=r.growth>.060;
            floor=min(floor,r.low);hover=max(hover,abs(r.error));deviation=max(deviation,r.jump);
            if(r.growth>increase){increase=r.growth;worst=index;}
            out<<index<<','<<int(test.kind)<<','<<int(test.ajar)<<','<<test.kmh<<','<<test.offset<<','
               <<i<<','<<p.moving<<','<<p.free<<','<<p.onGround<<','<<p.settled<<','<<p.work<<','<<p.sliding
               <<','<<std::popcount(p.pinned)<<','<<r.link<<','<<r.time<<','<<1000*r.first<<','<<1000*r.stretch
               <<','<<1000*r.growth<<','<<1000*r.apart<<','<<1000*r.low<<','<<1000*r.error<<','<<1000*r.jump
               <<','<<peak<<','<<int(valid)<<"\n";
        }
    }
    bool write(std::ostream& out)const{
        bool ok=invalid==0&&increase<.060&&floor>-.015&&hover<.005&&deviation<.013&&free&&slept;
        out<<std::fixed<<std::setprecision(2)<<"# Secondary impacts on moving panels\n\n"
           <<tested<<" simulated launches of 2.8 seconds each. One or more panels moved separately in "<<active
           <<" launches, giving "<<count<<" assembly records. "<<free<<" came completely off. "
           <<slept<<" reached rest before the end of the observation.\n\n"
           <<"|Measurement|Largest value|\n|---|---:|\n"
           <<"|Additional length of an unbroken link after transfer|"<<increase*1000<<" mm in launch "<<worst<<"|\n"
           <<"|Depth of a moving outline below the road|"<<-floor*1000<<" mm|\n"
           <<"|Absolute road clearance at first rest|"<<hover*1000<<" mm|\n"
           <<"|Position change beyond the mean endpoint velocity in 2 ms|"<<deviation*1000<<" mm|\n"
           <<"|Mechanical energy above launch value|"<<excess<<" J|\n\n"
           <<"Each reading compares neighbours in the material frame, so tumbling and translation do not count as stretching. "
           <<"The baseline for each pair is its measured separation on the first independent tick. Existing folds can unfold. "
           <<"There were "<<late<<" assemblies with more than 60 mm additional separation across intact links and "
           <<torn<<" across links that had already torn. Broken links can open freely.\n\n"
           <<"The floor check uses the collision outline including its 7.5 mm skin. The position check includes sudden "
           <<"velocity changes within a tick. Mechanical energy is rigid vehicle, wheel and panel motion, gravity and "
           <<"any moving barrier, less external work from the moving pole-test platform. The check compares with the launch "
           <<"value and excludes internal spring energy. "
           <<"The checks sample every 2 ms. They do not measure rendered triangles, occupant loads or real fastener strength.\n\n"
           <<"Guards require finite state, unchanged mass, the expected clock and at most 5 J above launch. "
           <<"Geometric limits in table order are 60, 15, 5 and 13 mm. "<<invalid<<" launches failed the state or energy checks.\n\n"
           <<(ok?"PASS":"FAIL")<<"\n";
        return ok;
    }
};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/secondary";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md"),csv(dir/"secondary-impacts.csv");
    csv<<"launch,fixture,open_panel,kmh,offset_m,assembly,moving_s,free_s,road_s,rest_s,contact_J,slide_J,pins,"
          "link,peak_s,initial_extension_mm,peak_extension_mm,added_mm,torn_added_mm,low_mm,rest_gap_mm,"
          "position_error_mm,peak_energy_rise_J,valid\n"<<std::fixed<<std::setprecision(5);
    auto car=std::make_unique<Car>();auto tests=cases();
    Survey s;
    if(argc>2&&std::string_view(argv[2])=="--sweep"){
        for(int j=0;j<int(tests.size());j++){
            s.run(*car,j,tests[j],csv);
            if((j+1)%16==0){csv.flush();std::cerr<<j+1<<"/"<<tests.size()<<"\n";}
        }
    }else{
        // A central rear wrap, raised lid, fast door strikes, a second
        // hit on a crushed deck and the moving side barrier.
        for(int k:{6,9,134,150,162,168})s.run(*car,k,tests.at(k),csv);
    }
    bool ok=s.write(out);out.flush();csv.flush();
    return !ok||!out||!csv;
}
