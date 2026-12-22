#include "lane_driver.hpp"
#include "variation.hpp"
#include "lanefloor.hpp"
#include <iostream>
#include <sstream>
#include <fstream>
#include <random>
#include <iomanip>
#include <stdexcept>
using namespace pg;
namespace b=pg::builder;
namespace v=pg::variation;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
using S=Surface;
using Shape=b::Shape;
void profiles(std::ostream& out){
    auto owner=std::make_unique<Car>();
    auto& car=*owner;
    auto& road=car.spec.road;
    auto& l=car.state.soil;
    auto& w=car.state.wheels[0];
    w.load=12000.;w.tire.kPa=260.;w.omega=34.;w.re=.32;
    car.state.body.p={b::begin+7.,b::center};
    int profiles=0,probes=0,ruts=0,banks=0;
    double deepest=0.;
    std::mt19937 prng(679);
    auto sample=[&](){return double(prng())*0x1p-32;};
    for(int id=0;id<int(Shape::Bed);id++)for(int depth=1;depth<=6;depth++)
        for(int side:{-1,0,1})for(auto layer:{S::Snow,S::Mud,S::Gravel}){
            b::Bay bay=b::cap(Shape(id),id?1+int(prng()%10):0,depth,side<0?S::Dry:layer,side>0?S::Ice:layer);
            if(bay.directional()&&prng()%2)bay.level*=-1;
            road.track=b::layout({bay});
            auto firm=v::altered(road.track,v::firmBeds);
            auto& control=firm.bays[0];
            require(road.track.valid()&&firm.valid()&&bay.yields()&&!control.yields()&&
                    control.layerMM()==depth*30&&bay.top()<=road.track.ceiling(),"Layer code or envelope");
            profiles++;
            l={};
            double x=2.+11.*sample();
            for(int i=0;i<190;++i){
                // Place a corner across the boundary, plus a heavy strip
                // well inside the covered half. Reverse lateral shear.
                w.contact={b::begin+x+.27*sin(i*.27),b::center+(side?side:1)*(i%2?.082:.97)};
                w.sideSpeed=6.*cos(.14*i);
                soil::settle(car,spec::tick);
            }
            require(l.valid(road)&&l.highest>0&&l.deepest>0&&l.touched==1,"No pressure or illegal movement");
            auto test=[&](double u,double y){
                V p{b::begin+u,b::center+y};
                double thickness=bay.thickness(u,y);
                double base=soil::onGrid(u,y,[&](int i,int j){return bay.core(i*soil::pitch,j*soil::pitch-b::half);});
                double high=bay.rise(u,y),d=l.depression(p);
                require(thickness>=0.&&thickness<=depth*.03+1.e-12&&abs(high-base-thickness)<1.e-12&&
                        high==control.rise(u,y)&&high<=bay.top()+1.e-12,"Initial core and cover mismatch");
                require(d<=.94*thickness+1.e-12&&d>=-soil::maxBerm*soil::quantum-1.e-12&&
                        l.height(road,p)>=base-1.e-12,"Cut the rock or overfilled a bank");
                if((side&&y*side<=0.)||u==0.||u==b::length||abs(y)==b::half)
                    require(!thickness&&!d,"Displaced a hard side or boundary");
                ++probes;
                if(d>0.){deepest=max(deepest,d/thickness);ruts++;}
                if(d<0.)banks++;
            };
            for(int i=0;i<900;i++){
                test(i<600?x+1.5*sample()-.75:b::length*sample(),i<600?sample()*3.-1.5:b::half*(2.*sample()-1.));
            }
            for(int i=0;i<=soil::cols;i++)for(double y:{-b::half,0.,b::half})test(i*soil::pitch,y);
            for(int j=0;j<=soil::rows;j++)for(double u:{0.,b::length})test(u,j*soil::pitch-b::half);
            road.track=firm;
            require(!l.valid(road),"Accepted worked terrain under a firm control");
        }
    require(profiles==648&&ruts>10000&&banks>5000&&deepest>.4,"Weak layer coverage");
    out<<"## Rigid shapes under loose surfaces\n\n"
       <<profiles<<" combinations of 12 shapes, six thicknesses (30 to 180 mm), three loose materials and three coverage patterns. "
       <<"The tests put a 12 kN tire on each section with alternating shear, once across the centre and once inside the material. "
       <<"Of "<<probes<<" samples, "<<ruts<<" were in tracks and "<<banks<<" on displaced banks. The largest cut was "
       <<deepest*100.<<"% of local depth. No penetration of the core or displacement on the rigid side. All firm controls had the same initial shape.\n\n";
}
void cacheCheck(){
    auto t=b::preset(24).track;
    auto a=b::floorMesh(t);t.bays.front().mirrorSurface();
    auto b=b::floorMesh(t);
    require(a&&b&&b!=a,"Reused a different side of a covered bank");
    V p{pg::builder::begin+8.,pg::builder::center+.85};
    V n;
    p.z=t.bays.front().rise(8.,.85);
    require(abs(b->distance(p,.15,n))<2.e-7&&a->distance(p,.15,n)<-.045,"Incorrect split-side cache geometry");
}
void contact(std::ostream& out,const Car& car){
    auto& road=car.spec.road;
    auto& l=car.state.soil;
    auto mesh=b::floorMesh(road.track);
    double error=0.;
    int cuts=0,ridges=0;
    std::mt19937 prng(4319);
    auto sample=[&](){return double(prng())*0x1p-32;};
    constexpr int checks=58000;
    for(int i=0;i<checks;i++){
        V q{b::begin+(b::end-b::begin)*sample(),b::center+3.6*sample()-1.8};
        if(!(i%5)){q.x=round(q.x*32.)/32.;q.y=round(q.y*32.)/32.;}
        q.z=l.height(road,q);
        V n;
        error=max(error,abs(mesh->distance(q,.08,n,&l)));
        double d=l.depression(q);
        if(d>1.e-4)cuts++;
        if(d< -1.e-4)ridges++;
        if(i%13==0){
            require(mesh->distance(q-.01*Z,.08,n,&l)<0.&&mesh->distance(q+.01*Z,.08,n,&l)>0.&&
                    abs(norm2(n)-1.)<1.e-6&&n.z>0.,"Distance signs and normals");
            require(abs(mesh->distance(q+Z*d,.08,n))<2.e-7,"Immutable body mesh after probing a rut");
        }
    }
    out<<"\n"<<checks<<" points across all eight sections after the second Split slope drive, including "<<cuts
       <<" in ruts and "<<ridges<<" on banks. Maximum distance from the tire surface to the independent body collider "
       <<error*1.e6<<" µm. Tests 10 mm above and below the surface agreed on the inside and outside.\n";
    require(error<2.e-7&&cuts>1900&&ridges>550,"Body and tire surfaces disagree");
}
void passage(std::ostream& out,Game& g,int id,int lap,bool first){
    for(int i=0;i<38700;++i){
        g.tick(b::demo::controls(g,id));
        if(g.passage.done()||g.passage.stopped())break;
    }
    auto& l=g.car.state.soil;
    auto& m=g.passage;
    auto& a=m.total;
    require(l.valid(g.car.spec.road)&&l.touched&&g.car.healthy()&&g.loc==Location::Custom,"Invalid drive state");
    if(first)out<<"| Test | Pass | End | Rear axle m | Time s | One up s | Two up s | Peak kN | Damage % | Rut mm | Packed L | Hash |\n"
                <<"|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    out<<"| "<<b::recipes[id].name<<" | "<<lap<<" | "<<(m.state==b::Pass::Completed?"Clear":m.stopped()?"Stop":"Other")
       <<" | "<<g.car.frame().p.x-b::begin<<" | "<<a.ticks*spec::tick<<" | "<<a.light*spec::tick
       <<" | "<<a.two*spec::tick<<" | "<<a.peak*.001<<" | "<<100.*g.car.damage()<<" | "<<1000.*l.deepest*soil::quantum
       <<" | "<<l.settledLitres()<<" | "<<g.car.hash()<<" |"<<std::endl;
}
void reload(std::ostream& out,Game& g,const fs::path& dir,uint64_t launch){
    auto path=dir/"grade.pgr";
    auto copy=std::make_unique<Recording>();
    auto a=std::make_unique<Car>(),b=std::make_unique<Car>();
    require(g.run.save(path)&&copy->load(path),"Save and reload covered ground");
    copy->seek(*a,0);
    require(a->hash()==launch,"Initial tracks changed");
    copy->seek(*a,copy->size());
    require(a->hash()==g.car.hash()&&a->state.soil==g.car.state.soil,"Final tracks changed");
    int n=0;
    for(int i=5;i<copy->size();i+=193){
        copy->seek(*a,i);g.run.seek(*b,i);
        require(a->hash()==b->hash()&&a->state.soil==b->state.soil,"Track mismatch in replay");n++;
    }
    out<<"\nMatched launch, finish and "<<n<<" intermediate states on a second pass after reloading the saved drive.\n";
}
void comparison(std::ostream& out,Game& g,bool worked){
    v::Source s;s.read(g.run,g.label());
    int kind=worked?v::freshGround:v::firmBeds;
    require(s.worked==worked&&s.different(v::LaneShape,kind),"Comparison missing");
    auto original=g.car.hash();
    auto output=std::make_unique<Recording>();
    v::StudyResult result;
    library::Progress progress;
    require(v::run(s,{v::LaneShape,double(kind)},g.run,*output,result,progress)==v::Status::Ready,"Controlled replay failed");
    auto c=std::make_unique<Car>();
    output->seek(*c,output->size());
    auto& bed=c->state.soil;
    require(!output->initial().soil.pressed&&bed.valid(c->spec.road)&&bool(bed.pressed)==worked,"Invalid material state");
    require(result.original==original&&g.car.hash()==original&&g.run.size()==output->size(),"Changed source recording");
    for(int i=0;i<g.run.size();i++)require(g.run.applied(i)==output->applied(i),"Changed commands");
    out<<"\nReplayed all "<<g.run.size()<<" commands with "<<(worked?"fresh material":"a firm layer of the same initial shape")
       <<". Deepest rut "<<bed.deepest*soil::quantum*1000.<<" mm, final separation "<<result.separation<<" m.\n";
    require(result.separation>.1,"No effect from replacement");
}
void drives(std::ostream& out,const fs::path& dir){
    out<<"## Split slope\n\nRaised suspension and Road tires, targeting 25 km/h. Each pass gets a fresh car and follows "
       <<"the centreline under speed and steering control. Tire lift is time below 60 N on at least one or two wheels. "
       <<"Packed volume is the net reduction across the entire lane since it was cleared. These are game estimates.\n\n";
    auto game=std::make_unique<Game>();auto& g=*game;
    auto plan=b::preset(24);
    b::demo::stage(g,plan);
    auto hash=g.car.hash();
    passage(out,g,24,1,true);
    std::ostringstream control;
    comparison(control,g,false);
    auto old=std::make_unique<soil::Bed>(g.car.state.soil);
    old->tires={};
    require(g.passage.state==b::Pass::Completed&&old->touched==255&&old->deepest>5000,"Missed a coated section");
    require(g.repeatBed(0)&&*old==g.car.state.soil,"Repeat on worked ground");
    auto launch=g.car.hash();
    passage(out,g,24,2,false);
    require(g.passage.state==b::Pass::Completed&&g.car.state.soil.settledLitres()>old->settledLitres(),"No extra compression");
    contact(out,g.car);
    reload(out,g,dir,launch);
    comparison(out,g,true);
    g.reset();
    require(g.car.hash()==hash&&!g.car.state.soil.touched,"Reset did not rebuild the fresh surface");
    out<<control.str();
}
// Optional long drive. Run the same 14 km/h controller on six car
// settings and three lines. A new lane or vehicle never inherits a bed.
void hill(std::ostream& out,const fs::path& dir){
    out<<"# A line through the mud\n\n"
       <<"A virtual driver holds 14 km/h where it can and steers toward the starting offset. "
       <<"The speed control responds to pitch. The feedback law stays the same on every pass, so the exact pedal and steering traces vary. "
       <<"Raised suspension, both motors, standard tread, clear sky and direct steering. The centre of the rear axle reaches 138 m after the 128 m course and the 10 m runout. "
       <<"Positive offsets mean left. The second pass starts a fresh car in the tracks of the first. "
       <<"Stopped means the instrument saw 450 ms near standstill. A player can back up and try again. "
       <<"Each completed drive was saved and reloaded to verify the final car and soil state.\n\n"
       <<"| Tires | Limited slip | TC | Start cm | Pass | Result | Distance m | Peak tire kN | Damage % | Lift s | Two up s | Rut mm | Hash |\n"
       <<"|---|---|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|\n";
    auto game=std::make_unique<Game>();auto& g=*game;
    int clear=0;
    for(int k=0;k<6;k++)for(int cm:{0,65,-65}){
        if(k<4&&cm)continue;
        bool trail=k>=2,lsd=(k&1)==1,tc=k<4;
        g.setup.load.tires=TireSet::all(trail?Compound::Trail:Compound::Road);
        g.setup.load.drive.set(lsd?Clutches::Both:Clutches::Open);
        auto p=b::preset(23);p.cm=cm;
        b::demo::stage(g,p);
        if(!tc)g.flags|=Controls::NoTC;
        for(int lap=1;lap<=2;lap++){
            if(lap==2)require(g.repeatBed(cm)&&g.run.initial().soil.touched,"Missing mud on second pass");
            for(int i=0;i<38700;++i){
                auto u=b::demo::controls(g,23);
                u.steer=clamp(u.steer+.19*.01*cm,-.5,.5);
                g.tick(u);
                if(g.passage.done()||g.passage.stopped())break;
            }
            bool finished=g.passage.state==b::Pass::Completed;
            auto& m=g.passage.total;auto& layer=g.car.state.soil;
            auto hash=g.car.hash();
            require(layer.valid(g.car.spec.road)&&g.car.healthy()&&layer.touched,"Unhealthy mud run");
            if(k==5&&lap==1)require(finished==(cm<=0),"Lost the reference mud line");
            if(finished){
                fs::path file=dir/(std::to_string(k)+"-"+std::to_string(cm)+"-"+std::to_string(lap)+".pgr");
                auto copy=std::make_unique<Recording>();auto car=std::make_unique<Car>();
                require(g.run.save(file)&&copy->load(file),"Save and reload mud");
                copy->seek(*car,copy->size());
                require(hash==car->hash()&&car->state.soil==layer,"Mud recording diverged");
                clear++;
            }
            out<<"| "<<(trail?"Trail":"Road")<<" | "<<(lsd?"Both":"Open")<<" | "<<(tc?"On":"Off")<<" | "<<cm<<" | "<<lap
               <<" | "<<(finished?"Clear":g.passage.stopped()?"Stop":"Other")<<" | "<<g.car.frame().p.x-b::begin
               <<" | "<<m.peak*.001<<" | "<<100.*g.car.damage()<<" | "<<m.light*spec::tick<<" | "<<m.two*spec::tick
               <<" | "<<layer.deepest*soil::quantum*1000.<<" | "<<hash<<" |"<<std::endl;
        }
    }
    out<<"\n"<<clear<<" finishes matched after reopening the drive. PASS\n";
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/cover";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        if(argc==3&&std::string_view(argv[2])=="--climb"){hill(out,dir);return out?0:1;}
        out<<"# Loose ground on obstacles\n\n";
        profiles(out);cacheCheck();drives(out,dir);
        out<<"\nPASS\n";
        if(!out)throw std::runtime_error("Report write");
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
