#pragma once
#include "variation.hpp"
#include "lanefloor.hpp"
#include <random>
#include <fstream>

namespace softtest {
using namespace pg;
namespace v=pg::variation;
namespace b=pg::builder;
using S=Surface;
using namespace pg::soil;
inline void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}

inline void contactTest(std::ostream& out,const Car& car){
    const auto& road=car.spec.road;
    auto mesh=b::floorMesh(road.track);
    auto& l=car.state.soil;
    std::mt19937 prng(622426);
    auto sample=[&](){return double(prng())*0x1p-32;};
    double err=0.,below=0.,above=0.;
    int cuts=0,ridges=0;
    for(int i=0;i<50000;i++){
        V q{b::begin+3*b::length*sample(),b::center+3.*sample()-1.5};
        q.z=l.height(road,q);
        V n;
        err=max(err,abs(mesh->distance(q,.075,n,&l)));
        double d=l.depression(q);
        if(d>1.e-4)cuts++;
        if(d< -1.e-4)ridges++;
        if(i%11==0){
            double h=.010;
            double low=mesh->distance(q-Z*h,.075,n,&l);
            double high=mesh->distance(q+Z*h,.075,n,&l);
            check(low<0.&&high>0.&&abs(norm2(n)-1.)<1.e-6&&n.z>0.,"Distance signs and normals");
            below=min(below,low);
            above=max(above,high);
            V fresh=q+Z*d;
            check(abs(mesh->distance(fresh,.075,n))<2.e-7,"Immutable body mesh after probing a rut");
        }
    }
    out<<"\n## Contact and replay consistency\n\n"
       <<"At 50,000 samples across the first three trays, "<<cuts<<" were inside ruts and "
       <<ridges<<" were on raised banks. The largest distance from the tire surface to the independent body collider was "
       <<err*1.e6<<" µm. Probes 10 mm below and above the surface had opposite signs. The underlying fresh mesh stayed unchanged.\n";
    check(err<2.e-7&&cuts>3000&&ridges>1500&&below<-.009&&above>.009,"Car contact mesh mismatch");
}
inline void edgeCheck(std::ostream& out){
    auto owner=std::make_unique<Car>();
    auto& car=*owner;
    V pivot{b::begin+7.,b::center};
    auto& w=car.state.wheels[0];
    w.load=7200.;w.tire.kPa=260.;w.omega=34.;w.re=.32;
    car.state.body.p=pivot;
    auto& bed=car.state.soil;
    int checked=0;
    for(S m:{S::Snow,S::Mud,S::Gravel})for(int sign:{-1,1}){
        bed={};
        car.spec.road.track=sign<0?demo::sample(S::Dry,m).track:demo::sample(m,S::Dry).track;
        for(int i=0;i<300;i++){
            // Keep the patch astride the material boundary and give it
            // both signs of lateral shear to test the berm deposit too.
            w.contact=pivot+V{2.*sin(.027*i),sign*.067};
            w.sideSpeed=4.*cos(.027*i);
            soil::settle(car,spec::tick);
        }
        check(bed.valid(car.spec.road)&&bed.highest>0&&bed.deepest>0,"Split material untouched");
        for(int j=0;j<=32;j++)for(int x=0;x<=900;x++){
            V pt=pivot+V{(x-450)*.006,-sign*j*.024};
            check(bed.depression(pt)==0.,"Hard edge sank or collected berm");
            checked++;
        }
    }
    out<<"\n"<<checked<<" points on the firm side stayed fixed while a loaded, spinning tire straddled asphalt and each loose material in both directions.\n";
}
inline void reject(const Car& source){
    auto test=std::make_unique<Car>(source);
    auto& layer=test->state.soil;
    check(Recording::acceptable(*test),"Valid bed should be readable");
    auto fail=[&](auto& member,auto value){
        auto old=member;
        member=value;
        check(!Recording::acceptable(*test),"Malformed bed accepted");
        member=old;
    };
    fail(layer.touched,0u);
    fail(layer.touched,256u);
    fail(layer.tiles[0].cells[0],32000);
    fail(layer.highest,4001);
    fail(layer.deepest,0);
    fail(layer.tires[1].loss,NAN);
    fail(layer.tires[1].packing,-.25f);
    fail(layer.moved,layer.pressed+1);
    fail(layer.pressed,layer.pressed+1);
    fail(test->spec.road.track.bays[0].shape,b::Shape::Firm);
    check(Recording::acceptable(*test),"Restore valid bed");
}
inline void compare(std::ostream& out,Game& g,v::Factor f,double value,const char* label){
    v::Source s;s.read(g.run,g.label());
    auto trial=std::make_unique<Recording>();
    v::StudyResult result;
    library::Progress progress;
    const auto before=g.car.hash();
    const auto& initial=g.run.initial();
    bool worked=initial.soil.touched;
    check(s.soft&&s.fresh&&s.worked==worked&&s.available(v::LaneShape)&&s.different(f,value),"Lane variable missing");
    check(s.suggested(v::LaneShape)==(worked?v::freshGround:v::firmBeds),"Wrong surface suggestion");
    check(!s.different(v::LaneShape,worked?v::firmBeds:v::freshGround),"Invalid comparison offered");
    check(v::run(s,{f,value},g.run,*trial,result,progress)==v::Status::Ready,"Paired soft drive");
    check(result.original==before&&g.car.hash()==before&&result.focus.difference>0.,"Unchanged original");
    check(result.modified!=before&&result.separation>.01,"No physical difference");
    auto car=std::make_unique<Car>();
    trial->seek(*car,trial->size());
    check(car->hash()==result.modified,"Variant lost its final state");
    g.run.seek(*car,0);
    if(f==v::LaneShape){
        if(value==v::freshGround)car->state.soil={};
        else for(auto& q:car->spec.road.track.bays)if(q.shape==b::Shape::Bed)q.shape=b::Shape::Firm;
        check(!trial->initial().soil.touched,"Ground not cleared");
    }else{
        check(worked&&trial->initial().soil==initial.soil,"Changed launch lost tracks");
        auto m=approachLine::approach(Location::Custom,f==v::LineOffset?int(value):0);
        if(f==v::Pressure)car->spec.coldKPa=value;
        car->place(m.p,m.yaw,s.start.flying);
        car->state.soil=initial.soil;
    }
    for(int i=0;i<g.run.size();i++){
        auto a=g.run.applied(i);
        check(trial->applied(i)==a,"Changed a driver input");
        car->step(a);
    }
    check(car->hash()==result.modified&&car->state.soil.valid(car->spec.road),"New run differs from manual drive");
    auto& a=result.a;auto& m=result.b;
    out<<"| "<<label<<" | "<<g.run.size()<<" | "<<1000.*a.meanDepth(0)<<" | "<<1000.*m.meanDepth(0)
       <<" | "<<a.path<<" | "<<m.path<<" | "<<a.exit<<" | "<<m.exit<<" | "<<result.separation<<" |\n";
}
inline void replayCheck(std::ostream& out,Game& g,const fs::path& dir){
    b::demo::stage(g,demo::sample(S::Snow,S::Snow));
    demo::run(g,24);
    contactTest(out,g.car);
    reject(g.car);
    out<<"\nTen invalid state changes were rejected. The following comparisons reuse every original input and compare the result with a separate full drive using the changed setup. The first pair starts on fresh snow, the rest in existing ruts.\n\n"
       <<"| Change | Steps | Front before (mm) | Front after (mm) | Distance A (m) | Distance B (m) | End A (km/h) | End B (km/h) | Max difference (m) |\n"
       <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|\n";
    compare(out,g,v::LaneShape,v::firmBeds,"Firm beds");
    check(g.repeatBed()&&g.run.initial().soil.touched,"Retain first pass");
    demo::run(g,24);
    compare(out,g,v::LaneShape,v::freshGround,"Fresh ground");
    compare(out,g,v::Pressure,225,"225 kPa");
    compare(out,g,v::LineOffset,40,"40 cm to the left");
    auto& r=g.run;
    check(r.hasRuts()&&!r.hasDecks(),"Independent instruments");
    auto clip=std::make_unique<Recording>();
    auto cold=std::make_unique<Recording>();
    auto car=std::make_unique<Car>();
    r.window(4.5,8.,*clip);
    auto file=dir/"worked.pgr";
    check(clip->save(file)&&cold->load(file)&&cold->hasRuts(),"Save clip");
    check(cold->writeCSV(dir/"ground.csv")&&cold->writeChannels(dir/"ruts.csv",telemetry::Rut,0,cold->size()),"Export bed data");
    std::ifstream csv(dir/"ground.csv");
    std::string line;std::getline(csv,line);
    check(line.find("_rut_mm")!=std::string::npos&&line.find("bank_mm,settled_L")!=std::string::npos,"Missing soil columns");
    check(cold->initial().soil.touched&&clip->offset()>0,"Clip should retain ruts");
    cold->seek(*car,0);
    for(int i=0;i<=cold->size();i++){
        auto solved=telemetry::measure(car->state);
        for(auto id:{telemetry::Rut,telemetry::Packing,telemetry::Rolling}){
            check(solved[id]==cold->channels(i,id)&&solved[id]==r.channels(i+clip->offset(),id),"Channel data on disk");
        }
        if(i<cold->size())cold->play(*car,i);
    }
    int total=r.size(),k=total/2;
    auto live=g.car.hash();
    r.seek(*car,k);
    auto copy=r.fileSnapshot();
    g.review(true);
    g.seek(k);g.resumeFromHere();
    check(g.run.initial().soil==car->state.soil&&g.car.hash()==car->hash(),"Takeover changed state");
    for(int i=k;i<total;i++)g.advance(copy->applied(i));
    check(g.car.hash()==live&&g.run.initial().soil.touched,"Drive remaining commands after takeover");
    out<<"\nAll twelve ground channels matched for "<<cold->size()+1<<" samples in a reloaded clip. Taking over at step "
       <<k<<" and applying the remaining "<<total-k<<" commands reached the same final car and ground state.\n";
}
}
