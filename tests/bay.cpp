#include "bay.hpp"
#include "clearance.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
using namespace pg;
using namespace pg::art;
using namespace clearance;
namespace {
void print(std::ostream& out,V q){out<<q.x<<','<<q.y<<','<<q.z;}
struct Distance {
    double least=1;
    double angle=0;
    V moving{},fixed{};
    size_t probes=0;
    void observe(const Closest& result, double radius, double radians){
        ++probes;
        if(result.distance()-radius<least){
            least=result.distance()-radius;angle=radians;
            moving=result.moving;fixed=result.fixed;
        }
    }
    void report(std::ostream& out,const char* name)const{
        out<<"| "<<name<<" | "<<probes<<" | "<<1000*least<<" | "<<angle/deg<<" | ";
        print(out,moving*1000);out<<" | ";print(out,fixed*1000);out<<" |\n";
    }
};
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/clearance";
    fs::create_directories(dir);
    auto car=makeCar("assets");
    clearance::Surface lid,screen,cowl,tub,fender;
    lid.collect(car.shell,[](auto& v,Triangle){return v.weights==1&&(int(v.kind)==Body||int(v.kind)==Interior);});
    screen.collect(car.windows,[](auto& v,Triangle){return v.weights==5;});
    cowl.collect(car.shell,[](auto& v,Triangle t){return !v.weights&&int(v.kind)==Trim&&t.center().x>2.25&&t.center().z>.777;});
    tub.collect(car.shell,[](auto& v,Triangle){return v.weights==12&&int(v.kind)==Interior;});
    fender.collect(car.shell,[](auto& v,Triangle t){return (!v.weights||v.weights==2)&&int(v.kind)==Body&&t.center().x>2.26;});
    for(auto g:{&lid,&screen,&cowl,&tub,&fender}){
        if(g->triangles.size()<60)return 2;
        g->build();
    }
    Distance wind,wiper,liner,wing,sleeveGap,tubGap;
    double lowest=9,highest=-9,prev=0;
    bool ok=true;
    std::ofstream csv(dir/"sweep.csv");
    csv<<"angle_deg,strut_mm,screen_mm,cowl_mm,tub_mm,paint_mm,strut_lid_mm,strut_tub_mm\n";
    constexpr int steps=68;
    for(int i=0;i<=steps;i++){
        double t=bay::openAngle*i/steps;
        Pose pivot=bonnetPose(t);
        Closest a,b,c,d;
        for(auto& local:lid.triangles){
            auto tri=local.world(pivot);
            screen.test(a,tri);cowl.test(b,tri);tub.test(c,tri);fender.test(d,tri);
        }
        wind.observe(a,0,t);wiper.observe(b,0,t);liner.observe(c,0,t);wing.observe(d,0,t);
        double h=1,y=1;
        for(int s:{1,-1}){
            V top=pivot*bay::upper(s),base=bay::lower(s),dir=unit(base-top);
            double length=norm(top-base);
            ok&=norm(pivot*bay::hinge(s)-bay::hinge(s))<1.e-11&&length>=prev-1.e-10;
            prev=length;
            highest=max(highest,length);lowest=min(lowest,length);
            for(int j:{0,1}){
                V p=top+dir*(j?.375:.012),q=top+dir*(j?length-.016:.375);
                double r=j?.0042:.00885;
                Closest x,z;
                lid.test(x,pivot.local(p),pivot.local(q));
                tub.test(z,p,q);
                sleeveGap.observe(x,r,t);
                tubGap.observe(z,r,t);
                h=min(h,x.distance()-r);y=min(y,z.distance()-r);
            }
        }
        csv<<t/deg<<','<<prev*1000<<','<<1000*a.distance()<<','<<1000*b.distance()<<','<<1000*c.distance()
           <<','<<1000*d.distance()<<','<<h*1000<<','<<y*1000<<'\n';
    }
    std::ofstream file(dir/"report.md");
    for(std::ostream* dst:{static_cast<std::ostream*>(&file),&std::cout}){
        auto& out=*dst;
        out<<std::fixed<<std::setprecision(3);
        out<<"# Bonnet sweep\n\n"<<steps+1<<" angles from shut to "<<bay::openAngle/deg
           <<" degrees. The ball spacing changes from "<<1000*lowest<<" to "<<1000*highest<<" mm.\n\n";
        out<<"| Pair | Checks | Minimum mm | Angle ° | Moving part xyz mm | Opposite xyz mm |\n"
              "|---|---:|---:|---:|---|---|\n";
        wind.report(out,"Windshield");wiper.report(out,"Wiper and cowl trim");
        liner.report(out,"Tub");wing.report(out,"Fender and bumper");
        sleeveGap.report(out,"Strut to lid");tubGap.report(out,"Strut to liner");
        out<<"\nTriangle distances include edge intersections. Both gas springs are checked as "
            "stepped capsules between the eyes and measured in the opposite part’s coordinates.\n";
    }
    return !(ok&&lowest>.440&&highest<.702&&wind.least>.018&&wiper.least>.009&&liner.least>.003&&
             wing.least>.002&&sleeveGap.least>.002&&tubGap.least>.0015);
}
