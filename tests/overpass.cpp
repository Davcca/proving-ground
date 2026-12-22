#include "game.hpp"
#include "panels.hpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace pg;
namespace {
void require(bool ok,std::string what){if(!ok)throw std::runtime_error(what);}
struct DeckLaunch {
    const char* name;
    V start,velocity,point,normal;
    double yaw;
};
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/overpass";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        auto& wall=arch::sections()[90];auto& crown=arch::sections()[180];
        auto& pillar=site().objects[site().archFirst+24];
        auto left=wall.point(-arch::half,-arch::depth*.5);
        auto cap=crown.point(0.,-arch::depth);
        auto k=pillar.center.flat()+Z*.59-Y*pillar.half.y;
        DeckLaunch entries[]={
            {"Inside of wall",wall.at-X*7.,X*20.,wall.at,-X,0.},
            {"Exposed edge",left-Y*6.5,Y*15.,left,-Y,.5*pi},
            {"Roof to underside",crown.at-Z*2.7,Z*11.,crown.at,-Z,0.},
            {"Onto back of crown",cap+Z*2.1,-Z*12.,cap,Z,0.},
            {"Support column",k-Y*9.,Y*17.,k,-Y,.5*pi}
        };
        auto car=std::make_unique<Car>();
        auto& c=*car;
        auto& a=c.state;
        Controls u;u.gear=0;
        out<<"# Contact on High Loop\n\nThese are deliberately placed engineering fixtures. "
               "The shells, suspension, tires, loose wheels and panels use their driving solvers. "
               "A positive center margin keeps the sprung center of mass on its original side of the impact plane. "
               "This checks for complete passage through an obstacle. A positive margin permits local mesh penetration.\n\n"
               "| Fixture | Closing speed in m/s | Peak shell force in kN | Wheel peak in kN | Minimum center margin in m | Crush work in kJ | Drive cut |\n"
               "|---|---:|---:|---:|---:|---:|---:|\n";
        for(auto& test:entries){
            c.place({1300.,450.},test.yaw,0.);
            a.body.p=test.start;a.v=test.velocity;
            double shell=0.,tire=0.,margin=99.,least=100.;
            for(int j=0;j<390;j++){
                c.step(u);
                require(c.healthy(),std::string("Unstable ")+test.name);
                for(auto& w:a.wheels)tire=max(tire,w.load);
                shell=max(shell,a.shell.contact);
                margin=min(margin,dot(a.body.p-test.point,test.normal));
                least=min(least,-dot(a.v,test.normal));
            }
            out<<"| "<<test.name<<" | "<<norm(test.velocity)<<" | "<<shell*.001<<" | "<<tire*.001
               <<" | "<<margin<<" | "<<a.shell.crushWork*.001<<" | "<<(a.ev.cut?"yes":"no")<<" |\n";out.flush();
            require(max(shell,tire)>4500.&&margin>.04&&least<norm(test.velocity)*.35,test.name);
        }
        out<<"\n## Loose components\n\n";
        for(int i:{90,180,270}){
            auto& at=arch::sections()[i];
            c.place({125.,1054.},0.);
            releaseWheel(c,0);
            auto& w=a.wheels[0];
            w.freePos=at.point(0.,1.30);w.freeAxis=Y;w.freeFront=at.along;w.tumble={};
            w.omega=0.;w.freeVel=at.up*-7.;
            BodyLoad b{};
            double margin=5.,after=-99.;
            for(int j=0;j<240;j++){
                freeWheel(c,0,b,.001);
                arch::SurfacePoint q;
                if(arch::query(w.freePos,2.,q))margin=min(margin,q.height);
                after=max(after,dot(w.freeVel,at.up));
            }
            out<<"- At "<<i<<" degrees, the released wheel center stayed at least "<<margin
               <<" m from the deck and rebounded at "<<after<<" m/s.\n";out.flush();
            require(margin>.19&&margin<.34&&after>.25,"Separated wheel missed deck");
        }
        c.place({100.,1050.},0.);
        a.clock=1.;
        auto id=Panel::Hood;
        require(unlatch(c,id),"Release hood");
        parts::snap(a,id,0);parts::snap(a,id,1);
        auto& panel=a.shell.impactFrame.parts[int(id)];
        require(panel.free&&!panel.pinned,"Unpinned component");
        panel.pose={cap+Z*1.65,{}};
        panel.v=-Z*6.;panel.momentum={};
        double margin=100.,speed=-99.;
        for(int j=0;j<600;j++){
            a.clock+=.001;advancePanels(c,.001);
            speed=max(speed,panel.v.z);margin=min(margin,panel.pose.p.z-cap.z);
        }
        out<<"- A free hood dropped on the outside of the crown reached a minimum center height of "
           <<margin<<" m above the surface. Peak upward speed was "<<speed<<" m/s.\n";out.flush();
        require(margin>0.&&margin<.6&&speed>-.1,"Separated hood missed deck");
        out<<"\n## Outside the successful speed range\n\n"
               "Rolling starts from the same lane. Raised suspension and no steering or pedal changes. "
               "Each run lasted 15 s including the aftermath.\n\n"
               "| Start in km/h | Highest center in m | Peak shell force in kN | Damage index | Detached wheels | End height in m |\n"
               "|---:|---:|---:|---:|---:|---:|\n";
        c.spec.load.kit={Package::Raised,0};
        u.gear=1;u.flags=Controls::Raw|Controls::Coast;
        for(int speed:{92,108,125,130,200}){
            c.place(start(Location::AllFour).p,loopYaw,speed/3.6);
            double peak=0.,z=0.,bottom=99.;
            for(int j=0;j<7500;j++){
                c.step(u);
                require(c.healthy(),"Invalid state in a fall");
                peak=max(peak,a.shell.contact);z=max(z,a.body.p.z);bottom=min(bottom,a.body.p.z);
            }
            int loose=0;
            for(auto& w:a.wheels)loose+=bool(w.detached);
            out<<"| "<<speed<<" | "<<z<<" | "<<peak*.001<<" | "<<c.damage()
               <<" | "<<loose<<" | "<<a.body.p.z<<" |\n";out.flush();
            require(bottom>-.32&&z<61.,"Body escaped the arena");
            if(speed==92)require(z<37.&&peak==0.&&c.speed()<0.,"Rollback");
            if(speed==108||speed==125)require(peak>200000.&&c.damage()>.05,"Fall damage");
            if(speed==130||speed==200)require(peak>5000.,"Near miss");
        }
        out<<"\nAll five runs stayed finite. These are checks on the game model. "
               "The force peaks describe simulated contacts only.\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
    return 0;
}
