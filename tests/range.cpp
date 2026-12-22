// Command-line sweep worker. Each argument is kind_kmh_offset in SI except
// for the display speed in km/h. See tools/range.py for the launch grid.
#include "launch.hpp"
#include <iostream>
#include <iomanip>
#include <cstdio>
using namespace pg;

int main(int argc,char** argv){
    if(argc==1){
        std::cout<<"kind,kmh,offset_m,dt_us,finite,contact_ms,peak_kN,impulse_Ns,set_mm,work_kJ,cart_mm,cart_kJ,damage_kJ,friction_kJ,tyre_kJ,residual_J,initial_J,delta_mechanical_J,peak_speed,failed,detached,pack,clock,hash,shed,housings,escaped_J,released_supports,zone_id,peak_local_mm,peak_mean_kN,total_impulse_Ns,radial_set_mm,wheel_body_Ns,"
                   "moving_mask,free_mask,ground_mask,moved_kg,transfer_J,part_speed_ms,part_spin_rads,part_contact_J,part_reach_m,max_pin_angle_deg,platform_work_J\n";
        return 0;
    }
    std::cout<<std::setprecision(10);
    for(int i=1;i<argc;++i){
        int kind=0;
        double speed=0,aim=0,period=2000;
        constexpr int edges=int(ImpactCase::Count);
        if(std::sscanf(argv[i],"%d_%lf_%lf_%lf",&kind,&speed,&aim,&period)<3||kind<0||kind>edges+1||period<10||period>2000)return 2;
        Launch test=kind>=edges?Launch::measured(kind==edges?Study::PassengerOffset:Study::DriverOffset):Launch{ImpactCase(kind)};
        test.kmh=speed;test.offset=aim;
        Car car;test.position(car);
        auto& a=car.state;auto& m=a.shell.impactFrame;auto& t=a.trolley;
        auto initial=car.metrics();
        double kin=initial.kinetic+initial.spin+t.kinetic();
        double plastic=0.,h=period*1.e-6,peak=0.;
        bool good=true;
        for(int tick=0;tick<int(std::llround(.50/h));++tick){
            double before=a.shell.impulse;
            car.step(Launch::neutral,h);
            peak=max(peak,(a.shell.impulse-before)/h);
            double work=m.work+m.ruptureWork+a.shell.frictionWork+t.work;
            if(!(car.healthy()&&work>=plastic)){good=false;break;}
            plastic=work;
        }
        auto end=car.metrics();
        double delta=end.kinetic+end.spin+t.kinetic()+end.potential-(kin+initial.potential);
        double residual=m.external-(m.spring+m.modal+m.tyreWork+m.work+m.loss+m.ruptureWork+a.shell.frictionWork+m.carriedEnergy);
        good=good&&validFrame(m,true)&&t.healthy()&&std::isfinite(delta)&&std::isfinite(residual);
        int detached=0;
        double dent=0.,load=0.;
        for(auto& w:a.wheels){
            detached+=w.detached;
            dent=max(dent,w.form.stroke);load+=w.transfer.impulse;
        }
        int shed=0,housings=0,supports=0;
        for(auto x:m.shed)shed+=x==1;
        for(auto x:m.housings)housings+=x.released>0;
        for(auto x:m.separation)supports+=x==255;
        uint32_t loose=0,landed=0;
        double velocity=0,spin=0,contact=0,reach=0,lift=0;
        for(int j=1;j<panelCount;j++)if(m.moves(Panel(j))){
            auto& p=m.parts[j];
            if(p.free)loose|=1u<<j;
            if(p.onGround)landed|=1u<<j;
            velocity=max(velocity,norm(p.v));spin=max(spin,norm(p.spin()));
            contact+=p.work+p.sliding;
            lift=max(lift,p.lift);
            reach=max(reach,norm(p.pose.p-car.frame()*p.center));
        }
        good&=abs(end.mass-initial.mass)<1.e-6&&velocity<100.&&spin<400.;
        std::cout<<kind<<','<<speed<<','<<aim<<','<<period<<','<<good<<','<<m.contactTime*1000<<','<<m.peakLoad*.001
                 <<','<<m.impulse<<','<<m.stroke*1000<<','<<m.external*.001<<','<<t.maxSet*1000<<','<<t.work*.001
                 <<','<<(m.work+m.ruptureWork)*.001<<','<<a.shell.frictionWork*.001<<','<<m.tyreWork*.001
                 <<','<<residual<<','<<kin<<','<<delta<<','<<m.fastest<<','<<m.broken<<','<<detached<<','<<a.shell.pack<<','<<a.clock<<','<<car.hash()
                 <<','<<shed<<','<<housings<<','<<m.escaped<<','<<supports<<','<<(m.deepest<0?-1:int(frameDef().patch[m.deepest].zone))<<','<<m.peakDisplacement*1000
                 <<','<<peak*.001<<','<<a.shell.impulse<<','<<dent*1000<<','<<load
                 <<','<<m.moving<<','<<loose<<','<<landed<<','<<ledger(car.spec.load).kg-car.sprung.kg
                 <<','<<m.carriedEnergy<<','<<velocity<<','<<spin<<','<<contact<<','<<reach<<','<<lift/deg<<','<<a.roadWork<<'\n';
    }
}
