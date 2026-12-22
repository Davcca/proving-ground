#include "field.hpp"
#include "game.hpp"
#include "variation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace pg;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void bench(std::ostream& out){
    constexpr int n=50000;
    uint32_t seed=19991;
    auto noise=[&](){seed=hash32(seed+1);return double(seed)/4294967296.;};
    double error=0.,gap=0.;
    int captured=0,stopped=0,limited=0;
    for(int i=0;i<n;++i){
        double u=350.*noise()-175.,v=350.*noise()-175.;
        double b=i%5?125.*noise():0.,d=i%4?125.*noise():0.;
        double limit=i%3?noise()*140.:.1;
        double q=Clutch::exchange(u,v,b,d,limit);
        double other=Clutch::exchange(v,u,d,b,limit);
        double rev=Clutch::exchange(-u,-v,b,d,limit);
        require(abs(q)<=limit&&abs(q+other)+abs(q+rev)<1.e-10,"Left, right or reverse symmetry");
        auto left=approach(u-q,0.,b),right=approach(v+q,0.,d);
        require((left-right)*q>=-1.e-9,"Clutch accelerated the faster wheel");
        if(abs(q)<limit){
            if(abs(left)+abs(right)<1.e-10)++stopped;
            else ++captured;
            gap=max(gap,abs(left-right));
        }else ++limited;
        require(abs(u)>b||abs(v)>d||q==0.,"Already locked wheels");
        auto heat=Clutch::heat(u-v,left-right,q,limit,spec::wheelI);
        require(std::isfinite(heat)&&heat>=0.,"Negative or invalid heat");
        q=Clutch::exchange(u,v,0.,0.,limit);
        const double mechanical=.5*spec::wheelI*((u*u+v*v)-(sq(u-q)+sq(v+q)));
        auto loss=Clutch::heat(u-v,u-v-2.*q,q,limit,spec::wheelI);
        error=max(error,abs(mechanical-loss));
    }
    require(gap<1.e-10&&error<1.e-9&&stopped>1000&&limited>1000&&captured>1000,"Slip, hold or energy balance");
    require(Clutch::capacity(1,1000.,10.,20.)==336.&&Clutch::capacity(0,-1000.,-50.,20.)==310.,"Drive ramps");
    require(Clutch::capacity(1,-1000.,20.,20.)<200.&&Clutch::capacity(1,1000.,20.,190.)<95.,"Overrun and thermal fade");
    auto car=std::make_unique<Car>();
    auto& kit=car->spec.load.drive;
    int accepted=0;
    for(int i=0;i<256;++i){kit.bits=uint8_t(i);accepted+=car->healthy();}
    require(accepted==12,"Invalid axle choices");
    kit={};kit.set(Clutches::Both);
    car->spec.load.study=Study::Pole;require(!car->healthy(),"Modified reference study");
    car->spec.load.study=Study::None;
    for(int k=0;k<4;++k)for(int mode=0;mode<3;++mode){
        auto& w=car->state.wheels;
        car->place({0,0,0},0);
        w[k].omega=25.;w[k].damage.shaft=mode==1?1.:0.;w[k].detached=mode==2;
        double before=car->state.ev.motor[k/2].oil;
        equalize(*car,{},spec::tick);
        if(mode==0){
            require(abs(w[k].drive+(k<2?60.:86.))<1.e-10&&w[k].drive==-w[k^1].drive,"At-rest preload");
            require(car->state.ev.motor[k/2].oil>before,"Slip did not warm the gearbox");
        }else require(w[k].drive==0.&&w[k^1].drive==0.&&car->state.ev.motor[k/2].oil==before,"Transfer across broken axle");
    }
    out<<"## Bench\n\n"<<n<<" randomized two-wheel solves, including "<<stopped<<" held pairs, "<<captured
       <<" moving pairs caught and "<<limited<<" at the transfer limit. Largest difference after capture "<<gap
       <<" rad/s. With no external torque the largest error between the free rotors' lost kinetic energy and clutch heat was "
       <<error<<" J. Tests also cover reversing, brake holds, oil fade, four broken shafts and four missing wheels.\n\n";
}
struct Result {
    double exit=0.,side=0.,peakSlip=0.,split[2]{},peak[2]{},regen[2]{},energy=0.,brakes=0.;
    double airborne=0.,spread=0.;
    void observe(const Car& c,double y){
        const auto& a=c.state;
        auto& kit=c.spec.load.drive;
        exit=3.6*c.speed();
        side=max(side,abs(c.frame().p.y-y));
        for(int i=0;i<2;++i){
            auto& m=a.ev.motor[i];auto& l=a.wheels[i*2];auto& r=a.wheels[i*2+1];
            double q=abs(.5*(l.drive-r.drive));
            require(abs(l.drive+r.drive-m.axleTorque)<1.e-9,"Torque imbalance");
            require(q<=(kit.fitted(i)?Clutch::capacity(i,m.axleTorque,0.,0.)+1.e-7:0.),"Torque exceeded the drive ramp");
            if(!kit.powered(i))require(m.torque==0.&&m.requested==0.&&m.electric==0.,"Inactive inverter under load");
            split[i]=max(split[i],q);
            peak[i]=max(peak[i],m.electric*.001);
            regen[i]=max(regen[i],-m.electric*.001);
            spread=max(spread,abs(l.omega-r.omega)*30./pi);
            energy+=m.electric*spec::tick/3600.;
        }
        for(const auto& w:a.wheels){
            peakSlip=max(peakSlip,abs(w.omega*w.re-w.surfaceSpeed));
            brakes+=w.brake.frictionW*spec::tick*.001;
        }
    }
};

DriveKit make(Motors motors,Clutches clutches){
    DriveKit kit;kit.set(motors);kit.set(clutches);return kit;
}
Result launch(DriveKit kit,Location site,fs::path store={},int gear=1){
    const bool grade=site==Location::SplitGrade;
    Setup setup;setup.load.drive=kit;
    auto car=std::make_unique<Car>(setup);
    auto tape=std::make_unique<Recording>();
    const auto& m=start(site);
    car->place(m.p,m.yaw,0.);
    if(!store.empty())tape->begin(*car);
    Result r;
    int steps=gear<0?550:grade?2000:3200;
    uint64_t middle=0;
    for(int tick=0;tick<steps;++tick){
        Controls u;
        u.flags=Controls::Raw;
        u.gear=gear;
        u.power=grade?.35:gear<0?.55:tick<2300?1.:0.;
        if(store.empty())car->step(u);
        else tape->record(*car,u);
        if(tick==935)middle=car->hash();
        r.observe(*car,m.p.y);
    }
    require(car->healthy()&&car->damage()<.001,"Drive stability");
    if(gear<0)require(car->frame().p.x<m.p.x-.2,"Reverse drive");
    if(!store.empty()){
        require(tape->save(store),"Saving drive");
        auto loaded=std::make_unique<Recording>();auto ref=std::make_unique<Car>();
        require(loaded->load(store),"Loading drive");
        loaded->seek(*ref,steps);
        require(car->hash()==ref->hash()&&car->state==ref->state&&ref->spec.load.drive==kit,"Drive round trip");
        for(int i=0;i<4;i++)require(loaded->channels(steps,telemetry::WheelDrive)[i]==float(ref->state.wheels[i].drive),"Recorded wheel torque");
        loaded->seek(*ref,936);require(ref->hash()==middle,"Seeking backwards");
        loaded->seek(*ref,steps);require(ref->hash()==car->hash(),"Seeking to end");
    }
    return r;
}
Result crawl(Clutches clutches,bool tc){
    Setup s;s.load.drive=make(Motors::Both,clutches);
    auto car=std::make_unique<Car>(s);
    const auto& m=start(Location::Articulation);
    car->place(m.p,m.yaw,3.3);
    Result r;FieldStats stats;
    for(int i=0;i<11500;++i){
        auto f=car->frame();double v=car->speed();
        double steer=clamp(.24*f.local(V{f.p.x+cos(m.yaw)*(6+v*.54),m.p.y,f.p.z}).y*14./(9.+v*v*.46),-.82,.82);
        Controls u{steer,sat(.115+.30*(3.3-v)),sat(.16*(v-3.3-.28)),0,1,Controls::Raw};
        if(!tc)u.flags|=Controls::NoTC;
        car->step(u);r.observe(*car,m.p.y);stats.sample(*car);
    }
    require(car->healthy()&&car->damage()<.015&&stats.twoTicks>120,"Cross-axle obstacle");
    r.airborne=stats.twoTicks*spec::tick;
    return r;
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"runs/axles";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Motor and differential experiments\n\n";
        bench(out);
        out<<"## Launches\n\nFrom rest on Split climb, left on ice and right on dry road. Fixed 35% accelerator, no steering, normal assists for four seconds. The last three columns use a separate dry run with 4.6 seconds of full accelerator and 1.8 seconds of lift. The brake figure is total friction energy.\n\n"
             "| Inverters | Clutches | Exit km/h | Drift m | Max slip m/s | Peak front N·m | Rear N·m | Dry front kW | Rear kW | Braking kJ |\n"
             "|:--|:--|--:|--:|--:|--:|--:|--:|--:|--:|\n"<<std::fixed<<std::setprecision(3);
        double speed[4]{};
        for(auto m:{Motors::Both,Motors::Rear,Motors::Front}){
            for(auto d:{Clutches::Open,Clutches::Both,Clutches::Front,Clutches::Rear}){
                DriveKit kit=make(m,d);
                auto s=launch(kit,Location::SplitGrade,dir/("hill-"+std::to_string(kit.bits)+".pgr"));
                auto r=launch(kit,Location::Straight);
                launch(kit,Location::Straight,{},-1);
                out<<"| "<<DriveKit::name(m)<<" | "<<DriveKit::name(d)<<" | "<<s.exit<<" | "<<s.side<<" | "<<s.peakSlip<<" | "
                   <<s.split[0]<<" | "<<s.split[1]<<" | "<<r.peak[0]<<" | "<<r.peak[1]<<" | "<<r.brakes<<" |\n";
                out.flush();
                if(m==Motors::Both)speed[int(d)]=s.exit;
                for(int i=0;i<2;++i){
                    if(kit.powered(i)){
                        require(r.peak[i]>24.&&r.regen[i]>3.,"Dry motoring and overrun");
                        if(kit.fitted(i))require(s.split[i]>65.,"Loaded clutch stayed open");
                    }else require(r.peak[i]==0.&&r.regen[i]==0.,"Disabled inverter");
                }
            }
        }
        require(speed[1]>speed[0]+10.&&speed[2]>speed[0]+2.&&speed[3]>speed[0]+2.,"Split climb acceleration");
        out<<"\nAll twelve combinations also reversed on the straight. The hill drives preserve their setup, wheel torque and final state after saving, loading and seeking in both directions. Each axle delivers the same total torque as the shafts receive. Inactive motors still turn. Their inverters supply and recover zero energy.\n\n"
             "## Cross axle\n\nFirst 23 seconds through the Quarry at a target of 11.88 km/h. The driver steers for the center of the lane and modulates the pedals to maintain speed. The lift column counts time with at least two unloaded tires. RPM is the largest left to right speed difference on either axle.\n\n"
             "| Traction control | Clutches | Lift s | Peak rpm | Peak slip m/s | Front N·m | Rear N·m | Inverters Wh | Braking kJ |\n"
             "|:--|:--|--:|--:|--:|--:|--:|--:|--:|\n";
        for(bool tc:{true,false})for(auto d:{Clutches::Open,Clutches::Both}){
            auto r=crawl(d,tc);
            if(!tc){
                if(d==Clutches::Open)require(r.spread>200.&&r.peakSlip>8.,"Hanging wheel did not spin with traction control off");
                else require(r.spread<40.&&r.peakSlip<2.,"Hanging wheel escaped the clutch");
            }
            out<<"| "<<(tc?"On":"Off")<<" | "<<DriveKit::name(d)<<" | "<<r.airborne<<" | "<<r.spread<<" | "<<r.peakSlip
               <<" | "<<r.split[0]<<" | "<<r.split[1]<<" | "<<r.energy<<" | "<<r.brakes<<" |\n";
            out.flush();
        }
        out<<"\nThe optional test packs are idealized hardware. The preload, drive and coast ramps, fade and oil capacity are estimates. These runs compare simulated configurations of the same car.\n";
        require(bool(out),"Saving results");
    }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
