#include "experiment.hpp"
#include <iostream>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <chrono>
#include <numeric>
using namespace pg;
namespace fs=std::filesystem;
namespace {
constexpr double hz=500;
Setup level(bool driver=true){
    Setup s;s.road.layout=Fixture::Level;if(!driver)s.load.driver=0;return s;
}
struct Report {
    fs::path path;
    std::ofstream out;
    int bad=0;
    Report(fs::path p,std::string name):path(p){
        fs::create_directories(path);out.open(p/"report.md");
        out<<std::setprecision(6)<<"# "<<name<<"\n\n";
    }
    void check(bool result,const char* text){
        out<<(result?"- PASS  ":"- **FAIL**  ")<<text<<"\n";
        if(!result){bad++;std::cerr<<"FAIL "<<text<<"\n";}
    }
    int done(){out<<"\n"<<(bad?"FAIL":"PASS")<<"\n";return bad||!out.good();}
};
struct Launch {
    double first=0,second=0,full=0,oneFoot=0,slip=0,peakKW=0,tc=0,Wh=0;
};
Launch launch(Setup s,std::ostream *trace=nullptr){
    Car c(s);Controls u;u.power=1;Launch r;
    for(int k=0;k<5000;k++){
        c.step(u);auto& a=c.state;
        if(!r.oneFoot&&a.distance>=.3048)r.oneFoot=a.clock;
        if(!r.first&&c.speed()>=30/3.6)r.first=a.clock;
        if(!r.second&&c.speed()>=60/3.6)r.second=a.clock;
        if(!r.full&&c.speed()>=100/3.6)r.full=a.clock;
        r.tc=max(r.tc,a.ev.traction);
        r.slip=max(r.slip,abs(a.wheels[0].slip));
        r.peakKW=max(r.peakKW,a.ev.dc/1000);r.Wh=a.ev.usedJ/3600;
        if(trace && k%5==0)*trace<<a.clock<<','<<c.speed()*3.6<<','<<a.distance<<','<<a.ev.dc/1000<<','<<a.ev.motor[0].requested<<','<<a.ev.motor[0].permitted<<','<<a.ev.motor[0].torque<<','<<a.ev.motor[1].torque<<','<<a.wheels[0].slip<<','<<a.wheels[2].slip<<','<<a.ev.traction<<','<<a.ev.soc<<'\n';
        if(r.full)break;
    }
    return r;
}
int p03(Report& r){
    auto s=level();Car c(s);
    std::ofstream trace(r.path/"standard.csv");
    trace<<"t_s,v_kmh,d_m,p_kW,requestFrontNm,limitFrontNm,actualFrontNm,actualRearNm,FL_slip,RL_slip,TC,SOC\n";
    auto L=launch(s,&trace);
    r.out<<"Standard 0–30 / 60 / 100 km/h from rest in "<<L.first<<" / "<<L.second<<" / "<<L.full<<" s. With 304.8 mm rollout "<<L.full-L.oneFoot<<" s to 100. Peak pack "<<L.peakKW<<" kW. 0–100 residual to the 4.0 s plausibility target "<<L.full-4<<" s.\n\n";
    r.check(L.full>3.75&&L.full<4.25&&L.first>0&&L.second>L.first&&L.full>L.second,"Launch split order and elapsed time");
    Controls u{};u.gear=-1;u.power=.72;
    for(int k=0;k<1100;k++)c.step(u);
    double reverse=c.speed();u.gear=0;u.power=0;
    for(int k=0;k<1250;k++)c.step(u);
    double coast=c.speed();u.brake=1;
    for(int k=0;k<1600;k++)c.step(u);
    r.out<<"\nReverse "<<reverse*3.6<<" km/h, after neutral coast "<<coast*3.6<<", stopped "<<c.speed()*3.6<<" km/h.\n\n";
    r.check(reverse< -6&&coast>reverse&&coast< -3&&abs(c.speed())<.2,"Reverse, coast, friction stop");
    auto run=[](Car& car,int start,int finish){
        for(int i=start;i<finish;i++){
            Controls in;in.gear=1;in.power=i<800?.52:.075;in.brake=i>1850?.45:0;
            in.steer=.084*sin(i*.005);car.step(in);
        }
    };
    Car a(s),b=a;run(a,0,2345);run(b,0,1672);Car resume=b;run(resume,1672,2345);
    r.out<<"\nFrom origin and mid-turn restore hashes "<<a.hash()<<" / "<<resume.hash()<<".\n\n";
    r.check(a.state==resume.state&&a.hash()==resume.hash()&&a.healthy(),"Identical continuation after mid-turn snapshot");
    return r.done();
}
int p04(Report& r){
    r.out<<"Shared pre-edge state and controls. The bypass is flush. Each branch is then re-launched on level pavement at 60 km/h, with the original component state. Hot runs retain each branch’s temperatures. Cold runs match the tires. Displacement is relative to the rear-axle datum after 50 m of travel.\n\n";
    r.out<<"|Side|Outer step ms|Brake|Link set mm|Toe °|Rack Nm|Yaw °/s|Pull m|Hot m|Intact m|Repaired m|\n|---|---|---|---|---|---|---|---|---|---|---|\n";
    std::vector<double> pulls;double baseline=0,restored=0;
    for(int side:{1,-1})for(double dt:{.002,.001,.00025}){
        Strike s;s.side=side;s.step=dt;
        auto t=strikeTest(s);int corner=side>0?0:1;
        auto& d=t.damaged.state.wheels[corner];
        for(bool brake:{false,true}){
            auto run=[&](Match m){return pull(matchCar(t,m),side,dt,brake);};
            Pull a=run(Match::Clean),b=run(Match::Damage),c=run(Match::Repaired),hot=run(Match::HotDamage),intact=run(Match::HotIntact);
            double diff=b.offset-a.offset;
            pulls.push_back(diff);
            restored=max(restored,abs(c.offset-a.offset)/max(1e-8,abs(diff)));baseline=max(baseline,abs(a.offset));
            r.out<<"|"<<(side>0?"L":"R")<<"|"<<dt*1e3<<"|"<<(brake?"Y":"N")<<"|"<<d.damage.tie*1000<<"|"<<b.toe<<"|"<<b.torque<<"|"<<b.yaw<<"|"<<diff<<"|"<<hot.offset-intact.offset<<"|"<<a.offset<<"|"<<c.offset<<"|\n";
        }
    }
    r.out<<"\n";
    r.check(abs(pulls[0])>5*max(baseline,.005)&&abs(pulls[1])>.1,"Damaged pull exceeds five times numerical drift");
    r.check(abs(pulls[0]+pulls[6])<.015&&abs(pulls[1]+pulls[7])<.015,"Reflection reverses both drift directions");
    r.check(abs(pulls[0]/pulls[2]-1)<.05&&abs(pulls[0]/pulls[4]-1)<.09,"Step refinement preserves alignment effect");
    r.check(restored<.1,"Replacing only the front tie rod removes at least 90% of extra drift");
    std::ofstream sweep(r.path/"sweep.csv");sweep<<"m,slope,mps,peak_N,link_N,set_mm,arm_mm,leak_kg_s,broken,shaft,cutoff\n";
    int clean=0,bent=0,broken=0,disabled=0;
    for(double height:{.045,.097,.15,.23})for(double slope:{.152,.24,.42})for(double v:{6.,13.,60./3.6,25.,38.}){
        auto t=strikeTest({1,height,slope,v});auto& a=t.damaged.state;auto& w=a.wheels[0];
        sweep<<height<<','<<slope<<','<<v<<','<<t.peakLoad<<','<<t.peakLinkN<<','<<w.damage.tie*1000<<','<<w.damage.buckle*1000<<','<<w.tire.leak<<','<<w.damage.broken<<','<<w.damage.shaft<<','<<a.ev.cut<<"\n";
        if(a.ev.cut)disabled++;
        if(w.damage.broken&&w.damage.shaft)broken++;else if(abs(w.damage.tie)>.0005)bent++;else clean++;
    }
    r.out<<"\n60 curb cases. "<<clean<<" below 0.5 mm set, "<<bent<<" bent, "<<broken<<" broken links with shaft failure, "<<disabled<<" power cuts. Thresholds are model assumptions.\n\n";
    r.check(clean&&bent&&broken&&!disabled,"Curb can bend a link or break it and its shaft without triggering a vehicle-wide power cut");
    return r.done();
}
struct Stop {
    double d=0,time=0,yaw=0,swing=0,end=0,abs=0,stability=0,frontTemp=0,kJ=0,maxRatio=0;
};
Stop braking(Setup s,double speed=100./3.6,double steer=0,uint32_t flags=0){
    Car c(s);c.place({},0,speed);Controls u;u.brake=1;u.steer=steer;u.flags=flags;
    Stop result;
    for(int k=0;k<26000;k++){
        c.step(u);auto& a=c.state;
        if(k==265)result.yaw=a.w.z;
        result.swing=max(result.swing,abs(a.w.z));result.abs=max(result.abs,a.ev.antilock);
        result.stability=max(result.stability,a.ev.stability);
        for(auto& w:a.wheels)for(auto& b:w.tire.band)
            if(b.load*b.mu>.1)result.maxRatio=max(result.maxRatio,sqrt(sq(b.fx)+sq(b.fy))/(b.load*b.mu));
        if(norm(a.v)<.15&&!result.time){result.time=a.clock;result.d=a.distance;}
        if(result.time>0&&a.clock>result.time+1.6)break;
    }
    result.end=norm(c.state.v);
    result.frontTemp=c.state.wheels[0].brake.rotor;
    for(auto& w:c.state.wheels)result.kJ+=w.brake.heat*.001;
    return result;
}
struct Circle {
    double v=0,radius=0,curb=0,roll=0,g=0,r=0,angle=0;
    double outerN=0,innerN=0,innerC=0,outerC=0,carcass=0,gas=0,kPa=0,energy=0,variation=0;
};
Circle circle(Setup s,int side,bool parking=false,double duration=14){
    Car c(s);double v=parking?1.38:15.658333;
    c.place({},0,v);
    auto& a=c.state;Controls u;u.flags=Controls::Coast;
    double integral=.0,power=parking?.02:.041;
    double delta=parking?1:.13;
    for(int k=0;k<int(duration*hz);k++){
        double err=v-c.speed();
        integral=clamp(integral+.002*err,-.3,.3);
        u.power=sat(power+err*.14+.084*integral);
        if(k>600&&!parking)delta=clamp(delta+.00049*(v/50-side*a.w.z),0.,.24);
        u.steer=delta*side;
        c.step(u);
    }
    int outside=side>0?1:0;int inside=outside^1;
    auto& l=a.wheels[inside];auto& r=a.wheels[outside];auto& t=r.tire;
    double energy=0,in=0;
    for(auto& w:a.wheels){
        auto& b=w.tire;double e=(b.carcass-20)*11850+(b.gas-20)*b.mass*718+(b.rimC-20)*10400;
        for(auto& band:b.band)e+=(band.skin-20)*1530;
        energy+=abs(b.heatIn-b.heatOut-e);in+=b.heatIn;
    }
    return {c.speed(),norm(a.v.flat())/abs(a.w.z),2*norm(c.hubVelocity(outside).flat())/abs(a.w.z)+spec::section,
            a.body.r.b.z/deg,norm(a.accel.flat())/gravity,a.w.z,delta*spec::handLock*side/deg,r.load,l.load,
            l.tire.band[1].skin,t.band[1].skin,t.carcass,t.gas,t.kPa,energy/max(1.,in),c.damage()};
}
int p05(Report& r){
    r.out<<"## V02 · Transfer\n\n";
    for(bool lateral:{false,true}){
        Setup s=level(false);s.drag=0;Car car(s);
        auto& a=car.state;
        // Prescribed road-plane force on a frictionless dynamometer. Frame
        // height and horizontal offsets measured after settling.
        V force=(lateral?Y:X)*(spec::curbMass*3);
        for(int k=0;k<5000;k++){
            std::array<HubLoad,4> h{};
            for(int i=0;i<4;i++){
                auto& w=a.wheels[i];auto& b=h[i];auto g=geometry(w,i,0);
                b.r=g.point-car.sprung.center;b.tangent=g.tangent;
                b.vel=a.body.r.inv(a.v)+cross(a.w,b.r)+g.tangent*w.dq;
                b.suspension=springForce(car,i,w.damperW,w.stop);
                w.load=max(0.,spec::tireK*(spec::radius-car.hub(i).z)-770*dot(b.vel,a.body.r.inv(Z)));
                b.force=a.body.r.inv(Z*w.load);
            }
            BodyLoad load;load.add(a.body.r.inv(force),a.body.r.inv(-Z*a.body.p.z));
            car.advanceBody(h,load,.001);
        }
        auto m=car.metrics();
        double shifted=m.mass*gravity*.5-a.wheels[0].load-a.wheels[lateral?2:1].load;
        double datum=0;
        for(int i=0;i<4;i++)datum+=(car.hub(i)-m.center)[lateral?1:0]*a.wheels[i].load;
        double span=lateral?spec::track:spec::base;
        double measured=-datum/span,expected=norm(force)*m.center.z/span;
        r.out<<(lateral?"Lateral":"Longitudinal")<<" load transfer "<<shifted<<" N total, "<<measured<<" N after accounting for the COM shift, expected "<<expected<<" N.\n\n";
        r.check(abs(measured/expected-1)<.01,"Load transfer within 1% at the measured center height");
    }
    r.out<<"\n## V03 · Turning circle and skidpad\n\n|Handwheel °|Speed km/h|Curb diameter m|COM radius m|Yaw rad/s|g|Roll °|Outer N|Inner N|\n|---|---|---|---|---|---|---|---|---|\n";
    for(bool park:{true,false})for(int sign:{1,-1}){
        auto c=circle(level(false),sign,park);
        r.out<<"|"<<c.angle<<"|"<<c.v*3.6<<"|"<<c.curb<<"|"<<c.radius<<"|"<<c.r<<"|"<<c.g<<"|"<<c.roll<<"|"<<c.outerN<<"|"<<c.innerN<<"|\n";
        if(park && abs(c.curb-11.7)>.2)r.check(false,"Outside tire path");
        if(!park&&!(abs(c.g-.5)<.023 && abs(c.radius-50)<1 && c.outerN>c.innerN&&c.variation<.001))r.check(false,"50 m steady circle");
    }
    r.out<<"\n## V04 · Site profiles\n\n";
    for(auto loc:{Location::Bump,Location::Pothole,Location::Ride,Location::Hump}){
        Car c;c.station(loc,true);Controls u;u.gear=0;double low=1e6,high=0,peak=0;
        for(int i=0;i<4200;i++){
            c.step(u);auto& w=c.state.wheels[0];low=min(low,w.load);high=max(high,w.load);peak=max(peak,abs(w.q));
        }
        r.out<<start(loc).label<<" FL "<<low<<"–"<<high<<" N, "<<peak*1000<<" mm peak travel.\n\n";
        r.check(c.healthy()&&low>=0&&high>5050,"Finite unilateral contact through module");
    }
    r.out<<"\n## V05 · Grade\n\n";
    for(int direction:{-1,1}){
        Setup s=level();s.road.layout=Fixture::Incline;s.road.grade=.1*direction;Car c(s);
        V p=c.state.body.p;
        for(int i=0;i<30*hz;i++)c.step({});
        double held=norm(c.state.body.p-p);
        Controls u;u.gear=0;u.flags=Controls::NoHold;
        for(int i=0;i<2*hz;i++)c.step(u);
        r.out<<direction*10<<"% hold drift over 30 s "<<held*1000<<" mm. Gravity component "<<c.metrics().mass*gravity*sin(std::atan(.1))<<" N. Free after 2 s "<<c.speed()<<" m/s.\n\n";
        r.check(held<.01&&direction*c.speed()<-1,"Static shear supports the hill and neutral rolls downhill");
    }
    r.out<<"\n## V06 · Braking\n\n|Surface|100–0 m|s|Yaw at 0.53 s|Peak yaw|End m/s|ABS|ESC|Peak combined / limit|Heat kJ|\n|---|---|---|---|---|---|---|---|---|---|\n";
    double dry=0,wet=0,mirror=0;
    for(int n=0;n<6;n++){
        Setup s=level(false);if(n==1)s.road.constant=Surface::Wet;
        if(n==2)s.road.layout=Fixture::LowLeft;
        if(n==3)s.road.layout=Fixture::LowRight;
        if(n==5)s.road.constant=Surface::Ice;
        auto b=braking(s,100./3.6,n==4?.128:0);
        r.out<<"|"<<std::array{"Dry","Wet","Split L","Split R","Turn","Ice"}[n]<<"|"<<b.d<<"|"<<b.time<<"|"<<b.yaw<<"|"<<b.swing<<"|"<<b.end<<"|"<<b.abs<<"|"<<b.stability<<"|"<<b.maxRatio<<"|"<<b.kJ<<"|\n";
        if(!n)dry=b.d;if(n==1)wet=b.d;if(n==2||n==3)mirror+=b.yaw;
        if(!(b.maxRatio<=1.000001 && b.abs>0 && b.d>20 && b.end<.3))r.check(false,"Combined force bound and stop");
    }
    r.out<<"\n";
    r.check(dry>30&&dry<55&&wet>dry+5&&abs(mirror)<1e-5,"Wet stopping distance increases and split yaw mirrors");
    return r.done();
}
int p06(Report& r){
    double kg=gasMass(290,20);
    double hot=pressure(kg,50),cold=pressure(kg,20),leak=pressure(kg*.955,20);
    r.out<<"V07 at constant volume. 50 °C "<<hot<<" kPa gauge, cooled "<<cold<<" kPa, lost 4.5% gas "<<leak<<" kPa.\n\n";
    r.check(abs(hot-330.05)<.1&&abs(cold-290)<.01&&leak<cold,"Sealed and leaking gas");
    r.out<<"\n## V08 · Tire history\n\n|Cold kPa|Turn|Inner center °C|Outer center °C|Carcass °C|Gas °C|Gauge kPa|Heat residual fraction|Handwheel °|\n|---|---|---|---|---|---|---|---|---|\n";
    for(double p:{270.,290.,310.}){
        double temp=0,hand=0;
        for(int turn:{-1,1}){
            Setup s=level(false);s.coldKPa=p;auto c=circle(s,turn,false,35);
            r.out<<"|"<<p<<"|"<<turn<<"|"<<c.innerC<<"|"<<c.outerC<<"|"<<c.carcass<<"|"<<c.gas<<"|"<<c.kPa<<"|"<<c.energy<<"|"<<c.angle<<"|\n";
            if(!(c.energy<1e-5&&c.outerC>c.innerC&&c.outerC>c.gas&&c.kPa>p))r.check(false,"Thermal response and heat balance");
            temp+=c.outerC*turn;hand+=c.angle;
        }
        if(abs(temp)>.01||abs(hand)>.1)r.check(false,"Symmetric histories");
    }
    r.out<<"\n## V09 · Battery, controls and dissipation\n\n";
    for(int i=0;i<5;i++){
        auto s=level();if(i==1)s.packC=-10;if(i==2)s.initialSOC=1;if(i==3)s.initialSOC=.035;
        if(i==4)s.road.constant=Surface::Wet;
        auto l=launch(s);
        Car c(s);c.place({},0,100./3.6);auto& e=c.state.ev;
        double peak=0;
        for(int j=0;j<1800;j++){
            c.step({});peak=max(peak,-e.dc);
        }
        double residual=abs((s.initialSOC-e.soc)*spec::capacity-e.usedJ+e.recoveredJ);
        r.out<<std::array{"Warm","Cold","Full","Low","Wet"}[i]<<". 0–30 / 60 / 100 "<<l.first<<" / "<<l.second<<" / "<<l.full<<" s (zero means >10 s). Peak TC "<<l.tc<<". Lift recovered "<<e.recoveredJ/1000<<" kJ. Peak terminal charge "<<peak*.001<<" kW. Charge ledger residual "<<residual<<" J.\n\n";
        r.check(residual<.05&&(i==1||i==2?peak<2200:peak>20000)&&c.healthy(),"Power acceptance and SOC");
        if(i==4)r.check(l.tc>.05,"Traction intervention on a wet launch");
    }
    Setup s=level(false);s.road.constant=Surface::Wet;Car c(s);
    c.place({},0,21);
    for(auto& w:c.state.wheels){for(auto& b:w.tire.band)b.skin=73;w.tire.carcass=42;w.brake.rotor=w.brake.pad=756;}
    double temperature=c.state.wheels[0].brake.rotor;
    for(int i=0;i<5000;i++){Controls u;u.gear=0;c.step(u);}
    auto& w=c.state.wheels[0];
    r.out<<"\nWet cooling in 10 s. Skin 73 to "<<w.tire.band[1].skin<<" °C. Rotor 756 to "<<w.brake.rotor<<" °C.\n\n";
    r.check(w.tire.band[1].skin<60&&w.brake.rotor<temperature,"Wet cooling and rotor recovery");
    return r.done();
}
}
int main(int argc,char** argv){
    std::string id=argc>1?argv[1]:"P03";Report r(argc>2?argv[2]:fs::path("runs")/id,id+" · Vehicle dynamics");
    if(id=="P03")return p03(r);
    if(id=="P04")return p04(r);
    if(id=="P05")return p05(r);
    if(id=="P06")return p06(r);
    return 2;
}
