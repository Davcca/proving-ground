// Deliberately isolated. None of these synthetic constants describe the road car.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>
namespace fs=std::filesystem;
using namespace std;
namespace rig {
constexpr double ms=420, mu=40, k=30000, kt=220000, c0=2400, g=9.80665;
constexpr double weight=(ms+mu)*g, spring0=ms*g, staticS=spring0/k, staticT=weight/kt;
constexpr double pi=numbers::pi;
enum Case { Static, Free, Damped, Bump, Drop };
const char *name[]={"static","free","damped","bump","drop"};
struct State {
    // Measured from flat-road equilibrium, upward positive.
    double s=0,u=0,v=0,w=0,work=0,absWork=0,loss=0,stepWork=0;
    bool operator==(const State&) const = default;
};
double road(Case type,double t) {
    if(type==Bump && t>=1 && t<=1.1) return .025*(1-cos((t-1)*20*pi));
    if(type==Drop && t>=1 && t<1.4) return t<1.2?-.06:-.03*(1+cos(5*pi*(t-1.2)));
    return 0;
}
double spring(State a,double c) { return spring0 + k*(a.u-a.s) + c*(a.w-a.v); }
double tire(State a,double r) { return kt*max(0.,staticT+r-a.u); }
double energy(State a,double r) {
    return .5*(ms*a.v*a.v+mu*a.w*a.w+k*pow(staticS+a.u-a.s,2)+pow(tire(a,r),2)/kt)
        + g*(ms*a.s+mu*a.u);
}
State symplectic(State a,double h,double r,double nr,double c) {
    double f=spring(a,c),n=tire(a,r);
    a.work+=n*(nr-r); a.absWork+=abs(n*(nr-r)); a.loss+=h*c*pow(a.w-a.v,2);
    a.v+=h*(f/ms-g); a.w+=h*((n-f)/mu-g);
    a.s+=h*a.v; a.u+=h*a.w;
    return a;
}
// Midpoint force and velocity, exact discrete gradient of the unilateral tire
// potential across opening and closing. The 2x2 system is linear within a mode.
State step(State a,double h,double r,double nr,double c) {
    const double b=.5*h*(c+.5*k*h),d=.25*kt*h*h;
    const double rhsS=ms*a.v+.5*h*k*(a.u-a.s);
    const double rhsU=mu*a.w-.5*h*(k*(a.u-a.s)+weight);
    const double down=staticT+r-a.u;
    double tangent=(down>0?d:0), bias=kt*max(0.,down+.5*(nr-r)),v=0,w=0;
    for(int iter=0;iter<8;iter++){
        w=(rhsU+.5*h*bias+b*rhsS/(ms+b))/(mu+tangent+b*ms/(ms+b));
        v=(rhsS+b*w)/(ms+b);
        double next=staticT+nr-a.u-h*w;
        if(down>=0 && next>=0 && tangent==d && down+.5*(nr-r)>=0) break;
        if(down<=0 && next<=0 && tangent==0 && bias==0) break;
        double avg=0,deriv=0;
        if(next>=0 && down>=0) { avg=kt*.5*(next+down); deriv=.5*kt; }
        else if(down>0) { avg=.5*kt*down*down/(down-next); deriv=avg/(down-next); }
        else if(next>0) { avg=.5*kt*next*next/(next-down); deriv=(kt*next-avg)/(next-down); }
        if(abs(avg-(bias-2*tangent*w/h))<1e-8) break;
        tangent=.5*h*h*deriv;
        bias=avg+h*w*deriv;
    }
    const double n=bias-2*tangent*w/h;
    a.work+=n*(nr-r); a.absWork+=abs(n*(nr-r)); a.loss+=c*h*pow(w-v,2);
    a.s+=v*h; a.u+=w*h; a.v=2*v-a.v; a.w=2*w-a.w;
    return a;
}
State advance(State a,Case mode,int i,double h,bool baseline=false) {
    double r=road(mode,i*h),nr=road(mode,(i+1)*h),c=mode==Free?0:c0;
    bool edge=mode==Drop && i*h<1 && (i+1)*h>=1;
    a=(baseline?symplectic:step)(a,h,r,edge?r:nr,c);
    if(edge) a.stepWork+=energy(a,nr)-energy(a,r);
    return a;
}
struct Result {
    double accel=0,travel=0,impulse=0,settled=0,recontact=0,drift=0,forceError=0;
    double work=0,loss=0,imbalance=0,residual=0,stepWork=0,minN=1e6;
    double lo=0,hi=0,energyGrowth=0,finalEnergy=0,flightError=0;
    bool replay=true;
};
Result run(Case mode,double h,fs::path folder,bool baseline=false) {
    int count=int(round((mode==Static?10:mode==Free?20:5)/h));
    State a;
    if(mode==Free || mode==Damped) a.s=a.u=.001;
    vector<State> history{a};
    double initial=energy(a,0),base=energy(State{},0),prevE=initial;
    Result out;
    ofstream trace;
    if(!folder.empty()){
        trace.open(folder/(string(name[mode])+".csv"));
        trace<<setprecision(13)<<"s,zs_m,zu_m,vs_m_s,vu_m_s,as_m_s2,au_m_s2,road_m,spring_m,tire_m,contact,normal_N,road_J,step_J,damping_J,energy_J,residual_J\n";
    }
    double sum=k/ms+(k+kt)/mu,delta=sqrt(sum*sum-4*k*kt/(ms*mu));
    array<double,2> ratio{1-ms*(sum-delta)/(2*k),1-ms*(sum+delta)/(2*k)};
    array<double,2> previous{};
    array<vector<double>,2> crossings;
    for(int i=0;i<=count;i++){
        double t=i*h,r=road(mode,t),n=tire(a,r),f=spring(a,mode==Free?0:c0);
        double acc=f/ms-g,au=(n-f)/mu-g,e=energy(a,r);
        double err=e-initial-a.work-a.stepWork+a.loss;
        if(trace.is_open()) trace<<t<<','<<a.s<<','<<a.u<<','<<a.v<<','<<a.w<<','<<acc<<','<<au<<','<<r<<','<<staticS+a.u-a.s<<','<<max(0.,staticT+r-a.u)<<','<<(n>0)<<','<<n<<','<<a.work<<','<<a.stepWork<<','<<a.loss<<','<<e<<','<<err<<'\n';
        out.energyGrowth=max(out.energyGrowth,e-prevE);
        prevE=e; out.finalEnergy=e-base;
        out.residual=max(out.residual,abs(err));
        out.drift=max({out.drift,abs(a.u),abs(a.s)});
        out.forceError=max(out.forceError,abs(weight-n));
        out.minN=min(n,out.minN);
        out.accel=max(abs(acc),out.accel);
        out.travel=max(abs(a.u-a.s),out.travel);
        if(t>=1 && t<=1.1) out.impulse+=h*(n-weight)*(i==int(round(1/h)) || i==int(round(1.1/h))?.5:1);
        if(t>=1.1 && (abs(a.s)>.001 || abs(a.u)>.001 || abs(a.v)>.01 || abs(a.w)>.01)) out.settled=t+h;
        if(t>=1 && n>0 && !out.recontact) out.recontact=t;
        if(mode==Free) for(int j=0;j<2;j++){
            double q=ms*a.s+mu*ratio[j]*a.u;
            if(q>0 && previous[j]<=0 && i) crossings[j].push_back(t-h*q/(q-previous[j]));
            previous[j]=q;
        }
        if(i==count) break;
        State old=a; a=advance(a,mode,i,h,baseline);
        if(!n && tire(a,road(mode,t+h))==0 && !baseline)
            out.flightError=max(out.flightError,abs((ms*(a.v-old.v)+mu*(a.w-old.w))/h+weight));
        history.push_back(a);
    }
    if(mode==Free) for(int j=0;j<2;j++) {
        auto &x=crossings[j];
        if(x.size()>=2) (j?out.hi:out.lo)=double(x.size()-1)/(x.back()-x.front());
    }
    out.imbalance=out.residual/max(1e-10,a.absWork);
    out.stepWork=a.stepWork; out.work=a.work; out.loss=a.loss;
    if(!baseline) for(int start:{0,int(round(1.032/h))}) {
        State b=history[start];
        for(int i=start;i<count;i++){
            b=advance(b,mode,i,h);
            if(!(b==history[i+1])) out.replay=false;
        }
    }
    return out;
}
bool execute(fs::path dir) {
    fs::create_directories(dir);
    ofstream report(dir/"report.md");
    report<<"# P01 · Vertical rig\n\nSynthetic 420 / 40 kg. The static targets are 4118.793 N at 137.2931 mm and 4511.059 N at 20.5048 mm. Observed "<<setprecision(9)<<spring0<<" N at "<<staticS*1000<<" mm and "<<weight<<" N at "<<staticT*1000<<" mm. Free modes target 1.261 and 12.591 Hz.\n\n"
        <<"|Step ms|Integrator|Low Hz|High Hz|Peak m/s²|Travel mm|Impulse N·s|Settled s|Road J|Damping J|Max imbalance %|Flight ends s|Step J|Replay|\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n";
    bool pass=true;
    vector<Result> bumps;
    for(bool simple:{true,false}) for(int rate:{250,500,1000,2000,4000,8000}) {
        fs::path folder;
        if(!simple){folder=dir/to_string(rate);fs::create_directories(folder);}
        double h=1./rate;
        auto s=run(Static,h,folder,simple),f=run(Free,h,folder,simple),d=run(Damped,h,folder,simple),b=run(Bump,h,folder,simple),l=run(Drop,h,folder,simple);
        bool rep=s.replay&&f.replay&&d.replay&&b.replay&&l.replay;
        if(!simple){
            bumps.push_back(b);
            pass&=s.drift<1e-4 && s.forceError<.001*weight && rep && f.minN>0 &&
                abs(f.lo/1.261-1)<.01 && abs(f.hi/12.591-1)<.01 && f.residual<1e-8 &&
                d.energyGrowth<1e-9 && d.finalEnergy<1e-6 && b.imbalance<.01 &&
                l.recontact>1 && l.recontact<1.2 && l.minN==0 && l.flightError<1e-6 && l.residual<1e-7;
        }
        report<<setprecision(6)<<"|"<<1000*h<<"|"<<(simple?"semi-implicit":"midpoint")<<"|"<<f.lo<<"|"<<f.hi<<"|"<<b.accel<<"|"<<1000*b.travel<<"|"<<b.impulse<<"|"<<b.settled<<"|"<<b.work<<"|"<<b.loss<<"|"<<100*b.imbalance<<"|"<<l.recontact<<"|"<<l.stepWork<<"|"<<(simple?"—":rep?"exact":"FAIL")<<"|\n";
    }
    auto &ref=bumps.back();
    auto change=[](Result a,Result b){return max({abs(a.accel/b.accel-1),abs(a.travel/b.travel-1),abs(a.impulse/b.impulse-1)});};
    for(size_t i=3;i<bumps.size();i++) pass&=change(bumps[i],ref)<.02 && change(bumps[i],bumps[min(i+1,bumps.size()-1)])<.02;
    report<<"\n2000 Hz maximum peak/impulse difference against 8000 Hz is "<<100*change(bumps[3],ref)<<"%. Settling requires both positions within 1 mm and velocities within 10 mm/s through 5 s. Bump impulse uses signed excess normal force over the 100 ms event. Step work accounts for instantaneous removal of tire energy. Each midpoint case was rerun from zero and restored at 1.032 s. Raw traces live in rate/case.csv alongside this file.\n\n";
    using clock=chrono::steady_clock;
    State a;
    vector<double> ns; ns.reserve(50000);
    for(int i=0;i<50000;i++) {
        auto now=clock::now();
        for(int j=0;j<32;j++) a=advance(a,Bump,(i*32+j)%10000,.0005);
        ns.push_back(chrono::duration<double,nano>(clock::now()-now).count()/32);
    }
    sort(ns.begin(),ns.end());
    report<<"Batch-mean timing in ns/tick (32 ticks, 50k batches) p50 "<<ns[25000]<<", p95 "<<ns[47500]<<", p99 "<<ns[49500]<<", max "<<ns.back()<<". Checksum "<<a.work<<" J.\n\n"<<(pass?"PASS · 0.5 ms midpoint selected for the rig. The vehicle has its own convergence tests.":"FAIL")<<"\n";
    return pass && report.good();
}
}
int main(int argc,char** argv){ return rig::execute(argc>1?argv[1]:"runs/quarter")?0:1; }
