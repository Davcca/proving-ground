#include "lab.hpp"
namespace pg {
namespace {
constexpr PulseSample calibration[3][Pulse::bins]={
#include "pulses.inc"
};
struct Transducer {
    bool available=false;
    std::array<int32_t,Pulse::bins> force{};
};
constexpr Transducer cells[WallGrid::size]={
#include "cells.inc"
};
constexpr int32_t pins[PoleGrid::cells][Pulse::bins]={
#include "pins.inc"
};
double relativeIndex(const ImpactClip& c,int i){
    return (c.zero-c.frames.front().clock)/spec::tick+i-Pulse::begin;
}
double smoothing(int k){return std::exp(-.5*sq(k/1.5));}
// The side sensor is on the car at the CG. Use two symmetric locations
// in the rear rocker for the front crash accelerometers. Their transverse
// separation cancels in the mean for a rigid passenger compartment.
PulseSample input(const State& a,const State& b,Study test,V cg,const Shape& sensor,V before,V after){
    auto velocity=[&](const State& s,V datum){
        V arm=(test==Study::Wall?V{.23,0,.303}:cg)-datum;
        const auto& q=s.shell.impactFrame.flex;
        return s.v+s.body.r*(cross(s.w,arm+sensor.sum(q.x))+sensor.sum(q.v));
    };
    V accel=(velocity(b,after)-velocity(a,before))/(gravity*spec::tick);
    // Difference specific force and its stationary baseline.
    V g=(a.body.r.inv(accel)+b.body.r.inv(accel))*.5;
    V ground=(a.body.r.inv(Z)+b.body.r.inv(Z))*.5;
    g+=ground-Z;
    V force=(b.shell.fixtureImpulse()-a.shell.fixtureImpulse())*(.001/spec::tick);
    if(test==Study::Wall)return {-g.x,-force.x,-g.z};
    double load=-force.y;
    if(test==Study::Mobile){
        auto& t=b.trolley;
        load=dot(a.trolley.v-t.v,heading(.5*(a.trolley.yaw+t.yaw)))*t.mass()*.001/spec::tick;
    }
    return {-g.y,load,-g.x};
}
}
void Pulse::finish(){
    // Symmetric Gaussian, sigma 3 ms, +/- 12 ms support. Applied identically
    // to both sources. A plotting filter, not an SAE channel class.
    for(int i=0;i<bins;i++){
        PulseSample out{};
        double total=0;
        for(int k=-6;k<=6;k++){
            double w=smoothing(k);
            out=out+binsRaw[clamp(i+k,0,bins-1)]*w;
            total+=w;
        }
        filtered[i]=out*(1./total);
    }
    for(int j=0;j<channelLimit;j++){
        auto& s=stats[j];s={};
        double weight=0;
        for(int i=begin;i<end;i++){
            double v=filtered[i][j];
            s.area+=binsRaw[i][j]*.002*(j==1?1.:gravity);
            s.rms+=sq(v);
            s.mid+=max(0.,v)*ms(i);weight+=max(0.,v);
            if(abs(v)>abs(s.peak)){s.peak=v;s.at=ms(i);}
        }
        s.rms=std::sqrt(s.rms/(end-begin));
        s.mid/=max(weight,1.e-9);
    }
}
PulseSample Pulse::sample(double time)const{
    if(time<ms(0)||time>ms(bins-1))return {};
    double x=(time-ms(0))*.5;
    int i=clamp(int(x),0,bins-2);
    return filtered[i]*(1.-(x-i))+filtered[i+1]*(x-i);
}
void WallPair::add(const WallPair& other,double scale){
    for(int j=0;j<WallGrid::size;++j){
        model.cell[j]+=scale*other.model.cell[j];
        record.cell[j]+=scale*other.record.cell[j];
    }
    model.outside+=scale*other.model.outside;
}
bool WallHistory::usable(int j){return j>=0&&j<WallGrid::size&&cells[j].available;}
void WallHistory::read(const ImpactClip& c){
    raw.assign(Pulse::bins,{});
    filtered.assign(Pulse::bins,{});
    impulse.assign(Pulse::bins,{});
    if(c.frames.size()<2){*this={};return;}
    for(int i=0;i<Pulse::bins;++i){
        double t=relativeIndex(c,i);
        int k=clamp(int(t),0,int(c.frames.size())-2);
        double fraction=sat(t-k);
        auto& a=c.frames[k].shell.wall;
        auto& b=c.frames[k+1].shell.wall;
        auto& d=c.frames[min(k+2,int(c.frames.size())-1)].shell.wall;
        auto force=[&](double v,double w,double x){
            return mix(w-v,x-w,fraction)*(.001/spec::tick);
        };
        auto& s=raw[i];
        s.model.outside=force(a.outside,b.outside,d.outside);
        for(int j=0;j<WallGrid::size;j++){
            s.model.cell[j]=force(a.cell[j],b.cell[j],d.cell[j]);
            s.record.cell[j]=cells[j].force[i]*.00001;
        }
        if(i>Pulse::begin){
            impulse[i]=impulse[i-1];
            if(i<=Pulse::end)impulse[i].add(raw[i-1],2.);
        }
    }
    double norm=0.;
    for(int k=-6;k<=6;k++)norm+=smoothing(k);
    for(int i=0;i<Pulse::bins;++i)for(int k=-6;k<=6;k++)
        filtered[i].add(raw[clamp(i+k,0,Pulse::bins-1)],smoothing(k)/norm);
}
WallPair WallHistory::sample(double ms,bool cumulative)const{
    WallPair value{};
    if(!*this)return value;
    if(!cumulative&&(ms<Pulse::ms(0)||ms>Pulse::ms(Pulse::bins-1)))return value;
    const auto& data=cumulative?impulse:filtered;
    double f=clamp(.5*(ms-(cumulative?0.:1.))+Pulse::begin,0.,double(Pulse::bins-1));
    int i=min(int(f),Pulse::bins-2);
    value.add(data[i],1.-(f-i));value.add(data[i+1],f-i);
    return value;
}
void PoleSlice::add(const PoleSlice& s,double f){
    for(int k=0;k<PoleGrid::cells;k++){
        model[k]+=s.model[k]*f;
        record[k]+=s.record[k]*f;
    }
    float weight=float(f);
    for(int k=0;k<PoleGrid::size;k++)print[k]+=s.print[k]*weight;
}
void PoleHistory::read(const ImpactClip& c){
    *this={};
    if(c.frames.size()<2)return;
    auto& end=c.frames.back().shell.pole;
    auto& start=c.frames.front().shell.pole;
    if(end.normal<=start.normal)return;
    measured=c.spec.load.study==Study::Pole;
    axis=measured?-Y:unit((end.sum()-start.sum()).flat());
    raw.resize(Pulse::bins);filtered.resize(Pulse::bins);impulse.resize(Pulse::bins);
    // Area-preserving resampling from the stored substep integrals.
    // Times beyond the available clip carry no new impulse.
    for(int i=0;i<Pulse::bins;++i){
        double t=relativeIndex(c,i),fraction=t-std::floor(t);
        int k=int(std::floor(t));
        auto fetch=[&](int n)->const PoleGrid&{return c.frames[clamp(n,0,c.end())].shell.pole;};
        auto& a=fetch(k);auto& b=fetch(k+1);auto& d=fetch(k+2);
        double w=.001/spec::tick;
        for(int j=0;j<PoleGrid::cells;++j){
            raw[i].model[j]=dot(axis,mix(b.pickup[j]-a.pickup[j],d.pickup[j]-b.pickup[j],fraction))*w;
            if(measured)raw[i].record[j]=pins[j][i]*1.e-5;
        }
        for(int j=0;j<PoleGrid::size;++j)
            raw[i].print[j]=float(mix(b.print[j]-a.print[j],d.print[j]-b.print[j],fraction)*w);
        if(i>Pulse::begin){
            impulse[i]=impulse[i-1];
            if(i<=Pulse::end)impulse[i].add(raw[i-1],spec::tick*1000.);
        }
    }
    double norm=0.;
    for(int k=-6;k<=6;k++)norm+=smoothing(k);
    for(int i=0;i<Pulse::bins;++i)for(int k=-6;k<=6;k++)
        filtered[i].add(raw[clamp(i+k,0,Pulse::bins-1)],smoothing(k)/norm);
}
PoleSlice PoleHistory::sample(double ms,bool cumulative)const{
    PoleSlice s{};
    if(!*this||(!cumulative&&(ms<Pulse::ms(0)||ms>Pulse::ms(Pulse::bins-1))))return s;
    auto& data=cumulative?impulse:filtered;
    double t=clamp(.5*(ms-(cumulative?0.:1.))+Pulse::begin,0.,double(Pulse::bins-1));
    int i=min(int(t),Pulse::bins-2);
    s.add(data[i],1.-(t-i));s.add(data[i+1],t-i);
    return s;
}
V Pickup::position(const ImpactFrame& f)const{
    V p=at+field.sum(f.flex.x);
    if(point>=0)p+=f.point[point].displacement;
    return p;
}
double Pickup::reading(const State& a,const State& b,V before,V after)const{
    // The accelerometer follows its mounting point. A local pickup on
    // a collapsing part also sees its velocity relative to the body.
    // Rotation of a torn sensor bracket is unknown. Use vehicle axes.
    auto velocity=[&](const State& s,V centre){
        auto& f=s.shell.impactFrame;
        if(point>=0&&f.shed[point]==ImpactFrame::independent){
            auto& m=f.parts[int(frameDef().part[point])];
            return m.v+cross(m.spin(),m.pose.r*(at+contactTravel(f,point)-m.center));
        }
        V v=field.sum(f.flex.v);
        if(point>=0)v+=f.point[point].velocity;
        return s.v+s.body.r*(cross(s.w,position(f)-centre)+v);
    };
    V specific=(velocity(b,after)-velocity(a,before))/(gravity*spec::tick)+Z;
    return Z[axis]-.5*(a.body.r.inv(specific)[axis]+b.body.r.inv(specific)[axis]);
}
void Instruments::read(const ImpactClip& c){
    wall={};
    pole.read(c);
    count=3;
    study=instrumented(c.spec.load.study)?c.spec.load.study:Study::None;
    if(!*this||c.frames.size()<2){study=Study::None;return;}
    Mass body=ledger(c.spec.load);
    mass=body.kg+4*spec::wheelMass;
    cg=(body.kg*body.center.x+2*spec::wheelMass*spec::base)/mass;
    // Staggering is necessary here. Simulated sensor values are means over
    // the interval between consecutive stored states. Use the actual first
    // contact from the solver, never the location of the measured peak.
    std::vector<PulseSample> sim;
    Shape sensor=basis({cg,0.,.31});
    const auto& d=frameDef();
    auto install=[&](int number,int axis,const char* name,V position,Zone part=Zone::Count){
        auto& u=instruments[count++-3];
        u={number,axis,name,position};
        if(part!=Zone::Count){
            double best=1.e30;
            for(int j=d.outer;j<int(d.patch.size());j++)if(d.patch[j].zone==part){
                double gap=norm2(d.patch[j].at-position);
                if(gap<best){best=gap;u.at=d.patch[j].at;u.point=j;}
            }
        }
        u.field=basis(u.at);
    };
    if(study==Study::Wall){
        Shape left=basis({.23,.77,.303}),right=basis({.23,-.77,.303});
        for(int i=0;i<nFlex;i++)sensor.u[i]=(left.u[i]+right.u[i])*.5;
        install(96,0,"Front unit X",{2.868,0.,.288},Zone::FrontDrive);
    }else{
        bool pole=study==Study::Pole;
        install(pole?25:46,1,"Low B-pillar Y",{1.12,.79,.48},Zone::BPost);
        install(pole?26:47,1,"Mid B-pillar Y",{1.10,.79,.78},Zone::BPost);
        install(pole?22:44,1,"Low A-pillar Y",{2.32,.77,.48},Zone::APost);
        install(pole?23:45,1,"Mid A-pillar Y",{2.33,.77,.78},Zone::APost);
        install(pole?32:40,1,"Right sill Y",{pole?1.13:.49,-.78,.26},Zone::Sill);
        install(pole?34:54,1,"Rear floor Y",{0.,0.,.37});
        install(pole?19:35,2,"Vehicle CG Z",body.center);
        instruments[count-4].field=sensor;
        if(pole){
            install(24,1,"B-pillar sill Y",{1.13,.78,.26},Zone::Sill);
            install(21,1,"A-pillar sill Y",{2.31,.78,.26},Zone::Sill);
        }
    }
    V centre=carriedMass(c.spec.load,c.frames.front().shell.impactFrame).center;
    for(int i=0;i<c.end();++i){
        auto& a=c.frames[i];auto& b=c.frames[i+1];
        V next=carriedMass(c.spec.load,b.shell.impactFrame).center;
        auto row=input(a,b,study,body.center,sensor,centre,next);
        for(int k=0;k<count-3;k++)row.local[k]=instruments[k].reading(a,b,centre,next);
        centre=next;
        sim.push_back(row);
    }
    for(int i=0;i<Pulse::bins;i++){
        double t=relativeIndex(c,i);
        int k=clamp(int(t),0,int(sim.size())-1);
        double fraction=sat(t-k);
        model.binsRaw[i]=sim[k]*(1.-fraction)+sim[min(k+1,int(sim.size())-1)]*fraction;
        record.binsRaw[i]=calibration[int(study)-1][i];
    }
    model.finish();
    record.finish();
    if(study==Study::Wall)wall.read(c);
}
const char* Instruments::channel(int id)const{
    if(auto p=station(id))return p->name;
    if(id==1)return study==Study::Pole?"Pole FY":study==Study::Wall?"Wall FX*":"Cart AX × mass";
    if(id==0)return study==Study::Wall?"Rear sills X":"Vehicle CG Y";
    return study==Study::Wall?"Rear sills Z":"Vehicle CG X";
}
double Instruments::difference(int id)const{
    double sum=0;
    for(int i=Pulse::begin;i<Pulse::end;i++)
        sum+=sq(model.filtered[i][id]-record.filtered[i][id]);
    return std::sqrt(sum/(Pulse::end-Pulse::begin));
}
}

