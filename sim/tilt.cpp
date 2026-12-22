#include "tilt.hpp"

namespace pg::tilt {
namespace {
Deck make(double x,double y,double width,double length,double thick,double degrees,
          double mass,double k,double damping){
    V half{width*.5,length*.5,thick*.5};
    double a=degrees*deg;
    // At either stop the upper lip is 4 mm proud of the flat apron.
    V pin{x,y,.004+half.y*sin(a)-half.z*cos(a)};
    return {pin,half,a,mass*(sq(length)+sq(thick))/12.,k,damping};
}
bool overlap(Pose a,V u,Pose b,V v,double skin){
    V d=a.local(b.p);
    auto h=[&](V n){return abs(dot(n,b.r.a))*v.x+abs(dot(n,b.r.b))*v.y+abs(dot(n,b.r.c))*v.z+skin;};
    if(abs(d.z)>u.z+h(a.r.c)||abs(d.x)>u.x+h(a.r.a)||abs(d.y)>u.y+h(a.r.b))return false;
    d=b.local(a.p);
    auto k=[&](V n){return abs(dot(n,a.r.a))*u.x+abs(dot(n,a.r.b))*u.y+abs(dot(n,a.r.c))*u.z+skin;};
    return abs(d.z)<=v.z+k(b.r.c)&&abs(d.x)<=v.x+k(b.r.a)&&abs(d.y)<=v.y+k(b.r.b);
}
bool distance(V p,double reach,Pose body,V half,int id,Contact& q){
    V r=body.local(p);
    V d{abs(r.x)-half.x,abs(r.y)-half.y,abs(r.z)-half.z};
    double g=max({d.x,d.y,d.z});
    if(g>reach||g>=q.gap)return false;
    V n{};
    bool onTop=d.z>=d.x&&d.z>=d.y&&r.z>=0.&&d.x<=0.&&d.y<=0.;
    if(g>1.e-10){
        n={sign(r.x)*max(0.,d.x),sign(r.y)*max(0.,d.y),sign(r.z)*max(0.,d.z)};
        g=norm(n);
        if(g>reach||g>=q.gap)return false;
        n=n/g;
    }else{
        int i=d.z==g?2:d.x==g?0:1;
        n[i]=r[i]<0.?-1.:1.;
    }
    // Rounded contact at an exposed end belongs to the tire patch.
    // Leaving it to the rim model would load the same patch twice
    // while rolling up the entry bevel from the pavement.
    V normal=body.r*n;
    bool lip=d.x<=0.&&r.z>=half.z&&normal.z>.74;
    q={id,g,normal,id>=0&&(onTop||lip)};
    return true;
}
}
const std::array<Deck,count> decks=[]{
    std::array<Deck,count> out{};
    // Full deck, staggered narrow rails, three successive crossings,
    // a pair of rolling roads and the much heavier launch deck.
    out[0]=make(track[0],155.,4.4,16.,.24,7.8,1970.,54000.,77600.);
    for(int k=0;k<2;k++){
        double side=k?1.:-1.;
        out[1+k]=make(track[1]+side*.792,155.+side*.86,1.08,13.2,.19,7.1,670.,17000.,17400.);
    }
    for(int k=0;k<3;k++)
        out[3+k]=make(track[2],149.+k*17.,3.55,11.8,.20,5.8+k*1.1,1380.+k*140.,28600.,30600.);
    for(int k=0;k<12;k++){
        double side=k%2?1.:-1.;
        out[6+k]=make(track[3]+side*.792,143.+7.25*(k/2)+side*.62,1.36,6.25,.085,
                      3.3+.54*(k/2),525.,8800.,6200.);
    }
    out[18]=make(track[4],193.,4.4,28.,.34,6.1,8020.,127000.,183000.);
    out[19]=make(track[4],224.8,5.6,24.,.32,4.7,12000.,2400000.,2200000.);
    out[19].direction=-1.;
    return out;
}();

bool Bank::present(V p,double reach)const{
    for(auto& d:decks)if(d.close(p,reach))return true;
    return false;
}
bool Bank::overlaps(Pose box,V half,double margin)const{
    double reach=norm(half)+margin;
    for(int i=0;i<count;i++){
        auto& d=decks[i];
        if(!d.close(box.p,reach))continue;
        if(overlap(pose(i),d.half,box,half,margin)||overlap(d.shaft(),d.base(),box,half,margin))return true;
    }
    return false;
}
bool Bank::query(V p,double reach,Contact& q)const{
    q={};
    bool found=false;
    for(int i=0;i<count;i++){
        auto& d=decks[i];
        if(!d.close(p,reach))continue;
        found|=distance(p,reach,pose(i),d.half,i,q);
        if(abs(p.y-d.pin.y)<=reach+.26)
            found|=distance(p,reach,d.shaft(),d.base(),-1,q);
    }
    return found;
}

void Bank::advance(double dt,double ratio){
    // Solve the damped angular momentum equation by implicit midpoint.
    // The unilateral stops remove the residual kinetic energy. Account
    // for the fraction of travel completed before the constraint binds.
    for(unsigned mask=touched;mask;mask&=mask-1){
        int i=__builtin_ctz(mask);
        auto& b=at[i];auto& d=decks[i];
        double j=b.impulse;
        b.moment=j/dt;b.load=b.weight/dt;
        b.impulse=b.weight=0.;
        if(b.tap>0.)b.tap=b.tap<.0001?0.:b.tap*std::exp(-dt*44.);
        double pull=j+dt*d.spring*(.055*d.limit-b.q);
        if(b.w==0.&&((b.q==0.&&pull>=0.)||(b.q==-2.*d.limit&&pull<=0.)))continue;
        // Metered cylinders cushion the last portion of a downstroke.
        // On the return stroke the check valve opens. Increasing leverage
        // close to the stop dissipates energy before the hard limit.
        double toward=(b.w==0.?pull:b.w);
        double fraction=(toward<0.?-b.q:b.q+2.*d.limit)/(2.*d.limit);
        double damping=d.damper*ratio*(1.+3.6*smooth(.70,1.,fraction));
        double c=damping+.5*dt*d.spring;
        double w=b.w+(pull-dt*c*b.w)/(d.inertia+.5*dt*c);
        double speed=.5*(b.w+w);
        double after=clamp(b.q+dt*speed,-2.*d.limit,0.);
        double move=after-b.q;
        bool stop=after==0.||after==-2.*d.limit;
        double work=b.moment*move;
        b.received+=work;
        if(stop){
            double loss=.5*d.inertia*sq(b.w)+work+d.potential(b.q)-d.potential(after);
            b.stops+=max(0.,loss);
            b.tap=max(b.tap,abs(w)*d.half.y);
            w=0.;
        }else b.damping+=dt*damping*sq(speed);
        b.q=after;b.w=w;
    }
}
bool Motion::valid(const Deck& d)const{
    return q>=-2.*d.limit&&q<=0.&&abs(w)<100.&&abs(moment)<1.e11&&abs(load)<1.e10&&
        tap>=0.&&tap<1000.&&damping>=0.&&damping<1.e13&&stops>=0.&&stops<1.e13&&
        abs(received)<1.e13&&abs(impulse)<1.e9&&abs(weight)<1.e9;
}
bool Bank::valid(const Road& road)const{
    if(closed>1||(touched>>count)||(touched&&(!archOpen(road)||closed)))return false;
    for(int i=0;i<count;i++){
        if(touched&(1u<<i)){
            if(!at[i].valid(decks[i]))return false;
        }else if(at[i]!=Motion{})return false;
    }
    return true;
}
}
