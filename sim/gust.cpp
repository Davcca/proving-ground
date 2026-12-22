#include "gust.hpp"
#include "model.hpp"

namespace pg::gust {
void equip(Site& s){
    for(int i=0;i<count;++i)for(int side:{-1,1}){
        int id=s.place(Solid::Block,position(i,side),dimensions);
        s.objects[id].rack=side*(i+1);
    }
}
double velocity(const Track& track,V p){
    double x=p.x-begin;
    if(!track.enabled||x<0.||x>=length*count)return 0.;
    int i=int(x/length);
    double speed=track.bays[i].mps();
    if(!speed)return 0.;
    // The outlet is uniform behind a screen. Edges grow wider with
    // distance while centreline speed falls. Reach is bounded so an
    // open bay or the next track never inherits a neighbouring jet.
    double travel=outlet+(speed>0.?1.:-1.)*(p.y-center);
    if(travel<=0.||travel>=18.||p.z<=0.||p.z>=4.8)return 0.;
    double spread=.38+travel*.109;
    double edge=abs(p.x-middle(i));
    double along=smooth(min(length*.5,6.4+spread),6.4-spread,edge);
    double up=smooth(.03,.38,p.z)*smooth(min(4.8,3.15+.71*spread),3.12-.72*spread,p.z);
    double profile=smooth(0.,.21,travel)*smooth(18.,10.,travel);
    return speed*along*up*profile/(1.+.00142*travel*travel);
}
Wind measure(const Car& car){
    return measure(car.state,car.spec,car.sprung.center);
}
Wind measure(const State& a,const Setup& c,V massCenter){
    Wind w;
    if(!nearBank(c.road.track,a.body.p,3.2))return w;
    double dx=a.body.p.x-begin;
    if(dx>=0.&&dx<length*count)w.command=c.road.track.bays[int(dx/length)].mps();
    // Keep the original free-air model outside the banks. Integrate
    // just the change in pressure over longitudinal strips at two
    // heights, using each strip's velocity including body rotation.
    // These are estimated effective areas for the demonstration car.
    const V base=a.body.r.inv(a.v-c.road.wind);
    auto resistance=[&](V v){
        double speed=norm(v);
        double lateral=abs(v.y)/max(1.,speed);
        double cdSide=1.37+1.79*lateral*lateral;
        return V{(.493+a.shell.drag)*v.x,cdSide*v.y,.73*v.z}*(-.602*c.drag*speed);
    };
    constexpr std::array<double,8> weights{.088,.121,.137,.151,.152,.147,.122,.082};
    for(int i=0;i<8;i++)for(int row=0;row<2;++row){
        V lever=V{-.947+(i+.5)*.59,0.,row?1.149:.584}-massCenter;
        double flow=velocity(c.road.track,a.body.p+a.body.r*lever);
        if(flow==0.)continue;
        V air=base+cross(a.w,lever);
        V jet=a.body.r.inv(Y*flow);
        double factor=weights[i]*(row?.386:.614);
        V df=(resistance(air-jet)-resistance(air))*factor;
        w.force+=df;w.moment+=cross(lever,df);
        w.mean+=factor*flow;
        if(i>=4)w.front+=flow*factor/.503;
        else w.rear+=flow*factor/.497;
    }
    return w;
}
} // namespace pg::gust
