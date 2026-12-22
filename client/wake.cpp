#include "mesh.hpp"
#include "gust.hpp"
#include "pavement.hpp"
namespace pg::art {
namespace {
void tread(Mesh& marks,const Trail& t,double age,const Road& road,const tilt::Bank& bank){
    if(t.darkness<=.015)return;
    const bool snow=t.material==Surface::Snow,ice=t.material==Surface::Ice,mud=t.material==Surface::Mud;
    const bool gravel=t.material==Surface::Gravel||t.material==Surface::Rock;
    const bool water=t.material==Surface::Water;
    const RGB rubber=water?0xa9d0dc:mud?0x23170e:snow?0x8097b0:ice?0xe5f5ff:gravel?0x543d2b:0x171b1e;
    // The compressed road already contains the tire print. A translucent
    // strip would bridge the rut and float over the pressure footprint.
    if(soil::bed(road,t.a)||soil::bed(road,t.b))return;
    const double half=.5*t.width;
    arch::SurfacePoint a,b;
    bool curved=arch::near(road,t.b,.25)&&arch::query(t.b,.25,b)&&b.face&&b.gap<t.b.z+.001;
    if(curved&&(!arch::query(t.a,.25,a)||!a.face||dot(a.normal,b.normal)<.95))return;
    if(!curved&&t.b.z>1.&&arch::near(road,t.b,2.))return;
    V start=curved?t.a-a.normal*a.gap:t.a,end=curved?t.b-b.normal*b.gap:t.b;
    V n=curved?a.normal:Z,n2=curved?b.normal:Z;
    if(t.plate>=0){
        auto pose=bank.pose(t.plate);
        auto h=tilt::decks[t.plate].half;
        auto map=[&](V p,float along){return pose*V{clamp(p.x-pose.p.x,-h.x+half,h.x-half),along,h.z};};
        start=map(t.a,t.alongA);end=map(t.b,t.alongB);
        if(norm2(end-start)<sq(.006))return;
        n=n2=pose.r.c;
    }
    const V d=unit(cross(n+n2,end-start))*half;
    double fade=smooth(22.,15.,age);
    double amount=t.darkness*fade*(gravel?.84:snow?.54:.75);
    if(water)amount=.43*t.throwAmount*smooth(.98,.18,age);
    else if(t.material==Surface::Wet)amount*=smooth(3.2,1.3,age);
    if(amount<.008)return;
    auto strip=[&](double l,double r,RGB tint,double strength,double z){
        marks.alpha=strength;
        auto on=[&](V p,V normal){
            if(t.plate>=0){
                auto pose=bank.pose(t.plate);
                auto h=tilt::decks[t.plate].half;
                auto q=pose.local(p);
                return pose*V{clamp(q.x,-h.x,h.x),clamp(q.y,-h.y,h.y),h.z+z};
            }
            if(road.track.near(p))return V{p.x,p.y,elevation(road,p)+z};
            return curved?p+normal*z:paving::on(p,z);
        };
        auto k=marks.vertex(on(start+d*l,n),n,{tint,TrailMark},0.,0.);
        marks.vertex(on(start+d*r,n),n,{tint,TrailMark},1.,0.);
        marks.vertex(on(end+d*r,n2),n2,{tint,TrailMark},1.,1.);
        marks.vertex(on(end+d*l,n2),n2,{tint,TrailMark},0.,1.);marks.quad(k,k+1,k+2,k+3);
    };
    if(!water)strip(-1.,1.,rubber,amount,.011);
    else{
        double spread=1.+min(4.5,age*8.);
        for(int s:{-1,1})strip(s*(spread-.77),s*(spread+1.04),rubber,amount*.75,.013);
    }
    if(snow||mud){
        const RGB lip=snow?0xf8fdff:0x916338;
        for(int s:{-1,1})strip(s*.93,s*1.35,lip,.55*amount,.016);
    }
}
void spatter(Mesh& cloud,const Trail& t,V wind,V eye,double age){
    bool snow=t.material==Surface::Snow,ice=t.material==Surface::Ice,mud=t.material==Surface::Mud;
    bool gravel=t.material==Surface::Gravel||t.material==Surface::Rock;
    bool water=t.material==Surface::Water||t.material==Surface::Wet||t.material==Surface::Paint;
    double mist=max(t.smoke,t.throwAmount*(mud?.43:1.));
    if(mist<.04||age>1.82)return;
    uint32_t seq=hash32(uint32_t(t.tick)*7919u+uint32_t(t.wheel));
    auto random=[&](){return noise(++seq);};
    auto billboard=[&](V p,double width,double height,RGB tint,double opacity){
        if(opacity<.004||norm2(p-eye)<.13)return;
        V right=unit(cross(eye-p,Z),X),up=unit(cross(right,eye-p),Z);
        right*=width;up*=height;
        cloud.alpha=sat(opacity);
        cloud.face(p-right-up,p+right-up,p+right+up,p-right+up,{tint,water?Spray:Particle});
    };
    // Pressure and slip set the amount. Use a short ballistic arc for
    // grains or droplets, a longer drag-limited path for airborne dust.
    double life=(gravel||t.smoke>.1?1.52:snow?1.08:.56)*(.71+random()*.46);
    if(age<life){
        double u=age/life,drift=.36*(1.-std::exp(-age*3.));
        V p=t.b+t.scatter*drift+wind*(age-drift)*.57;
        p+=V{random()-.5,random()-.5,.51+random()*.53}*age;
        double radius=(.131+age*(.56+.61*random()))*(.59+.71*mist);
        p.z+=radius*.45;
        RGB color=gravel?0xc0a480:mud?0x74533c:snow||ice?0xe7f5ff:0xcad3dc;
        double haze=snow?.215:gravel?.72:ice?.22:.49;
        if(!water)billboard(p,radius,radius*.85,color,mist*sq(1.-u)*haze);
        else{
            // The tread lifts a sheet before it separates into droplets.
            // Sample along the solved path so it stays continuous at speed.
            for(int j=0;j<4;j++){
                double strength=.35+.86*t.throwAmount;
                V q=mix(t.a,t.b,(j+.155+.69*random())/4.);
                q+=t.scatter*(drift*(.47+.86*random()))+wind*age*.33;
                q+=Z*(.077+.064*random()+age*(.59+1.23*random()));
                q+=V{random()-.5,random()-.5,0.}*(.09+.9*age);
                double broad=(.215+.94*age)*strength*(.84+.37*random());
                billboard(q,broad,broad*(.62+.31*random()),color,mist*sq(1.-u)*.46);
            }
        }
    }
    if(t.throwAmount<.07||age>.91||t.smoke>.8)return;
    const int count=1+int(t.throwAmount*4.);
    const RGB tint=snow?0xf8ffff:gravel?0x987956:mud?0x51331f:0xcbe5fa;
    for(int k=0;k<count;k++){
        double radius=(.01+random()*.039)*(snow?.97:gravel?.82:water?.45:1.);
        V vel=t.scatter*(.46+.76*random());
        vel+=V{random()-.5,random()-.5,.37+random()*.69}*(1.9+2.42*t.throwAmount);
        V p=mix(t.a,t.b,random())+vel*age+Z*(.062-.5*gravity*age*age);
        if(p.z<t.b.z-.06)continue;
        billboard(p,radius,radius*(.87+.28*abs(vel.z-gravity*age)),tint,t.throwAmount*(snow?.49:water?.51:.86)*(1.-.85*age));
    }
}
}
void wheelWake(const Game& g,Effects& fx,V eye){
    const auto& trails=g.run.trails();
    const auto& state=g.shown().state;
    const auto tick=state.tick;
    auto first=std::lower_bound(trails.begin(),trails.end(),tick>11000?tick-11000:0,
              [](const Trail& t,uint64_t when){return t.tick<when;});
    for(auto it=first;it!=trails.end()&&it->tick<=tick;++it){
        const auto& t=*it;
        if(norm2(t.b-eye)>sq(138.))continue;
        const double age=(tick-t.tick)*spec::tick;
        tread(fx.marks,t,age,g.shown().spec.road,state.bridges);
        if(age<1.82){
            auto& road=g.shown().spec.road;
            // Snow and spray pick up the flow above the patch. Bound
            // the influence to their first few metres across the lane.
            V wind=road.wind;
            if(road.track.enabled)wind+=gust::local(road.track,t.b+Z*.38)*(.81/(1.+age*2.6));
            spatter(fx.particles,t,wind,eye,age);
        }
    }
    fx.particles.alpha=fx.marks.alpha=1.;
}
} // namespace pg::art
