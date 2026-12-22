#include "bundles.hpp"
namespace pg::bundles {
namespace {
// Equivalent radial restraint and inter-tire shear. The end stop is
// progressive. Its force is K * (displacement - clearance)^2.
constexpr double holdK=160000.,holdC=1480.,tieK=244000.,tieC=625.,hardK=5.e6;
constexpr double pinch(double d){return max(0.,d-free);}
double stored(double d){
    double p=pinch(d);
    return .5*holdK*sq(d)+hardK/3.*p*p*p;
}
// Evaluate the end-stop force as the difference in stored work divided
// by radial travel. This includes a step crossing the free radius and
// avoids subtracting two nearly equal energies when unloading slowly.
V support(V p,V q,double d,double e){
    double a=pinch(d),b=pinch(e);
    if(!a&&!b)return {};
    double mean=a>0.&&b>0.?a*a+a*b+b*b:(b*b*b-a*a*a)/(e-d);
    return (p+q)*(hardK/3.*mean/(d+e));
}
// Project a velocity into the tangent cone of the disk and wall.
// At their intersection the normals have positive dot product. If
// neither single-plane projection works, both constraints must bind.
V constrained(V v,V p,bool dock){
    if(dock&&p.x>=wall-1.e-10&&v.x>0.){
        V slide{0.,v.y};
        if(norm2(p)<sq(limit)-1.e-10||dot(p,slide)<=0.)return slide;
    }
    if(norm2(p)<sq(limit)-1.e-10||dot(p,v)<=0.)return v;
    V tangent=v-p*(dot(p,v)/norm2(p));
    if(dock&&p.x>=wall-1.e-10&&tangent.x>0.)return {};
    return tangent;
}
V project(V p,bool dock){
    auto q=cap(p,limit);
    if(!dock||q.x<=wall)return q;
    const double extent=std::sqrt(sq(limit)-sq(wall));
    return {wall,clamp(p.y,-extent,extent)};
}
using Row=std::array<V,layers>;
// Linear midpoint system for both axes at once. Exact forward and
// backward elimination keeps the layer interaction symmetric.
struct Links {
    double diag[layers]{},off=0.;
    explicit Links(double dt){
        double w=dt/(2.*mass);
        off=w*(tieC+.5*dt*tieK);
        for(int i=0;i<layers;i++){
            double count=(i>0)+(i+1<layers);
            double a=1.+w*(holdC+.5*dt*holdK)+count*off;
            diag[i]=1./(a-(i?sq(off)*diag[i-1]:0.));
        }
    }
    void solve(Row& rhs)const{
        for(int i=1;i<layers;i++)rhs[i]+=rhs[i-1]*(off*diag[i-1]);
        for(int i=layers-1;i>=0;i--){
            if(i+1<layers)rhs[i]+=rhs[i+1]*off;
            rhs[i]*=diag[i];
        }
    }
};
}
Contact Stack::nearest(V p,double reach)const{
    // One closest point on the visible union, never five impulses on
    // top of one another. Keep the end faces finite. A seam between
    // flush tiers is not a horizontal support inside the rubber.
    Contact result;
    result.gap=reach;
    if(abs(p.z)>.630+reach||norm2(p.flat())>sq(.570+peak+reach))return result;
    for(int i=0;i<layers;i++){
        double v=p.z-z(i),axial=abs(v)-height*.5;
        if(axial>=result.gap&&axial>0.)continue;
        V offset=p.flat()-belts[i].at;
        double radius=norm(offset),radial=radius-.570;
        if(radial>=result.gap)continue;
        V n=radius>1.e-12?offset/radius:X;
        double d=radial;
        if(radial>0.&&axial>0.){
            d=std::sqrt(sq(radial)+sq(axial));
            n=(n*radial+Z*(axial*sign(v)))/d;
        }else if(axial>radial){
            int next=i+(v>=0.?1:-1);
            bool inside=axial<=0.&&next>=0&&next<layers&&norm2(p.flat()-belts[next].at)<sq(.570);
            if(!inside){d=axial;n=Z*double(sign(v));}
        }
        if(d<result.gap)result={n,d,i};
    }
    return result;
}
double Stack::energy()const{
    double e=0.;
    for(int i=0;i<layers;i++){
        auto& b=belts[i];
        e+=.5*mass*norm2(b.v)+stored(norm(b.at));
        if(i)e+=.5*tieK*norm2(b.at-belts[i-1].at);
    }
    return e;
}
double Bank::inverse(int slot,int layer,V axis)const{
    const auto& b=stacks[slot].belts[layer];
    // An impulse that unloads an existing constraint can move freely.
    const bool plane=backed(slot)&&b.v.x>=-1.e-8;
    V p=b.at;
    if(dot(b.at,b.v)<-1.e-8&&norm2(p)>=sq(limit)-1.e-10){
        if(plane&&p.x>=wall-1.e-10)axis.x=min(axis.x,0.);
        return norm2(axis.flat())/mass;
    }
    return norm2(constrained(axis.flat(),p,plane))/mass;
}
void Stack::react(int i,V impulse,bool dock){
    auto& b=belts[i];
    V before=b.v;
    b.v=constrained(before+impulse.flat()/mass,b.at,dock);
    // A force supported immediately by the rigid backing does no
    // work there. Only count the energy that entered the moving belt.
    work+=.5*mass*dot(before+b.v,b.v-before);
    quiet=0.;
}
bool Stack::step(double dt,bool dock){
    Links links(dt);
    Row rhs{},mid{};
    double radius[layers]{},c[layers]{};
    double w=dt/(2.*mass);
    for(int i=0;i<layers;i++){
        auto& b=belts[i];
        radius[i]=norm(b.at);
        // Friction in the folded wall only develops after its inside
        // has reached the post. Use the same coefficient for work and force.
        c[i]=8750.*smooth(free,free+.112,radius[i]);
        rhs[i]=b.v-b.at*(w*holdK);
        if(i){
            V shear=(b.at-belts[i-1].at)*(w*tieK);
            rhs[i]-=shear;
            rhs[i-1]+=shear;
        }
    }
    mid=rhs;links.solve(mid);
    for(int pass=0;pass<14;pass++){
        Row sample=rhs;
        bool active=false;
        for(int i=0;i<layers;i++){
            auto& b=belts[i];auto q=b.at+mid[i]*dt;
            if(radius[i]<=free&&norm2(q)<=sq(free))continue;
            sample[i]-=(support(b.at,q,radius[i],norm(q))+mid[i]*c[i])*w;
            active=true;
        }
        // On the first iteration the linear solution is exact if all
        // five inner walls still have space around the post.
        if(!active&&!pass)break;
        links.solve(sample);
        double error=0.;
        for(int i=0;i<layers;i++)error=max(error,norm2(sample[i]-mid[i]));
        mid=sample;
        if(error<1.e-23)break;
    }
    double v2=0.,d2=0.;
    bool clampStop=false;
    for(int i=0;i<layers;i++){
        auto& b=belts[i];
        b.at+=mid[i]*dt;
        b.v=mid[i]*2.-b.v;
        dissipated+=dt*(holdC+c[i])*norm2(mid[i]);
        if(i)dissipated+=dt*tieC*norm2(mid[i]-mid[i-1]);
        clampStop|=norm2(b.at)>sq(limit)||(dock&&b.at.x>wall);
    }
    if(clampStop){
        double pre=energy();
        for(auto& b:belts){
            b.at=project(b.at,dock);
            b.v=constrained(b.v,b.at,dock);
        }
        // Every position is projected onto the same convex set. This
        // cannot stretch a restraint or separate neighbouring layers.
        bottom+=max(0.,pre-energy());
    }
    for(int i=0;i<layers;i++){
        auto& b=belts[i];
        travel[i]=max(travel[i],min(limit,norm(b.at)));
        peak=max(peak,travel[i]);
        v2=max(v2,norm2(b.v));d2=max(d2,norm2(b.at));
    }
    if(v2<sq(.0005)&&d2<sq(.00001))quiet+=dt;
    else quiet=0.;
    if(quiet<.030)return true;
    dissipated+=energy();
    belts={};quiet=0.;
    return false;
}
bool Stack::valid(bool dock)const{
    if(!(peak>=0.&&peak<=limit&&quiet>=0.&&quiet<.031&&work>=-1.e-5&&
         work<1.e10&&dissipated>=0&&bottom>=0.))return false;
    double high=0.;
    for(int i=0;i<layers;i++){
        auto& b=belts[i];
        if(!((!dock||b.at.x<=wall)&&b.at.z==0.&&b.v.z==0.&&norm2(b.at)<=sq(limit)+1.e-12&&
             norm2(b.v)<1.e6&&travel[i]>=0.&&travel[i]<=limit&&norm(b.at)<=travel[i]+1.e-8))return false;
        high=max(high,travel[i]);
    }
    return peak==high&&abs(work-energy()-dissipated-bottom)<=1.e-5*max(1.,work);
}
void Bank::advance(double dt){
    // Various vehicle paths run at different substep rates. Maintain
    // the same stability bound after a released wheel has left the car.
    int n=max(1,int(std::ceil(dt*4000.-1.e-9)));
    for(auto bits=live;bits;bits&=bits-1){
        int i=std::countr_zero(bits);
        for(int k=0;k<n;k++)if(!stacks[i].step(dt/n,backed(i))){
            live&=~(1u<<i);
            break;
        }
    }
}
Reading::Reading(const Bank& bank){
    for(auto bits=bank.touched;bits;bits&=bits-1){
        const auto& s=bank.stacks[std::countr_zero(bits)];
        peak=max(peak,s.peak);work+=s.work;damping+=s.dissipated;stops+=s.bottom;
        if(!s.peak)continue;
        stored+=s.energy();
        for(int i=0;i<layers;i++){
            const auto v=s.belts[i].at;
            auto& at=i<2?lower:i>2?upper:middle;
            at=max(at,norm(v));
            if(i)shear=max(shear,norm(v-s.belts[i-1].at));
        }
    }
}
bool Bank::valid(const Road& road)const{
    if((touched>>count)||(live&~touched)||(touched&&!yielding(road)))return false;
    for(int i=0;i<count;i++){
        auto& body=stacks[i];uint32_t bit=1u<<i;
        if(touched&bit){
            if(!body.valid(backed(i))||(!(live&bit)&&body.energy()!=0.))return false;
        }else if(body!=Stack{})return false;
    }
    return true;
}
}

