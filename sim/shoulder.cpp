#include "structure.hpp"
#include "flat150.hpp"
namespace pg {
namespace {
// Convex casing = a thin tread disc + crowned sidewall + shoulder radius.
// Two flattened ellipsoids make the force application point continuous
// across both the tread and the sidewall. The sum has the specified OD and
// section width even when deflated. The axle and normal are unit vectors.
constexpr double shoulder=.022,bow=.007,crown=.004;
struct Casing {
    V a;
    double disc,side;
    Casing(V axis,double r):a(axis),disc(sq(r-shoulder-crown)),side(sq(.5*spec::section-shoulder-bow)){}
    double height(V n)const{
        double y=sq(dot(a,n)),x=max(0.,1.-y);
        return shoulder+sqrt(disc*x+sq(bow)*y)+sqrt(sq(crown)*x+side*y);
    }
    V arm(V n)const{
        V y=a*dot(a,n),x=n-y;
        return -n*shoulder-(x*disc+y*sq(bow))/sqrt(disc*norm2(x)+sq(bow)*norm2(y))
                         -(x*sq(crown)+y*side)/sqrt(sq(crown)*norm2(x)+side*norm2(y));
    }
};
struct Flat {
    Casing tyre;
    V u{};
    double k=0;
    Flat(V axis,double radius,V strain):tyre(axis,radius),k(norm(strain)){
        if(k>0)u=strain/k;
    }
    V arm(V n)const{
        constexpr double root=WheelForm::root;
        // Maximise -n.p over the compressed shape. On the folded sector
        // the search direction is transformed by the transpose of its
        // linear map. A maximum on the crease uses the common tangent.
        V tip=tyre.arm(n);
        if(!k||dot(tip,u)<=root)return tip;
        V change=u*(k*dot(u,n));
        V other=tyre.arm(unit(n-change));
        double d=dot(other,u)-root;
        if(d>=0.)return other-u*(k*d);
        double low=0.,high=1.;
        for(int i=0;i<18;++i){
            double mid=.5*(low+high);
            other=tyre.arm(unit(n-change*mid));
            if(dot(other,u)>root)low=mid;else high=mid;
        }
        return other+u*(root-dot(other,u));
    }
    double height(V n)const{return k?-dot(n,arm(n)):tyre.height(n);}
};
}
V tyreSupport(V axis,double radius,V normal){
    return Casing(axis,radius).arm(normal);
}
V foldedSupport(V axis,double radius,V normal,V strain){
    return Flat(axis,radius,strain).arm(normal);
}
void WheelForm::press(const M& spin,V n,V arm,double depth,double force){
    if(force>pressure){
        pressure=force;normal=n;face=max(.043,-dot(arm,n)-depth);
    }
    // Crushing the air volume alone is recoverable. Beyond the bead the
    // rim gives. Estimate the radial metal set at the tread radius, allowing
    // for the existing flat spot. The surviving crush rotates with the hub.
    if(force<91000.||depth<.051)return;
    V contact=spin.inv(-n);
    double side=abs(contact.y);
    contact.y=0.;double radial=norm(contact);
    if(radial<.48)return;
    V u=contact/radial;
    double alignment=stroke?dot(u,axis):1.;
    if(alignment<=.48)return;
    double reach=(depth-.014*side)/radial;
    double inc=reach-.114-(1.-alignment)*.085-.86*stroke;
    if(inc<=0.)return;
    if(!stroke)axis=u;
    double advance=clamp(inc/1.86,0.,.122-stroke);
    stroke+=advance;
    work+=force*advance*alignment*radial;
}
WheelHit wheelHit(V hub,V axis,double radius,const Object& o,double crush,V strain){
    // Find the separating plane with largest signed gap. The radial plane
    // through the hub is sufficient for a point. It gives a false spring
    // preload for a tyre that is still clear of a pole or a wall corner.
    auto near=nearestPoint(hub,o,crush);
    if(near.gap>radius+.026)return {{},{},near.gap-radius-.026};
    M R=o.rotation();
    V c=R.inv(hub-o.center),h=o.half,a=R.inv(axis);
    if(o.kind==Solid::Foam){c.x-=.5*crush;h.x-=.5*crush;}
    Flat body(a,radius,R.inv(strain));
    double best=-1.e6;
    V n{};
    auto probe=[&](V t){
        double width=h.z*abs(t.z)+(o.edge()?Flat150::support(t,o.edge()):
            o.round()?h.x*sqrt(sq(t.x)+sq(t.y)):h.x*abs(t.x)+h.y*abs(t.y));
        double gap=dot(t,c)-width-body.height(t);
        if(gap>best){best=gap;n=t;}
    };
    probe(R.inv(near.normal));
    auto result=[&](){return WheelHit{R*n,R*body.arm(n),best};};
    if(best>0)return result();
    // Planar faces cover most wall strikes, including the crown moving
    // off centre under camber. Only edges need the support search.
    V q=c+body.arm(n);
    if(!o.round()&&!o.edge()&&((abs(n.x)>.999999999&&abs(q.y)<=h.y&&abs(q.z)<=h.z)||
                     (abs(n.y)>.999999999&&abs(q.x)<=h.x&&abs(q.z)<=h.z)||
                     (abs(n.z)>.999999999&&abs(q.x)<=h.x&&abs(q.y)<=h.y)))return result();
    auto ring=[&](V u,V v){
        static const std::array<V,16> dirs=[](){
            std::array<V,16> t{};
            for(int j=0;j<16;++j)t[j]=heading(j*pi/8.);
            return t;
        }();
        for(auto t:dirs)probe(u*t.x+v*t.y);
        V s=unit(u*dot(u,a)+v*dot(v,a),u);
        probe(s);probe(-s);probe(cross(cross(u,v),s));probe(cross(s,cross(u,v)));
    };
    ring(X,Y);
    if(o.edge()){
        for(int i=1;i<Flat150::count;++i){
            V t=Flat150::vertices[(i+1)%Flat150::count]-Flat150::vertices[i];
            probe(Flat150::mirror(unit(-left(t)),o.edge()));
        }
    }
    if(best>0)return result();
    bool rim=abs(c.z)+body.height(Z)>h.z;
    if(rim){
        ring(Y,Z);ring(Z,X);probe(a);probe(-a);
        for(int i:{-1,1})for(int j:{-1,1})for(int k:{-1,1})probe(unit(V{double(i),double(j),double(k)}));
    }
    // Normals on a cylinder and edge planes are refined directly on their
    // great circles. At a finite rim or vertex the normal can also tilt.
    // Halve a tangent-space trust region when no direction improves.
    double r=.23;
    for(int it=0;it<56&&r>2.e-8;++it){
        V d=n;
        double before=best;
        V e=unit(cross(Z,d),X);
        probe(unit(d+e*r));probe(unit(d-e*r));
        if(rim){
            V t=cross(d,e);
            probe(unit(d+t*r));probe(unit(d-t*r));
            if(d.z!=0&&abs(d.z)<1.&&best==before){
                probe(unit(d+(t+e)*r));probe(unit(d-(t+e)*r));
                probe(unit(d+(t-e)*r));probe(unit(d-(t-e)*r));
            }
        }
        if(best>0)break;
        if(best==before)r*=.5;
    }
    return result();
}
}
