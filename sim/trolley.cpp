#include "facet.hpp"
#include "trolley.hpp"
namespace pg {
namespace {
// One effective degree of freedom per patch, in addition to the rolling
// cart's translation and yaw. Set advances on the return to the loading
// surface. A previously crushed cell unloads along its elastic slope.
// Effective axial and facing stiffness (N/m), and velocity loss (N·s/m).
// The facing shares load between blocks but retains a permanent imprint.
struct Facing {double mass,elastic,damping,skin;};
Facing material(const Trolley& t){
    return t.crab()?Facing{.114,340000.,3.5,36000.}:Facing{.224,540000.,27.,38000.};
}
}
double Trolley::recess(int i)const{
    if(!side())return 0;
    double u=abs(pitchU(i)),z=pitchZ(i);
    if(crab())return z>=.3302&&z<.5334?0.:.1016;
    return (u<.61&&z<.550&&z>=.349?0.:.060)+max(0.,u-.742);
}
double Trolley::forceLimit(int i,double q)const{
    double area=stepU()*stepZ();
    if(crab()){
        // US Part 587 side face. Effective plateau within the specified
        // 45 +/- 2.5 psi band. The core compacts before the bumper.
        bool rail=recess(i)==0;
        double pressure=.299;
        if(rail)pressure=mix(pressure,1.689,smooth(.297,.335,q));
        pressure+=3.13*sq(max(0.,q-(rail?.355:.275))/.073);
        return pressure*1.e6*area;
    }
    if(!side()){
        // TB022, layers C, B, A. Effective layer transitions approximate
        // compaction of the successive blocks, with a steep final knee.
        double middle=.686+.334*sat((q-.195)/.35);
        double pressure=mix(.325,middle,smooth(.166,.208,q));
        pressure=mix(pressure,1.625,smooth(.516,.564,q));
        pressure+=2.96*sq(max(0.,q-.62)/.087);
        return pressure*1.e6*area;
    }
    // Six TB014 zones. Normalise a representative dynamic loading curve
    // by each block's area. The front rail engages ahead of the top row.
    double u=abs(pitchU(i)),z=pitchZ(i);
    bool inner=u<.25;
    double block=(inner?.5:.6)*.25;
    double f;
    if(z>.55){
        f=inner?4.7+92.*max(0.,q-.068):3.6+124.*max(0.,q-.054);
    }else{
        f=inner?10.2+236.*q:13.6+188.*q;
        if(!recess(i))f+=11.*smooth(.03,.13,q);
    }
    f+=230.*sq(max(0.,q-.307)/.079);
    return (f*1000./block)*area;
}
void Trolley::start(TrolleyType which,V target,double speed,double approach){
    *this={};kind=which;
    yaw=side()?-pi/2:pi;
    auto r=rz(yaw);
    v=(crab()?heading(yaw-27.*deg):r.a)*speed;
    center=target.flat()+Z*.5-r.a*face()-v*approach-r.b*transverse();
    energy=kinetic();
}
void Trolley::predict(double dt){
    reaction={};torque=0;
    if(!enabled())return;
    int w=columns(),n=w*rows;
    auto [cellMass,elastic,damping,skin]=material(*this);
    for(int i=0;i<n;++i){
        auto& b=cells[i];
        double d=b.compression-b.set;
        double force=elastic*d;
        double limit=forceLimit(i,b.set);
        if(force>limit){
            double delta=(force-limit)/elastic;
            b.set+=delta;b.work+=limit*delta;work+=limit*delta;
            maxSet=max(maxSet,b.set);force=limit;
        }
        // Thin continuous cover plate bridging neighbouring honeycomb.
        auto bend=[&](int j){return skin*(b.compression-cells[j].compression);};
        if(i%w>0)force+=bend(i-1);
        if(i%w<w-1)force+=bend(i+1);
        if(i>=w)force+=bend(i-w);
        if(i<n-w)force+=bend(i+w);
        b.v=(b.v*cellMass-dt*force)/(cellMass+dt*damping);
        b.load=0;
    }
}
TrolleyFace::TrolleyFace(const Trolley& t,const Pose& car){
    if(!t.enabled())return;
    frame={car.local(t.center),car.r.transpose()*rz(t.yaw)};
    angular=car.r.inv(Z*t.spin);velocity=car.r.inv(t.v);
    for(int i=0;i<t.size();++i)depth[i]=t.cells[i].compression+t.recess(i);
}
bool TrolleyFace::sample(const Trolley& t,V x,double radius,double margin,Footprint& hit)const{
    V q=frame.local(x);
    double d=q.x-t.face(),limit=radius+margin;
    double rear=-t.depth()-.086-d;
    if(d>limit||rear>limit)return false;
    double u=q.y-t.transverse()+t.width()*.5,z=q.z+.5-t.low();
    double du=u-clamp(u,0.,t.width()),dz=z-clamp(z,0.,t.height());
    if(sq(du)+sq(dz)>sq(limit))return false;
    int w=t.columns(),h=Trolley::rows;
    double dx=t.stepU(),dy=t.stepZ();
    auto surf=[&](double u,double z){
        double i=clamp(u/dx-.5,0.,double(w-1)),j=clamp(z/dy-.5,0.,double(h-1));
        int a=min(int(i),w-2),b=min(int(j),h-2),k=a+w*b;
        double s=i-a,v=j-b;
        return s+v<1.?depth[k]*(1.-s-v)+depth[k+1]*s+depth[k+w]*v:
            depth[k+1+w]*(s+v-1.)+depth[k+1]*(1.-v)+depth[k+w]*(1.-s);
    };
    double face=d+surf(u,z);
    bool inside=du==0&&dz==0&&face<=0&&rear<=0;
    double range=inside?-face+1.e-7:limit;
    double best=range*range;
    V distance{},fallback=X,bc{};
    int idx[3]={};bool found=false;
    // The four edges are closed down to the mounting plate. Handle the
    // side faces even when the centre moves inside the projected outline.
    if(!inside&&face<=0){
        distance={max(0.,rear),-du,-dz};best=norm2(distance);found=true;range=sqrt(best);
    }else if(inside){
        if(-rear<range){range=-rear;best=rear*rear;found=true;distance=X*rear;fallback=-X;}
        auto edge=[&](double a,V dir){
            if(a>range||a*a>=best)return;
            V p=dir*a;
            if(d+surf(u+p.y,z+p.z)>0)return;
            distance=p;best=a*a;fallback=dir;found=true;range=a;
        };
        edge(u,-Y);edge(t.width()-u,Y);edge(z,-Z);edge(t.height()-z,Z);
    }
    // Distance to the actual facets, not the height interpolated directly
    // beneath the patch. The latter can jump by the whole crush stroke as
    // a glancing blow crosses a steep fold. Prune by the current distance.
    auto cell=[](double t,double increment,int n){return clamp(int(t/increment+.5)-1,-1,n-1);};
    int i0=cell(u-range,dx,w),i1=cell(u+range,dx,w);
    int j0=cell(z-range,dy,h),j1=cell(z+range,dy,h);
    for(int j=j0;j<=j1;++j){
        int lo=clamp(j,0,h-1)*w,hi=clamp(j+1,0,h-1)*w;
        double z0=max(0.,(j+.5)*dy)-z,z1=min(t.height(),(j+1.5)*dy)-z;
        double lowerZ=sq(max({0.,z0,-z1}));
        if(lowerZ>best)continue;
        for(int i=i0;i<=i1;++i){
            double y0=max(0.,(i+.5)*dx)-u,y1=min(t.width(),(i+1.5)*dx)-u;
            double lower=lowerZ+sq(max({0.,y0,-y1}));
            if(lower>best)continue;
            int left=clamp(i,0,w-1),right=clamp(i+1,0,w-1);
            int k0=lo+left,k1=lo+right,k2=hi+left,k3=hi+right;
            V a{-d-depth[k0],y0,z0},b{-d-depth[k1],y1,z0};
            V c{-d-depth[k2],y0,z1},e{-d-depth[k3],y1,z1};
            auto faceTest=[&](V a,V b,V c,int i,int j,int k){
                if(lower+sq(max({0.,min({a.x,b.x,c.x}),-max({a.x,b.x,c.x})}))>best)return;
                V g=facetWeights(a,b,c);
                V p=a*g.x+b*g.y+c*g.z;
                double d2=norm2(p);
                if(d2>=best)return;
                best=d2;distance=p;found=true;
                fallback=unit(cross(b-a,c-a));
                bc=g;idx[0]=i;idx[1]=j;idx[2]=k;
            };
            faceTest(a,b,c,k0,k1,k2);
            faceTest(e,c,b,k3,k2,k1);
        }
    }
    if(!found)return false;
    double gap=sqrt(best)*(inside?-1:1);
    hit.gap=gap-radius;
    if(hit.gap>=margin)return false;
    V normal=abs(gap)<1.e-10?fallback:distance/(-gap);
    double relative=0,inverse=0;
    for(int i=0;i<3;i++){
        for(int j=0;j<i;++j)if(idx[j]==idx[i]){bc[i]+=bc[j];bc[j]=0;}
    }
    for(int i=0;i<3;i++){
        hit.index[i]=idx[i];hit.weight[i]=bc[i];
        relative+=bc[i]*t.cells[idx[i]].v;
        inverse+=sq(bc[i]);
    }
    hit.normal=frame.r*normal;hit.arm=x-frame.p-hit.normal*radius;
    hit.rigid=velocity+cross(angular,hit.arm);
    hit.velocity=hit.rigid-frame.r.a*relative;
    hit.invMass=sq(normal.x)*inverse/material(t).mass+(1.-sq(normal.z))/t.mass()+
        sq(dot(frame.r.c,cross(hit.arm,hit.normal)))/t.inertia();
    return true;
}

void Trolley::apply(const Footprint& hit,V reactionOnCar,M body,double dt){
    V force=body*(-reactionOnCar);
    auto face=material(*this);
    torque+=cross(body*hit.arm,force).z;
    reaction+=force;
    double f=-dot(force,heading(yaw));
    for(int k=0;k<4;k++){
        auto& b=cells[hit.index[k]];
        double p=f*hit.weight[k];
        b.load+=p;
        double available=depth()-recess(hit.index[k])-.012;
        b.v=clamp(b.v+p*(dt/(face.mass+face.damping*dt)),-b.compression/dt,(available-b.compression)/dt);
    }
}
void Trolley::solve(std::span<FaceConstraint> contacts,M body,double dt){
    if(contacts.empty())return;
    V axis=body.inv(heading(yaw));
    double velocity[rows*cols],upper[rows*cols];
    for(int i=0;i<size();++i){
        velocity[i]=cells[i].v;
        upper[i]=(depth()-recess(i)-.012-cells[i].compression)/dt;
    }
    auto face=material(*this);
    double inverse=dt/(face.mass+face.damping*dt);
    auto travel=[&](const Footprint& h){
        double v=0;
        for(int k=0;k<3;k++)v+=cells[h.index[k]].v*h.weight[k];
        return v;
    };
    // Several body points can press the same crushed foil, particularly
    // beneath the bumper reinforcement. Iterate their normal springs and
    // projected friction together. Updating only one side of the interface
    // leaves other points sliding against an obsolete face velocity.
    for(int iter=0;iter<6;++iter){
        double change=0.;
        for(size_t n=0;n<contacts.size();++n){
            auto& c=contacts[iter%2?contacts.size()-n-1:n];
            auto& h=c.contact;
            V normal=h.normal;
            double support=0;
            for(int j=0;j<3;j++)support+=sq(h.weight[j]);
            double response=support*inverse,component=dot(axis,normal);
            V velocityNow=c.freeVelocity-h.rigid+c.reaction*c.compliance+axis*travel(h);
            double vn=dot(velocityNow,normal);
            double old=dot(normal,c.reaction);
            double impedance=c.k*dt+c.viscous;
            double mobility=c.compliance+response*sq(component);
            double dn=(-h.gap*c.k-vn*impedance-old)/(1.+impedance*mobility);
            double beyond=-h.gap-(vn+dn*mobility)*dt-c.knee;
            if(beyond>0)dn+=beyond*c.hard/(1.+(impedance+dt*c.hard)*mobility);
            double next=max(0.,old+dn);
            if(h.gap+vn*dt>0&&old<=0)next=0;
            V updated{};
            if(next>0){
                V tangential=reject(c.reaction,normal);
                V predicted=velocityNow+axis*(response*component*(next-old));
                V slip=reject(predicted,normal);
                double capForce=c.mu*next;
                double mobility=c.compliance+response*(1.-sq(component));
                V drag=cap((tangential*mobility-slip)/(mobility+.135/capForce),capForce);
                updated=normal*next+drag;
            }
            V delta=updated-c.reaction;
            change=max(change,norm2(delta));c.reaction=updated;
            double along=dot(delta,axis);
            for(int j=0;j<3;++j)if(h.weight[j]>0){
                int i=h.index[j];
                auto& b=cells[i];
                b.load+=along*h.weight[j];
                b.v=clamp(velocity[i]+inverse*b.load,-b.compression/dt,upper[i]);
            }
        }
        if(change<.01)break;
    }
    for(auto& c:contacts){
        auto& h=c.contact;
        h.velocity=h.rigid-axis*travel(h);
        V force=body*(-c.reaction);
        torque+=cross(body*h.arm,force).z;
        reaction+=force;
    }
}
void Trolley::integrate(double dt){
    if(!enabled())return;
    double total=0;
    double damping=material(*this).damping;
    int n=size();
    for(int i=0;i<n;i++){
        auto& b=cells[i];
        b.compression+=dt*b.v;
        double available=depth()-recess(i)-.012;
        if(b.compression>=available){b.compression=available;b.v=min(0.,b.v);}
        if(b.compression<=0){b.compression=0.;b.v=max(0.,b.v);}
        total+=b.load;
        loss+=damping*sq(b.v)*dt;
    }
    peakLoad=max(peakLoad,total);
    impulse+=reaction*dt;
    v+=reaction.flat()*(dt/mass());
    spin+=torque*(dt/inertia());
    center+=v*dt;yaw+=spin*dt;
}
bool Trolley::healthy()const{
    if(kind>TrolleyType::Crab||!std::isfinite(work)||!std::isfinite(maxSet))return false;
    if(!(norm2(center)<1e14&&norm2(v)<1e5&&abs(spin)<500&&abs(yaw)<1e6))return false;
    for(auto& c:cells)if(!(c.compression>=0&&c.compression<.81&&c.set>=0&&c.set<.81&&abs(c.v)<600&&std::isfinite(c.work)))return false;
    return true;
}
}
