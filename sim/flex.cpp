#include "flex.hpp"
#include "distribution.hpp"
#include <vector>
namespace pg {
namespace {
struct Mode {double frequency,damping,participation;};
// Cold undamaged estimates. The coefficient scales both motion and force
// by reciprocity. The same properties apply in the yard and in the rigs.
constexpr Mode modes[nFlex]={
    {33.03,.23613,.96191}, {35.96,.092,1.064}, {76.85,.213,.248}, {39.,.18,.58}, {84.,.22,.44},
    {13.114,.5344,.38821},{38.625,.13232,.63604},{68.992,.20255,.74463},{73.206,.13947,.76929}
};
// Low-order Ritz fields. Bending carriers allow shear as well as rotation
// of their sections. The origin of the elastic field is the mass centroid.
V pattern(int i,V r){
    double x=r.x,y=r.y,z=r.z;
    switch(i){
        case 0:{
            // The strongest early lateral response is in the floor and
            // crossmembers. Sections farther from the sill move less.
            constexpr double a=.60542,b=.16059;
            double u=x+.15,w=z+.16187;
            double f=std::exp(-sq(u/a)-sq(w/b));
            return V{.67995*y*u/sq(a),1.,-.045986*y*w/sq(b)}*f;
        }
        case 1:{
            // A bending mode of the whole floor includes the sills.
            // The slope of its vertical deflection sets the rotation
            // about an estimated neutral axis below the mass centre.
            double slope=2.*x*(1.+1.5*.254*x);
            return {-(z+.129)*slope+.408*sq(x),0.,sq(x)*(1.+.254*x)+2.11*sq(y)};
        }
        case 2:return {x,0.,.304*sq(y)-.005*sq(x)*x};  // longitudinal extension
        case 3:return {0.,-x*z,x*y};          // torsion
        case 4:return Y*y;                     // transverse extension
        default:{
            // Lateral bending and spread of the two door openings. Even
            // and odd shapes let the near side move before the far side.
            // The higher modes resolve local changes of slope at the
            // rails. Projection below removes common rigid and floor motion.
            struct Span {double a,b,c,h,dx,dz;};
            constexpr Span spans[]={
                {.55468,.27416,1.2896,.63862,.1164,.086732},
                {.86385,.48663,1.5397,.70389,-.036461,.055312},
                {.60655,.27564,1.2195,.73547,.069481,.22725},
                {.7846,.46112,1.4488,.68025,-.021086,.0082414}
            };
            const auto& g=spans[i-5];
            double u=x+layout::mid-g.c,w=z+.48772317-g.h;
            double f=std::exp(-sq(u/g.a)-sq(w/g.b));
            double side=i%2?sq(y):y;
            return V{g.dx*y*u/sq(g.a),1.,g.dz*y*w/sq(g.b)}*(side*f);
        }
    }
}
struct Projection {
    struct Field {
        V translation{},rotation{};
        Coordinates overlaps{};
        double scale=1;
        V raw(V r,int i)const{return pattern(i,r)-translation-cross(rotation,r);}
    };
    Field field[nFlex]{};
    V center{};
    Projection(){
        struct Particle {V r;double mass;Shape phi;};
        std::vector<Particle> cloud;
        double total=0,moment=0;
        for(auto& b:layout::hardware)moment+=(b.c.x-layout::mid)*b.kg;
        // Tensor-product three-point Gauss quadrature in each hardware
        // volume. This is the same mass ledger as the rigid dynamics.
        for(auto b:layout::hardware){
            if(b.kg==368)b.c.x-=moment/b.kg;
            for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)for(int k=-1;k<=1;k++){
                V p=b.c+V{i*b.size.x,j*b.size.y,k*b.size.z}*(.5*std::sqrt(.6));
                double m=b.kg*(i?5.:8.)*(j?5.:8.)*(k?5.:8.)/(18.*18.*18.);
                cloud.push_back({p,m,{}});total+=m;center+=p*m;
            }
        }
        center=center/total;
        M inertia=M{}*0.;
        for(auto& p:cloud){p.r-=center;inertia=inertia+parallel(p.r,p.mass);}
        // Remove all rigid motions and orthonormalise the residual fields
        // in the mass inner product. This avoids counting translation and
        // angular momentum a second time in the flexible coordinates.
        for(int i=0;i<nFlex;++i){
            auto& g=field[i];
            for(auto& p:cloud){
                V m=pattern(i,p.r)*p.mass;
                g.translation+=m;g.rotation+=cross(p.r,m);
            }
            g.translation=g.translation/total;
            g.rotation=inertia.inverse()*g.rotation;
            for(auto& p:cloud){
                V d=g.raw(p.r,i);p.phi.u[i]=d;
                for(int j=0;j<i;++j)g.overlaps[j]+=dot(p.phi.u[j],d)*p.mass/total;
            }
            double m=0.;
            for(auto& p:cloud){
                V& d=p.phi.u[i];
                for(int j=0;j<i;++j)d-=p.phi.u[j]*g.overlaps[j];
                m+=p.mass*norm2(d);
            }
            g.scale=sqrt(total/m);
            for(auto& p:cloud)p.phi.u[i]*=g.scale;
        }
    }
    Shape operator()(V p)const{
        V r=p-center;
        Shape s{};
        for(int i=0;i<nFlex;++i){
            auto& g=field[i];
            V d=g.raw(r,i);
            for(int j=0;j<i;++j)d-=s.u[j]*g.overlaps[j];
            s.u[i]=d*g.scale;
        }
        for(int i=0;i<nFlex;++i)s.u[i]*=modes[i].participation;
        return s;
    }
};
}
Shape basis(V p){
    static const Projection projection;
    return projection(p);
}
bool Flexure::valid()const{
    for(int i=0;i<nFlex;++i)if(!(abs(x[i])<1.&&abs(v[i])<400.))return false;
    return true;
}
void Flexure::step(const Coordinates& load,double mass,double dt,double& energy,double& kinetic,double& loss){
    // Implicit midpoint. With a constant applied load over a substep the
    // change in mechanical energy plus viscous loss equals the input work.
    for(int i=0;i<nFlex;++i){
        double w=modes[i].frequency*2.*pi;
        double damping=2.*modes[i].damping*w;
        double mid=(v[i]+.5*dt*(load[i]/mass-sq(w)*x[i]))/(1.+dt*(.5*damping+.25*dt*sq(w)));
        x[i]+=dt*mid;
        v[i]=2.*mid-v[i];
        loss+=mass*damping*sq(mid)*dt;
        kinetic+=.5*mass*sq(v[i]);
        energy+=.5*mass*sq(w*x[i]);
    }
}
}

