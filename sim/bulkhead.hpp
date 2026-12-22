#pragma once
#include "math.hpp"
namespace pg {
// One yielding fold at the junction of the dash and front floor on each
// side. Each supported patch pulls back on the same coordinate, so a load
// behind a wheel can move several height levels of the toe board together.
struct Bulkhead {
    double x=0,v=0,set=0,work=0,peak=0,force=0,maximum=0;
    bool operator==(const Bulkhead&)const=default;
    bool valid()const{
        return abs(x)<8.&&abs(v)<500.&&set>=0.&&set<8.&&work>=0.&&work<1.e9&&
            peak>=0.&&peak<1.e10&&abs(force)<1.e10&&maximum>=0.&&maximum<8.;
    }
    double step(double drive,double dt,double scale,double& spring,double& kinetic,double& loss){
        // Bilinear return mapping. Solve for the mean velocity using the
        // actual area under the force-displacement curve, including steps
        // which cross the yield point. Reverse travel recovers elastic work.
        // Effective participation and post-yield slope inferred from
        // right-hand overlap tests. Shared by both sides in all impacts.
        constexpr double mass=32.,k=11.e6,damping=5500.,hard=.34e6;
        double yield=scale*45000.+hard*set;
        double preload=k*(x-set);
        double free=(yield-preload)/k;
        double base=2.*mass/dt+damping+.5*k*dt;
        double rhs=2.*mass*v/dt+drive-preload;
        double speed=rhs/base;
        if(speed*dt>free){
            double ratio=k*k/(k+hard);
            for(int it=0;it<4;++it){
                double t=1.-max(0.,free)/(speed*dt);
                double excess=.5*ratio*speed*dt*t*t;
                double derivative=.5*ratio*dt*t*(2.-t);
                speed+=(rhs+excess-base*speed)/(base-derivative);
            }
        }
        double advance=max(0.,k*(speed*dt-free)/(k+hard));
        double plastic=advance*(yield+.5*hard*advance);
        work+=plastic;set+=advance;
        x+=speed*dt;v=2.*speed-v;
        force=drive;peak=max(peak,abs(drive));maximum=max(maximum,x);
        spring+=.5*k*sq(x-set);kinetic+=.5*mass*sq(v);
        loss+=damping*sq(speed)*dt;
        return plastic;
    }
};
}
