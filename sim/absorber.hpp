#pragma once
#include "math.hpp"
namespace pg {
// A replaceable strip between a polymer cover and its bumper beam.
// The points on the two axes of the tabulation are independent. Pressure
// is in Pa. Energy density is the integral with respect to axial strain.
// The last interval represents lateral extrusion out of the gap as the
// steel or aluminium backing takes the load.
struct Absorber {
    int a,b;
    V axis;
    double clearance,depth,area;
    static constexpr double release=.91;
    static constexpr double speed=8./3.6;
    struct Sample {double pressure,dynamic,work;};
    static Sample sample(double x){
        // 30 kg/m³ EPP proxy. The low-rate compression knots match
        // 25/50/75% strain. The high-rate pressures are constructed to
        // recover the three published energy integrals at 8 km/h.
        constexpr double strain[]={0.,.05,.25,.50,.75,release};
        constexpr double slow[]={0.,107e3,150e3,220e3,460e3,0.};
        constexpr double fast[]={0.,296e3,330e3,390e3,650e3,0.};
        x=clamp(x,0.,release);
        double work=0.;
        for(int i=1;i<=5;i++){
            double w=strain[i]-strain[i-1];
            if(x<=strain[i]){
                double d=x-strain[i-1],s=mix(slow[i-1],slow[i],d/w);
                return {s,mix(fast[i-1],fast[i],d/w),work+.5*d*(slow[i-1]+s)};
            }
            work+=.5*w*(slow[i-1]+slow[i]);
        }
        return {};
    }
    // Hysteresis. A linear unloading branch meets the slow loading
    // envelope at the greatest compression. Its area determines how much
    // work can be recovered. The unloading fraction and loss of usable
    // thickness are estimated. Densification finally expels the strip.
    static double recovery(double x,Sample s){
        if(x>.75)return recovery(.75,sample(.75));
        return x<=0.?0.:min(.98*x,2.*max(.55,.98-1.6*x)*s.work/s.pressure);
    }
    double volume()const{return depth*area;}
    struct Reaction {double push,spring,crush,loss;};
    Reaction react(double old,double x,double v,double dt)const{
        if(old>=release||x<=0.)return {};
        bool load=x>=old;
        double peak=min(release,max(x,old));
        auto p=sample(peak);
        double length=recovery(peak,p);
        double fraction=load?1.:sat(1.-(peak-x)/length);
        double elastic=p.pressure*area*fraction;
        double crush=0.;
        if(peak>old){
            auto a=sample(old);
            double prior=a.work-.5*a.pressure*recovery(old,a);
            crush=volume()*max(0.,p.work-.5*p.pressure*length-prior);
        }
        // Rate strengthening acts only while closing. It cannot provide
        // stored energy on rebound. Repeated compressions reload along
        // the unloading slope up to the previous crush.
        double viscous=area*fraction*(p.dynamic-p.pressure)*sat(v/speed);
        return {elastic+viscous,.5*elastic*fraction*length*depth,crush,viscous*v*dt};
    }
};
}
