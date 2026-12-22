#pragma once
#include "crash_state.hpp"
namespace pg {
// Generalized coordinates of a longitudinal hood fold. The same shape
// interpolates the collision surface and projects contact force back onto
// the two strips. End shortening and vertical rise are reciprocal: the load
// resisting the fold is returned to the sheet driving the shortening.
struct HoodPoint {
    int index=0;
    double weight=0,crease=0,t=0;
    HoodPoint(V p){
        double x=clamp(8.+p.y/.087,0.,16.);
        index=min(15,int(x));weight=x-index;
        // The rear row bears on the hinge strip, the front on the
        // striker. Folding the web must not lift either fastening.
        t=sat((p.x-2.683)/(.95-.66*sq(p.y)));
        double peak=.438-.07*abs(p.y);
        crease=t<peak?t/peak:(1.-t)/(1.-peak);
    }
    double position(const ImpactFrame& f)const{
        return crease*mix(f.hood[index].rise,f.hood[index+1].rise,weight);
    }
    double plastic(const ImpactFrame& f)const{
        return crease*mix(f.hood[index].set,f.hood[index+1].set,weight);
    }
    double speed(const ImpactFrame& f)const{
        return crease*mix(f.hood[index].speed,f.hood[index+1].speed,weight);
    }
};
struct Bonnet {
    static constexpr double mass=.412, stiffness=11200., viscous=82., lateral=3100.;
    int source[17]{};
    double stroke[17]{},force[17]{};
    void press(int i,V p,V shift){
        if(shift.x>=0.)return;
        int j=clamp(int(8.5+p.y/.087),0,16);
        if(stroke[j]<-shift.x){stroke[j]=-shift.x;source[j]=i;}
    }
    template<class Point>
    void couple(ImpactFrame& f,Point* modes,bool* moving,double& spring,double& loss){
        for(int j=0;j<17;j++){
            auto& h=f.hood[j];
            double d=0.,ratio=0.;
            int id=-1;
            for(int k=max(0,j-4);k<=min(16,j+4);k++){
                double r=1.-.137*abs(k-j)-.019*sq(k-j);
                if(d<stroke[k]*r){d=stroke[k]*r;ratio=r;id=source[k];}
            }
            h.shortening=d;h.peak=max(h.peak,d);
            h.contact=0.;
            // Height of a two-segment strip shortening from the front.
            // A rounded onset avoids an infinite slope on the straight chord.
            // Only part of the end displacement enters this large fold.
            double span=1.09-.0038*sq(j-8);
            double free=max(0.,d-.017);
            double ramp=min(1.,free/.036);
            double shortening=min(span,.245*(free*ramp-.018*sq(ramp)));
            double height=sqrt(.25*shortening*(2.*span-shortening)+sq(.017));
            double gradient=.25*(span-shortening)*.245*ramp/height;
            double error=height-.017-h.rise;
            double drive=stiffness*error;
            force[j]+=drive;
            spring+=.5*drive*error;
            h.thrust=drive*gradient*ratio;
            if(id>=0&&h.thrust!=0.){
                modes[id].force.x+=h.thrust;
                moving[id]=true;
            }
            // The embossed inner pressing resists both folding and
            // flattening. Return to the yield surface on both branches.
            const double k=2250.,limit=34.;
            double stretch=h.rise-h.set;
            double elastic=clamp(stretch,-limit/k,limit/k);
            if(stretch!=elastic){
                double slip=stretch-elastic;
                h.set+=slip;
                double amount=limit*abs(slip);
                loss+=amount;h.work+=amount;
                if(id>=0)f.point[id].work+=float(amount);
            }
            force[j]-=k*elastic;
            spring+=.5*k*sq(elastic);
            if(j){
                double skew=f.hood[j-1].rise-h.rise;
                force[j]+=lateral*skew;
                force[j-1]-=lateral*skew;
                spring+=.5*lateral*sq(skew);
            }
        }
    }
    void add(ImpactFrame& f,V p,double z){
        HoodPoint h(p);
        for(int k=0;k<2;k++){
            int i=h.index+k;
            auto& strip=f.hood[i];
            if(strip.rise>0||z>0){
                double load=h.crease*(k?h.weight:1.-h.weight)*z;
                strip.contact+=load;
                force[i]+=load;
            }
        }
    }
    void step(ImpactFrame& f,double dt,double& kinetic,double& damping,double& speed){
        for(int i=0;i<17;i++){
            auto& h=f.hood[i];
            if(h.rise==0.&&force[i]<=0.)continue;
            double v=(h.speed*mass+dt*force[i])/(mass+dt*viscous);
            h.speed=v;
            h.rise+=dt*v;
            damping+=dt*viscous*sq(v);
            if(h.rise<0.){
                h.rise=h.speed=0.;
                damping+=.5*mass*sq(v);
            }
            kinetic+=.5*mass*sq(h.speed);
            if(abs(h.speed)>.025)speed=max(speed,sq(h.speed));
        }
    }
};

}
