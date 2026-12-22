#pragma once
#include "math.hpp"
namespace pg {
// Instrumentation of the fixed 254 mm post. Both projections receive
// exactly the same world-space impulses that were applied to the vehicle.
// Neither creates additional contacts or changes their stiffness.
struct PoleGrid {
    static constexpr int faces=4,cells=2*faces,rows=88,columns=32,size=rows*columns;
    static constexpr double radius=.127,height=.025,arc=2*pi*radius/columns;
    // The positions are taken from the two KARCO fixture drawings
    // referenced in reports/references.md. Split lines are estimates.
    static constexpr std::array<double,cells> z{.087,.468,.648,.978,1.168,1.651,1.816,2.057};
    static constexpr std::array<double,faces+1> edge{0.,.55,1.064,1.731,2.2};
    std::array<V,cells> pickup{};               // equivalent support N s
    std::array<float,size> print{};             // normal N s on the circumference
    double normal=0,outside=0;
    bool operator==(const PoleGrid&)const=default;
    static double azimuth(int j){return (j+.5)*(2.*pi/columns);}
    void add(V offset,V impulse,double pressureNs,double half){
        // Integrate a finite uniform footprint across the joints in the
        // pole. Resolve each segment's resultant and overturning couple
        // on its two pins. A reaction beyond a pin can unload its mate.
        half=clamp(half,.007,.08);
        double lo=offset.z-half,hi=offset.z+half;
        for(int f=0;f<faces;++f){
            int k=f*2;
            double a=f?max(lo,edge[f]):lo,b=f+1==faces?hi:min(hi,edge[f+1]);
            if(a>=b)continue;
            V J=impulse*((b-a)/(2.*half));
            V above=(J.flat()*(.5*(a+b)-z[k])-offset.flat()*J.z)/(z[k+1]-z[k]);
            pickup[k]+=J-above;pickup[k+1]+=above;
        }
        // Unwrap the cylinder onto approximately 25 x 25 mm bins. Normal
        // impulse is unsigned. The pin readings above include friction.
        if(pressureNs<=0.)return;
        normal+=pressureNs;
        double u=std::atan2(offset.y,offset.x)*radius/arc;
        double u0=u-half/arc,u1=u+half/arc,v0=lo/height,v1=hi/height;
        double density=pressureNs/((u1-u0)*(v1-v0));
        for(int r=int(std::floor(v0));r<v1;r++){
            double band=(min(r+1.,v1)-max(double(r),v0))*density;
            if(r<0||r>=rows){outside+=band*(u1-u0);continue;}
            for(int j=int(std::floor(u0));j<u1;j++){
                double amount=band*(min(j+1.,u1)-max(double(j),u0));
                print[r*columns+(j+columns)%columns]+=float(amount);
            }
        }
    }
    V sum()const{
        V j{};
        for(auto& q:pickup)j+=q;
        return j;
    }
    bool valid()const{
        if(!(normal>=0.&&normal<1.e12&&outside>=0.&&outside<=normal+.001))return false;
        for(auto& j:pickup)if(!(norm2(j)<1.e24))return false;
        for(auto s:print)if(!(s>=0.f&&s<1.e12f))return false;
        return true;
    }
};
}
