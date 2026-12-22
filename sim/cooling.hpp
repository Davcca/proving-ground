#pragma once
#include "math.hpp"

namespace pg {
// A lumped liquid loop and a deformable tube bundle. Header spacing,
// allowable distortion, coolant inventory and hydraulic head are estimates
// for the demo. There are no measured Tesla rupture curves here.
struct Cooler {
    static constexpr int cols=9;
    using Grid=std::array<V,2*cols>;
    static constexpr double pitch=.09,vertical=.167,offset=.018;
    static constexpr double volume=.0104,density=1054.,liquidCapacity=39800.,dryCapacity=3700.;
    double fill=1.,hole=0.,blockage=0.,bow=0.,rack=0.,strain=0.,flow=0.,lostHeat=0.;
    int32_t origin=-1,jammed=0;
    bool operator==(const Cooler&)const=default;
    double damage()const{return max({1.-fill,hole/68.e-6,blockage,double(jammed)*.35});}
    bool valid()const{
        return fill>=0.&&fill<=1.&&hole>=0.&&hole<=68.e-6&&blockage>=0.&&blockage<=1.&&
               bow>=0.&&bow<10.&&rack>=0.&&rack<100.&&strain>=0.&&strain<100.&&
               flow>=0.&&flow<.1&&abs(lostHeat)<1.e10&&origin>=-1&&origin<int(Grid{}.size())&&
               (hole>0.)==(origin>=0)&&(jammed==0||jammed==1);
    }
    void inspect(const Grid& p){
        // Changes of chord, diagonal and local curvature are insensitive
        // to an intact core moving rigidly on its isolators.
        const double height=sqrt(sq(vertical)+sq(offset));
        const double diagonal=sqrt(sq(pitch)+sq(height));
        double occlusion=0.;
        auto crack=[&](int i,double e){
            strain=max(strain,e);
            double a=68.e-6*smooth(.018,.096,e);
            if(a>hole){origin=i;hole=a;}
        };
        for(int i=0;i<cols;i++){
            int b=i+cols;
            double column=abs(norm(p[i]-p[b])/height-1.);
            double shear=0.;
            if(i+1<cols){
                double a=norm(p[b+1]-p[i]),c=norm(p[b]-p[i+1]);
                shear=.5*abs(a-c)/diagonal;
            }
            rack=max(rack,max(column,shear));
            // The compliant tank and fin stack can shear before a tube
            // joint opens. Estimate occluded area across all flow paths.
            crack(i,max(.286*column,.56*shear));
            double area=smooth(.03,.24,column+.52*shear);
            if(i>=2&&i<=6&&column>.095)jammed=1;
            for(int j:{i,b}){
                if(i+1==cols)continue;
                double change=norm(p[j+1]-p[j])/pitch-1.;
                double k=i?norm(p[j+1]+p[j-1]-2.*p[j])/sq(pitch):0.;
                // Tube wall strain from axial stretch plus bending, with
                // an effective outer fibre 8 mm off the neutral axis.
                double distortion=abs(change)+.008*k;
                crack(j,distortion);
                area=max(area,smooth(.012,.097,distortion));
            }
            occlusion+=area;
        }
        blockage=max(blockage,occlusion/cols);
        // The rotor must clear the shroud across a 360 mm span.
        for(int i:{4,4+cols})bow=max(bow,norm(.5*(p[i+2]+p[i-2])-p[i]));
        if(bow>.01)jammed=1;
    }
    double capacity()const{return dryCapacity+liquidCapacity*fill;}
    void drain(double seconds,double temperature,double air,bool pump){
        if(!hole||!fill){flow=0.;return;}
        // Integrate an orifice with head proportional to fill. Square
        // root of fill decreases linearly, also over a long towing step.
        double head=(pump?39000.:0.)+density*gravity*.31;
        double q=.62*hole*sqrt(2.*head/density);
        double next=sq(max(0.,sqrt(fill)-.5*seconds*q/volume));
        double delta=max(0.,fill-next);
        lostHeat+=delta*liquidCapacity*(temperature-air);
        fill-=delta;
        flow=q*sqrt(fill);
    }
    double circulation()const{
        return (.075+.925*smooth(.1,.78,fill))*(1.-.71*blockage);
    }
    double rejection(double speed,double demand)const{
        return (102.+14.*speed+(jammed?0.:500.*demand))*(1.-.96*blockage)*smooth(0.,.61,fill);
    }
};
}
