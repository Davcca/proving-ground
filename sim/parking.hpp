#pragma once
#include "model.hpp"

namespace pg::parking {
// Kinematic approximation at walking speed, in material coordinates
// measured from the unsteered rear axle. For wheel i, force velocity
// (1 - yawRate*y_i, lateral + yawRate*x_i) along the wheel. The four
// requirements do not agree exactly, even with factory toe. Fit the
// lateral component and yaw per metre by least squares.
struct Path {
    double lateral=0.,curvature=0.;
    bool valid=false;
    explicit Path(const State& a){
        double u=0.,v=0.,w=0.,b=0.,c=0.;
        for(int i=0;i<4;i++){
            auto& wheel=a.wheels[i];
            if(wheel.detached)return;
            auto k=geometry(wheel,i,a.rack.travel);
            double j=std::cos(k.yaw),r=std::sin(k.yaw),t=k.point.x*j+k.point.y*r;
            u+=j*j;v+=j*t;w+=t*t;b+=j*r;c+=t*r;
        }
        double det=u*w-v*v;
        if(det<1.e-6)return;
        lateral=(b*w-c*v)/det;curvature=(u*c-v*b)/det;
        valid=abs(curvature)<.45&&abs(lateral)<.27;
    }
    Pose travel(double metres)const{
        double d=-metres,angle=curvature*d;
        double x=abs(angle)<1.e-7?d:std::sin(angle)/curvature;
        double y=abs(angle)<1.e-7?.5*d*angle:(1.-std::cos(angle))/curvature;
        return {{x-lateral*y,y+lateral*x,0},rz(angle)};
    }
    V corner(double metres,double side)const{
        return travel(metres)*V{spec::tail,side*(spec::width*.5),0};
    }
};

constexpr double range=2.;
struct Clearance {
    // Order matches the image after the video flip.
    std::array<double,3> distance{range,range,range};
    bool available=false;
    int nearest()const{
        int i=1;
        if(distance[0]+.004<distance[i])i=0;
        if(distance[2]+.004<distance[i])i=2;
        return i;
    }
    double gap()const{return distance[nearest()];}
    bool close()const{return available&&gap()<range;}
};
// Forecast contact at the back bumper only, with the current steering
// and object positions held constant. Does not advance or control the car.
Clearance sweep(const Car&,const Path&);
}
