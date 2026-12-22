#pragma once
#include "mesh.hpp"
namespace pg::art::paving {
inline constexpr V floodCenter{0.,-.35,13.78};
constexpr Paint chalk{0xf2eee3,Marking},amber{0xffb12e,Marking},white{0xe8e8e4,Trackside},
    red{0xd33125,Marking},mint{0x36c5b7,Marking},deep{0x202c33,Trackside},
    orange{0xf25520,Trackside},zinc{0x98a0a1,Trackside};
inline V on(V p,double offset=.009){return {p.x,p.y,site().height(p.x,p.y)+offset};}
inline void ribbon(Mesh& m,V a,V b,double width,Paint p,double interval=4,double z=.009){
    V t=unit(left(b-a))*width*.5;
    int steps=max(1,int(std::ceil(gap(a,b)/interval)));
    for(int i=0;i<steps;i++){
        V q=mix(a,b,double(i)/steps),r=mix(a,b,double(i+1)/steps);
        m.face(on(q-t,z),on(q+t,z),on(r+t,z),on(r-t,z),p,Z);
    }
}
inline void stripes(Mesh& m,V a,V b,double width,Paint p,double spacing=9,double length=4){
    V d=unit(b-a);
    for(double s=0;s+length<gap(a,b);s+=spacing)ribbon(m,a+d*s,a+d*(s+length),width,p,1.4);
}
inline void arrow(Mesh& m,V p,V dir,Paint paint,double k=1){
    V a=dir*k,b=left(dir)*k;
    ribbon(m,p-a*2,p+a*.68,.22*k,paint,.4,.014);
    m.triangle(on(p+2.36*a,.014),on(p+a*.42+b*.61,.014),on(p+a*.42-b*.61,.014),paint);
}
inline void circle(Mesh& m,V p,double r,double width,Paint color,bool half=false){
    int n=int(r*4)+48;
    for(int i=0;i<n;i++)if(!half||i%4<2){
        V a=heading(2*pi*i/n),b=heading(2*pi*(i+1)/n);
        m.face(p+a*(r-width*.5),p+a*(r+width*.5),p+b*(r+width*.5),p+b*(r-width*.5),color,Z);
    }
}
} // namespace pg::art::paving
