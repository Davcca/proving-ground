#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
namespace pg {
using std::abs;
using std::clamp;
using std::max;
using std::min;
using std::sqrt;
using std::cos;
using std::sin;
constexpr double pi=std::numbers::pi, deg=pi/180., gravity=9.80665;
constexpr double sq(double x){return x*x;}
constexpr double sat(double x){return clamp(x,0.,1.);}
constexpr double mix(double a,double b,double t){return a+(b-a)*t;}
constexpr double smooth(double a,double b,double x){double t=sat((x-a)/(b-a));return t*t*(3-2*t);}
constexpr int sign(double a){return (a>0)-(a<0);}
inline double approach(double a,double b,double step){return a+clamp(b-a,-step,step);}
inline double wrap(double a){return std::remainder(a,2*pi);}
inline double relax(double current,double value,double rate,double dt){
    return current+(value-current)*(1-std::exp(-rate*dt));
}
struct V {
    double x=0,y=0,z=0;
    constexpr V operator-()const{return {-x,-y,-z};}
    constexpr V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
    constexpr V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
    constexpr V operator*(double k)const{return {x*k,y*k,z*k};}
    constexpr V operator/(double k)const{return *this*(1/k);}
    constexpr V& operator+=(V b){return *this=*this+b;}
    constexpr V& operator-=(V b){return *this=*this-b;}
    constexpr V& operator*=(double k){return *this=*this*k;}
    constexpr double operator[](int i)const{return i==0?x:i==1?y:z;}
    constexpr double& operator[](int i){return i==0?x:i==1?y:z;}
    constexpr V flat()const{return {x,y,0};}
    constexpr bool operator==(const V&) const=default;
};
constexpr V X{1,0,0},Y{0,1,0},Z{0,0,1};
constexpr V operator*(double k,V a){return a*k;}
constexpr double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
constexpr V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
constexpr double norm2(V a){return dot(a,a);}
inline double norm(V a){return sqrt(norm2(a));}
inline V unit(V a,V fallback=X){double m=norm2(a);return m<1e-22?fallback:a/sqrt(m);}
inline V mix(V a,V b,double t){return a+(b-a)*t;}
inline V cap(V v,double m){return norm2(v)>m*m?unit(v)*m:v;}
inline V heading(double a){return {cos(a),sin(a),0};}
inline double angle(V v){return std::atan2(v.y,v.x);}
inline V left(V v){return {-v.y,v.x,0};}
inline V reject(V v,V n){return v-dot(v,n)*n;}
inline double gap(V a,V b){return norm((a-b).flat());}
struct M {
    V a=X,b=Y,c=Z; // Columns
    constexpr V operator*(V p)const{return a*p.x+b*p.y+c*p.z;}
    constexpr M operator*(M m)const{return {*this*m.a,*this*m.b,*this*m.c};}
    constexpr M operator+(M m)const{return {a+m.a,b+m.b,c+m.c};}
    constexpr M operator-(M m)const{return {a-m.a,b-m.b,c-m.c};}
    constexpr M operator*(double m)const{return {a*m,b*m,c*m};}
    constexpr V inv(V p)const{return {dot(a,p),dot(b,p),dot(c,p)};} // rotation only
    constexpr M transpose()const{return {{a.x,b.x,c.x},{a.y,b.y,c.y},{a.z,b.z,c.z}};}
    M inverse()const{return M{cross(b,c),cross(c,a),cross(a,b)}.transpose()*(1./dot(a,cross(b,c)));}
    constexpr V operator[](int i)const{return i==0?a:i==1?b:c;}
    constexpr bool operator==(const M&)const=default;
};
constexpr M diagonal(V v){return {X*v.x,Y*v.y,Z*v.z};}
constexpr M outer(V a,V b){return {a*b.x,a*b.y,a*b.z};}
constexpr M parallel(V r,double m){return (M{}*norm2(r)-outer(r,r))*m;}
constexpr M skew(V r){return {cross(r,X),cross(r,Y),cross(r,Z)};}
inline M rx(double a){double u=cos(a),v=sin(a);return {X,{0,u,v},{0,-v,u}};}
inline M ry(double a){double u=cos(a),v=sin(a);return {{u,0,-v},Y,{v,0,u}};}
inline M rz(double a){V f=heading(a);return {f,left(f),Z};}
inline M ortho(V x,V y){V a=unit(x),c=unit(cross(a,y),Z);return {a,cross(c,a),c};}
inline M rotation(V r) {
    double a2=dot(r,r); M k=skew(r);
    if(a2<1e-10)return M{}+k+(k*k)*.5;
    double a=sqrt(a2);
    return M{}+k*(sin(a)/a)+(k*k)*((1-cos(a))/a2);
}
struct Pose {
    V p{};
    M r{};
    constexpr V operator*(V v)const{return p+r*v;}
    constexpr Pose operator*(Pose v)const{return {*this*v.p,r*v.r};}
    constexpr V local(V v)const{return r.inv(v-p);}
    constexpr bool operator==(const Pose&)const=default;
};
inline Pose interpolate(Pose a,Pose b,double t){
    return {mix(a.p,b.p,t),ortho(mix(a.r.a,b.r.a,t),mix(a.r.b,b.r.b,t))};
}
inline uint32_t hash32(uint32_t x){
    x^=x>>16; x*=0x7feb352dU; x^=x>>15; x*=0x846ca68bU; return x^(x>>16);
}
inline double noise(uint32_t x){return double(hash32(x)>>8)/16777216.;}
}
