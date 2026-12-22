#include "arch.hpp"
#include <cassert>

namespace pg::arch {
namespace {
constexpr int columns=62,rows=40;
constexpr double border=9.,broad=6.5;
struct Interval {int begin=0,end=0;};
struct Cell {
    Interval spans[3]{};
    int used=0;
    void append(int i){
        if(!used||spans[used-1].end!=i){
            assert(used<3);
            spans[used++]={i,i+1};
        }else spans[used-1].end=i+1;
    }
};
using Grid=std::array<Cell,columns*rows>;
int column(double x){return clamp(int((x-start.x+border)*.5),0,columns-1);}
int row(double z){return clamp(int((z+border)*.5),0,rows-1);}
struct Track {
    std::array<Section,count+1> curve{};
    double bend[count]{};
    Grid points{},body{};
    Track(){
        // Contiguous circular sections share an exact edge and tangent.
        // Short transitions into the 80 m run-in limit the initial rate
        // of loading. Curvature tightens to 1/16 m at the crown.
        V p=start;
        double s=0.;
        for(int i=0;i<=count;i++){
            double a=deg*i,b=a+deg,mid=a+.5*deg;
            double radius=16.+64.*sq(sq(.5+.5*cos(mid)));
            double endpoint=min(mid,2*pi-mid);
            if(i<count&&endpoint<6.*deg)radius*=sqrt(6.*deg/endpoint);
            V t={cos(a),0.,sin(a)},n={-t.z,0.,t.x};
            curve[i]={p,t,n,s,radius};
            p+=V{sin(b)-sin(a),pitch*deg,cos(a)-cos(b)}*radius;
            s+=radius*deg;
        }
        curve.back().up=Z;curve.back().along=X;
        curve.back().at.z=0.;curve.back().r=curve.front().r;
        for(int i=0;i<count;i++){
            auto& a=curve[i];auto& b=curve[i+1];
            double r=a.r;
            for(int j=i-1;j>=0&&curve[j+1].s>a.s-9.;--j)r=min(r,curve[j].r);
            for(int j=i+1;j<count&&curve[j].s<b.s+9.;++j)r=min(r,curve[j].r);
            bend[i]=1./(r+sqrt(r*r-49.));
            // Each span is monotone in x and z between integer angles.
            auto fill=[&](Grid& grid,double range){
                double h=range+depth+.04;
                int left=column(min(a.at.x,b.at.x)-h),right=column(max(a.at.x,b.at.x)+h);
                int low=row(min(a.at.z,b.at.z)-h),high=row(max(a.at.z,b.at.z)+h);
                for(int z=low;z<=high;++z)for(int x=left;x<=right;++x)grid[z*columns+x].append(i);
            };
            fill(points,1.);fill(body,broad);
        }
    }

    template<class Visit>
    void project(V p,double reach,Visit&& visit)const{
        auto& cell=(reach<=1.?points:body)[row(p.z)*columns+column(p.x)];
        const double band=half+reach*1.04;
        for(int interval=0;interval<cell.used;++interval){
            auto [i,j]=cell.spans[interval];
            if(p.y<curve[i].at.y-band||p.y>curve[j].at.y+band)continue;
            // Each grid interval covers only a local arc. A normal plane
            // through a section boundary selects one side of the span.
            auto behind=[&](int k){
                auto& q=curve[k];
                return (p.x-q.at.x)*q.along.x+(p.z-q.at.z)*q.along.z<0.;
            };
            if(behind(i)||!behind(j)){
                // Both end faces terminate just below the pavement.
                if(reach>1.&&(!i||j==count)){
                    auto& q=curve[i?count:0];
                    if(abs(p.x-q.at.x)<reach&&abs(p.y-q.at.y)<band&&abs(p.z)<reach+depth)
                        visit(i?count-1:0,q.up,p.z,q.s,p.y-q.at.y);
                }
                continue;
            }
            while(j-i>1){
                int k=(i+j)/2;
                if(behind(k))j=k;else i=k;
            }
            auto& a=curve[i];
            V rel=p-a.at;rel.y=0.;
            V radial=a.up*a.r-rel;
            double d=norm(radial);
            double h=a.r-d;
            if(h>reach+.02||h< -depth-reach-.02)continue;
            // The offset is at most one degree. The sine series gives
            // the local arc angle within 3e-14 radians on that interval.
            double q=dot(rel,a.along)/d;
            double ds=a.r*q*(1.+q*q*(1./6.+q*q*(3./40.)));
            double y=p.y-a.at.y-pitch*ds;
            if(abs(y)>band)continue;
            visit(i,radial/d,h,a.s+ds,y);
        }
    }
};
const Track& track(){static const Track instance;return instance;}
}
const std::array<Section,count+1>& sections(){return track().curve;}
double length(){return sections().back().s;}
Section sample(double s){
    auto& curve=sections();
    if(s<=0.||s>=length()){
        auto a=s<=0.?curve.front():curve.back();
        a.at+=(X+Y*pitch)*(s-a.s);a.s=s;return a;
    }
    int i=0,j=count;
    while(j-i>1){
        int k=(i+j)/2;
        if(curve[k].s>s)j=k;else i=k;
    }
    auto& a=curve[i];
    double angle=i*deg+(s-a.s)/a.r;
    V t{cos(angle),0.,sin(angle)},n{-t.z,0.,t.x};
    return {a.at+(a.up-n)*a.r+Y*(pitch*(s-a.s)),t,n,s,a.r};
}
bool query(V p,double reach,SurfacePoint& point){
    if(!bounds(p,reach))return false;
    bool found=false;double best=reach;
    auto& path=track();
    path.project(p,reach,[&](int i,V up,double h,double s,double y){
        bool inside=h>=-.5*depth;
        double radial=inside?h:-depth-h;
        if(radial>best)return;
        V n=inside?up:-up;
        double across=abs(y)-half;
        bool face=true;
        // The small lateral pitch changes the edge normal relative to
        // the driving surface. Combine positive distances at the corner.
        if(across*1.02>min(0.,radial)-.05){
            double radius=path.curve[i].r;
            double slope=pitch*radius/(radius-h);
            double length=sqrt(1.+slope*slope);
            double edge=across/length;
            if(edge>best)return;
            V normal=(Y-V{up.z,0.,-up.x}*slope)*(sign(y)/length);
            if(radial>0.&&edge>0.){
                double gap=sqrt(radial*radial+edge*edge);
                n=(n*radial+normal*edge)/gap;radial=gap;face=false;
            }else if(edge>radial){radial=edge;n=normal;face=false;}
        }
        if(radial>best)return;
        found=true;best=radial;
        point={n,radial,s,y,up,h,face};
    });
    return found;
}
Envelope cover(V center){
    Envelope out{};
    if(!bounds(center,broad))return out;
    auto& path=track();
    path.project(center,broad,[&](int i,V n,double h,double,double y){
        if(h>5.||h< -depth-5.||abs(y)>half+5.25)return;
        out.pieces[out.size++]={center-n*h,n,{n.z,0.,-n.x},path.bend[i]};
    });
    return out;
}
void Envelope::localize(Pose body){
    for(int j=0;j<size;++j){
        auto& q=pieces[j];
        q.origin=body.local(q.origin);
        q.n=body.r.inv(q.n);q.t=body.r.inv(q.t);
    }
}
bool Envelope::outside(V p,double reach)const{
    for(int j=0;j<size;++j){
        auto& q=pieces[j];V d=p-q.origin;
        double h=dot(d,q.n);
        if(h>=-depth-reach&&h<=reach+q.bend*sq(abs(dot(d,q.t))+reach))return false;
    }
    return true;
}
bool Envelope::nearBox(Pose box,V ext,double margin)const{
    for(int j=0;j<size;++j){
        auto& q=pieces[j];
        auto support=[&](V n){
            V t=box.r.inv(n);
            return ext.x*abs(t.x)+ext.y*abs(t.y)+ext.z*abs(t.z);
        };
        double h=dot(box.p-q.origin,q.n),rad=support(q.n)+margin;
        if(h+rad< -depth)continue;
        if(h-rad<=q.bend*sq(abs(dot(box.p-q.origin,q.t))+support(q.t)+margin))return true;
    }
    return false;
}
void equip(Site& site){
    // Four pairs of haunches on each side. Each rendered column and
    // plinth has its own solid and is indexed like the rest of the site.
    for(int angle:{13,25,40,58})for(bool exit:{false,true}){
        auto section=sections()[exit?count-angle:angle];
        for(double side:{-1.,1.}){
            V foot=section.point(side*3.06,-depth);
            double high=foot.z+.42*std::tan(deg*angle)+.025;
            if(high<.5)continue;
            site.place(Solid::Girder,foot.flat()+Z*(high*.5),{.8,.74,high});
            site.place(Solid::Girder,foot.flat()+Z*.189,{1.44,1.34,.378});
        }
    }
}
}
