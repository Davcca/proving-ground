#include "chip.hpp"
#include "math.hpp"
namespace pg::art {
void tarLines(std::vector<uint8_t>& tile,int n){
    uint32_t seed=15495;
    auto random=[&]{
        seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;
        return seed*(1./4294967296.);
    };
    auto stroke=[&](auto&& line,V a,double direction,double length,double width,int spurs)->void{
        V p=a;
        double angle=direction;
        for(double s=0;s<length;){
            angle+=.72*(random()-.5)+.22*(direction-angle);
            double piece=2.7+6.*random();
            V q=p+heading(angle)*piece;
            double radius=width*(.69+.38*random())*smooth(0.,.11,s/length)*smooth(1.,.84,s/length);
            int i0=int(p.x+n-12.)-n,j0=int(p.y+n-12.)-n;
            for(int j=j0;j<=j0+24;++j)for(int i=i0;i<=i0+24;++i){
                V b=V{i+.5,j+.5}-p;
                double u=sat(dot(q-p,b)/sq(piece));
                double pen=radius+.51;
                double distance=norm2(b-(q-p)*u);
                if(distance>=pen*pen)continue;
                double amount=sat(pen-sqrt(distance))*sat(1.7*radius);
                int x=(i%n+n)%n,y=(j%n+n)%n;
                auto& v=tile[4*(y*n+x)+3];
                v=max(v,uint8_t(255.*amount));
            }
            if(spurs>0&&random()<.117){
                line(line,q,angle+(random()<.5?1.:-1.)*(.44+.81*random()),
                     length*(.113+.32*random()),width*.617,spurs-1);
            }
            p=q;s+=piece;
        }
    };
    for(int k=0;k<8;++k){
        V a{random()*n,random()*n};
        double theta=pi*.5*(k%2)+.98*(random()-.5);
        double length=n*(.146+.264*random());
        stroke(stroke,a,theta,length,.54+random()*.57,2);
    }
}
std::vector<uint8_t> chipTile(){
    constexpr int n=chipSize;
    static_assert((n&(n-1))==0);
    uint32_t seed=17365261;
    auto random=[&]{
        seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;
        return seed*(1./4294967296.);
    };
    struct Grain {float height,tone,stone;};
    std::vector<Grain> field(n*n);
    auto at=[&](int x,int y)->Grain&{return field[(y&(n-1))*n+(x&(n-1))];};
    for(auto& g:field)g={float(.26*random()),float(.19+.26*random()),0};
    // Embed irregular, clipped stone in binder. A few chips are pale
    // quartz. The smaller fragments settle in the gaps. Wrap both the
    // stamping and the normal pass, including the four corners.
    for(int batch:{0,1,2}){
        int count=batch==0?9700:batch==1?18600:52000;
        for(int i=0;i<count;++i){
            double x=random()*n,y=random()*n,theta=random()*pi;
            double radius=batch==0?4.1+4.4*random():batch==1?2.36+2.7*random():.87+1.86*random();
            double a=1./radius,b=a/(.47+.48*random());
            double ca=cos(theta)*a,sa=sin(theta)*a,cb=cos(theta)*b,sb=sin(theta)*b;
            double cut=1.13+.48*random(),end=.62+.34*random();
            double base=.175+random()*(batch==0?.79:batch==1?.59:.378);
            double shade=.331+.389*random()+.21*double(random()<.094);
            double raking=(random()-.5)*.24;
            int loX=int(x+n-radius)-n,loY=int(y+n-radius)-n;
            int hiX=int(x+radius),hiY=int(y+radius);
            for(int j=loY;j<=hiY;++j)for(int k=loX;k<=hiX;++k){
                double u=k-x,v=j-y;
                double s=ca*u+sa*v,t=cb*v-sb*u;
                double edge=max(max(s*s+t*t,abs(s+t)/cut),max(abs(t-s)/1.21,max(s,t)/end));
                if(edge>=1.)continue;
                auto& g=at(k,j);
                double cap=smooth(1.,.51,edge),height=base*(.26+.73*cap+raking*s);
                if(height<=g.height)continue;
                double tone=shade*(.638+.362*cap+raking*t)+.202*(g.tone-.46);
                g={float(height),float(tone),float(cap)};
            }
        }
    }
    std::vector<uint8_t> texels(4*n*n);
    for(int y=0;y<n;y++)for(int x=0;x<n;x++){
        auto g=at(x,y);
        double l=at(x-1,y).height,r=at(x+1,y).height;
        double f=at(x,y-1).height,b=at(x,y+1).height;
        double occlusion=max(0.,.25*(l+r+f+b)-g.height);
        auto p=&texels[4*(y*n+x)];
        auto fill=[](double t){return uint8_t(sat(t)*255.+.5);};
        p[0]=fill(.5+.84*(l-r));
        p[1]=fill(.5+.84*(f-b));
        p[2]=fill(.068+g.tone-.47*occlusion);
        p[3]=fill(g.stone);
    }
    return texels;
}
}
