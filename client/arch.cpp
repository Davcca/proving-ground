#include "pavement.hpp"
#include "arch.hpp"

namespace pg::art {
using namespace paving;
namespace {
constexpr Paint beam{0xe4491a,Trackside},shadowWeb{0x9a3016,Trackside},
    flange{0xff6724,Trackside},oxide{0xa93914,Trackside},steel{0x637581,Trackside},
    concrete{0xc6c2b9,Trackside},scarlet{0xf45c23,Marking},tar{0x233440,Marking};

void approach(Mesh& m,bool exit){
    auto pos=[&](double s,double y=0.){return arch::sample(exit?arch::length()+s:-s).point(y);};
    double range=exit?245.:222.;
    V forward=unit(X+Y*arch::pitch),side=left(forward);
    auto label=[&](double where,double y,Sign id,double w=4.8){
        sign(m,on(pos(where,y),.017),-side*w,-forward*w*.361,id);
    };
    for(int s:{-1,1}){
        ribbon(m,pos(.05,s*3.32),pos(range,s*3.32),.117,chalk);
        for(int i=0;i<range/2-1;++i){
            auto a=pos(.05+i*2,s*3.782),b=pos(2.05+i*2,s*3.782);
            ribbon(m,a,b,.42,i%2?chalk:scarlet,4.,.012);
        }
        ribbon(m,pos(1.,s*4.74),pos(range,s*4.74),.13,tar);
        for(double at:{25.,50.,75.,100.,125.,150.,175.,200.}){
            ribbon(m,pos(at,s*4.74),pos(at,s*8.6),.2,chalk);
            if(int(at)%50==0){
                ribbon(m,pos(at+1.25,s*4.74),pos(at+1.25,s*8.6),.2,scarlet);
                if(int(at)!=150)label(at,s*11.83,int(at)==50?Sign::Fifty:int(at)==100?Sign::Hundred:Sign::TwoHundred,4.);
            }
        }
        for(int i=0;i<4;i++)arrow(m,pos(9.+4.4*i,s*5.9),forward,exit?mint:scarlet,.81);
    }
    if(!exit){
        for(int i=0;i<15;i++)ribbon(m,pos(2.+5*i),pos(3.42+5*i),.093,chalk);
        for(int i=0;i<22;i++)ribbon(m,pos(94.+5*i),pos(95.42+5*i),.093,chalk);
        for(double at:{27.,47.,67.,111.,150.,184.,205.})arrow(m,pos(at),forward,chalk,1.05);
        label(78.,0.,Sign::HighLoop,5.6);
        label(209.,0.,Sign::HighLoop,5.6);
        for(double at:{86.,216.})ribbon(m,pos(at,-3.3),pos(at,3.3),.24,chalk);
        ribbon(m,pos(.25,-3.3),pos(.25,3.3),.25,scarlet);
    }else{
        for(int i=0;i<19;i++)ribbon(m,pos(2.+5*i),pos(3.42+5*i),.093,chalk);
        for(int i=0;i<4;i++)ribbon(m,pos(25.+2.5*i,-3.25),pos(25.+2.5*i,3.25),.25,amber);
        for(double at:{44.,63.,83.,102.}){
            for(int s:{-1,1})ribbon(m,pos(at+1.,1.62*s),pos(at,0.),.23,mint);
        }
        // Full-width timing line for the turnaround. The detector
        // uses the same world-X plane on either side of the lane.
        V gate=pos(loop::turnLine);
        for(int s:{-1,1}){
            ribbon(m,gate+Y*(s*3.4),gate+Y*(s*18.),.43,amber,5.,.019);
            label(loop::turnLine+3.1,s*8.15,Sign::Return,5.3);
        }
        ribbon(m,gate-Y*3.32,gate+Y*3.32,.16,amber,2.,.018);
        label(18.,-8.6,Sign::Finish,5.2);
        label(33.,8.6,Sign::Brake,4.7);
        label(115.,0.,Sign::Box,5.);
        for(int s:{-1,1}){
            ribbon(m,pos(110.-s*3.7,-2.36),pos(110.-s*3.7,2.36),.22,mint);
            ribbon(m,pos(106.3,s*2.36),pos(113.7,s*2.36),.22,mint);
        }
        ribbon(m,pos(110.,-2.36),pos(110.,2.36),.105,chalk);
        circle(m,on(pos(110.),.016),.63,.133,mint);
        for(int i=0;i<6;i++)arrow(m,pos(123.+21*i),forward,chalk,1.05);
    }
}


// Render a solid box girder with the exact running width, underside and
// support footprints used in the contact solver. Subdivide long shallow
// sections more densely near the two flush pavement transitions.
void deck(Mesh& m){
    constexpr double h=arch::half,d=arch::depth;
    int count=int(std::ceil(arch::length()/.45));
    uint32_t first=uint32_t(m.vertices.size());
    for(int i=0;i<=count;i++){
        auto a=arch::sample(arch::length()*i/count);
        for(double y:{-h,h})m.vertex(a.point(y,.0018),a.up,{0xffffff,LoopTrack},a.s,y);
        if(i){auto k=first+2*i;m.quad(k-2,k,k+1,k-1);}
    }
    auto a=arch::sample(0.);
    for(int i=1;i<=count;i++){
        auto b=arch::sample(arch::length()*i/count);
        m.face(a.point(-h,-d),a.point(h,-d),b.point(h,-d),b.point(-h,-d),steel,-unit(a.up+b.up));
        for(int side:{-1,1}){
            double y=side*h;
            V n=unit(Y-arch::pitch*(a.along+b.along)*.5)*side;
            auto edge=[&](double z,double end,Paint paint){
                m.face(a.point(y,z),a.point(y,end),b.point(y,end),b.point(y,z),paint,n);
            };
            edge(.0018,-.091,deep);
            edge(-.091,-.205,flange);
            edge(-.205,-d+.138,shadowWeb);
            edge(-d+.138,-d,beam);
        }
        a=b;
    }
}
void stiffeners(Mesh& m){
    constexpr double d=arch::depth;
    for(int s:{-1,1}){
        double y=(arch::half+.009)*s;
        auto at=[&](double a,double b){return arch::sample(a).point(y,b);};
        auto underside=[&](double a,double b){return arch::sample(a).point(b,-d-.008);};
        constexpr int braces=104;
        for(int i=0;i<braces;i++){
            double w=arch::length()/braces;
            double a=w*i,b=w*(i+1);
            auto left=arch::sample(a);
            auto right=arch::sample(b);
            if(left.at.z<.065&&right.at.z<.065)continue;
            double z1=i%2?-.20:-1.03,z2=-1.23-z1;
            V n=unit(Y-arch::pitch*left.along)*s;
            m.face(at(a,z1),at(a+.30,z1),at(b,z2),at(b-.3,z2),beam,n);
            m.face(at(a,-.21),at(a,-1.03),at(a+.11,-1.03),at(a+.11,-.21),flange,n);
            m.face(underside(a,.32*s),underside(a,3.8*s),underside(a+.099,3.8*s),
                  underside(a+.099,.32*s),oxide,-left.up);
            if(i%4==0){
                V along=unit(left.along+Y*arch::pitch);
                V p=left.point(y+.011*s,-.615);
                m.box(p,{.31,.012,.67},oxide,{along,n*s,left.up});
                for(double dz:{-.24,.24})for(double axis:{-.093,.093}){
                    V q=p+left.up*dz+along*axis;
                    m.cylinder(q,q+n*.016,.028,zinc,6,.023);
                }
            }
        }
        auto a=arch::sections().front();
        for(int i=1;i<=arch::count;i++){
            auto b=arch::sections()[i];
            double y1=s*3.22,y2=s*3.53;
            m.face(a.point(y1,-d-.015),a.point(y2,-d-.015),b.point(y2,-d-.015),
                   b.point(y1,-d-.015),beam,-a.up);
            a=b;
        }
    }
}

void piers(Mesh& m){
    auto& yard=site();
    for(size_t i=yard.archFirst;i<yard.passFirst;++i){
        auto& o=yard.objects[i];
        V p=o.center,b=o.half*2;
        bool plinth=b.x>1.;
        m.box(p,b,plinth?concrete:steel);
        if(plinth){
            m.box(p+Z*(b.z*.5-.062),{b.x+.005,b.y+.005,.042},zinc);
            continue;
        }
        m.box(p.flat()+.418*Z,{b.x+.026,b.y+.026,.08},deep);
        m.box(p+Z*(b.z*.5-.115),{b.x+.02,b.y+.02,.2},oxide);
        for(int k=0;k<4;k++){
            double z=.57+.229*k;
            if(z>b.z-.23)break;
            m.box(p.flat()+Z*z,{b.x+.006,b.y+.006,.226},k%2?deep:flange);
        }
        for(int s:{-1,1})for(int t:{-1,1}){
            V corner=p.flat()+X*(s*.489)+Y*(t*.456);
            m.cylinder(corner+Z*.375,corner+Z*.421,.069,deep,8);
            m.cylinder(corner+Z*.42,corner+Z*.467,.043,zinc,6);
        }
    }
}
}
void loopTrack(World& w){
    auto& m=w.mesh;
    approach(m,false);w.end({1419.,455.},118.,archLines);
    approach(m,true);w.end({1753.,496.},131.,archLines);
    V center=arch::sample(arch::length()*.5).at*.5+(arch::start+arch::sections().back().at)*.25;
    deck(m);piers(m);w.end(center,66.,archGroup);
    stiffeners(m);w.end(center,66.,archDetail);
}
} // namespace pg::art
