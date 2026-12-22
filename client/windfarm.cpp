#include "pavement.hpp"
namespace pg::art::farm {
using namespace paving;
// The wind setting describes the car's surroundings. A modest prevailing
// breeze higher up keeps the blades turning even in a still valley. Both
// the heading and the phase are functions of the drive, never draw order.
Motion motion(const Turbine& tower,V wind,double time){
    V current=heading(.57)*(-4.3-.67*sin(3.*tower.phase))+1.32*wind.flat();
    double speed=norm(current),r=tower.height*.504;
    double rate=min(73.,speed*7.4)*smooth(2.4,4.,speed)*smooth(29.,24.,speed)/r;
    Pose head{tower.top(),rz(angle(-current))};
    return {head,{head*V{.052*tower.height,0.,0.},head.r*rx(tower.phase+time*rate)},rate};
}
namespace {
// Use the same radius from buried toe to service hatch as the solid
// column. Thin zinc hoops and seams are part of the welded shell.
void column(World& w,const Turbine& t){
    auto& m=w.mesh;
    auto& object=site().objects.at(t.object);
    V p=t.base;
    double h=t.height,r=t.radius(),toe=object.center.z-object.half.z-p.z;
    double sill=t.plinth;
    auto section=[&](double z,double end,Paint mat,double radius,int sides=96){
        m.cylinder(p+Z*z,p+Z*end,radius,mat,sides,-1.,false);
    };
    constexpr double neck=5.;
    section(toe,sill,{0xcacbc6,Precast},r,128);
    section(sill,sill+.094,deep,r,128);
    section(sill+.094,sill+.161,zinc,r,128);
    section(sill+.161,neck,white,r,128);
    section(sill+.232,sill+.41,{0xe6982c,Trackside},r+.004,128);
    w.end(p+Z,6.6,foot);
    // Retain the old lower edge when revisiting recordings on the
    // earlier collision survey.
    section(0.,neck,white,r,64);
    w.end(p+Z*2.5,4.,former);
    // Rolled sections meet at dark narrow compression seams. A full
    // band on the upper section helps show the tower against the sky.
    double crown=.013*h;
    auto radius=[&](double z){return mix(r,crown,(z-neck)/(h-neck));};
    double previous=neck;
    for(double stop:{h*.214,h*.422,h*.642,h*.816,h*.881,h*.937,h}){
        auto tint=stop==h*.937?Paint{0xd33824,Trackside}:white;
        m.cylinder(p+Z*previous,p+Z*stop,radius(previous),tint,64,radius(stop),false);
        if(stop<h)section(stop-.035,stop+.035,zinc,radius(stop)+.009,64);
        previous=stop;
    }
    w.end(p+Z*(h*.5),h*.51);
    // Paint and a flush, curved access hatch on the road-facing side.
    V facing=unit((V{1140.,760.}-p).flat(),X);
    double yaw=angle(facing);
    auto panel=[&](double z,double top,double half,double out,Paint tone){
        int n=16;
        for(int i=0;i<n;++i){
            auto radial=[&](int k){return heading(yaw+half*(2.*k/n-1.)/r);};
            V a=p+radial(i)*(r+out),b=p+radial(i+1)*(r+out);
            m.face(a+Z*z,b+Z*z,b+Z*top,a+Z*top,tone,unit(radial(i)+radial(i+1)));
        }
    };
    panel(sill+.14,sill+2.49,.62,.008,deep);
    panel(sill+.17,sill+2.46,.59,.014,zinc);
    panel(sill+.241,sill+2.39,.525,.019,{0xd9dcd5,Trackside});
    panel(sill+1.57,sill+1.89,.163,.025,{0xf4af37,Trackside});
    for(int k=0;k<6;k++){
        double z=sill+.38+k*.054;
        panel(z,z+.026,.277,.025,deep);
    }
    for(int i=0;i<32;i++){
        V dir=heading(i*(2.*pi/32.)+yaw);
        if(dot(dir,facing)>.955)continue;
        V a=p+dir*(r-.006)+Z*(sill+.051);
        m.cylinder(a,a+dir*.025,.026,{0xb7b9b3,Trackside},6);
    }
    w.end(p+Z*(sill+1.2),3.7,detail);
}
void nacelle(Mesh& m,double h){
    Paint shell{0xe2e1de,Trackside};
    m.bevel(-X*(.012*h),V{.093,.040,.035}*h,.006*h,shell,{},2);
    m.cylinder(-Z*(.026*h),-Z*(.016*h),.0145*h,zinc,32);
    m.cylinder(X*(.029*h),X*(.052*h),.014*h,deep,28);
    m.cylinder(X*(.036*h),X*(.042*h),.0144*h,zinc,28);
    for(double side:{1.,-1.})for(int k=0;k<7;k++)
        m.box(V{-.049+k*.0037,side*.02,.002}*h,V{.002,.0008,.013}*h,deep);
    m.bevel(V{-.033,0.,.019}*h,V{.031,.028,.0056}*h,.0023*h,zinc,{},1);
    m.cylinder(V{-.031,0.,.02}*h,V{-.031,0.,.029}*h,.057,zinc,8);
    m.cylinder(V{-.031,0.,.029}*h,V{-.031,0.,.031}*h,.149,{0xd33824,Trackside},10);
}
void runner(Mesh& m,double h){
    m.ellipsoid({},{.024*h,.022*h,.022*h},white,{},20,12);
    constexpr int steps=12;
    struct Cut {double length,center,chord,thickness,pitch;};
    constexpr Cut cuts[]={
        {.011,0.,.011,.010,15.}, {.056,0.,.012,.011,14.},
        {.112,.005,.021,.008,12.}, {.184,.005,.019,.005,9.},
        {.247,.004,.016,.0037,6.}, {.37,.003,.010,.0026,4.},
        {.411,.002,.008,.0021,3.}, {.438,.002,.006,.0018,2.4},
        {.467,.002,.0049,.0015,2.}, {.504,.004,.0014,.0008,1.8}
    };
    for(int k=0;k<3;++k){
        M r=rx(k*2.*pi/3.);
        for(size_t j=1;j<std::size(cuts);j++){
            Paint paint=(j==7||j==9)?Paint{0xd93e28,Trackside}:white;
            auto at=uint32_t(m.vertices.size());
            for(auto& c:{cuts[j-1],cuts[j]}){
                M section=r*rz(c.pitch*deg);
                for(int l=0;l<steps;l++){
                    double a=l*(2.*pi/steps),u=sin(a),v=cos(a);
                    V wing=section*V{c.thickness*v*(1.-.32*u),c.chord*u,0.};
                    V normal=section*unit({c.chord*v,c.thickness*(u+.19*v*v),0.});
                    m.vertex((r*V{.017*c.length*c.length,c.center,c.length}+wing)*h,normal,paint);
                }
            }
            for(int i=0;i<steps;i++){
                auto a=at+i,b=at+(i+1)%steps;
                m.quad(a,b,b+steps,a+steps);
            }
            if(j+1==std::size(cuts))for(int i=2;i<steps;i++)
                m.tri(at+steps,at+steps+i-1,at+steps+i);
        }
    }
}
}
void generate(World& w){
    const auto& towers=site().turbines;
    if(towers.size()!=count)throw std::runtime_error("Turbine survey and draw groups disagree");
    for(int i=0;i<count;i++){
        const auto& t=towers[i];auto& m=w.mesh;
        column(w,t);
        nacelle(m,t.height);w.end(t.top(),.084*t.height,heads+i);
        runner(m,t.height);w.end(t.top(),.52*t.height,rotors+i);
    }
}
} // namespace pg::art::farm
