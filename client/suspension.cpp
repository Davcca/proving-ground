#include "mesh.hpp"

namespace pg::art {
// Cutaway of the equivalent links. This is the same hub and steering
// triangle as in geometry(). The housings and fixture are illustrative.
void suspensionModel(const State& a,Mesh& m,int i){
    m.clear();m.pose={};
    const auto& w=a.wheels[i];
    auto g=geometry(w,i,a.rack.travel);
    const V datum=w.datum(i), spindle=g.point, axle=rz(g.yaw)*rx(-w.camber)*Y;
    constexpr Paint zinc{0xb3bfc9,Brushed},satin{0x5c6e7c,WheelMetal},base{0x25313b,Trim},
        mint{0x33dfbb,WheelMetal},flame{0xff6929,WheelMetal},copper{0xd79c61,WheelMetal};
    auto bolt=[&](V p,V n,double r){
        m.cylinder(p,p+n*.004,r*1.52,satin,28);
        m.cylinder(p+n*.004,p+n*.014,r,zinc,6);
        m.cylinder(p+n*.014,p+n*.0147,r*.48,base,6);
    };
    auto bush=[&](V p,V n,double r){
        m.cylinder(p-n*r,p+n*r,r,satin,28);
        m.cylinder(p-n*(r+.002),p+n*(r+.002),r*.78,rubber,28);
        for(double s:{-1.,1.})bolt(p+n*(s*(r+.003)),n*s,r*.409);
    };
    auto beam=[&](V p,V q,double ra,double rb,Paint finish){
        m.cylinder(p,q,ra,finish,12,rb);
        m.ellipsoid(p,{ra,ra,ra},finish);
        m.ellipsoid(q,{rb,rb,rb},finish);
    };

    V shelf={datum.x,.188,.019};
    m.bevel(shelf,{.821,.284,.049},.009,base);
    m.bevel(shelf+Z*.032,{.795,.266,.017},.005,satin);
    for(double s:{-1.,1.}){
        V foot=shelf+V{s*.325,0.,.048};
        m.cylinder(foot-Z*.04,foot,.045,rubber,26);
        for(double t:{-1.,1.})bolt(foot+Y*(.089*t),Z,.013);
    }
    V top=datum+V{.018,-.255,.401},post={datum.x,.167,top.z};
    m.bevel({post.x,post.y,(top.z+.048)*.5},{.136,.122,top.z-.048},.008,base);
    m.bevel(post+V{.006,.189,.026},{.149,.507,.064},.012,base);
    m.cylinder(top-Z*.023,top+Z*.054,.080,satin,44);
    for(int n=0;n<3;n++)bolt(top+heading(n*2*pi/3)*.056+Z*.055,Z,.009);
    bolt(top+Z*.055,Z,.014);
    m.bevel(post+V{0.,-.061,-.192},{.092,.007,.32},.002,satin);
    for(int n=0;n<=28;n++){
        m.box(post+V{.013,-.0649,-.05-.01*n},{n%5==0?.048:.021,.001,.0018},n%5==0?mint:zinc);
    }
    V joint=spindle-axle*.117;
    V lower=joint+V{.01,-.023,-.113},upper=joint+V{-.028,-.033,.183};
    beam(lower,joint,.026,.041,satin);
    beam(joint,upper,.039,.025,satin);
    m.cylinder(joint-axle*.027,spindle+axle*.048,.053,zinc,32);
    m.cylinder(joint-axle*.031,joint+axle*.014,.067,satin,36);
    bolt(joint-axle*.032,-axle,.019);

    for(int k=0;k<2;k++){
        V p=k?upper:lower;
        double L=k?(front(i)?.318:.375):(front(i)?.426:.448);
        double H=k?(front(i)?.111:.08):(front(i)?-.011:-.008);
        V h=datum+V{k?-.028:.01,-(k?.150:.140)-L,(k?.183:-.113)-H};
        double x=k?.152:.216;
        V saddle={h.x,.167,h.z};
        m.bevel(saddle,{2*x+.09,.08,.08},.008,base);
        for(double side:{-1.,1.}){
            V pivot=h+X*(x*side);
            beam(pivot,p,k?.018:.025,k?.015:.023,zinc);
            beam(saddle+X*(x*side),pivot,.033,.026,satin);
            bush(pivot,X,k?.027:.034);
        }
        beam(mix(h-X*x,p,.53),mix(h+X*x,p,.53),.011,.011,satin);
        bush(p,Z,.019);
    }

    // The amber link runs all the way from its actual chassis pickup
    // to the steering arm. Its changing angle is visible at full bump.
    beam(joint,g.kingpin,.022,.021,satin);
    beam(g.kingpin,g.outer,.027,.02,satin);
    beam(g.inner,{g.inner.x,.167,g.inner.z},.031,.031,base);
    beam(g.inner,g.outer,.012,.014,flame);
    V axis=unit(g.outer-g.inner);
    m.cylinder(g.inner+axis*.05,g.inner+axis*.098,.017,copper,6);
    for(int j=0;j<7;j++){
        double t=j*.005;
        m.ring(g.inner+axis*(.118+t),axis,.0125,.0018,zinc,16);
    }
    bush(g.inner,X,.024);bush(g.outer,Z,.021);

    // Telescoping damper and helix between the top seat and a moving
    // point on the lower control arm.
    V foot=mix(lower,datum+V{.01,-.587,-.103},.29);
    axis=unit(top-foot);
    V t=unit(cross(axis,X)),b=cross(axis,t);
    V cap=top-axis*.028,seat=foot+axis*.154;
    bush(foot,X,.035);
    m.cylinder(foot,seat,.026,base,36);
    m.cylinder(seat,cap,.013,chrome,36);
    m.cylinder(foot+axis*.053,foot+axis*.114,.027,flame,32);
    for(double u:{.04,.121,.133})m.ring(foot+axis*u,axis,.026,.002,zinc);
    for(V p:{cap,seat})m.cylinder(p-axis*.007,p+axis*.007,.064,base,44);
    // Place the striker at the tuned onset of bump. The ribs shorten
    // with the remaining gap once the stop contributes force.
    double span=norm(cap-seat),excess=w.q-w.kit.tune().stop;
    double contact=span+.68*excess;
    double reach=min(span,contact);
    double collar=contact-.077;
    m.cylinder(cap,cap-axis*collar,.018,satin,32);
    for(int n=0;n<5;n++){
        double z=collar+n*(reach-collar)/5.;
        m.cylinder(cap-axis*z,cap-axis*(z+(reach-collar)*.188),
                   excess>0.?.033:.027,excess>0.?flame:copper,24,.024);
    }
    std::vector<V> wire;
    for(int j=0;j<=216;++j){
        double v=j/216.,q=v*2*pi*6.66;
        wire.push_back(mix(seat,cap,v)+(t*cos(q)+b*sin(q))*.048);
    }
    m.line(wire,.0078,mint,10);
    // Reference index and moving pointer read against the fixed scale.
    V pin=post+V{-.043,-.071,-.194+w.q};
    m.box(pin,{.04,.009,.006},flame);
    m.box(pin-X*.017,{.008,.009,.016},flame);
}
}

