#include "luggage.hpp"
namespace pg::art::luggage {
namespace {
constexpr Paint scuff{0x272a2e,Trim},edge{0x414347,Interior},well{0x141619,Interior},
                felt{0x34363a,Fabric},seal{0x111215,Rubber},finish{0x2a2b2e,Interior},
                core{0x0b0c0e,Matte},casting{0x24272b,Trim},lock{0x66696e,WheelMetal},
                screw{0x3e4144,WheelMetal},pin{0x949795,Brushed},boot{0x202225,Conduit},
                green{0xadcdc0,Matte},lacquer{0x7d1f24,Primer};
struct Skin {
    Mesh& m;size_t first;Panel panel;
    Skin(Mesh& dst,Panel id):m(dst),first(m.vertices.size()),panel(id){}
    ~Skin(){
        for(size_t i=first;i<m.vertices.size();i++){
            auto& v=m.vertices[i];
            v.joints=uint32_t(panel);
            v.weights=panel==Panel::Shell?24:25;
        }
    }
};
void bolt(Mesh& m,V p,V n,double r=.0053){
    m.cylinder(p-n*.001,p+n*.001,r*1.52,screw,12);
    m.cylinder(p+n*.001,p+n*(.67*r),r,lock,6);
    m.cylinder(p+n*(.67*r),p+n*(.69*r),.45*r,core,6);
}
void rail(Mesh& m,V p,V q,V side,double width,double height,Paint mat){
    V t=q-p;
    m.box((p+q)*.5,{norm(t),width,height},mat,ortho(t,side));
}

// Moulded lamp seats. The C lens and its lamp case ride above this
// channel. The small reflector at the side of the car stays on the body.
void pocket(Mesh& m,int s){
    auto face=[=](double a,double t){
        double y=mix(.512,.766-.021*t,a);
        double h=.716+.082*smooth(.514,.579,y)+.006*smooth(.583,.689,y);
        double z=mix(h,.989-.035*a,t);
        double lip=-.758+.118*smooth(.554,.774,y);
        double x=mix(lip,-.582+.037*a,smooth(0.,.71,t));
        x+=.012*smooth(.1,.42,t)*smooth(.88,.52,t)*sin(pi*a);
        return V{x,y*s,z};
    };
    m.patch(22,18,scuff,[&](double u,double v){return face(s>0?1.-u:u,v);});
    // Cover the flange seam down inside the rear fascia, leaving the
    // exposed upper part with a fine rolled edge and two fixings.
    auto edgeAt=[=](double a){
        V p=face(a,0);
        double b=smooth(.514,.592,abs(p.y));
        p.z+=.013*b;
        p.x=mix(-.738,-.766,b)+.130*smooth(.562,.798,abs(p.y));
        return p;
    };
    m.patch(28,6,well,[&](double u,double v){
        double t=s>0?u:1.-u;
        V a=edgeAt(t);
        return mix(a,face(t,.205),v)+V{.021,0,-.074}*(4.*v*(1.-v));
    });
    m.patch(28,5,casting,[&](double u,double v){
        V a=edgeAt(s>0?u:1.-u);
        return a+V{.042,0,-.092}*v;
    });
    for(int k:{0,1})m.patch(8,18,well,[&](double u,double v){
        V p=face(k,v);
        V wing=k?V{.039,.005*s,-.01}:V{.005,-.037*s,-.013};
        return p+wing*u;
    });
    std::vector<V> bead;
    for(int i=1;i<=27;i++)bead.push_back(edgeAt(double(i)/28)+V{.005,0,-.004});
    m.line(bead,.0034,seal,7);
    for(double a:{.34,.73}){
        V from=edgeAt(a);
        V reach{.043,0,.002};
        rail(m,from+X*.003,from+reach,Y,.033,.005,edge);
        bolt(m,from+X*.024+Z*.003,Z,.0048);
    }
    V top=face(.364,.955);
    m.cylinder(top-X*.019,top-X*.004,.015,well,16);
    m.cylinder(top-X*.036,top-X*.018,.0115,seal,16,.014);
    m.cylinder(top-X*.037,top-X*.036,.008,edge,16);
    V at=face(.772,.705);
    m.cylinder(at-X*.006,at+X*.005,.017,seal,16);
    m.cylinder(at-X*.009,at-X*.005,.010,scuff,14);
    m.cylinder(at-X*.010,at-X*.009,.005,core,12);
}
void floor(Mesh& m){
    // Separate removable load floor, stitched edge and loop handle.
    auto plane=[](double u,double v){
        double y=.412*(2.*v-1.);
        double end=-.767+.225*y*y;
        return V{mix(end,.027,u),y,.558+.012*smooth(.37,.445,abs(y))-.002*u};
    };
    m.patch(28,32,felt,plane);
    std::vector<V> welt;
    for(int j=0;j<=32;j++)welt.push_back(plane(0.,j/32.));
    m.line(welt,.0024,seal);
    for(int s:{-1,1}){
        for(int j=0;j<20;j++){
            V a=plane(j/20.,s>0?1:0),b=plane((j+1)/20.,s>0?1:0);
            m.cylinder(a,b,.0025,well,6);
        }
        m.patch(24,9,felt,[&](double u,double v){
            V a=plane(u,s>0?1:0);
            double rise=.015+.068*smooth(.37,.145,u);
            return a+V{0.,.084*s,0.}*v+Z*(rise*smooth(0.,.63,v)-.002);
        });
        // Recessed load lamps under the parcel shelf.
        V lamp{-.472,.332*s,1.036};
        m.bevel(lamp+Z*.022,{.058,.112,.049},.01,finish,ry(-.05),2);
        m.bevel(lamp,{.032,.085,.014},.006,scuff,{},2);
        m.bevel(lamp-Z*.008,{.024,.061,.006},.002,{0xb7bdbe,DashLight},{},2);
        for(double y:{-.016,0.,.016})m.box(lamp-Z*.011+Y*y,{.024,.001,.001},edge);
    }
    m.patch(8,12,seal,[&](double u,double v){
        return V{mix(-.751,-.684,u),.028*(v-.5),.56+.019*sin(u*pi)};
    });
    m.bevel({-.746,0,.562},{.016,.039,.006},.002,scuff,{},1);
    // Fluted scuff plate over the crimped flange.
    auto threshold=[](double y){
        return V{-.839+.289*y*y,y,.664+.005*smooth(.09,.414,abs(y))};
    };
    for(int s:{-1,1}){
        m.patch(6,24,scuff,[&](double u,double v){
            V p=threshold(s*mix(.048,.436,s>0?v:1-v));
            return p+V{.058*u-.015,0.,-.019*sq(2.*u-1.)};
        });
        for(int j=0;j<23;j++){
            V a=threshold((.087+.0142*j)*s);
            m.line({a+V{-.007,0,-.006},a+V{.009,0,.001},
                    a+V{.022,0,0.},a+V{.031,0,-.005}},.0012,edge,5);
        }
        V plug=threshold(.296*s)+X*.015;
        m.cylinder(plug,plug+Z*.0018,.011,well,16);
        m.cylinder(plug+Z*.0018,plug+Z*.0021,.0089,edge,14);
        V pad=threshold(.063*s)+X*.016;
        m.bevel(pad-Z*.009,{.042,.011,.019},.004,casting,{},2);
    }
    // A recessed lock receiver, with exposed pin and guide ramps.
    m.bevel({-.82,0,.605},{.052,.098,.035},.009,core,{},2);
    for(int s:{-1,1}){
        m.box({-.821,.028*s,.628},{.031,.007,.031},screw);
        bolt(m,{-.82,.042*s,.621},Z);
    }
    m.cylinder({-.821,-.031,.64},{-.821,.031,.64},.0046,pin,12);
    m.cylinder({-.821,-.018,.64},{-.821,.018,.64},.0057,seal,12);
    std::vector<V> band;
    for(int i=-24;i<=24;i++){
        double y=i*.019;
        band.push_back(threshold(y)+V{-.017,0.,-.021+.011*smooth(.423,.456,abs(y))});
    }
    m.line(band,.0068,seal,9);
}

// Developed contours of the underside trim. X points into the cargo
// area. Each row has its own bow and setback near the tail lamps.
V cover(double u,double v){
    double span=.452+.043*smooth(0.,.26,v)-.042*smooth(.84,1.,v);
    double y=span*u;
    double z=.69+.342*v+.022*u*u*(1.-v)-.034*u*u*smooth(.73,1.,v);
    double x=-.803+.137*v+.334*y*y;
    x+=.009*smooth(.017,.09,v)*smooth(.99,.88,v)*smooth(.99,.89,abs(u));
    x-=.021*smooth(.70,1.,v);
    x-=.004*smooth(.35,.38,abs(y))*smooth(.43,.39,abs(y));
    return {x,y,z};
}
void trim(Mesh& m){
    // Hem rolled around the painted license recess. Behind the
    // pressing a rigid plastic panel covers the latch and harness.
    m.patch(50,21,finish,[](double u,double v){return cover(2.*u-1.,v);});
    auto lower=[](double t){
        double y=t*.537;
        return V{-.909+.314*y*y,y,.644+.019*sq(t*t)};
    };
    m.patch(56,6,lacquer,[&](double u,double v){
        double t=2.*u-1.;
        return mix(lower(t),cover(t,0.),v)+V{.021,0.,-.012}*(4.*v*(1.-v));
    });
    m.patch(52,5,lacquer,[&](double u,double v){
        double t=2.*u-1.;
        V a=cover(t,1.);
        V b={-.628+.598*sq(a.y),a.y*1.06,1.103-.033*t*t};
        return mix(a,b,v)-Z*(.013*sin(pi*v));
    });
    for(int s:{-1,1}){
        m.patch(8,21,lacquer,[&](double u,double v){
            V a=cover(s,v);
            V b=lower(s);
            b.z=mix(b.z,.984,v);b.y+=.036*s*smooth(.21,.6,v);
            b.x+=.125*v;
            return mix(a,b,u)+V{.015,.009*s,0}*sin(u*pi);
        });
    }
    std::vector<V> seamLine;
    for(int j=0;j<52;j++)seamLine.push_back(cover(2.*j/52.-1.,0.));
    for(int j=0;j<24;j++)seamLine.push_back(cover(1.,j/24.));
    for(int j=0;j<52;j++)seamLine.push_back(cover(1.-2.*j/52.,1.));
    for(int j=0;j<24;j++)seamLine.push_back(cover(-1.,1.-j/24.));
    m.line(seamLine,.0033,seal,7,true);
    for(int s:{-1,1}){
        std::vector<V> fluting;
        for(int i=1;i<=16;i++)fluting.push_back(cover(s*.823,.126+i*.046));
        m.line(fluting,.0018,edge,5);
    }
    auto local=[](double u,double v){
        V t=unit(cover(u+.002,v)-cover(u-.002,v)),w=unit(cover(u,v+.002)-cover(u,v-.002));
        return ortho(cross(t,w),t);
    };
    // Two rubber adjusters and the screws around the removable trim.
    for(int s:{-1,1}){
        V pad=mix(lower(.84*s),cover(.84*s,0.),.58)+V{.024,0.,-.012};
        V axis=unit({.54,.06*s,-.91});
        m.cylinder(pad+axis*.005,pad+axis*.009,.019,screw,14);
        m.cylinder(pad+axis*.007,pad+axis*.024,.014,seal,16,.011);
        m.cylinder(pad+axis*.024,pad+axis*.025,.008,edge,14);
        for(double v:{.075,.885})for(double u:{.24,.913}){
            V p=cover(u*s,v),n=local(u*s,v).a;
            m.cylinder(p-n*.001,p+n*.001,.0071,well,12);
            m.cylinder(p+n*.001,p+n*.0019,.0057,edge,12,.0047);
        }
        // Pull recess with an inset floor, lip and rounded corners.
        V p=cover(.562*s,.203);
        M r=local(.562*s,.203);
        m.bevel(p+r.a*.001,{.012,.151,.062},.006,scuff,r,3);
        m.bevel(p+r.a*.006,{.006,.132,.045},.003,core,r,2);
        m.bevel(p+r.a*.011-r.c*.012,{.015,.121,.015},.005,edge,r,3);
    }
    // Low-profile close button, with a split silhouette and lift arrow.
    V p=cover(-.273,.143);
    M r=local(-.273,.143);
    m.bevel(p+r.a*.002,{.011,.052,.044},.005,well,r,2);
    m.bevel(p+r.a*.008,{.004,.044,.036},.002,scuff,r,2);
    auto symbol=[&](double y,double z){return p+r*V{.0105,y,z};};
    m.line({symbol(-.011,-.003),symbol(-.009,.003),symbol(.004,.003),
            symbol(.011,-.001),symbol(.011,-.004),symbol(-.011,-.004)},.00087,green,5);
    m.cylinder(symbol(.003,.005),symbol(.009,.011),.001,green,6);
    // Emergency release on the inner lip, and the cinch/lock unit at
    // the centreline. The jaws straddle the body-mounted striker.
    V handle=cover(0.,.102);
    M axes=local(0.,.102);
    m.bevel(handle+axes.a*.002,{.019,.091,.054},.009,well,axes,3);
    m.bevel(handle+axes.a*.012,{.008,.057,.022},.004,green,axes,3);
    m.box(handle+axes.a*.016,{.002,.021,.003},scuff,axes);
    m.bevel({-.83,0.,.668},{.052,.083,.05},.007,scuff,ry(.158),2);
    m.bevel({-.818,0.,.651},{.022,.052,.052},.004,core,{},2);
    for(int s:{-1,1}){
        m.bevel({-.818,.015*s,.644},{.021,.008,.036},.003,screw,ry(.08),1);
        m.box({-.821,.015*s,.625},{.014,.009,.006},lock);
        bolt(m,{-.804,.029*s,.668},X,.0042);
    }
}

V base(int s){return {-.211,.566*s,1.158};}
V moving(int s){return {-.257,.556*s,1.151};}
V lower(int s){return {-.583,.557*s,.966};}
V upper(int s){return {-.337,.557*s,1.124};}
void eyes(Mesh& m,int s,bool lid){
    V n=Y*s;
    V half=lid?moving(s):base(s);
    V other=lid?upper(s):lower(s);
    V attach=lid?V{-.395,.554*s,1.095}:V{-.293,.565*s,1.105};
    V inward=unit(half-attach);
    V along=unit(cross(inward,n)*s);
    rail(m,half,attach,n,.008,.023,casting);
    for(double d:{.024,.67*norm(attach-half)})bolt(m,half-inward*d+n*.0043,n,.0046);
    m.cylinder(half-n*.012,half+n*.009,.011,casting,14);
    bolt(m,half+n*.009,n,.006);
    m.cylinder(other-n*.012,other+n*.012,.0095,casting,14);
    m.ellipsoid(other,{.008,.008,.008},pin,{},12,7);
    if(!lid){
        rail(m,other-along*.014,other,n,.025,.032,casting);
        m.cylinder(other-X*.029,other+X*.016,.013,casting,10);
    }else{
        m.cylinder(other+Z*.01,other-Z*.007,.006,screw,10);
        bolt(m,attach+n*.005,n,.0043);
    }
}
} // namespace
void equipment(Mesh& m){
    {
        Skin skin(m,Panel::Shell);
        floor(m);
        for(int s:{-1,1}){pocket(m,s);eyes(m,s,false);}
    }
    {
        Skin skin(m,Panel::Deck);
        trim(m);
        for(int s:{-1,1})eyes(m,s,true);
    }
}
void linkage(Mesh& m,const PanelView& view){
    auto& motion=view.f.parts[int(Panel::Deck)];
    auto& assembly=frameDef().parts[int(Panel::Deck)];
    for(int s:{1,-1}){
        int side=s<0;
        auto& root=assembly.sockets[side];
        Pose lid=view.pose(root.pickup);
        V body=travel(view.f,root.support),offset=travel(view.f,root.pickup);
        V a=base(s)+body,b=lid*(moving(s)+offset);
        V foot=lower(s)+body,tip=lid*(upper(s)+offset);
        V n=Y*s;
        bool torn=motion.failed&(1u<<side);
        // Both pivot leaves and the link knee are visible as the lid
        // rises. The two pivot-to-knee lengths are invariant. If a
        // bracket tears it carries its own half, even in flight.
        double length=norm(b-a);
        V tangent=unit(b-a,Z),bisect=(a+b)*.5;
        V normal=unit(cross(tangent,Y),-X);
        V knee=bisect+normal*sqrt(max(0.,sq(.091)-.25*sq(length)));
        bool apart=torn||length>.193;
        V first=apart?a+V{-.067,0.,-.055}:knee;
        V last=apart?b+lid.r*V{-.041,0.,-.066}:knee;
        for(double step:{-.007,.007}){
            rail(m,a+n*step,first+n*step,n,.004,.018,casting);
            rail(m,last+n*step*1.52,b+n*step*1.52,n,.004,.018,casting);
        }
        m.cylinder(first-n*.013,first+n*.013,.0085,screw,12);
        bolt(m,first+n*.013,n,.0057);
        // Telescoping powered strut and rod eyes. The two separate
        // ends never stretch between flying parts.
        V axis=unit(tip-foot);
        double span=norm(tip-foot);
        bool split=apart||motion.checkBreak||span>.563||span<.203;
        if(split)axis=unit({.262,.027*s,.13});
        V upperAxis=split?lid.r*unit({.245,0,.142}):axis;
        V barrel=foot+axis*.244;
        m.cylinder(foot,barrel,.0142,casting,14);
        m.cylinder(foot+axis*.025,barrel-axis*.027,.0157,scuff,14);
        m.cylinder(barrel-axis*.021,barrel,.0167,seal,14);
        m.cylinder(barrel,barrel+axis*.004,.0137,lock,12);
        m.cylinder(tip,tip-upperAxis*.032,.0108,casting,12);
        m.cylinder(tip-upperAxis*.032,split?tip-upperAxis*.143:barrel,.0068,pin,12);
        // Flexible loom on the left. Retain finite tails if it breaks.
        if(s<0)continue;
        V socket=a+V{-.069,-.015,-.03},clip=b+lid.r*V{-.025,-.017,-.004};
        auto cable=[&](V u,V v,V w,V end){
            auto path=spline({u,v,w,end},5);
            size_t start=m.vertices.size();
            m.line(path,.0067,boot,8);
            double distance=0.;
            for(size_t i=0;i<path.size();i++){
                if(i)distance+=norm(path[i]-path[i-1]);
                for(int j=0;j<8;j++)m.vertices[start+8*i+j].v=float(distance);
            }
        };
        if(!apart&&norm(clip-socket)<.275)
            cable(socket,socket+V{-.046,-.005,-.007},clip+lid.r*V{-.051,.0,-.018},clip);
        else{
            cable(socket,socket-X*.019,socket-X*.043-Z*.025,socket-X*.045-Z*.04);
            cable(clip,clip-lid.r.a*.014,clip-lid.r.a*.033-Z*.011,clip-lid.r.a*.035-Z*.041);
        }
    }
}
} // namespace pg::art::luggage
