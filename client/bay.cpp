#include "bay.hpp"
#include "body_points.hpp"

namespace pg::art::bay {
namespace {
constexpr Paint eCoat{0x272b31,Trim}, zinc{0x858c91,WheelMetal}, alloy{0xadb3b4,WheelMetal},
    stamping{0xb0141f,Primer}, polymer{0x22262a,Matte}, channel{0x0d0e10,Matte},
    witness{0x2d98c4,Matte};
enum Part : unsigned {Bonnet=1,Tub=12,Condenser=18,Apron=19,Carrier=20,Frame=21,Spring=22};

// Use one set of anchors per connected assembly. A long part is meshed
// along its length so that it can follow a local collapse at either end.
struct Bind {
    Mesh& mesh;
    Part part;
    size_t start;
    Bind(Mesh& dst,Part group):mesh(dst),part(group),start(dst.vertices.size()){}
    ~Bind(){for(size_t i=start;i<mesh.vertices.size();++i)mesh.vertices[i].weights=part;}
};
void fastener(Mesh& m,V p,V up,double r,Paint coat=zinc,bool mark=false){
    V n=up*r;
    m.cylinder(p-n*.26,p+n*.22,r*1.35,coat,12);
    m.cylinder(p+n*.21,p+n*.917,r,coat,6,.962*r);
    m.cylinder(p+n*.902,p+n,r*.965,coat,6,.815*r);
    m.cylinder(p+n,p+n*1.013,r*.408,polymer,6);
    if(mark){
        V side=unit(cross(up,abs(up.x)>.7?Y:X));
        m.line({p+n*1.01+side*(r*.49),p+n*1.01+side*(r*.91),
                p+n*.18+side*(r*1.07),p+n*.18+side*(1.277*r)},r*.105,witness,5);
    }
}
void rail(Mesh& m,const std::vector<V>& path,double width,double height,Paint p,V right=Y){
    for(size_t i=1;i<path.size();++i){
        V a=path[i-1],b=path[i];
        double d=norm(b-a);
        int pieces=max(1,int(std::ceil(d/.028)));
        M r=ortho(b-a,right);
        for(int j=0;j<pieces;++j){
            m.box(mix(a,b,(j+.5)/pieces),{d/pieces+.0004,width,height},p,r);
        }
    }
}
void upperHinges(Mesh& m,int s){
    V joint=hinge(s),lateral=Y*s;
    auto q=[&](double x,double y,double z){return V{x,y*s,z};};
    // Folded, dogleg arm from the pivot to the two studs on the pressing.
    {
        Bind part(m,Bonnet);
        auto link=std::vector{joint,q(2.541,.673,.898),q(2.575,.65,.891),
                              q(2.604,.611,.878),q(2.669,.609,.87),q(2.732,.608,.863)};
        rail(m,link,.012,.008,stamping);
        for(auto& d:link)d+=lateral*.0063-Z*.007;
        rail(m,link,.0032,.012,stamping);
        V bed=q(2.68,.608,.870);
        M R=ry(.136);
        rail(m,{bed-R.a*.0665,bed+R.a*.0665},.028,.009,stamping);
        for(int i:{-1,1})fastener(m,bed+R*V{i*.047,0,-.0046},-R.c,.0074,zinc,i==s);
        m.cylinder(joint-lateral*.009,joint+lateral*.009,.0117,stamping,18);
        V ball=upper(s);
        bed=ball+Z*.009+lateral*.015;
        rail(m,{bed-ry(.1).a*.033,bed+ry(.1).a*.033},.022,.006,eCoat);
        for(int i:{-1,1})fastener(m,bed+V{i*.024,0,-.003-.0024*i},-Z,.0054);
        m.cylinder(ball+lateral*.018,ball,.0043,steel,8);
        m.ellipsoid(ball+lateral*.015,{.009,.006,.012},eCoat,{},8,4);
    }
    {
        Bind part(m,Apron);
        V lug=joint+lateral*.012;
        rail(m,{lug,q(2.518,.698,.87),q(2.572,.678,.825),q(2.631,.601,.783)},.012,.025,stamping);
        m.cylinder(lug-lateral*.003,lug+lateral*.006,.0147,stamping,16);
        m.cylinder(joint-lateral*.011,lug+lateral*.008,.0057,zinc,12);
        fastener(m,joint-lateral*.009,-lateral,.0068,zinc);
        V ball=lower(s);
        rail(m,{ball+lateral*.014,q(3.21,.532,.718),q(3.174,.532,.643)},.016,.009,eCoat);
        m.cylinder(ball+lateral*.023,ball,.0046,steel,10);
        fastener(m,ball+lateral*.015,lateral,.006,zinc,true);
        m.bevel(ball+lateral*.014-Z*.011,{.042,.016,.006},.002,eCoat,ry(.27),1);
    }
}
void hoodStops(Mesh& m,int s){
    // Telescoping adjustable stops at the two front cup depressions.
    V center{3.553,.337*s,.655};
    M R=ry(.345);
    {
        Bind part(m,Bonnet);
        m.profile(center,-R.c,{{-.003,.001},{-.003,.019},{.002,.019},{.003,.014},
            {.004,.012},{.005,.014},{.007,.014},{.008,.012},{.009,.014},{.011,.014},
            {.012,.013},{.013,.014},{.014,.016},{.018,.016},{.019,.014},{.019,.0001}},rubber,16);
    }
    {
        Bind part(m,Tub);
        V p=center-R.c*.020;
        m.cylinder(p-R.c*.008,p,.019,polymer,18,.018);
        m.ring(p,R.c,.017,.00092,eCoat,18,4);
        fastener(m,p-R.c*.004,R.c,.0064);
        V base{3.159,s*.202,.518};
        m.cylinder(base-Z*.016,base,.022,polymer,20);
        m.ring(base,Z,.021,.0018,eCoat,20,4);
        fastener(m,base,Z,.0084);
    }
}
void striker(Mesh& m){
    Bind part(m,Bonnet);
    V mid=catchPin+Z*.054;
    M R=ry(.389);
    m.bevel(mid,{.052,.089,.0062},.0025,zinc,R,2);
    m.bevel(mid-R.c*.003,{.047,.031,.004},.0017,eCoat,R,1);
    for(int s:{1,-1})fastener(m,mid-R.c*.0035+Y*(.032*s),-R.c,.0061,alloy,s==1);
    std::vector<V> loop;
    loop.push_back(mid-X*.016+Z*.007);
    for(int i=0;i<=12;++i){
        double t=pi*i/12;
        loop.push_back(catchPin+V{-.016*cos(t),0,.016*(1.-sin(t))});
    }
    loop.push_back(mid+X*.016-Z*.006);
    m.line(loop,.0052,alloy,14);
}
void latch(Mesh& m){
    Bind part(m,Carrier);
    // Stamped steel lock carrier below the slotted receiver and seal.
    V c=catchPin;
    m.bevel(c-X*.028-Z*.04,{.009,.128,.139},.004,zinc,{},1);
    m.bevel(c-Z*.046,{.055,.084,.085},.012,eCoat,{},1);
    m.cylinder(c-X*.021-Z*.012,c+X*.029-Z*.012,.0254,polymer,18);
    m.cylinder(c-X*.032-Z*.012,c+X*.032-Z*.012,.0113,zinc,16);
    for(int s:{-1,1}){
        V edge=c+Y*(s*.022);
        m.bevel(edge+Z*.009,{.058,.023,.052},.004,zinc,{},1);
        fastener(m,edge+V{-.022,s*.026,-.036},X,.008,alloy,true);
        fastener(m,edge+V{.029,s*.0001,.008},X,.0061);
        m.bevel(edge+Z*.038,{.074,.029,.006},.002,eCoat,ry(.129),1);
    }
    m.bevel(c+Z*.035,{.070,.02,.004},.0012,channel,ry(.129),1);
    for(int s:{-1,1}){
        m.line({c+V{-.027,.011*s,.043},c+V{-.021,.008*s,.043},
                c+V{.02,.008*s,.038},c+V{.028,.012*s,.035}},.0017,zinc);
    }
    m.box(c+V{-.007,-.054,-.016},{.027,.023,.016},eCoat);
    m.box(c+V{-.007,-.059,-.015},{.029,.008,.01},{0xb83f50,Matte});
}
void washer(Mesh& m){
    Bind part(m,Carrier);
    V cap{3.574,.174,.638};
    M R=ry(.144);
    Paint crown{0x25282c,Trim},print{0x899498,Matte};
    m.cylinder(cap-R.c*.062,cap,.0231,alloy,18);
    m.profile(cap,R.c,{{-.008,.023},{-.007,.028},{-.001,.029},{.001,.028},{.001,.025},
            {.002,.024},{.003,.0001}},crown,24);
    m.bevel(cap-R.a*.028,{.015,.026,.004},.0015,crown,R,1);
    for(int i=0;i<16;++i){
        V axis=R*heading(i*pi/8);
        V c=cap+axis*.028;
        m.cylinder(c-R.c*.006,c,.0014,crown,5);
    }
    auto pos=[&](double a,double b){return cap+R*V{a*.001,b*.001,.0035};};
    m.line({pos(-7,16),pos(-10,6),pos(-10,-6),pos(-7,-16),pos(4,-11),pos(2,-4),
        pos(2,4),pos(4,11)},.00078,print,5,true);
    for(int s:{1,-1}){
        m.line({pos(5,0),pos(-5,5*s),pos(-12,10*s),pos(-10,16*s)},.00068,print);
        for(int i=0;i<3;i++)m.ellipsoid(pos(-6-i*2,9*s),{.0007,.0007,.0007},print,{},5,3);
    }
}

constexpr Paint hot{0xf26924,Trim},pipe{0xb3b6b9,WheelMetal},capYellow{0xe8c05e,Matte},
                harness{0x2a2d32,Conduit},textile{0x292a2b,Fabric},tag{0xe7e6df,Matte};
void band(Mesh& m,V mid,V axis,double r,Paint coat=zinc){
    m.cylinder(mid-axis*.005,mid+axis*.005,r+.0014,coat,12);
    m.cylinder(mid+axis*.001,mid+axis*.004,r+.0018,eCoat,10);
    V a=unit(cross(axis,abs(axis.x)<.75?X:Y));
    V n=cross(axis,a);
    m.box(mid+n*r,{.009,.013,.004},coat,ortho(axis,a));
}
void hose(Mesh& m,const std::vector<V>& path,double r,Paint p=harness,int clamps=0){
    constexpr int facets=8;
    size_t i=m.vertices.size();
    std::vector<V> points{path[0]};
    for(size_t j=1;j<path.size();++j){
        int n=max(1,int(std::ceil(norm(path[j]-path[j-1])/.029)));
        for(int k=1;k<=n;k++)points.push_back(mix(path[j-1],path[j],double(k)/n));
    }
    m.line(points,r,p,facets);
    double length=0.;
    for(size_t q=0;q<points.size();++q){
        if(q)length+=norm(points[q]-points[q-1]);
        for(int k=0;k<facets;k++)m.vertices[i++].v=float(length);
    }
    for(int s=0;s<clamps;++s){
        auto j=(s+1)*(points.size()-1)/(clamps+1);
        if(!j||j+1>=points.size())continue;
        V a=unit(points[j+1]-points[j-1]);
        band(m,points[j],a,r,p.kind==Conduit?polymer:zinc);
    }
}
void tagPlate(Mesh& m,V p,M R,double w,double h,Paint paper){
    m.box(p,{w,h,.0008},paper,R);
    for(int j=0;j<20;++j){
        double width=.011+.017*sq(sin(j*.789));
        m.box(p+R*V{w*(.443-j*.0242),h*.027,.00042},
               {width*w*.55,h*(.42+.27*abs(sin(j*.421))),.0002},polymer,R);
    }
    for(int j=0;j<3;j++)m.box(p+R*V{-.237*w,h*(.19-j*.157),.00042},
                               {w*(j==2?.25:.322),h*.06,.0002},polymer,R);
}
void suspensionTowers(Mesh& m,int s){
    Bind part(m,Apron);
    // Stamped apron. The raised ring and captive nuts surround the damper
    // top. The inner return is flanged to the upper rail, under the lamp.
    auto side=[&](double x,double y,double z){return V{x,y*s,z};};
    V a=side(2.815,.549,.764);
    M R=ry(.129);
    V n=R.c;
    auto crown=[&](double x,double y){return a+R*V{x,y*s,0};};
    m.patch(25,13,stamping,[&](double t,double u){
        double x=.702*t-.368,ax=u*.355-.157;
        double end=smooth(.19,.359,x);
        double lateral=.549+ax+.033*end;
        double z=.759-.132*x-.091*end-.083*smooth(.107,.197,ax)-.006*smooth(-.132,-.157,ax);
        z+=.018*smooth(.155,.112,sqrt(sq(x)+sq(ax)));
        return side(a.x+x,lateral,z);
    });
    m.patch(24,7,stamping,[&](double t,double u){
        double x=.702*t-.368;
        double end=smooth(.19,.359,x);
        double z=.753-.132*x-.091*end;
        return side(a.x+x,.392+.033*end-.028*sin(2.4*u),z-.211*u);
    });
    m.profile(a,n,{{-.029,.12},{-.002,.152},{.006,.143},{.015,.113},
        {.022,.094},{.024,.08},{.023,.047},{.019,.043},{.009,.042}},stamping,28);
    m.ring(a+n*.021,n,.046,.0026,stamping,24,5);
    m.cylinder(a+n*.011,a+n*.019,.041,channel,24);
    for(int j=0;j<9;j++){
        M rot=R*rz(j*2*pi/9);
        m.box(a+n*.020+rot.a*.024,{.031,.003,.006},eCoat,rot);
    }
    fastener(m,a+n*.018,n,.0125,eCoat,true);
    for(int j=0;j<3;j++){
        V dir=R*heading((.12+j*2*pi/3)*s);
        V mount=a+dir*.081+n*.022;
        m.cylinder(mount-n*.004,mount+n*.002,.019,stamping,14,.014);
        fastener(m,mount+n*.002,n,.0082,alloy,j==1);
    }
    for(int j=0;j<8;++j){
        V p=crown(-.32+.079*j,.119)-n*.011;
        m.cylinder(p-n*.009,p+n*.001,.004,stamping,8,.003);
    }
    tagPlate(m,crown(-.168,.021)-Z*.003,R,.070,.032,s==1?hot:tag);
    rail(m,{side(2.479,.657,.803),side(2.841,.685,.744),side(3.018,.661,.722),
            side(3.147,.594,.659),side(3.337,.549,.579)},.043,.034,stamping);
    for(int k:{-1,1}){
        V p=side(2.743+.065*k,.437,.769-.009*k);
        m.bevel(p,{.085,.137,.016},.007,eCoat,R,1);
        fastener(m,p+n*.008,n,.012,alloy,true);
    }
    hose(m,spline({side(2.508,.563,.81),side(2.664,.493,.811),side(2.902,.447,.78),
         side(3.097,.476,.708),side(3.18,.513,.67),side(3.268,.521,.587)},4),.004,eCoat,4);
    // Enclose the return behind each headlamp. A broken lens reveals
    // the slotted flange, clips and harness instead of an empty cavity.
    m.patch(14,9,stamping,[&](double t,double u){
        double x=3.092+.321*t;
        double y=.422+.238*u+.031*sin(4.3*t)*u;
        return side(x,y,.668-.073*t-.164*sq(u)-.042*t*u);
    });
    m.patch(13,5,eCoat,[&](double t,double u){
        return side(3.13+t*.298,.441+.064*t,.637-.067*t-.174*u);
    });
    for(int j=0;j<3;j++){
        V p=side(3.157+.084*j,.435+.012*j,.647-.019*j);
        m.box(p,{.054,.031,.011},stamping,ry(.232));
        fastener(m,p+Z*.006,ry(.232).c,.008,zinc);
    }
    hose(m,spline({side(3.022,.484,.69),side(3.164,.454,.673),side(3.231,.491,.648),
           side(3.325,.502,.622),side(3.358,.542,.589),side(3.337,.608,.59)},3),.011,harness,3);
    m.box(side(3.346,.614,.59),{.049,.057,.032},eCoat);
    m.box(side(3.346,.586,.592),{.041,.014,.026},s>0?Paint{0x8c4a4b}:polymer);
    m.box(side(3.346,.61,.609),{.014,.028,.007},polymer);
    for(int j=0;j<3;j++){
        V p=side(3.383,.538+.024*j,.569-.017*j);
        m.cylinder(p-X*.017,p+X*.02,.009,eCoat,10);
    }
}
void topBrace(Mesh& m){
    Bind part(m,Frame);
    rail(m,{{2.733,-.431,.767},{2.733,0,.751},{2.733,.431,.767}},.121,.036,eCoat,X);
    for(int s:{1,-1}){
        auto p=[&](double y,double z=0.){return V{2.733,s*y,.751+y*.037+z};};
        for(int j:{-1,1})
            rail(m,{p(.0,.017)+X*(j*.054),p(.407,.017)+X*(j*.054)},.009,.007,eCoat,X);
        for(int j=0;j<4;j++){
            V a=p(j*.076+.039,.0186);
            m.ring(a,Z,.0098,.0018,eCoat,12,4);
            m.cylinder(a,a+Z*.0006,.0094,channel,12);
        }
        fastener(m,p(.328,.018),Z,.012,zinc,true);
        m.box(p(.392,.018),{.013,.028,.002},channel);
        m.cylinder(p(.37,.017),p(.37,.021),.011,eCoat,14);
    }
    tagPlate(m,{2.749,.232,.779},rx(.037)*rz(pi/2),.079,.044,tag);
}

void manifold(Mesh& m){
    Bind part(m,Frame);
    // Air inlet at the base of the cowl, above the heat pump bridge.
    V duct{2.643,-.227,.814};
    m.bevel(duct-Z*.052,{.163,.223,.097},.036,eCoat,ry(.12),2);
    m.bevel(duct,{.156,.238,.024},.011,eCoat,ry(.12),1);
    m.bevel(duct+Z*.009,{.116,.202,.012},.006,channel,ry(.12),1);
    for(int j=-4;j<=4;j++)
        m.box(duct+V{0,.021*j,.016},{.107,.003,.006},polymer,ry(.12));
    // Dual-colour header tank, painted volume, moulded feet and yellow
    // service marks. The brighter lower half shows the liquid level.
    V tank{2.594,.041,.752};
    m.bevel(tank-Z*.022,{.124,.202,.072},.022,{0x4b90aa,Trim},{},2);
    m.bevel(tank+Z*.024,{.125,.202,.067},.023,{0xc7d1d1,Trim},{},2);
    m.bevel(tank+Z*.002,{.132,.211,.009},.004,{0xb7c5c6,Trim},{},1);
    for(int j=-1;j<3;j++)m.box(tank+V{.0627,.021*j-.032,.02},{.003,.002,.044},{0xc7d1d1,Matte});
    V lid=tank+V{-.01,-.049,.061};
    m.cylinder(lid-Z*.012,lid,.029,polymer,12);
    m.cylinder(lid,lid+Z*.024,.038,eCoat,8,.036);
    m.line({lid+V{.014,-.017,.025},lid+V{.014,.016,.025},lid+V{-.017,0,.025}},.0017,capYellow,6,true);
    m.box(lid+V{0,0,.025},{.011,.003,.002},capYellow);
    m.box(lid+V{.009,0,.025},{.0024,.003,.002},capYellow);
    m.bevel({2.596,.149,.808},{.075,.046,.069},.009,{0xb22d29,Trim},ry(-.15),1);
    m.box({2.643,.152,.807},{.021,.053,.026},eCoat);
    for(int j:{0,1}){
        double q=.016*j;
        hose(m,spline({{2.442,.05+q,.71},{2.524,-.093-q,.775},{2.547,-.13-q,.839},
              {2.616,-.091-q,.837},{2.636,-.086-q,.718},{2.769,-.088-q,.626}},4),.0076,pipe,3);
    }
    V core{2.822,-.139,.639};
    m.bevel(core,{.158,.236,.153},.018,zinc,{},2);
    m.bevel(core+X*.08,{.021,.208,.127},.009,alloy,{},1);
    m.bevel(core+X*.089,{.008,.19,.108},.003,zinc,{},1);
    for(int j:{-1,1})for(int k:{-1,1})
        fastener(m,core+V{.092,j*.087,k*.05},X,.0069,alloy);
    for(int j=-6;j<=6;j++)
        m.box(core+V{.018,j*.014,.077},{.113,.004,.006},alloy);
    tagPlate(m,core+V{.033,.036,.081},rz(pi/2),.068,.038,tag);
    V compressor{2.852,.149,.643};
    m.cylinder(compressor-Y*.134,compressor+Y*.114,.077,alloy,24,.072);
    for(int j=-5;j<5;j++)m.ring(compressor+Y*(.022*j),Y,.075,.0029,zinc,16,5);
    m.cylinder(compressor+Y*.106,compressor+Y*.176,.068,eCoat,18,.065);
    m.bevel(compressor+V{.025,.041,.067},{.092,.147,.044},.012,eCoat,{},2);
    for(int j:{-1,1}){
        V p=compressor+V{.087,.041+j*.044,.045};
        m.cylinder(p-X*.03,p+X*.013,.023,hot,14);
        band(m,p+X*.011,X,.022,polymer);
        hose(m,spline({p+X*.008,p+V{.037,.044,-.001},p+V{.013,.105,.006},
              p+V{-.127,.129,.018},{2.633,.271+j*.023,.781},{2.457,.308+j*.027,.731}},4),.0118,hot,3);
    }
    // A cross-car cable rail, clips, and paired leads behind the brace.
    hose(m,spline({{2.517,-.476,.755},{2.652,-.339,.753},{2.651,-.285,.801},
         {2.669,.199,.811},{2.612,.227,.793},{2.541,.21,.648}},5),.01,hot,4);
    for(int s:{1,-1}){
        V p{2.69,.303*s,.747};
        m.bevel(p,{.189,.127,.067},.013,polymer,{},1);
        V start{2.603,.41*s,.744};
        hose(m,spline({start,start+V{.18,-.034*s,-.061},{2.934,.323*s,.595},
             {2.925,.138*s,.536},{2.817,.18*s,.523}},5),.018,harness,4);
    }
    hose(m,spline({{2.806,-.083,.663},{2.821,-.037,.72},{2.941,.025,.75},
            {2.96,.122,.742},{2.949,.167,.646},{2.926,.131,.626}},4),.022,textile,3);
    for(int s:{1,-1}){
        auto r=[&](double x,double y,double z){return V{x,y*s,z};};
        V p=r(2.856,.245,.643);
        hose(m,spline({p,r(2.92,.299,.671),r(2.992,.345,.57),r(3.069,.387,.494),
             r(3.166,.401,.406),r(3.234,.366,.41)},4),.016,harness,3);
        V end=r(2.928,.307,.661);
        m.cylinder(p-X*.025,p+X*.03,.027,eCoat,14);
        band(m,end,unit(end-p),.019,witness);
    }
    V reservoir{2.571,.311,.777};
    m.bevel(reservoir,{.099,.123,.064},.012,{0xc6b784,Trim},{},2);
    m.bevel(reservoir+Z*.023,{.101,.128,.037},.011,{0xede7d2,Trim},{},1);
    m.cylinder(reservoir+Z*.039,reservoir+Z*.062,.031,eCoat,12);
    m.ring(reservoir+Z*.061,Z,.023,.0018,capYellow,14,4);
    m.bevel({2.595,.416,.734},{.153,.068,.107},.009,black,{},1);
}
void lockRail(Mesh& m){
    Bind part(m,Carrier);
    // Lipped top channel carries the lock. A transverse wiring loom is
    // retained by clips alongside the channel and routed to each light.
    auto at=[](double t,double h=0.){
        return V{3.526-.149*t*t,.574*t,.568+.029*t*t+h};
    };
    m.patch(55,3,eCoat,[&](double t,double u){return at(t*2-1,.015)+X*(u*.048-.024);});
    for(int s:{1,-1}){
        V lip=X*(s*.024);
        m.patch(58,4,eCoat,[&](double t,double u){return at(t*2-1,.015-.057*u)+lip;});
        m.patch(58,1,eCoat,[&](double t,double u){return at(t*2-1,-.042)+lip*(1.+.42*u);});
        std::vector<V> path;
        for(int i=0;i<42;i++)path.push_back(at(2.*i/41-1,.014)+lip*.79);
        m.line(path,.003,polymer,6);
        for(int k=0;k<8;++k){
            double t=s*(.166+.103*k);
            V q=at(t,.016);
            if(k==0||k==6)fastener(m,q,Z,.008,alloy);
            else{
                m.cylinder(q,q+Z*.001,.007,channel,10);
                m.ring(q+Z*.001,Z,.0077,.001,eCoat,10,4);
            }
        }
        rail(m,{at(.93*s),at(.98*s)+V{-.055,.015*s,.006},V{3.265,.547*s,.619}},.046,.043,eCoat);
        rail(m,{at(.845*s),V{3.409,.493*s,.478}},.031,.034,eCoat);
    }
    std::vector<V> loom;
    for(int i=0;i<=49;i++){
        double t=2.*i/49-1.;
        loom.push_back(at(t,.004*sin(18*t)-.002)-X*.046);
    }
    hose(m,loom,.0085,harness,6);
    hose(m,spline({{3.551,-.06,.573},{3.491,-.11,.548},{3.471,-.161,.562},
                   {3.453,-.206,.581}},4),.0053,eCoat,1);
    hose(m,spline({{3.574,.174,.618},{3.529,.177,.616},{3.468,.183,.609},
        {3.423,.208,.548},{3.391,.272,.457},{3.365,.394,.403}},4),.017,{0xc2c9c4,Matte},2);
    m.bevel({3.362,.416,.375},{.096,.149,.107},.028,{0x7d8f93,Trim},rz(.16),2);
}

void cassette(Mesh& m){
    Bind part(m,Condenser);
    V c=coolingOrigin;
    M R=coolingAxes();
    V n=R.a,up=R.c;
    auto p=[=](double x,double y,double z){return c+R*V{x,y,z};};
    // Twin face sheets around the fluid passages. The rolled edges,
    // tanks, isolators and grille frame share the cassette supports.
    for(int s:{1,-1}){
        m.patch(29,17,{0xa2a9ae,Fins},[&](double t,double u){
            return p(s*.019,s*.622*(t-.5),.331*(u-.5));
        });
        double z=s*.169;
        rail(m,{p(0,-.331,z),p(0,.331,z)},.043,.009,zinc,n);
        rail(m,{p(.021,-.327,z),p(.021,.327,z)},.004,.012,alloy,n);
        double y=s*.321;
        rail(m,{p(-.002,y,-.172),p(-.002,y,.173)},.031,.044,polymer,Y);
        rail(m,{p(.019,y-.012*s,-.165),p(.019,y-.012*s,.16)},.009,.008,alloy,Y);
        for(int i=0;i<16;++i)m.box(p(.019,y-.005*s,-.155+.02*i),{.005,.014,.008},zinc,R);
        for(int j:{-1,1}){
            double h=.113*j;
            m.box(p(-.01,s*.34,h),{.041,.029,.022},eCoat,R);
            m.box(p(-.021,s*.343,h),{.011,.036,.009},zinc,R);
            fastener(m,p(.01,s*.344,h),n,.0073,eCoat);
        }
        V port=p(.004,y,.046*s);
        V end=port+Y*(.052*s);
        m.cylinder(port,end,.019,polymer,14);
        band(m,end,Y,.018,alloy);
        V tank{3.234,.366*s,.41};
        hose(m,spline({end,end+Y*(.034*s),end+V{-.068,.047*s,.038},tank},4),.016,textile,1);
        V pad{3.215,s*.428,.396};
        rail(m,{p(-.008,y,.094),pad-Y*(.016*s)},.035,.027,eCoat,X);
        m.cylinder(pad-Z*.018,pad+Z*.012,.025,rubber,16);
        m.cylinder(pad+Z*.011,pad+Z*.015,.019,zinc,14);
        fastener(m,pad+Z*.015,Z,.0091,alloy,true);
    }
    // A mesh guard over the lower rows, ribs and the moulded centre key.
    m.patch(28,9,{0x45535d,ScreenMesh},[&](double t,double u){
        return p(.024,.605*(t-.5),.171*(u-1.0));
    });
    for(int j=-3;j<=3;j++){
        double y=.086*j;
        rail(m,{p(.026,y,-.167),p(.026,y,.002)},.004,.006,polymer);
        if(!j)for(int s:{1,-1})rail(m,{p(.027,0,-.018),p(.027,.047*s,-.096)},.006,.007,polymer);
    }
    rail(m,{p(.028,-.311,.003),p(.028,.311,.003)},.006,.007,eCoat,n);
    // Single swept impeller. A rear guard with radial spokes mounts the
    // motor to the shroud. There is daylight between blades and spokes.
    V hub=c-n*.044;
    m.profile(hub,n,{{-.018,.158},{-.018,.165},{-.014,.166},{.014,.166},{.024,.169},
        {.024,.159},{.007,.158},{-.018,.158}},polymer,48);
    m.profile(hub,n,{{-.015,.148},{-.015,.153},{.011,.153},{.012,.148}},eCoat,48);
    m.cylinder(hub-n*.032,hub+n*.017,.055,eCoat,24,.04);
    m.cylinder(hub-n*.052,hub-n*.031,.042,zinc,20);
    m.cylinder(hub-n*.054,hub-n*.051,.023,channel,18);
    for(int j=0;j<9;++j){
        auto blade=[&](double t,double v){
            double angle=2*pi*j/9+.39*t*t-.068*t+(v-.5)*(.62-.245*t);
            V radial=Y*cos(angle)+up*sin(angle);
            return hub+radial*(.042+.108*t)+n*(.019*(v-.5)+.0036*sin(pi*v)+.002*t);
        };
        m.patch(7,4,eCoat,blade);
        m.line({blade(0,0),blade(.2,0),blade(.4,0),blade(.6,0),blade(.8,0),blade(1.,0)},.0013,polymer,5);
    }
    for(int j=0;j<6;++j){
        V d=Y*cos(j*pi/3)+up*sin(j*pi/3);
        V k=cross(d,n);
        rail(m,{hub+d*.049-n*.026,hub+d*.087-n*.017+k*.009,hub+d*.162-n*.018},.009,.007,polymer,n);
        if(j%2==0)fastener(m,hub+d*.035-n*.052,-n,.0053);
    }
    for(int s:{1,-1}){
        // Cheeks fill the space between the round fan and rectangular core.
        m.patch(9,24,polymer,[&](double t,double u){
            double a=pi*(u-.5);
            return p(-.061+.039*t,s*mix(.162*cos(a),.33,t),.162*sin(a));
        });
        for(int i:{-1,1}){
            for(int j=0;j<3;++j){
                double a=(.242+j*.216)*i;
                rail(m,{p(-.062,.162*s*cos(a),.162*sin(a)),p(-.024,.31*s,.133*i)},.004,.012,eCoat,up);
            }
        }
    }
    hose(m,spline({hub-n*.037-Y*.037,hub-n*.024-Y*.134,p(-.061,-.22,.023),
                    p(-.047,-.306,.081),p(-.03,-.366,.091)},3),.007,harness,2);
    // Inlet flares forward below the upper impact beam. Each blade ends
    // on a spindle. The bottom rail and the top rail have separate clips.
    for(int j:{-1,1}){
        auto a=[&](double t,double u){
            V mount{3.39+.019*j-.032*sq(t),.332*t,.338+j*.061};
            V seam=p(.031,.307*t,.14*j);
            return mix(seam,mount,u);
        };
        m.patch(32,8,polymer,[&](double t,double u){return a(2.*t-1,u);});
        for(int s:{-1,1}){
            V last=a(0,1);
            for(int i=1;i<=13;++i){
                V next=a(s*i/13.,1.);
                rail(m,{last,next},.014,.013,j>0?zinc:polymer,X);
                last=next;
            }
            for(int k=0;k<3;++k){
                V q=a(s*(.154+.346*k),1.);
                m.box(q+Z*(.01*j),{.012,.036,.028},eCoat);
                fastener(m,q+X*.007+Z*(.014*j),X,.0058,k==1?alloy:polymer);
            }
        }
    }
    for(int s:{1,-1}){
        m.patch(8,10,eCoat,[&](double t,double u){
            return mix(p(.031,.307*s,.14*(u*2-1)),V{3.358+.019*(u*2-1),.332*s,.338+.061*(u*2-1)},t);
        });
    }
    for(int i=-2;i<=2;++i){
        double y=i*.164;
        V a{3.389-.031*sq(y/.33),y,.338};
        rail(m,{a-V{.019,0,.063},a+V{.019,0,.063}},.006,.014,eCoat);
        for(int j=-1;j<=1;++j){
            V q=a+V{.011*j,0,j*.036};
            m.cylinder(q-Y*.006,q+Y*.006,.0068,zinc,8);
        }
    }
    for(int j=-1;j<=1;++j){
        m.patch(34,5,polymer,[&](double t,double u){
            double y=.658*(t-.5);
            return V{3.39-.031*sq(y/.33)+.011*j+.041*(u-.5),y,.338+j*.036+.009*(u-.5)-.005*sin(pi*u)};
        });
    }
    V drive{3.311,-.354,.353};
    m.bevel(drive,{.058,.039,.096},.01,polymer,ry(.24),2);
    tagPlate(m,drive+X*.031,ortho(Z,-Y),.049,.022,tag);
    hose(m,spline({drive,drive+Z*.064,{3.351,-.325,.432},{3.384,-.221,.426},
                {3.41,.039,.422},{3.372,.307,.426},{3.326,.391,.418}},4),.0062,harness,5);
}

} // namespace
void equipment(Mesh& m){
    for(int s:{1,-1}){
        upperHinges(m,s);hoodStops(m,s);suspensionTowers(m,s);
    }
    striker(m);latch(m);washer(m);lockRail(m);topBrace(m);manifold(m);cassette(m);
    Bind part(m,Spring);struts(m,0.);
}
void struts(Mesh& m,double angle){
    for(int s:{1,-1}){
        V a=bonnetPose(angle)*upper(s);
        V b=lower(s);
        V d=unit(b-a);
        double length=norm(b-a);
        if(length<.1)continue;
        double sleeve=min(.375,length-.043);
        // Short rings let the barrel bow if the two eyes are forced
        // inside the available closed stroke during a collision.
        std::vector<V> barrel;
        for(int i=0;i<=18;i++)barrel.push_back(a+d*mix(.012,sleeve,i/18.));
        m.line(barrel,.0085,eCoat,12);
        m.cylinder(a+d*(sleeve-.005),b-d*.016,.0042,chrome,12);
        for(double q:{.016,.046,.048,sleeve-.018,sleeve-.006,sleeve-.003})
            m.cylinder(a+d*q,a+d*(q+.00155),.00885,polymer,12);
        m.cylinder(a+d*.042,a+d*.078,.0087,{0x969da0,Matte},12);
        for(double q:{.044,.046,.049,.052,.059,.06,.062,.063,.071})
            m.cylinder(a+d*q,a+d*(q+.0008),.00885,polymer,12);
        for(int i=0;i<2;++i){
            V c=i?b:a,t=i?-d:d;
            m.ellipsoid(c,{.009,.008,.008},eCoat,{},10,6);
            m.cylinder(c,c+t*.022,.007,eCoat,10,.006);
            m.cylinder(c+t*.021,c+t*.023,.007,zinc,10);
        }
    }
}
} // namespace pg::art::bay
