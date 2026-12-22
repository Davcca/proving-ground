#include "mesh.hpp"

namespace pg::art {
namespace {
// The backing is continuous from bead to bead. Every block and stud
// carries its own height above the floor in units of fresh tread. This
// makes all pieces meet the casing as the individual contact bands wear.
constexpr double full=.0071;
double crown(double y){
    return spec::radius-.13*y*y-.0035*smooth(.074,.103,abs(y));
}
V normal(double a){return {cos(a),0,sin(a)};}
V at(double a,double y,double h){return normal(a)*(crown(y)+full*(h-1.))+Y*y;}
void backing(Mesh& m){
    std::vector<V> profile={{-.101,.229},{-.112,.244},{-.1174,.269},{-.1175,.288},{-.112,.311},{-.105,.321}};
    for(int k=-10;k<=10;k++){
        double y=k*.01;
        profile.push_back({y,crown(y)-full});
    }
    profile.insert(profile.end(),{{.108,.317},{.112,.31},{.116,.294},{.1175,.278},
                                  {.116,.261},{.111,.242},{.106,.227},{.088,.219},{-.10,.221}});
    m.profile({},Y,profile,rubber,168);
    for(auto& v:m.vertices){v.u=-1;v.v=0;}
}
// Each lug has a crowned top, bevel and four drafted faces. The two
// halves of the chevron point the same way on left- and right-hand hubs.
struct Lug {
    double y0,y1,a0,a1,pitch;
    V point(double u,double v,double h)const{return at(mix(a0,a1,u)+pitch*v,mix(y0,y1,u),h);}
    void make(Mesh& m,Paint dye)const{
        auto vertex=[&](double u,double v,double h,V n){
            return m.vertex(point(u,v,h),n,dye,-1.,h);
        };
        double eu=.001/(y1-y0),ev=.001/(pitch*spec::radius);
        constexpr double uv[8][2]={{0,0},{.5,0},{1,0},{1,.5},{1,1},{.5,1},{0,1},{0,.5}};
        auto centre=vertex(.5,.5,1,normal(.5*(a0+a1+pitch)));
        auto first=uint32_t(m.vertices.size());
        for(auto p:uv){
            double u=p[0],v=p[1],s=mix(eu,1.-eu,u),t=mix(ev,1.-ev,v);
            V n=normal(mix(a0,a1,s)+pitch*t);
            n=unit(n+Y*(.26*mix(y0,y1,s)));
            V side=unit(point(u,v,1.)-point(.5,.5,1.));
            vertex(s,t,1,n);
            vertex(u,v,.87,unit(n*.62+side));
            vertex(mix(-eu*.55,1.+eu*.55,u),mix(-ev*.55,1.+ev*.55,v),0,side);
        }
        for(int i=0;i<8;i++){
            uint32_t a=first+i*3,b=first+(i+1)%8*3;
            m.tri(centre,a,b);
            m.quad(a,a+1,b+1,b);
            m.quad(a+1,a+2,b+2,b+1);
        }
    }
    void stud(Mesh& m)const{
        V tip=point(.5,.5,1.),n=normal(.5*(a0+a1+pitch));
        auto start=m.vertices.size();
        m.cylinder(tip-n*.0018,tip+n*.00042,.0049,{0x8e969c,Rubber},9,.00365);
        m.cylinder(tip+n*.00032,tip+n*.00103,.00235,{0xe2ebef,Rubber},8,.00184);
        for(size_t j=start;j<m.vertices.size();++j){
            auto& v=m.vertices[j];
            V p=v.p;
            v.u=-2;v.v=float(1.+(norm(reject(p,Y))-crown(p.y))/full);
        }
    }
};
void winter(Mesh& m,bool spikes){
    constexpr int n=64;
    constexpr double edge[]{.0015,.028,.061,.099};
    constexpr double pinEdge[]{.0015,.022,.066,.099};
    auto boundaries=spikes?pinEdge:edge;
    for(int i=0;i<n;++i)for(int side:{-1,1})for(int j=0;j<3;j++){
        double gap=spikes?.00215:.0012;
        double inner=boundaries[j]+gap,outer=boundaries[j+1]-gap;
        double l=side>0?inner:-outer,r=side>0?outer:-inner;
        auto phase=[&](double y){
            // Stagger the pin beds by half a row. A reversed shoulder
            // opens the outer channels without changing the 64-row pitch.
            if(spikes)return (i+.25*side)*(2.*pi/n)+(j==0?abs(y)*2.65:
                j==1?.053+(abs(y)-.022)*.57:.078-(abs(y)-.066)*1.48);
            return (i+side*.038)*(2.*pi/n)+abs(y)*(j==2?.93:2.1)+(j==2?.071:0.);
        };
        Lug lug{l,r,phase(l),phase(r),2.*pi/n-(spikes?.019:.012)};
        lug.make(m,rubber);
        if(spikes&&j==1+((i+(side>0))%2))lug.stud(m);
    }
}
// Tapered ribs wrap down the shoulders. Keep the roots buried in the
// casing and let the tread end recede with the outer strip as it wears.
void shoulder(Mesh& m,int rows,double height,double width,double sweep){
    for(int i=0;i<rows;i++)for(int hand:{-1,1}){
        double phase=(i+.13*hand)*2.*pi/rows;
        double length=height*((i&1)?.74:1.);
        auto point=[&](double u,double v,double lift){
            double r=.327-length*u;
            double side=.105+(.327-r)*.35+.003*sin(u*pi);
            return normal(phase+sweep*u+width*(v-.5)*(1.-.44*u))*r+
                   Y*(hand*(side+lift));
        };
        auto first=m.vertices.size();
        constexpr Paint ridge{0x27292a,Rubber};
        m.patch(4,3,ridge,[&](double u,double v){return point(u,v,.0019);});
        for(int edge:{0,1}){
            m.patch(4,1,rubber,[&](double u,double v){return point(u,edge,.0019-.007*v);});
            m.patch(3,1,rubber,[&](double u,double v){return point(edge,u,.0019-.007*v);});
        }
        for(size_t j=first;j<m.vertices.size();j++){
            auto& v=m.vertices[j];
            v.u=-1;v.v=float(smooth(.306,.330,norm(reject(V(v.p),Y))));
        }
    }
}
void trail(Mesh& m){
    constexpr int n=37;
    for(int i=0;i<n;++i)for(int side:{-1,1}){
        double start=(i+.13*side)*(2.*pi/n);
        double joint=.047+.006*((i%2)?1:-1)*side;
        for(int j:{0,1}){
            double inner=j?joint+.004:.002,outer=j?.099:joint-.004;
            double l=side>0?inner:-outer,r=side>0?outer:-inner;
            auto phase=[&](double y){return start+(j?.104-abs(y)*.78:abs(y)*1.06);};
            Lug{l,r,phase(l),phase(r),2.*pi/n-(j?.036:.024)}.make(m,{0x1d1e20,Rubber});
        }
    }
}
void track(Mesh& m){
    // Two broad, continuous shoulders and a pair of central ribs.
    // Only the shallow outer cuts interrupt the running surface.
    for(int side:{-1,1}){
        double l=side>0?.002:-.054,r=side>0?.054:-.002;
        auto first=m.vertices.size();
        m.profile({},Y,{{l-.001,crown(l)-full},{l,crown(l)-.0006},{l+.0008,crown(l+.0008)},
                         {r-.0008,crown(r-.0008)},{r,crown(r)-.0006},{r+.001,crown(r)-full}},rubber,168);
        for(size_t j=first;j<m.vertices.size();++j){
            auto& v=m.vertices[j];
            V p=v.p;
            v.u=-1;v.v=float(sat(1.+(norm(reject(p,Y))-crown(p.y))/full));
        }
        constexpr int n=54;
        for(int i=0;i<n;++i){
            double a=(i+.137*side)*2.*pi/n;
            Lug{side>0?.060:-.099,side>0?.099:-.060,a,a+.077*side,2.*pi/n-.006}.make(m,rubber);
        }
    }
}
// The barrel, brakes and centre cap stay on the common hub. Each set
// carries its own wheel face in the same rotating batch as its rubber.
// Widths are half angles at root and tip. Sweep lets a pair fork.
void spoke(Mesh& m,Paint finish,double a,double r0,double r1,double w0,double w1,double sweep,double rise){
    auto point=[&](double u,double v,double depth){
        double t=mix(r0,r1,u);
        double theta=a+sweep*smooth(0.,1.4,u)+mix(w0,w1,u)*v;
        double y=.106+.004*u+rise*sin(pi*u)-.002*v*v;
        return normal(theta)*t+Y*(y-depth);
    };
    m.patch(8,4,finish,[&](double u,double v){return point(u,.85-1.7*v,0.);});
    for(int edge:{-1,1}){
        m.patch(8,1,finish,[&](double u,double v){return point(u,edge*(.85+.15*v),.0025*v);});
        m.patch(8,1,{tint(finish.rgb,.57),Rim},[&](double u,double v){return point(u,edge,.0025+.017*v);});
    }
    m.patch(8,2,{0x24262a,Rim},[&](double u,double v){return point(u,2*v-1.,.0195);});
}
void wheelFace(Mesh& m,Compound type){
    constexpr Paint alloy{0xabb4be,Rim},ice{0xcad3dc,Rim},bronze{0x997047,Rim},carbon{0x474b53,Rim};
    constexpr Paint dark{0x22252a,RimBlack};
    auto ring=[&](double r,double tube,Paint p){m.ring(Y*.110,Y,r,tube,p,112,6);};
    if(type==Compound::Winter){
        for(int i=0;i<5;i++){
            double a=pi*.5+i*2*pi/5;
            spoke(m,alloy,a,.060,.126,.31,.16,0.,.005);
            for(int edge:{-1,1})spoke(m,alloy,a+edge*.058,.105,.225,.113,.083,edge*.32,.006);
        }
        ring(.223,.004,alloy);
    }else if(type==Compound::Studded){
        // Closed centre, short radial vents and a blue locating band.
        m.profile({},Y,{{.094,.157},{.107,.162},{.113,.153},{.115,.143},{.112,.089},
                        {.107,.063},{.099,.061},{.094,.157}},ice,112);
        for(int i=0;i<16;i++)spoke(m,ice,i*pi/8,.149,.223,.118,.074,.042,.0045);
        ring(.221,.007,ice);
        m.ring(Y*.115,Y,.137,.0028,{0x3287df,Rim},112,6);
        m.ring(Y*.112,Y,.086,.002,steel,88,5);
    }else if(type==Compound::Trail){
        for(int i=0;i<8;i++)spoke(m,bronze,i*pi/4,.061,.210,.262,.195,0.,.007);
        m.profile({},Y,{{.093,.204},{.104,.198},{.112,.202},{.113,.221},{.107,.227},{.093,.226}},dark,112);
        ring(.202,.003,bronze);ring(.225,.003,bronze);
        for(int i=0;i<24;i++){
            V p=normal(i*pi/12)*.213;
            m.cylinder(p+Y*.111,p+Y*.115,.0054,steel,6,.0049);
        }
    }else{
        for(int i=0;i<6;i++)for(int edge:{-1,1})
            spoke(m,carbon,i*pi/3+edge*.075,.058,.222,.102,.049,edge*.19+.10,.006);
        ring(.222,.006,dark);ring(.227,.0036,{0xef392b,Rim});
    }
    // Recessed lug seats are shared across the four uncovered designs.
    for(int i=0;i<5;i++){
        V p=normal(pi*.5+i*2*pi/5)*.056;
        m.cylinder(p+Y*.105,p+Y*.110,.013,dark,14,.012);
        m.cylinder(p+Y*.109,p+Y*.113,.0084,steel,6,.0077);
    }
}
} // namespace
void makeTread(Mesh& m,Compound t){
    m.reserve(22000,80000);
    backing(m);
    switch(t){
    case Compound::Winter:winter(m,false);shoulder(m,64,.014,.042,.039);break;
    case Compound::Studded:winter(m,true);shoulder(m,32,.020,.096,-.034);break;
    case Compound::Trail:trail(m);shoulder(m,37,.030,.116,.061);break;
    case Compound::Track:track(m);break;
    default:return;
    }
    wheelFace(m,t);
}
} // namespace pg::art
