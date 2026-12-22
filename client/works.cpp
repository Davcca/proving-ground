#include "pavement.hpp"
namespace pg::art {
using namespace paving;
namespace {
constexpr Paint graphite{0x293943,Trackside},slate{0x445861,Trackside},hub{0xd4e1e4,Trackside},
    bolt{0xa2b4bc,Trackside},cement{0x989d99,Trackside},amberEdge{0xffb13b,Trackside},
    tealEdge{0x19c9ba,Trackside},warning{0xff772c,Trackside};

void stencil(Mesh& m,V at,int number,Paint ink,double scale){
    // W and a seven-segment digit, stenciled on the approach.
    auto pen=[&](double x,double y,double u,double v){
        ribbon(m,at+V{x,y}*scale,at+V{u,v}*scale,.14*scale,ink,3.,.016);
    };
    pen(-1.06,1.,-.84,-1.);pen(-.84,-1.,-.535,.083);
    pen(-.535,.083,-.23,-1.);pen(-.23,-1.,-.006,1.);
    constexpr int mask[]={0,6,91,79,102,109};
    int digit=mask[number];
    if(digit&1)pen(.32,.954,1.08,.954);
    if(digit&2)pen(1.02,.92,1.02,.08);
    if(digit&4)pen(1.02,-.08,1.02,-.92);
    if(digit&8)pen(.32,-.954,1.08,-.954);
    if(digit&16)pen(.38,-.92,.38,-.08);
    if(digit&32)pen(.38,.08,.38,.92);
    if(digit&64)pen(.32,0.,1.08,0.);
}
void runway(Mesh& m,int lane){
    double x=tilt::track[lane],y=start(works::location(lane)).p.y;
    double end=works::finish(lane);
    V a{x,y},b{x,end};
    auto& d=tilt::decks[tilt::first[lane]];
    double wide=lane==4?3.29:2.79,edge=d.pin.y-d.half.y;
    for(int side:{-1,1}){
        V out=X*double(side),c=out*wide;
        ribbon(m,a+c-Y*8.,b+c+Y*4.,.123,chalk);
        for(double at=y-7.;at<end+3.;at+=1.){
            bool major=int(at-y)%5==0;
            V p=V{x,at}+c;
            ribbon(m,p,p+out*(major?.68:.246),major?.127:.062,major?amber:chalk);
        }
        // The small triangles point at the rotation axis of each beam.
        for(int i=tilt::first[lane];i<tilt::first[lane+1];i++){
            auto& r=tilt::decks[i];
            if((r.pin.x-x)*side<-.05)continue;
            V p=on(V{x,r.pin.y}+c,.019);
            m.triangle(p-out*.58,p+Y*.42,p-Y*.42,amber);
            ribbon(m,p+out*.24-Y*.63,p+out*.24+Y*.63,.16,amber);
        }
        ribbon(m,a+out*.792-Y*4.,V{x,edge-.05}+out*.792,.067,chalk);
        if(lane==4){
            ribbon(m,{x+side*2.,207.},{x+side*2.,212.8},.13,amber);
            for(int j=0;j<4;j++)arrow(m,a+c*.59+Y*(14.+10.*j),Y,amber,.63);
        }
    }
    stencil(m,a-Y*5.7,lane+1,chalk,1.46);
    stencil(m,a+Y*6.52,lane+1,chalk,.52);
    ribbon(m,a-X*wide-Y*1.63,a+X*wide-Y*1.63,.19,chalk);
    ribbon(m,b-X*wide,b+X*wide,.38,mint);
    for(int i=0;i<18;i++){
        V p=b-X*wide+X*((i+.5)*(2.*wide/18.))+Y*(.37+(i%2)*.34);
        ribbon(m,p-Y*.17,p+Y*.17,(2.*wide/18.),chalk);
    }
    if(lane==0){
        for(int side:{-1,1}){
            V a=d.pin.flat()+X*(3.25*side);
            for(int i=-5;i<=5;i++)
                ribbon(m,a+Y*(i*.20),a+Y*(i*.20)+X*(side*(i?.46:1.04)),.084,i?chalk:mint);
        }
    }
}
void pedestal(Mesh& m,const tilt::Deck& d){
    V h=d.base(),p=d.shaft().p;
    if(h.z>.11)m.bevel(p,h*2.,.021,cement,{},1);
    else m.box(p,h*2.,cement);
    m.box(p+Z*(h.z-.032),{2.*h.x+.008,2.*h.y+.006,.064},slate);
    if(h.z>.13)m.box(p-Z*(h.z-.047),{2.*h.x+.006,2.*h.y+.009,.092},graphite);
    double r=min(.129,d.half.z*.9);
    for(int sign:{-1,1}){
        V s=X*double(sign);
        if(h.z>.15){
            V t=Y*double(sign);
            // Reinforced edges and bearing covers on the fixed plinth.
            m.box(p+t*(h.y-.006),{h.x*1.988,.022,.038},bolt);
            for(double x=-h.x+.13;x<=h.x-.075;x+=.60){
                V n=p+t*(h.y+.004)+X*x;
                m.box(n,{.049,.011,2.*h.z-.13},slate);
                for(double dz:{h.z-.114,.133-h.z})
                    m.cylinder(n+Z*dz,n+Z*dz+t*.011,.016,bolt,6);
            }
            // Diagonal warning stripes remain fixed as the deck rotates.
            auto at=[&](double u,double v,double k=.008){
                return p+s*(h.x+k)+Y*u+Z*v;
            };
            double a=h.y-.037,b=min(.27,h.z-.106);
            m.face(at(-a,-b,.003),at(a,-b,.003),at(a,b,.003),at(-a,b,.003),graphite,s);
            int pairs=max(1,int((b+.035)/.104));
            for(int j=0;j<pairs;j++){
                double v=-b+.01+(2.*b-.02)*j/pairs;
                double slope=min(.133,b*.64),dy=.46*(2.*b-.021-slope)/pairs;
                v-=slope*j/pairs;
                m.face(at(-a+.005,v),at(a-.005,v+slope),at(a-.005,v+slope+dy),at(-a+.005,v+dy),amberEdge,s);
            }
            for(int j:{-1,1})for(int k:{-1,1}){
                V n=at((h.y-.028)*j,(h.z-.098)*k,.002);
                m.cylinder(n,n+s*.009,.014,slate,6);
            }
        }
        auto pivot=d.pin+s*(h.x-.17);
        m.box(pivot-Z*(d.half.z*.6),{.28,2.4*r,d.half.z+.125},graphite);
        m.cylinder(pivot-s*.10,pivot+s*.21,r,bolt,18);
        for(int j:{-1,1})m.cylinder(p+s*(h.x-.13)+Y*(h.y*.72*j)+Z*(h.z-.009),
            p+s*(h.x-.13)+Y*(h.y*.72*j)+Z*(h.z+.022),.031,hub,6);
    }
}
void beam(Mesh& m,const tilt::Deck& d,Paint accent){
    V h=d.half;
    // The local axes for the deck are also the contact coordinates.
    // Keep its running face exactly on the solved plane.
    Paint surface{accent.rgb,PivotDeck};
    auto corner=[&](double x,double y){return m.vertex(V{x*h.x,y*h.y,h.z},Z,surface,h.x,h.y);};
    auto sw=corner(-1,-1),se=corner(1,-1),ne=corner(1,1),nw=corner(-1,1);
    m.quad(sw,se,ne,nw);
    double x=h.x,y=h.y,z=h.z;
    m.box(-Z*.004,{2.*x-.013,2.*y,2.*z-.008},graphite);
    for(int side:{-1,1}){
        double s=side;
        V n=X*s;
        auto at=[&](double t,double b,double e=0.){return V{(x+e)*s,t,b};};
        // Thin upper and lower flanges, stiffener marks and a graduated
        // witness strip on the outside edge of each closed section.
        m.box(at(0,z*.69,-.032),{.064,y*2.,z*.57},accent);
        m.box(at(0,-z*.79,-.025),{.05,y*2.,z*.415},slate);
        int bays=max(3,int(std::round(y*1.7)));
        for(int j=-bays;j<bays;j++){
            double a=y*j/bays,b=y*(j+1)/bays;
            double mid=(a+b)*.5;
            m.face(at(a,-.52*z,-.004),at(a,.4*z,-.004),at(b,.4*z,-.004),at(b,-.52*z,-.004),slate,n);
            m.face(at(a,-.52*z),at(a,.4*z),at(a+.046,.4*z),at(a+.046,-.52*z),graphite,n);
            m.face(at(mid-.028,z*.41,.001),at(mid+.028,z*.41,.001),
                   at(mid+.028,z*.96,.001),at(mid-.028,z*.96,.001),hub,n);
        }
        m.cylinder(n*(x-.006),n*(x+.007),.94*z,deep,24);
        m.cylinder(n*(x+.007),n*(x+.012),.74*z,hub,20);
        m.cylinder(n*(x+.012),n*(x+.016),.48*z,graphite,8);
        m.cylinder(n*(x+.016),n*(x+.018),.34*z,accent,12);
        if(z>.073){
            for(int j=0;j<6;j++){
                auto r=(Y*cos(j*pi/3.)+Z*sin(j*pi/3.))*(.613*z);
                m.cylinder(n*(x+.012)+r,n*(x+.017)+r,z*.081,graphite,6);
            }
        }
        // Hazard bands on the visible end face.
        int count=int(std::ceil(x*4.6));
        for(int i=-count;i<count;i++){
            double a=i*x/count,b=(i+1)*x/count,t=(y+.001)*s;
            m.face({a,t,-z},{b,t,-z},{min(x,b+.07),t,z},{min(x,a+.07),t,z},(i&1)?graphite:amberEdge,Y*s);
        }
    }
}
}
void worksTrack(World& w){
    auto& m=w.mesh;
    for(int lane=0;lane<tilt::lanes;lane++){
        auto a=start(works::location(lane)).p;
        double span=works::finish(lane)-a.y;
        runway(m,lane);
        w.end(a+Y*(span*.5),span*.5+11.,worksLines);
        for(int i=tilt::first[lane];i<tilt::first[lane+1];i++){
            const auto& d=tilt::decks[i];
            pedestal(m,d);
            w.end(d.pin,norm(d.half)+.5,worksBase);
            bool second=d.direction<0.||d.pin.x>tilt::track[lane];
            beam(m,d,second?tealEdge:lane==0||lane==4?amberEdge:warning);
            w.end(d.pin,norm(d.half)+.5,worksDeck+i);
        }
    }
}
} // namespace pg::art
