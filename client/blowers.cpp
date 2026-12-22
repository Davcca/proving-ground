#include "blowers.hpp"

namespace pg::art::blowers {
namespace {
constexpr Paint frame{0x314553,Trim},edge{0x69808a,Trim},slate{0x14202c,Trim},
    dark{0x0b121a,Trim},white{0xe0e7e6,Trim},safety{0xe8651f,Trim},
    yellow{0xffbc41,Trim},wire{0x445861,Trim};
void duct(Mesh& m,V c){
    // A flared bell with a recessed impeller and a separate safety guard.
    // The full square right up to the duct is closed by sheet steel.
    V front=c+Y*.531;
    for(int k=0;k<64;++k){
        auto rim=[&](int i,bool outer){
            double t=i*pi/32.;
            V d{cos(t),0.,sin(t)};
            return front+d*(outer?1.56/max(abs(d.x),abs(d.z)):1.465);
        };
        m.face(rim(k,false),rim(k+1,false),rim(k+1,true),rim(k,true),frame,Y);
    }
    m.profile(c,Y,{{.529,1.47},{.555,1.447},{.575,1.414},{.566,1.387},
                   {.52,1.36},{.43,1.338},{.31,1.33}},edge,64);
    m.profile(c,Y,{{.31,1.33},{.15,1.33},{-.28,1.33}},slate,64);
    m.cylinder(c-Y*.335,c-Y*.277,1.39,dark,48);
    for(double a=0.;a<2.*pi-1.e-6;a+=pi/4.){
        V d{cos(a),0.,sin(a)};
        m.cylinder(c-Y*.218+d*.26,c-Y*.218+d*1.35,.034,frame,5);
        m.cylinder(c+Y*.605+d*.30,c+Y*.585+d*1.39,.018,wire,6);
    }
    for(double r:{.356,.607,.846,1.072,1.266})
        m.ring(c+Y*.59,Y,r,.010,wire,40,4);
    m.cylinder(c+Y*.558,c+Y*.614,.332,frame,28,.32);
    m.cylinder(c+Y*.614,c+Y*.625,.257,dark,28,.23);
    m.ring(c+Y*.619,Y,.275,.013,safety,28,5);
    // Flow mark on the stationary guard.
    for(int i=-1;i<=1;i++){
        V line=c+Y*.634+Z*(i*.069);
        m.box(line-X*(i*.026),{.226-abs(i)*.041,.009,.023},white);
    }
    for(int s:{-1,1})for(int z:{-1,1}){
        V bolt=c+X*(s*1.32)+Z*(z*1.32);
        m.cylinder(bolt+Y*.53,bolt+Y*.556,.046,edge,6);
    }
}
}
void housing(Mesh& m){
    // The outside faces occupy exactly the obstacle's 12.8 x 1.42 x 3.2 m.
    m.box({0.,0.,-1.534},{12.8,1.42,.132},slate);
    m.box({0.,0.,1.552},{12.8,1.42,.096},frame);
    m.box({0.,-.484,0.},{12.75,.263,3.06},dark);
    for(int j=0;j<=4;++j){
        double x=(j-2)*(12.60/4.);
        m.box({x,0.,0.},{.16,1.332,3.034},slate);
        for(int s:{-1,1}){
            m.box({x,s*.669,0.},{.129,.032,3.014},j==0||j==4?safety:edge);
            for(double z:{-1.29,-1.07,1.07,1.29})
                m.box({x,s*.692,z},{.13,.018,.104},j==0||j==4?white:yellow);
        }
    }
    for(int j=0;j<4;++j){
        V c=X*((j-1.5)*3.2);
        duct(m,c);
        for(int i=-8;i<=8;++i)
            m.box(c+V{0.,-.649,.163*i},{2.99,.097,.083},frame,rx(-.30));
        for(int s:{-1,1}){
            V foot=c+V{0.,s*.652,-1.404};
            m.box(foot,{2.99,.066,.136},frame);
            m.box(foot+Y*(.036*s),{2.446,.008,.072},yellow);
            for(int k=-5;k<=5;++k)
                m.box(foot+V{k*.211,.046*s,0.},{.077,.009,.103},slate,ry(.51));
        }
    }
    for(int s:{-1,1}){
        // Large contrasting chevrons point downwind on both ends.
        for(int j=0;j<=2;++j){
            double z=(j-1)*.86;
            m.box({s*6.384,0.,z},{.012,1.116,.652},frame);
            for(int k=-1;k<=1;++k)for(int half:{-1,1})
                m.box({s*6.396,k*.275,z+half*.125},{.008,.135,.317},j==1?white:safety,rx(.63*half));
        }
    }
}
void impeller(Mesh& m){
    for(int b=0;b<gust::blades;++b){
        auto surface=[b](double t,double u){
            // Blade chords twist from a deep root to a shallow swept tip.
            double r=.227+1.062*t;
            double a=2.*pi*b/gust::blades+.55*t*t+(.53-.256*t)*(u-.5);
            return V{r*cos(a),.142+(.318-.175*t)*(u-.5)+.028*sin(pi*u),r*sin(a)};
        };
        auto skin=[&](double l,double h,Paint color,int n){
            m.patch(4,n,color,[&](double u,double t){return surface(mix(l,h,t),u);});
        };
        skin(0.,.86,{0x8eabb7,Trim},6);
        skin(.86,.917,slate,1);
        skin(.917,1.,yellow,1);
    }
    m.cylinder(-Y*.14,Y*.296,.34,slate,32,.32);
    m.cylinder(Y*.294,Y*.354,.319,edge,32,.193);
}
} // namespace pg::art::blowers
