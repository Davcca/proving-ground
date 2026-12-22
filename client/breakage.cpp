#include "breakage.hpp"
#include <stdexcept>
namespace pg::art {
namespace {
constexpr int S=glassMapSize;
constexpr V middle{S*.5,S*.5};
struct Fracture {
    std::vector<uint8_t> bytes=std::vector<uint8_t>(4*S*S);
    uint32_t seed=48331;
    double rnd(){return noise(++seed);}
    double range(double low,double high){return mix(low,high,rnd());}
    // Soft edges in the red channel, the dark inner facet in green. The
    // intersections between these fractures remain sharp after mipmapping.
    void stroke(V a,V b,double width,double opacity){
        int l=max(0,int(min(a.x,b.x)-4)),r=min(S-1,int(max(a.x,b.x)+4));
        int low=max(0,int(min(a.y,b.y)-4)),high=min(S-1,int(max(a.y,b.y)+4));
        auto d=b-a;
        double inv=1./max(.0001,norm2(d));
        V split=unit(left(d))*(width*1.52);
        for(int j=low;j<=high;j++)for(int i=l;i<=r;i++){
            auto* p=bytes.data()+(j*S+i)*4;
            V t=V{i+.5,j+.5}-a;
            V v=t-d*sat(dot(t,d)*inv);
            p[0]=max(p[0],uint8_t(opacity*255.*sat(.56+width-norm(v))));
            p[1]=max(p[1],uint8_t(opacity*225.*sat(.92+width-norm(v-split))));
        }
    }
    void jagged(V a,V b,double radius,double alpha,int depth=0){
        V d=b-a;
        if(norm2(d)<sq(6.)||depth>5){stroke(a,b,radius,alpha);return;}
        V split=a+d*range(.27,.72)+left(d)*range(-.16,.16);
        jagged(a,split,radius,alpha,depth+1);
        jagged(split,b,radius,alpha,depth+1);
    }
    // Propagate cracks radially with turning, tapered branches and bridges
    // between stress lines. Different panes use distinct offsets and scales.
    void run(V p,double angle,double length,double width,int gen){
        double dir=angle;
        for(double dist=0;dist<length;){
            dir=mix(dir,angle,.21)+range(-.24,.24);
            double step=range(11.,52.);
            V q=p+heading(dir)*step;
            if(q.x<=0||q.y<=0||q.x>=S||q.y>=S)break;
            double radius=width*(1.-.56*dist/length);
            jagged(p,q,radius,range(.698,1.));
            if(gen>0&&rnd()<.17)
                run(q,dir+(rnd()<.5?1.:-1.)*range(.37,1.125),range(.096,.43)*length,radius*.647,gen-1);
            dist+=step;
            p=q;
        }
    }
    void rays(){
        constexpr int rays=42;
        constexpr double arc=2*pi/rays;
        double angles[rays],length[rays],bias[rays];
        for(int i=0;i<rays;i++){
            angles[i]=arc*(i+range(-.396,.396));
            length[i]=i%4?range(228.,982.):range(1000.,1234.);
            bias[i]=range(-.168,.168);
        }
        auto point=[&](int i,double r){
            double angle=angles[i]+bias[i]*smooth(0.,900.,r)+.06*sin(.012*r+.65*i);
            return middle+heading(angle)*r;
        };
        double r=0;
        while(r<S*.5){
            double s=r+range(10.,31.)+.032*r;
            for(int i=0;i<rays;i++)if(length[i]>r){
                int k=(i+1)%rays;
                V a=point(i,r),b=point(i,s);
                double w=(i%3?.478:.79)*range(.8,1.19)*mix(1.61,.91,smooth(0.,530.,r));
                double opacity=range(.74,1.);
                jagged(a,b,w,opacity);
                if(r<length[k]&&rnd()<.7*exp(-r*.0041)){
                    // Interrupted links tend to stop at the adjacent flaw.
                    V q=point(k,mix(s,r,range(-.21,.83)));
                    jagged(b,q,w*.658,range(.49,1.));
                }
                if(s>42.&&rnd()<.193)run(b,angles[i]+(rnd()<.5?1:-1)*range(.12,.77),range(26.,278.),w*.68,1);
            }
            r=s;
        }
    }
    // Blue: microfracture edges. Alpha: the facet's independent tilt.
    // These are a tile of broken fragments, not uniformly spaced lines.
    void chips(){
        constexpr int size=16,n=S/size;
        struct Point {float x,y,v;};
        std::vector<Point> dots(n*n);
        for(auto& d:dots)d={float(range(.071,.929)),float(range(.07,.93)),float(rnd())};
        for(int y=0;y<S;y++)for(int x=0;x<S;x++){
            int i=x/size,j=y/size;
            float u=(x%size+.5f)/size,v=(y%size+.5f)/size;
            float m=8.f,k=8.f,tilt=0.f;
            for(int b=-1;b<=1;b++)for(int a=-1;a<=1;a++){
                auto dot=dots[((j+b+n)%n)*n+(i+a+n)%n];
                float dx=u-a-dot.x,dy=v-b-dot.y;
                float r=dx*dx+dy*dy;
                if(r<m){k=m;m=r;tilt=dot.v;}
                else if(r<k)k=r;
            }
            auto* p=bytes.data()+4*(y*S+x);
            p[2]=uint8_t(255*sat(1.14-19*(sqrtf(k)-sqrtf(m))));
            p[3]=uint8_t(255*tilt);
        }
    }
};
}
std::vector<uint8_t> fractureAtlas(){
    Fracture atlas;atlas.rays();atlas.chips();return std::move(atlas.bytes);
}

namespace {
constexpr Paint fabric{0xf1efe8,Airbag},stitch{0x9a9992,Fabric},lining{0xd5d3c9,Fabric};
struct Cushion {
    V at;M frame;V size;
    double lifetime,fill;
};
// Indices 0 and 1 are reserved for the two roof curtains.
const Cushion seats[]={
    {{1.27,.147,1.013},rz(pi/2),{.093,.24,.315},.46,.014},
    {{1.135,.478,.794},rz(pi),{.18,.117,.274},.365,.011},
    {{1.135,-.478,.794},rz(pi),{.18,.117,.274},.365,.011},
    {wheelPivot-X*.044,ry(wheelTilt),{.157,.295,.286},.323,.029},
    {{1.974,-.371,.971},ry(.291),{.247,.317,.302},.34,.029}
};
constexpr int equipment[]={LeftCurtain,RightCurtain,MiddleBag,LeftSeat,RightSeat,DriverBag,PassengerBag};
}
ClothMotion drape(const State& a){
    ClothMotion motion{};
    const auto& f=a.shell.impactFrame;
    if(!f.airbags||a.clock<=f.deployment)return motion;
    double t=a.clock-f.curtainsAt;
    for(int j:{0,1})if((f.airbags&equipment[j])&&t>0.){
        motion.age[j]={smooth(0.,.0108,t)*(1.-.55*smooth(.147,1.3,t)),mix(.02,1.,smooth(0.,.011,t)),
            smooth(.064,.33,t),smooth(.06,.38,t)};
        auto& depths=motion.intrusion[j];
        const auto& def=frameDef();
        int hand=j?-1:1;
        for(int k=0;k<def.outer;k++){
            auto& d=def.patch[k];
            if(d.zone!=Zone::Glass||d.at.y*hand<=0.)continue;
            int cell=clamp(int(10.3*(d.at.x-.23)+.5),0,20);
            depths[cell]=max(depths[cell],float(-hand*pg::travel(f,k).y));
        }
        for(int i=1;i<=20;i++)depths[i]=max(depths[i],depths[i-1]-.051f);
        for(int i=19;i>=0;i--)depths[i]=max(depths[i],depths[i+1]-.051f);
    }
    for(int i=2;i<7;++i)if(f.airbags&equipment[i]){
        auto& bag=seats[i-2];
        t=a.clock-(i<5?f.seatsAt:f.frontAt);
        double inflate=smooth(0.,bag.fill,t);
        if(inflate>=.005)motion.age[i]={inflate,smooth(.052,bag.lifetime,t),0,0};
    }
    return motion;
}
// CPU counterpart of the Metal fabric pass. All expensive operations on
// the stationary cut pattern, including the individual creases, are
// evaluated once. Only the changing coefficients remain in this function.
V ClothPin::at(const ClothMotion& motion)const{
    const auto& m=motion.age[piece];
    if(m.x<=0.)return {};
    if(piece>=2)
        return d.xyz()+V(offset)+m.x*(a.xyz()+m.y*(b.xyz()+m.y*c.xyz()))-Z*(a.w*m.y);
    int hand=piece?-1:1;
    const auto& depths=motion.intrusion[piece];
    int k=int(d.x);
    double intrusion=mix(depths[k],depths[k+1],d.x-k);
    double pressure=m.x,t=m.y*a.z,settle=m.z;
    double w=.0023+(.014+.048*pressure-.005*settle)*a.w;
    double fold=(.0011+.0033*(1.-pressure))*b.x+settle*b.y;
    double z=mix(b.z,b.w-.038*settle,t)+c.x*sq(t)+settle*(c.y+c.z*sq(t))*t;
    double y=c.w+.15*t-intrusion*(.56+.48*t)-.012*m.w+fold*(.7+settle*.67);
    double x=a.x+settle*a.y;
    // Keep both plies under the deformed glass without losing thickness.
    double h=z-.96;
    double inside=.773-.275*h-.235*h*h-.059*sq(x-1.397);
    inside-=.038*smooth(.172,.05,abs(x-1.095));
    inside-=intrusion*(.82+.319*t);
    double contact=y+w-inside;
    y-=.5*(contact+sqrt(sq(contact)+.0001));
    return V{x,hand*(y+d.y*w),z}+V(offset);
}
namespace {
struct Tailor {
    ClothRig& rig;
    Mesh& mesh;
    ClothMotion bind{};
    int id;
    Tailor(ClothRig& rig,int id):rig(rig),mesh(rig.pattern),id(id){
        bind.age[id]={1.,id<2?1.:0.,0.,0.};
        auto& part=rig.pieces[id];
        part.vertex=uint32_t(mesh.vertices.size());
        part.index=uint32_t(mesh.indices.size());
    }
    void end(){
        auto& part=rig.pieces[id];
        part.vertices=uint32_t(mesh.vertices.size())-part.vertex;
        part.indices=uint32_t(mesh.indices.size())-part.index;
        if(mesh.vertices.size()!=rig.pins.size())throw std::runtime_error("Incomplete fabric pattern");
    }
    // A material point on each side of the pin supplies the derivatives
    // along the weave. Avoid unwelding the reinforced internal tapes.
    template<int W,int H,class Surface>
    void cloth(Paint mat,Surface sample){
        uint32_t first=uint32_t(rig.pins.size());
        auto index=[&](int i,int j){return first+uint32_t(j*(W+1)+i);};
        for(int j=0;j<=H;j++)for(int i=0;i<=W;i++){
            ClothPin pin=sample(i/double(W),j/double(H));
            pin.piece=id;
            pin.adjacent[0]=index(max(i-1,0),j);
            pin.adjacent[1]=index(min(i+1,W),j);
            pin.adjacent[2]=index(i,max(j-1,0));
            pin.adjacent[3]=index(i,min(j+1,H));
            rig.pins.push_back(pin);
            auto k=mesh.vertex(pin.at(bind),Z,mat,i/double(W),j/double(H));
            if(i&&j)mesh.quad(k-W-2,k-W-1,k,k-1);
        }
    }
    // Eyelets and the embroidered borders have a finite cross-section.
    // Carry each point by the same offset from its own stitch on the sheet.
    void attach(ClothPin pin,size_t count){
        pin.piece=id;
        V anchor=pin.at(bind)-V(pin.offset);
        for(size_t j=0;j<count;++j){
            pin.offset=V(mesh.vertices[rig.pins.size()].p)-anchor;
            rig.pins.push_back(pin);
        }
    }
    template<int W,class Surface>
    void seam(Surface sample){
        std::vector<V> path;
        std::array<ClothPin,W+1> pins{};
        path.reserve(W+1);
        for(int i=0;i<=W;++i){
            pins[i]=sample(i/double(W));
            pins[i].piece=id;
            path.push_back(pins[i].at(bind));
        }
        mesh.line(path,.00127,stitch,4);
        for(auto& p:pins)attach(p,4);
    }
    void curtain(){
        int hand=id?-1:1;
        auto channelAt=[](double u,double v){
            return 10.*u+.052*sin(11.*u+4.6*v)+(.64-1.22*u)*(v-.38)+.088*sin(6.7*v+9.1*u);
        };
        auto shape=[](double k){
            return std::pair{.202+.067*sin(1.7*k+.5),.823-.081*cos(3.1*k)};
        };
        auto surface=[&](double u,double v,double side){
            double x=.24+u*1.843+.036*v*(1.-2.*u);
            double station=clamp(10.3*(x-.23),0.,19.9999);
            double top=1.372-.183*sq((x-1.059)/.954)-.167*smooth(1.456,2.214,x);
            double base=.907+.076*sq(1.-u)+.044*smooth(1.875,2.108,x);
            double cell=channelAt(u,v),center=std::round(cell);
            auto [begin,end]=shape(center);
            double dist=sqrt(sq(cell-center)+sq(1.91*(v-clamp(v,begin,end))));
            double seam=.125+.875*sqrt(smooth(.0,.355,dist));
            double outline=smooth(.008,.137,v)*smooth(.981,.801,v)*smooth(.003,.052,min(u,1.-u));
            double wave=cos(59.*x+9.*v+2.*sin(4.2*v-11.*u))+.69*sin(71.*v+4.*x+3.*cos(19.*u))*sq(v)+.42*cos(113.*x+6.*v);
            double slack=.009*cos(29.*x-3.1*v)+.0023*sin(33.*v-19.*x);
            double hem=.016*sin(8.*x)+.004*sin(cell*6.28)-.028*smooth(.5,.2,abs(x-1.15));
            double y=.569+.008*sin(v*9.+x*6.)-.084*sq((x-1.17)/1.14);
            ClothPin p{};
            p.a={x,.021*sin(10.*x+7.*v)*v,v,seam*sqrt(outline)};
            p.b={wave,slack,top,base};
            p.c={hem,.016*sin(21.*x+1.6*v),.008*cos(61.*x-9.*v),y};
            p.d={station,side,0.};p.piece=id;
            return p;
        };
        for(int s:{-1,1}){
            cloth<162,38>(fabric,[&](double u,double v){return surface(u,v,s);});
            for(double v:{.07,.929,.966})seam<162>([&](double u){return surface(u,v,1.015*s);});
            for(int i=1;i<10;i++){
                auto [top,bottom]=shape(i);
                auto strip=[&](double h,double t){
                    double v=mix(top,bottom,t);
                    double target=i+.077*(h-.5),u=.1*target;
                    for(int j=0;j<3;j++)u+=.1*(target-channelAt(u,v));
                    auto pin=surface(u,v,1.03*s);
                    pin.offset=Y*(.0011*hand*s);
                    return pin;
                };
                cloth<2,18>(lining,strip);
                for(double end:{0.,1.}){
                    auto pin=strip(.5,end);
                    V at=pin.at(bind),post=Y*(hand*s);
                    mesh.cylinder(at-post*.007,at+post*.004,.009,lining,8);
                    mesh.ring(at+post*.0041,post,.0067,.00076,stitch,12,4);
                    attach(pin,mesh.vertices.size()-rig.pins.size());
                }
            }
        }
        cloth<162,1>(lining,[&](double u,double s){return surface(u,1.,2.*s-1.);});
        for(double end:{0.,1.})cloth<1,38>(lining,[&](double s,double v){return surface(end,v,2.*s-1.);});
    }
    void cushion(){
        auto& bag=seats[id-2];
        auto surface=[&](double u,double v,double radius){
            double a=2*pi*u,b=pi*(v-.5);
            double k=.006*sin(23.*a+3.*b)+.013*sin(9.*a-5.*b)+.013*cos(6.*b+7.*a);
            double folds=sin(11.*a+1.74*sin(3.*b))*exp(-abs(b)*2.1);
            // Once inflated the profile is quadratic in release. Solve
            // those three coefficients once in the installed seat frame.
            auto shape=[&](double r){
                V radii=bag.size;
                radii.x*=1.-.531*r;radii.z*=1.-.286*r;
                double radial=(1.+k+(.024+.071*r)*folds)*cos(b)*radius;
                V local={radii.x*(-.97+sin(b))*radius,radii.y*cos(a)*radial,radii.z*sin(a)*radial};
                local.x-=radii.x*(.004+.08*r)*sin(13.*a+3.*cos(b))*cos(b);
                return bag.frame*local;
            };
            V p=shape(0.),q=shape(1.),r=(p+q-2.*shape(.5))*2.;
            ClothPin pin{};
            pin.a={p,.057+(1.-sin(b))*.052};pin.b=q-p-r;pin.c=r;pin.d=bag.at;
            return pin;
        };
        cloth<92,30>(fabric,[&](double u,double v){return surface(u,v,1.);});
        for(double v:{.374,.384,.715})seam<91>([&](double u){return surface(u,v,1.002);});
    }
};
}
const ClothRig& restraints(){
    static auto pattern=[]{
        ClothRig rig;
        rig.pattern.reserve(64000,330000);
        rig.pins.reserve(64000);
        for(int i=0;i<7;++i){
            Tailor tailor(rig,i);
            if(i<2)tailor.curtain();
            else tailor.cushion();
            tailor.end();
        }
        return rig;
    }();
    return pattern;
}
}
