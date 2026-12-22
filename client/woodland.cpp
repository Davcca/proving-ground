#include "woodland.hpp"
#include <algorithm>
#include <stdexcept>

namespace pg::art::woodland {
Instance::Instance(const pg::Tree& tree):at(tree.p),height(tree.height),radius(tree.radius),form(tree.variety){
    if(form>=species)throw std::runtime_error("Unknown tree species");
    double angle=2.*pi*noise(tree.seed+17);
    cosine=cos(angle);sine=sin(angle);
    width=.81+.36*noise(tree.seed+287);
    brightness=.86+.25*noise(tree.seed+49);
}
V Instance::vertex(const Vertex& v)const{
    V p=v.p;
    double m=v.joints==Branch?height*width:radius/rootRadius;
    double z=v.joints==Foot?-.85:v.joints==Shoulder?2.15:p.z*height;
    return at+V{(cosine*p.x-sine*p.y)*m,(sine*p.x+cosine*p.y)*m,z};
}
void Forest::read(const Site& map){
    if(site==&map)return;
    site=nullptr;
    stands.clear();plants.clear();plants.reserve(map.trees.size());
    V lo{},hi{},tile{};
    auto seal=[&]{
        if(stands.empty())return;
        auto& stand=stands.back();
        stand.center=(lo+hi)*.5;stand.extent=(hi-lo)*.5;
        stand.end=plants.size();
    };
    for(auto& tree:map.trees){
        V cell{std::floor(tree.p.x/100.),std::floor(tree.p.y/100.)};
        if(stands.empty()||tile!=cell){
            seal();tile=cell;
            stands.push_back({{},{},plants.size(),0});
            lo=hi=tree.p;
        }
        auto& plant=plants.emplace_back(tree);
        V span{halfSpan*plant.width*tree.height,halfSpan*plant.width*tree.height,.85};
        lo.x=min(lo.x,tree.p.x-span.x);lo.y=min(lo.y,tree.p.y-span.y);lo.z=min(lo.z,tree.p.z-span.z);
        hi.x=max(hi.x,tree.p.x+span.x);hi.y=max(hi.y,tree.p.y+span.y);hi.z=max(hi.z,tree.p.z+tree.height*atlasHeight);
    }
    seal();site=&map;
}

namespace {
constexpr RGB wood=0x6a5241;
constexpr RGB hues[]={0x406246,0x59784c,0x3e5e50,0x486144,0x7d913f,0x829e4a,0xb27534,0x799439};
struct Nursery {
    Mesh tree;
    uint32_t seed;
    double random(){return noise(++seed);}
    void trunk(int variety){
        constexpr int count=14;
        auto bark=tint(wood,variety<4?.97:1.13);
        for(int j=0;j<3;++j){
            double z=std::array{-.081,.205,.786}[j];
            for(int i=0;i<=count;++i){
                auto n=heading(i*2.*pi/count);
                double r=(j==2?.4:1.017)*rootRadius;
                auto v=tree.vertex(n*r+Z*z,n,{bark,Tree},i/double(count),z);
                tree.vertices[v].joints=Foot+j;
                if(j&&i)tree.quad(v-count-2,v-count-1,v,v-1);
            }
        }
        // The narrow leader lives inside the crown.
        tree.cylinder(Z*.761,Z*(variety<4?.992:.882),.0064,{wood,Tree},6,.001,false);
    }
    void limb(V a,V b,double r){
        if(norm2(b-a)<1.e-6)return;
        tree.cylinder(a,b,r,{tint(wood,.76+.42*random()),Tree},5,r*.32,false);
    }
    void fork(V base,V elbow,V tip,double radius){
        // Share the bark loop at the bend. Separate capped cylinders
        // made the outer limb float away under the first row of leaves.
        constexpr int sides=5;
        auto lower=unit(elbow-base),upper=unit(tip-elbow);
        auto across=unit(cross(lower,Z),X);
        double root=.76+.42*random(),end=.76+.42*random();
        for(int j=0;j<=2;++j){
            V axis=j==0?lower:j==1?unit(lower+upper):upper;
            V p=j==0?base:j==1?elbow:tip;
            V side=cross(axis,across);
            double width=j==0?radius:j==1?radius*.58:radius*.179;
            auto shade=tint(wood,j==0?root:j==1?.5*(root+end):end);
            for(int i=0;i<=sides;++i){
                auto theta=2.*pi*i/sides;
                V d=cos(theta)*across+sin(theta)*side;
                auto v=tree.vertex(p+d*width,unit(d+axis*.022),{shade,Tree},i/double(sides),.5*j);
                if(j&&i)tree.quad(v-sides-2,v-sides-1,v,v-1);
            }
        }
    }
    // A folded ribbon around the central twig. Opposing halves have
    // individual normals. Curving the middle row gives depth to drooping
    // needles and lets the tips catch light from below at dusk.
    void spray(V a,V b,V across,double width,double sag,int tile,RGB pigment,double light){
        auto d=unit(b-a);
        V n=unit(cross(d,across),Z);
        if(n.z<0.)n=-n;
        if(n.z<.05)n=unit(n+Z*.13);
        auto u0=(tile+.008)/4.,u1=(tile+.992)/4.;
        if(random()<.5)std::swap(u0,u1);
        for(int j=0;j<=2;++j){
            double t=.5*j;
            V p=mix(a,b,t)-Z*(j==1?sag:0.);
            for(int i=-1;i<2;++i){
                V normal=unit(n*.71+across*(i*.56)+Z*.48+d*(t*.39-.27));
                V spot=p+across*(i*width)-n*(abs(i)*.27*width);
                RGB hue=tint(pigment,light*(.84+.23*t+.092*random()));
                auto v=tree.vertex(spot,normal,{hue,Foliage},mix(u0,u1,.5+.5*i),.998-t*.246);
                if(j&&i>=0)tree.quad(v-4,v-3,v,v-1);
            }
        }
    }
    void spruce(int variety){
        RGB hue=hues[variety];
        double start=std::array{.145,.192,.213,.129}[variety];
        double span=std::array{.278,.244,.326,.208}[variety];
        double angle=0.;
        int whorls=variety==3?15:13;
        for(int j=0;j<whorls;++j){
            double z=mix(start,.971,j/double(whorls-1));
            int n=5+int(random()*3.);
            angle+=.61+.84*random();
            for(int k=0;k<n;++k){
                V dir=heading(angle+(k+.34*random())*2.*pi/n);
                V side=left(dir);
                auto len=span*std::pow((1.-z)/(1.-start),.68)*(.70+.31*random());
                V a=Z*(z+.028*(random()-.5));
                V end=a+dir*len+Z*(len*(.36*random()-.213+.178*z)+.011*z);
                V mid=mix(a,end,.575)-Z*(.105*len);
                limb(a,mid,.0011+.0102*len);
                double value=(.586+.501*z)*(.94+.31*random());
                // Both the upper and lower sprays are attached to a
                // physical limb. Side shoots grow from its centreline.
                spray(a,end,side,.405*len,.107*len,k%2,hue,value*1.03);
                spray(a,end,unit(Z+side*(random()-.5)),.313*len,.078*len,1-k%2,hue,value*.94);
                for(int s:{-1,1}){
                    auto l=len*(.36+.19*random());
                    auto p=mix(a,mid,.41+.381*random());
                    auto q=p+unit(dir+side*(s*1.5))*l-Z*(l*(.1+.44*random()));
                    auto cross=unit(side-dir*1.29*s+Z*(random()-.5));
                    spray(p,q,cross,.41*l,.05*l,random()<.5?0:1,hue,value*(.82+.28*random()));
                }
            }
        }
        for(int j=0;j<4;++j){
            V side=heading(j*pg::pi*.25);
            spray(Z*.906,Z*1.006,side,.031,.003,1,hue,1.18);
        }
    }
    void deciduous(int variety){
        RGB hue=hues[variety];
        auto width=std::array{.342,.297,.316,.231}[variety-4];
        double phase=random()*pg::pi;
        for(int j=0;j<29;++j){
            phase+=2.39996+.26*(random()-.5);
            V dir=heading(phase),t=left(dir);
            double f=j/28.;
            V root=Z*(.224+f*.509);
            double span=width*(.58+.285*random())*sqrt(1.-sq(.982*f));
            V elbow=root+dir*(.41*span)+Z*(.114+.04*random());
            V top=root+dir*span+Z*(.237+random()*.111-.156*sq(f));
            double r0=mix(.0077,.0024,f);
            fork(root,elbow,top,r0);
            double level=(.62+.51*top.z)*(.87+.25*random());
            for(int k=0;k<4;++k){
                double hand=k%2?-1.:1.;
                V origin=mix(elbow,top,.157+.27*k);
                V r=unit(dir*.38+t*(hand*(.433+.811*random()))+Z*(.57+.774*random()));
                double len=(.115+.056*random())*(1.-f*.273);
                V end=origin+r*len;
                limb(origin,mix(origin,end,.66),.0029);
                double brightness=level*(.83+.28*random());
                for(int i=0;i<3;i++){
                    V span=unit(cross(r,Z),t);
                    double turn=i*pg::pi/3.+.411*random();
                    V across=unit(span*cos(turn)+cross(r,span)*sin(turn));
                    V tip=end+across*((random()-.5)*len*.31);
                    spray(origin,tip,across,len*(.451+.174*random()),.011,(i+k)%2+2,hue,brightness);
                }
            }
        }
    }
};
}
Mesh model(int variety){
    Nursery n{{},uint32_t(7743+variety*784339)};
    if(variety==distant){
        // Three portraits. The atlas is projected from the real trees.
        for(int j=0;j<3;++j){
            V d=heading(pg::pi*j/3.)*halfSpan;
            n.tree.decal(Z*atlasHeight-d,Z*atlasHeight+d,d,-d,
                        {0xffffff,Foliage},j==2?.998:.002,.002,j==2?.002:.998,.998);
        }
    }else{
        n.trunk(variety);
        if(variety<4)n.spruce(variety);else n.deciduous(variety);
    }
    return std::move(n.tree);
}
} // namespace pg::art::woodland
