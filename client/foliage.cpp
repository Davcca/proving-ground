#include "woodland.hpp"
#include <algorithm>
#include <cmath>

namespace pg::art::woodland {
namespace {
// The lower quarter of the atlas contains four small branches. Draw
// their individual leaves once at load time. Transparent pixels stay
// black so filtered colour can be unpremultiplied in the fragment.
struct Painter {
    uint32_t* memory;
    uint32_t seed;
    double rnd(){return noise(++seed);}
    void leaf(V a,V b,double width,RGB c){
        V d=b-a;
        double scale=1./max(.0001,norm2(d));
        double w=1./width;
        int left=max(5,int(min(a.x,b.x)-width)),right=min(cell-6,int(max(a.x,b.x)+width));
        int bottom=max(5,int(min(a.y,b.y)-width)),top=min(cell-6,int(max(a.y,b.y)+width));
        auto lit=pack(c),dark=pack(tint(c,.808));
        for(int y=bottom;y<=top;y++){
            auto row=memory+(cell-1-y)*atlasSize;
            for(int x=left;x<=right;x++){
                double q=(x-a.x)*d.x+(y-a.y)*d.y;
                float t=q*scale;
                if(t<0.f||t>1.f)continue;
                double lateral=((x-a.x)*d.y-(y-a.y)*d.x)*w;
                if(lateral*lateral*scale<4.*t*(1.-t))row[x]=lateral<0.?dark:lit;
            }
        }
    }
    void stem(V a,V b,double width,double strength=1.){
        leaf(a-(b-a)*.06,b+(b-a)*.06,width,tint(0x958973,strength));
    }
    void conifer(int shape){
        V base{256,0},tip{239.+rnd()*33,493};
        stem(base,tip,6.);
        for(int j=0;j<21;j++){
            double t=.047+.041*j;
            for(int hand:{-1,1}){
                V a=mix(base,tip,t+.036*(rnd()-.5));
                double l=(1.-t*.82)*(141.+72.*rnd());
                V end=a+V{l*hand,l*(.31+.46*rnd())};
                stem(a,end,2.78);
                for(int k=0;k<11;k++){
                    double progress=.08+k*.082;
                    double angle=mix(hand>0?.52:pg::pi-.52,pg::pi*.5,rnd()*(1.-progress));
                    angle+=(k%2?1.:-1.)*(.34+.42*rnd());
                    V d=heading(angle);
                    auto p=mix(a,end,progress);
                    auto q=p+d*((shape?28.:24.)+rnd()*32.);
                    double green=(.71+.28*rnd()+.148*t)*(.95+.051*hand);
                    stem(p,q,2.,green*.83);
                    for(int i=0;i<32;++i){
                        V r=mix(p,q,rnd());
                        V s=heading(angle+(i%2?1.:-1.)*(.36+.99*rnd()));
                        leaf(r,r+s*(7.+rnd()*12.),1.1+1.79*rnd(),
                             tint(i%4==0?0xd4e2c6:0xe9efe6,green*(.79+.41*rnd())));
                    }
                }
            }
        }
        for(int k=0;k<210;++k){
            V a=mix(base,tip,.61+.39*rnd());
            leaf(a,a+V{(rnd()-.5)*53.,9.+16.*rnd()},1.6+1.37*rnd(),tint(0xe4f0e2,.75+.31*rnd()));
        }
    }
    void broadleaf(int form){
        V foot{256,0},crown{242.+34.*rnd(),430};
        stem(foot,crown,7.);
        for(int j=0;j<16;++j){
            double t=.13+.783*(j+.55*rnd())/16.;
            double hand=j%2?1.:-1.;
            V start=mix(foot,crown,t);
            double width=(.79+.21*rnd())*(184.-128.*sq(t));
            V b=start+V{width*hand,22.+73.*rnd()*(1.-t)};
            stem(start,b,3.8);
            for(int k=0;k<=7;++k){
                V a=mix(start,b,(k+.76*rnd())/8.);
                V end=a+V{hand*(rnd()-.4)*56.,(k%2?1.:-1.)*(19.+rnd()*34.)};
                stem(a,end,1.71);
                for(int l=0;l<9;++l){
                    V p=mix(a,end,rnd());
                    double angle=2.*pg::pi*rnd();
                    V d=heading(angle);
                    double length=(form?13.:17.)+23.*rnd();
                    double value=(.74+.34*rnd()+.13*t+.042*hand)*(k%2?.99:.91);
                    leaf(p,p+d*length,length*(.181+.237*rnd()),tint(rnd()>.5?0xf9f7d8:0xe0efd6,value));
                }
            }
        }
    }
};
// Project each full tree into its distant portrait. The same seed,
// branch spacing and leaf colours survive the change in detail. This
// is a tiny orthographic rasterizer and needs no GPU readback.
void project(const Mesh& tree,uint32_t* image,int variety){
    constexpr int width=cell,height=portraitH;
    auto dest=image+width*(variety%4)+height*atlasSize*(variety/4);
    std::vector<float> depth(width*height,-1.f);
    struct Point {float x,y,z,u,v;};
    std::vector<Point> screen;
    screen.reserve(tree.vertices.size());
    for(auto& vertex:tree.vertices){
        auto p=vertex.p;
        screen.push_back({(.5f+p.x*float(.5/halfSpan))*(width-1),float((1.-p.z/atlasHeight)*(height-1)),p.y,vertex.u,vertex.v});
    }
    for(size_t i=0;i<tree.indices.size();i+=3){
        auto id=tree.indices[i];
        auto& v=tree.vertices[id];
        bool leaves=v.kind==float(Foliage);
        auto a=screen[id],b=screen[tree.indices[i+1]],c=screen[tree.indices[i+2]];
        int x0=max(2,int(min(a.x,min(b.x,c.x)))),x1=min(width-3,int(max(a.x,max(b.x,c.x))));
        int y0=max(2,int(min(a.y,min(b.y,c.y)))),y1=min(height-2,int(max(a.y,max(b.y,c.y))));
        float dx=b.x-a.x,dy=b.y-a.y,ex=c.x-a.x,ey=c.y-a.y;
        float area=dx*ey-dy*ex;
        if(std::abs(area)<1.e-6f)continue;
        float r=1.f/area;
        for(int y=y0;y<=y1;++y){
            auto row=dest+y*atlasSize;
            for(int x=x0;x<=x1;++x){
                float sx=(x+.5f-a.x),sy=(y+.5f-a.y);
                float t=(sx*ey-sy*ex)*r,l=(dx*sy-dy*sx)*r,s=1.f-t-l;
                if(s<0.f||t<0.f||l<0.f)continue;
                float z=a.z*s+b.z*t+c.z*l;
                auto& current=depth[y*width+x];
                if(z<=current)continue;
                uint32_t color=v.color;
                if(leaves){
                    int u=int((a.u*s+b.u*t+c.u*l)*atlasSize);
                    int w=int((a.v*s+b.v*t+c.v*l)*atlasSize);
                    uint32_t tex=image[w*atlasSize+u];
                    if(!tex)continue;
                    color=0xff000000u;
                    for(int shift:{0,8,16}){
                        auto channel=((v.color>>shift)&255)*((tex>>shift)&255);
                        color|=((channel+127)/255)<<shift;
                    }
                }
                current=z;row[x]=color;
            }
        }
    }
}
}
std::vector<uint32_t> atlas(const std::array<Mesh,species+1>& models){
    std::vector<uint32_t> image(atlasSize*atlasSize);
    for(int k=0;k<4;++k){
        Painter painter{image.data()+atlasSize*portraitH*2+k*cell,1587953u+198793u*k};
        if(k<2)painter.conifer(k);
        else painter.broadleaf(k%2);
    }
    for(int k=0;k<species;++k)project(models[k],image.data(),k);
    return image;
}
} // namespace pg::art::woodland
