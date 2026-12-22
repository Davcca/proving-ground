#include "mesh.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include <cassert>
namespace pg::art {
namespace {
// The physics sheet is continuous, sampled more densely on bends. Each
// 100 m chunk has two triangulations with identical boundary vertices.
// Split edges also meet within a chunk, so there is no skirt, invisible
// deck, or crack into open sky when one neighbouring chunk changes detail.
class Survey {
    static constexpr int sectors=alpine::Pass::span/100;
    static constexpr int size=8,n=sectors*size,density=32,steps=n*density;
    static constexpr int cacheWidth=size*density+1;
    static constexpr double dx=100./(size*density);
    static_assert(steps*dx==alpine::Pass::span);
    const alpine::Pass& pass=alpine::pass();
    World& w;Mesh& m;
    int west=0,south=0;bool old;
    std::vector<uint32_t> cache;
    struct Scale {int dense=1,far=1;};
    std::vector<Scale> cells;
    double ground(double x,double y)const{return pass.ground(x,y,!old);}
    V at(int i,int j)const{
        return {alpine::Pass::originX+dx*i,alpine::Pass::originY+dx*j};
    }
    uint32_t node(int i,int j){
        auto& cached=cache[(j-south)*cacheWidth+i-west];
        if(cached)return cached-1;
        V p=at(i,j);
        p.z=ground(p.x,p.y);
        auto fix=pass.locate(p);
        auto f=old?alpine::Fix{}:timber::road().locate(p);
        double h=f.gap<13.?.196:f.gap<24.?.41:fix.gap<21.?.38:fix.gap<43.?1.64:5.;
        double x=p.x,y=p.y;
        V normal=unit({ground(x-h,y)-ground(x+h,y),ground(x,y-h)-ground(x,y+h),2*h});
        // R bounds the closest edge, preventing phantom pavement where
        // two oppositely signed offsets meet. G widens at the turnaround.
        double across=std::copysign(min(64.,fix.gap),fix.d);
        int r=int(std::round(255.*sat(fix.gap/32.)));
        int g=int(std::round(255.*(pass.halfWidth(fix.s)-alpine::width)/11.5));
        int b=int(std::round(255.*pass.cover(p,normal)));
        // Negative chainage identifies the gravel survey. At its
        // junction leave the asphalt UVs intact and project the last
        // 38 m of the straight directly in the shader.
        if(f.near(27.)&&p.x<=1410.){
            fix.s=-1.-f.s;
            across=std::copysign(f.gap,f.d);
            r=int(std::round(255.*sat(f.gap/32.)));
            g=int(std::round(255.*(timber::road().halfWidth(f.s)-timber::width)/10.55));
        }
        uint32_t code=uint32_t((r<<16)|(g<<8)|b);
        cached=m.vertex(p,normal,{code,Hill},fix.s,across)+1;
        return cached-1;
    }
    void tile(int x,int y,bool far){
        int nx=x*density,ny=y*density;
        auto& local=cells[y*n+x];
        int res=far?local.far:local.dense;
        auto splits=[&](int a,int b){
            if(a<0||a>=n||b<0||b>=n)return res;
            auto& o=cells[b*n+a];
            if(x/size!=a/size||y/size!=b/size)return max(local.dense,o.dense);
            return max(res,far?o.far:o.dense);
        };
        int bottom=density/splits(x,y-1),right=density/splits(x+1,y);
        int top=density/splits(x,y+1),left=density/splits(x-1,y);
        auto face=[&](int x0,int y0,int e,int a,int b,int c,int d){
            int x1=x0+e,y1=y0+e;
            if(min(min(a,b),min(c,d))==e){
                auto p=node(x0,y0),q=node(x1,y0),r=node(x1,y1),s=node(x0,y1);
                // Pick the closer of the two triangular interpolants at
                // the shared midpoint. A checkerboard diagonal introduces
                // repeated ridges at the crowned shoulder on a hairpin.
                V center=(V(m.vertices[p].p)+V(m.vertices[r].p))*.5;
                double z=ground(center.x,center.y);
                double other=.5*(m.vertices[q].p.z+m.vertices[s].p.z);
                if(abs(center.z-z)<=abs(other-z))m.quad(p,q,r,s);else m.quad(q,r,s,p);
                return;
            }
            auto mid=node(x0+e/2,y0+e/2);
            for(int k=x0;k<x1;k+=a)m.tri(node(k,y0),node(k+a,y0),mid);
            for(int k=y0;k<y1;k+=b)m.tri(node(x1,k),node(x1,k+b),mid);
            for(int k=x1;k>x0;k-=c)m.tri(node(k,y1),node(k-c,y1),mid);
            for(int k=y1;k>y0;k-=d)m.tri(node(x0,k),node(x0,k-d),mid);
        };
        // A 12.5 m tile can contain a fraction of a single shoulder.
        // Subdivide under the tires, then stitch the lower-detail banks
        // to the same edge samples at each scale and sector boundary.
        const int grid=min(8,res),unit=density/grid;
        int step[8][8];
        for(int j=0;j<grid;++j)for(int i=0;i<grid;++i){
            int spacing=density/res;
            if(res>8){
                V p=at(nx+i*unit+unit/2,ny+j*unit+unit/2);
                const auto& road=timber::road();
                auto f=road.locate(p);
                double extra=f.gap-road.halfWidth(f.s);
                spacing=max(spacing,extra<1.17?1:extra<7.8?2:4);
            }
            step[j][i]=spacing;
        }
        for(int j=0;j<grid;++j)for(int i=0;i<grid;++i){
            int e=step[j][i];
            int a=min(e,j==0?bottom:step[j-1][i]);
            int b=min(e,i==grid-1?right:step[j][i+1]);
            int c=min(e,j==grid-1?top:step[j+1][i]);
            int d=min(e,i==0?left:step[j][i-1]);
            for(int y=0;y<unit;y+=e)for(int x=0;x<unit;x+=e)
                face(nx+i*unit+x,ny+j*unit+y,e,y==0?a:e,x+e==unit?b:e,y+e==unit?c:e,x==0?d:e);
        }
    }
public:
    Survey(World& world,bool previous=false):w(world),m(w.mesh),old(previous),cache(cacheWidth*cacheWidth),cells(n*n){
        for(int y=0;y<n;y++)for(int x=0;x<n;x++){
            auto p=at(x*density+density/2,y*density+density/2);
            auto fix=pass.locate(p);
            double distance=fix.gap-pass.halfWidth(fix.s);
            auto& cell=cells[y*n+x];
            cell={distance<14.?8:distance<25.?4:distance<43.?2:1,distance<26.?2:1};
            if(!old&&p.y>1212.){
                const auto& road=timber::road();
                auto f=road.locate(p);
                double extra=f.gap-road.halfWidth(f.s);
                if(extra<26.){
                    cell.dense=max(cell.dense,extra<9.96?32:extra<19.?16:8);
                    cell.far=max(cell.far,extra<14.?8:4);
                }
            }
        }
        // Keep the entire footprint of each base in the same triangles
        // at every distance, even if a sector changes detail mid-turn.
        auto anchor=[&](V p,double radius){
            auto cell=[](double t){return int(std::floor(t/(dx*density)));};
            int x0=cell(p.x-alpine::Pass::originX-radius),y0=cell(p.y-alpine::Pass::originY-radius);
            int x1=cell(p.x-alpine::Pass::originX+radius),y1=cell(p.y-alpine::Pass::originY+radius);
            for(int y=max(0,y0);y<=min(n-1,y1);y++)for(int x=max(0,x0);x<=min(n-1,x1);x++)
                {auto& z=cells[y*n+x];z.dense=max(z.dense,8);z.far=z.dense;}
        };
        auto& mtn=site();
        for(auto& tower:mtn.turbines)anchor(tower.base,tower.radius()+1.2);
        for(auto& prop:mtn.structures)if(prop.type==Furnishing::Board&&prop.first>=int(mtn.passFirst)&&(!old||prop.first<int(mtn.trailFirst)))
            for(int pad:{prop.first+2,prop.first+4})anchor(mtn.objects.at(pad).center,1.);
        for(int j=0;j<sectors;++j)for(int i=0;i<sectors;++i){
            bool branch=i>=4&&i<19&&j<4;
            if(old&&!branch)continue;
            west=i*size*density;south=j*size*density;
            std::fill(cache.begin(),cache.end(),0u);
            V center=at((i*size+4)*density,(j*size+4)*density);
            center.z=ground(center.x,center.y);
            bool variants=false;
            for(int y=j*size;y<(j+1)*size;++y)for(int x=i*size;x<(i+1)*size;++x){
                auto& s=cells[y*n+x];if(s.far!=s.dense)variants=true;
            }
            for(int k=0;k<=(variants?1:0);++k){
                for(int y=j*size;y<(j+1)*size;++y)for(int x=i*size;x<(i+1)*size;++x)tile(x,y,k==1);
                double radius=72.;
                for(size_t t=w.mark;t<m.indices.size();++t){
                    auto v=m.vertices[m.indices[t]].p;
                    radius=max(radius,norm(V{v.x,v.y,v.z}-center));
                }
                w.end(center,radius+1.,variants?(k?passDistant:passRoad):4);
                if(branch)w.chunks.back().revision=old?-1:1;
            }
        }
    }
};
// The outer ring shares every 12.5 m edge node with the high-resolution
// survey. A 2:1 change in spacing farther away gets a split edge at the
// true height, not two overlapping strips or a vertical skirt.
void ridges(World& world){
    auto& m=world.mesh;
    constexpr int density=32,first=-7,east=12,north=16;
    constexpr int cols=(east-first)*density+3,rows=(north-first)*density+3;
    constexpr double stride=400./density;
    auto resolution=[](int x,int y){
        bool near=x>=-2&&x<=6&&y>=-1&&y<=10;
        return near?1:2;
    };
    auto index=[](int x,int y){return (y-first*density+1)*cols+(x-first*density+1);};
    std::vector<double> heights(cols*rows,-1.e8);
    std::vector<uint32_t> cache(cols*rows);
    auto h=[&](int x,int y){
        auto& z=heights[index(x,y)];
        if(z< -1.e7)z=outerElevation(x*stride,y*stride);
        return z;
    };
    auto node=[&](int x,int y){
        auto& slot=cache[index(x,y)];
        if(!slot){
            V p{x*stride,y*stride,h(x,y)};
            V n=unit({h(x-1,y)-h(x+1,y),h(x,y-1)-h(x,y+1),2.*stride});
            slot=m.vertex(p,n,{0x658052,Hill})+1;
        }
        return slot-1;
    };
    for(int j=first;j<north;++j)for(int i=first;i<east;++i){
        if(j>=0&&j<3&&i>=0&&i<5)continue;
        if(j>=3&&j<10&&i>=-1&&i<6)continue;
        int step=resolution(i,j);
        bool west=resolution(i-1,j)<step,right=resolution(i+1,j)<step;
        bool south=resolution(i,j-1)<step,top=resolution(i,j+1)<step;
        int u=i*density,v=j*density;
        for(int y=v;y<v+density;y+=step)for(int x=u;x<u+density;x+=step){
            int a=x+step,b=y+step;
            auto p=node(x,y),q=node(a,y),r=node(a,b),s=node(x,b);
            bool bottom=south&&y==v,side=right&&a==u+density;
            bool upper=top&&b==v+density,left=west&&x==u;
            if(!(bottom||side||upper||left)){m.quad(p,q,r,s);continue;}
            auto mid=node(x+1,y+1);
            auto bridge=[&](uint32_t a,uint32_t b,bool split,int i,int j){
                if(!split){m.tri(a,b,mid);return;}
                auto knot=node(i,j);m.tri(a,knot,mid);m.tri(knot,b,mid);
            };
            bridge(p,q,bottom,x+1,y);bridge(q,r,side,a,y+1);
            bridge(r,s,upper,x+1,b);bridge(s,p,left,x,y+1);
        }
        V center{400.*i+200.,400.*j+200.,h(u+16,v+16)};
        double d=0.;
        for(size_t t=world.mark;t<m.indices.size();++t){
            auto p=m.vertices[m.indices[t]].p;
            d=max(d,norm2(V{p.x,p.y,p.z}-center));
        }
        world.end(center,sqrt(d)+1.,4);
    }
}
}
void mountain(World& w){
    Survey area(w),before(w,true);
    ridges(w);
    auto& m=w.mesh;
    const auto& site=pg::site();
    auto begin=site.passFirst;
    V batch{};
    bool fresh=true;
    for(size_t k=begin;k<site.objects.size();++k){
        auto& o=site.objects[k];
        if(o.kind!=Solid::Rail&&o.kind!=Solid::Bollard)continue;
        V p=o.center,h=o.half;
        if(!fresh&&norm2(p-batch)>sq(54.)){
            w.end(batch,59.,passFittings);
            fresh=true;
        }
        if(fresh){batch=p;fresh=false;}
        auto R=o.rotation();
        if(o.kind==Solid::Rail){
            m.precast(p,h*2.,tint(0xb3b6b2,.89+.12*noise(unsigned(k))),R);
            auto top=p+R.c*h.z;
            // Black and amber bands on the outside of tight bends
            // distinguish a small-radius turn from a gradual climb.
            auto& road=alpine::pass();
            auto atRoad=road.locate(p);
            if(atRoad.near(7.)&&road.at(atRoad.s).curve*pg::sign(atRoad.d)<-.018){
                V n=-R.b*pg::sign(atRoad.d),span=R.a*pg::sign(atRoad.d);
                V q=top-R.c*.178+n*(h.y+.002);
                V u=span*min(1.37,h.x*.83),v=R.c*.121;
                m.face(q-u-v,q+u-v,q+u+v,q-u+v,{0x28333b,Trackside},n);
                for(double f:{-.83,-.59,-.35,.35,.59,.83}){
                    V c=q+n*.002+u*f;
                    V a=span*.074,b=v+span*.082;
                    m.face(c-a-b,c+a-b,c+a+b,c-a+b,{0xffb12a,Prismatic},n);
                }
            }
            // Each insert sits on its own side. Nothing protrudes
            // more than 6 mm beyond the concrete contact plane.
            for(int hand:{-1,1}){
                V n=R.b*hand,along=R.a*(-hand);
                V at=top-R.c*.152+n*(h.y+.003);
                auto panel=[&](V at,V span,V high,Paint paint){
                    m.face(at-span-high,at+span-high,at+span+high,at-span+high,paint,n);
                };
                panel(at,along*.166,R.c*.055,{0x354148,Trackside});
                panel(at+n*.003,along*.126,R.c*.036,{k%3==0?0xff8524u:0xf1efd7u,Prismatic});

                // Stripe only exposed ends, in either direction of travel.
                V out=R.a*hand,end=top+out*h.x;
                auto near=int(k)+hand;
                if(near>=int(begin)&&near<int(site.objects.size())){
                    auto& other=site.objects[near];
                    auto joint=other.center-other.rotation().a*(hand*other.half.x);
                    if(other.kind==Solid::Rail&&norm(joint-(p+out*h.x))<.127)continue;
                }
                V d=R.b*hand*.138,up=R.c*.071;
                V q=end+out*.005-R.c*.37;
                m.face(q-d-up*3.93,q+d-up*3.93,q+d+up*3.93,q-d+up*3.93,{0x252a2c,Trackside},out);
                for(int s=-1;s<=1;++s){
                    V c=q+out*.003+up*(2.18*s);
                    V u=d+up*.62,t=up*.531;
                    m.face(c-u-t,c+u-t,c+u+t,c-u+t,{0xff8222,Prismatic},out);
                }
            }
        }else{
            m.cylinder(p-Z*h.z,p+Z*h.z,h.x,{0xe8e5d6,Trackside},8);
            V head=p+Z*(h.z-.154);
            m.cylinder(head-Z*.092,head+Z*.092,h.x*1.022,{0x233141,Trackside},8);
            for(int a:{-1,1})
                m.box(head+R.a*(a*h.x),{.012,h.x*1.08,.105},{a<0?0xf66330u:0xfece60u,Prismatic},R);
        }
    }
    if(!fresh)w.end(batch,59.,passFittings);
}
}
