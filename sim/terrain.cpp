#include "site.hpp"
#include "soil.hpp"
#include "prepare.hpp"
namespace pg {
Site::Relief::Relief(const Site& s,const Profile& d,const Road* variant){
    double extra=.5*d.width*abs(d.diagonal);
    x=std::floor((d.x-extra-.75)/cell)*cell;
    y=std::floor((d.y-.5*d.width-.75)/cell)*cell;
    nx=int(std::ceil((d.x+d.length+extra+.75-x)/cell));
    ny=int(std::ceil((d.y+.5*d.width+.75-y)/cell));
    stride=nx*grid+1;
    tiles.resize(nx*ny);z.resize(stride*(ny*grid+1));
    const bool custom=variant&&variant->track.enabled;
    auto rows=[&](int count,auto draw){
        if(custom)prepareGeometry(count,draw);
        else for(int j=0;j<count;++j)draw(j);
    };
    rows(ny*grid+1,[&](int j) noexcept {
        float* row=&z[j*stride];
        for(int i=0;i<stride;++i)
            row[i]=float(variant?elevation(*variant,{x+i*step,y+j*step}):s.height(x+i*step,y+j*step));
    });
    // Keep an upper bound on the slope of *both* triangles in each
    // cell. With reach below a tile width, only the adjacent eight
    // tiles need to be included in this bound.
    struct Slope {double square=0;bool constantX=true;};
    std::vector<Slope> slope(nx*ny);
    rows(ny,[&](int j) noexcept {
        for(int i=0;i<nx;++i){
            auto& t=tiles[j*nx+i];
            auto& m=slope[j*nx+i];
            for(int k=0;k<=grid;k++)for(int l=0;l<=grid;l++){
                const float* a=&z[(j*grid+k)*stride+i*grid+l];
                float v=*a;
                t.low=min(t.low,v);t.high=max(t.high,v);
                if(l<grid)m.constantX&=a[1]==v;
                if(l==grid||k==grid)continue;
                double b=a[1],c=a[stride],d=a[stride+1];
                m.square=max({m.square,sq(b-v)+sq(d-b),sq(d-c)+sq(c-v)});
            }
        }
    });
    for(int j=0;j<ny;++j)for(int i=0;i<nx;++i){
        auto& t=tiles[j*nx+i];
        t.extruded=true;
        double steepest=0.;
        for(int k=max(0,j-1);k<=min(ny-1,j+1);++k)
            for(int l=max(0,i-1);l<=min(nx-1,i+1);++l){
                t.ceiling=max(t.ceiling,tiles[k*nx+l].high);
                t.bottom=min(t.bottom,tiles[k*nx+l].low);
                steepest=max(steepest,slope[k*nx+l].square);
                t.extruded&=slope[k*nx+l].constantX;
            }
        t.stretch=sqrt(1.+steepest/sq(step));
    }
}
namespace {
// Distance from a point at the origin to a triangle in its local frame.
// The nearest point moves continuously from a face to an edge or a corner.
V closest(V a,V b,V c){
    V u=b-a,v=c-a;
    double d1=-dot(u,a),d2=-dot(v,a);
    if(d1<=0&&d2<=0)return a;
    double d3=-dot(u,b),d4=-dot(v,b);
    if(d3>=0&&d4<=d3)return b;
    double vc=d1*d4-d3*d2;
    if(vc<=0&&d1>=0&&d3<=0)return a+u*(d1/(d1-d3));
    double d5=-dot(u,c),d6=-dot(v,c);
    if(d6>=0&&d5<=d6)return c;
    double vb=d5*d2-d1*d6;
    if(vb<=0&&d2>=0&&d6<=0)return a+v*(d2/(d2-d6));
    double va=d3*d6-d5*d4;
    if(va<=0&&d4>=d3&&d5>=d6)return b+(c-b)*((d4-d3)/(d4-d3+d5-d6));
    return a+(u*vb+v*vc)/(va+vb+vc);
}
}
double Site::Relief::distance(V p,double margin,V& normal,const soil::Bed* bed)const{
    if(bed&&bed->touched)return distanceTo<true>(p,margin,normal,bed);
    return distanceTo<false>(p,margin,normal,nullptr);
}
// The fixed grid is an exact subdivision of the 125 mm soil facets.
// Evaluate the signed displacement at each requested vertex. Do not edit
// the shared relief cache, even when two replays occupy the same bay.
namespace {
// Each 31.25 mm subcell lands at an exact quarter of the stored
// 125 mm triangles. Keep the three interpolation weights integral
// until the last conversion. All edges on the tray perimeter are zero.
inline double cutAt(const soil::Bed& bed,unsigned i,unsigned j){
    if(i>=4*soil::cols*soil::count||j>=4*soil::rows)return 0.;
    unsigned b=i/(4*soil::cols);
    if(!(bed.touched&(1u<<b)))return 0.;
    auto& tile=bed.tiles[b];
    int x=(i/4)%soil::cols,y=j/4,u=i&3,v=j&3;
    int a=tile.cells[tile.id(x,y)],d=tile.get(x+1,y+1);
    int w=u>=v?(4-u)*a+v*d+(u-v)*tile.get(x+1,y):
                (4-v)*a+u*d+(v-u)*tile.get(x,y+1);
    return (.25*soil::quantum)*w;
}
}
template<bool Deformed> double Site::Relief::distanceTo(V p,double margin,V& normal,const soil::Bed* bed)const{
    static_assert(4*step==soil::pitch);
    int west=0,south=0;
    if constexpr(Deformed){
        west=int((x-builder::begin)/step);south=int((y-soil::south)/step);
    }
    auto heightAt=[&](int i,int j){
        auto h=double(z[j*stride+i]);
        if constexpr(Deformed)h-=cutAt(*bed,west+i,south+j);
        return h;
    };
    constexpr double berm=Deformed?soil::maxBerm*soil::quantum:0.;
    p.x-=x;p.y-=y;
    const Tile* region=nullptr;
    if(margin<cell){
        const auto& t=tiles[int(p.y/cell)*nx+int(p.x/cell)];
        if(p.z>=t.ceiling+berm+margin)return margin+.001;
        if constexpr(!Deformed){
            if(t.ceiling==t.bottom&&p.z>=t.bottom-cell){normal=Z;return p.z-t.bottom;}
            region=&t;
        }
    }
    double u=p.x/step,v=p.y/step;
    int ix=clamp(int(u),0,nx*grid-1),iy=clamp(int(v),0,ny*grid-1);
    double du=u-ix,dv=v-iy;
    if constexpr(Deformed){
        if(margin<cell){
            // Even the highest permitted bank cannot move the whole
            // fresh surface up by more than berm. A rut only lowers it.
            auto& t=tiles[int(p.y/cell)*nx+int(p.x/cell)];
            auto a=&z[iy*stride+ix];
            double base=*a,b=a[1],c=a[stride],d=a[stride+1];
            double fx=du>=dv?b-base:d-c,fy=du>=dv?d-b:c-base;
            if(p.z-(base+du*fx+dv*fy)>margin*t.stretch+berm+1.e-10)return margin+.001;
        }
    }
    // Use the same triangle for the inside test and the closest point.
    double h0=heightAt(ix,iy),h1=heightAt(ix+1,iy),h2=heightAt(ix,iy+1),h3=heightAt(ix+1,iy+1);
    double da=du>=dv?h1-h0:h3-h2,db=du>=dv?h3-h1:h2-h0;
    double gap=p.z-(h0+du*da+dv*db);
    // A ball touching this height field can bridge at most this much
    // vertical gap, even if its contact lies on the steepest facet.
    if(region&&gap>margin*region->stretch+1.e-10)return margin+.001;
    // The projected point provides a finite upper bound even just below
    // the surface. The tile bounds reject all but a small contact band.
    double reach=gap>=0?min(gap,margin):min(-gap,.237);
    V point{0,0,-gap};
    double best=gap<0?gap*gap:min(sq(margin),gap*gap);
    auto facet=[&](V a,V b,V c){
        V q=closest(a,b,c);
        double d=norm2(q);
        if(d<=best){point=q;best=d;}
    };
    int x0=max(0,int((p.x-reach)/cell)),x1=min(nx-1,int((p.x+reach)/cell));
    int y0=max(0,int((p.y-reach)/cell)),y1=min(ny-1,int((p.y+reach)/cell));
    // A surface extruded along X has its nearest point at the query's
    // own X. Retain the original facets and ordering for that column,
    // and the full search close to a potentially ambiguous cell seam.
    bool strip=region&&region->extruded&&du>1.e-5&&du<.99999;
    if(strip)x0=x1=ix/grid;
    for(int j=y0;j<=y1;++j)for(int i=x0;i<=x1;++i){
        auto& t=tiles[j*nx+i];
        double w=p.z-clamp(p.z,double(t.low)-(Deformed?.18:0.),double(t.high)+berm);
        if(w*w>=best)continue;
        if(!Deformed&&t.low==t.high){
            V d{clamp(p.x,i*cell,(i+1)*cell)-p.x,clamp(p.y,j*cell,(j+1)*cell)-p.y,-w};
            double k=norm2(d);
            if(k<best){point=d;best=k;}
            continue;
        }
        int lo=max(i*grid,int((p.x-reach)/step)),hi=min(i*grid+grid-1,int((p.x+reach)/step));
        if(strip)lo=hi=ix;
        int bottom=max(j*grid,int((p.y-reach)/step)),top=min(j*grid+grid-1,int((p.y+reach)/step));
        for(int k=bottom;k<=top;++k){
            double y=k*step-p.y;
            double nearY=max(0.,max(y,-y-step));
            double left=best-nearY*nearY;
            if(left<=0.)continue;
            for(int l=lo;l<=hi;++l){
                double x=l*step-p.x;
                double nearX=max(0.,max(x,-x-step));
                if(sq(nearX)>left)continue;
                double z00=heightAt(l,k),z10=heightAt(l+1,k),z01=heightAt(l,k+1),z11=heightAt(l+1,k+1);
                double low=min(min(z00,z10),min(z01,z11));
                double high=max(max(z00,z10),max(z01,z11));
                if(sq(p.z-clamp(p.z,low,high))>=left-sq(nearX))continue;
                V q{x,y,z00-p.z},r{x+step,y+step,z11-p.z};
                facet(q,{x+step,y,z10-p.z},r);facet(q,r,{x,y+step,z01-p.z});
            }
        }
    }
    if(gap>margin&&best>=sq(margin))return margin+.001;
    double result=std::copysign(sqrt(best),gap);
    normal=best<1.e-14?unit(V{-da,-db,step}):point/(-result);
    return result;
}
}

#include "lanefloor.hpp"
#include <mutex>
namespace pg::builder {
std::shared_ptr<const Site::Relief> floorMesh(Track track){
    if(!track.enabled||!track.valid()||track.ceiling()==0.)return {};
    // A loose cap tapers at the boundary with an uncoated half. Its
    // material assignment is part of the mesh cache key.
    for(auto& b:track.bays)if(!b.cover)b.left=b.right=0;
    struct Record {Track surface;std::shared_ptr<const Site::Relief> mesh;};
    static std::array<Record,3> cache;
    static std::mutex guard;
    static size_t first=0;
    {
        std::lock_guard lock(guard);
        for(auto& v:cache)if(v.surface==track)return v.mesh;
    }
    Road shape;shape.track=track;
    Profile span{Feature::Bar,begin,center,end-begin,2*half,track.ceiling()};
    auto fresh=std::make_shared<const Site::Relief>(site(),span,&shape);
    std::lock_guard lock(guard);
    for(auto& v:cache)if(v.surface==track)return v.mesh;
    cache[first]={track,fresh};first=(first+1)%cache.size();
    return fresh;
}
} // namespace pg::builder
