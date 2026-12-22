#include "custom.hpp"
#include "site.hpp"
namespace pg::art {
std::vector<Impression> impressions(const soil::Tile& layer){
    using namespace soil;
    std::vector<Impression> map((cols+1)*(rows+1));
    // Fit a centerline to the positive part of the displacement, even
    // for a curved pass. Suppress the small tread detail on a crossing,
    // a spinning tire in a round hole or any other ambiguous footprint.
    for(int j=0;j<=rows;j++)for(int i=0;i<=cols;i++){
        auto& dst=map[j*(cols+1)+i];
        dst[1]=float(layer.get(i,j)*quantum);
        if(!layer.get(i,j)&&!layer.get(i-1,j)&&!layer.get(i+1,j)&&!layer.get(i,j-1)&&!layer.get(i,j+1))continue;
        float w=0.,x=0.,y=0.,xx=0.,yy=0.,xy=0.;
        for(int py=-2;py<=2;py++)for(int px=-2;px<=2;px++){
            int q=layer.get(i+px,j+py);
            if(q<=0)continue;
            float v=float(q)*(1.f-.0625f*(px*px+py*py));
            w+=v;
            x+=px*v;y+=py*v;xx+=px*px*v;yy+=py*py*v;xy+=px*py*v;
        }
        if(w<1.f)continue;
        x/=w;y/=w;xx=xx/w-x*x;yy=yy/w-y*y;xy=xy/w-x*y;
        float radius=std::sqrt((xx-yy)*(xx-yy)+4.f*xy*xy);
        if(radius<1.e-5f)continue;
        float tx=std::sqrt(std::clamp(.5f+.5f*(xx-yy)/radius,0.f,1.f));
        float ty=std::copysign(std::sqrt(max(0.f,1.f-tx*tx)),xy);
        if(ty<-.707107f){ty=-ty;tx=-tx;}
        float clarity=float(smooth(.16,.67,radius/(xx+yy+1.e-5f)));
        dst[0]=(x*ty-y*tx)*float(pitch);
        dst[2]=tx*clarity;
        dst[3]=ty*clarity;
    }
    return map;
}
void appendBay(BayMesh& dst,const builder::Bay& bay,int index,const soil::Tile* bed){
    using S=builder::Shape;
    if(!bay.valid()||(bay.shape==S::Flat&&!bay.cover)||bay.shape==S::Kick||bay.shape==S::Rollers)return;
    const auto kind=bay.shape;
    // Keep fine sampling where the height changes. A washboard has
    // short waves longitudinally but its middle is a straight extrusion.
    int level=abs(int(bay.level));
    bool tray=kind==S::Bed||kind==S::Firm||bay.cover;
    const int nx=tray?soil::cols:(kind==S::Roll||kind==S::Bank?8:
                  kind==S::Wash||kind==S::Rock||kind==S::Step||kind==S::Diagonal?32:16)*int(builder::length);
    const int ny=tray?soil::rows:kind==S::Rock&&level>=7?384:
                 kind==S::Rock||kind==S::Ruts||kind==S::Diagonal||kind==S::OneSide?256:128;
    const bool constant=kind==S::Roll||kind==S::Launch||kind==S::SpeedBumps||kind==S::Wash||kind==S::Step;
    const double edge=max(.44,bay.peak()*1.35);
    const double source=builder::begin+index*builder::length;
    auto first=uint32_t(dst.vertices.size());
    std::vector<double> across;
    for(int j=0;j<=ny;++j){
        double y=builder::half*(2.*j/ny-1.);
        if(!tray&&constant&&abs(y)<builder::half-edge-.09)continue;
        // Add one row inside each short shoulder interval. On a
        // crossfall also land exactly on both breaks in the slope.
        if(j&&ny==128&&abs(y)>builder::half-edge-.09)
            across.push_back(y-builder::half/ny);
        across.push_back(y);
    }
    if(!tray&&kind==S::Bank){
        across.push_back(2.35);across.push_back(-2.35);
        std::sort(across.begin(),across.end());
    }
    const int rows=int(across.size()),stride=nx+1;
    dst.vertices.reserve(dst.vertices.size()+size_t(rows)*stride);
    dst.indices.reserve(dst.indices.size()+size_t(rows-1)*nx*6);
    for(int j=0;j<rows;++j){
        double y=across[j];
        for(int i=0;i<=nx;i++){
            double x=builder::length*i/nx;
            double z=bed&&bay.yields()?bed->vertex(bay,i,j):bay.rise(x,y);
            dst.vertices.push_back({V{x+source,y+builder::center,z},Z});
        }
    }
    for(int j=0;j<rows;++j)for(int i=0;i<=nx;++i){
        uint32_t src=first+j*stride+i;
        auto& v=dst.vertices[src];
        double dx=double(dst.vertices[src-(i>0)].p.z)-dst.vertices[src+(i<nx)].p.z;
        double dy=double(dst.vertices[src-(j>0?stride:0)].p.z)-dst.vertices[src+(j+1<rows?stride:0)].p.z;
        double width=across[min(rows-1,j+1)]-across[max(0,j-1)];
        if(!tray&&constant&&abs(across[j])<=builder::half-edge)dy=0.;
        auto n=unit({i==0||i==nx?0.:dx*nx/(2.*builder::length),j==0||j+1==rows?0.:dy/width,1.});
        v.n=n;
        if(i==nx||j+1==rows)continue;
        if(!v.p.z&&!dst.vertices[src+1].p.z&&!dst.vertices[src+stride].p.z&&!dst.vertices[src+stride+1].p.z)continue;
        uint32_t upper=src+stride;
        dst.indices.insert(dst.indices.end(),{src,src+1,upper+1,src,upper+1,upper});
    }
}
} // namespace pg::art
