#include "mesh.hpp"
#include "structure.hpp"
#include <cassert>
namespace pg::art {
RGB tint(RGB a,double f){
    RGB result=0;
    for(int k:{0,8,16})result|=uint32_t(clamp(double((a>>k)&255)*f,0.,255.))<<k;
    return result;
}
RGB colorMix(RGB a,RGB b,double t){
    RGB result=0;
    for(int k:{0,8,16})result|=uint32_t(mix((a>>k)&255,(b>>k)&255,sat(t)))<<k;
    return result;
}
V cubic(V a,V b,V c,V d,double t){
    return b+.5*t*(c-a+t*(2.*a-5.*b+4.*c-d+t*(3.*(b-c)+d-a)));
}
std::vector<V> spline(std::initializer_list<V> points,int steps){
    std::vector<V> result;
    auto p=[&](int i){return points.begin()[clamp(i,0,int(points.size())-1)];};
    for(int k=0;k<int(points.size())-1;k++)for(int j=0;j<steps;j++)
        result.push_back(cubic(p(k-1),p(k),p(k+1),p(k+2),double(j)/steps));
    result.push_back(p(int(points.size())-1));
    return result;
}
uint32_t Mesh::vertex(V p,V n,Paint color,double u,double v){
    uint32_t i=uint32_t(vertices.size());
    vertices.push_back({pose*p,pose.r*n,pack(color.rgb,alpha),float(color.kind),float(u),float(v)});
    return i;
}
void Mesh::tri(uint32_t a,uint32_t b,uint32_t c){indices.insert(indices.end(),{a,b,c});}
void Mesh::quad(uint32_t a,uint32_t b,uint32_t c,uint32_t d){tri(a,b,c);tri(a,c,d);}
void Mesh::triangle(V a,V b,V c,Paint m){
    V n=unit(cross(b-a,c-a),Z);auto k=vertex(a,n,m,0,0);vertex(b,n,m,1,0);vertex(c,n,m,1,1);
    tri(k,k+1,k+2);
}
void Mesh::face(V a,V b,V c,V d,Paint m,V n){
    if(norm2(n)<.1)n=unit(cross(b-d,c-a),Z);
    auto k=vertex(a,n,m,0,0);
    vertex(b,n,m,1,0);vertex(c,n,m,1,1);vertex(d,n,m,0,1);
    quad(k,k+1,k+2,k+3);
}
void Mesh::decal(V a,V b,V c,V d,Paint m,double u0,double v0,double u1,double v1){
    V n=unit(cross(b-a,d-a),X);
    auto k=vertex(a,n,m,u0,v0);vertex(b,n,m,u1,v0);vertex(c,n,m,u1,v1);vertex(d,n,m,u0,v1);
    quad(k,k+1,k+2,k+3);
}
void sign(Mesh& m,V center,V right,V down,Sign id,Kind kind,RGB tint){
    double i=int(id)%boardCols,j=int(id)/boardCols;
    V a=center-(right+down)*.5;
    m.decal(a,a+right,a+right+down,a+down,{tint,kind},(i+.005)/boardCols,(j+.007)/boardRows,(i+.995)/boardCols,(j+.993)/boardRows);
}
// Concrete and the steel fittings share the vehicle's collision box.
// On a tapering section the only relief is a small chamfer at the top.
// Side UVs are in metres, measured from the middle and the top of each
// pour. The high word stores the width in mm so joins can end cleanly.
void Mesh::precast(V center,V size,RGB shade,M rotation){
    V h=size*.5;
    const double bevel=min(.031,min(h.x,h.y)*.188);
    auto side=[&](V n,V span,double depth,double radius){
        int count=max(1,int(std::round(radius*2./3.)));
        double reach=radius/count;
        uint32_t width=uint32_t(std::round(2000.*reach))<<16;
        auto at=center+n*depth;
        V shoulder=at+rotation.c*(h.z-bevel);
        V cap=at-n*bevel+rotation.c*h.z;
        V foot=at-rotation.c*h.z;
        for(int j=0;j<count;j++){
            auto q=span*(reach*(2*j+1-count));
            auto u=span*reach;
            auto add=[&](V p,double x,double down){
                auto k=vertex(p+q,n,{shade,Precast},x,down);
                vertices[k].weights=width;
                return k;
            };
            auto start=add(foot-u,-reach,size.z);
            add(foot+u,reach,size.z);
            add(shoulder+u,reach,bevel);
            add(shoulder-u,-reach,bevel);
            quad(start,start+1,start+2,start+3);
        }
        V lo=span*radius,hi=span*(radius-bevel);
        face(shoulder-lo,shoulder+lo,cap+hi,cap-hi,{shade,Precast},unit(rotation.c+n));
    };
    for(int s:{1,-1}){
        side(rotation.b*s,-rotation.a*s,h.y,h.x);
        side(rotation.a*s,rotation.b*s,h.x,h.y);
        V at=center+rotation.c*(h.z*s);
        V u=rotation.a*(h.x-(s>0?bevel:0.));
        V v=rotation.b*(h.y-(s>0?bevel:0.));
        face(at-u-v,at+u-v,at+u+v,at-u+v,{shade,Precast},rotation.c*s);
    }
}
void Mesh::box(V center,V size,Paint m,M rotation){
    V w=rotation.a*size.x*.5,h=rotation.b*size.y*.5,d=rotation.c*size.z*.5;
    for(int s:{1,-1}){
        V c=center+w*s;
        face(c-h-d,c+h-d,c+h+d,c-h+d,m,rotation.a*s);
        c=center+h*s;
        face(c-w-d,c+w-d,c+w+d,c-w+d,m,rotation.b*s);
        c=center+d*s;
        face(c-w-h,c+w-h,c+w+h,c-w+h,m,rotation.c*s);
    }
}
void Mesh::bevel(V center,V size,double radius,Paint m,M rotation,int segments){
    V extent=size*.5;double r=min({radius,extent.x,extent.y,extent.z});
    if(r<=0){box(center,size,m,rotation);return;}
    int div=segments*2+1;
    auto coord=[&](double half,int i){
        if(i<=segments)return -half+r*double(i)/segments;
        return half-r*double(div-i)/segments;
    };
    for(int k=0;k<3;k++)for(int s:{-1,1})for(int j=0;j<=div;j++)for(int i=0;i<=div;i++){
        V p;p[k]=extent[k]*s;
        int a=(k+1)%3,b=(k+2)%3;
        p[a]=coord(extent[a],i);p[b]=coord(extent[b],j);
        V closest;
        for(int d=0;d<3;d++)closest[d]=clamp(p[d],r-extent[d],extent[d]-r);
        V n=unit(p-closest);
        auto v=vertex(center+rotation*(closest+r*n),rotation*n,m,double(i)/div,double(j)/div);
        if(i&&j)quad(v-div-2,v-div-1,v,v-1);
    }
}
void Mesh::ellipsoid(V c,V radii,Paint m,M R,int steps,int slices){
    for(int i=0;i<=slices;i++){
        double t=pi*(double(i)/slices-.5);
        for(int j=0;j<=steps;j++){
            double a=2*pi*j/steps;
            V d{cos(t)*cos(a),cos(t)*sin(a),sin(t)};
            V p={d.x*radii.x,d.y*radii.y,d.z*radii.z};
            V n=unit({d.x/radii.x,d.y/radii.y,d.z/radii.z});
            auto v=vertex(c+R*p,R*n,m,double(j)/steps,double(i)/slices);
            if(i&&j)quad(v-steps-2,v-steps-1,v,v-1);
        }
    }
}
namespace {
V rightOf(V axis){return unit(cross(abs(axis.z)>.94?Y:Z,axis));}
}
void Mesh::cylinder(V a,V b,double r,Paint m,int sides,double r2,bool caps){
    if(r2<0)r2=r;
    double h=norm(b-a);
    if(h<1e-8)return;
    V n=(b-a)/h,t=rightOf(n),s=cross(n,t);
    auto begin=uint32_t(vertices.size());
    for(int i=0;i<=sides;i++){
        double ang=i*2*pi/sides;V d=cos(ang)*t+sin(ang)*s;
        V normal=unit(d+n*((r-r2)/h));
        auto k=vertex(a+d*r,normal,m,double(i)/sides,0);vertex(b+d*r2,normal,m,double(i)/sides,1);
        if(i)quad(k-2,k,k+1,k-1);
    }
    if(!caps)return;
    for(int j=0;j<2;j++){
        V nn=n*(j?1.:-1.);
        auto c=vertex(j?b:a,nn,m,.5,.5);
        for(int i=0;i<=sides;i++){
            double ang=2*pi*i/sides;
            V p=j?b:a;
            V d=cos(ang)*t+sin(ang)*s;
            auto k=vertex(p+d*(j?r2:r),nn,m,.5+.5*cos(ang),.5+.5*sin(ang));
            if(i)tri(c,k-1,k);
        }
    }
    (void)begin;
}
void Mesh::line(const std::vector<V>& path,double radius,Paint m,int sides,bool closed){
    if(path.size()<2)return;
    int count=int(path.size());V t{};
    auto p=[&](int i){return path[closed?(i+count)%count:clamp(i,0,count-1)];};
    for(int j=0;j<count+int(closed);j++){
        V dir=unit(p(j+1)-p(j-1));
        t=j?unit(reject(t,dir),rightOf(dir)):rightOf(dir);
        V s=cross(dir,t);
        for(int i=0;i<sides;i++){
            double a=i*2*pi/sides;
            V n=t*cos(a)+s*sin(a);
            auto v=vertex(p(j)+n*radius,n,m,double(i)/sides,double(j)/count);
            if(j){
                auto next=i==sides-1?v+1-sides:v+1;
                quad(v-sides,next-sides,next,v);
            }
        }
    }
}
void Mesh::profile(V center,V axis,const std::vector<V>& contour,Paint m,int radial,double start,double end){
    V n=unit(axis),t=rightOf(n),u=cross(n,t);
    for(size_t j=0;j<contour.size();j++){
        auto p=contour[j];V tangent=unit(contour[min(j+1,contour.size()-1)]-contour[j?j-1:j]);
        for(int i=0;i<=radial;i++){
            double a=mix(start,end,double(i)/radial);
            V d=t*cos(a)+u*sin(a);
            V norm=unit(d*tangent.x-n*tangent.y);
            auto k=vertex(center+p.x*n+p.y*d,norm,m,double(i)/radial,double(j)/(contour.size()-1));
            if(i&&j)quad(k-radial-2,k-radial-1,k,k-1);
        }
    }
}
void Mesh::ring(V center,V axis,double radius,double tube,Paint m,int sides,int segments){
    std::vector<V> loop;
    for(int i=0;i<=segments;i++){
        double a=2*pi*i/segments;loop.push_back({tube*sin(a),radius+tube*cos(a)});
    }
    profile(center,axis,loop,m,sides);
}
void Mesh::patch(int w,int h,Paint mat,const std::function<V(double,double)>& surface){
    for(int j=0;j<=h;j++)for(int i=0;i<=w;i++){
        double x=double(i)/w,y=double(j)/h;
        V p=surface(x,y);
        V u=surface(min(1.,x+.0004),y)-surface(max(0.,x-.0004),y);
        V v=surface(x,min(1.,y+.0004))-surface(x,max(0.,y-.0004));
        auto k=vertex(p,unit(cross(u,v),Z),mat,x,y);
        if(i&&j)quad(k-w-2,k-w-1,k,k-1);
    }
}
void Mesh::bind(){
    auto& defs=structureDef();
    for(auto& v:vertices){
        V p=v.p;double d[4]={999,999,999,999};int best[4]={};
        for(size_t k=0;k<defs.size();k++){
            double d2=norm2(p-defs[k].p);
            if(defs[k].part==Part::Mirror&&abs(p.y)<.934)d2+=1;
            if(d2>=d[3])continue;
            int j=3;
            while(j>0&&d2<d[j-1]){d[j]=d[j-1];best[j]=best[j-1];--j;}
            best[j]=int(k);d[j]=d2;
        }
        double total=0;
        for(int j=0;j<4;j++){d[j]=1/sq(.038+d[j]);total+=d[j];}
        for(int j=0;j<4;j++){
            v.joints|=uint32_t(best[j])<<(8*j);
            v.weights|=uint32_t(255*d[j]/total+.5)<<(8*j);
        }
    }
}
void Mesh::append(const Mesh& other,Pose transform){
    auto start=uint32_t(vertices.size());
    for(auto v:other.vertices){v.p=transform*V(v.p);v.n=transform.r*V(v.n);vertices.push_back(v);}
    for(auto index:other.indices)indices.push_back(index+start);
}
void World::end(V center,double radius,int group){
    if(mark<mesh.indices.size()){
        chunks.push_back({center,radius,mark,uint32_t(mesh.indices.size()-mark),group});
        mark=uint32_t(mesh.indices.size());
    }
}
}
