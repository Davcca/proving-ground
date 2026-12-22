// Optional offline pass for tools/highland.py. A cosine-weighted finite-range
// visibility field makes door reveals, wheel wells and cabin corners read in
// skylight. No painted shadows, sampled photography or runtime ray tracer.
#include "math.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <vector>
#include <thread>
#include <iostream>
#include <fstream>
#include <string>
#include <stdexcept>
#include <cstring>

namespace {
using namespace pg;
struct Vertex {
    float x,y,z,nx,ny,nz,u,v;
    V pos()const{return {x,y,z};}
    V normal()const{return {nx,ny,nz};}
};
struct Tri {V a,u,v,center;};
struct Node {
    V lo{8,8,8},hi{-8,-8,-8};
    int left=0,right=0,first=0,last=0;
};
struct Tree{
    std::vector<Tri> tris;
    std::vector<Node> nodes;
    int build(int first,int last){
        int root=int(nodes.size());
        nodes.emplace_back();
        Node n;
        for(int i=first;i<last;i++){
            Tri& t=tris[i];
            for(V d:{t.a,t.a+t.u,t.a+t.v})for(int j=0;j<3;j++){
                n.lo[j]=std::min(n.lo[j],d[j]);n.hi[j]=std::max(n.hi[j],d[j]);
            }
        }
        V extent=n.hi-n.lo;
        int k=extent.y>extent.x?1:0;if(extent.z>extent[k])k=2;
        if(last-first<=6){n.first=first;n.last=last;}
        else{
            int mid=(first+last)/2;
            std::nth_element(tris.begin()+first,tris.begin()+mid,tris.begin()+last,
                             [k](const Tri& a,const Tri& b){return a.center[k]<b.center[k];});
            n.left=build(first,mid);
            n.right=build(mid,last);
        }
        nodes[root]=n;return root;
    }
    double cast(int i,V p,V ray,V inv,double limit)const{
        auto& n=nodes[i];
        double lo=0,hi=limit;
        for(int j=0;j<3;j++){
            double a=(n.lo[j]-p[j])*inv[j],b=(n.hi[j]-p[j])*inv[j];
            if(b<a)std::swap(a,b);
            hi=std::min(hi,b);lo=std::max(lo,a);
        }
        if(lo>hi)return limit;
        if(n.left){
            double t=cast(n.left,p,ray,inv,limit);
            return t<.001?t:cast(n.right,p,ray,inv,t);
        }
        for(int j=n.first;j<n.last;j++){
            auto& tri=tris[j];
            V h=cross(ray,tri.v),o=p-tri.a;
            double dotV=dot(tri.u,h);
            if(std::abs(dotV)<1.e-13)continue;
            double factor=1/dotV;
            double x=dot(h,o)*factor;if(x<0||x>1)continue;
            V b=cross(o,tri.u);
            double y=dot(b,ray)*factor;if(y<0||x+y>1)continue;
            double depth=dot(b,tri.v)*factor;
            if(depth>.00012&&depth<limit)limit=depth;
        }
        return limit;
    }
    static double reciprocal(double x){return 1./(std::abs(x)<1.e-12?1.e-12:x);}
    double visibility(V p,V n,const std::vector<V>& rays,double range)const{
        V x=unit(cross(std::abs(n.z)>.94?Y:Z,n)),y=cross(n,x);
        p+=n*.00126;
        double sum=0;
        for(V e:rays){
            V d=x*e.x+y*e.y+n*e.z;
            double t=cast(0,p,d,{reciprocal(d.x),reciprocal(d.y),reciprocal(d.z)},range);
            sum+=1-sq(1-t/range);
        }
        return sum/rays.size();
    }
};
struct Input {
    std::vector<Vertex> vv;
    std::streamoff at;
    bool cabin,active;
    int start;
};
void bake(std::string file,int samples){
    std::fstream f(file,std::ios::binary|std::ios::in|std::ios::out);
    f.exceptions(std::ios::badbit|std::ios::failbit);
    auto read=[&](void* data,size_t n){f.read(static_cast<char*>(data),n);};
    char magic[4];read(magic,4);uint32_t count=0;read(&count,4);
    if(memcmp(magic,"PGA2",4)||count>200)throw std::runtime_error("Expected PGA2");
    Tree tree;
    std::vector<Input> inputs;
    int nVertices=0;
    for(uint32_t i=0;i<count;i++){
        struct Section{char group[16],shader[16];uint32_t rgb,vertices,faces;} s;
        read(&s,sizeof(s));
        if(s.vertices>500000||s.faces>500000||s.group[15]||s.shader[15])throw std::runtime_error("Invalid mesh");
        std::string group(s.group),mat(s.shader);
        group=group.substr(0,group.find('_'));
        bool cabin=group!="shell"&&group!="fitting";
        bool active=group!="windows"&&group!="steering"&&mat!="Mirror"&&mat!="Display"&&mat!="BlackGlass";
        Input item{{},f.tellg(),cabin,active,nVertices};
        auto& vv=item.vv;vv.resize(s.vertices);
        read(vv.data(),vv.size()*sizeof(Vertex));
        std::vector<uint32_t> faces(3*s.faces);
        read(faces.data(),sizeof(uint32_t)*faces.size());
        if(group!="windows"&&group!="steering"&&mat!="BlackGlass"){
            for(size_t j=0;j<faces.size();j+=3){
                V a=vv.at(faces[j]).pos(),b=vv.at(faces[j+1]).pos(),c=vv.at(faces[j+2]).pos();
                tree.tris.push_back({a,b-a,c-a,(a+b+c)/3});
            }
        }
        if(active)nVertices+=int(s.vertices);
        inputs.push_back(std::move(item));
    }
    tree.build(0,int(tree.tris.size()));
    std::vector<V> rays;
    for(int j=0;j<samples;j++){
        double t=(j+.5)/samples,a=j*2.399963229728653;
        rays.push_back({sqrt(t)*cos(a),sqrt(t)*sin(a),sqrt(1-t)});
    }
    std::atomic<int> next{0};
    std::vector<std::thread> tasks;
    for(unsigned w=0;w<std::min(8u,std::max(1u,std::thread::hardware_concurrency()));w++)tasks.emplace_back([&]{
        while(true){
            auto first=next.fetch_add(128);if(first>=nVertices)break;
            for(auto& m:inputs){
                if(!m.active||first+128<=m.start||first>=m.start+int(m.vv.size()))continue;
                int end=std::min(first+128-m.start,int(m.vv.size()));
                for(int j=std::max(0,first-m.start);j<end;j++){
                    auto& v=m.vv[j];
                    v.u=tree.visibility(v.pos(),v.normal(),rays,m.cabin?.31:.24);
                    v.v=-1; // distinguishes visibility data from normal UVs
                }
            }
        }
    });
    for(auto& t:tasks)t.join();
    for(auto& m:inputs)if(m.active){
        f.seekp(m.at);
        f.write(reinterpret_cast<const char*>(m.vv.data()),sizeof(Vertex)*m.vv.size());
    }
    std::cout<<nVertices<<" vertices, "<<samples<<" visibility rays per vertex\n";
}
}
int main(int argc,char** argv){
    if(argc<2){std::cerr<<"Usage: bake scene.pgmesh [rays]\n";return 1;}
    bake(argv[1],argc>2?std::max(1,atoi(argv[2])):96);
}

