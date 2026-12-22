#include "mesh.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace pg;
using namespace pg::art;
namespace fs=std::filesystem;
namespace {
void require(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
bool equal(const F3& a,const F3& b){return a.x==b.x&&a.y==b.y&&a.z==b.z;}
bool same(const Vertex& a,const Vertex& b){
    return equal(a.p,b.p)&&equal(a.n,b.n)&&a.color==b.color&&a.kind==b.kind&&a.u==b.u&&a.v==b.v;
}
struct Strip {
    std::vector<uint64_t> forward,reverse;
    long double surface=0;
    void read(const Mesh& mesh,unsigned a,unsigned b,unsigned c){
        for(auto [i,j]:{std::pair{a,b},std::pair{b,c},std::pair{c,a}}){
            const auto code=(uint64_t(std::min(i,j))<<32)|std::max(i,j);
            (i<j?forward:reverse).push_back(code);
        }
        auto p=[&](unsigned i){return V(mesh.vertices[i].p);};
        auto n=cross(p(b)-p(a),p(c)-p(a));
        require(n.z>0,"Backwards or empty triangle");
        surface+=.5*norm(n);
    }
    void cancel(){
        std::sort(forward.begin(),forward.end());
        std::sort(reverse.begin(),reverse.end());
        require(std::adjacent_find(forward.begin(),forward.end())==forward.end()&&
                std::adjacent_find(reverse.begin(),reverse.end())==reverse.end(),"Overlapping edge");
        std::vector<uint64_t> a,b;
        std::set_difference(forward.begin(),forward.end(),reverse.begin(),reverse.end(),std::back_inserter(a));
        std::set_difference(reverse.begin(),reverse.end(),forward.begin(),forward.end(),std::back_inserter(b));
        a.swap(forward);b.swap(reverse);
    }
};
}
int main(int argc,char** argv){
    try{
        World raw,compact;
        ground(raw,false);
        ground(compact);
        require(raw.chunks.size()==compact.chunks.size(),"Different sectors");
        auto& m=raw.mesh;
        auto& n=compact.mesh;
        auto& pts=m.vertices;
        std::vector<uint32_t> back;
        uint32_t j=0;
        for(auto& v:n.vertices){
            while(j<pts.size()&&!same(pts[j],v))j++;
            require(j<pts.size(),"New vertex");
            back.push_back(j++);
        }
        // Every old quad supplies adjacent row indices. For altered triangles,
        // verify the plane and unnormalized normal vary only along y throughout
        // all the covered columns, not just at a sparse set of sample points.
        std::vector<uint32_t> above(pts.size()),below(pts.size());
        for(size_t i=0;i<m.indices.size();i+=6){
            auto& at=m.indices;
            auto a=at[i],b=at[i+1],c=at[i+2],d=at[i+5];
            require(a==at[i+3]&&c==at[i+4],"Quad order");
            above[a]=d;above[b]=c;below[c]=b;below[d]=a;
        }
        size_t changed=0,spans=0,identical=0,edges=0;
        double worst=0.;
        for(size_t i=0;i<raw.chunks.size();i++){
            auto& a=raw.chunks[i];auto& b=compact.chunks[i];
            require(a.count>=b.count&&a.group==b.group&&norm(a.center-b.center)==0&&a.radius==b.radius,"Sector bounds changed");
            if(a.count==b.count){
                for(auto k=0u;k<a.count;k++)
                    require(m.indices[a.index+k]==back[n.indices[b.index+k]],"Sector reordering");
                identical+=a.count/3;continue;
            }
            changed++;
            Strip before,after;
            for(uint32_t k=a.index;k<a.index+a.count;k+=3)
                before.read(m,m.indices[k],m.indices[k+1],m.indices[k+2]);
            for(uint32_t k=b.index;k<b.index+b.count;k+=3){
                uint32_t u=back[n.indices[k]],v=back[n.indices[k+1]],w=back[n.indices[k+2]];
                after.read(m,u,v,w);
                if((v==u+1&&above[v]==w)||(w==above[u]&&v==above[u+1])){identical++;continue;}
                bool bottom=v<w;
                auto first=std::min(u,below[w]);
                auto last=bottom?std::max(v,below[w]):std::max(u,below[v]);
                require(last>first&&last<pts.size()&&above[first],"Broken row");
                auto level=[&](uint32_t x,uint32_t y){
                    return pts[x].p.y==pts[y].p.y&&pts[x].p.z==pts[y].p.z&&equal(pts[x].n,pts[y].n);
                };
                for(uint32_t x=first;x<=last;x++){
                    auto top=above[x];
                    require(top==above[first]+(x-first)&&below[top]==x&&pts[top].p.x==pts[x].p.x,"Skewed row");
                    require(level(first,x)&&level(above[first],top),"Surface or normal changed");
                    spans++;
                }
            }
            before.cancel();after.cancel();
            require(before.forward==after.forward&&before.reverse==after.reverse,"Crack at border");
            edges+=after.forward.size()+after.reverse.size();
            worst=max(worst,double(std::abs(before.surface-after.surface)));
            require(worst<.000001,"Area changed");
        }
        require(m.indices.size()>n.indices.size()*1.20&&changed&&spans,"Empty test or regression");
        fs::path dir=argc>1?argv[1]:"runs/strips";fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<"# Terrain geometry\n\n"
             "This compares the final Metal vertex positions and normals on the static proving ground. The editable lane has its own mesh. "
             "All physics and tire contact shapes are built separately.\n\n"
             "| Measure | Regular grid | Shared strips |\n|---|---:|---:|\n"
             "| Vertices | "<<m.vertices.size()<<" | "<<n.vertices.size()<<" |\n"
             "| Triangles | "<<m.indices.size()/3<<" | "<<n.indices.size()/3<<" |\n\n"
             "Across "<<raw.chunks.size()<<" sectors, "<<changed<<" used fewer triangles. "
             "Bounds and group identities matched in every sector. "<<identical<<" triangles retained all three original vertices. "
             "For the others, "<<spans<<" pairs of original grid points verified that height and interpolated normal vary only across rows. "
             "All "<<edges<<" directed boundary edges on altered sectors matched exactly after shared edges cancelled. "
             "The largest sector area difference was "<<worst<<" square metres.\n";
        std::cout<<changed<<" sectors, "<<identical<<" unchanged triangles, "<<edges<<" edges, "<<worst<<" sqm\n";
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
