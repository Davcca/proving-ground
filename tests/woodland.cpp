#include "woodland.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace pg;
using namespace pg::art;
using namespace pg::art::woodland;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/forest";
        fs::create_directories(dir);
        std::ofstream f(dir/"report.md");
        std::array<Mesh,species+1> forms;
        for(int i=0;i<=species;++i)forms[i]=model(i);
        auto image=atlas(forms);
        require(image.size()==atlasSize*atlasSize,"Atlas extent");
        std::array<size_t,species> count{};
        Forest forest;
        auto& current=site();
        f<<"# Woodland\n\nThe renderer builds a stand from the active contact survey. Each row checks the distance between the visible trunk and its cylinder through the bottom 2.15 m. The numbers include the corners and the middle of every facet.\n\n";
        f<<"| Survey | Trees | Stand bounds | Largest mismatch, mm |\n|---|---:|---:|---:|\n";
        f<<std::fixed<<std::setprecision(3);
        auto check=[&](const char* name,const Site& map){
            forest.read(map);
            require(forest.site==&map&&forest.plants.size()==map.trees.size(),"Wrong forest size");
            size_t index=0;
            double error=0.;
            for(auto& region:forest.stands){
                require(region.first==index&&region.end<=forest.plants.size(),"Stand range");
                while(index<region.end){
                    auto& t=map.trees.at(index);
                    auto& trunk=map.objects.at(t.object);
                    auto& plant=forest.plants.at(index++);
                    auto h=t.height;
                    require(plant.at==t.p&&trunk.kind==Solid::Trunk&&plant.form==unsigned(t.variety),"Plant placement");
                    require(abs(plant.radius-trunk.half.x)<1.e-6&&gap(plant.at,trunk.center)<.00001,"Trunk center");
                    if(&map==&current)++count[plant.form];
                    double r=halfSpan*h*plant.width;
                    auto b=t.p-region.center;
                    require(abs(b.x)+r<=region.extent.x+.001&&abs(b.y)+r<=region.extent.y+.001&&
                            t.p.z-.85>=region.center.z-region.extent.z-.001&&
                            t.p.z+h*atlasHeight<=region.center.z+region.extent.z+.001,"Stand culls a tree");
                    auto& mesh=forms[plant.form];
                    int n=0;
                    V last{};
                    for(auto& vertex:mesh.vertices){
                        if(vertex.joints==Branch)break;
                        V p=plant.vertex(vertex);
                        if(vertex.joints==Shoulder){
                            require(abs(p.z-t.p.z-2.15)<1.e-7,"Changed trunk section");
                            error=max(error,abs(gap(p,t.p)-t.radius));
                            if(n)error=max(error,abs(gap((p+last)*.5,t.p)-t.radius));
                            last=p;++n;
                        }
                    }
                    require(n==15,"Incomplete trunk");
                }
            }
            require(error<.006&&index==map.trees.size(),"Contact profile does not match");
            f<<"| "<<name<<" | "<<index<<" | "<<forest.stands.size()<<" | "<<1000.*error<<" |\n";
        };
        check("North Pass",current);
        check("Before the gate",fencedSite());
        check("Apron",apronSite());
        check("Initial",originalSite());
        f<<"\nOn the near models, small cutout sprays are fixed to branches in three dimensions. At distance each tree uses three crossed portraits projected from the same model. Branch tips, leaves and needles are visual. The trunk determines solid contact.\n\n"
          <<"| Shape | Count | Near triangles | Maximum radius / height | Top / height | Portrait coverage |\n|---|---:|---:|---:|---:|---:|\n";
        for(int i=0;i<species;++i){
            auto& m=forms[i];
            require(m.indices.size()%3==0&&!m.indices.empty(),"Triangle count");
            double span=0.,h=0.;
            for(auto& v:m.vertices){
                V p=v.p;
                require(norm2(v.n)>.75&&norm2(v.n)<1.25&&norm2(p)<1.5,"Damaged vertex");
                span=max(span,norm(p.flat()));h=max(h,p.z);
                if(int(v.kind)==Foliage)require(v.u>=.001&&v.u<=.999&&v.v>.751&&v.v<.999,"Sprite outside the atlas");
            }
            int ink=0;
            for(int y=0;y<portraitH;y++)for(int x=0;x<cell;x++){
                int k=(i/4*portraitH+y)*atlasSize+i%4*cell+x;
                if(image[k]>>24)ink++;
            }
            double coverage=100.*ink/(portraitH*cell);
            std::cerr<<i<<" span "<<span<<" height "<<h<<" coverage "<<coverage<<"\n";
            require(span<=halfSpan&&h<=atlasHeight&&h>.8&&coverage>5.&&coverage<82.,"Crown exceeds the atlas or is empty");
            f<<"| "<<(i<4?"Spruce ":"Broadleaf ")<<i%4+1<<" | "<<count[i]<<" | "<<m.indices.size()/3<<" | "
             <<span<<" | "<<h<<" | "<<coverage<<"% |\n";
        }
        f.close();require(bool(f),"Could not write woodland survey");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
