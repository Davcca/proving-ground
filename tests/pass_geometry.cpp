#include "mesh.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <unordered_map>

using namespace pg;
using namespace pg::art;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
using Road=alpine::Pass;
constexpr double knot=25./64.;
uint32_t key(V p){
    auto coord=[](double s){return uint32_t(std::lround(s/knot)+8192);};
    return (coord(p.x)<<16)|coord(p.y);
}
V coordinates(uint32_t key){
    return {(int(key>>16)-8192)*knot,(int(key&65535)-8192)*knot};
}
double orient(V a,V b){return a.x*b.y-a.y*b.x;}
struct Hit {
    double z,d,w,closest,cover,along;
    bool paved()const{return closest<.76&&abs(d)<=w;}
};
double red(const Vertex& a){return (a.color&255)/255.;}
double green(const Vertex& a){return (a.color>>8&255)/255.;}
double blue(const Vertex& a){return (a.color>>16&255)/255.;}

struct SurveyMesh {
    // Include the coarse outer ring as well as the road survey. The
    // western columns lie just outside the original -400 m edge.
    static constexpr int n=256,rows=352;
    const Mesh& m;
    std::vector<std::vector<uint32_t>> cells;
    size_t faces=0,interior=0,perimeter=0;
    int index(V p){
        int i=int(floor((p.x+800.)/12.5)),j=int(floor((p.y+400.)/12.5));
        return i>=0&&i<n&&j>=0&&j<rows?j*n+i:-1;
    }
    const Vertex& point(uint32_t t)const{return m.vertices[m.indices[t]];}
    SurveyMesh(const World& world,int level,bool old=false):m(world.mesh),cells(n*rows){
        std::unordered_map<uint32_t,float> height;
        height.reserve(m.vertices.size());
        std::vector<uint64_t> arcs;
        arcs.reserve(m.indices.size());
        auto node=[&](V p){
            auto id=key(p);
            auto it=height.emplace(id,p.z);
            if(it.second)require(gap(coordinates(id),p)<.00001,"Vertex outside survey lattice");
            else require(abs(it.first->second-p.z)<.0001,"Elevation crack on shared boundary");
            return id;
        };
        auto edge=[&](uint32_t a,uint32_t b){
            arcs.push_back(uint64_t(min(a,b))<<32|max(a,b));
        };
        for(auto& sector:world.chunks){
            if((sector.revision&&((sector.revision<0)!=old))||(sector.group!=4&&sector.group!=passRoad&&sector.group!=passDistant))continue;
            int choice=level==2?(int(std::floor(sector.center.x/100.))+int(std::floor(sector.center.y/100.)))&1:level;
            if(sector.group==(choice?passRoad:passDistant))continue;
            for(uint32_t t=sector.index;t<sector.index+sector.count;t+=3){
                V a=point(t).p,b=point(t+1).p,c=point(t+2).p;
                require(point(t).kind==float(Hill),"Non-terrain in alpine surface");
                require(orient(b-a,c-a)>0.,"Zero area or inverted terrain face");
                require(norm(a-sector.center)<=sector.radius,"Clipped sector");
                auto u=node(a),v=node(b),w=node(c);
                edge(u,v);edge(v,w);edge(w,u);
                auto cell=index((a+b+c)/3.);
                if(cell>=0)cells[cell].push_back(t);
                faces++;
            }
        }
        // Every interior edge must occur exactly twice including at the
        // join to the outer ring. The infield is a separate, level mesh.
        std::sort(arcs.begin(),arcs.end());
        for(size_t i=0;i<arcs.size();){
            size_t j=i+1;
            while(j<arcs.size()&&arcs[j]==arcs[i])++j;
            if(j==i+1){
                auto a=coordinates(uint32_t(arcs[i]>>32)),b=coordinates(uint32_t(arcs[i]));
                auto edge=[](V a,V b,double x0,double x1,double y0,double y1){
                    return (a.y==b.y&&(a.y==y0||a.y==y1)&&min(a.x,b.x)>=x0&&max(a.x,b.x)<=x1)||
                           (a.x==b.x&&(a.x==x0||a.x==x1)&&min(a.y,b.y)>=y0&&max(a.y,b.y)<=y1);
                };
                if(!(edge(a,b,-2800.,4800.,-2800.,6400.)||edge(a,b,0.,2000.,0.,1200.))){
                    std::cerr<<a.x<<","<<a.y<<" to "<<b.x<<","<<b.y<<"\n";
                    throw std::runtime_error("Unmatched edge inside a terrain tile");
                }
                perimeter++;
            }else{
                require(j==i+2,"Overlapping terrain faces");
                interior++;
            }
            i=j;
        }
    }
    Hit cast(V pt){
        for(uint32_t t:cells.at(index(pt))){
            auto& a=point(t);auto& b=point(t+1);auto& c=point(t+2);
            V e=V(b.p)-V(a.p),f=V(c.p)-V(a.p),g=pt-V(a.p);
            double det=orient(e,f);
            double v=orient(g,f)/det,w=orient(e,g)/det,u=1.-v-w;
            if(min(u,min(v,w))< -1.e-7)continue;
            auto at=[&](auto field){return field(a)*u+field(b)*v+field(c)*w;};
            return {a.p.z+v*e.z+w*f.z,a.v*u+b.v*v+c.v*w,alpine::width+11.5*at(green),at(red),at(blue),a.u*u+b.u*v+c.u*w};
        }
        throw std::runtime_error("Ray through a gap in surveyed surface at "+std::to_string(pt.x)+", "+std::to_string(pt.y));
    }
};

struct Survey {
    double zRoad=0.,worst=0.,offset=0.,chain=0.,high=0.;
    size_t trailCount=0;
    double lowTree=1.e6,lowBase=1.e6,lowSign=1.e6,lowRail=1.e6;
    size_t rays=0;
    int tree=0;
};
Survey compare(const World& world,int level,std::ostream& out){
    SurveyMesh sheet(world,level);
    const auto& road=alpine::pass();
    double zWorst=0.,dWorst=0.,z2=0.,at=0.,widthError=0.;
    size_t count=0,labels=0,misses=0;
    for(double s=60.;s<road.length()-.5;s+=.5){
        auto a=road.at(s);
        auto width=road.halfWidth(s);
        auto side=left(a.dir);
        for(double d:{-4.5,-3.6,-2.5,-1.,0.,1.,2.5,3.6,4.5}){
            auto p=a.at+side*d;
            auto hit=sheet.cast(p);
            double diff=abs(hit.z-road.ground(p.x,p.y));
            if(diff>zWorst){zWorst=diff;at=s;}
            dWorst=max(dWorst,abs(hit.d-d));
            z2+=diff*diff;
            if(abs(d)<4.)require(hit.paved(),"Exposed hillside inside driving lane");
            count++;
        }
        for(double hand:{-1.,1.}){
            auto edge=sheet.cast(a.at+side*(width*hand));
            widthError=max(widthError,abs(abs(edge.d)-edge.w));
            for(double gap:{.55,3.,5.,9.}){
                V off=a.at+side*((width+gap)*hand);
                auto hit=sheet.cast(off);
                if(gap>1.)require(!hit.paved(),"Phantom pavement on the verge");
                if(gap<2.||s<100.)continue;
                Surface model=road.surface(off.x,off.y);
                auto visual=hit.cover>=.75?Surface::Snow:hit.cover>=.25?Surface::Rock:Surface::Grass;
                ++labels;misses+=int(model!=visual);
            }
        }
    }
    out<<"| "<<(level==0?"Near":level==1?"Distant":"Alternating")<<" | "<<sheet.faces<<" | "
        <<sheet.interior<<" | "<<count<<" | "<<sqrt(z2/count)*1000.<<" | "<<zWorst*1000.
        <<" | "<<at<<" | "<<dWorst*1000.<<" | "<<widthError*1000.<<" | "<<100.*(1.-double(misses)/labels)<<"% |\n";
    out.flush();
    require(sheet.interior>500000&&sheet.perimeter>500,"Missing terrain sectors");
    require(zWorst<(level?.075:.010)&&sqrt(z2/count)<(level?.020:.0020),"Elevation error");
    require(dWorst<(level?.29:.027)&&widthError<(level?.29:.03),"Paint error");
    require(double(misses)/labels<(level?.01:.0015),"Substrate material error");
    Survey survey;
    const auto& trail=timber::road();
    for(double s=44.;s<trail.length()-.5;s+=.53){
        auto a=trail.at(s);
        for(double d:{-3.45,-2.36,-1.34,-.823,0.,.823,1.34,2.36,3.45}){
            auto p=a.at+left(a.dir)*d;
            auto hit=sheet.cast(p);
            double diff=abs(hit.z-road.ground(p.x,p.y));
            survey.zRoad+=sq(diff);
            if(diff>survey.worst){survey.worst=diff;survey.high=s;}
            survey.offset=max(survey.offset,abs(hit.d-d));
            survey.chain=max(survey.chain,abs(-hit.along-1.-s));
            ++survey.trailCount;
        }
    }
    for(auto& tree:site().trees){
        if(!beyond(tree.p))continue;
        for(int i=0;i<8;i++){
            V p=tree.p+heading(i*pi/4.)*tree.radius;
            if(!beyond(p))continue;
            double depth=sheet.cast(p).z-tree.p.z+.85;
            if(depth<survey.lowTree){survey.lowTree=depth;survey.tree=tree.object;}
            ++survey.rays;
        }
    }
    for(auto& tower:site().turbines){
        auto& o=site().objects.at(tower.object);
        for(int i=0;i<360;i++){
            V p=tower.base+heading(i*deg)*tower.radius();
            survey.lowBase=min(survey.lowBase,sheet.cast(p).z-o.center.z+o.half.z);
            ++survey.rays;
        }
    }
    for(auto& prop:site().structures)if(prop.type==Furnishing::Board&&prop.first>=int(site().passFirst)){
        for(int id:{prop.first+2,prop.first+4}){
            const auto& base=site().objects.at(id);
            for(int x:{-1,0,1})for(int y:{-1,0,1}){
                V p=base.center+V{x*base.half.x,y*base.half.y,-base.half.z};
                // The first entrance sign stands on the separate,
                // level apron inside the north fence.
                if(!beyond(p)){
                    require(site().height(p.x,p.y)==0.&&p.z<0.,"Entrance sign");
                    continue;
                }
                survey.lowSign=min(survey.lowSign,sheet.cast(p).z-p.z);
                ++survey.rays;
            }
        }
    }
    for(size_t id=site().passFirst;id<site().objects.size();id++){
        auto& rail=site().objects[id];
        if(rail.kind!=Solid::Rail&&rail.kind!=Solid::Bollard)continue;
        for(int x:{-1,0,1})for(int y:{-1,1}){
            V p=rail.center+rail.rotation()*V{x*rail.half.x,y*rail.half.y,-rail.half.z};
            survey.lowRail=min(survey.lowRail,sheet.cast(p).z-p.z);
            ++survey.rays;
        }
    }
    return survey;
}
}
int main(int argc,char** argv){
    try{
        fs::path dir=argc>1?argv[1]:"results/pass-geometry";
        fs::create_directories(dir);
        std::ofstream out(dir/"report.md");
        out<<std::fixed<<std::setprecision(3);
        out<<"# Mountain mesh and contact surface\n\n"
           <<"Three triangle selections include the outer ridges. Each interior edge must occur twice, with matching heights. "
           <<"Vertical rays every half metre compare nine positions across the driving surface to the bicubic tire sheet. "
           <<"Paint error measures the median line between pavement and gravel, including the widened turnaround. "
           <<"The final column compares the interpolated terrain signal with the tire material three, five and nine metres past each edge, before visual texture and seasonal overlays.\n\n"
           <<"| Tile selection | Faces | Joined edges | Rays | Height RMS mm | Max mm | At m | Lateral mm | Edge mm | Material agreement |\n"
           <<"|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n";
        World terrain;
        mountain(terrain);
        Survey samples[3];
        for(int i=0;i<3;++i)samples[i]=compare(terrain,i,out);
        out<<"\nTimber Run. Signed chainage is decoded in metres. Elevation compares the actual drivable terrain, including the two tire channels, against the drawn triangles.\n\n"
           <<"| Tile selection | Rays | Height RMS mm | Max mm | At m | Lateral mm | Chainage mm |\n|---|---:|---:|---:|---:|---:|---:|\n";
        for(int i=0;i<3;i++){
            auto& s=samples[i];
            out<<"| "<<(i==0?"Near":i==1?"Distant":"Alternating")<<" | "<<s.trailCount<<" | "
               <<sqrt(s.zRoad/s.trailCount)*1000.<<" | "<<s.worst*1000.<<" | "<<s.high<<" | "
               <<s.offset*1000.<<" | "<<s.chain*1000.<<" |\n";
            require(s.trailCount>90000&&s.worst<(i?.13:.018)&&sqrt(s.zRoad/s.trailCount)<(i?.013:.002)
                    &&s.chain<(i?.16:.014)&&s.offset<(i?.04:.008),"Timber Run mesh diverged from its contact surface");
        }
        out.flush();
        out<<"\nMinimum depth below rendered terrain, measured around trunks, towers, signs and barriers. "
           <<"The outer hills and all three tile selections all use the same physical placements.\n\n"
           <<"| Tile selection | Rays | Tree ID | Root mm | Tower mm | Sign mm | Barrier mm |\n|---|---:|---:|---:|---:|---:|---:|\n";
        for(int i=0;i<3;i++){
            auto& s=samples[i];
            out<<"| "<<(i==0?"Near":i==1?"Distant":"Alternating")<<" | "<<s.rays<<" | "<<s.tree
               <<" | "<<1000.*s.lowTree<<" | "<<1000.*s.lowBase<<" | "<<1000.*s.lowSign<<" | "<<1000.*s.lowRail<<" |\n";
        }
        out.flush();
        for(auto& s:samples)require(s.lowTree>0.&&s.lowBase>0.&&s.lowSign>0.&&s.lowRail>0.,"Floating trunk or foundation");
        // Archived runs still carry the uncut hillside through this region.
        SurveyMesh original(terrain,0,true);
        size_t early=0;double worst=0.,rms=0.,changed=0.;
        auto& road=alpine::pass();
        for(double s=45.;s<timber::road().length();s+=.53){
            auto p=timber::road().at(s).at;
            auto hit=original.cast(p);
            double diff=abs(hit.z-road.ground(p.x,p.y,false));
            changed=max(changed,abs(hit.z-road.ground(p.x,p.y,true)));
            worst=max(worst,diff);rms+=sq(diff);
            require(hit.along>-.001,"Gravel stage leaked into an older replay");
            ++early;
        }
        out<<"\nBefore the fork. "<<early<<" rays against the original hillside, RMS "<<sqrt(rms/early)*1000.
           <<" mm, maximum "<<worst*1000.<<" mm. Largest elevation difference from the new trail "<<changed<<" m.\n";
        out.flush();
        require(changed>4.&&worst<.3&&sqrt(rms/early)<.075,"Previous hillside changed");
        out.close();require(bool(out),"No geometry report");
        return 0;
    }catch(std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
