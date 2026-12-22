#include "skin.hpp"
#include "bay.hpp"
#include "facet.hpp"
#include <unordered_map>
namespace pg::art {
namespace {
struct HashGrid {
    static constexpr int cols=29,rows=15,floors=11;
    std::array<std::vector<int>,cols*rows*floors> cells;
    int index(V p)const{
        int x=clamp(int((p.x+1.18)*5.35),1,cols-2);
        int y=clamp(int((p.y+1.32)*5.35),1,rows-2);
        int z=clamp(int((p.z+.22)*5.35),1,floors-2);
        return (z*rows+y)*cols+x;
    }
    HashGrid(){
        auto& d=frameDef();
        for(size_t i=0;i<d.patch.size();i++)cells[index(d.patch[i].at)].push_back(int(i));
    }
};
using ZN=Zone;
int pane(int group,V p){
    if(group==5)return int(Pane::Front)+1;
    if(group==6)return int(Pane::Roof)+1;
    if(group==7)return int(Pane::Rear)+1;
    if(group==8)return 1+int(p.y<0)+2*(p.x<1.074);
    return 0;
}
double bias(int tag,const PatchDef& d,V p,bool inside){
    const auto z=d.zone;const bool outer=isSkin(z);
    if(inside){
        if(!outer)return 0;
        if(abs(p.y)>.64&&p.z>.29&&p.z<1.06)return .008;
        if(glazing(z))return .26;
        return .057;
    }
    if(tag==1)return z==ZN::Hood?0:.22;
    if(tag==4)return z==ZN::Mirror?0:.18;
    if(tag==5)return z==ZN::Windscreen?0:.042;
    if(tag==6)return z==ZN::RoofGlass?0:.022;
    if(tag==7)return z==ZN::Backlight?0:.021;
    if(tag==8)return z==ZN::Glass?0:.015;
    if(tag==9)return z==ZN::Lamp?0:.021;
    if(tag==10)return z==ZN::TailLamp?0:.021;
    if(tag==12)return outer?.04:0;
    if(tag==18)return z==ZN::Cooling?0:outer?.186:.08;
    if(tag==19)return z==ZN::Tower||z==ZN::UpperRail||z==ZN::WheelHouse?0:outer?.081:.025;
    if(tag==20)return z==ZN::LockCarrier?0:.19;
    if(tag==21)return outer?.073:0;
    if(tag==3){
        if(z==ZN::FrontDoor||z==ZN::BackDoor)return 0;
        if(z==ZN::DoorBar)return .016;
        return .027;
    }
    if(z==ZN::Mirror)return .093;
    if(!outer)return .022;
    if(z==ZN::Hood&&tag!=1)return .011;
    if(glazing(z))return .004;
    return 0;
}
SkinBinding makeBinding(const Vertex& v,const HashGrid& grid,int tag,bool inside,Panel owner=Panel::Shell){
    V p=v.p;SkinBinding b;
    b.p=v.p;b.oldJoints=v.joints;b.oldWeights=v.weights;
    int kind=int(v.kind);
    if(kind==Chrome&&p.x>3.548&&abs(p.y)<.064&&p.z>.63)tag=1;
    // Lamp groups have several material passes including reflectors.
    if(!tag&&p.x>3.1&&abs(p.y)>.404&&p.z>.545&&p.z<.8&&(kind==Chrome||kind==Led||kind==Lens||kind==Indicator))tag=9;
    if(!tag&&p.x<-.36&&p.z>.682&&(kind==Lens||kind==Tail||kind==Brake||kind==Indicator||kind==Reverse))tag=10;
    if(!tag&&p.x>2.91&&p.z<.664&&kind!=Plate)tag=11;
    if(!tag&&p.x<-.386&&p.z<.661)tag=13;
    if(tag==14||tag==15){
        // Back, reflective film and screws lie on the same thin sheet.
        // Use the neutral axis for the whole thickness of each plate.
        V mid=tag==14?V{3.738,0,.444}:V{-.893,0,.747};
        V n=ry(tag==14?.207:.275).a;
        p-=n*dot(n,p-mid);
    }
    if(tag==18){
        // Developed height of the inclined core, carried by the two
        // rows of chassis pickups. The headers follow the end supports.
        double t=sat(.5+dot(p-bay::coolingOrigin,bay::coolingAxes().c)/.34);
        p={mix(3.239,3.257,t),clamp(p.y,-.36,.36),mix(.35,.517,t)};
    }
    if(tag==20){
        // The small lock housing and washer cap do not change shape as
        // the crosspiece carrying each one collapses.
        if(p.x>3.512&&abs(p.y)<.067)p={3.526,0.,.568};
        if(p.x>3.519&&p.y>.13&&p.y<.218&&p.z>.59)p={3.516,.174,.573};
    }
    b.code=tag|(pane(tag,p)<<8)|(uint32_t(kind)<<16)|(uint32_t(inside)<<24);
    constexpr int size=std::size(SkinBinding{}.patches);
    double best[size];std::fill_n(best,size,1.);
    const auto& d=frameDef();
    int cell=grid.index(p);
    for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
        int id=cell+(z*HashGrid::rows+y)*HashGrid::cols+x;
        for(int k:grid.cells[id]){
            auto& g=d.patch[k];
            // Glass, trim and inner returns travel with their own skin.
            // A neighbouring panel can touch them but cannot pull a
            // vertex back into its original opening after separation.
            if(owner!=Panel::Shell&&d.part[k]!=owner)continue;
            if(tag==24&&d.part[k]!=Panel::Shell)continue;
            double d2=norm2(p-g.at);
            if(d2>=best[size-1])continue;
            double m=d2+bias(tag,g,p,inside);
            if(m>=best[size-1])continue;
            int j=size-1;
            while(j>0&&m<best[j-1]){b.patches[j]=b.patches[j-1];best[j]=best[j-1];--j;}
            best[j]=m;b.patches[j]=uint16_t(maxNodes+k);
        }
    }
    double weight=0;
    double width=inside?.0091:tag==1?.0072:tag==3?.0043:.0058;
    double distance=best[0];
    double cutoff=best[size-1];
    for(double& n:best){
        // Taper the outer ring to zero. A change of nearest-neighbour
        // ordering must not draw a line or tear the skin across a door.
        n=n>=1.?0:std::exp((distance-n)/width)*smooth(cutoff,cutoff-min(.008,max(.0001,(cutoff-distance)*.54)),n);
        weight+=n;
    }
    b.influence=float(smooth(inside?.123:.174,inside?.008:.055,distance));
    if(inside)b.influence*=float(max({smooth(.34,.74,abs(p.y)),smooth(.73,1.30,p.z),smooth(.6,.11,p.z),smooth(2.2,3.3,p.x),smooth(.31,-.27,p.x)}));
    if(tag==12||(tag>=18&&tag<=21))b.influence=1;
    for(int j=0;j<size;j++)b.weights[j]=weight?uint16_t(std::round(65535.*best[j]/weight)):0;
    b.detail=float(distance);
    return b;
}
// Build a closest-point map just once. The outside of the hood is a
// single positive-Z sheet. Its folded returns, stampings, emblem and
// small hardware are separate parts with their own shading boundaries.
void bondBonnet(Rig& rig,const Mesh& mesh){
    constexpr int stride=48;
    using Tri=std::array<uint32_t,3>;
    std::vector<std::vector<Tri>> grid(stride*stride);
    auto column=[](double x){return clamp(int((x-2.36)/.036),1,stride-2);};
    auto row=[](double y){return clamp(int((y+.86)/.036),1,stride-2);};
    auto point=[&](uint32_t i)->V{return rig.bindings[i].p;};
    auto shell=[&](uint32_t i){return (rig.bindings[i].code&0xff00ff)==(1u|(Body<<16));};
    for(size_t i=0;i<mesh.indices.size();i+=3){
        auto* v=mesh.indices.data()+i;
        if(!shell(v[0])||!shell(v[1])||!shell(v[2]))continue;
        V a=point(v[0]),b=point(v[1]),c=point(v[2]);
        if(norm2(cross(b-a,c-a))<1.e-23)continue;
        int x0=column(min({a.x,b.x,c.x})),x1=column(max({a.x,b.x,c.x}));
        int y0=row(min({a.y,b.y,c.y})),y1=row(max({a.y,b.y,c.y}));
        for(int y=y0;y<=y1;++y)for(int x=x0;x<=x1;++x)
            grid[y*stride+x].push_back({v[0],v[1],v[2]});
    }
    for(uint32_t i=0;i<mesh.vertices.size();++i){
        const auto& g=rig.bindings[i];
        if((g.code&255)!=1||shell(i))continue;
        V p=g.p,anchor=p;
        auto kind=(g.code>>16)&255;
        if(kind!=Interior&&kind!=Chrome){
            // The steel loop, both screws and their seat ride the same
            // local frame. Treat each small rubber adjuster similarly.
            if(p.x>3.49&&abs(p.y)<.06)anchor={3.565,0,.644};
            if(p.x>3.49&&abs(p.y)>.30)anchor={3.553,pg::sign(p.y)*.337,.655};
        }
        Tri tri{};
        V bc{};double best=.130*.130;
        int bin=column(anchor.x)+row(anchor.y)*stride;
        for(int y=-1;y<=1;++y)for(int x=-1;x<=1;++x){
            for(auto& t:grid[bin+y*stride+x]){
                V a=point(t[0])-anchor,b=point(t[1])-anchor,c=point(t[2])-anchor;
                V w=facetWeights(a,b,c);
                double d=norm2(a*w.x+b*w.y+c*w.z);
                if(d<best){best=d;tri=t;bc=w;}
            }
        }
        if(!norm2(bc))continue;
        auto n=[&](int k)->V{return rig.normals[tri[k]].n;};
        V normal=unit(n(0)*bc.x+n(1)*bc.y+n(2)*bc.z);
        rig.hems.push_back({i,tri[0],tri[1],tri[2],bc,normal});
    }
}
}
Rig skinRig(Bodywork& art){
    Rig rig;
    auto& bindings=rig.bindings;bindings.reserve(335000);
    rig.normals.reserve(335000);
    HashGrid grid;
    for(int plate=0;plate<2;++plate){
        V mid=plate?V{-.893,0,.747}:V{3.738,0,.444};
        for(int line=0;line<3;++line)for(int i=0;i<97;++i){
            Vertex v{};v.p=mid+Y*((i-48)*.009)+ry(plate?.275:.207).c*(.057*(line-1));v.kind=Plate;
            rig.plates[plate][line][i]=makeBinding(v,grid,14+plate,false,plate?Panel::Deck:Panel::Nose);
        }
    }
    for(Mesh* mesh:{&art.shell,&art.windows,&art.cabin,&art.frontSeat,&art.dashboard}){
        std::vector<int> groups;
        std::vector<Panel> panels;
        groups.reserve(mesh->vertices.size());
        panels.reserve(mesh->vertices.size());
        for(auto& v:mesh->vertices){
            groups.push_back(int(v.weights));
            Panel id=Panel(v.joints);
            if(v.weights==1||v.weights==22)id=Panel::Hood;
            if(v.weights==14)id=Panel::Nose;
            if(v.weights==15)id=Panel::Deck;
            if(int(id)<0||id>=Panel::Count)throw std::runtime_error("Invalid panel assignment");
            panels.push_back(id);
            v.joints=v.weights=0;
        }
        mesh->bind();
        bool inside=mesh!=&art.shell&&mesh!=&art.windows;
        size_t k=0;
        uint32_t base=uint32_t(bindings.size());
        for(auto& v:mesh->vertices){
            auto binding=makeBinding(v,grid,groups[k],inside,panels[k]);
            binding.code|=uint32_t(panels[k++])<<11;
            v.joints=uint32_t(bindings.size());v.weights=binding.code;
            bindings.push_back(binding);
            rig.normals.push_back({v.n});
        }
        // Each directed pair stores one corner of the original indexed
        // triangle fan. Preserve authored shading splits at panel seams.
        for(auto i:mesh->indices)rig.normals[base+i].count++;
        auto start=uint32_t(rig.corners.size());
        for(size_t i=base;i<bindings.size();++i){
            auto& fan=rig.normals[i];
            fan.start=start;start+=fan.count;fan.count=0;
        }
        rig.corners.resize(start);
        for(size_t i=0;i<mesh->indices.size();i+=3){
            auto* p=mesh->indices.data()+i;
            for(int j=0;j<3;j++){
                auto& fan=rig.normals[base+p[j]];
                rig.corners[fan.start+fan.count++]={base+p[(j+1)%3],base+p[(j+2)%3]};
            }
        }
    }
    bondBonnet(rig,art.shell);
    // Both ends of the gas spring are real vertices at the centres of
    // the ball studs. The upper one follows the inner pressing after
    // bending. The lower one rides the collapsing apron.
    for(size_t i=0;i<art.shell.vertices.size();++i){
        const auto& b=bindings[i];
        int group=b.code&255;
        if(group!=1&&group!=19&&group!=22)continue;
        V p=b.p;
        int side=p.y<0?-1:1;
        GasSpring& spring=rig.springs[side<0];
        if(group==22){
            if(!spring.count)spring.first=uint32_t(i);
            if(i!=spring.first+spring.count)throw std::runtime_error("Non-contiguous strut assembly");
            ++spring.count;
        }else if(group==1&&norm2(p-bay::upper(side))<1.e-12)spring.upper=uint32_t(i);
        else if(group==19&&norm2(p-bay::lower(side))<1.e-12)spring.lower=uint32_t(i);
    }
    for(auto& u:rig.springs)if(!u.upper||!u.lower||!u.count)throw std::runtime_error("Missing strut attachment");
    // The converter keeps sharp shading boundaries. Join coincident
    // material points for stretch constraints only, preserving separate
    // normals and real door, hood and lamp seams. Reference the actual
    // triangle edges. Spatial proximity alone can bridge an aperture.
    struct Key{
        int x,y,z;
        uint32_t group;
        bool operator==(const Key&)const=default;
        size_t operator()(const Key& k)const{
            return (uint32_t(k.x)*73856093u)^(uint32_t(k.y)*19349663u)^(uint32_t(k.z)*83492791u)^(k.group*3625937u);
        }
    };
    std::unordered_map<Key,uint32_t,Key> weld;
    weld.reserve(bindings.size());
    std::vector<uint32_t> parent(bindings.size()),next(bindings.size(),UINT32_MAX);
    for(size_t i=0;i<bindings.size();++i){
        const auto& b=bindings[i];
        auto unit=[](double t){return int(std::round(t*50000.));};
        auto [p,first]=weld.try_emplace(Key{unit(b.p.x),unit(b.p.y),unit(b.p.z),b.code},uint32_t(i));
        parent[i]=p->second;
        if(!first){next[i]=next[p->second];next[p->second]=uint32_t(i);}
    }
    rig.seams.resize(bindings.size());
    rig.fibres.reserve(rig.corners.size()*2);
    std::vector<uint32_t> ids;
    for(size_t i=0;i<bindings.size();++i){
        if(parent[i]!=i){rig.seams[i]=rig.seams[parent[i]];continue;}
        const auto& b=bindings[i];
        int tag=b.code&255,kind=(b.code>>16)&255;
        if(tag==14||tag==15||tag==4)continue;
        ids.clear();
        for(uint32_t j=uint32_t(i);j!=UINT32_MAX;j=next[j]){
            const auto& n=rig.normals[j];
            for(uint32_t k=n.start;k<n.start+n.count;++k){
                auto edge=rig.corners[k];ids.push_back(parent[edge.a]);ids.push_back(parent[edge.b]);
            }
        }
        std::sort(ids.begin(),ids.end());
        ids.erase(std::unique(ids.begin(),ids.end()),ids.end());
        auto& row=rig.seams[i];row.start=uint32_t(rig.fibres.size());
        // Deployed trim can stretch more than a metallic pressing. Leave
        // a small amount of slack for rounding and the thickness of hems.
        bool polymer=kind==Trim||kind==Grill||tag==11||tag==13||
                     (tag==2&&b.p.z<.63&&b.p.x>3.18);
        double limit=polymer?1.39:kind==Body?1.19:kind==Glass?1.08:1.28;
        for(uint32_t j:ids)if(j!=i){
            double l=norm(V(bindings[j].p)-V(b.p));
            rig.fibres.push_back({j,float(l*limit+.00065)});
            ++row.count;
        }
    }
    // Carry a sudden tug across several rows of sheet in the early
    // iterations. Walk actual triangle edges, so a nearby flap across a
    // lamp opening cannot be stitched back onto the fender by distance.
    // Greedy paths approximate developed length from above. They never
    // become shorter than a straight line in the original panel.
    auto shortEdges=std::move(rig.fibres);
    auto shortRows=rig.seams;
    rig.fibres.reserve(shortEdges.size()+bindings.size());
    for(size_t i=0;i<bindings.size();++i){
        if(parent[i]!=i){rig.seams[i]=rig.seams[parent[i]];continue;}
        auto& row=rig.seams[i];
        auto old=shortRows[i];
        row.start=uint32_t(rig.fibres.size());
        rig.fibres.insert(rig.fibres.end(),shortEdges.begin()+old.start,shortEdges.begin()+old.start+old.count);
        const auto& b=bindings[i];
        int group=b.code&255;
        if((b.code>>24)||(b.p.x<2.64&&b.p.x>-.28&&group!=3)||!row.count)continue;
        V base=b.p;
        std::array<V,6> taken{};int used=0;
        for(uint32_t k=old.start;k<old.start+old.count&&used<6;++k){
            uint32_t first=shortEdges[k].next;
            V ray=V(bindings[first].p)-base;
            double length=norm(ray);
            if(length<.00025||length>.076)continue;
            ray=ray/length;
            bool duplicate=false;
            for(int j=0;j<used;j++)if(dot(ray,taken[j])>.74)duplicate=true;
            if(duplicate)continue;
            uint32_t current=first;
            for(int hops=0;hops<8&&length<.089;hops++){
                V from=bindings[current].p;
                auto list=shortRows[current];
                double best=.44,step=0.;
                uint32_t next=current;
                for(uint32_t t=list.start;t<list.start+list.count;++t){
                    auto j=shortEdges[t].next;
                    V d=V(bindings[j].p)-from;
                    double l=norm(d);
                    if(l<1.e-5)continue;
                    double gain=dot(d,ray)/l;
                    if(gain>best){best=gain;step=l;next=j;}
                }
                if(next==current)break;
                current=next;length+=step;
            }
            if(first==current||length<.025||length>.158)continue;
            taken[used++]=ray;
            bool metal=group==1||group==3||((b.code>>16)&255)==Body;
            rig.fibres.push_back({current,float(length*(metal?1.09:1.215)+.001)});
        }
        row.count|=uint32_t(used)<<16;
    }
    return rig;
}
V Dies::bend(V p,V up)const{
    for(auto die:tools){
        if(!die)break;
        auto& o=*die;
        V mid=body*p,strip=body.r*up;
        if(nearestPoint(mid,o,crush).gap>.095)continue;
        // Each station is a strip across the full height. Push the
        // complete strip out on one support plane. This also clears its
        // intermediate points when it touches the rim at an angle.
        V n{};
        double gap=.0;
        if(o.round()){
            V toward=unit((body*V{1.38,0.,.75}-o.center).flat(),-X);
            V side=left(toward),v=mid-o.center;
            double across=clamp(dot(side,v)/o.half.x,-.875,.875);
            n=toward*sqrt(1.-sq(across))+side*across;
            gap=dot(n,v)-o.half.x;
        }else if(!o.edge()&&o.kind!=Solid::Foam){
            M r=o.rotation();
            V v=r.inv(mid-o.center);
            double x=abs(v.x)-o.half.x,y=abs(v.y)-o.half.y;
            double u=smooth(-.065,.065,x-y);
            V support=unit({u*pg::sign(v.x),(1.-u)*pg::sign(v.y),0.});
            gap=x*abs(support.x)+y*abs(support.y)-.006*4.*u*(1.-u);
            n=r*support;
        }else{
            auto nearest=nearestPoint(mid,o,crush);
            n=nearest.normal;gap=nearest.gap;
        }
        double h=gap-abs(dot(n,strip))*.060-(o.round()||o.edge()?.006:.0038);
        if(h<.006){
            double distance=.006*std::exp(h/.006-1.)-h;
            p+=body.r.inv(n)*distance;
        }
    }
    // Keep an entire vertical strip together when the supporting cover
    // is lying on the road. Project before marching the neutral axis.
    if(loose&&road){
        V mid=body*p,strip=body.r*up;
        double z=bed?bed->height(*road,mid):elevation(*road,mid);
        V n=bed?bed->normal(*road,mid):roadNormal(*road,mid);
        double gap=(mid.z-z)*n.z-abs(dot(n,strip))*.062-.004;
        if(gap<.006)p+=body.r.inv(n)*(.006*std::exp(gap/.006-1.)-gap);
    }
    return p;
}
std::array<double,2> bendPlates(const PlateGuide& guides,const ImpactFrame& f,PlateCurves& curves,const Dies& dies){
    // Measure the developed length at the aluminium, rather than at the
    // back of the polymer bracket. The difference is radius times angle,
    // several centimetres on a tight fold. The backing can slip relative
    // to the film. The metal keeps its length when the clips give way.
    std::array<double,2> pitch{};
    for(int plate=0;plate<2;++plate){
        auto& guide=guides[plate][1];
        Dies tool=dies;
        if(auto& p=f.parts[int(plate?Panel::Deck:Panel::Nose)];p.moving){
            tool.body=p.pose*Pose{-p.center,{}};
            tool.loose=true;
        }
        V path[97];
        V mount[3][97];
        double arc[97]{};
        double turn=plate?.275:.207;
        int side=plate?-1:1;
        V base=ry(turn).a*(side*.0118);
        for(int j=0;j<3;j++)for(size_t i=0;i<guide.size();i++){
            auto& g=guides[plate][j][i];
            V d{};
            for(int j=0;j<16;++j)if(g.weights[j]){
                int k=int(g.patches[j])-maxNodes;
                d+=pg::travel(f,k)*(double(g.weights[j])/65535.);
            }
            mount[j][i]=V(g.p)+d*g.influence;
            if(j!=1)continue;
            path[i]=V(g.p)+base+d*g.influence;
            if(i)arc[i]=arc[i-1]+max(1.e-6,norm(path[i]-path[i-1]));
        }
        auto at=[&](double s){
            int k=clamp(int(std::upper_bound(arc,arc+97,s)-arc)-1,0,95);
            return mix(path[k],path[k+1],clamp((s-arc[k])/(arc[k+1]-arc[k]),-1.,2.));
        };
        // A deep bilateral fold straightens the bracket's initial tilt.
        // Each vertical strip is rotated as one section so the head of
        // its screw cannot move separately from the registration plate.
        double arch=norm(.5*(at(arc[48]-.248)+at(arc[48]+.248))-path[48]);
        pitch[plate]=turn*(1.-smooth(.008,.091,arch));
        // The tall bracket bridges the skins at its upper and lower
        // screws. Project the deformed guides onto the actual transverse
        // station. A fold can bring several different material points into
        // contact with the same part of the strip. Use the outer envelope.
        double support[97]{};
        for(int i=0;i<97;++i){
            double x=path[i].x*side,y=path[i].y;
            double load=smooth(.008,.115,norm(path[i]-base-V(guide[i].p)));
            if(load>0.)for(int j=0;j<3;j++){
                double back=(path[i].z-base.z);
                for(int l=0;l<96;l++){
                    V a=mount[j][l],b=mount[j][l+1];
                    if(y<min(a.y,b.y)||y>max(a.y,b.y)||abs(a.y-b.y)<1.e-7)continue;
                    V m=mix(a,b,(y-a.y)/(b.y-a.y));
                    double z=clamp(m.z-back,-.059,.059);
                    double angle=pitch[plate];
                    double cap=(m.x-z*std::tan(angle)+base.x)*side;
                    x=max(x,cap);
                }
            }
            // The stand-off is measured normal to the local cover. On
            // the sides of a deep post fold its projection onto the car
            // axis alone would let the bracket sink into the bumper.
            V tangent=unit(path[min(96,i+2)]-path[max(0,i-2)],Y);
            double clearance=min(.023,.0118/max(.1,abs(tangent.y))-.0118);
            support[i]=mix(path[i].x,(x+clearance)*side,load);
        }
        V up=ry(pitch[plate]).c;
        for(int i=0;i<97;++i){
            double x=support[i];
            if(i>0&&i<96)x+=.24*(support[i-1]+support[i+1]-2.*x);
            path[i].x=x;
            path[i]=tool.bend(path[i],up);
        }
        // March outwards from the centre clip. Intersect each successive
        // segment with the circle of one developed mesh interval. Uniform
        // arc sampling alone shortens finite chords on a tight fold.
        V samples[platePoints];
        constexpr int middle=(platePoints-1)/2;
        constexpr double spacing=.518/(platePoints-1);
        samples[middle]=path[48];
        for(int direction:{-1,1}){
            int j=48;
            for(int i=1;i<=middle;++i){
                int k=middle+i*direction;
                V from=samples[k-direction];
                while(j+direction>=0&&j+direction<97&&norm2(path[j+direction]-from)<sq(spacing))
                    j+=direction;
                if(j+direction<0||j+direction>=97){
                    samples[k]=from+unit(path[j]-path[j-direction],Y*direction)*spacing;
                    continue;
                }
                V d=unit(path[j+direction]-path[j],Y*direction);
                V q=reject(path[j]-from,d);
                samples[k]=from+q+d*sqrt(max(0.,sq(spacing)-norm2(q)));
            }
        }
        for(int i=0;i<platePoints;++i){
            V tangent=unit(samples[min(i+1,platePoints-1)]-samples[max(i-1,0)],Y);
            double yaw=std::atan2(-tangent.x,tangent.y);
            curves[plate][i]={samples[i],float(yaw)};
        }
    }
    return pitch;
}
}
