#include "site.hpp"
#include "valley.hpp"
#include "lane_objects.hpp"
#include <stdexcept>

namespace pg {
int Site::place(Solid kind,V center,V size,double yaw){
    int id=int(objects.size());
    objects.push_back({center,size*.5,yaw,kind,id});
    if(kind==Solid::Bundle){
        objects.back().bundle=int(bundles.size());
        bundles.push_back(id);
    }
    return id;
}
void Site::cone(V p,double size){
    p.z=height(p.x,p.y);
    markers.push_back({MarkerType::Cone,p,0.,size});
}
void Site::board(V p,V facing,Sign label,double w,double h,double lift){
    p.z=height(p.x,p.y);
    double yaw=angle(facing);
    int id=place(Solid::Sign,p+Z*(h*.5+lift),{.139,w+.073,h+.07},yaw);
    for(int s:{-1,1}){
        V foot=p+left(facing)*(w*.363*s);
        place(Solid::Girder,foot+Z*(lift*.5),{.09,.09,lift});
        place(Solid::Girder,foot+Z*.069,{.55,.37,.138});
    }
    structures.push_back({Furnishing::Board,p,yaw,w,h,lift,label,id,5});
}
void Site::furnish(){
    // The accessible space beneath the timing bridge must stay open.
    for(size_t i=0;i<originalObjects;++i){
        auto o=objects[i];
        if(o.kind==Solid::Fence){
            V size=o.half.x>o.half.y?V{o.half.x*2.,.14,2.1}:V{.14,o.half.y*2.,2.1};
            place(Solid::Fence,o.center.flat()+Z*2.15,size);
        }
        if(o.kind!=Solid::Building)continue;
        V c=o.center,H=o.half;
        for(int s:{-1,1}){
            double floor=c.z-H.z;
            if(floor>.5)for(int j:{-1,1})
                place(Solid::Girder,c+Y*((H.y-.28)*s)-Z*(c.z*.5)+X*((H.x-.73)*j),{.76,.76,c.z});
            place(Solid::Girder,c+Z*(4.7-H.z)+Y*((H.y+1.)*s),{H.x*2+.92,2.4,.202});
            if(H.z>4.5)place(Solid::Girder,c+Z*(H.z+1.25)+X*(3.*s),{3.4,3.8,2.29});
        }
        if(H.z>4.5)place(Solid::Lamp,c+Z*(H.z+4.),{.23,.23,8.});
    }
    for(int i=0;i<12;i++)cone({180.+18*i,492});
    for(int i=0;i<36;i++)cone(V{300,650}+heading(i*2*pi/36)*43.);
    for(size_t i=0;i<gates.size();i++){
        auto g=gates[i];bool main=i==0;
        double yaw=angle(g.along);
        V across=left(g.along);
        if(main||i==6||i==11||i==15||i==21){
            double width=main?20.:19.,z=main?6.2:4.7,h=main?1.32:.93;
            auto label=main?Sign::PG:i==6?Sign::Ride:i==11?Sign::Surface:i==15?Sign::Grade:Sign::Lap;
            V p=g.p+Z*height(g.p.x,g.p.y);
            int k=place(Solid::Girder,p+Z*z,{.62,width+.61,h},yaw);
            for(int s:{-1,1}){
                V base=p+across*(s*.5*width);
                place(Solid::Girder,base+Z*(.5*z),{.62,.65,z},yaw);
                place(Solid::Girder,base+Z*.33,{1.14,1.12,.66},yaw);
            }
            structures.push_back({Furnishing::Gate,p,yaw,width,h,z,label,k,5});
        }else for(int s:{1,-1}){
            V foot=g.p+across*(s*9.81);foot.z=height(foot.x,foot.y);
            markers.push_back({MarkerType::Flag,foot,yaw,1.,s});
        }
    }
    for(double s=0;s<length;s+=26){
        auto g=at(s);
        double bend=wrap(angle(at(s+14).tangent)-angle(at(s-14).tangent));
        for(int j:{1,-1}){
            V p=g.p+left(g.tangent)*(j*9.42);
            // Keep the soft guides clear of bridge feet and gate flags.
            bool occupied=false;
            for(const auto& g:gates)if(gap(g.p,p)<11.){occupied=true;break;}
            if(occupied)continue;
            if(abs(bend)>.136&&pg::sign(bend)==-j)
                board(p,g.tangent,bend>0?Sign::Left:Sign::Right,2.44,1.22,.57);
            else{
                p.z=height(p.x,p.y);
                markers.push_back({MarkerType::Reflector,p,angle(g.tangent),1.,j});
            }
        }
    }
    for(int i=0;i<12;i++){
        V p={648.+i*28,988};
        int k=place(Solid::Sign,p+Z*.71,{27.5,.4,1.42});
        structures.push_back({Furnishing::Advertising,p,0.,27.5,1.42,0.,Sign::PG,k,1});
    }
    for(int i=0;i<18;i++){
        V p{175.+i*94,1141};
        int k=place(Solid::Lamp,p+Z*6.86,{.34,.34,13.72});
        place(Solid::Girder,p+Z*13.75-Y*.26,{4.48,1.,.36});
        structures.push_back({Furnishing::Lighting,p,0.,.34,13.72,0.,Sign::PG,k,2});
    }
    for(auto lane:std::array<std::pair<double,Sign>,3>{{{1058,Sign::Straight},{1088,Sign::Water},{1118,Sign::Split}}}){
        board({132,lane.first+10},X,lane.second,6,1.5,1.1);
        for(int j=0;j<17;j++){
            Sign d=j==0?Sign::Hundred:j==1?Sign::TwoHundred:j==2?Sign::ThreeHundred:
                   j==3?Sign::Finish:j<9?Sign::Approach:j<12?Sign::Measure:Sign::Runoff;
            board({220.+100*j,lane.first==1118?1131.:lane.first-6.8},X,d,2.4,.625,.36);
        }
    }
    for(int j=0;j<15;j++)for(int s:{1,-1})cone({485.+j*4,1060.+s*5.96},1.06);
    for(int i=0;i<5;i++){
        V p{1364,i==4?870.:579.+i*80};
        board(p,X,std::array{Sign::Fives,Sign::TenPct,Sign::Twenty,Sign::ThirtyPct,Sign::Grade}[i],4.8,1.82,.85);
    }
    for(int j=0;j<4;j++)board({1124,158.+80*j},X,std::array{Sign::Jump,Sign::Hazard,Sign::Curb,Sign::Service}[j],5.25,1.5,1);
    board({1197,319},X,Sign::Hazard,4.2,1.62,1);
    board({1532,397},X,Sign::Service,5.6,1.63,1.08);
    board({1180,120},X,Sign::Roll,4.2,1.47,1);
    for(int i=0;i<8;i++){
        double y=610.+i*30;
        board({578,y+7},X,i<3?Sign::Bump:Sign::Rough,3.7,1.21,.75);
        for(int j=0;j<5;j++)for(int s:{-1,1})cone({600.+j*100,y+s*4.75},.87);
    }
    constexpr V lanes[]={{130,140},start(Location::Cobbles).p,start(Location::Ice).p,start(Location::Surfaces).p};
    for(int j=0;j<4;j++)board(lanes[j]+V{26.,8.},X,std::array{Sign::Surface,Sign::Rough,Sign::Ice,Sign::Water}[j],4.4,1.42,.84);
    board({418,714},-X,Sign::Pad,6,2,1.35);
    board({567,594},X,Sign::Ride,6,2,1.35);
    for(int i=0;i<8;i++){
        auto p=at(std::array{318.,523.,813.,1110.,1356.,1874.,2434.,2702.}[i]);
        board(p.p+left(p.tangent)*11.5,p.tangent,i%2?Sign::Fifty:Sign::Hundred,2.71,1.12,.42);
    }
}
double outerElevation(double x,double y,bool forest){
    if(alpine::Pass::covers(x,y))return alpine::pass().ground(x,y,forest);
    return alpine::surrounding(x,y);
}
void Site::forest(bool pass){
    uint32_t seed=706119;
    auto random=[&](){return noise(++seed);};
    auto plant=[&](V p,double h,bool broad){
        double r=clamp(h*(broad?.0185:.014),.096,.31);
        int id=place(Solid::Trunk,p+Z*(.393*h),{2*r,2*r,.786*h});
        trees.push_back({p,h,r,seed,(broad?4:0)+int(hash32(seed)%4),id});
    };
    for(int j=-2;j<14;j++)for(int i=-2;i<22;i++){
        V sector{i*100.+50,j*100.+50};
        for(int k=0;k<38;k++){
            V p=sector+V{random()*100-50,random()*100-50};
            bool outside=p.x<0||p.y<0||p.x>2000||p.y>1200;
            if(outside){
                // Preserve the original planting order and object numbers.
                p.z=alpine::oldHills(p.x,p.y);
                if(p.z<1&&random()<.39)continue;
            }else{
                if(surface(p.x,p.y)!=Surface::Grass)continue;
                if(gap(nearest(p).p,p)<31)continue;
                if(surface(p.x-12,p.y)!=Surface::Grass||surface(p.x+12,p.y)!=Surface::Grass||
                   surface(p.x,p.y+12)!=Surface::Grass||surface(p.x,p.y-12)!=Surface::Grass)continue;
                if((p.x>1290&&p.x<1900&&p.y>430&&p.y<522)||random()<.36)continue;
                p.z=height(p.x,p.y);
            }
            double h=5+random()*11;
            if(!outside&&random()<.57)plant(p,h*.89,true);
            else {random();plant(p,h,false);}
        }
    }
    for(int i=0;i<34;i++){
        V p={376.+i*9.51,966.};
        if(surface(p.x,p.y)!=Surface::Grass||gap(p,nearest(p).p)<20)continue;
        p.z=height(p.x,p.y);plant(p,10.+random()*5,true);
    }
    // Keep the turbine columns outside the travelled lanes and verges.
    // Archived drives use the former positions behind the north fence.
    seed=883612;
    auto tower=[&](V p,double h,double phase){
        if(pass&&p.y>1200.){
            auto& road=alpine::pass();
            auto at=road.locate(p);
            if(at.gap<28.){
                auto q=road.at(at.s);
                p=q.at+left(q.dir)*std::copysign(33.,at.d);
            }
        }
        p.z=pass?outerElevation(p.x,p.y,false):alpine::oldHills(p.x,p.y);
        int k=place(Solid::Tower,p+Z*(h*.5),{h*.054,h*.054,h});
        turbines.push_back({p,h,phase,k});
    };
    for(int k=0;k<7;k++){
        V p={-265.-291*random(),115.+k*174};
        double h=72+random()*27;tower(p,h,random()*pi);
    }
    for(int k=0;k<5;k++){
        V p={1310.+k*132,1450.+random()*300};
        double h=85+random()*22;tower(p,h,random()*pi);
    }
}
// Run after the pass has moved any trees out of the road. Keep each
// column's top, horizontal position and ID unchanged. Match the root
// extension already present in the trunk mesh, and bury the *low*
// edge of a turbine footing even on a steep grade.
void Site::anchorColumns(){
    auto extend=[&](int id,double depth){
        auto& o=objects.at(id);
        o.center.z-=depth*.5;
        o.half.z+=depth*.5;
    };
    for(const auto& tree:trees)extend(tree.object,.85);
    for(const auto& sign:structures)if(sign.type==Furnishing::Board){
        // The two sleeper blocks sit on opposite sides of the bank.
        // Leave the sign and post tops level and cast each block deep
        // enough for the lowest point on its own footprint.
        for(int pad:{sign.first+2,sign.first+4}){
            const auto& o=objects.at(pad);
            double toe=o.center.z-o.half.z,low=toe;
            for(int x:{-1,0,1})for(int y:{-1,0,1})
                low=min(low,height(o.center.x+x*o.half.x,o.center.y+y*o.half.y));
            if(low<toe-1.e-6||sign.first>=int(passFirst))extend(pad,.223+toe-low);
        }
    }
    for(auto& t:turbines){
        double low=0.,high=0.;
        for(int i=0;i<96;i++){
            V q=t.base+heading(2.*pi*i/96.)*t.radius();
            double d=height(q.x,q.y)-t.base.z;
            low=min(low,d);high=max(high,d);
        }
        extend(t.object,.68-low);
        t.plinth=max(.61,high+.32);
    }
}
void Site::indexObjects(){
    if(posts.size()>Markers::limit)throw std::length_error("Too many reflector posts");
    if(markers.size()>builder::LaneObjects::first)throw std::length_error("Too many movable track markers");
    // A six metre apron covers a rotated body, axles and separated parts.
    // Index each object into the cells it touches once, in stable ID order.
    auto insert=[&](V center,V extent,auto action){
        auto axis=[](double a,int n){return clamp(int(std::floor(a/20.))+margin,0,n-1);};
        for(int j=axis(center.y-extent.y-6.,rows);j<=axis(center.y+extent.y+6.,rows);j++)
            for(int i=axis(center.x-extent.x-6.,cols);i<=axis(center.x+extent.x+6.,cols);i++){
                if(abs((i-margin)*20+10-center.x)<16+extent.x&&abs((j-margin)*20+10-center.y)<16+extent.y)
                    action(grid[j*cols+i]);
            }
    };
    for(auto& o:objects){
        double c=abs(cos(o.yaw)),s=abs(sin(o.yaw));
        double run=o.pitch==0.?o.half.x:abs(cos(o.pitch))*o.half.x+abs(sin(o.pitch))*o.half.z;
        V h={c*run+s*o.half.y,c*o.half.y+s*run};
        insert(o.center,h,[&](Cell& a){a.solid.push_back(o.id);});
    }
    for(size_t i=0;i<markers.size();i++)
        insert(markers[i].foot,{},[&](Cell& a){a.marker.push_back(int(i));});
    for(size_t i=0;i<posts.size();i++)
        insert(posts[i].foot,{},[&](Cell& a){a.posts.push_back(int(i));});
}
const std::vector<int>& Site::localMarkers(V p)const{return cell(p.x,p.y).marker;}
bool Site::obstacle(V p,const builder::Track& track)const{
    const auto& ids=nearby(p.x,p.y);
    if(ids.empty())return false;
    // Keep the existing substep schedule for the original crash fixtures.
    // A distant tree or the beam above the track need not wake the solver.
    if(size_t(ids.front())<originalObjects)return true;
    for(int i:ids){
        auto& o=objects[i];
        if(!o.deployed(track))continue;
        V d=p-o.center;
        if(abs(d.z)>o.half.z+3.55)continue;
        if(o.yaw!=0.||o.pitch!=0.)d=o.rotation().inv(d);
        if(sq(max(0.,abs(d.x)-o.half.x))+sq(max(0.,abs(d.y)-o.half.y))<sq(4.4))return true;
    }
    return false;
}
} // namespace pg
