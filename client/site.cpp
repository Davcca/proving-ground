#include "mesh.hpp"
#include "pavement.hpp"
#include "lane_objects.hpp"
#include "valley.hpp"
#include "breakage.hpp"
#include <set>
namespace pg::art {
using namespace paving;
namespace {
void marker(Mesh& m,const LooseMarker& def,Pose pose,const MarkerLoads::Face* pressure=nullptr){
    if(def.movableTest()){apronProp(m,def,pose,pressure);return;}
    Pose saved=m.pose;m.pose=pose;
    if(def.type==MarkerType::Delineator){
        m.box(Z*.026,{.184,.202,.052},{0x272d32,Trackside});
        m.cylinder(Z*.04,Z*1.18,.070,{0xe8e5d6,Trackside},8,.061);
        m.cylinder(Z*.922,Z*1.107,.071,{0x233141,Trackside},8);
        for(int hand:{-1,1})
            m.box(Z*1.014+X*(hand*.071),{.012,.077,.105},{hand<0?0xf66330u:0xfece60u,Prismatic});
    }else if(def.type==MarkerType::Reflector){
        m.box(Z*.39,{.105,.145,.78},white);
        m.box(Z*.57,{.109,.149,.181},deep);
        m.box(Z*.573,{.147,.091,.092},{def.flag>0?orange.rgb:white.rgb,Prismatic});
    }else if(def.type==MarkerType::Flag){
        m.cylinder({},Z*3.21,.055,deep,8);
        m.box(Z*.45,{.27,.28,.9},orange);
        m.box(Z*2.38+Y*.26*def.flag,{.074,.527,1.53},mint);
    }else{
        double size=def.scale;
        V c{};
        m.box(c+Z*(.022*size),V{.36,.36,.046}*size,{0x242526,Cone});
        for(int i=0;i<5;i++){
            double t=i*.2;
            m.cylinder(c+Z*((.042+t*.536)*size),c+Z*((.042+(t+.2)*.536)*size),
                (.145-.116*t)*size,i%2?white:Paint{def.flag==apron::Blue?0x1175dcu:0xff5114u,Cone},8,(.145-.116*(t+.2))*size,false);
        }
    }
    m.pose=saved;
}
void board(Mesh& m,V base,V dir,Sign label,double w,double h,double lift=1.2){
    base=on(base,0);
    V t=left(dir),c=base+Z*(h*.5+lift);
    auto r=rz(angle(dir));
    // Folded backing, two horizontal channels and upright straps, all
    // inside the same box used to stop a bumper or a detached part.
    m.box(c-dir*.031,{.077,w+.073,h+.07},{0x424e56,Trackside},r);
    sign(m,c-dir*.071,-t*w,-Z*h,label);
    for(int s:{-1,1}){
        V rail=c+Z*(h*.311*s);
        m.box(rail+dir*.018,{.024,w+.041,.067},{0x778387,Trackside},r);
        m.box(rail+dir*.032+Z*.022,{.008,w+.048,.018},{0xc4c6bf,Trackside},r);
        V leg=c+t*(w*.363*s);
        m.box(leg+dir*.051,{.039,.109,h*.921},{0x697677,Trackside},r);
        for(double z:{-.311,.311}){
            V end=leg+Z*(h*z);
            m.box(end+dir*.064,{.012,.154,.058},{0x939fa1,Trackside},r);
        }
        V foot=base+t*(w*.363*s);
        m.box(foot+Z*(lift*.5),{.09,.09,lift},zinc);
        m.box(foot+Z*.069,{.55,.37,.138},deep);
    }
}
void paintBoard(Mesh& m,V p,V d,Sign label,double width=4.2,double length=1.1){
    sign(m,on(p,.022),-left(d)*width,-d*length,label,Board);
}
void checkpoint(Mesh& m,const Gate& g,Sign label,double width,bool big){
    V t=left(g.along);auto R=rz(angle(g.along));double z=big?6.2:4.7;
    V p=on(g.p,0);
    for(int s:{1,-1}){
        V base=p+t*(width*s*.5);
        m.box(base+Z*(.5*z),{.57,.58,z},deep,R);
        m.box(base+Z*1.35,{.62,.65,2.7},orange,R);
        m.box(base+Z*.33,{1.14,1.12,.66},deep,R);
        for(int i=0;i<3;i++)m.box(base+Z*(3.25+.35*i),{.62,.63,.089},white,R);
    }
    V top=p+Z*z;
    double height=big?1.32:.93;
    m.box(top,{.62,width+.61,height},deep,R);
    m.box(top+Z*(height*.49),{.628,width+.62,.088},orange,R);
    for(int s:{-1,1}){
        sign(m,top+g.along*(s*.312),t*(s*height*4),-Z*(height*.96),label);
        for(int b:{-1,1})for(int i=0;i<6;i++)m.box(top+t*(b*(height*2.35+.51*i))+g.along*(s*.314),{.024,.24,.46*height},(i%2)?white:orange,R*rx(.32));
    }
}
// A small bump in one corner of a sector puts fine grid lines through
// all the flat road beside it. Omit a point only when the two incident
// strips are completely invariant along x in height AND shading normal.
// The adjacent strips share one row list, so no triangle ends partway
// along the next triangle's edge. Retain every point on sector borders.
void roadStrips(Mesh& mesh,uint32_t base,uint32_t cols,uint32_t rows,bool reduce){
    if(!reduce||cols<4||rows<3){
        for(uint32_t y=1;y<rows;y++)for(uint32_t x=1;x<cols;x++){
            uint32_t k=base+y*cols+x;
            mesh.quad(k-cols-1,k-cols,k,k-1);
        }
        return;
    }
    auto& v=mesh.vertices;
    auto same=[&](uint32_t a,uint32_t b){
        return v[a].p.y==v[b].p.y&&v[a].p.z==v[b].p.z&&
               v[a].n.x==v[b].n.x&&v[a].n.y==v[b].n.y&&v[a].n.z==v[b].n.z;
    };
    auto straight=[&](uint32_t k){return same(k-1,k)&&same(k,k+1);};
    struct Point { uint32_t column,index; };
    std::vector<Point> left,right;
    left.reserve(cols);right.reserve(cols);
    auto cursor=base;
    // Identify removable columns before writing compacted rows over
    // earlier vertices. Both neighbours must see the original grid.
    std::vector<uint8_t> skip(cols*rows);
    for(uint32_t y=1;y+1<rows;y++){
        for(uint32_t x=1;x+1<cols;x++){
            uint32_t k=base+y*cols+x;
            skip[k-base]=x%24&&straight(k)&&straight(k-cols)&&straight(k+cols);
        }
    }
    for(uint32_t y=0;y<rows;y++){
        right.clear();
        for(uint32_t x=0;x<cols;x++){
            uint32_t k=y*cols+x;
            if(skip[k])continue;
            if(base+k!=cursor)v[cursor]=v[base+k];
            right.push_back({x,cursor++});
        }
        if(y){
            size_t i=0,j=0;
            while(i+1<left.size()||j+1<right.size()){
                uint32_t a=left[i].index,b=right[j].index;
                uint32_t x=i+1<left.size()?left[i+1].column:cols;
                uint32_t s=j+1<right.size()?right[j+1].column:cols;
                if(x==s)mesh.quad(a,left[++i].index,right[++j].index,b);
                else if(x<s)mesh.tri(a,left[++i].index,b);
                else mesh.tri(a,right[++j].index,b);
            }
        }
        left.swap(right);
    }
    v.resize(cursor);
}
}
void ground(World& w,bool simplify){
    const Site& terrain=site();auto& m=w.mesh;
    // Partition axes at analytic feature edges. The road uses the exact height
    // evaluator from the physics library, including the negative-depth modules.
    for(int j=0;j<60;j++)for(int i=0;i<100;i++){
        double x=i*20,y=j*20;
        auto& features=terrain.localFeatures(x+10,y+10);
        if(features.empty()){
            m.face({x,y},{x+20,y},{x+20,y+20},{x,y+20},{0xffffff,Ground},Z);
        }else{
            std::vector<double> xs{x,x+20},ys{y,y+20};
            const Profile* curb=nullptr;
            auto insert=[](auto& v,double lo,double hi,double minVal,double delta){
                double a=max(minVal,lo),b=min(minVal+20,hi);
                int n=min(800,max(1,int(std::ceil((b-a)/delta))));
                if(a>b)return;
                for(int k=0;k<=n;k++)v.push_back(mix(a,b,double(k)/n));
            };
            for(int idx:features){
                auto& f=terrain.features[idx];
                double l=f.x-.5*abs(f.diagonal)*f.width,h=f.x+f.length+.5*abs(f.diagonal)*f.width;
                double bottom=f.y-.5*f.width,top=f.y+.5*f.width;
                if(l>x+20||h<x||bottom>y+20||top<y)continue;
                if(f.type==Feature::Curb){
                    // The lip is only 12 mm wide and diagonal. Rows must
                    // follow the leading edge, or each rectangular grid
                    // crossing gives a prominent sawtooth along the face.
                    curb=&f;
                    insert(xs,l,l+.06,x,.005);
                    insert(xs,l+.06,l+4.14,x,.1);
                    insert(xs,l+4.14,h,x,.02);
                    insert(ys,f.y+1.27,f.y+1.282,y,.001);
                    insert(ys,f.y+2.2,f.y+2.28,y,.005);
                    for(double dx:{-.012,.024,.10,.26})
                        ys.push_back(f.y+1.27+dx);
                    continue;
                }
                if(f.type==Feature::Stone){
                    // Snap the overlapping stones to one common fine grid.
                    // Otherwise every new rock would multiply both axes.
                    auto rows=[](auto& v,double lo,double hi,double base,double spacing){
                        int a=int(std::floor(max(lo-base,0.)/spacing));
                        int b=int(std::ceil(min(hi-base,20.)/spacing));
                        for(int k=a;k<=b;++k)v.push_back(base+spacing*k);
                    };
                    rows(xs,l,h,x,.10);rows(ys,bottom,top,y,.08);
                    continue;
                }
                double step=f.type==Feature::Bar?.015:f.type==Feature::Sinus?f.spacing/22:
                    f.type==Feature::Bump?f.length/28:
                    f.type==Feature::Grade?1.:f.type==Feature::Bank?.57:f.type==Feature::Crown?.135:.105;
                insert(xs,l,h,x,step);
                double taper=(f.type==Feature::Ditch||f.type==Feature::Bank||f.type==Feature::Grade)?f.spacing:f.edge;
                if(f.type==Feature::Flight)taper=3.;
                taper=min(.5*f.width,max(.018,taper));
                if(abs(f.diagonal)>.001){
                    insert(ys,bottom,top,y,.058);
                }else{
                    insert(ys,bottom,bottom+taper,y,taper/(f.type==Feature::Grade?38:9));
                    insert(ys,top-taper,top,y,taper/(f.type==Feature::Grade?38:9));
                }
            }
            auto clean=[](auto& v){
                std::sort(v.begin(),v.end());
                v.erase(std::unique(v.begin(),v.end(),[](double a,double b){return abs(a-b)<.00015;}),v.end());
            };
            clean(xs);clean(ys);
            auto base=uint32_t(m.vertices.size());
            for(size_t iy=0;iy<ys.size();iy++)for(size_t ix=0;ix<xs.size();ix++){
                V at{xs[ix],ys[iy]};
                if(curb&&abs(at.y-curb->y-1.27)<.27)
                    at.y-=clamp(at.x-curb->x,0.,curb->length)*curb->spacing;
                V p=on(at,0);
                m.vertex(p,roadNormal({},p,curb?.0001:.012),{0xffffff,Ground});
            }
            roadStrips(m,base,uint32_t(xs.size()),uint32_t(ys.size()),simplify&&!curb);
        }
        // Cull dense relief independently from distant flat pavement.
        if(!features.empty()||i%5==4){
            double span=double(i%5)*10;
            w.end({x+10-span,y+10,8},span+24);
        }
    }
}
constexpr std::array<V,4> surfaceLane={V{130.,140.},start(Location::Cobbles).p,start(Location::Ice).p,start(Location::Surfaces).p};
void markings(World& w){
    auto& m=w.mesh;auto& route=site();
    auto edge=[&](double s,double offset){
        auto r=route.at(s);return r.p+left(r.tangent)*offset;
    };
    // Offset strips project onto the surveyed grades. Alternating curb paint
    // and colored arrows identify the lap at every exit.
    for(double s=0;s<route.length;s+=1.2){
        double next=min(s+1.2,route.length);
        for(int k:{-1,1}){
            double x=7.15*k;
            auto stripe=[&](double a,double b,Paint color){
                m.face(on(edge(s,a)),on(edge(next,a)),on(edge(next,b)),on(edge(s,b)),color,Z);
            };
            stripe(x-.083,x+.083,chalk);
            double bend=wrap(angle(route.at(s+13).tangent)-angle(route.at(s-13).tangent));
            if(abs(bend)>.136&&k*bend>.0){
                stripe(7.26*k,8.48*k,int(s/2.4)%2?red:chalk);
                stripe(8.48*k,9.34*k,{0x267d74,Marking});
            }
            if(int(s/1.2)%10<3)stripe(6.78*k,6.91*k,amber);
        }
        if(int(s/1.2)%62==9){
            auto r=route.at(s);arrow(m,r.p-left(r.tangent)*4.97,r.tangent,amber,.93);
        }
        if(int(s/1.2)%65==64||next==route.length)w.end(route.at(s-36).p,102,1);
    }
    for(int i=0;i<24;i++){
        auto g=route.gates[i];
        if(!i){
            V t=left(g.along);
            for(int k=0;k<28;k++)for(int j=0;j<3;j++){
                V p=g.p+t*(.5*k-7)+g.along*(j*.5);
                m.face(on(p),on(p+t*.5),on(p+t*.5+g.along*.5),on(p+g.along*.5),{(k+j)%2?0xf9f8f6u:0x282b30u,Marking},Z);
            }
            for(int k=0;k<9;k++){
                V p=g.p-g.along*(6.5*k+4)+t*((k%2?1:-1)*2.7);
                ribbon(m,p-t*1.3,p+t*1.3,.16,chalk);
                for(int s:{-1,1})ribbon(m,p+t*(1.3*s),p+t*(1.3*s)-g.along*2.1,.14,chalk);
            }
        }else{
            for(int s:{1,-1})ribbon(m,g.p+left(g.along)*(6.1*s),g.p+left(g.along)*(8.3*s),.49,amber);
        }
        w.end(g.p,86,1);
    }
    for(double y:{1060.,1090.,1120.}){
        for(int s:{-1,1}){
            ribbon(m,{100,y+s*7},{1900,y+s*7},.15,chalk);
            ribbon(m,{100,y+s*7.52},{1900,y+s*7.52},.085,amber);
            stripes(m,{100,y+3.45*s},{1900,y+s*3.45},.12,chalk,11,4);
        }
        for(int x=120;x<=1890;x+=100){
            ribbon(m,{double(x),y-6.86},{double(x),y-5.3},.31,chalk);
            ribbon(m,{double(x),y+5.3},{double(x),y+6.86},.31,chalk);
        }
        ribbon(m,{120,y-6.7},{120,y+6.7},.25,chalk);
        for(int x:{1100,1400})ribbon(m,{double(x),y-6.7},{double(x),y+6.7},.28,amber);
        for(double x=156;x<1860;x+=200)arrow(m,{x,y-4.9},X,chalk);
    }
    ribbon(m,{520,1053},{520,1067},.41,amber);
    for(double x:{517.5,522.5})ribbon(m,{x,1053},{x,1067},.245,chalk);
    paintBoard(m,{503,1060},X,Sign::Stop,4,1.91);
    w.end({1000,1090},937,1);
    for(double r:{15.,30.,50.,100.})circle(m,{300,650,.011},r,.184,r==50?amber:chalk);
    for(int s:{-1,1})circle(m,{300.+s*45,650,.011},45,.151,mint,true);
    for(double x:{153.,183.,213.})circle(m,{x,785,.011},5.85,.15,chalk);
    for(double x=120;x<350;x+=3.1)ribbon(m,{x,844},{x,838},.106,chalk);
    ribbon(m,{120,838},{350,838},.106,chalk);
    w.end({300,650},244,1);
    for(double y=610;y<860;y+=30){
        for(int s:{-1,1})ribbon(m,{565,y+5*s},{1250,y+5*s},.161,chalk);
        stripes(m,{565,y},{1250,y},.089,amber,12,4);
        for(int i=0;i<6;i++){
            double x=595+i*100;
            for(int s:{-1,1})ribbon(m,{x,y+5*s},{x,y+3*s},.30,amber);
        }
    }
    for(auto& f:route.features){
        if(f.type!=Feature::Bar && f.type!=Feature::Curb&&f.type!=Feature::Bump)continue;
        if(f.type==Feature::Curb){
            for(int j=0;j<34;j++){
                double x=f.x+.15+.116*j;
                double y=f.y+1.27-(x-f.x)*f.spacing;
                V q={x,y+.025,f.height+.001};
                V d={.116,-.116*f.spacing,0};
                m.face(q,q+d,q+d+Y*.23,q+Y*.23,{j%6<3?0xff542du:0xf9f6e8u,Marking},Z);
            }
        }else if(f.height>0&&f.length<6){
            for(int j:{-1,1}){
                V p{f.x-.33,f.y+f.width*.48*j};
                ribbon(m,p,p-Y*(.18*j),.24,amber);
            }
        }
    }
    w.end({890,610},475,1);
    for(double y:{570.,650.,730.,810.,860.}){
        if(y!=570.)for(int s:{1,-1})ribbon(m,{1325,y+s*5.2},{1885,y+s*5.2},.165,chalk,.8,.025);
        if(y<835)for(int s:{1,-1})stripes(m,{1400,y+s*6.8},{1760,y+s*6.8},.32,amber,5,2.5);
    }
    w.end({1600,690},371,1);
    for(auto line:surfaceLane){
        double y=line.y;
        double width=y==140.?3.45:6.;
        for(int s:{1,-1})ribbon(m,{104,y+width*s},{778,y+width*s},.14,chalk);
        arrow(m,line+X*46.,X,amber);
    }
    w.end({420,275},450,1);
    for(double y=110;y<=390;y+=40){
        double onset=y<275.?1086.:1020.;
        for(int s:{1,-1})ribbon(m,{onset,y+6*s},{1340,y+6*s},.161,chalk);
        for(int i=0;i<4;i++){
            V p={1160.-i*26,y};if(y>345)p.x-=75;
            if(p.x<onset)continue;
            for(int s:{-1,1})ribbon(m,p+Y*s*5.9,p+Y*s*4.4,.25,amber);
        }
        stripes(m,{max(1040.,onset),y},{y==390?1532.:1184.,y},.108,chalk,9,3);
    }
    for(auto loc:{Location::EdgeRight,Location::EdgeLeft}){
        double y=start(loc).p.y;
        int hand=loc==Location::EdgeLeft?1:-1;
        arrow(m,{1265,y},X,chalk,.76);
        for(int s:{-1,1}){
            ribbon(m,{1340,y+6*s},{1404,y+6*s},.161,chalk);
            for(double x=1270;x<1360;x+=10.)
                ribbon(m,{x,y+3.1*s},{x,y+4.4*s},.145,amber);
        }
        stripes(m,{1268,y},{1359.,y},.076,chalk,3.,1.62);
        ribbon(m,{1357.4,y+.4625*hand},{1361.7,y+.4625*hand},.041,amber);
        ribbon(m,{1360,y-1.6*hand},{1360,y+.4625*hand},.054,chalk);
        for(double x:{1290.,1320.,1341.})arrow(m,{x,y},X,amber,.44);
    }
    for(int s:{-1,1}){
        ribbon(m,{1340,390+s*6.},{1590,390+s*6.},.156,chalk);
        ribbon(m,{1542,390+s*4.5},{1558,390+s*4.5},.38,mint);
        ribbon(m,{1550+s*8.,385.5},{1550+s*8.,394.5},.38,mint);
    }
    paintBoard(m,{1550,390},X,Sign::Service,6.5,2.17);
    w.end({1310,270},452,1);
}

namespace {
void pitBlock(Mesh& m,const Object& o){
    V c=o.center,H=o.half;
    double floor=c.z-H.z,height=2*H.z;
    // The box in Site is the outside face, including shutters and
    // corner piers. Recess the backing so a bumper meets that face.
    m.box(c,H*2.-V{.25,.24,0.},{0x9ea0a0,Trackside});
    m.box(c+Z*H.z,{H.x*2+2,H.y*2+2,.45},deep);
    m.box(c+Z*(H.z-.45),{H.x*2+.21,H.y*2+.21,.325},orange);
    int bays=std::max(2,int(2*H.x/7));
    for(int dir:{-1,1}){
        V d=Y*dir;
        for(int i=0;i<=bays;i++){
            double x=c.x-H.x+i*(2*H.x/bays);
            if(i==0)x+=.108;
            if(i==bays)x-=.108;
            m.box({x,c.y+dir*(H.y-.09),floor+2.32},{.214,.18,4.64},zinc);
        }
        for(int i=0;i<bays;i++){
            double x=c.x-H.x+(i+.5)*(2*H.x/bays),w=2*H.x/bays-.44;
            V p={x,c.y+dir*(H.y-.273),floor};
            m.box(p+Z*2.31,{w,.37,4.62},deep);
            m.box(p+Z*2.146+d*.208,{w-.45,.11,4.29},{0x42484a,Trackside});
            for(int j=0;j<7;j++)m.box(p+Z*(.37+.53*j)+d*.275,{w-.47,.04,.034},zinc);
            for(int j=0;j<4;j++)m.box(p+Z*2.94+d*.288+X*((j-1.5)*(w-.72)*.25),{(w-.75)*.233,.04,.52},{0x354752,Building});
            if(height>6){
                int stories=std::max(1,int((height-4.9)/2.75));
                double th=(height-5.8)/stories;
                for(int j=0;j<stories;j++){
                    V window=p+Z*(4.97+(j+.5)*th);
                    m.box(window,{w+.32,.42,th-.13},{0x304656,Building});
                    for(int k=0;k<4;k++)m.box(window+d*.234+X*(w*(k-1.5)/4),{.09,.11,th},deep);
                }
            }
        }
        m.box(c+Z*(4.7-H.z)+d*(H.y+1.),{H.x*2+.92,2.4,.202},deep);
        m.box(c+Z*(4.68-H.z)+d*(H.y+2.25),{H.x*2+.92,.16,.15},orange);
        if(floor>.5)for(int j:{-1,1})m.box(c+d*(H.y-.28)-Z*(c.z*.5)+X*(H.x-.73)*j,{.76,.76,c.z},deep);
        if(height>9){
            sign(m,c+Z*(H.z-2.51)+d*(H.y+.034),-X*dir*11,-Z*2.78,Sign::PG);
        }
    }
    for(int s:{1,-1}){
        V p=c+X*(s*(H.x-.104));
        for(int j=0;j<7;j++)m.box(p+Y*(H.y*.26*(j-3)),{.21,.17,height},deep);
        sign(m,p+X*(s*.121),Y*(s*7.7),-Z*1.98,Sign::PG);
    }
    if(height>9){
        V top=c+Z*H.z;
        m.cylinder(top,top+Z*8,.15,zinc,8,.046);
        m.cylinder(top+Z*7.8,top+Z*8.15,.115,redBrake,8);
        for(double k:{-1.,1.})m.box(top+Z*1.25+X*3*k,{3.4,3.8,2.29},white);
    }
}
void fence(Mesh& m,V a,V b,bool trackside=false){
    V dir=unit(b-a);double len=gap(a,b);M R=rz(angle(dir));V t=left(dir);
    for(double z:{.36,.63,.89}){
        m.box((a+b)*.5+Z*z,{len,.18,.213},trackside?white:zinc,R);
        m.box((a+b)*.5+Z*(z+.082),{len,.21,.036},white,R);
    }
    int count=max(1,int(len/4.5));
    for(int i=0;i<=count;i++)m.box(mix(a,b,double(i)/count)+Z*.51,{.124,.24,1.02},deep,R);
    if(!trackside){
        for(int i=0;i<8;i++){
            double z=1.092+i*.298;
            m.box((a+b)*.5+Z*z,{len,.036,i==7?.056:.021},zinc,R);
        }
        for(int i=0;i<=count;++i)m.box(mix(a,b,double(i)/count)+Z*2.075,{.091,.083,2.25},zinc,R);
    }
    if(trackside)for(double s=0;s<len;s+=10){
        V p=a+dir*s+Z*.61+t*.12;
        sign(m,p,dir*3.2,-Z*.68,Sign::TestLogo);
    }
}
}
void surroundings(World& w){
    auto& m=w.mesh;
    const auto& route=site();
    for(auto& o:route.objects){
        if(size_t(o.id)>=route.originalObjects)break;
        auto R=rz(o.yaw);V c=o.center,d=o.half;
        if(o.kind==Solid::Building)pitBlock(m,o);
        else if(o.kind==Solid::Fence){
            V t=d.x>d.y?X*d.x:Y*d.y;
            fence(m,c.flat()-t,c.flat()+t);
        }else if(o.edge()){
            roundedBarrier(m,o);
        }else if(o.round()){
            m.cylinder(c-Z*d.z,c+Z*d.z,d.x,orange,24);
            for(int i=0;i<8;i++){
                V a=c.flat()+Z*(i*.56+.09);
                m.cylinder(a,a+Z*.24,d.x+.002,deep,24);
            }
        }else if(o.kind!=Solid::Foam){
            m.precast(c,d*2,0xcacbc6,R);
            if(o.kind==Solid::Rail){m.box(c+Z*d.z,{d.x*2,.54,.093},deep,R);}
            else {
                for(int i=0;i<18;i++){
                    double y=(i/17.-.5)*d.y*1.94;
                    m.box(c+Y*y-X*(d.x+.012),{.022,d.y/11,d.z*1.94},i%2?orange:deep);
                }
                sign(m,c-X*(d.x+.044),Y*(-d.z*3.49),-Z*(d.z*.89),Sign::Hazard);
            }
        }
        w.end(c,norm(d)+12,3);
    }
    for(size_t i=route.passFirst;i<route.objects.size();++i){
        auto& o=route.objects[i];
        if(o.kind!=Solid::Fence||o.center.z>1.)continue;
        V e=X*o.half.x;
        fence(m,o.center.flat()-e,o.center.flat()+e);
        w.end(o.center,o.half.x+12.,3);
    }
    // Drives saved before the opening use the original two-tier fence.
    V gate{alpine::gate,1198.};
    fence(m,gate-X*9.,gate+X*9.);
    w.end(gate,14.,oldGate);
    for(const auto& prop:route.structures){
        V p=prop.p;
        switch(prop.type){
            case Furnishing::Board:
                board(m,p,heading(prop.yaw),prop.legend,prop.width,prop.height,prop.lift);
                break;
            case Furnishing::Gate:
                checkpoint(m,{p,heading(prop.yaw),0.},prop.legend,prop.width,prop.width>19.5);
                break;
            case Furnishing::Advertising:
                m.box(p+Z*.71,{27.5,.4,1.42},deep);
                for(int j:{-1,0,1})sign(m,p+X*(j*8.6)+Y*.207+Z*.713,-X*4.86,-Z*1.28,j==0?Sign::PG:Sign::TestLogo);
                break;
            case Furnishing::Lighting:
                m.cylinder(p,p+Z*13.72,.17,zinc,10,.095);
                m.box(p+Z*13.75,{4.48,.3,.23},zinc);
                for(int k=-2;k<=2;k++)m.box(p+X*(k*.81)+floodCenter,{.667,.74,.195},{white.rgb,FloodLens},rx(-.305));
                break;
        }
        w.end(p,.55*prop.width+prop.height+prop.lift+1.,prop.first>=int(route.passFirst)?passFittings:3);
        if(prop.first>=int(route.trailFirst))w.chunks.back().revision=1;
        if(prop.type==Furnishing::Board){
            for(int id:{prop.first+2,prop.first+4}){
                const auto& pad=route.objects.at(id);
                double extra=pad.half.z*2.-.138;
                if(extra>.0001){
                    m.box({pad.center.x,pad.center.y,p.z-extra*.5},
                          {pad.half.x*2.,pad.half.y*2.,extra},deep);
                }
            }
            if(w.mark!=m.indices.size()){
                w.end(p,.55*prop.width+1.,farm::signFoot);
                if(prop.first>=int(route.trailFirst))w.chunks.back().revision=1;
            }
        }
    }
    for(size_t i=0;i<route.markers.size();i++){
        auto& def=route.markers[i];
        marker(m,def,{def.foot,rz(def.yaw)});
        w.end(def.foot,def.height()+.4,markerGroup+int(i));
    }
    for(size_t i=0;i<route.posts.size();i++){
        auto& def=route.posts[i];
        marker(m,def,{def.foot,rz(def.yaw)});
        w.end(def.foot,def.height()+.4,postGroup+int(i));
    }
}

void landscapes(World& w){
    // Layered horizon. Continue the site datum beyond the perimeter fence.
    mountain(w);
    // Renderer draws the forest in instanced groups from the active survey.
    farm::generate(w);
}
namespace {
void trialMarks(const Game& g,Mesh& m){
    // Course paint only. Never put an uncollidable arch across the road.
    using R=series::Rule;
    const auto& a=g.attempt;
    const auto& t=a.goal();
    if(t.route.empty())return;
    const int nextGate=g.reviewing?a.nextAt(g.playHead):a.next;
    const auto& gate=t.route[min(nextGate,int(t.route.size())-1)];
    const V car=g.shown().frame().p;
    const Paint paint{0x2defc8,Marking},edge{0x183f45,Marking};
    auto bar=[&](V at,V span,double width,Paint p=Paint{0x2defc8,Marking}){
        ribbon(m,at-span,at+span,width,p,.32,.022);
    };
    if(t.rule==R::Reverse){
        V q=gate.at;
        for(int s:{1,-1}){
            bar(q+X*(s*1.72),Y*3.1,.145);bar(q+Y*(s*3.1),X*1.72,.145);
            bar(q+X*(s*1.27),X*.45,.275,chalk);
        }
        arrow(m,q+Y*4.77,-Y,paint,.7);
        bar(q,X*.65,.12);bar(q,Y*.65,.12);
        return;
    }
    if(t.rule==R::Drift){
        for(int s:{1,-1}){
            V q={230.,270.+20.*s};
            stripes(m,q,q+X*415.,.28,paint,5.,3.6);
            bar(q+X*(s==1?415.:0.)-Y*20.*s,Y*20.,.2);
        }
        return;
    }
    if(t.rule==R::Impact){
        V q=gate.at;
        stripes(m,q-X*100.,q-X*3.,.13,paint,4.2,2.1);
        for(int s:{-1,1}){
            bar(q-X*7.+Y*(s*gate.radius),X*6.,.12);
            bar(q-X*4.+Y*(s*3.),Y*1.4,.28);
        }
        return;
    }
    if(t.rule==R::Stop||t.rule==R::Pedal){
        V q=gate.at;
        bar(q,Y*t.corridor,.88,edge);
        ribbon(m,q-Y*t.corridor,q+Y*t.corridor,.37,paint,.8,.034);
        for(int s:{-1,1}){
            for(int i=-3;i<=3;i++)
                bar(q+X*(i*5.)+Y*(s*(t.corridor-.45)),Y*.45,.18,chalk);
            for(double d:{100.,70.,50.,30.,15.})
                arrow(m,q-X*d+Y*(s*(t.corridor*.77)),X,paint,.62);
        }
        return;
    }
    V prev=nextGate?t.route[nextGate-1].at:t.spawn.p;
    double distance=0;
    for(int k=nextGate;k<min(nextGate+12,int(t.route.size()));++k){
        auto& next=t.route[k];V q=next.at,d=q-prev;
        bool first=k==nextGate,last=k+1==int(t.route.size());
        if(distance>142.)break;
        double length=norm(d);
        distance+=length;
        if(length>13.){
            int marks=clamp(int(length/11.),1,9);
            for(int i=1;i<=marks;i++){
                V mid=mix(prev,q,double(i)/(marks+1));
                if(gap(mid,car)>147.)continue;
                double amount=double(i)/(marks+1);
                V dir=unit(d);
                if(k&&length<46.){
                    V enter=t.route[k-1].axis,exit=next.axis;
                    mid+=amount*(1.-amount)*length*((1.-amount)*enter-amount*exit+(2.*amount-1.)*dir);
                    dir=unit(mix(enter,exit,amount));
                }
                V across=left(dir);
                for(int s:{-1,1})
                    ribbon(m,mid+dir*.68,mid-dir*.53+across*(s*.61),.155,paint,.265,.022);
            }
        }
        if(gap(q,car)<215.){
            V x=next.axis,y=left(x);
            double size=max(.53,next.radius),tip=min(.81,.45*size);
            for(double s:{-1.,1.}){
                V corner=q+y*s*size;
                bar(corner-x*.64,x*.64,.22,first?paint:chalk);
                bar(corner-y*s*tip*.5,y*tip*.5,.24,first?paint:chalk);
            }
            if(first||last)bar(q,y*(size-tip),last?.34:.084,first?paint:chalk);
        }
        prev=q;
    }
}
}
void movingParts(const Game& g,Effects& fx,V eye,bool small){
    auto& c=g.shown();const auto& a=c.state;
    auto& m=fx.hardware;m.clear();fx.marks.clear();fx.particles.clear();
    if(g.mode==Mode::Trials&&!g.lab&&(g.reviewing||!g.progress.result.ended))trialMarks(g,m);
    auto pose=c.frame();
    if(a.markers.count)for(size_t i=0;i<site().markers.size();i++){
        if(!a.markers.displaced(int(i)))continue;
        auto& def=site().markers[i];Pose moved=a.markers.pose(def,int(i));
        if(norm2(moved.p-pose.p)<sq(420.))marker(m,def,moved,a.driven.face(int(i)));
    }
    if(a.posts.count)for(size_t i=0;i<site().posts.size();i++){
        if(!a.posts.displaced(int(i)))continue;
        auto& def=site().posts[i];Pose moved=a.posts.pose(def,int(i));
        if(norm2(moved.p-eye)<sq(420.))marker(m,def,moved);
    }
    // The preview hides the car, but it still needs every marker in
    // both shadow maps. Keep these out of the wheels and hardware batch.
    fx.targets.clear();
    for(auto bits=a.bundles.live;bits;bits&=bits-1){
        int k=std::countr_zero(bits);
        const auto& o=site().objects[site().bundles[k]];
        stackMesh(fx.targets,o,a.bundles.stacks[k]);
    }
    const auto& lane=builder::placed(c.spec.road.track);
    lane.each([&](int id){
        auto& def=lane.at(id);auto moving=a.markers.pose(def,id);
        if(norm2(moving.p-eye)<sq(420.))marker(fx.targets,def,moving,a.driven.face(id));
    });
    auto& o=site().objects[3]; // Deformable yard target.
    double crush=a.shell.barrierCrush;
    V half=o.half-X*(crush*.5),center=o.center+X*(crush*.5);
    m.box(center,half*2,{0x597784,Trackside});
    for(int i=-5;i<=5;i++)m.box(center-X*(half.x+.007)+Y*(i*.58),{.019,.348,1.21},i%2?white:deep);
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];if(w.detached)continue;
        int s=side(i);auto geo=geometry(w,i,a.rack.travel);
        V hub=geo.point;V top=hub+V{-.023,-s*.104,.195},lower=hub+V{.013,-s*.066,-.118};
        V upper=w.datum(i)+V{-.047,-s*.233,.45};
        auto rod=[&](V a,V b,double r,Paint color=steel){m.cylinder(pose*a,pose*b,r,color,7);};
        rod(lower,top,.033,black);
        rod(upper,lower,.028,steel);
        rod(upper,mix(upper,lower,.53),.046,black);
        rod(geo.inner,geo.outer,.0138,abs(w.damage.tie)>.0005?orange:steel);
        for(int j:{-1,1}){
            rod(w.datum(i)+V{j*.212,-s*.52,-.082},lower,.021);
            rod(w.datum(i)+V{j*.155,-s*.393,.226},top,.018);
        }
        if(!small){
            V ax=unit(upper-lower),t=unit(cross(ax,X),Y),b=cross(ax,t);
            std::vector<V> path;
            for(int j=0;j<47;j++){
                double u=j/46.;path.push_back(pose*(mix(lower,upper,.31+u*.58)+(t*cos(u*pi*10)+b*sin(u*pi*10))*.073));
            }
            m.line(path,.008,black,4);
        }
    }
    if(g.studying()&&g.study->stage!=Comparison::Impact){
        auto& study=*g.study;
        auto ribbon=[&](const Trace& trace,RGB color){
            fx.marks.alpha=.85;
            int k=min(study.index,trace.end());
            auto point=[&](int i){
                V p=trace.data[i].pose.pose.p+study.translation();
                return p.flat()+Z*.005;
            };
            for(int j=max(0,k-838);j<k;j+=4){
                V p=point(j),q=point(min(k,j+4));
                V side=.055*unit(left(q-p),Y);
                fx.marks.face(p-side,p+side,q+side,q-side,{color,TrailMark},Z);
            }
        };
        if(study.ghost)ribbon(study.left(),0x76fded);
        ribbon(study.right(),0xff6a26);
    }
    if(!g.studying()&&!g.lab)wheelWake(g,fx,eye);
}
}
