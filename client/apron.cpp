#include "pavement.hpp"
namespace pg::art {
using namespace paving;
namespace {
constexpr Paint tangerine{0xff7415,Trackside},blue{0x1175dc,Trackside},
    ivory{0xfffbec,Trackside},rim{0x182634,Trackside},signal{0xffb019,Trackside},
    blueLine{0x2384dc,Marking},scarlet{0xf04730,Marking},ink{0x243245,Marking};
Paint shell(int paint){
    return paint==apron::Amber?tangerine:paint==apron::White?ivory:blue;
}
// Rounded injection-moulded edges, two reflective collars and inset plugs.
// Keep the outside of the rolled rims on the contact profile.
void drum(Mesh& m,const LooseMarker& def){
    bool tall=def.type==MarkerType::Pin;
    int n=tall?18:24;
    double h=def.height(),r=def.radius(),s=def.scale,fillet=.038*s;
    Paint body=shell(def.flag);
    Paint band=def.flag==apron::White?tangerine:ivory;
    auto join=[&](double z,double a,double z1,double b,Paint color){
        auto first=uint32_t(m.vertices.size());
        for(int i=0;i<n;++i){
            V d=heading(i*(2*pi/n)),normal=unit(d*(z1-z)+Z*(a-b));
            m.vertex(d*a+Z*z,normal,color);m.vertex(d*b+Z*z1,normal,color);
        }
        for(int i=0;i<n;i++){
            int u=first+i*2,v=first+((i+1)%n)*2;
            m.quad(u,v,v+1,u+1);
        }
    };
    for(int j:{0,1}){
        auto edge=[&](double z,double a,double end,double b,Paint c){
            if(j)join(h-end,b,h-z,a,c);
            else join(z,a,end,b,c);
        };
        Paint cap=j?body:rim;
        edge(.011*s,0.,.011*s,r-fillet*1.35,cap);
        edge(.011*s,r-fillet*1.35,0.,r-fillet,cap);
        for(int i=0;i<3;i++){
            double a=pi*.5*i/3.,b=a+pi/6.;
            edge(fillet*(1.-cos(a)),r-fillet*(1.-sin(a)),
                 fillet*(1.-cos(b)),r-fillet*(1.-sin(b)),i==1?rim:cap);
        }
        edge(fillet,r,.074*s,r,cap);
        edge(.074*s,r,.088*s,r-.009*s,cap);
    }
    const double b=r-.009*s;
    double last=.088*s,lastR=b;
    auto row=[&](double f,double rad,Paint mat){
        join(last,lastR,h*f,rad,mat);last=h*f;lastR=rad;
    };
    row(.148,b,body);row(.16,r,body);row(.173,r,rim);row(.185,b,body);
    row(.215,b,body);row(.291,b,band);row(.315,b,body);row(.334,b,band);
    row(.680,b,body);row(.699,b,band);row(.719,b,body);row(.805,b,band);
    row(.825,b,body);row(.837,r,body);row(.85,r,body);row(.862,b,body);
    join(last,b,h-.088*s,b,body);
    for(double factor:{-.46,.46}){
        V p=Z*(h-.012*s)+X*(factor*r);
        m.cylinder(p,p+Z*(.009*s),r*.172,rim,10);
        m.cylinder(p+Z*(.009*s),p+Z*(.011*s),r*.119,band,8);
    }
    // A wide white V on amber drums and a pair of white bars on blue.
    // These are also distinguishable in a monochrome view.
    if(def.flag==apron::White)return;
    for(int j=0;j<4;j++)for(int k=0;k<8;k++){
        auto point=[&](int i,double y){
            double x=(i-4.)/4.;
            return heading(j*pi*.5+x*.489)*(b+.003*s)+Z*(h*y);
        };
        if(def.flag==apron::Amber){
            double y=.422+abs(k-4.)*.021,z=.422+abs(k-3.)*.021;
            m.face(point(k,y),point(k+1,z),point(k+1,z+.087),point(k,y+.087),ivory);
        }else for(double y:{.413,.536})
            m.face(point(k,y),point(k+1,y),point(k+1,y+.062),point(k,y+.062),ivory);
    }
}
// The colored panels follow the ball's actual orientation. The curling
// target and the shot camera make the last few revolutions visible.
void sphere(Mesh& m,const LooseMarker& def){
    double radius=def.radius();
    V center=Z*radius;
    constexpr int n=48;
    Paint cover=shell(def.flag),accent=def.flag==apron::Amber?signal:Paint{0x3fc9ff,Trackside};
    auto surface=[&](double u,double v){
        double a=v*pi*.5;
        return heading(u*2.*pi/n+.61*sin(1.84*a))*cos(a)+Z*sin(a);
    };
    auto belt=[&](double lo,double hi,int kind){
        for(int k=0;k<n;++k){
            int section=k%8;
            Paint c=kind==1?rim:kind==2?ivory:kind==3?accent:
                section==0?ivory:section==1?accent:(section==7&&k/8%3==1)?rim:cover;
            V a=surface(k,lo),b=surface(k+1,lo),d=surface(k,hi),e=surface(k+1,hi);
            auto first=m.vertex(center+a*radius,a,c);
            m.vertex(center+b*radius,b,c);m.vertex(center+e*radius,e,c);m.vertex(center+d*radius,d,c);
            m.quad(first,first+1,first+2,first+3);
        }
    };
    for(int s:{-1,1}){
        auto strip=[&](double a,double b,int c){belt(s>0?a:-b,s>0?b:-a,c);};
        strip(0.,.012,1);strip(.012,.036,2);
        for(int j=0;j<15;j++)strip(.036+.048*j,.036+.048*(j+1),0);
        strip(.756,.778,1);strip(.778,.834,2);strip(.834,.86,1);
        strip(.86,.917,3);strip(.917,.971,3);strip(.971,1.,1);
    }
}
const Mesh& propMesh(const LooseMarker& m){
    // The Apron's blue goal posts are 34% taller than the blue pins
    // in the lane editor. Give them separate meshes to match the
    // scales used by collision and the reversing camera.
    static const auto assets=[]{
        std::array<Mesh,9> result;
        drum(result[8],{MarkerType::Pin,{},0.,1.,apron::Blue});
        for(auto& d:site().markers)if(d.movableTest()){
            int k=d.ball()?d.flag-1:d.type==MarkerType::Pin?d.flag+4:d.flag+1;
            if(result[k].vertices.empty()){
                if(d.ball())sphere(result[k],d);
                else drum(result[k],d);
            }
        }
        return result;
    }();
    if(m.type==MarkerType::Pin&&m.flag==apron::Blue&&m.scale==1.)return assets[8];
    return assets[m.ball()?m.flag-1:m.type==MarkerType::Pin?m.flag+4:m.flag+1];
}
}
void apronProp(Mesh& mesh,const LooseMarker& def,Pose pose,const MarkerLoads::Face* pressure){
    const auto start=mesh.vertices.size();
    mesh.append(propMesh(def),pose);
    if(!pressure||!pressure->depth)return;
    // A soft cap through the measured indentation. Keep the opposite
    // side and the rolling markings in place. On a cylinder the crease
    // decays up the side wall away from the contact height.
    V n=pressure->normal.value(),z=pose.r.c;
    bool side=!def.ball()&&abs(dot(z,n))<.8;
    if(side)n=unit(reject(n,z));
    double radius=def.radius();
    V center=pose.p+z*def.balance();
    double reach=radius;
    if(!def.ball()&&!side){
        double bead=.038*def.scale,h=dot(n,z);
        reach=norm(reject(n,z))*(radius-bead)+bead+
              abs(h)*((h<0?def.balance():def.height()-def.balance())-bead);
    }
    const double depth=min(double(pressure->depth),reach*.89);
    const double lip=min(depth*.48,reach*.061);
    if(lip<1.e-6)return;
    for(size_t i=start;i<mesh.vertices.size();i++){
        auto& v=mesh.vertices[i];
        V p=v.p,offset=p-center;
        double dz=side?dot(offset,z)-pressure->height:0.;
        double bend=side?1./(4.2*radius):0.;
        double x=dot(offset,n)-(reach-depth+bend*dz*dz);
        if(x<=-lip)continue;
        // A differentiable transition gives the rim a moving highlight
        // without sharp rings or inverted normals at full compression.
        double t=sat(.5+x/(2.*lip)),stroke=x>=lip?x:lip*t*t;
        V normal=v.n;
        v.p=p-n*stroke;
        v.n=unit(normal*(1.-t)+(n-z*(2.*dz*bend))*(t*dot(normal,n)),n);
    }
}
void apronLines(World& w){
    using E=apron::Event;
    auto& m=w.mesh;
    auto line=[&](V a,V b,double width,Paint p){ribbon(m,a,b,width,p,6.,.013);};
    auto label=[&](V p,Sign id,double w=4.8,double h=1.6){
        sign(m,on(p,.019),-Y*w,-X*h,id);
    };
    auto ring=[&](V p,double r,double width,Paint color,bool broken=false){
        circle(m,on(p,.015),r,width,color,broken);
    };
    for(int i=0;i<apron::count;i++){
        auto& t=apron::tests[i];
        auto a=start(apron::location(i)).p,b=t.at;
        auto event=E(i);
        auto d=unit(t.end-b);
        auto finish=t.end+X*(event==E::Curl?11.:event==E::Colors?3.:9.);
        label(a+X*11.,Sign(int(Sign::Sweep)+i),5.28,2.1);
        for(int s:{1,-1}){
            V offset=Y*(s*6.86);
            line(a+offset,{finish.x,a.y+offset.y},.16,chalk);
            line(a+offset,a+offset*.67,.21,chalk);
            for(double x=a.x+15.;x<b.x-3.;x+=5.){
                bool big=x+7.>b.x;
                line({x,a.y+s*(big?2.16:3.26)},{x,a.y+s*4.8},big?.2:.12,big?amber:chalk);
            }
            // Chevrons bookend the last three metres of the approach.
            for(double x:{-6.,-4.1,-2.2})
                line(b+V{x,s*3.87},b+V{x+.97,s*2.15},.34,amber);
        }
        stripes(m,a+X*14.,b-X*4.,.106,chalk,4.,2.);
        if(t.line){
            V stop={t.line,b.y};
            line(stop-6.8*Y,stop+6.8*Y,.47,scarlet);
            line(stop-6.8*Y-X*.35,stop+6.8*Y-X*.35,.139,chalk);
            for(int j:{-1,1})label(stop-X*1.3+Y*(j*4.51),Sign::Stop,2.9,1.05);
            for(int j=-7;j<=7;j++)
                line(stop+X*.36+Y*(.84*j),stop+X*1.24+Y*(.84*j+.54),.213,scarlet);
        }
        if(apron::ballEvent(i)){
            ring(b,1.03,.12,chalk);
            ring(b,1.26,.083,amber,true);
            stripes(m,b+d*1.79,t.end-d*(event==E::Curl?7.2:1.75),.126,mint,3.8,2.);
        }
        switch(event){
        case E::Sweep:case E::Bowl:{
            V p=event==E::Sweep?b:t.end;
            for(int j:{-1,1}){
                line(p-X*1.59,p+X*4.02+Y*(j*3.06),.159,chalk);
                line(p+X*4.02+Y*(j*3.06),p+X*4.02,.16,chalk);
            }
            for(int x=0;x<4;x++)for(int y=0;y<=x;y++)
                ring(p+apron::drum(x,2*y-x),.43,.088,amber);
            break;
        }
        case E::Chain:
            for(int k=0;k<t.size;k++)ring(apron::pin(k),.20,.055,k%5?chalk:amber);
            ring(apron::pin(15),.77,.093,mint);
            break;
        case E::Kick:{
            for(int s:{-1,1})line(t.end+Y*(s*.50),t.end+Y*(s*4.41),.32,blueLine);
            line(t.end-Y*.50,t.end+Y*.50,.32,amber);
            for(int s:{-1,1}){
                ring(t.end+Y*(s*4.3),.504,.185,blueLine);
                line(t.end+Y*(s*4.3),t.end+Y*(s*4.3)+X*3.9,.213,chalk);
            }
            line(t.end+Y*4.3+X*3.9,t.end-Y*4.3+X*3.9,.213,chalk);
            arrow(m,t.end+X*2.4,-X,amber,.509);
            break;
        }
        case E::Curl:{
            for(double r:{1.,3.,apron::curlRadius}){
                ring(t.end,r-.26,.41,r==1.?scarlet:r==3.?mint:blueLine);
                ring(t.end,r-.025,.05,chalk);
            }
            for(int s:{-1,1})for(V d:{X,Y})
                line(t.end+d*(s*1.15),t.end+d*(s*6.26),.125,chalk);
            ring(t.end,.18,.31,chalk);
            break;
        }
        case E::Colors:
            for(int k=0;k<7;k++){
                V a=b+X*(k*16.8);
                V offset=Y*(apron::sequence[k]*1.44);
                ring(a+offset,.63,.22,amber);
                ring(a-offset,.63,.22,blueLine);
                arrow(m,a+offset-X*3.71,X,amber,.73);
                for(double s:{-1.,1.})line(a-offset+X*(s*.314)+Y*.27-X*3.66,
                    a-offset-X*(s*.314)-Y*.27-X*3.66,.19,blueLine);
            }
            for(int j=0;j<3;j++)for(int k=-10;k<10;k++)
                line(t.end+V{(j-1)*.52,k*.538},t.end+V{(j-1)*.52,(k+1)*.538},.52,(j+k)%2?ink:chalk);
            break;
        case E::Count:break;
        }
        w.end(mix(a,finish,.5),.5*gap(a,finish)+12.,apronGroup);
    }
}
} // namespace pg::art
