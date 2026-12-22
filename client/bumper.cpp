#include "skin.hpp"

namespace pg::art {
V beamCentroid(const FrameDef& def,const ImpactFrame& hit,int j,bool upper){
    int i=def.frontBumpers[!upper].first+j;
    V shift=pg::travel(hit,i);
    // Keep the outside flange behind the pressure surface as the bumper
    // cover closes onto the reinforcement and becomes the outer skin.
    double pinch=smooth(.008,.118,-shift.x);
    return def.patch[i].at+shift-X*((upper?.056:.030)*pinch);
}
namespace {
using ZN=Zone;
constexpr Paint extrusion{0xadb3ba,Brushed},blackCoat{0x252932,Trim},edge{0x44484c,Matte},
                eps{0x34383b,BeadFoam},plug{0x17181a,Trim},bore{0x080a0b,Matte};
// A section plane travels down the bent neutral axis. Both adjacent
// spans use its vertices so no daylight appears at a plastic hinge.
struct SectionPlane {
    V at,n,t,up;
    V operator()(double x,double y,double z)const{return at+n*x+t*y+up*z;}
    M axes()const{return {n,t,up};}
};
void bolt(Mesh& m,V p,V up,double r,Paint coat=steel){
    m.cylinder(p-up*.0008,p+up*.0021,r*1.35,coat,12);
    m.cylinder(p+up*.002,p+up*(r+.001),r,coat,6,.912*r);
    m.cylinder(p+up*(r+.001),p+up*(r+.00115),.373*r,bore,6);
}
struct Shape {
    static constexpr int mid=7;
    // The reinforcement and lower beam each have fifteen sampled
    // stations, indexed from vehicle right to left.
    std::array<V,15> centre;
    std::array<bool,14> broken{};
    const FrameDef& def;
    const ImpactFrame& hit;
    bool upper,rear;
    const FrameDef::Bumper& source;
    Shape(const FrameDef& d,const ImpactFrame& f,bool high,bool aft=false)
        :def(d),hit(f),upper(high),rear(aft),source(aft?d.rearBumper:d.frontBumpers[!high]){
        for(int j=0;j<=2*mid;j++){
            if(rear){
                int i=source.first+j;
                centre[j]=d.patch[i].at+travel(f,i);
            }else centre[j]=beamCentroid(d,f,j,high);
            if(j<2*mid)broken[j]=f.failure[source.spans[j]]==255;
        }
    }
    V dir(int j)const{
        auto span=[&](int i){return unit(centre[i+1]-centre[i],Y);};
        if(j==0||broken[j-1])return j==mid*2?Y:span(j);
        if(j==mid*2||broken[j])return span(j-1);
        return unit(span(j-1)+span(j),Y);
    }
    SectionPlane at(double q)const{
        q=clamp(q,0.,double(mid*2));
        int j=min(mid*2-1,int(q));double w=q-j;
        V a=centre[j],b=centre[j+1];
        V t0=dir(j),t1=dir(j+1);
        double h=norm(b-a);
        V c=mix(a,b,w)+w*(1.-w)*((1.-w)*(t0*h-(b-a))-w*(t1*h-(b-a)));
        V t=unit(mix(t0,t1,w),Y);
        V n=unit(cross(t,abs(t.z)<.899?Z:X),X),z=cross(n,t);
        return {c,n,t,z};
    }
    double position(double y)const{return mid+mid*y/(rear?.67:upper?.681:.632);}
    bool split(double q)const{return broken[clamp(int(q),0,mid*2-1)];}
    void metal(Mesh& m)const{
        Paint paint=upper?extrusion:blackCoat;
        double r=upper?.038:.026,h=upper?.057:.024,wall=upper?.0029:.002;
        // Chamfered outside corners, thin return lips, and parallel webs
        // inside the extrusion. An open span exposes its torn wall thickness.
        auto section=[&](double q,double fold,bool close,V* p){
            auto u=at(q);
            V b=u.at;
            V x=u.n*(r+fold*.38),z=u.up*(h-fold*.33);
            V ax=u.n*.004,az=u.up*.004;
            V v[]={b-x-z+ax,b-z-u.up*fold,b+x-z-ax,b+x-z+az,b+x+u.n*fold,b+x+z-az,
                   b+x+z-ax,b+z+u.up*fold,b-x+z+ax,b-x+z-az,b-x-u.n*fold,b-x-z+az};
            for(int j=0;j<12;j++){
                p[j]=v[j];
                if(close){
                    int k=(j+1)%12;
                    V normal=unit(cross(u.t,v[k]-v[j]),Z);
                    m.face(v[j],v[k],v[k]+normal*wall,v[j]+normal*wall,paint);
                }
            }
        };
        for(int j=0;j<2*mid;j++){
            auto dist=norm(centre[j+1]-centre[j]);
            auto span=source.spans[j];
            double length=def.links[span].length;
            double set=clamp(min(length-dist,-double(hit.extension[span])),0.,length);
            double bend=min(.013,.41*sqrt(set*(2.*length-set)))*smooth(.001,.012,set);
            V prev[12],next[12];
            for(int k=0;k<=4;k++){
                if(broken[j]&&k==2)continue;
                double t=k*.25;
                double wave=(k==3?-1.:1.)*bend*(k%2?1.:0.)*(j%2?-1.:1.);
                bool edge=(j==0&&k==0)||(j==2*mid-1&&k==4)||(broken[j]&&(k==1||k==3));
                section(j+t,wave,edge,next);
                if(k&&!(broken[j]&&k==3)){
                    for(int i=0;i<12;i++){
                        int d=(i+1)%12;
                        m.face(prev[i],prev[d],next[d],next[i],paint);
                    }
                    if(upper)for(double s:{.33,.67})
                        m.face(mix(prev[11],prev[9],s),mix(prev[3],prev[5],s),
                               mix(next[3],next[5],s),mix(next[11],next[9],s),extrusion);
                    else m.face(prev[4],prev[10],next[10],next[4],blackCoat);
                }
                std::copy_n(next,12,prev);
            }
        }
        if(rear)return;
        for(int s:{1,-1}){
            double q=position(s*(upper?.486:.487));
            auto u=at(q);
            V n=u.n,up=u.up;
            m.box(u(-r-.005,0,0),{.012,.133,2*h+.02},paint,u.axes());
            for(int k:{-1,1}){
                V corner=u(-r-.006,.039*k,0);
                if(upper){
                    m.box(corner+up*(h+.006),{.066,.046,.006},extrusion,u.axes());
                    m.box(corner-up*(h+.006),{.066,.046,.006},extrusion,u.axes());
                    V pin=corner+n*.008;
                    bolt(m,pin+up*(h+.009),up,.0111);
                    bolt(m,pin-up*(h+.009),-up,.0111);
                }else{
                    m.box(corner+up*.033,{.018,.032,.039},blackCoat,u.axes());
                    bolt(m,corner+n*.009+up*.037,n,.0076);
                }
            }
            if(!upper){
                for(int l=1;l<10;l++){
                    auto a=at(mid+s*.67*l);
                    m.box(a(.026,0,-.009),{.003,.014,.017},bore,a.axes());
                    m.box(a(.026,0,-.002),{.005,.014,.002},edge,a.axes());
                }
            }
            if(upper){
                for(int l:{0,1,2}){
                    auto a=at(position(s*(.299+.123*l)));
                    V p=a(r+.0002,.004,0.);
                    m.cylinder(p,p+a.n*.0004,.006,edge,10);
                    m.cylinder(p+a.n*.0003,p+a.n*.0006,.0025,bore,10);
                }
                if(s==1){
                    auto a=at(position(.606));V p=a(r,0,.002);
                    m.cylinder(p-a.n*.001,p+a.n*.001,.028,bore,26);
                    m.ring(p+a.n*.002,a.n,.027,.0026,extrusion,24,5);
                    m.ring(p+a.n*.002,a.n,.017,.0021,edge,20,5);
                }
            }
        }
        if(!upper)return;
        // Sensor bracket straddling the upper flange, out of the foam.
        auto u=at(mid);V up=u.up;
        m.box(u(.004,0,.058),{.061,.12,.004},blackCoat,u.axes());
        m.box(u(.004,0,.07),{.037,.044,.023},plug,u.axes());
        m.box(u(.017,-.012,.073),{.016,.031,.013},steel,u.axes());
        for(int s:{1,-1})bolt(m,u(.013,.044*s,.061),up,.006);
        std::vector<V> wire;
        for(int k=0;k<=15;k++){
            double q=mid-.22*k;
            if(split(q))break;
            wire.push_back(at(q)(-.017,0,.065+.007*sin(.6*k)));
        }
        if(wire.size()>1)m.line(wire,.004,blackCoat,6);
    }
};

struct CushionStrip {
    static constexpr int cols=19,mid=9;
    struct Pad {double depth=0,pressure=0,weight=0;};
    std::array<Pad,cols> pads{};
    explicit CushionStrip(const Shape& beam){
        const auto& d=beam.def;auto& hit=beam.hit;
        for(size_t j=0;j<d.foam.size();++j){
            auto& pad=d.foam[j];
            auto& face=d.patch[pad.a];
            if(face.zone!=ZN::Nose)continue;
            int k=clamp(mid+int(std::round(face.at.y/.075)),0,cols-1);
            auto& out=pads[k];
            auto& u=hit.foam[j];
            out.weight+=pad.area;
            out.pressure+=pad.area*u.strain;
            if(hit.shed[pad.a]||hit.shed[pad.b]||u.strain>=float(Absorber::release))continue;
            V a=pg::travel(hit,pad.a),b=pg::travel(hit,pad.b);
            double squeeze=sat((dot(b-a,pad.axis)-pad.clearance)/pad.depth);
            double residual=u.strain-Absorber::recovery(u.strain,Absorber::sample(u.strain));
            out.depth+=pad.area*pad.depth*(1.-max(squeeze,residual));
        }
        for(auto& p:pads)if(p.weight>0){p.depth/=p.weight;p.pressure/=p.weight;}
    }
    Pad sample(double y)const{
        double q=clamp(mid+y/.075,0.,double(cols-1));
        int k=min(cols-2,int(q));
        double t=q-k;
        return {mix(pads[k].depth,pads[k+1].depth,t),mix(pads[k].pressure,pads[k+1].pressure,t)};
    }
    void form(Mesh& m,const Shape& beam)const{
        // Twelve edges define the rounded foam crown, inset pressure-tube
        // channel and tapered lower skirt. Span ends close independently
        // when a group of crushed pads has been pushed clear of the seam.
        constexpr int edges=12;
        struct Slice {
            V p[edges];
            V wire;
            bool intact;
            double load;
        };
        auto section=[&](double y){
            auto pad=sample(y);
            double q=beam.position(y);
            auto u=beam.at(q);
            double center=smooth(.137,.094,abs(y)),ramp=smooth(.5,.67,abs(y));
            double h=.063-.022*ramp,top=h-.016*center;
            double d=max(.003,pad.depth);
            double bead=.0038*pad.pressure*sin(y*247);
            double back=.036;
            auto p=[&](double depth,double z){return u(back+depth*d+bead*depth,0,z);};
            V wire=p(.973,-.015);
            return Slice{{p(0,-h),p(.73,-h),p(.939,-h+.006),p(.99,-h+.014),
                p(1.,-.021),p(.91,-.017),p(.91,-.011),p(1.,-.007),
                p(1.,top-.011),p(.97,top-.004),p(.892,top),p(0,top)},
                wire,d>.004&&!beam.split(q),pad.pressure};
        };
        std::vector<V> wire;
        constexpr int count=112;
        Slice last{};
        auto cap=[&](Slice a){
            V c=.5*(a.p[0]+a.p[9]);
            for(int j=0;j<edges;j++)m.triangle(c,a.p[j],a.p[(j+1)%edges],eps);
        };
        for(int i=0;i<=count;i++){
            double y=1.362*(double(i)/count-.5);
            auto s=section(y);
            if(last.intact&&s.intact){
                for(int j=0;j<edges;j++){
                    int k=(j+1)%edges;
                    auto paint=j==5?bore:eps;
                    paint.rgb=tint(paint.rgb,1.-s.load*.16);
                    m.face(last.p[j],last.p[k],s.p[k],s.p[j],paint);
                }
            }
            if(s.intact&&!last.intact)cap(s);
            if(s.intact)wire.push_back(s.wire);
            if((!s.intact&&last.intact)||i==count){
                cap(i==count&&s.intact?s:last);
                if(wire.size()>1)m.line(wire,.0042,plug,7);
                wire.clear();
            }
            last=s;
        }
        for(int sign:{1,-1}){
            for(double y:{.182,.638}){
                auto s=section(y*sign);if(!s.intact)continue;
                auto u=beam.at(beam.position(y*sign));
                V p=s.p[7]+u.up*.025;
                m.cylinder(p-u.n*.003,p+u.n*.002,.014,plug,14);
                m.cylinder(p+u.n*.001,p+u.n*.004,.0077,edge,10);
                m.cylinder(p+u.n*.004,p+u.n*.005,.0046,plug,10);
            }
            auto q=section(.588*sign);
            if(q.intact){
                auto u=beam.at(beam.position(.588*sign));
                m.box(q.wire,{.012,.045,.02},plug,u.axes());
                m.box(q.wire+u.n*.005,{.007,.015,.013},{0x726760,Matte},u.axes());
            }
        }
    }
};
}
void frontAssembly(const ImpactFrame& hit,Mesh& m,bool foam){
    auto& d=frameDef();
    Shape beam(d,hit,true);
    beam.metal(m);
    Shape(d,hit,false).metal(m);
    if(foam)CushionStrip(beam).form(m,beam);
}
void rearAssembly(const ImpactFrame& hit,Mesh& m){
    auto& d=frameDef();
    Shape beam(d,hit,true,true);
    constexpr Paint electrocoat{0x6a6d70,Primer},returns{0x44484a,Primer},joint{0x89857e,Matte};
    // Three rows along the rear closure. The flange follows the floor,
    // the middle of the stamping and the sill independently. Using the
    // end panel here keeps the folded steel on the car after a clip fails.
    auto shift=[&](double y,double z){
        auto row=[&](int k){
            double q=4.+4.*clamp(y/(k==2?.415:.436),-1.,1.);
            int i=min(7,int(q)),j=d.rearWall+9*k+i;
            return mix(travel(hit,j),travel(hit,j+1),q-i);
        };
        return mix(mix(row(2),row(0),smooth(.308,.455,z)),row(1),smooth(.455,.602,z));
    };
    auto sheet=[&](double y,double z){
        double u=abs(y);
        double rib=.009*smooth(.337,.389,z)*smooth(.603,.544,z)*
                   smooth(.424,.382,u)*smooth(.16,.66,cos(y*55.));
        double x=-.624-.042*smooth(.515,.608,z)-.009*smooth(.389,.312,z)+rib
                +.128*smooth(.552,.816,u);
        return V{x,y,z}+shift(y,z);
    };
    // The upper return runs under the carpet, then rises outside the
    // load floor into the two lamp pockets.
    auto crown=[](double u){return .529+.233*smooth(.524,.641,u)-.111*smooth(.68,.81,u);};
    auto bottom=[](double u){return .301+.087*smooth(.595,.799,u);};
    V prev[14];
    std::vector<V> seal,lower,sill;
    for(int k=0;k<=80;k++){
        double y=(k-40)*.0196;
        double high=crown(abs(y)),low=bottom(abs(y));
        V next[14];
        next[0]=sheet(y,low)+X*.139+Z*.009;
        next[1]=sheet(y,low)-Z*.006;
        for(int j=0;j<=8;j++)next[2+j]=sheet(y,mix(low,high,j*.125));
        next[11]=next[10]-X*.014+Z*.002;
        next[12]=next[11]+Z*.012;
        next[13]=next[12]+X*.093-Z*.025;
        if(k)for(int j=0;j<13;j++)
            m.face(prev[j],prev[j+1],next[j+1],next[j],j<2||j>=10?returns:electrocoat);
        if(abs(y)<.447)seal.push_back(next[12]-X*.039);
        lower.push_back(next[1]-X*.001);
        sill.push_back(next[11]);
        if(k%3==1){
            V from=next[11]-X*.002+Z*.006;
            m.cylinder(from,from-X*.001,.0035,edge,7);
        }
        std::copy_n(next,14,prev);
    }
    m.line(sill,.0031,joint,6);
    m.line(lower,.0035,returns,6);
    m.line(seal,.009,rubber,8);
    for(int s:{-1,1}){
        // Pressure-relief louvres and the double return into the wheel tub.
        V outside=sheet(.724*s,.528);
        V across=unit(sheet(.728*s,.528)-sheet(.720*s,.528),Y*s)*s;
        V up=unit(sheet(.724*s,.539)-sheet(.724*s,.517),Z);
        V n=unit(cross(across,up),X);
        up=unit(cross(n,across),Z);
        M basis{n,across,up};
        m.bevel(outside-n*.006,{.031,.137,.137},.009,blackCoat,basis,2);
        m.box(outside-n*.023,{.006,.116,.115},bore,basis);
        for(int j=-2;j<=2;j++){
            V at=outside-n*.033+up*(.022*j);
            m.box(at,{.004,.112,.021},edge,basis*ry(.35));
            m.box(at-up*.009-n*.004,{.003,.114,.0022},plug,basis);
        }
        m.box(outside-n*.039,{.005,.004,.119},blackCoat,basis);
        for(int k:{-1,1})bolt(m,outside-n*.022+up*(.060*k),-n,.004,steel);
        // Attach the rolled quarter flange to the same underlying steel.
        for(int j=0;j<7;j++){
            double a=.395+.038*j,b=a+.038;
            auto corner=[&](double z){return V{-.388,.813*s,z-.016}+shift(.436*s,z);};
            m.face(sheet(.784*s,a),sheet(.784*s,b),corner(b),corner(a),returns);
        }
    }
    beam.metal(m);
    for(int s:{-1,1}){
        auto at=beam.at(beam.position(.447*s));
        const auto n=at.n;
        const auto up=at.up;
        m.bevel(at(.057,0.,-.015),{.011,.168,.17},.004,steel,at.axes(),2);
        for(int k:{-1,1}){
            m.box(at(.046,.047*k,.0),{.019,.005,.116},extrusion,at.axes());
            m.box(at(.047,0.,.056*k),{.019,.117,.005},extrusion,at.axes());
            V c=at(.052,.031*k,0.);
            for(int j:{-1,1}){
                V from=c+up*(.056*j);
                m.triangle(from,from+up*(.024*j),from-n*.034,extrusion);
            }
        }
        for(double y:{-.054,.054})bolt(m,at(.051,y,.052),-n,.0097,silver);
        bolt(m,at(.051,0.,-.079),-n,.0097,silver);
        for(double y:{.485,.575}){
            double q=beam.position(y*s);
            if(beam.split(q))continue;
            auto u=beam.at(q);
            V centre=u(-.038,0,0);
            m.cylinder(centre+u.n*.002,centre-u.n*.003,.0172,bore,20);
            m.ring(centre-u.n*.0029,-u.n,.0173,.0017,edge,20,5);
            m.ring(centre-u.n*.0022,-u.n,.0197,.00086,extrusion,20,4);
        }
    }
}
void conformBeam(Mesh& m,const Dies& dies,const PlateCurves& curves,double pitch){
    // Clip the foam to the back of the folded plate. A vertical patch of
    // film can overhang the pressure tube as the cover wraps a narrow post.
    // Query a short interval of material on either side of the folded row.
    const auto& row=curves[0];
    V lo{9.,9.,9.},hi{-9.,-9.,-9.};
    for(auto& c:row)for(int j=0;j<3;j++){
        double p=V(c.position)[j];
        lo[j]=min(lo[j],p);hi[j]=max(hi[j],p);
    }
    double tilt=std::tan(pitch);
    for(auto& v:m.vertices){
        V p=v.p;
        if(p.x>lo.x-.05&&p.y>lo.y-.04&&p.y<hi.y+.04&&p.z>lo.z-.094&&p.z<hi.z+.094){
            double back=p.x;
            for(int j=1;j<platePoints;j++){
                V from=row[j-1].position,to=row[j].position;
                if(abs(p.y-from.y)>.052)continue;
                double slope=to.y-from.y;
                V at=mix(from,to,abs(slope)<.00001?.5:sat((p.y-from.y)/slope));
                double dz=p.z-at.z;
                double limit=at.x+tilt*dz-.011+1.23*abs(p.y-at.y)+1.4*max(0.,abs(dz)-.055);
                double fade=smooth(.04,.013,abs(p.y-at.y))*smooth(.094,.059,abs(dz));
                back=min(back,mix(p.x,limit,fade));
            }
            p.x=back;
        }
        v.p=dies.bend(p,{});
    }
}
}
