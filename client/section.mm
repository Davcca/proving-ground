#include "panelview.hpp"
#include "pilot.hpp"
#include "draw.hpp"
#include "flat150.hpp"
#include "marker_rigid.hpp"
#include "mesh.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB blueprint=0x0d141b,base=0x7791a2,current=0x85ecdc;
struct SectionView{
    V origin;
    int axis,horizontal,vertical;
    double L=342,T=151,R,B,z,s;
    SectionView(const Pilot& p):axis(p.bench.cutAxis),horizontal(axis==0?1:0),vertical(axis==2?1:2),
        R(p.width-38),B(p.height-287),z(p.bench.level){
        s=min((R-L)/(axis?5.63:2.86),(B-T)/(axis==2?2.347:1.757))*p.bench.scale;
        origin={(L+R)*.5-s*(axis?1.382:0.),(T+B)*.5+s*(axis==2?0.:.72)};
        if(p.game.lab&&p.bench.barrier!=2){
            auto& clip=p.game.lab->clip;
            double extra=0.;
            if(MarkerLoads::fixture(clip.object)){
                auto* def=markerDef(clip.spec.road,MarkerLoads::slot(clip.object));
                if(def)extra=2.*def->radius();
            }else if(clip.object>=0&&clip.object<int(site().objects.size())){
                const auto& target=site().objects[clip.object];
                if(target.bundle>=0)extra=2.*target.half.x+.2;
            }
            if(extra>0.){
                bool side=abs(clip.normal.y)>.634;
                double length=5.63+(side?0.:extra),width=2.86+(side?extra:0.);
                V mid{1.382,0,.865};
                mid[side]=mid[side]+((side?clip.at.y:clip.at.x-1.)>0.?1.:-1.)*.5*extra;
                s=min((R-L)/(axis?length:width),(B-T)/(axis==2?width:2.08))*p.bench.scale;
                origin={(L+R)*.5-s*mid[horizontal],(T+B)*.5+s*mid[vertical]};
            }
        }
        origin+=p.bench.pan;
    }
    V plane(V q)const{return {q[horizontal],q[vertical],q[axis]};}
    V pixel(V local)const{return origin+V{local.x,-local.y}*s;}
    V operator()(V q)const{return pixel(plane(q));}
    V undo(V xy)const{
        V q{};
        q[horizontal]=(xy.x-origin.x)/s;q[vertical]=(origin.y-xy.y)/s;q[axis]=z;
        return q;
    }
    bool contains(V p,double margin=0.)const{
        return p.x>L+margin&&p.x<R-margin&&p.y>T+margin&&p.y<B-margin;
    }
    void line(V a,V b,RGB c,double w=1.,double alpha=1.)const{
        // Clip to the instrument viewport, including the long faces of
        // walls that extend well past the visible field of the chart.
        V d=b-a;
        double lo=0.,hi=1.;
        for(int i:{0,1}){
            double from=i?T:L,to=i?B:R;
            if(abs(d[i])<1.e-9){if(a[i]<from||a[i]>to)return;continue;}
            double x=(from-a[i])/d[i],y=(to-a[i])/d[i];
            lo=max(lo,min(x,y));hi=min(hi,max(x,y));
            if(lo>=hi)return;
        }
        stroke({a+d*lo,a+d*hi},c,w,alpha);
    }
    void grid()const{
        rect(L,T,R-L,B-T,0x101b23,1,7);
        V lo=plane(undo({L,B})),hi=plane(undo({R,T}));
        double scale=s<524?.1:.05;
        for(int i:{0,1}){
            for(int j=int(std::ceil(lo[i]/scale));j*scale<hi[i];++j){
                V a=lo,b=hi;
                a[i]=b[i]=j*scale;
                bool major=j%5==0;
                V q=pixel(a);
                line(q,pixel(b),base,1.,!j?.47:major?.271:.103);
                if(major&&(!i?q.x>L+43&&q.x<R-19:q.y>T+14&&q.y<B-14))
                    text(fmt("%.0f",j*scale*1000),i?L+8:q.x,i?q.y:B-14,12.2,base,Mono,i?0:.5);
            }
        }
        text("mm",L+9,B-14,12.3,base,Mono);
        double bar=scale*5*s;
        double x=R-18-bar;
        rect(x,T+24,bar,2,white,.84);
        for(double q:{x,x+bar})rect(q-1,T+19,2,12,white,.84);
        text(fmt("%.0f mm",scale*5000),x+.5*bar,T+13,12.9,white,Digits,.5);
    }
    void crossSection(V a,V b,V c,RGB color,double w,double alpha=1.)const{
        V points[2]{};
        int n=0;
        auto edge=[&](V u,V v){
            if((u[axis]<z)==(v[axis]<z)||n==2)return;
            points[n++]=(*this)(mix(u,v,(z-u[axis])/(v[axis]-u[axis])));
        };
        edge(a,b);edge(b,c);edge(c,a);
        if(n==2)line(points[0],points[1],color,w,alpha);
    }
    void wall(const Car& car,int id)const{
        auto pose=car.frame();
        auto& t=car.state.trolley;
        auto quad=[&](V a,V b,V c,V d,double w=3.){
            crossSection(a,b,c,accent,w);crossSection(c,d,a,accent,w);
        };
        if(id==Trolley::id&&t.enabled()){
            auto p=[&](int i,double du,double dz,double compression){
                return pose.local(t.center+rz(t.yaw)*V{t.face()-compression,t.transverse()+t.pitchU(i)+du,t.pitchZ(i)+dz-.50});
            };
            for(int i=0;i<t.size();i++){
                double depth=t.recess(i)+t.cells[i].compression,u=.5*t.stepU(),h=.5*t.stepZ();
                V a=p(i,-u,-h,depth),b=p(i,u,-h,depth),c=p(i,u,h,depth),d=p(i,-u,h,depth);
                quad(a,b,c,d);
                V e=p(i,-u,-h,t.depth()),f=p(i,-u,h,t.depth());
                quad(a,d,f,e,1.);quad(e,p(i,u,-h,t.depth()),p(i,u,h,t.depth()),f,1.);
                if(axis!=2){
                    quad(a,b,p(i,u,-h,t.depth()),e,1.);
                    quad(d,c,p(i,u,h,t.depth()),f,1.);
                }
            }
            return;
        }
        auto cylinder=[&](Pose foot,double radius,double height,double bead){
            // Slice the swept rims as the target tumbles. The section
            // plane is in vehicle coordinates and the target is not.
            auto ring=[&](double z0,double r0,double z1,double r1){
                auto p=[&](int i,double h,double r){return pose.local(foot.p+foot.r*(heading(2*pi*i/64.)*r+Z*h));};
                for(int i=0;i<64;i++)
                    quad(p(i,z0,r0),p(i+1,z0,r0),p(i+1,z1,r1),p(i,z1,r1),3.1);
            };
            ring(bead,radius,height-bead,radius);
            for(int side:{-1,1}){
                double h=side<0?0.:height;
                ring(h,0.,h,radius-bead);
                if(bead<=0.)continue;
                double lastZ=h,lastR=radius-bead;
                for(int j=1;j<=4;j++){
                    double a=j*pi/8.;
                    double z=h-side*bead*(1.-std::cos(a)),r=radius-bead+bead*std::sin(a);
                    ring(lastZ,lastR,z,r);lastZ=z;lastR=r;
                }
            }
        };
        if(MarkerLoads::fixture(id)){
            int k=MarkerLoads::slot(id);
            auto* m=markerDef(car.spec.road,k);
            if(!m||!m->movableTest())return;
            auto at=car.state.markers.pose(*m,k);
            if(auto* face=car.state.driven.face(k)){
                // Cut exactly the same loaded cap displayed in 3D.
                Mesh loaded;
                apronProp(loaded,*m,at,face);
                auto pt=[&](size_t i){return pose.local(loaded.vertices[loaded.indices[i]].p);};
                for(size_t i=0;i<loaded.indices.size();i+=3)
                    crossSection(pt(i),pt(i+1),pt(i+2),accent,3.1);
                return;
            }
            if(!m->ball()){cylinder(at,m->radius(),m->height(),.038*m->scale);return;}
            V center=plane(pose.local(at.p+at.r.c*m->balance()));
            double rr=sq(m->radius())-sq(z-center.z);
            if(rr<=0.)return;
            auto p=[&](int i){return pixel(center+heading(2*pi*i/96.)*std::sqrt(rr));};
            for(int i=0;i<96;i++)line(p(i),p(i+1),accent,3.1);
            return;
        }
        if(id<0||id>=int(site().objects.size()))return;
        auto o=site().objects[id];
        if(o.bundle>=0){
            for(int i=0;i<bundles::layers;i++){
                Object b=car.state.bundles.tier(o,i);
                cylinder({b.center-Z*b.half.z,rz(b.yaw)},b.half.x,b.half.z*2.,0.);
            }
            return;
        }
        if(o.kind==Solid::Foam){
            double q=car.state.shell.barrierCrush*.5;
            o.center+=o.rotation().a*q;o.half.x-=q;
        }
        int n=o.edge()?Flat150::points:o.round()?80:4;
        auto corner=[&](int i,int level){
            V size=o.half,at;
            if(o.edge())at=Flat150::contour(i%n,o.edge());
            else if(o.round())at=heading(2*pi*i/n)*size.x;
            else {i%=4;at=V{i<2?-size.x:size.x,(i==0||i==3)?-size.y:size.y};}
            return pose.local(o.center+o.rotation()*(at+Z*(level*size.z)));
        };
        for(int i=0;i<n;++i){
            quad(corner(i,-1),corner(i+1,-1),corner(i+1,1),corner(i,1),3.6);
            if(axis!=2)for(double end:{-1.,1.})
                crossSection(pose.local(o.center+Z*(end*o.half.z)),corner(i,end),corner(i+1,end),accent,3.);
        }
        if(axis!=2)return;
        V a=corner(0,-1),b=corner(0,1),axis=b-a;
        if(!o.round()||abs(axis.z)<.0001)return;
        // Locate the actual tilted axis at the current vehicle-frame height.
        V mid=pose.local(o.center);
        V q=(*this)(mid+axis*((z-mid.z)/axis.z));
        if(contains(q,8)&&z>=min(a.z,b.z)&&z<=max(a.z,b.z)){
            line(q-X*7,q+X*7,accent,2);line(q-Y*7,q+Y*7,accent,2);
            if(contains(q,s*o.half.x+2))circle(q.x,q.y,s*o.half.x,accent,.19);
        }
    }
};
void context(const SectionView& view,const ImpactLab& lab,bool original){
    auto& d=frameDef();
    auto& car=lab.view;
    const auto& f=car.state.shell.impactFrame;
    auto pose=car.frame();
    PanelView part{f,pose};
    // A subdued plan of the internal beams and all four wheel envelopes
    // locates the active cut in the vehicle, even above the side glass.
    for(size_t i=0;i<d.links.size();++i){
        auto& e=d.links[i];
        if(e.kind!=JointType::Beam||(!original&&f.failure[i]==255))continue;
        if(!original&&!part.connected(e.a,e.b))continue;
        if(f.shed[e.a]==ImpactFrame::absent||f.shed[e.b]==ImpactFrame::absent)continue;
        V p=view(part.at(e.a,original)),q=view(part.at(e.b,original));
        if(norm2(p-q)>.04)view.line(p,q,0x699ec6,clamp(view.s*.031,1.8,11.),.122);
    }
    for(int i=0;i<4;i++){
        auto& w=car.state.wheels[i];
        V hub=original?car.state.wheels[i].datum(i):pose.local(car.hub(i));
        M basis=original?M{}:w.detached?pose.r.transpose()*ortho(w.freeFront,w.freeAxis):
            rz(w.angle)*rx(-side(i)*w.camber);
        double radius=original?spec::radius:w.rad;
        double pinch=original||w.detached?0.:f.pinch[i];
        constexpr double half=.5*spec::section;
        auto point=[&](double u,double y,double z){
            V at=hub+basis*V{u,y,z};
            if(pinch>0){
                if(front(i))at.x=min(at.x,hub.x+radius-pinch);
                else at.x=max(at.x,hub.x-radius+pinch);
            }
            return at;
        };
        if(view.axis==2){
            auto p=[&](double a,double b){return view(point(a*radius,b*half,0));};
            for(int j:{-1,1}){
                view.line(p(-1,j),p(1,j),base,2.,.495);
                view.line(p(j,-1),p(j,1),base,2.,.495);
            }
            for(int j=-7;j<=7;++j)view.line(p(j/8.,-.94),p(j/8.,.94),base,1.2,.26);
        }
        for(int j=0;j<40;j++){
            auto tire=[&](int k,double y){return point(radius*cos(2*pi*k/40),y,radius*sin(2*pi*k/40));};
            V a=tire(j,-half),b=tire(j,half),c=tire(j+1,half),e=tire(j+1,-half);
            if(view.axis!=2){
                view.line(view(a),view(e),base,1.,.168);
                view.line(view(b),view(c),base,1.,.168);
                if(!(j%5))view.line(view(a),view(b),base,1.,.136);
            }
            auto cut=[&](V u,V v,V w){view.crossSection(u,v,w,0x8baabf,2.4,.91);};
            cut(a,b,c);cut(c,e,a);
            cut(point(0,-half,0),e,a);cut(point(0,half,0),c,b);
        }
    }
}
void drawCar(const SectionView& view,const ImpactLab& lab,bool original){
    const auto& d=frameDef();const auto& f=lab.view.state.shell.impactFrame;
    PanelView part{f,lab.view.frame()};
    std::array<V,pointLimit> world;
    for(int i=0;i<int(d.patch.size());++i)world[i]=part.at(i,original);
    // Intersect the actual deformed surface rather than a fixed row of
    // nodes. A folded panel can cross the same plane more than once.
    for(auto triangle:d.faces){
        auto [i,j,k]=triangle;
        if(!original&&(!part.connected(i,j)||!part.connected(i,k)))continue;
        unsigned load=original?0:max({f.point[i].pressure,f.point[j].pressure,f.point[k].pressure});
        RGB tone=original?base:load>0?colorMix(current,0xffbd51,sqrt(load/255.)):current;
        view.crossSection(world[i],world[j],world[k],tone,original?2.:3.5,original?.84:1.);
    }
    if(original)return;
    for(size_t i=0;i<d.links.size();++i){
        auto& e=d.links[i];if(e.kind!=JointType::Beam)continue;
        if(!part.connected(e.a,e.b))continue;
        V a=world[e.a],b=world[e.b];
        double r=.75*d.patch[e.a].radius;
        double h=a[view.axis],k=b[view.axis];
        if(view.z<min(h,k)-r||view.z>max(h,k)+r)continue;
        double t0=0,t1=1;
        if(abs(k-h)>1.e-6){
            double lo=(view.z-r-h)/(k-h),hi=(view.z+r-h)/(k-h);
            t0=sat(min(lo,hi));t1=sat(max(lo,hi));
        }
        V u=view(mix(a,b,t0)),v=view(mix(a,b,t1));
        double w=clamp(2*r*view.s,5.,43.);
        double work=max(f.point[e.a].work,f.point[e.b].work);
        RGB tint=f.failure[i]==255?0xff594b:colorMix(0x688dad,0xffb862,smooth(.0,240.,work));
        if(norm2(u-v)>.05){
            view.line(u,v,tint,w,.38);view.line(u,v,tint,2.4,.85);
        }
        for(V p:{u,v})if(view.contains(p,.49*w)){
            circle(p.x,p.y,w*.45,tint,.28);circle(p.x,p.y,2.7,tint);
        }
    }
    for(int i=0;i<int(d.patch.size());++i){
        const auto& p=f.point[i];
        if(!p.pressure||abs(world[i][view.axis]-view.z)>.041)continue;
        V q=view(world[i]);
        if(view.contains(q,6)){
            circle(q.x,q.y,5.1,blueprint);circle(q.x,q.y,3.8,p.contact?0xfff3c1:0xffb13d);
        }
    }
}
}
void Pilot::scaleSection(double delta){
    SectionView old(*this);
    V pivot={pointerX,pointerY};
    if(!old.contains(pivot))pivot={(old.L+old.R)*.5,(old.T+old.B)*.5};
    bench.scale=clamp(bench.scale*std::exp(delta*.069),.66,6.);
    SectionView fresh(*this);
    bench.pan+=pivot-fresh(old.undo(pivot));
}
void Pilot::pickSection(double x,double y){
    SectionView v(*this);if(!v.contains({x,y}))return;
    auto& f=game.lab->view.state.shell.impactFrame;
    auto& d=frameDef();
    PanelView part{f,game.lab->view.frame()};
    V click=v.undo({x,y});
    double best=1.e30;int id=-1;
    for(int i=0;i<int(d.patch.size());++i){
        if(!f.visible(i)&&(!bench.original||f.shed[i]==ImpactFrame::absent))continue;
        V p=part.at(i,bench.original);
        V diff=v.plane(click-p);
        if(abs(diff.z)>.082||norm2(diff.flat())>sq(.076+7/v.s))continue;
        double score=norm2(diff.flat())+.62*sq(diff.z);
        if(score<best){best=score;id=i;}
    }
    measurePanel(bench.probe.id==id?-1:id);
}
void Pilot::drawSection(){
    auto& lab=*game.lab;
    auto& f=lab.view.state.shell.impactFrame;
    PanelView part{f,lab.view.frame()};
    SectionView v(*this);
    double x=v.L+3,y=117;
    text(fmt("SECTION  %c","XYZ"[v.axis]),x,y,13.2,ice,Bold,0,1.31);
    auto step=[&](Key k,string s,double x){
        rect(x,y-17,61,34,white,.113,6);
        text(s,x+30,y,16,white,Medium,.5);hit(x,y-20,61,40,Click::KeyAction,int(k));
    };
    step(Key::Save,padHints()?"LS  ←":"K   −",x+109);
    text(fmt("%.0f mm",1000*v.z),x+227,y,18,white,Digits,.5);
    step(Key::Load,padHints()?"LS  →":"L   +",x+284);
    rect(x+361,y-17,157,34,white,.113,6);
    text(padHints()?"A   Recenter":"Enter   Recenter",x+439,y,15.2,white,Medium,.5);
    hit(x+361,y-20,157,40,Click::KeyAction,int(Key::Accept));
    text(padHints()?"RS   Pan     LS   Zoom":"Drag to pan   /   Scroll to zoom",x+536,y,15,muted,Medium,0,0,1,width-x-891.);
    v.grid();
    context(v,lab,bench.original);
    drawCar(v,lab,true);
    if(!bench.original)drawCar(v,lab,false);
    if(bench.barrier!=2)v.wall(lab.view,lab.clip.object);
    if(bench.probe){
        int i=bench.probe.id;auto& d=frameDef().patch[i];
        V p=part.at(i,bench.original),a=v(d.at),b=v(p);
        if(abs(p[v.axis]-v.z)<.092&&v.contains(b,11)){
            v.line(a,b,white,1.6);if(v.contains(a,6))circle(a.x,a.y,4,white);
            circle(b.x,b.y,8.9,blueprint);circle(b.x,b.y,6.6,ice);circle(b.x,b.y,3.2,blueprint);
            double align=b.x>v.R-192?1.:0;
            double labelY=b.y>v.T+49?b.y-27:b.y+29;
            double x=b.x+(align?-12.:12.)-align*170.;
            rect(x,labelY-16,170,32,blueprint,.94,5);
            text(fmt("%s   %.0f mm",section(d.zone).name,bench.probe.samples[lab.index].travel*1000),x+85,labelY,15,white,Digits,.5,0,1,159);
        }
    }
    double dx=v.L+8,dy=height-241;
    auto legend=[&](RGB color,string label){
        rect(dx,dy-1,19,3,color);dx+=text(label,dx+28,dy,14.7,white,Medium)+52;
    };
    legend(base,"Original");legend(current,"Deformed");legend(0x799ec4,"Beam");
    legend(0xffbb4a,"Loaded");legend(accent,"Target");
}
}
