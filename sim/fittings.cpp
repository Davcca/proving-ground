#include "gust.hpp"
#include "crash.hpp"
#include "arch.hpp"
namespace pg {
namespace {
// Rounded samples of the cap in its own coordinates. The collision
// geometry is independent of the vertex density in the imported body.
struct Ball{V p;double radius;};
constexpr Ball shell[]={
    {{.043,-.063,-.017},.046},{{-.017,-.064,-.018},.041},
    {{.057,-.002,.007},.048},{{-.036,-.006,-.007},.054},
    {{.010,.041,.002},.055},{{-.045,.044,.002},.049},
    {{-.015,.002,.025},.043}
};
constexpr double inertia=.0063; // approximate I/m in m²
}
void releaseHousing(Car& car,int index){
    auto& a=car.state;auto& m=a.shell.impactFrame;
    auto& h=m.housings[index];
    if(h.released)return;
    h.released=a.clock;
    auto& d=frameDef();
    V p{},v{},moment{};
    double mass=0,rotation=0;
    for(int k:d.housings[index]){
        auto& g=d.patch[k];double w=g.mass;
        p+=travel(m,k)*w;v+=V(m.point[k].velocity)*w;mass+=w;
    }
    p=p/mass;v=v/mass;
    V pivot=housingCentre(index);
    for(int k:d.housings[index]){
        auto& g=d.patch[k];
        V r=g.at-pivot;
        moment+=cross(r,V(m.point[k].velocity)-v)*g.mass;
        rotation+=g.mass*norm2(r);
    }
    V r=pivot+p-car.sprung.center;
    h.frame.p=a.body.p+a.body.r*r;
    double dir=index?-1.:1.;
    h.frame.r=a.body.r*rz(-dir*clamp(p.x*6.,-.94,.94))*rx(dir*clamp(p.z*7.,-.81,.81));
    h.velocity=a.v+a.body.r*(v+cross(a.w,r));
    h.spin=a.body.r*(a.w+moment/max(mass*inertia,rotation));
    m.mirrors[index]=1.;
}
// A released housing no longer presses on its supporting door. It has a
// separate world-space trajectory, including rotation, frictional impact
// with walls, tyres' supporting road and the deformed body. It carries no
// extra rigid vehicle inertia. Like small shards it is one-way debris.
void looseHousings(Car& car,double dt){
    auto& a=car.state;auto& m=a.shell.impactFrame;
    auto& road=car.spec.road;
    for(int index=0;index<2;index++){
        auto& h=m.housings[index];
        bool bridge=a.bridges.near(road,h.frame.p,.3)&&a.bridges.present(h.frame.p,.3);
        bool moving=bridge||a.shuttles.supports(h.frame.p,.3,a.clock)||a.drums.supports(h.frame.p,.3);
        if(!h.released)continue;
        V flow=gust::local(road.track,h.frame.p);
        if(h.rest>=.23&&!moving&&abs(flow.y)<7.)continue;
        if(moving)h.rest=0.;
        V& p=h.frame.p;M& R=h.frame.r;
        V& v=h.velocity;V& w=h.spin;
        p+=v*dt-Z*(.5*gravity*dt*dt);
        if(flow.y==0.)v=(v-Z*(gravity*dt))/(1.+.014*norm(v)*dt);
        else v=flow+(v-flow-Z*(gravity*dt))/(1.+.014*norm(v-flow)*dt);
        w=w/(1.+dt*(.53+.006*norm(w)));
        M temp=rotation(w*dt)*R;
        R=ortho(temp.a,temp.b);
        bool supported=false;
        auto collision=[&](V r,V normal,double depth,V other,double friction,double bounce,int belt=-1){
            if(depth<=0)return;
            V slip=v+cross(w,r)-other;
            double vn=dot(slip,normal);
            if(vn<0.){
                auto inverse=[&](V n){return 1.+norm2(cross(r,n))/inertia;};
                double j=-vn*(1.+bounce*smooth(.28,1.42,-vn))/inverse(normal);
                auto push=[&](V impulse){v+=impulse;w+=cross(r,impulse)/inertia;};
                push(normal*j);
                slip=reject(v+cross(w,r)-other,normal);
                double effective=inverse(unit(slip)),mass=0.;
                if(belt>=0){
                    for(int k:frameDef().housings[index])mass+=frameDef().patch[k].mass;
                    effective+=mass/rollers::mass(road.track,belt)*sq(unit(slip).x);
                }
                V tangent=cap(-slip/effective,j*friction);
                push(tangent);
                if(belt>=0)a.drums.react(belt,mass*tangent.x);
                w-=cap(w,j*.060/inertia);
            }
            p+=normal*min(.75*depth,4.*dt);
        };
        bool siteRoad=onSite(road);
        Pose body=car.frame();V local=body.local(p);
        struct Contact{double depth=0;V dir{},r{};} deepest{};
        V normal=car.state.soil.normal(road,p);
        for(auto& ball:shell){
            V offset=R*V{ball.p.x,index?-ball.p.y:ball.p.y,ball.p.z};
            V q=p+offset;
            V up=normal;
            double overlap=ball.radius+(car.state.soil.height(road,q)-q.z)*normal.z;
            if(arch::near(road,q,.08)){
                arch::SurfacePoint track;
                if(arch::query(q,ball.radius,track)&&ball.radius-track.gap>overlap){
                    up=track.normal;overlap=ball.radius-track.gap;
                }
            }
            int plate=-1;
            tilt::Contact face;
            if(bridge&&a.bridges.query(q,ball.radius,face)&&ball.radius-face.gap>overlap){
                up=face.normal;overlap=ball.radius-face.gap;plate=face.plate;
            }
            if(overlap>0){
                supported=true;
                V at=q-up*ball.radius;
                V surface=a.bridges.velocity(plate,at);
                if(plate<0&&a.shuttles.active)surface.y+=a.shuttles.velocity(road,at,a.clock);
                int belt=plate<0?rollers::slot(road.track,at):-1;
                if(belt>=0)surface.x+=a.drums.velocity(belt);
                collision(offset-up*ball.radius,up,overlap,surface,.55,.27,belt);
            }
            if(siteRoad)for(int j:terrainFor(road).nearby(p.x,p.y)){
                auto& obj=terrainFor(road).objects[j];
                if(!obj.deployed(road.track))continue;
                if(obj.bundle>=0&&yielding(road)){
                    auto hit=a.bundles.stacks[obj.bundle].nearest(q-obj.center,ball.radius);
                    if(hit.layer>=0)collision(offset-hit.normal*ball.radius,hit.normal,ball.radius-hit.gap,
                                                a.bundles.velocity(obj.bundle,hit.layer),.45,.31);
                    continue;
                }
                auto hit=nearestPoint(q,obj,a.shell.barrierCrush);
                collision(offset-hit.normal*ball.radius,hit.normal,ball.radius-hit.gap,{},.45,.31);
            }
        }
        // Search the local shell once per substep. Keep only the deepest
        // contact, which avoids multiple impulses for coincident panels.
        if(local.x>spec::tail-.2&&local.x<spec::nose+.2&&abs(local.y)<1.17&&local.z>0.&&local.z<1.73){
            auto& def=frameDef();
            for(int i=0;i<def.outer;i++){
                auto& g=def.patch[i];
                if(m.shed[i]||g.zone==Zone::Mirror)continue;
                V q=g.center+V(m.point[i].displacement)-local;
                if(norm2(q)>.066)continue;
                V center=body.r*(q+def.shape[i].sum(m.flex.x));
                V point=R.inv(center);
                for(auto& ball:shell){
                    V delta=V{ball.p.x,index?-ball.p.y:ball.p.y,ball.p.z}-point;
                    double radius=ball.radius+g.radius;
                    if(radius<=deepest.depth||norm2(delta)>=sq(radius-deepest.depth))continue;
                    V n=R*unit(delta,Y);
                    deepest={radius-norm(delta),n,center+n*g.radius};
                }
            }
        }
        if(deepest.depth>0){
            V u=a.v+body.r*cross(a.w,body.r.inv(p+deepest.r-a.body.p));
            collision(deepest.r,deepest.dir,deepest.depth,u,.33,.13);
        }
        if(supported&&norm2(v)<.0036&&norm2(w)<.14)h.rest+=dt;
        else h.rest=0.;
        if(h.rest>=.23)v=w={};
    }
}
}
