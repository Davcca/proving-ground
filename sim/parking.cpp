#include "parking.hpp"
#include "crash.hpp"
#include "arch.hpp"
#include "marker_profile.hpp"
#include "lane_objects.hpp"

namespace pg::parking {
namespace {
struct Field {
    std::vector<Object> solid;
    std::vector<MarkerBall> loose;
    const State& car;
    bool bridge,loop;
    Field(const Car& c,V at):car(c.state){
        auto& road=c.spec.road;
        auto& map=terrainFor(road);
        loop=arch::near(road,at,4.);
        bridge=car.bridges.near(road,at,4.);
        for(int i:map.nearby(at.x,at.y)){
            auto& o=map.objects[i];
            if(!o.deployed(road.track))continue;
            if(o.bundle>=0&&yielding(road)){
                if(car.bundles.stacks[o.bundle].nearest(at-o.center,4.2).layer>=0)
                    for(int i=0;i<bundles::layers;++i)solid.push_back(car.bundles.tier(o,i));
            }else if(nearestPoint(at,o,car.shell.barrierCrush).gap<4.2)solid.push_back(o);
        }
        // A drum may have rolled out of its original spatial cell.
        // Include all displaced bodies, even if they are asleep.
        const auto& markers=site();
        const auto& lane=builder::placed(road.track);
        auto add=[&](int i,bool post=false){
            const auto& m=post?markers.posts[i]:lane.contains(i)?lane.at(i):markers.markers[i];
            if(m.movableTest()&&!apronOpen(road))return;
            auto foot=(post?car.posts:car.markers).pose(m,i);
            if(norm2(foot.p-at)>sq(4.2+m.height()))return;
            markerSurface(m,foot.p+foot.r.c*m.balance(),foot.r,[&](MarkerBall p){
                if(norm2(p.p-at)<sq(4.2+p.radius))loose.push_back(p);
            });
        };
        if(passOpen(road.layout)){
            for(int i:markers.localPosts(at))if(!car.posts.displaced(i))add(i,true);
            for(size_t j=0;j<car.posts.moved.size();++j)
                for(auto bits=car.posts.moved[j];bits;bits&=bits-1)
                    add(int(j*64)+std::countr_zero(bits),true);
        }
        if(!original(road)){
            lane.each([&](int i){add(i);});
            for(int i:markers.localMarkers(at))if(!car.markers.displaced(i))add(i);
            for(size_t j=0;j<car.markers.moved.size();++j)
                for(auto bits=car.markers.moved[j];bits;bits&=bits-1){
                    int i=int(j*64)+std::countr_zero(bits);
                    if(i<int(markers.markers.size()))add(i);
                }
        }
    }
    bool empty()const{return solid.empty()&&loose.empty()&&!bridge&&!loop;}
    double closest(V p)const{
        double d=4.;
        for(auto& o:solid)d=min(d,nearestPoint(p,o,car.shell.barrierCrush).gap);
        for(auto& ball:loose){
            double ds=norm2(p-ball.p);
            if(d+ball.radius>0&&ds<sq(d+ball.radius))d=std::sqrt(ds)-ball.radius;
        }
        // Overhead walkways and deck edges can be in reach. Use the
        // live pose of the steel. The ordinary road is not an obstacle.
        if(bridge){
            tilt::Contact hit;
            if(car.bridges.query(p,.55,hit))d=min(d,hit.gap);
            d=min(d,.55);
        }
        if(loop){
            arch::SurfacePoint hit;
            if(arch::query(p,.55,hit))d=min(d,hit.gap);
            d=min(d,.55);
        }
        return d;
    }
};
}
Clearance sweep(const Car& car,const Path& path){
    auto& a=car.state;
    auto& hit=a.shell.impactFrame;
    Clearance result;
    if(!path.valid||!onSite(car.spec.road)||hit.moves(Panel::Tail))return result;
    result.available=true;
    Pose base=car.frame();
    Field targets(car,base*V{spec::tail,0.,.46});
    if(targets.empty())return result;
    static const auto samples=[]{
        std::vector<int> list;
        auto& f=frameDef();
        for(int i=0;i<f.outer;++i)if(f.patch[i].zone==Zone::Apron)list.push_back(i);
        return list;
    }();
    for(int id:samples){
        auto& sample=frameDef().patch[id];
        int side=sample.at.y>.31?0:sample.at.y<-.31?2:1;
        V at=sample.center+contactTravel(hit,id);
        // The sample's local speed on the arc is constant. Positive
        // clearance divided by that speed bounds a safe advance before
        // any target can be reached. Stop within 2 mm at grazing angles.
        double speed=std::hypot(1.-path.curvature*at.y,path.lateral+path.curvature*at.x);
        double& limit=result.distance[side];
        double d=0.;
        for(int i=0;i<36&&d<limit;i++){
            double gap=targets.closest(base*(path.travel(d)*at))-sample.radius;
            if(gap<=.002){limit=d;break;}
            d+=gap/max(.1,speed);
        }
    }
    return result;
}
}

