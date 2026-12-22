#include "directions.hpp"
#include "arch.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "tilt.hpp"
#include "course.hpp"
#include <limits>

namespace pg::directions {
V center(Location loc){
    auto& m=start(loc);
    return m.p+1.37*heading(m.yaw);
}
double clearance(V p){
    const Site& world=site();
    double z=world.height(p.x,p.y),d=6.;
    for(auto id:world.nearby(p.x,p.y)){
        auto& o=world.objects[id];
        if(!o.deployed({}))continue;
        if(o.center.z-o.half.z>z+2.35||o.center.z+o.half.z<z+.02)continue;
        V a=p-o.center;
        if(o.round())d=min(d,norm(a.flat())-o.half.x);
        else{
            if(o.yaw!=0.)a=rz(o.yaw).inv(a);
            d=min(d,norm({max(0.,abs(a.x)-o.half.x),max(0.,abs(a.y)-o.half.y)}));
        }
    }
    // Reserve the entire sweep of each steel plate and the loop. A flat
    // route should neither use a moving bridge nor cut across a ramp.
    if(tilt::bounds(p,7.))for(auto& t:tilt::decks)
        d=min(d,norm({max(0.,abs(t.pin.x-p.x)-t.half.x),max(0.,abs(t.pin.y-p.y)-t.half.y-.1)}));
    if(arch::bounds(p,6.))d=0.;
    return d;
}
namespace {
constexpr int nx=801,ny=481,total=nx*ny;
constexpr double pitch=2.5;
constexpr int step[]={1,nx,-1,-nx,nx+1,nx-1,1-nx,-nx-1};
constexpr int inf=std::numeric_limits<int>::max();
inline int key(V p){
    int i=clamp(int(p.x/pitch+.5),0,nx-1);
    int j=clamp(int(p.y/pitch+.5),0,ny-1);
    return j*nx+i;
}
inline V position(int i){return {pitch*(i%nx),pitch*(i/nx)};}
int weight(V p){
    auto& map=site();
    if(p.x<5.||p.y<5.||p.x>1995.||p.y>1195.)return 0;
    double near=clearance(p);
    if(near<3.65)return 0;
    // Favor the dry pavement and wide gaps. Allow a short grass crossing
    // instead of sending the driver a kilometre round an empty verge.
    constexpr int cost[]={8,15,8,19,33,23,27,19,61,42,45,56,48};
    static_assert(int(std::size(cost))==int(Surface::Count));
    int value=arch::paved(p)?8:cost[int(map.surface(p.x,p.y))];
    for(int id:map.localFeatures(p.x,p.y)){
        auto& f=map.features[id];
        if(abs(p.y-f.y)>f.width*.5+3.3)continue;
        double x=p.x-f.x;
        if(x< -3.3||x>f.length+3.3)continue;
        switch(f.type){
            case Feature::Launch:case Feature::Flight:case Feature::Curb:case Feature::Ditch:return 0;
            case Feature::Bank:
                // The center of a switchback is drivable along the line.
                // Its short banking transitions can snag a car crossing
                // the lane sideways, so reserve that strip for the test.
                if(f.width>28.)return 0;
                [[fallthrough]];
            case Feature::Grade:
                // Enter a hill at either end. Its shoulder returns to
                // grade in only a few metres and may be far steeper
                // than the marked longitudinal slope.
                if(f.type==Feature::Grade&&abs(p.y-f.y)>f.width*.5-f.spacing-2.5)return 0;
                if(abs(f.height)>.14)value+=22;
                else value=max(value,abs(f.height)>.07?20:12);
                break;
            case Feature::Stone:case Feature::Crown:
                if(abs(f.height)>.09)return 0;
                value=max(value,64);break;
            default:value=max(value,abs(f.height)>.09?66:34);break;
        }
    }
    // Keep out of the editor footprint even before a custom course exists.
    if(abs(p.y-builder::center)<builder::half+3.&&p.x>builder::begin-3.&&p.x<builder::end+3.)return 0;
    for(int j:map.localMarkers(p)){
        auto& m=map.markers[j];
        double d=gap(m.foot,p)-m.radius();
        if(d<2.8)return 0;
        if(d<4.2)value+=8;
    }
    return min(100,value+int((6.-near)*7.5));
}
struct Map {
    std::vector<uint8_t> cost,open;
    Map():cost(total),open(total){
        for(int i=0;i<total;++i)cost[i]=weight(position(i));
        for(int i=0;i<total;++i)if(cost[i]){
            int flags=0;
            for(int j=0;j<8;++j){
                if(!cost[i+step[j]])continue;
                if(j>=4){
                    int dy=step[j]>0?nx:-nx;
                    if(!cost[i+dy]||!cost[i+step[j]-dy])continue;
                }
                flags|=1<<j;
            }
            open[i]=flags;
        }
    }
    // Conservative raster for simplifying the route. Sample every 62 cm.
    // The inflated blockers still leave room for the car at cell corners.
    double costAlong(V a,V b)const{
        double len=gap(a,b);
        int n=max(1,int(std::ceil(len/(pitch*.25))));
        V d=(b-a)/n;
        int sum=0;
        for(int i=0;i<=n;++i){
            int c=cost[key(a+d*i)];
            if(!c)return 1.e15;
            sum+=(i==0||i==n)?c:2*c;
        }
        return sum*len/(2.*n);
    }
};
const Map& map(){static const Map m;return m;}
// Join a driver facing away from the destination to the route with
// two circular arcs and a common tangent. Test both sides and different
// lengths of straight road before turning. The very same construction in
// reverse avoids telling someone to make a U-turn on the finish marker.
void turnOut(std::vector<V>& path,V heading0,double straight){
    if(path.size()<2||norm2(heading0)<.1)return;
    V first=path.front(),u=unit(heading0.flat());
    std::vector<double> travel(path.size());
    for(size_t j=1;j<path.size();++j)travel[j]=travel[j-1]+gap(path[j-1],path[j]);
    if(travel.back()<30.)return;
    bool bend=false;
    for(size_t j=1;j<path.size()&&travel[j-1]<straight+9.;++j)
        if(dot(unit(path[j]-path[j-1]),u)<.58)bend=true;
    if(!bend)return;
    auto& grid=map();
    if(!grid.cost[key(first)])return;
    double best=1.e10;
    std::vector<V> out,trial;
    auto rotate=[](V a,V b,int s){
        double q=s*wrap(angle(b)-angle(a));
        return q>=-1.e-6?max(q,0.):q+2*pi;
    };
    for(double reach:{28.,46.,74.,105.}){
        double d=reach+straight;
        if(d>travel.back()-6.)continue;
        size_t k=1;while(travel[k]<=d)++k;
        V v=unit(path[k]-path[k-1]),end=path[k]-v*(travel[k]-d);
        for(double lead:{0.,9.,21.,34.})for(double radius:{10.5,7.8,14.}){
            V head=first+u*(lead+straight);
            for(int s:{-1,1})for(int t:{-1,1}){
                V c=head+left(u)*(s*radius),e=end+left(v)*(t*radius);
                double l=gap(c,e),offset=(t-s)*radius;
                if(l<=abs(offset)+.02)continue;
                V w=heading(angle(e-c)-std::asin(offset/l));
                double a=rotate(u,w,s),b=rotate(w,v,t);
                if(a>pi*1.35||b>pi*1.35)continue;
                trial.clear();trial.push_back(first);
                auto add=[&](V p){if(gap(trial.back(),p)>.002)trial.push_back(p);};
                auto arc=[&](V hub,V face,int sense,double theta){
                    int n=int(std::ceil(radius*theta/2.5));
                    for(int i=1;i<=n;++i)
                        add(hub-left(rz(sense*theta*i/n)*face)*(radius*sense));
                };
                add(head);
                arc(c,u,s,a);
                add(e-left(w)*(radius*t));
                arc(e,w,t,b);
                trial.back()=end;
                double price=(a+b)*17.+(radius<9.?44.:0.)-8.*d;
                for(size_t j=1;j<trial.size();++j){
                    V p=trial[j];
                    if(j>2&&gap(p,first)<4.){price=1.e14;break;}
                    price+=grid.costAlong(trial[j-1],p);
                    if(price>=best)break;
                }
                if(price>=best)continue;
                best=price;out=trial;
                out.insert(out.end(),path.begin()+k,path.end());
            }
        }
    }
    if(!out.empty())path.swap(out);
}

V entry(Location place){
    if(place==Location::Summit||timber::contains(place))return center(Location::NorthPass);
    return center(place==Location::Descent?Location::DryGrade:place);
}
// Do not try to turn up a 20% ice slope. Use the asphalt lane and
// cross at walking speed, on the crown just behind the line of cones.
void summit(std::vector<V>& path,V from,V forward){
    V dry=entry(Location::Descent),goal=center(Location::Descent);
    double crest=course::summit,across=crest-6.;
    std::vector<V> leg{dry};
    for(int i=0;i<=7;++i)leg.push_back(V{across-9.,dry.y-9.}+9.*heading((7-i)*pi/14.));
    double sweep=crest-across;
    for(int i=0;i<=7;++i)leg.push_back(V{crest,goal.y+sweep}+sweep*heading(pi+i*pi/14.));
    leg.push_back(goal);
    // Rejoin a climb already in progress without driving back to the foot.
    for(size_t j=leg.size()-1;j>0;--j){
        V a=leg[j-1],v=leg[j]-a;
        double u=dot(from-a,v)/norm2(v);
        if(u<0.||u>1.||gap(a+u*v,from)>3.6||dot(v,forward)<0.)continue;
        path={from};
        if(j+1<leg.size()&&gap(from,leg[j])<.001)++j;
        path.insert(path.end(),leg.begin()+j,leg.end());
        return;
    }
    path.insert(path.end(),leg.begin()+1,leg.end());
}
}

void prepare(){(void)map();}

struct Field::Data {
    std::vector<uint8_t> next;
    int root=-1;
    explicit Data(int start):next(total,255),root(start){
        if(start<0)return;
        // Bounded positive integer weights. At most 1,400 distance units
        // per edge, so 2,048 circular buckets suffice for the frontier.
        constexpr int mask=2047;
        std::vector<std::vector<int>> buckets(mask+1);
        std::vector<int> best(total,inf);
        auto& m=map();
        best[root]=0;next[root]=8;
        buckets[0].push_back(root);
        int queued=1;
        for(int cost=0;queued>0;++cost){
            auto& list=buckets[cost&mask];
            for(int i:list){
                --queued;
                if(best[i]!=cost)continue;
                int flags=m.open[i],here=m.cost[i];
                while(flags){
                    int j=__builtin_ctz(unsigned(flags));flags&=flags-1;
                    int k=i+step[j],d=cost+(here+m.cost[k])*(j>=4?7:5);
                    if(d>=best[k])continue;
                    best[k]=d;next[k]=j;
                    buckets[d&mask].push_back(k);++queued;
                }
            }
            list.clear();
        }
    }
};
Field::Field(Location l):place(l),goal(center(l)),approach(goal){
    const auto& grid=map();
    // Try to put the last leg on the station heading. Shorten it on
    // cramped starts rather than steering through the scenery behind it.
    int root=-1;
    for(double d:{20.,15.,10.,5.,0.}){
        V target=entry(l),a=target-d*heading(l==Location::Summit||timber::contains(l)?pi*.5:start(l).yaw);
        double endCost=grid.costAlong(a,target);
        if(endCost>1.e10)continue;
        if(d>0.&&grid.cost[key(target)]<32&&endCost>32.*d)continue;
        int i=key(a);
        if(grid.costAlong(position(i),a)>1.e10)continue;
        root=i;approach=a;break;
    }
    data=std::make_shared<Data>(root);
}
Route Field::trace(V from,V forward)const{
    if(!std::isfinite(from.x)||!std::isfinite(from.y))return {};
    // The high roads share the wide north gate, then meet at a single T.
    // Stay on the measured centre lines. Close hairpins have no shortcuts.
    bool trail=timber::contains(place);
    bool top=place==Location::Summit;
    if(from.y<alpine::lower.y&&!top&&!trail)return infield(from,forward);
    from=from.flat();
    auto lower=center(Location::NorthPass);
    const auto& road=alpine::pass();
    const auto& track=timber::road();
    auto startAt=road.locate(from);
    auto startTrail=track.locate(from);
    double joined=lower.y-alpine::apron;
    bool dirt=startTrail.s>0.&&startTrail.near(track.halfWidth(startTrail.s)+4.)&&
              startTrail.gap<startAt.gap&&clearance(from)>=1.6;
    bool above=!dirt&&startAt.s>=joined&&startAt.near(road.halfWidth(startAt.s)+5.)&&
               clearance(from)>=1.6;
    if(!above&&!dirt&&!top&&!trail)return infield(from,forward);
    if(gap(from,goal)<4.4)return {{from,goal},{gap(from,goal),0.}};
    Route out;
    auto add=[&](V p){
        if(out.line.empty()||gap(p,out.line.back())>.0001)out.line.push_back(p.flat());
    };
    double begin=above?startAt.s:joined;
    if(dirt||above)add(from);
    else{
        out=infield(from,forward);
        if(!out.valid())return {};
    }
    constexpr double corner=timber::west.y-alpine::apron,r=9.;
    double gravel=dirt?startTrail.s:r;
    if(dirt!=trail){
        int side=trail?(begin<corner?1:-1):(top?-1:1);
        V center{alpine::gate-r,timber::west.y-side*r};
        auto turn=[&](double t){add(center+heading(.5*pi*side*t)*r);};
        double tangent=corner-side*r;
        if(trail){
            if((tangent-begin)*side>0.){
                for(double s=begin+5.*side;(tangent-s)*side>0.;s+=5.*side)add(road.at(s).at);
                for(int i=0;i<=12;++i)turn(i/12.);
            }else add(track.at(r).at);
        }else{
            for(double s=gravel-3.;s>r;s-=3.)add(track.at(s).at);
            if(gravel>r)for(int i=12;i>=0;--i)turn(i/12.);
            else add(road.at(tangent).at);
            begin=tangent;
        }
    }
    if(trail){
        double end=track.locate(goal).s;
        if(place==Location::TimberBack&&gravel<end-58.){
            // Arrive on the far apron already facing the return run.
            for(double s=gravel+3.;s<end;s+=3.){
                auto p=track.at(s);
                add(p.at-left(p.dir)*(11.6*smooth(end-54.,end-10.,s)));
            }
            V hub=goal-Y*5.8;
            for(int i=0;i<=24;++i)add(hub+heading(pi*(i/24.-.5))*5.8);
        }else{
            int sign=gravel> end?-1:1;
            for(double s=gravel+3.*sign;(end-s)*sign>0.;s+=3.*sign)add(track.at(s).at);
        }
        add(goal);
    }else if(top){
        // Approach the crown on the right, turn in the paved bulb and
        // arrive facing downhill. Keep a direct path if already there.
        double end=road.length()-1.37;
        if(begin<end-55.){
            for(double s=begin+5.;s<end+3.;s+=5.){
                auto p=road.at(s);
                add(p.at-left(p.dir)*(14.*smooth(end-52.,end-8.,s)));
            }
            V hub=goal+X*3.-Y*7.;
            for(int i=0;i<=20;i++)add(hub+heading(pi*(i/20.-.5))*7.);
        }else{
            for(double s=begin+5.;s<end;s+=5.)add(road.at(s).at);
        }
        add(goal);
    }else{
        for(double s=begin-5.;s>joined;s-=5.)add(road.at(s).at);
        add(lower);
        if(place!=Location::NorthPass){
            auto tail=infield(lower,-Y);
            if(!tail.valid())return {};
            for(auto p:tail.line)add(p);
        }
    }
    out.remaining.assign(out.line.size(),0.);
    for(int i=int(out.line.size())-2;i>=0;--i)
        out.remaining[i]=out.remaining[i+1]+gap(out.line[i],out.line[i+1]);
    return out;
}
Route Field::infield(V from,V forward)const{
    Route out;
    if(data->root<0||!std::isfinite(from.x)||!std::isfinite(from.y)||beyond(from))return out;
    from=from.flat();
    auto& grid=map();
    // On the icy descent even locked wheels cannot hold the car on
    // the hill. Stay in lane until there is level road to turn on.
    auto descent=center(Location::Descent);
    if(from.x>course::summit-3.&&from.x<951.&&abs(from.y-descent.y)<3.7&&
       forward.x>.68&&gap(from,goal)>8.){
        V rollout{959.,descent.y};
        auto flat=infield(rollout,X);
        if(!flat.valid())return {};
        flat.remaining.insert(flat.remaining.begin(),flat.length()+gap(from,rollout));
        flat.line.insert(flat.line.begin(),from);
        return flat;
    }
    int origin=key(from),cell=origin;
    if(data->next[origin]==255){
        // A driver can start inside a turning allowance or on a test
        // feature. Do not prescribe a line from inside a closed obstacle.
        double best=1.e10;cell=-1;
        for(int j=-7;j<=7;++j)for(int k=-7;k<=7;++k){
            int id=origin+nx*j+k;
            if(id<0||id>=total||data->next[id]==255)continue;
            double distance=gap(position(id),from);
            if(distance>17.5||distance>=best)continue;
            bool clear=true;
            for(double d=0.;d<distance;d+=.65)if(clearance(mix(from,position(id),d/distance))<1.6){
                clear=false;break;
            }
            if(clear){cell=id;best=distance;}
        }
        if(cell<0)return out;
    }
    std::vector<V> points;
    std::vector<double> cost;
    auto add=[&](V p){
        if(!points.empty()&&gap(points.back(),p)<1.e-6)return;
        cost.push_back(cost.empty()?0.:cost.back()+.5*(grid.cost[key(p)]+grid.cost[key(points.back())])*gap(points.back(),p));
        points.push_back(p);
    };
    add(from);
    // If already on the entry lane, do not send the driver back to the
    // approach mark only to turn around again.
    V dir=heading(place==Location::Summit||timber::contains(place)?pi*.5:start(place).yaw),target=entry(place);
    V destination=place==Location::Summit||timber::contains(place)?target:goal;
    if(gap(from,destination)<5.)return {{from,destination},{gap(from,destination),0.}};
    if((dot(target-from,dir)>-.05&&dot(approach-from,dir)<4.&&abs(dot(target-from,left(dir)))<5.&&
        grid.costAlong(from,target)<1.e10)||gap(from,target)<5.){
        out.line={from,target};
    }else{
        while(cell!=data->root){
            add(position(cell));
            cell-=step[data->next[cell]];
        }
        add(position(cell));
        add(approach);
        // Keep the material costs as well as solid clearance when
        // straightening the grid path. A shortcut across ice is a bad hint.
        int last=int(points.size())-1;
        out.line.push_back(from);
        for(int i=0;i<last;){
            int j=i+1;
            for(int d=min(96,last-i);d>1;){
                double rate=grid.costAlong(points[i],points[i+d]);
                if(rate<=(cost[i+d]-cost[i])*1.045+3.){j=i+d;break;}
                d-=max(1,d/7);
            }
            // Merge straight parts of a long leg into one segment.
            if(out.line.size()>1){
                V a=out.line.back()-out.line[out.line.size()-2],b=points[j]-out.line.back();
                if(dot(unit(a),unit(b))>1.-1.e-9)out.line.pop_back();
            }
            out.line.push_back(points[j]);i=j;
        }
        if(gap(out.line.back(),target)>1.e-6)out.line.push_back(target);
    }
    std::reverse(out.line.begin(),out.line.end());
    turnOut(out.line,-dir,gap(approach,target));
    std::reverse(out.line.begin(),out.line.end());
    turnOut(out.line,forward,0.);
    if(place==Location::Descent)summit(out.line,from,forward);
    out.remaining.resize(out.line.size());
    for(int i=int(out.line.size())-2;i>=0;--i)
        out.remaining[i]=out.remaining[i+1]+gap(out.line[i],out.line[i+1]);
    return out;
}
Route::Fix Route::nearest(V p)const{
    Fix result{{},0.,1.e10};
    for(size_t j=1;j<line.size();++j){
        V d=line[j]-line[j-1];
        double f=sat(dot(p-line[j-1],d)/max(1.e-12,norm2(d)));
        V point=line[j-1]+f*d;
        double error=gap(p,point);
        if(error<=result.gap)result={point,mix(remaining[j-1],remaining[j],f),error};
    }
    return result;
}
V Route::at(double m)const{
    if(!valid())return {};
    auto it=std::lower_bound(remaining.begin()+1,remaining.end(),m,std::greater<>{});
    if(it==remaining.end())return line.back();
    size_t i=size_t(it-remaining.begin());
    return mix(line[i],line[i-1],sat((m-remaining[i])/max(1.e-12,remaining[i-1]-remaining[i])));
}
std::vector<Cue> Route::cues(const Road& road)const{
    std::vector<Cue> alerts;
    if(!valid())return alerts;
    // Merge consecutive facets of one turn. A 150 degree hairpin made
    // of fifteen edges should have a single prompt, before its first edge.
    for(size_t i=1;i+1<line.size();){
        auto bend=[&](size_t k){return wrap(angle(line[k+1]-line[k])-angle(line[k]-line[k-1]));};
        auto start=i;
        double delta=bend(i);
        ++i;
        while(i+1<line.size()&&remaining[i-1]-remaining[i]<7.5&&bend(i)*delta>0.)
            delta+=bend(i++);
        if(abs(delta)<34.*deg)continue;
        bool l=delta>0.;
        auto label=abs(delta)>132.*deg?(l?"Hairpin left":"Hairpin right"):
                   abs(delta)>68.*deg?(l?"Sharp left":"Sharp right"):(l?"Left":"Right");
        alerts.push_back({label,remaining[start],remaining[i-1]-3.,true});
    }
    // Read the same road, weather and heights as the tires at three
    // positions across the car. Ignore tiny patches and flickers on seams.
    enum Risk {None,Wet,Grass,Gravel,Hill,Decline,Rocks,Mud,Snow,Standing,Ice};
    constexpr const char* titles[]={"","Wet road","Grass","Gravel","Steep climb","Descent","Rock","Mud","Snow","Water","Ice"};
    auto risk=[](Surface s){
        switch(s){
            case Surface::Ice:case Surface::Polish:return Ice;
            case Surface::Snow:return Snow;
            case Surface::Mud:return Mud;
            case Surface::Water:return Standing;
            case Surface::Wet:return Wet;
            case Surface::Grass:return Grass;
            case Surface::Gravel:return Gravel;
            case Surface::Rock:return Rocks;
            default:return None;
        }
    };
    Risk last=None;
    double begin=length();
    auto change=[&](Risk label,double here){
        if(label==last)return;
        if(last!=None&&begin-here>=3.)alerts.push_back({titles[last],begin,here,false});
        begin=here;last=label;
    };
    for(double here=length();here>0.;here-=1.5){
        V a=at(here+2.),b=at(here-2.);
        double slope=(elevation(road,b)-elevation(road,a))/max(1.,gap(b,a));
        Risk hazard=slope>.12?Hill:slope<-.12?Decline:None;
        V offset=left(unit(b-a))*.82;
        V p=at(here);
        for(V q:{p-offset,p,p+offset})hazard=std::max(hazard,risk(surfaceAt(road,q)));
        change(hazard,here);
    }
    change(None,0.);
    return alerts;
}
} // namespace pg::directions
