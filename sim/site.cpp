#include "gust.hpp"
#include "apron.hpp"
#include "site.hpp"
#include "valley.hpp"
#include "timber.hpp"
#include "weather.hpp"
#include "arch.hpp"
#include "flat150.hpp"
#include <cassert>
namespace pg {
namespace {
double bump(double u){return u<=0||u>=1?0:.5-.5*cos(2*pi*u);}
double lip(double s,double edge){return edge<=0?double(s>=0):smooth(0,edge,s);}
double incline(double s,double entry) {
    // Integral of a half-cosine slope transition.
    if(s<=0) return 0;
    if(s>=entry) return s-.5*entry;
    return .5*(s-entry/pi*sin(pi*s/entry));
}
double gradeProfile(double s,double L,double entry){
    double center=.5*L;
    s=min(s,L-s);
    if(s<=0)return 0;
    // The blend into the flat summit is symmetric with the entrance.
    return incline(s,entry)-incline(s-(center-entry),entry);
}
double strike(double s,double y,double h,double slope){
    // Left edge cuts across the tire. 12 mm fillets and a tapered exit.
    if(s<0||s>4.6)return 0;
    double edge=1.27-s*slope;
    return h*smooth(0,.012,y-edge)*smooth(0,.06,s)*smooth(4.6,4.14,s)*smooth(2.28,2.2,y);
}
}
double Profile::upperBound(double X,double Y,double span)const{
    // At every point in a square of half-width span, the longitudinal
    // coordinate can change by at most span*(1+abs(diagonal)).
    double u=X-x-diagonal*(Y-y),r=span*(1.+abs(diagonal));
    double m=.5*width-max(0.,abs(Y-y)-span);
    if(u+r<0.||u-r>length||m<0.)return 0.;
    switch(type){
        case Feature::Grade:{
            // Grade rises monotonically to the middle. Bound the eased
            // shoulder independently at its nearest lateral position.
            double nearest=clamp(.5*length,u-r,u+r);
            return max(0.,height)*gradeProfile(nearest,length,edge)*lip(m,spacing);
        }
        case Feature::Bank:return abs(height)*min(.5*width,abs(Y-y)+span);
        case Feature::Flight:return abs(height);
        case Feature::Stone:{
            double a=max(0.,abs(u-.5*length)-r);
            double b=max(0.,abs(Y-y)-span);
            double q=sq(2*a/length)+sq(2*b/width);
            return max(0.,height)*(1.-smooth(edge,1.,q))*(1.-.16*q);
        }
        default:return max(0.,height);
    }
}
double Profile::sample(double X,double Y)const {
    double ylocal=Y-y,s=X-x-diagonal*ylocal,m=.5*width-abs(ylocal);
    if(m<0||s<0||s>length) return 0;
    switch(type){
        case Feature::Bump: return height*bump(s/length)*lip(m,min(edge,.12));
        case Feature::Sinus:return height*bump(s/spacing-std::floor(s/spacing))*lip(m,.09);
        case Feature::Bar:return height*lip(s,edge)*lip(length-s,edge)*lip(m,min(edge,.1));
        case Feature::Grade:return height*gradeProfile(s,length,edge)*lip(m,spacing);
        case Feature::Bank:return height*ylocal*lip(s,edge)*lip(length-s,edge)*lip(m,spacing);
        case Feature::Launch:return height*sat(s/(length-.5))*smooth(length,length-.5,s)*lip(m,edge);
        case Feature::Ditch:return height*lip(s,edge)*lip(length-s,edge)*lip(m,spacing);
        case Feature::Curb:return strike(s,ylocal,height,spacing);
        case Feature::Stone:{
            // Rounded, skewable rock with a shallow crown and eased sides.
            double q=sq(2*s/length-1.)+sq(2*ylocal/width);
            return height*(1.-smooth(edge,1.,q))*(1.-.16*q);
        }
        case Feature::Crown:return height*bump(s/length)*lip(m,edge);
        case Feature::Flight:{
            // Asymmetric earthen jump. A straight run-up meets a short
            // lip, then a steep back face. Reverse it to shape a landing.
            double u=height>0?s:length-s;
            return abs(height)*incline(min(u,length-edge),spacing)/(length-edge-.5*spacing)
                *smooth(length,length-edge,u)*lip(m,min(3.,.35*width));
        }
    }
    return 0;
}
double Profile::radius()const{return .5*width*(1+abs(diagonal))+length;}
const Site::Cell& Site::cell(double x,double y)const{
    auto index=[](double v,int count){return int(clamp(v*.05+margin,0.,double(count-1)));};
    return grid[index(y,rows)*cols+index(x,cols)];
}
Site::Site(bool original,bool apronOnly,bool pass,bool footings,bool gravel):extended(!original),grid(cols*rows) {
    auto add=[&](Feature f,double x,double y,double l,double w,double h,double e=.04,double spacing=0,double slope=0) {
        features.push_back({f,x,y,l,w,h,e,spacing,slope});
    };
    auto patch=[&](double x,double y,double w,double h,Surface type,double skew=0){patches.push_back({{x,y,w,h},type,skew});};
    // Ride station. Centerline at y=550 is part of the circuit.
    add(Feature::Bump,580,550.79,1,1.12,.05);
    for(double y:{610.,640.,670.}){
        double dir=y==610?1:y==640?-1:0;
        add(Feature::Bump,610,y+.792*dir,1,dir?.7:5,.05);
        add(Feature::Bump,695,y+.792*dir,3.6,dir?.7:5,.075);
        for(int i=0;i<3;i++) add(Feature::Bar,780+60*i,y+.792*dir,.12,dir?.68:5,
            std::array<double,3>{.01,.025,.05}[i],.012);
        add(Feature::Bump,1030,y,2.2,5,.075,.08,0,.68);
    }
    for(int i=0;i<12;i++) add(Feature::Bump,615+12*i,700+(i%2?.792:-.792),1,.8,.046);
    for(int i=0;i<3;i++) add(Feature::Bar,615+100*i,730.792,.6,.4,-.035*(i+1),.027);
    for(int i=0;i<13;i++) add(Feature::Bar,610+1.15*i,760.79,1.1,.65,.1,.036);
    int idx=0;
    for(double space:{.5,1.,2.,3.,5.}) add(Feature::Sinus,610+100*idx++,790,60,6,.019,.02,space);
    add(Feature::Bump,640,820,18,8,.95,.1);
    add(Feature::Bump,700,820,10,8,.92,.1);
    // 35 m easements, 100 m of constant slope in each direction.
    for(int i=0;i<4;i++)add(Feature::Grade,1410,570+80*i,340,74,std::array<double,4>{.05,.1,.2,.3}[i],35,29);
    for(int i=0;i<4;i++)add(Feature::Bank,1340+i*112,860,110,24,std::array<double,4>{.02,-.02,.08,-.08}[i],15,6);
    add(Feature::Curb,1123,390,4.6,5,curbStock,.012,.152);
    add(Feature::Curb,1123,350,4.6,5,.15,.012,.241);
    add(Feature::Launch,1185,150,16,10,2.45,1.5);
    add(Feature::Ditch,1185,111.97,35,3.5,-1.34,4,1.15);
    add(Feature::Launch,1181,109.18,7,1.38,1.14,.18);
    add(Feature::Bar,1305,150,1.25,1.05,.215,.15);
    patch(95,1075,1810,30,Surface::Wet);
    patch(95,1120,1810,15,Surface::Polish);
    patch(96,550,48,180,Surface::Concrete);
    patch(290,330-14,84,28,Surface::Wet);
    patch(395,316,56,28,Surface::Paint,.42);
    patch(468,316,68,28,Surface::Polish);
    patch(548,316,72,28,Surface::Water);
    patch(645,316,65,28,Surface::Gravel);
    patch(230,250,195,40,Surface::Ice);
    patch(447,250,198,40,Surface::Snow);
    patch(224,190,115,40,Surface::Cobbles);
    patch(370,190,161,40,Surface::Mud);
    patch(190,120,490,40,Surface::Concrete);
    patch(728,352,85,81,Surface::Wet,.1);
    patch(965,370,740,52,Surface::Concrete);
    patch(1080,99,445,235,Surface::Concrete);
    patch(1550,140,323,170,Surface::Concrete);
    auto object=[&](double x,double y,double w,double l,double h,Solid kind,double a=0,double bottom=0){
        objects.push_back({{x,y,bottom+.5*h},{.5*w,.5*l,.5*h},a,kind,int(objects.size())});
    };
    object(1220,310,1,17,1.65,Solid::Wall);
    object(1220,274.5,1,8.5,1.5,Solid::Wall);
    object(1220,230,.254,.254,5.2,Solid::Post);
    object(1220,190,2,7,1.25,Solid::Foam);
    for(int hand:{-1,1}){
        auto& lane=start(hand<0?Location::EdgeRight:Location::EdgeLeft);
        object(1360+Flat150::depth*.5,lane.p.y+hand*(.25*spec::width+Flat150::width*.5),
            Flat150::depth,Flat150::width,Flat150::height,hand<0?Solid::EdgeRight:Solid::EdgeLeft);
    }
    object(1410,320,36,.52,.79,Solid::Rail,.08);
    object(1530,417,103,16,7.5,Solid::Building);
    object(1030,1170,140,18,8.2,Solid::Building);
    object(810,963,50,16,11.8,Solid::Building);
    object(853,963,14,16,18.3,Solid::Building);
    object(111,889,115,29,6.1,Solid::Building);
    object(1842,1100,65,20,7.5,Solid::Building,0,6.5);
    for(double y:{2.,1198.})object(1000,y,1996,.5,1.1,Solid::Fence);
    for(double x:{2.,1998.})object(x,600,.5,1196,1.1,Solid::Fence);
    originalObjects=objects.size();
    if(!original)buildCourses();
    // Closed cardinal spline, resampled per chord at a maximum of about 2 m.
    std::vector<V> path={{1100,1010},{845,1010},{666,1010},{545,978},{463,861},{397,785},{300,750},
        {229.289,720.711},{200,650},{229.289,579.289},{300,550},{433,550},{557,550},{606,550},
        {654,523},{705,439},{757,392},{813,387},{868,421},{940,504},{1020,535},{1192,535},
        {1350,570},{1410,570},{1570,570},{1750,570},{1805,570},{1884,612},{1912,699},
        {1884,823},{1816,918},{1715,980},{1595,1010},{1405,1010}};
    int count=int(path.size()); auto p=[&](int i){return path[(i+count)%count];};
    auto tangent=[&](int i){return unit(unit(p(i+1)-p(i))+unit(p(i)-p(i-1)));};
    for(int i=0;i<count;i++){
        double l=gap(p(i+1),p(i));
        V a=p(i),b=p(i+1),u=tangent(i)*l,v=tangent(i+1)*l;
        int n=int(std::ceil(l/1.8));
        for(int j=0;j<n;j++){
            double t=double(j)/n;
            V pos=mix(a,b,t*t*(3-2*t))+u*(t*sq(1-t))-v*(t*t*(1-t));
            V dir=unit((b-a)*(6*t*(1-t))+u*((1-t)*(1-3*t))+v*(t*(3*t-2)));
            if(!route.empty()) length+=gap(pos,route.back().p);
            route.push_back({pos,dir,length});
        }
    }
    length+=gap(route.back().p,route.front().p);
    for(int i=0;i<24;i++){auto r=at(length*i/24);gates.push_back({r.p,r.tangent,r.distance});}
    for(int j=0;j<rows;j++) for(int i=0;i<cols;i++){
        double x=(i-margin)*20+10,y=(j-margin)*20+10;
        auto& c=grid[j*cols+i];
        for(size_t k=0;k<features.size();k++){
            auto& f=features[k];
            if(abs(x-f.x-.5*f.length)<12+.5*(f.length+f.width*abs(f.diagonal))&&abs(y-f.y)<12+.5*f.width)c.profile.push_back(int(k));
        }
        for(size_t k=0;k<patches.size();k++){
            auto a=patches[k].area;
            if(abs(x-a.x-a.w*.5)<11+a.w*.5+abs(patches[k].shear)*a.h && abs(y-a.y-a.h*.5)<11+a.h*.5)c.patch.push_back(int(k));
        }
        for(size_t k=0;k<route.size();k++)
            if(abs(x-route[k].p.x)<30&&abs(y-route[k].p.y)<30)c.segment.push_back(int(k));
    }
    if(!original){
        furnish();equipCourses();forest(pass&&!apronOnly);
        apronFirst=markers.size();
        apron::arrange(markers);
    }
    archFirst=objects.size();
    if(!original&&!apronOnly)arch::equip(*this);
    passFirst=objects.size();
    mountains=pass&&!original&&!apronOnly;
    if(mountains)alpine::furnish(*this);
    trailFirst=objects.size();
    trail=mountains&&footings&&gravel;
    if(trail)timber::furnish(*this);
    if(mountains&&footings)anchorColumns();
    if(trail)gust::equip(*this);
    indexObjects();
    for(auto& d:features)
        if(d.type==Feature::Launch||d.type==Feature::Ditch||d.type==Feature::Curb||
           d.type==Feature::Flight||(d.type==Feature::Stone&&abs(d.height)>.105)||
           (d.type==Feature::Bar&&abs(d.height)>.09))
            relief.emplace_back(*this,d);
}
const Site& site(){static const Site s;return s;}
const Site& postSite(){static const Site old(false,false,true,true,false);return old;}
const Site& ridgeSite(){static const Site old(false,false,true,false);return old;}
const Site& fencedSite(){static const Site old(false,false,false);return old;}
const Site& apronSite(){static const Site old(false,true);return old;}
const Site& originalSite(){static const Site old(true);return old;}
RoutePoint Site::at(double s)const{
    s=std::fmod(s,length);if(s<0)s+=length;
    auto it=std::upper_bound(route.begin(),route.end(),s,[](double x,const RoutePoint& p){return x<p.distance;});
    auto a=*(it-1),b=it==route.end()?route.front():*it;
    double t=(s-a.distance)/((it==route.end()?length:b.distance)-a.distance);
    return {mix(a.p,b.p,t),unit(mix(a.tangent,b.tangent,t)),s};
}
RoutePoint Site::nearest(V p)const{
    auto& local=cell(p.x,p.y).segment;
    double best=1e16; int k=0;
    auto test=[&](int i){double d=norm2(route[i].p-p.flat());if(d<best){best=d;k=i;}};
    if(local.empty()){for(size_t i=0;i<route.size();i++)test(int(i));}
    else for(int i:local)test(i);
    auto a=route[k];return at(a.distance+dot(p-a.p,a.tangent));
}
double Site::height(double x,double y)const{
    if(extended&&beyond({x,y}))return mountains?outerElevation(x,y,trail):alpine::oldHills(x,y);
    double h=0;
    for(int k:cell(x,y).profile)h+=features[k].sample(x,y);
    return h;
}
const std::vector<int>& Site::nearby(double x,double y)const{return cell(x,y).solid;}
const std::vector<int>& Site::localFeatures(double x,double y)const{return cell(x,y).profile;}
Surface Site::surface(double x,double y)const{
    if(mountains&&y>=1146.&&((y<=1200.&&abs(x-alpine::gate)<8.)||alpine::Pass::covers(x,y)))
        return alpine::pass().surface(x,y,trail);
    auto& c=cell(x,y);
    for(int k:c.patch){
        const auto& p=patches[k];
        if(p.contains(x,y))return p.type;
    }
    bool paved=Rect{64,986,1870,160}.contains(x,y)||Rect{95,448,410,410}.contains(x,y)
        ||Rect{540,535,735,321}.contains(x,y)||Rect{1300,520,612,360}.contains(x,y)
        ||Rect{83,95,713,340}.contains(x,y)||Rect{990,85,920,346}.contains(x,y)
        ||Rect{58,875,176,35}.contains(x,y)||Rect{765,942,124,43}.contains(x,y)
        ||Rect{935,1140,190,50}.contains(x,y)||Rect{1630,310,28,230}.contains(x,y)
        ||Rect{181,855,30,170}.contains(x,y)||Rect{276,415,48,40}.contains(x,y)
        ||Rect{390,628,168,26}.contains(x,y)||Rect{1260,616,105,24}.contains(x,y);
    if(paved)return Surface::Dry;
    for(int k:c.segment)if(sq(x-route[k].p.x)+sq(y-route[k].p.y)<sq(11.5))return Surface::Dry;
    return Surface::Grass;
}
double curbProfile(const Road& r,V p){
    if(r.layout==Fixture::LeftStrike||r.layout==Fixture::RightStrike)
        return strike(p.x-r.curbX,p.y*(r.layout==Fixture::LeftStrike?1:-1),r.curbHeight,r.curbAngle);
    if(adjustable(r)&&abs(p.y-390.)<3.)return strike(p.x-1123.,p.y-390.,leftCurb(r),.152);
    if(testSite(r) && p.x>=1123&&p.x<=1127.6 && p.y>345&&p.y<395)
        return terrainFor(r).height(p.x,p.y);
    return 0;
}
double elevation(const Road& r,V p){
    if(r.track.near(p))return r.track.rise(p);
    switch(equipmentFor(r.layout)){
        case Fixture::Original:return originalSite().height(p.x,p.y);
        case Fixture::OriginalKerbFree:return p.y>345&&p.y<395&&p.x>1122&&p.x<1128?0:originalSite().height(p.x,p.y);
        case Fixture::TracksideCurb:case Fixture::ApronCurb:case Fixture::FixedCurb:case Fixture::AdjustableCurb:
            if(p.x>=1123.&&p.x<=1127.6&&abs(p.y-390.)<3.)return curbProfile(r,p);
            [[fallthrough]];
        case Fixture::Trackside:case Fixture::Apron:case Fixture::FixedSite:case Fixture::Site:return terrainFor(r).height(p.x,p.y);
        case Fixture::TracksideFree:case Fixture::ApronFree:case Fixture::FixedFree:case Fixture::KerbFree:return p.y>345&&p.y<395&&p.x>1122&&p.x<1128?0:terrainFor(r).height(p.x,p.y);
        case Fixture::Incline:return r.grade*p.x;
        case Fixture::LeftBump:if(p.y<.35)return 0;[[fallthrough]];
        case Fixture::BothBump:return .05*bump(p.x-10);
        case Fixture::LeftStrike:case Fixture::RightStrike:return curbProfile(r,p);
        default:return 0;
    }
}
Surface baseSurfaceAt(const Road& r,V p){
    if(r.track.near(p))return r.track.material(p);
    if(archOpen(r)&&arch::paved(p))return Surface::Dry;
    if(onSite(r))return terrainFor(r).surface(p.x,p.y);
    if((r.layout==Fixture::LowLeft&&p.y>0)||(r.layout==Fixture::LowRight&&p.y<0))return Surface::Polish;
    return r.constant;
}
Surface surfaceAt(const Road& r,V p){
    auto base=baseSurfaceAt(r,p);
    if(r.weather==Weather::Clear)return base;
    bool drains=r.weather==Weather::Downpour&&
        ((arch::near(r,p,.7)&&p.z>.05)||roadNormal(r,p).z<.995);
    return weather::apply(r.weather,base,p,drains).type;
}
V roadNormal(const Road& r,V p,double b){
    return unit({elevation(r,p-X*b)-elevation(r,p+X*b),elevation(r,p-Y*b)-elevation(r,p+Y*b),2*b},Z);
}
}
