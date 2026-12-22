#include "navigation.hpp"
#include "pilot.hpp"
#include "tire_view.hpp"
#include "draw.hpp"
namespace pg::art {
using namespace ui;
namespace {
constexpr RGB panel=0x07121b,mint=0x76f2d5,warm=0xffc079;
V position(const Pilot& p){return (p.game.car.frame()*V{1.37,0.,0.}).flat();}
}

void Navigator::Trip::trace(const Pilot& p){
    route=field->trace(position(p),p.game.car.frame().r.a);
    notes=route.cues(p.game.car.spec.road);
}
string Navigator::Next::text(bool compact)const{
    if(!label)return "";
    if(distance<=3.)return label;
    auto d=distance<20.?std::ceil(distance):std::ceil(distance*.2)*5.;
    return fmt(compact?"%s %.0f m":"%s  ·  %.0f m",label,d);
}
bool Navigator::available(const Pilot& p)const{
    return p.screen==Screen::Stations&&(p.origin==Screen::Drive||p.origin==Screen::Pause)&&
        !p.logReturn&&!p.guideReturn&&!p.trialReturn&&p.game.mode==Mode::Free&&
        !p.game.match.drive&&!p.game.retry&&!p.game.reviewing;
}
void Navigator::open(Pilot& p){
    if(!available(p))return;
    Location dest=stations[p.station].loc;
    preview.field=active()&&current.field->place==dest?
        current.field:std::make_shared<const directions::Field>(dest);
    preview.marks=current.marks;
    preview.trace(p);
    planning=true;
    p.hits.clear();
}
void Navigator::key(Pilot& p,Key k){
    if(k==Key::Reset){preview.marks=!preview.marks;return;}
    if(k==Key::Back||k==Key::Map||k==Key::Options){
        planning=false;preview={};p.hits.clear();return;
    }
    bool stop=k==Key::Space&&active();
    if(!(stop||(k==Key::Accept&&preview.valid())))return;
    bool marks=preview.marks;
    current=stop?Trip{}:std::move(preview);
    current.marks=marks;
    preview={};planning=false;changes=0;arrival=rerouted=-1.;next=0.;
    fix=current.route.nearest(position(p));
    // Nothing from the station setup applies to an existing drive.
    // Back from the map also leaves the launch, personal best and car alone.
    p.enter(p.origin);
}
void Navigator::update(Pilot& p,const Camera& cam){
    if(!active()||p.screen!=Screen::Drive)return;
    if(p.game.mode!=Mode::Free||p.game.match.drive){*this={};return;}
    camera=cam;
    if(arrival>=0.){
        if(p.time-arrival>5.5)current.field.reset();
        return;
    }
    auto at=position(p);
    fix=current.route.nearest(at);
    if(fix.gap>11.&&p.time>=next){
        current.trace(p);
        next=p.time+.72;
        if(current.valid()){++changes;rerouted=p.time;}
        fix=current.route.nearest(at);
    }
    if(current.valid()&&fix.metres<8.&&gap(at,current.field->goal)<4.4)arrival=p.time;
    alerts[0]=alerts[1]={};
    double ahead=clamp(38.+abs(p.game.car.speed())*3.4,48.,154.);
    for(const auto& cue:current.notes){
        if(fix.metres<cue.end)continue;
        auto& nextCue=alerts[cue.turn];
        double d=fix.metres-cue.begin;
        if(d>ahead||nextCue.label)continue;
        // A prompt for a continuous surface would hide the next change
        // for the whole trip. Keep it for a few metres past the transition.
        if(!cue.turn&&d<-17.)continue;
        nextCue={cue.label,max(0.,d)};
    }
}
void Navigator::radar(V center,V pos,double yaw,double scale,double radius)const{
    if(!current.valid())return;
    auto rot=rz(yaw-pi*.5);
    auto point=[&](V world){
        auto v=world-pos;
        return rot*V{v.x,-v.y}*scale+V{0,32};
    };
    double horizon=fix.metres;
    V a=point(fix.point);
    std::vector<V> path;
    if(norm(a)<radius-6.)path.push_back(a+center);
    // Clip even a very long straight as it leaves the circular map.
    for(size_t j=1;j<current.route.line.size();++j){
        if(current.route.remaining[j]>=horizon)continue;
        V b=point(current.route.line[j]);
        if(norm(b)>=radius-6.){
            if(norm(a)<radius-6.){
                V d=unit(b-a);
                double l=dot(a,d);
                path.push_back(center+a+d*(sqrt(max(0.,l*l+sq(radius-6.)-norm2(a)))-l));
            }
            break;
        }
        path.push_back(center+b);a=b;
    }
    if(path.size()>=2){
        routeStroke(path,panel,9.);
        routeStroke(path,mint,4.7);
    }
    V goal=point(current.field->goal);
    if(norm(goal)<radius-10.){
        V c=center+goal;
        circle(c.x,c.y,9,panel);
        circle(c.x,c.y,7.3,mint);
        circle(c.x,c.y,3.8,panel);
    }
}
void Navigator::headingCard(Pilot& p)const{
    if(!active())return;
    auto& g=p.game;
    bool arrived=arrival>=0.;
    auto label=start(current.field->place).label;
    string guide=p.driveBinding(Key::Map,PadKey::Left);
    V c{88,69};
    rect(35,25,386,89,panel,.90,11);
    auto note=arrived?string("ARRIVED"):!current.valid()?string("RETURN TO OPEN GROUND"):
              rerouted>=0.&&p.time-rerouted<1.6?string("ROUTE UPDATED"):
              fmt("%.0f M   /   FREE DRIVE",std::ceil(fix.metres+fix.gap));
    text(note,146,51,13.2,arrived?warm:mint,Bold,0,1.3,1,262.);
    text(label,145,82,23.,white,Bold,0,-.55,1,256.);
    circle(c.x,c.y,32,arrived?warm:mint,.13);
    if(arrived){
        stroke({c+V{-13,-1},c+V{-3,9},c+V{15,-10}},warm,4.3);
    }else{
        double look=clamp(12.+abs(g.car.speed())*1.12,12.,47.);
        auto aim=current.valid()?current.route.at(fix.metres-look):current.field->goal;
        auto d=aim-position(p);
        V v=unit(rz(angle(g.car.frame().r.a)-pi*.5)*V{d.x,-d.y});
        auto color=current.valid()?mint:warm;
        polygon({c+v*22.,c-v*13.+left(v)*13.,c-v*7.,c-v*13.-left(v)*13.},color);
    }
    p.hit(35,25,386,89,Click::KeyAction,int(Key::Map));
    if(arrived){
        rect(35,120,386,38,panel,.84,7);
        text(guide+"   Map for a fresh start",55,139,16,white,Medium);
    }else if(alerts[0].label||alerts[1].label){
        rect(35,120,386,40,panel,.90,7);
        bool paired=alerts[0].label&&alerts[1].label;
        if(paired)rect(228,129,1,22,white,.21);
        for(int i=0;i<2;++i)if(alerts[i].label){
            bool right=paired&&i;
            text(alerts[i].text(),right?405:51,140.,17.,i?white:warm,Bold,right?1:0,-.18,1.,paired?166.:350.);
        }
    }
}
void Navigator::lines(const Pilot& p)const{
    if(!current.marks||!current.valid()||arrival>=0.||p.rig.rear||camera.view==4||camera.view==5||
       p.tires.showing(p)||p.monitor||p.carActions||p.diagnostics)return;
    const auto& g=p.game;
    const auto& road=g.car.spec.road;
    auto pos=position(p);
    tires::Projection projection(camera,p.width,p.height);
    // Sparse projected chevrons, anchored in metres from the finish to
    // prevent swimming between frames. Stop at a crest or a vertical edge.
    auto sample=[&](double s){
        V at=current.route.at(s);
        at.z=elevation(road,at)+.14;
        return at;
    };
    double mod=12.;
    V previous{-1.e4,0.,0.};
    double front=fix.metres;
    for(double at=std::floor(front/mod)*mod;at>=0.&&at>front-99.;at-=mod){
        V here=sample(at);
        double dist=gap(here,pos);
        if(dist<9.)continue;
        auto point=projection.pixel(here);
        if(!point||point->x<33.||point->x>p.width-33.||point->y<p.height*.19||point->y>p.height*.73)continue;
        if(gap(*point,previous)<18.)continue;
        // The dashboard display carries the route behind the A-pillars.
        if(camera.view==1&&(point->x<p.width*.30||point->x>p.width*.75||
            point->y>p.height*.53||abs(p.rig.lookX)>.28))continue;
        bool hidden=false;
        for(double k=4.;k<dist-2.;k+=3.){
            V test=mix(camera.position,here,k/dist);
            if(test.z<elevation(road,test)){hidden=true;break;}
        }
        if(hidden)break;
        V f=unit((sample(at-1.)-sample(at+1.)).flat());
        double radius=clamp(.65+.013*dist,.8,1.65);
        auto q=projection.pixel(here+f*radius);
        if(!q||gap(*q,*point)<.08)continue;
        V travel=unit(*q-*point);
        // Keep the guide legible at a shallow angle to the road. It is
        // projected HUD ink, not an actual strip of luminous pavement.
        double size=clamp(335./dist,7.3,18.);
        double alpha=.95*smooth(8.,15.,dist)*smooth(98.,51.,dist);
        if(alpha<.08)continue;
        V tip=*point+travel*(.42*size),tail=*point-travel*(.37*size);
        V wing=left(travel)*size;
        stroke({tail+wing,tip,tail-wing},panel,size*.39+2.7,alpha*.85);
        stroke({tail+wing,tip,tail-wing},at==0.?warm:mint,size*.32,alpha);
        previous=*point;
    }
}
}
