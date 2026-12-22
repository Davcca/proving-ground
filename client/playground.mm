#include "playground.hpp"
#include "lane_objects.hpp"
#include "highloop.hpp"
#include "works_view.hpp"
#include "stack_view.hpp"
#include "draw.hpp"

namespace pg::art {
using namespace ui;
namespace {
using GameType=apron::Event;
constexpr RGB coal=0x10181e,mutedBlue=0x96a8b1,orange=0xff9a32,azure=0x4caafa,
    danger=0xff654e,field=0x22303a;
constexpr RGB ranks[]={0xa1b1b8,0xf5a567,0xc0d5df,0xffd06a};
constexpr const char* objectives[]={
    "Clear ten drums","Start a chain of sixteen","Find the middle of the goal",
    "Stop closest to the center","Collect seven amber drums","Send the ball through the rack"};
constexpr const char* tips[]={
    "A drum counts as soon as it tips past 61°. A faster clear wins the tie.",
    "Tap the first pin, then brake. Leave the rest to gravity.",
    "Set the angle and let the car coast. A post ends the shot.",
    "Adjust the speed by 1 km/h. The ball has to come to rest.",
    "Aim at the white V marks. Avoid the blue drums with two bars.",
    "The ball has 43 m to travel. Try a little more speed for the back row."};
constexpr const char* cues[]={
    "Drive through the rack","Tap the lead pin, then brake","Kick the ball, then brake",
    "Nudge the ball, then brake","Follow amber, avoid blue","Hit the ball, then brake"};
void capText(string label,double x,double y,RGB tint=mutedBlue,double align=0.,double size=12.4){
    text(label,x,y,size,tint,Bold,align,1.3);
}
string metric(int i,double value){
    if(apron::distance(i))return fmt(value<10.?"%.3f m":"%.1f m",value);
    return fmt("%d / %d",int(value),int(apron::goals[i].gold));
}
string ruling(apron::Status status){
    using S=apron::Status;
    switch(status){
    case S::Line:return "Car crossed the red line";
    case S::Miss:return "Missed the target";
    case S::Post:return "Hit a goalpost";
    case S::Short:return "Short of the goal";
    case S::Wide:return "Wide of the posts";
    case S::Timeout:return "Time expired";
    case S::Left:return "Left the lane";
    default:return "";
    }
}
}
namespace playground {
const char* objective(int id){return objectives[id];}
string scoreText(int id,double value,bool){return metric(id,value);}
void results(Pilot& p,double x,double y,double w){
    int i=p.station-apronFirst;
    auto& book=p.game.arcade;
    auto& best=book.best[i];
    int medal=best.medals(i);
    rect(x,y,w,254,coal,.93,9);border(x,y,w,254,white,.115,9);
    capText("PERSONAL BEST",x+19,y+26);
    text(fmt("%d / 18 medals",book.medals()),x+w-19,y+26,15,ice,Digits,1);
    if(best.seconds){
        text(metric(i,best.value),x+18,y+68,30,white,Digits,0,-.55);
        text(fmt("%s   %.3f s",series::rank(medal),best.seconds),x+w-19,y+68,18,ranks[medal],Digits,1);
    }else text("Set your first score",x+18,y+67,23,white,Bold,0,-.45);
    rect(x+18,y+102,w-36,1,white,.14);
    auto goal=apron::goals[i];
    for(int k=0;k<3;k++){
        double t=y+132+44*k;
        circle(x+28,t,7.3,ranks[k+1],medal>=k+1?1.:.28);
        if(medal<k+1)circle(x+28,t,5.,coal);
        text(series::rank(k+1),x+50,t,17,ranks[k+1],Bold);
        double value=std::array{goal.bronze,goal.silver,goal.gold}[k];
        string target=apron::distance(i)?fmt("Within %g m",value):
            fmt(i==int(GameType::Colors)?"%d points":"%d down",int(value));
        text(target,x+w-19,t,17,white,Digits,1);
    }
}
void diagram(Pilot& p,double x,double y,double w){
    int i=p.station-apronFirst;
    auto event=GameType(i);
    auto& t=apron::tests[i];
    auto m=apron::approach(apron::location(i),p.shotAngle());
    bool ball=apron::ballEvent(i),rows=event==GameType::Colors;
    double h=w*.60;
    rect(x,y,w,h,field,.98,9);
    border(x,y,w,h,white,.13,9);
    capText("OBJECTIVE",x+24,y+28,ice);
    text(fmt("%g s",apron::goals[i].seconds),x+w-22,y+27,15,mutedBlue,Digits,1);
    text(objectives[i],x+22,y+62,24.5,white,Bold,0,-.52,1,w-44);
    // Draw the same objects as the live course. Expand lateral distances
    // on long lanes so that a single quarter-degree click is visible.
    double start=t.at.x-(rows?11.:ball?17.:9.);
    double end=t.end.x+(event==GameType::Curl?10.:rows?2.:6.);
    double leftEdge=x+29,rightEdge=x+w-29;
    double sx=(rightEdge-leftEdge)/(end-start);
    double sy=min(26.,(h-174.)/(rows?7.:ball?16.8:9.5));
    double cy=y+h*.50+5+(event==GameType::Kick?-1.35*sy:event==GameType::Chain?sy:0.);
    auto project=[&](V a){return V{leftEdge+(a.x-start)*sx,cy-(a.y-t.at.y)*sy};};
    double top=y+91,bottom=y+h-80;
    rect(x+17,top,w-34,bottom-top,coal,.61,6);
    for(double a=top+20.;a<bottom;a+=20.)rect(x+19,a,w-38,1,white,.04);
    for(double a=x+37;a<x+w-20;a+=20.)rect(a,top+2,1,bottom-top-4,white,.04);
    auto dot=[&](V a,double radius,RGB tint){
        circle(a.x+2,a.y+3,radius+1,coal,.96);circle(a.x,a.y,radius,tint);
        if(radius>4.)circle(a.x-1,a.y-1,radius*.54,white,.31);
    };
    auto target=project(t.end);
    if(event==GameType::Kick){
        stroke({target-Y*(4.28*sy),target+Y*(4.28*sy)},azure,3.);
        stroke({target-Y*(.50*sy),target+Y*(.50*sy)},orange,7.);
        stroke({target-X*8,target+X*8},white,2.);
    }else if(event==GameType::Curl){
        for(double r:{7.,3.,1.}){
            double radius=r*min(sx,sy);
            RGB tint=r==1.?orange:r==3.?ice:azure;
            circle(target.x,target.y,radius,tint,.31);
            border(target.x-radius,target.y-radius,2*radius,2*radius,tint,1,radius,2.4);
        }
    }else if(rows){
        for(int j=0;j<2;j++)for(int k=0;k<12;k++)
            rect(target.x+6*j,cy-36+6*k,6.,6.,(j+k)%2?white:coal,.82);
        std::vector<V> line;
        for(int k=0;k<7;k++)line.push_back(project(t.at+V{k*16.8,apron::sequence[k]*1.44}));
        stroke(line,orange,3.,.43);
    }
    if(t.line){
        double stop=project({t.line,t.at.y}).x;
        rect(stop-2,top+13,4,bottom-top-26,danger,.88,2);
        for(double b=top+14;b+10<bottom-32;b+=14)stroke({{stop+5,b},{stop+11,b+6}},danger,2.,.84);
        rect(stop-26,bottom-30,52,21,danger,1,4);
        text("STOP",stop,bottom-19,12,coal,Heavy,.5,.75);
    }
    V dir=heading(m.yaw);
    auto near=t.at+dir*((start+19./sx-t.at.x)/dir.x);
    V car=project(near),b=project(t.at);
    stroke({car,b},white,1.8,.76);
    if(ball){
        V to=project(t.at+dir*((t.end.x-t.at.x)/dir.x));
        for(int j=0;j<18;j++)stroke({mix(b,to,j/18.),mix(b,to,(j+.50)/18.)},ice,2.,.95);
        stroke({to-Y*6,to+Y*6},ice,2.8);
    }
    V a=unit(b-car),d=left(a);
    polygon({car+a*18,car-a*11-d*10,car-a*6,car-a*11+d*10},white);
    for(int k=0;k<t.size;k++){
        auto& m=site().markers[site().apronFirst+t.first+k];
        RGB tint=m.flag==apron::Amber?orange:m.flag==apron::Blue?azure:white;
        V pos=project(m.foot);
        if(m.ball()){
            dot(pos,13.,tint);
            stroke({pos+V{-10,-6},pos+V{-4,-2},pos+V{2,-2},pos+V{9,-8}},white,2.85);
        }else if(rows){
            dot(pos,11.,tint);
            if(m.flag==apron::Amber)stroke({pos+V{-5,-2},pos+Y*3,pos+V{5,-2}},coal,2.5);
            else for(int j:{-1,1})rect(pos.x-5,pos.y+2*j-1,10,2,coal);
        }else dot(pos,event==GameType::Bowl?3.4:event==GameType::Chain?4.7:7.4,tint);
    }
    const auto& prop=site().markers[site().apronFirst+t.first];
    string desc=fmt("%.1f kg   /   ",prop.mass());
    desc+=ball?fmt("Ball     •     %.0f m to target",gap(t.at,t.end)):
        event==GameType::Colors?"Drums     •     7 pairs":event==GameType::Chain?"Pins     •     45 cm spacing":"Drums     •     4 rows";
    text(desc,x+23,y+h-52,16,ice,Digits,0,0,1,w-46);
    text(tips[i],x+23,y+h-24,16,white,Medium,0,0,1,w-46);
}
void score(Pilot& p){
    auto& r=p.game.round;
    auto& t=apron::tests[r.id];
    auto& g=apron::goals[r.id];
    auto& c=p.game.car;
    bool shortForm=p.diagnostics||p.monitor||p.carActions;
    if(p.monitor)return;
    double x=39,y=25,w=418,h=shortForm?83.:118.;
    rect(x-7,y,w,h,coal,.84,9);
    string name=start(apron::location(r.id)).label;
    capText("A"+std::to_string(r.id+1)+"    /    "+name,x+10,y+23,ice,0,13.);
    string help;
    RGB tone=white;
    if(r.done()){
        if(r.finished()){
            int rank=apron::award(r.id,r.value);
            text(metric(r.id,r.value),x+10,y+58,25,white,Digits,0,-.3,1,w-206);
            text(series::rank(rank),x+w-33,y+58,22,ranks[rank],Bold,1);
            text(fmt("%.3f s",r.seconds),x+w-33,y+23,16,muted,Digits,1);
            help=!r.persisted?"Score in memory only":r.newBest?"Personal best":"Try for a new best";
        }else{
            text(ruling(r.status),x+10,y+58,23,danger,Bold);
            help="Retry from the same start";
        }
        if(!shortForm){
            text(help,x+10,y+94,15.2,muted,Medium);
            string key=p.padHints()?"Y    Retry":"R    Retry";
            rect(x+w-116,y+79,90,29,white,.16,5);
            text(key,x+w-71,y+94,15,white,Bold,.5);
            p.hit(x+w-116,y+76,90,35,Click::KeyAction,int(Key::Reset));
        }
        return;
    }
    if(r.first<0){
        string lead=fmt("%.0f m",max(0.,t.at.x-r.nose));
        text(lead,x+w-31,y+23,16,muted,Digits,1);
        text(cues[r.id],x+10,y+59,22,white,Bold,0,-.25,1,w-45);
        help=apron::distance(r.id)?fmt("Gold within %.1f m",g.gold):
            fmt("Gold with %d %s",int(g.gold),r.event()==GameType::Colors?"points":"down");
        if(t.line)help+="    /    Keep the car behind red";
    }else{
        double remaining=max(0.,g.seconds-r.age());
        text(fmt("%.1f s left",remaining),x+w-31,y+23,16,muted,Digits,1);
        string label;
        if(r.event()==GameType::Kick){
            label=fmt("%.1f m to goal",max(0.,t.end.x-r.object.x));
        }else if(r.event()==GameType::Curl){
            label=fmt("%.2f m from center",r.value);
        }else if(r.event()==GameType::Colors){
            label=fmt("%d amber   −   %d blue",r.amber(),r.blue());
        }else label=metric(r.id,r.value)+"   down";
        text(label,x+10,y+58,24,white,Digits,0,-.4);
        if(t.line&&abs(c.speed())>.5){
            help=fmt("Brake now     /     %.2f m to red",max(0.,t.line-r.nose));
            tone=orange;
        }else if(r.event()==GameType::Colors)help=fmt("%d points    /    %.0f m to finish",int(r.value),max(0.,t.end.x-r.nose));
        else if(apron::ballEvent(r.id))help=fmt("Ball    %.1f km/h     /     Hit    %.1f km/h",norm(r.speed)*3.6,r.impact*3.6);
        else help=fmt("Hit    %.1f km/h",r.impact*3.6);
    }
    if(!shortForm)text(help,x+10,y+93,16,tone==white?muted:tone,Medium,0,0,1,w-42);
}
namespace {
// Pick by fixed section order, never by speed or distance. When balls
// ricochet past each other, even a single-step replay seek keeps the same
// subject until a ball farther along the lane enters play.
int laneBall(const Car& c){
    auto& track=c.spec.road.track;
    auto& a=c.state;
    auto& markers=a.markers;
    if(!track.objects||!markers.count||a.clock-markers.when>10.)return -1;
    auto& lay=builder::placed(track);
    int choice=-1;
    lay.each([&](int k){
        if(!markers.live(k)||!lay.at(k).ball())return;
        const auto& m=lay.at(k);
        auto pose=markers.pose(m,k);
        auto ball=pose.p+pose.r.c*m.balance();
        if(abs(ball.y-builder::center)<18.&&ball.x>c.frame().p.x-9.&&ball.x<builder::end+42.)choice=k;
    });
    return choice;
}
}
std::optional<Shot> flight(const Car& c){
    int k=laneBall(c);
    if(k<0)return {};
    const auto& m=builder::placed(c.spec.road.track).at(k);
    const auto& body=c.state.markers.bodies[k];
    Pose pose=body.pose(m);
    V centre=pose.p+pose.r.c*m.balance();
    return Shot{centre,centre.x-m.foot.x,norm(body.velocity.value())*3.6,m.radius()};
}
std::string objects(const Car& c){
    auto& track=c.spec.road.track;
    if(!track.objects)return "No objects";
    const auto& lay=builder::placed(track);
    int pins=0,down=0,side=0;
    lay.each([&](int k){
        if(!builder::target(track.props((k-builder::LaneObjects::first)/2)))return;
        pins++;
        auto& m=c.state.markers;
        if(m.displaced(k)&&m.pose(lay.at(k),k).r.c.z<.48){++down;side=(k-builder::LaneObjects::first)%2;}
    });
    auto shot=flight(c);
    string text=shot?fmt("Ball   %.1f m    %.1f km/h",shot->metres,shot->kmh):
        builder::Goals(track).balls?"Ball off camera":"No ball";
    if(builder::Goals(track).singlePair()&&down==1)
        text+=side?"       Right pin down":"       Left pin down";
    else if(pins)text+=fmt("       Down now   %d/%d",down,pins);
    return text;
}
void cameraLabel(Pilot& p){
    auto view=p.spotView();
    if(!view)return;
    auto& box=view->box;
    double x=p.width*box.x,y=p.height*box.y,w=p.width*box.w,h=p.height*box.h;
    border(x-2,y-2,w+4,h+4,coal,.94,2.,4.);
    border(x-1,y-1,w+2,h+2,white,.58,1.,1.);
    rect(x+10,y+10,p.screen==Screen::Replay?92.:73.,23,coal,.9,4.);
    bool replay=p.screen==Screen::Replay;
    circle(x+23,y+21.5,3.55,replay?orange:ice);
    capText(replay?"REPLAY":"LIVE",x+35,y+21.5,white,0,11.8);
    if(view->post>=0){stackView::label(p.game.shown(),view->post,x,y,w,h);return;}
    if(loop::contains(p.game.loc)){highloop::cameraLabel(p,x,y,w);return;}
    if(works::contains(p.game.loc)){plant::cameraLabel(p,x,y,w);return;}
    if(p.game.loc==Location::Custom){
        auto& c=p.game.shown();
        int k=laneBall(c);
        if(k>=0){
            auto& m=builder::placed(c.spec.road.track).at(k);
            auto& body=c.state.markers.bodies[k];
            auto pose=body.pose(m);
            double distance=(pose.p+pose.r.c*m.balance()).x-m.foot.x;
            rect(x+w-225,y+10,215,23,coal,.84,4.);
            text(fmt("%.1f m    %.1f km/h    %.0f rpm",distance,norm(body.velocity.value())*3.6,
                     norm(body.spin.value())*30./pi),x+w-117,y+21.5,14.,white,Digits,.5,0,1,199.);
        }
        return;
    }
    int id=apron::index(p.game.loc);
    if(apron::ballEvent(id)){
        auto& body=p.game.shown().state.markers.bodies[site().apronFirst+apron::tests[id].first];
        double speed=norm(body.velocity.value())*3.6;
        double rpm=norm(body.spin.value())*30./pi;
        rect(x+w-194,y+10,184,23,coal,.84,4.);
        text(fmt("%.1f km/h    %.0f rpm",speed,rpm),x+w-102,y+21.5,14.,white,Digits,.5,0,1,163.);
    }
}
std::optional<Camera> actionCamera(const Game& game){
    auto& c=game.shown();
    if(!apronOpen(c.spec.road))return {};
    if(game.loc==Location::Custom){
        int k=laneBall(c);if(k<0)return {};
        auto& m=builder::placed(c.spec.road.track).at(k);
        auto pose=c.state.markers.pose(m,k);
        V ball=pose.p+pose.r.c*m.balance();
        // Keep the horizon steady as the ball bounces. Leave enough
        // space in front of it for the next pair of pins to enter view.
        double lead=mix(.22,1.67,smooth(0.,6.,ball.x-m.foot.x));
        // At speed the shot rises several metres above the cones.
        // Pull back and keep both the landing area and ball in view.
        double height=max(0.,ball.z-1.6);
        V target=ball+X*lead-Z*(height*.49);
        // Look along the lane for a moving wind shot. A cross-lane
        // camera would pass behind the 3.2 m tall blower housings.
        V angle=c.spec.road.track.windy()?V{-6.85,-1.7,6.35}:V{-4.1,-7.2,5.2};
        V eye=target+angle*(1.+height*.19);
        return Camera{eye,target,Z,36.,.051,8000.,0.,5};
    }
    if(!apron::contains(game.loc))return {};
    auto event=GameType(apron::index(game.loc));
    if(event==GameType::Colors)return {};
    int id=int(event);
    const auto& t=apron::tests[id];
    auto& a=c.state.markers;
    int j=int(site().apronFirst)+t.first;
    auto& m=site().markers[j];
    auto f=c.frame();
    V bumper=f*V{spec::nose,0,0};
    bool struck=a.displaced(j);
    if(!struck&&gap(bumper,t.at)>13.)return {};
    if(struck&&(abs(bumper.y-t.at.y)>18.||bumper.x>t.end.x+31.||bumper.x<t.at.x-22.))return {};
    V point;
    Camera camera;
    if(event==GameType::Sweep||event==GameType::Chain){
        bool chain=event==GameType::Chain;
        point=chain?apron::pin(7)+Y*.35:t.at+X*2.7;
        camera={point+V{chain?1.5:3.85,-7.3,6.45},point+Z*.38,Z,chain?34.:44.};
    }else{
        auto pose=a.pose(m,j);
        V ball=pose.p+pose.r.c*m.balance();
        if(gap(ball,t.at)>gap(t.end,t.at)+16.)return {};
        // Keep the eye on the same moving rig as the aim point. Steering
        // the eye straight to the pins used to pass over the ball. Ease off
        // the bumper, then frame the landing only within a few metres of it.
        bool curl=event==GameType::Curl,bowl=event==GameType::Bowl;
        V end=t.end+X*(bowl?1.47:0.);
        double left=end.x-ball.x;
        double close=smooth(18.,4.,left);
        V next=curl?V{-1.2,-4.,20.}:bowl?V{-5.3,-4.9,5.6}:V{-9.4,-1.7,6.7};
        V goal=end+Z*(curl?.08:.57);
        V lead=ball+X*mix(.19,1.17,smooth(1.,9.,ball.x-t.at.x));
        // A wide miss must stay in shot until it passes the line. The
        // camera is a function of pose only, so a replay can seek freely.
        double finish=smooth(5.,1.,left)*max(smooth(6.,2.,abs(ball.y-end.y)),smooth(.0,-6.,left));
        point=mix(lead,goal,finish);
        V offset=mix(V{-1.3,-8.6,4.5},next+end-goal,close);
        camera={point+offset,point,Z,mix(37.,curl?40.:bowl?41.:37.,close)};
    }
    camera.view=5;
    return camera;
}
} // namespace playground
std::optional<SpotView> Pilot::spotView()const{
    if(parkingCamera()||hideHUD||monitor||carActions||tires.showing(*this))return {};
    if(screen==Screen::Drive&&navigator.active())return {};
    bool lane=game.loc==Location::Custom&&game.shown().spec.road.track.objects;
    bool replay=screen==Screen::Replay&&!paired()&&!plot.open&&!experiment.watching();
    if(!lane&&!apron::contains(game.loc)&&!loop::contains(game.loc)&&!works::contains(game.loc))
        return stackView::inset(*this,replay);
    if(loop::contains(game.loc))return highloop::spot(*this,replay);
    if(works::contains(game.loc))return plant::spot(*this,replay);
    if(!replay&&(lane?!onLane():(!scores()||game.round.after()>4.5)))return {};
    auto lens=playground::actionCamera(game);
    if(!lens)return {};
    double w=clamp(width*.294,365.,511.),h=.546*w;
    double y=!replay&&config.video.monitor?200.:103.;
    return SpotView{*lens,{(width-w-42.)/width,y/height,w/width,h/height}};
}
} // namespace pg::art
