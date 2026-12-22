#include "dimensions.hpp"
#include "body_points.hpp"
#include "lab.hpp"
#include <stdexcept>
namespace pg {
namespace {
using ZN=Zone;
using SV=SheetView;
using Duo=std::array<int,2>;
double span(V a,V b){return 1000.*norm(a-b);}
}
Datum attachDatum(std::string id,V at,Zone group){
    // Find the foot of the hole on the relevant beam. The point can
    // sit on a flange, a little away from the neutral axis. Preserve
    // that arm when the beam changes direction under load.
    const auto& d=frameDef();
    Datum item{std::move(id),at};
    double near=sq(.15);
    for(int k=0;k<int(d.links.size());k++){
        auto& m=d.links[k];auto& l=d.patch[m.a];auto& r=d.patch[m.b];
        if(m.kind!=JointType::Beam||l.zone!=group||r.zone!=group)continue;
        V e=r.at-l.at;
        double t=sat(dot(at-l.at,e)/norm2(e));
        V seat=at-mix(l.at,r.at,t);
        double dist=norm2(seat);
        if(dist<near){item.member=k;item.fraction=t;item.seat=seat;near=dist;}
    }
    if(item.member<0)throw std::runtime_error("Missing structural support for "+item.id);
    return item;
}
const char* viewLabel(SV view){
    constexpr const char* labels[]={"Underbody","Left opening","Right opening","Front bay","Rear panel","Roof bows","Dash opening"};
    return labels[int(view)];
}
V Datum::position(const ImpactFrame& f)const{
    const auto& d=frameDef();const auto& beam=d.links[member];
    V a=travel(f,beam.a),b=travel(f,beam.b);
    if(f.failure[member]==255)return at+(fraction<.5?a:b);
    // Minimal rotation, without any inferred spin about the member.
    V u=beam.axis, v=unit(d.patch[beam.b].at-d.patch[beam.a].at+b-a,u);
    V axis=cross(u,v),d1=cross(axis,seat);
    double c=dot(u,v);
    V rotation=c>-.99999?d1+cross(axis,d1)/(1.+c):-2.*reject(seat,u);
    return at+mix(a,b,fraction)+rotation;
}
BodyGrid::BodyGrid(){
    auto point=[&](std::string id,V at,ZN z){
        int k=int(marks.size());
        marks.push_back(attachDatum(std::move(id),at,z));
        return k;
    };
    auto pair=[&](std::string id,V at,ZN z){
        return Duo{point(id+"L",at,z),point(id+"R",body::side(at,-1),z)};
    };
    auto link=[&](SV v,int a,int b,double length,const char* name,bool mirror=false){
        spans.push_back({a,b,length,v,name,mirror});
    };
    auto across=[&](SV v,Duo station,double length,const char* name){
        link(v,station[0],station[1],length,name);
    };
    auto diagonal=[&](SV v,Duo front,Duo back,double length,const char* name){
        link(v,front[0],back[1],length,name);
        link(v,front[1],back[0],length,name,true);
    };
    // Centre-to-centre distances from figures 1 to 6. The point IDs
    // are ours. Each mirrored diagonal can change independently in a hit.
    Duo u[8];
    constexpr Zone zone[]={ZN::CrashBox,ZN::FrontRail,ZN::FrontRail,ZN::LowerRocker,ZN::LowerRocker,
                           ZN::RearRail,ZN::RearRail,ZN::RearRail};
    constexpr double widths[]={1050,802,650,1440,1440,1076,770,917};
    constexpr const char* sections[]={"Front ends","Rail noses","Rail heels","Front floor","Rear floor",
                                      "Rear heels","Rear rails","Rear ends"};
    for(int i=0;i<8;i++){
        u[i]=pair("U"+std::to_string(i+1),body::lower[i],zone[i]);
        across(SV::Floor,u[i],widths[i],sections[i]);
    }
    diagonal(SV::Floor,u[0],u[1],968,"Front boxes");
    diagonal(SV::Floor,u[1],u[2],836,"Front rails");
    diagonal(SV::Floor,u[3],u[4],2309,"Floor pan");
    diagonal(SV::Floor,u[5],u[6],1111,"Rear rails");
    diagonal(SV::Floor,u[6],u[7],934,"Rear ends");
    Duo d[8];
    for(int j=0;j<8;j++){
        std::string name=j<4?"A":"B";
        d[j]=pair(name+std::to_string(1+j%4),body::aperture[j],j<4?ZN::APost:ZN::BPost);
    }
    for(int s:{0,1}){
        auto v=s?SV::RightDoor:SV::LeftDoor;
        link(v,d[0][s],d[6][s],1158,"A1 to B3",s);
        link(v,d[1][s],d[7][s],1148,"A2 to B4",s);
        link(v,d[2][s],d[4][s],1215,"A3 to B1",s);
        link(v,d[3][s],d[5][s],1237,"A4 to B2",s);
    }
    auto h1=pair("H1",body::frontBay[0],ZN::Tower),h2=pair("H2",body::frontBay[1],ZN::Tower);
    auto h3=pair("H3",body::frontBay[2],ZN::UpperRail),h4=pair("H4",body::frontBay[3],ZN::CrashBox);
    across(SV::Front,h1,1096,"Towers aft");
    across(SV::Front,h2,1018,"Towers fore");
    across(SV::Front,h3,1090,"Apron rail");
    across(SV::Front,h4,826,"Frame noses");
    diagonal(SV::Front,h1,h2,1103,"Across towers");
    diagonal(SV::Front,h2,h3,1076,"To apron");
    auto r1=pair("R1",body::rear[0],ZN::EndPanel),r2=pair("R2",body::rear[1],ZN::EndPanel);
    auto r3=point("R3L",body::rear[2],ZN::EndPanel),r4=point("R4R",body::rear[3],ZN::RearRail);
    across(SV::Rear,r1,1192,"Lamp pockets");
    link(SV::Rear,r2[0],r4,935,"Rear outer");
    link(SV::Rear,r3,r2[1],790,"Rear inner");
    auto t1=pair("T1",body::top[0],ZN::Bow),t2=pair("T2",body::top[1],ZN::Bow);
    across(SV::Top,t1,1029,"Header");
    across(SV::Top,t2,956,"Mid bow");
    diagonal(SV::Top,t1,t2,1264,"Roof corners");
    auto c1=pair("C1",body::cowl[0],ZN::APost),c2=pair("C2",body::cowl[1],ZN::APost);
    across(SV::Dash,c1,1445,"Upper cowl");
    across(SV::Dash,c2,1460,"Lower cowl");
    diagonal(SV::Dash,c1,c2,1470,"Across dash");
}
double BodyGrid::length(int i)const{
    auto& h=spans[i];return span(marks[h.a].at,marks[h.b].at);
}
double BodyGrid::length(int i,const ImpactFrame& f)const{
    auto& h=spans[i];return span(marks[h.a].position(f),marks[h.b].position(f));
}
const BodyGrid& bodyGrid(){static const BodyGrid g;return g;}
void BodySurvey::read(const ImpactClip& clip){
    const auto& b=bodyGrid();
    readings.clear();if(clip.frames.empty())return;
    readings.resize(b.spans.size());
    for(int j=0;j<int(readings.size());++j){
        auto& row=readings[j];
        row.start=b.length(j,clip.frames.front().shell.impactFrame);
        row.changes.reserve(clip.frames.size());
        for(int i=0;i<int(clip.frames.size());i++){
            row.changes.push_back(b.length(j,clip.frames[i].shell.impactFrame)-row.start);
            if(abs(row.changes[i])>abs(row.changes[row.peak]))row.peak=i;
        }
        row.remaining=row.changes.back();
    }
}
int BodySurvey::strongest(SheetView v)const{
    const auto& g=bodyGrid();
    int best=-1;double peak=-1.;
    for(int j=0;j<int(readings.size());++j)if(g.spans[j].view==v||v==SV::Count){
        auto& r=readings[j];double x=abs(r.changes[r.peak]);
        if(x>peak){best=j;peak=x;}
    }
    return best;
}
SheetView BodySurvey::largest()const{
    int id=strongest(SV::Count);
    return id<0?SV::Floor:bodyGrid().spans[id].view;
}
}
