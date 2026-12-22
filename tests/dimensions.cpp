#include "dimensions.hpp"
#include "lab.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
using namespace pg;
namespace {
bool rigidTest(const BodyGrid& grid){
    // Exercise translation, bending at an arbitrary angle and loss of
    // support for every fitted hole. A severed span follows one end.
    auto f=std::make_unique<ImpactFrame>();
    const auto& d=frameDef();
    for(auto& m:grid.marks){
        auto& link=d.links[m.member];
        if(link.kind!=JointType::Beam||norm(m.seat)>.101)return false;
        V a=d.patch[link.a].at,b=d.patch[link.b].at;
        V spin=unit(cross(link.axis,{.634,.452,.373})),move{.024,-.017,.098};
        auto bend=[&](V v){return v+cross(spin,v)*sin(.43)+cross(spin,cross(spin,v))*(1.-cos(.43));};
        auto rot=[&](V v){return a+move+bend(v-a);};
        auto& p=f->point;
        p[link.a].displacement=move;p[link.b].displacement=rot(b)-b;
        if(norm(m.position(*f)-rot(m.at))>1.e-6)return false;
        f->failure[m.member]=255;
        V keep=m.fraction<.5?a:b;
        if(norm(m.position(*f)-m.at-(rot(keep)-keep))>1.e-6)return false;
        p[link.a]={};p[link.b]={};f->failure[m.member]=0;
    }
    return true;
}
}
int main(int argc,char** argv){
    fs::path dir=argc>1?argv[1]:"runs/datums";
    fs::create_directories(dir);
    std::ofstream out(dir/"report.md");
    out<<"# Model 3 body dimensions\n\n"
       <<"These are fitted points on the game's frame. The figures in [Tesla's 2024+ Model 3 body manual](https://service.tesla.com/docs/BodyRepair/Body_Repair_Procedures/Model_3_2024/HTML/en-us/GUID-C5797770-FD0F-4A21-90C1-FC4E47976C95.html) "
       <<"give distances between pairs of points. They do not determine their full three-dimensional locations. "
       <<"We used left-right symmetry, the diagrams and the glass, door and wheel openings of the two meshes to place them. "
       <<"The longitudinal span of the two roof beams was inferred from the diagonal and the heights of the glass seams. "
       <<"Tower, roof and rear pocket points position the actual bars. Front and rear hinges pick the corresponding ends of the apertures. "
       <<"Other points are fitted to the nearest beam within a specific part. Each flange rotates with its supporting segment. After rupture it follows the nearer end. "
       <<"The ID scheme is local. L and R refer to the car's left and right when seated. All lengths are in millimetres. See [point definitions](../sim/body_points.hpp).\n\n"
       <<"The differences below measure agreement with the dimensions used to construct the fit. They cannot establish accuracy of crash predictions or real vehicle condition.\n\n";
    bool pass=true;
    auto check=[&](bool ok,const char* s){pass&=ok;out<<"\n- "<<(ok?"PASS  ":"**FAIL**  ")<<s;
        if(!ok)std::cerr<<s<<'\n';};
    const auto& g=bodyGrid();
    int n=int(g.marks.size()),count=int(g.spans.size());double err=0.,rms=0.;
    std::set<std::string> ids;
    for(auto& m:g.marks)ids.insert(m.id);
    for(int i=0;i<count;i++){
        double r=g.length(i)-g.spans[i].nominal;err=max(err,abs(r));rms+=r*r;
    }
    out<<std::fixed<<std::setprecision(3)<<n<<" marks, "<<count<<" spans, largest absolute fit residual "<<err<<" mm and RMS "<<sqrt(rms/count)<<" mm.\n";
    check(n==54&&count==45&&int(ids.size())==n&&err<1.,"The seven views cover all six drawings, including both sides. Every fitted span is within one millimetre of its reference.");
    check(rigidTest(g),"The points rotate with their supports. Releasing a member transfers a point to the nearer end.");
    out<<"\n\n## Movement in the demo\n\nEach row tracks the distance that changed most in the chosen view. Change uses the signed difference from the first frame, so older damage cancels on repeat impacts. Peak is the absolute maximum with its original sign. The last sample may still include elastic movement.\n\n"
       <<"|Launch|View|Span|Peak change|Time ms|Final change|\n|---|---|---|---:|---:|---:|\n";
    using K=ImpactCase;using SV=SheetView;
    bool ok=true;double pole[2]{},opposite[2]{};
    for(K k:{K::Side,K::Passenger,K::Wall,K::Corner,K::HeadOn,K::Rear,K::AE,K::MPDB}){
        Launch task{k};task.kmh=task.reference();
        ImpactClip c;if(!c.preset(task))return 1;
        BodySurvey survey;survey.read(c);
        auto pick=[&](SV chosen)->const SurveyRow&{
            int id=survey.strongest(chosen);
            auto& m=g.spans[id];auto& r=survey.readings[id];
            out<<'|'<<task.title()<<'|'<<viewLabel(chosen)<<'|'<<g.marks[m.a].id<<" – "<<g.marks[m.b].id
               <<'|'<<r.changes[r.peak]<<'|'<<c.trace[r.peak].ms<<'|'<<r.remaining<<"|\n";
            return r;
        };
        for(auto& r:survey.readings){
            ok&=int(r.changes.size())==c.end()+1&&r.changes[0]==0&&r.remaining==r.changes.back();
            for(auto u:r.changes)ok&=abs(u)<=abs(r.changes[r.peak])&&r.start+u>0.;
        }
        if(task.side()){
            int i=k==K::Side?0:1;
            auto& r=pick(i?SV::RightDoor:SV::LeftDoor);
            pole[i]=r.changes[r.peak];opposite[i]=pick(i?SV::LeftDoor:SV::RightDoor).remaining;
            pick(SV::Floor);pick(SV::Top);
            ok&=r.remaining<0.&&r.remaining>r.changes[r.peak];
            int old=survey.strongest(i?SV::RightDoor:SV::LeftDoor);
            double retained=r.start+r.changes[r.peak],end=r.start+r.remaining;
            c.frames.erase(c.frames.begin(),c.frames.begin()+r.peak);
            survey.read(c);
            auto& loaded=survey.readings[old];
            ok&=abs(loaded.start-retained)<1.e-6&&abs(end-loaded.start-loaded.remaining)<1.e-6;
        }else if(k==K::AE){
            pick(SV::LeftDoor);pick(SV::Dash);
        }else{
            pick(SV::Floor);
            auto& r=pick(k==K::Rear?SV::Rear:SV::Front);
            ok&=r.remaining< -20.;
        }
    }
    check(ok,"All distances use the first frame as their zero, including clips that start during a strike. Peak indices and end values match the samples.");
    check(pole[0]<-3.&&abs(pole[0]-pole[1])<2.&&abs(opposite[0])+abs(opposite[1])<1.5,
          "The struck aperture shortens and rebounds. Mirrored impacts give similar peaks. The far side retains little distortion.");
    out<<"\n\n## Reference fit\n\nThe mirrored column flags a reflected distance. The rear-panel diagonals connect different locations.\n\n"
       <<"|View|ID A|ID B|Mirrored|Published|Fit|Difference|\n|---|---|---|---|---:|---:|---:|\n";
    for(int i=0;i<count;i++){
        auto& m=g.spans[i];
        out<<'|'<<viewLabel(m.view)<<'|'<<g.marks[m.a].id<<'|'<<g.marks[m.b].id<<'|'<<(m.mirror?"yes":"")
           <<'|'<<m.nominal<<'|'<<g.length(i)<<'|'<<g.length(i)-m.nominal<<"|\n";
    }
    out<<"\n## Landmark coordinates\n\nX forward from the rear axle, Y left of centre, Z above the road. Offset is the length of the local arm between the beam and the fitted point.\n\n"
       <<"|ID|X|Y|Z|Component|Member ID|Offset|\n|---|---:|---:|---:|---|---:|---:|\n";
    for(auto& m:g.marks){
        auto& l=frameDef().links[m.member];
        out<<'|'<<m.id<<'|'<<m.at.x*1000<<'|'<<m.at.y*1000<<'|'<<m.at.z*1000<<'|'<<section(frameDef().patch[l.a].zone).name<<'|'<<m.member<<'|'<<norm(m.seat)*1000<<"|\n";
    }
    return (out&&pass)?0:1;
}
