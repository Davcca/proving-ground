#include "overlap.hpp"
#include "lab.hpp"
namespace pg {
Compartment::Compartment(int side):hand(side){
    // Offsets and aggregation follow IIHS Small Overlap Test Protocol VIII
    // and its rating protocol. Brake reference and flange depths are fits
    // to the simulated footwell and the right seat uses its mass centre.
    constexpr V pedal{2.205,.375,.398};
    for(int i=0;i<6;++i){
        double z=pedal.z+.075*(i%3)+(i>=3?.45:0);
        V p=z<=.851?mix(V{2.308,.731,.352},V{2.335,.731,.851},(z-.352)/.499):
            mix(V{2.328,.716,.913},V{1.693,.551,1.299},(z-.913)/.386);
        p.y*=hand;
        mark[i]=attachDatum(std::string(i<3?"L":"H")+std::to_string(i%3+1),p,Zone::APost);
    }
    for(int i=0;i<3;++i)mark[6+i]=attachDatum("R"+std::to_string(i+1),
        {pedal.x-.2-i*.15,.7428*hand,.32876},Zone::RockerLip);
    double y=hand<0?.367:pedal.y;
    mark[9]=attachDatum("F",{2.374,hand*(y+.25),pedal.z},Zone::ToeBoard);
    mark[10]=attachDatum("T1",{2.374,hand*(y+.15),pedal.z},Zone::ToeBoard);
    mark[11]=attachDatum("T2",{2.374,hand*y,pedal.z},Zone::ToeBoard);
    // Preserve the non-struck door opening as a coordinate frame. Four
    // references avoid inferring a twist from just two collinear points.
    rear[0]=attachDatum("B1",{1.134,-hand*.794,.344},Zone::BPost);
    rear[1]=attachDatum("B2",{1.095,-hand*.754,.957},Zone::BPost);
    rear[2]=attachDatum("C1",{.476,-hand*.741,.323},Zone::CPost);
    rear[3]=attachDatum("C2",{.003,-hand*.693,1.073},Zone::CPost);
}
const Compartment& Compartment::sideOf(int side){
    static const Compartment l(1),r(-1);
    return side<0?r:l;
}
Pose Compartment::align(const Origin& base,const Origin& now){
    V a{},b{};
    for(int i=0;i<anchors;i++){a+=base[i];b+=now[i];}
    a*=1./anchors;b*=1./anchors;
    // Least-squares rigid fit, excluding translation and scale. The
    // solver's inertial motion has already been factored out, so the
    // first correction is normally milliradians or smaller.
    M r{};
    for(int iteration=0;iteration<12;++iteration){
        M k=diagonal({1.e-12,1.e-12,1.e-12});
        V rhs{};
        for(int i=0;i<anchors;++i){
            V t=r*(base[i]-a);
            k=k+parallel(t,1.);rhs+=cross(t,now[i]-b);
        }
        V change=k.inverse()*rhs;
        if(norm2(change)<1.e-26)break;
        r=rotation(change)*r;
    }
    return {b-r*a,r};
}
Compartment::Location Compartment::group(int i){
    return i<3?Lower:i<6?Upper:i<9?Rocker:i==9?Foot:i==10?Outer:Middle;
}
Compartment::Sample Compartment::read(const ImpactFrame& base,const ImpactFrame& now,bool alignRear)const{
    Sample sample;
    Pose frame{};
    if(alignRear){
        Origin a{},b{};
        for(int i=0;i<anchors;i++){
            a[i]=rear[i].position(base);b[i]=rear[i].position(now);
            if(now.failure[rear[i].member]==255)sample.valid=false;
        }
        frame=align(a,b);
        for(int i=0;i<anchors;i++)sample.error+=norm2(frame*a[i]-b[i]);
        sample.error=1000.*sqrt(sample.error/anchors);
    }
    for(int i=0;i<count;++i){
        auto& m=mark[i];
        V d=frame.local(m.position(now))-m.position(base);
        sample.disconnected[i]=now.failure[m.member]==255;
        V raw=sample.delta[i]=1000.*V{-d.x,-hand*d.y,d.z};
        auto g=group(i);
        raw.x=max(0.,raw.x);
        if(g==Upper||g==Lower||g==Rocker)raw.y=max(0.,raw.y);
        double value=g==Rocker?raw.y:norm(raw);
        sample.measured[i]=value;
        if(g==Rocker)sample.movement[g]+=value/3.;
        else sample.movement[g]=max(sample.movement[g],value);
    }
    return sample;
}
void Intrusion::read(const ImpactClip& clip){
    history.clear();force.clear();hand=0;reference=false;
    if(clip.frames.empty()||clip.object<0||clip.object>=int(site().objects.size()))return;
    hand=site().objects[clip.object].edge();
    if(!hand)return;
    reference=!clip.fromDrive&&
        (clip.spec.load.study==Study::PassengerOffset||clip.spec.load.study==Study::DriverOffset);
    auto& section=Compartment::sideOf(hand);
    history.reserve(clip.frames.size());
    double previous=clip.frames.front().wheels[hand<0].transfer.impulse;
    for(auto& a:clip.frames){
        history.push_back(section.read(clip.frames.front().shell.impactFrame,a.shell.impactFrame));
        double now=a.wheels[hand<0].transfer.impulse;
        force.push_back((now-previous)/spec::tick);
        previous=now;
    }
}
int Intrusion::peak(int g)const{
    int best=0;
    for(int i=1;i<int(history.size());++i)if(history[i].movement[g]>history[best].movement[g])best=i;
    return best;
}
}
