#include "highlights.hpp"
#include "marker_rigid.hpp"

namespace pg::highlights {
Events Meter::read(const Game& g){
    Events out{};
    auto& c=g.car;auto& a=c.state;
    auto& road=c.spec.road;
    auto tick=a.tick;
    if(!tick||g.reviewing||g.mode==Mode::Compare||g.run.size()<1)return out;
    bool continuous=last&&last+1==tick;
    if(!continuous)*this={};
    last=tick;
    auto emit=[&](Kind kind,double value,int id=-1,uint64_t image=0){
        if(value<=out[kind].value||!std::isfinite(value))return;
        out[kind]={value,image?image:tick,id};
    };
    auto p=a.body.p;
    double up=a.body.r.c.z;
    int mask=0,skidding=0,ice=0;
    bool attached=true;
    for(int i=0;i<4;i++){
        auto& w=a.wheels[i];
        if(w.detached){attached=false;continue;}
        if(w.load>=1.)mask|=1<<i;
        if(w.load<500.)continue;
        if(std::abs(w.alpha)>.085)skidding++;
        if(w.material==Surface::Ice)ice++;
        if(w.material==Surface::Snow&&a.soil.touched)
            emit(Snow,1000.*a.soil.tires[i].depth,i);
        if(a.bridges.touched&&tilt::bounds(w.contact,.25))
            emit(Deck,-telemetry::DeckPoint(a.bridges,w).speed,i);
        if(std::abs(w.surfaceSpeed)>15.)
            emit(Water,telemetry::ContactWater(w).loss,i);
    }
    if(attached&&up>.54){
        if(!mask&&planted&&!flight)depart=p;
        if(!mask&&(planted||flight))++flight;
        else if(mask&&flight){
            if(flight>=35)emit(Jump,norm((p-depart).flat()),-1,tick-flight/2);
            flight=0;
        }
    }else flight=0;
    planted=attached&&up>.54?mask:0;
    if(attached&&up>.54&&(mask==6||mask==9)&&a.pathSpeed>.5)
        emit(Diagonal,++diagonal*spec::tick,mask);
    else diagonal=0;
    if(attached&&up<-.65&&!mask&&a.shell.contact<1.&&a.body.p.z>30.&&arch::near(road,p,5.))
        {++floating;emit(Float,floating*spec::tick,-1,tick-floating/2);}
    else floating=0;
    // Forward travel with appreciable lateral slip at multiple tires.
    // A parked burnout, a stationary pivot or a spin does not accumulate.
    bool travelling=attached&&continuous&&up>.84&&a.pathSpeed>0.;
    if(travelling&&skidding>=2&&std::abs(a.w.z)>.1&&norm2(a.v.flat())>=sq(25./3.6)){
        double beta=std::atan2(abs(a.latSpeed),a.pathSpeed);
        if(beta>=15.*deg&&beta<=65.*deg){
            slide+=norm((p-prior).flat());emit(Slide,slide);
        }else slide=0.;
    }else slide=0.;
    if(attached&&ice>=2&&up>.8&&abs(p.y-start(L::IceGrade).p.y)<5.96&&p.x>=748.&&p.x<=881.){
        double z=elevation(road,p);
        if(!icy||z<iceStart)iceStart=z;
        icy=true;emit(Climb,z-iceStart);
    }else icy=false;
    prior=p;
    if(a.bundles.touched){
        for(auto bits=a.bundles.touched;bits;bits&=bits-1){
            auto i=std::countr_zero(bits);
            const auto& stack=a.bundles.stacks[i];
            for(int j=0;j<bundles::layers;j++)
                emit(Stack,1000.*norm(stack.belts[j].at),i*bundles::layers+j);
        }
    }
    if(a.markers.count&&apronOpen(road)){
        for(size_t row=0;row<a.markers.awake.size();++row)
            for(auto bits=a.markers.awake[row];bits;bits&=bits-1){
                int j=int(64*row)+std::countr_zero(bits);
                auto* m=markerDef(road,j);
                if(!m||!m->ball())continue;
                auto q=a.markers.pose(*m,j);
                emit(Loft,(q.p+q.r.c*m->balance()).z-(m->foot.z+m->balance()),j);
            }
    }
    const auto& rack=g.round;
    if(rack.active()&&rack.event()==apron::Event::Bowl&&rack.finished()&&rack.ticks==rack.ended&&
       rack.tipped()==10&&a.markers.strikes==1&&rack.first>=0&&rack.lastTip>rack.first){
        emit(Strike,(rack.lastTip-rack.first)*spec::tick,-1,tick-(rack.ended-rack.lastTip));
    }
    // Pitch alone (a steep launch or the loop's inverted crest) is
    // not a roll. The longitudinal axis must still be near horizontal.
    if(up<.3&&abs(a.body.r.a.z)<.65&&(abs(a.body.r.b.z)>.60||up<-.65))
        emit(Roll,abs(a.w.x)/deg);
    return out;
}
} // namespace pg::highlights
