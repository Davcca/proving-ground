#include "breakage.hpp"
namespace pg::art {
namespace {
struct Chip {
    V at{},v{};
    double rest=0;
    // A continuous ray along the initial horizontal travel. Resolve the
    // first post or wall even when rendering once every hundred ms.
    void ricochet(const Object& o,double radius,double distance,double drag){
        auto h=nearestPoint(at,o);
        if(h.gap<radius)at+=h.normal*(radius-h.gap);
        double t=distance;
        V n{};
        if(o.edge()){
            // Advance to each supporting plane of the rounded edge. For
            // this convex plate every step stays on the incident side.
            V ray=at.flat()+Z*o.center.z;
            t=0.;
            for(int i=0;i<24;++i){
                auto contact=nearestPoint(ray+v.flat()*t,o);
                double approach=-dot(contact.normal,v.flat());
                if(approach<=1.e-6)return;
                if(contact.gap<=radius+1.e-6){n=contact.normal;break;}
                t+=(contact.gap-radius)/approach;
                if(t>=distance)return;
            }
            if(norm2(n)<.5)return;
        }else if(o.round()){
            V p=(at-o.center).flat();
            double a=norm2(v.flat()),b=dot(v,p),c=norm2(p)-sq(o.half.x+radius);
            if(a<.0001||b>=0||b*b<a*c)return;
            t=max(0.,(-b-sqrt(b*b-a*c))/a);
            n=unit((p+v*t).flat());
        }else{
            M r=o.rotation();V p=r.inv(at-o.center),u=r.inv(v);
            double entry=-1.e6,exit=1.e6;
            for(int j:{0,1}){
                double w=o.half[j]+radius;
                if(abs(u[j])<.00001){if(abs(p[j])>w)return;continue;}
                double a=(-w-p[j])/u[j],b=(w-p[j])/u[j];
                if(min(a,b)>entry){n=-r[j]*pg::sign(u[j]);entry=min(a,b);}
                exit=min(exit,max(a,b));
            }
            if(exit<entry||entry<-.00001)return;
            t=max(0.,entry);
        }
        if(t>=distance)return;
        double time=-std::log(max(.001,1.-t*drag))/drag;
        double height=max(0.,at.z+v.z*time-.5*gravity*time*time);
        if(abs(height-o.center.z)>o.half.z+radius)return;
        V next=v.flat()*.82-n*(1.16*dot(v,n));
        at+=(v.flat()-next)*t;
        v=next+Z*v.z;
    }
    void motion(double age,double ground,double drag,double bounce,const Object* target,double size){
        double floor=ground+.0011;
        at.z=max(at.z,floor+size*.3);
        double travel=0.,time=age,ratio=1.;
        V origin=at;
        double initial=v.z;
        for(int i=0;i<5;i++){
            double down=sqrt(sq(v.z)+2.*gravity*max(0.,at.z-floor));
            double contact=(v.z+down)/gravity;
            double span=min(contact,time);
            double remaining=std::exp(-drag*span);
            travel+=ratio*(1.-remaining)/drag;
            ratio*=remaining;
            at.z+=span*(v.z-.5*gravity*span);
            if(time<contact)break;
            time-=span;v.z=down*bounce;
            ratio*=.673;
            if(v.z<.143||i==4){
                rest=smooth(0.,.062,time);
                travel+=ratio*(1.-std::exp(-time*23.))/23.;
                break;
            }
        }
        if(target){
            double z=at.z;
            at=origin;v.z=initial;
            ricochet(*target,size*.45,travel,drag);
            at.z=z;
        }
        at+=v.flat()*travel;
        at.z=max(at.z,floor);
    }
};
}
void fragments(const Car& car,Mesh& m,Mesh& dust,V eye,RGB paint){
    auto& a=car.state;auto& frame=a.shell.impactFrame;
    if(!frame.hit())return;
    m.pose={};dust.pose={};
    for(auto& e:frame.debris){
        if(e.type==Fragment::None)continue;
        double age=a.clock-e.time;
        if(age<0.||age>30.||norm2(e.at-a.body.p)>sq(58.))continue;
        const auto* target=e.object>=0&&e.object<int(site().objects.size())?&site().objects[e.object]:nullptr;
        uint32_t seed=e.seed;
        auto rnd=[&](){return noise(++seed);};
        auto random=[&](){return V{rnd()-.5,rnd()-.5,rnd()-.5};};
        bool vent=e.type==Fragment::Vent,glass=e.type==Fragment::Glazing,tempered=e.type==Fragment::Window;
        bool clip=e.type==Fragment::Fastener,flake=e.type==Fragment::Paint;
        int n=int((clip?10:vent?18:flake?16:glass?33:tempered?120:46)*(.4+.89*e.severity));
        V away=e.outward,along=unit(cross(away,Z),Y);
        double speed=.8+3.4*e.severity;
        double ground=a.soil.height(car.spec.road,e.at);
        // Fragments from bonded glazing are small edge flakes. The whole
        // screen stays in the car. A broken lens or vent sheds larger chips.
        for(int i=0;i<n;i++){
            seed=hash32(e.seed+3571u*i);
            double t=age-rnd()*.019;
            if(t<0)continue;
            double size=mix(.003,glass?.011:flake?.007:clip?.024:vent?.057:.026,sq(rnd()));
            Chip chip{e.at+random()*(glass?.058:.038)+along*((rnd()-.5)*(tempered?.32:.126))};
            chip.v=V(e.velocity)*(glass?.68:.49)+away*(.17+.59*rnd())*speed+
                      random()*speed*1.41+Z*(.41+.38*rnd());
            chip.motion(t,ground,.92+1.81*rnd(),.18+.31*rnd(),target,size);
            if(norm2(chip.at-eye)>sq(36.))continue;
            double yaw=rnd()*2.*pi+min(t,.77)*13.;
            double roll=(rnd()*6.+t*(34.+40.*rnd()))*(1.-chip.rest);
            M r=rz(yaw)*rx(roll)*ry(roll*.731);
            V u=r.a*size,v=r.b*size*(.16+.556*rnd()),p=chip.at;
            V a=p-u*.81-v*.56,b=p+u-v*.88,c=p+u*.36+v,d=p-u*.94+v*.49;
            Paint mat{tint(0xa6c8cd,.41+.65*rnd()),Chrome};
            if(clip||vent)mat=Paint{rnd()<.17?0x7d7774u:0x1d2125u,rnd()<.17?WheelMetal:Trim};
            else if(flake)mat=Paint{rnd()<.52?paint:0x433e3fu,Trim};
            else if(e.type==Fragment::TailLight)mat=Paint{0xcc1320,Lens};
            else if(!glass&&!tempered&&rnd()<.22)mat=Paint{0x23252b,Trim};
            if(chip.rest<.9)c+=r.c*size*.14;
            if(size>.0091||rnd()<.33)m.face(a,b,c,d,mat);
            else m.triangle(a,b,c,mat);
            if(vent&&size>.039)m.face(a,b,b+r.c*.005,a+r.c*.005,black);
        }
        if(age>.64||!(flake||vent||tempered||clip))continue;
        V look=unit(eye-e.at);
        V right=unit(cross(Z,look),Y),up=cross(look,right);
        for(int i=0;i<12;i++){
            double u=age/.64;
            V center=e.at+(V(e.velocity)*.11+random()*3.+Z*.61)*(age+.016);
            if(target){
                auto h=nearestPoint(center,*target);
                center+=h.normal*max(0.,.019-h.gap);
            }
            double r=(.038+age*.53)*(.65+.9*rnd());
            center.z=max(center.z,ground+r*.65);
            V w=right*r,h=up*r;
            dust.alpha=.218*e.severity*sq(1.-u)*smooth(0.,.014,age);
            dust.face(center-h-w,center-h+w,center+h+w,center+h-w,{0xb7b5af,Particle});
        }
        dust.alpha=1.;
    }
}
}
